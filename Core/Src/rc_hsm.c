/**
 ******************************************************************************
 * rc_hsm.c
 *
 * Hierarchische Zustandsmaschine (HSM) fuer das RC-Car.
 * Zustandsbaum und Ereignisse: siehe rc_hsm.h.
 *
 * Aufbau:
 *   - Jeder Zustand ist ein RC_State mit Elternzustand, optionalem
 *     Start-Unterzustand und einer Handler-Funktion.
 *   - Ein Handler gibt zurueck:
 *       RES_HANDLED  Event verarbeitet
 *       RES_SUPER    nicht behandelt -> Elternzustand fragen
 *       RES_TRAN     Uebergang zu me->target (Makro TRAN())
 *   - Der Dispatcher fuehrt bei Uebergaengen die Exit-Aktionen bis zum
 *     gemeinsamen Vorfahren (LCA) und anschliessend die Entry-Aktionen bis
 *     zum Ziel aus und steigt dann ueber die Start-Unterzustaende ab.
 *
 * Regel: Entry-/Exit-Aktionen duerfen keine Uebergaenge ausloesen.
 *        Fehler darin werden per RC_HSM_RaiseError() gemeldet und im
 *        naechsten RC_HSM_Run() als EV_ERROR verteilt.
 ******************************************************************************
 */

#include "stm32l4xx_hal.h"
#include "rc_hsm.h"
#include "rc_pwm.h"
#include "rc_receiver.h"
#include <stddef.h>

/* ------------------------- Konfiguration --------------------------------- */
#define RC_ARMING_MS        3000U  /* ESC-Arming: Neutral halten              */
#define RC_FAILSAFE_MS      500U   /* Timeout ohne gueltiges Frame            */
#define LED_PORT            GPIOB
#define LED_PIN             GPIO_PIN_3
#define LED_BLINK_FAILSAFE  250U   /* 2 Hz                                    */
#define LED_BLINK_ERROR     100U   /* 5 Hz                                    */
#define HSM_MAX_DEPTH       8U     /* maximale Schachtelungstiefe             */

/* ------------------------- HSM-Grundtypen -------------------------------- */
typedef enum { RES_HANDLED, RES_SUPER, RES_TRAN } RC_Result;

typedef struct RC_Hsm   RC_Hsm;
typedef struct RC_State RC_State;
typedef RC_Result (*RC_Handler)(RC_Hsm *me, const RC_Event *e);

struct RC_State {
    const char     *name;
    const RC_State *parent;    /* NULL nur bei TOP                          */
    const RC_State *initial;   /* Start-Unterzustand oder NULL (Blatt)      */
    RC_Handler      handler;
};

struct RC_Hsm {
    const RC_State *current;   /* aktiver Blattzustand                      */
    const RC_State *target;    /* Ziel des angeforderten Uebergangs         */

    /* erweiterte Zustandsvariablen */
    int8_t   steer;            /* -100 ... +100                             */
    int8_t   throttle;         /*    0 ... +100                             */
    uint32_t last_frame_tick;  /* HAL_GetTick() beim letzten gueltigen Frame*/
    uint32_t arm_start_tick;
    uint32_t led_tick;
    uint32_t uart_errors;      /* Diagnose                                  */
};

#define TRAN(s)  (me->target = &(s), RES_TRAN)

/* ------------------------- Zustaende (Deklaration) ----------------------- */
static RC_Result Top_Handler        (RC_Hsm *me, const RC_Event *e);
static RC_Result Init_Handler       (RC_Hsm *me, const RC_Event *e);
static RC_Result Arming_Handler     (RC_Hsm *me, const RC_Event *e);
static RC_Result Operational_Handler(RC_Hsm *me, const RC_Event *e);
static RC_Result Failsafe_Handler   (RC_Hsm *me, const RC_Event *e);
static RC_Result Connected_Handler  (RC_Hsm *me, const RC_Event *e);
static RC_Result Standby_Handler    (RC_Hsm *me, const RC_Event *e);
static RC_Result Driving_Handler    (RC_Hsm *me, const RC_Event *e);
static RC_Result Error_Handler_St   (RC_Hsm *me, const RC_Event *e);

/* Vorwaertsdeklarationen, weil sich Eltern und Kinder gegenseitig kennen */
static const RC_State st_top, st_init, st_arming, st_operational,
                      st_failsafe, st_connected, st_standby, st_driving,
                      st_error;

/*                                name           parent           initial        handler            */
static const RC_State st_top         = { "TOP",         NULL,            &st_init,      Top_Handler         };
static const RC_State st_init        = { "INIT",        &st_top,         &st_arming,    Init_Handler        };
static const RC_State st_arming      = { "ARMING",      &st_init,        NULL,          Arming_Handler      };
static const RC_State st_operational = { "OPERATIONAL", &st_top,         &st_failsafe,  Operational_Handler };
static const RC_State st_failsafe    = { "FAILSAFE",    &st_operational, NULL,          Failsafe_Handler    };
static const RC_State st_connected   = { "CONNECTED",   &st_operational, &st_standby,   Connected_Handler   };
static const RC_State st_standby     = { "STANDBY",     &st_connected,   NULL,          Standby_Handler     };
static const RC_State st_driving     = { "DRIVING",     &st_connected,   NULL,          Driving_Handler     };
static const RC_State st_error       = { "ERROR",       &st_top,         NULL,          Error_Handler_St    };

/* ------------------------- Modulzustand ---------------------------------- */
static RC_Hsm        car;
static volatile bool error_pending = false;

static const RC_Event ev_entry = { EV_ENTRY, 0, 0 };
static const RC_Event ev_exit  = { EV_EXIT,  0, 0 };

/* ========================================================================== */
/*  HSM-Engine                                                                */
/* ========================================================================== */
static bool is_ancestor_or_self(const RC_State *ancestor, const RC_State *s)
{
    for (; s != NULL; s = s->parent) {
        if (s == ancestor) return true;
    }
    return false;
}

static void hsm_enter_initial(RC_Hsm *me)
{
    while (me->current->initial != NULL) {
        me->current = me->current->initial;
        (void)me->current->handler(me, &ev_entry);
    }
}

/* Uebergang von 'source' (Zustand, der TRAN geliefert hat) nach 'target'.
 * LCA = naechster echter Vorfahre von target, der source enthaelt:
 *   - Ziel im Unterbaum von source -> source wird nicht verlassen (lokal)
 *   - Selbstuebergang / Ziel ist Vorfahre -> Ziel wird verlassen und neu
 *     betreten (extern)                                                     */
static void hsm_transition(RC_Hsm *me, const RC_State *source,
                           const RC_State *target)
{
    const RC_State *lca = target->parent;
    while (lca != NULL && !is_ancestor_or_self(lca, source)) {
        lca = lca->parent;
    }

    /* 1) Exit: vom aktiven Blatt aufwaerts bis ausschliesslich LCA */
    for (const RC_State *s = me->current; s != lca; s = s->parent) {
        (void)s->handler(me, &ev_exit);
    }

    /* 2) Entry: von LCA abwaerts bis zum Ziel */
    const RC_State *path[HSM_MAX_DEPTH];
    uint32_t depth = 0;
    for (const RC_State *s = target; s != lca && depth < HSM_MAX_DEPTH;
         s = s->parent) {
        path[depth++] = s;
    }
    while (depth > 0) {
        (void)path[--depth]->handler(me, &ev_entry);
    }

    /* 3) Start-Unterzustaende des Ziels betreten */
    me->current = target;
    hsm_enter_initial(me);
}

static void hsm_dispatch(RC_Hsm *me, const RC_Event *e)
{
    for (const RC_State *s = me->current; s != NULL; s = s->parent) {
        RC_Result r = s->handler(me, e);
        if (r == RES_HANDLED) return;
        if (r == RES_TRAN) {
            hsm_transition(me, s, me->target);
            return;
        }
        /* RES_SUPER: an den Elternzustand weiterreichen */
    }
}

/* ========================================================================== */
/*  Hilfsfunktionen fuer die Aktionen                                         */
/* ========================================================================== */
static void led_set(bool on)
{
    HAL_GPIO_WritePin(LED_PORT, LED_PIN, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void led_blink(RC_Hsm *me, uint32_t period_ms)
{
    uint32_t now = HAL_GetTick();
    if ((now - me->led_tick) >= period_ms) {
        me->led_tick = now;
        HAL_GPIO_TogglePin(LED_PORT, LED_PIN);
    }
}

static void accept_frame(RC_Hsm *me, const RC_Event *e)
{
    me->steer           = e->steer;
    me->throttle        = e->throttle;
    me->last_frame_tick = HAL_GetTick();
}

static void apply_outputs(int8_t steer, int8_t throttle)
{
    RC_PWM_SetSteer(steer);            /* PA3, TIM2_CH4                     */
    RC_PWM_SetDrive(steer, throttle);  /* CH1 rechts, CH2 links             */
}

/* ========================================================================== */
/*  Zustands-Handler                                                          */
/* ========================================================================== */

/* TOP: faengt EV_ERROR aus allen Zustaenden ab, ignoriert alles andere. */
static RC_Result Top_Handler(RC_Hsm *me, const RC_Event *e)
{
    if (e->sig == EV_ERROR) return TRAN(st_error);
    return RES_HANDLED;
}

/* INIT: PWM-Peripherie bereitstellen. */
static RC_Result Init_Handler(RC_Hsm *me, const RC_Event *e)
{
    (void)me;
    switch (e->sig) {
    case EV_ENTRY:
        led_set(false);
        if (!RC_PWM_Init()) {
            RC_HSM_RaiseError();
        }
        return RES_HANDLED;
    default:
        return RES_SUPER;
    }
}

/* ARMING: ESCs erwarten einige Sekunden Neutralsignal (nicht blockierend). */
static RC_Result Arming_Handler(RC_Hsm *me, const RC_Event *e)
{
    switch (e->sig) {
    case EV_ENTRY:
        RC_PWM_Neutral();
        me->arm_start_tick = HAL_GetTick();
        return RES_HANDLED;
    case EV_TICK:
        if ((HAL_GetTick() - me->arm_start_tick) >= RC_ARMING_MS) {
            return TRAN(st_operational);
        }
        return RES_HANDLED;
    default:
        return RES_SUPER;
    }
}

/* OPERATIONAL: Empfang laeuft; UART-Fehler werden hier fuer alle
 * Unterzustaende gezaehlt (Frame wurde im Receiver bereits verworfen). */
static RC_Result Operational_Handler(RC_Hsm *me, const RC_Event *e)
{
    switch (e->sig) {
    case EV_ENTRY:
        me->last_frame_tick = HAL_GetTick();
        RC_Receiver_Init();
        return RES_HANDLED;
    case EV_UART_ERROR:
        me->uart_errors++;
        return RES_HANDLED;
    default:
        return RES_SUPER;
    }
}

/* FAILSAFE: keine Verbindung -> alles neutral, LED blinkt. */
static RC_Result Failsafe_Handler(RC_Hsm *me, const RC_Event *e)
{
    switch (e->sig) {
    case EV_ENTRY:
        me->steer    = 0;
        me->throttle = 0;
        RC_PWM_Neutral();
        me->led_tick = HAL_GetTick();
        led_set(false);
        return RES_HANDLED;
    case EV_TICK:
        led_blink(me, LED_BLINK_FAILSAFE);
        return RES_HANDLED;
    case EV_FRAME_VALID:
        accept_frame(me, e);
        if (me->throttle > 0) return TRAN(st_driving);
        return TRAN(st_standby);
    default:
        return RES_SUPER;
    }
}

/* CONNECTED: Timeout-Ueberwachung gilt fuer STANDBY und DRIVING. */
static RC_Result Connected_Handler(RC_Hsm *me, const RC_Event *e)
{
    switch (e->sig) {
    case EV_ENTRY:
        led_set(true);
        return RES_HANDLED;
    case EV_TICK:
        if ((HAL_GetTick() - me->last_frame_tick) > RC_FAILSAFE_MS) {
            return TRAN(st_failsafe);
        }
        return RES_HANDLED;
    default:
        return RES_SUPER;
    }
}

/* STANDBY: verbunden, Gas = 0 -> Motoren aus, Lenkung folgt. */
static RC_Result Standby_Handler(RC_Hsm *me, const RC_Event *e)
{
    switch (e->sig) {
    case EV_ENTRY:
        apply_outputs(me->steer, 0);
        return RES_HANDLED;
    case EV_FRAME_VALID:
        accept_frame(me, e);
        if (me->throttle > 0) return TRAN(st_driving);
        apply_outputs(me->steer, 0);
        return RES_HANDLED;
    default:
        return RES_SUPER;
    }
}

/* DRIVING: Gas > 0 -> Motoren mit elektronischem Differential. */
static RC_Result Driving_Handler(RC_Hsm *me, const RC_Event *e)
{
    switch (e->sig) {
    case EV_ENTRY:
        apply_outputs(me->steer, me->throttle);
        return RES_HANDLED;
    case EV_FRAME_VALID:
        accept_frame(me, e);
        if (me->throttle <= 0) return TRAN(st_standby);
        apply_outputs(me->steer, me->throttle);
        return RES_HANDLED;
    default:
        return RES_SUPER;
    }
}

/* ERROR: sicherer Endzustand, verschluckt alle Events. */
static RC_Result Error_Handler_St(RC_Hsm *me, const RC_Event *e)
{
    switch (e->sig) {
    case EV_ENTRY:
        RC_PWM_Neutral();
        me->led_tick = HAL_GetTick();
        led_set(true);
        return RES_HANDLED;
    case EV_TICK:
        led_blink(me, LED_BLINK_ERROR);
        return RES_HANDLED;
    default:
        return RES_HANDLED;
    }
}

/* ========================================================================== */
/*  Oeffentliche API                                                          */
/* ========================================================================== */
void RC_HSM_Init(void)
{
    car.current = &st_top;
    (void)st_top.handler(&car, &ev_entry);
    hsm_enter_initial(&car);
}

void RC_HSM_Run(void)
{
    RC_Event e = { EV_TICK, 0, 0 };

    if (error_pending) {
        error_pending = false;
        e.sig = EV_ERROR;
        hsm_dispatch(&car, &e);
    }

    if (RC_Receiver_TakeUartError()) {
        e.sig = EV_UART_ERROR;
        hsm_dispatch(&car, &e);
    }

    if (RC_Receiver_PollFrame(&e.steer, &e.throttle)) {
        e.sig = EV_FRAME_VALID;
        hsm_dispatch(&car, &e);
    }

    e.sig = EV_TICK;
    hsm_dispatch(&car, &e);
}

void RC_HSM_RaiseError(void)
{
    error_pending = true;
}

const char *RC_HSM_StateName(void)
{
    return car.current->name;
}

bool RC_HSM_IsFailsafe(void)
{
    return !is_ancestor_or_self(&st_connected, car.current);
}
