/**
 ******************************************************************************
 * rc_hsm.h
 *
 * Hierarchische Zustandsmaschine (HSM) fuer das RC-Car (STM32L432KB).
 *
 * Zustandsbaum:
 *
 *   TOP                       EV_ERROR -> ERROR (aus jedem Zustand)
 *   ├─ INIT                   entry: PWM initialisieren, LED aus
 *   │   └─ ARMING             entry: Neutral; nach 3 s -> OPERATIONAL
 *   ├─ OPERATIONAL            entry: Receiver starten; EV_UART_ERROR zaehlen
 *   │   ├─ FAILSAFE           entry: Neutral, LED blinkt 2 Hz
 *   │   │                     EV_FRAME_VALID -> STANDBY oder DRIVING
 *   │   └─ CONNECTED          entry: LED an; Timeout 500 ms -> FAILSAFE
 *   │       ├─ STANDBY        Gas = 0, nur Lenkung aktiv
 *   │       └─ DRIVING        Gas > 0, Lenkung + elektronisches Diff.
 *   └─ ERROR                  entry: Neutral, LED blinkt 5 Hz, Endzustand
 *
 * Einbindung:
 *   1. RC_HSM_Init() nach HAL_Init()/SystemClock_Config()/MX_GPIO_Init()
 *   2. RC_HSM_Run() zyklisch in der Hauptschleife aufrufen
 ******************************************************************************
 */
#ifndef RC_HSM_H
#define RC_HSM_H

#include <stdint.h>
#include <stdbool.h>

/* ------------------------- Ereignisse ------------------------------------ */
typedef enum {
    EV_ENTRY = 0,       /* intern: Zustand wird betreten                    */
    EV_EXIT,            /* intern: Zustand wird verlassen                   */
    EV_TICK,            /* jeder Durchlauf von RC_HSM_Run()                 */
    EV_FRAME_VALID,     /* gueltiges Frame "S:<s>,T:<t>" empfangen          */
    EV_UART_ERROR,      /* UART-Fehler (Overrun, Framing, ...)              */
    EV_ERROR            /* schwerer Fehler -> ERROR                         */
} RC_Signal;

typedef struct {
    RC_Signal sig;
    int8_t    steer;    /* nur bei EV_FRAME_VALID gueltig: -100 ... +100    */
    int8_t    throttle; /* nur bei EV_FRAME_VALID gueltig:    0 ... +100    */
} RC_Event;

/* ------------------------- Oeffentliche API ------------------------------ */
void        RC_HSM_Init(void);          /* Startzustand INIT/ARMING betreten  */
void        RC_HSM_Run(void);           /* Events einsammeln und verteilen    */
void        RC_HSM_RaiseError(void);    /* Fehler melden (z. B. aus Modulen)  */

const char *RC_HSM_StateName(void);     /* aktueller Blattzustand (Debug)     */
bool        RC_HSM_IsFailsafe(void);    /* true = keine aktive Verbindung     */

#endif /* RC_HSM_H */
