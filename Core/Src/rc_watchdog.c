/**
 ******************************************************************************
 * rc_watchdog.c
 *
 * Unabhaengiger Watchdog (IWDG) mit rund 250 ms Timeout.
 *
 * Takt: LSI (nominell 32 kHz) / 32 = 1 kHz -> 1 Zaehlschritt = 1 ms.
 * Der LSI ist ungenau, der Timeout schwankt daher um einige Prozent.
 *
 * Der Zugriff erfolgt direkt ueber die Register, weil der HAL-Treiber
 * stm32l4xx_hal_iwdg.c nicht Teil dieses Projekts ist.
 ******************************************************************************
 */

#include "main.h"
#include "rc_watchdog.h"
#include <stdint.h>

#define IWDG_KEY_START        0xCCCCU
#define IWDG_KEY_UNLOCK       0x5555U
#define IWDG_KEY_RELOAD       0xAAAAU
#define IWDG_PRESCALER_32     (IWDG_PR_PR_1 | IWDG_PR_PR_0)
#define IWDG_TIMEOUT_MS       250U
#define IWDG_UPDATE_WAIT_MS   50U     /* max. Wartezeit auf Registeruebernahme */

static uint32_t last_refresh_tick = 0;

void RC_Watchdog_Init(void)
{
    /* Bei angehaltenem Debugger nicht zuruecksetzen */
    __HAL_DBGMCU_FREEZE_IWDG();

    IWDG->KR  = IWDG_KEY_START;       /* startet auch den LSI */
    IWDG->KR  = IWDG_KEY_UNLOCK;
    IWDG->PR  = IWDG_PRESCALER_32;
    IWDG->RLR = IWDG_TIMEOUT_MS - 1U;

    uint32_t start = HAL_GetTick();
    while ((IWDG->SR & (IWDG_SR_PVU | IWDG_SR_RVU)) != 0U)
    {
        if ((HAL_GetTick() - start) > IWDG_UPDATE_WAIT_MS)
        {
            Error_Handler();
        }
    }

    IWDG->KR = IWDG_KEY_RELOAD;
    last_refresh_tick = HAL_GetTick();
}

/* Nur bedienen, wenn der System-Tick weiterlaeuft. Bleibt er stehen, kann
 * auch der Failsafe in rc_receiver.c nicht mehr ablaufen. */
void RC_Watchdog_Refresh(void)
{
    uint32_t now = HAL_GetTick();

    if (now != last_refresh_tick)
    {
        last_refresh_tick = now;
        IWDG->KR = IWDG_KEY_RELOAD;
    }
}
