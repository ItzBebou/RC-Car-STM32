/**
 ******************************************************************************
 * rc_watchdog.h
 *
 * Unabhaengiger Watchdog (IWDG) fuer das RC-Car.
 * Haengt die Firmware, laufen die PWM-Signale in Hardware weiter und der
 * Failsafe greift nicht mehr. Der Watchdog setzt den Controller dann zurueck.
 ******************************************************************************
 */
#ifndef RC_WATCHDOG_H
#define RC_WATCHDOG_H

void RC_Watchdog_Init(void);      /* erst NACH RC_PWM_ArmESCs() aufrufen     */
void RC_Watchdog_Refresh(void);   /* einmal pro Hauptschleifen-Durchlauf     */

#endif /* RC_WATCHDOG_H */
