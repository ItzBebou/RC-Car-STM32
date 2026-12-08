/**
 ******************************************************************************
 * rc_receiver.h
 *
 * Empfang der Steuerbefehle vom HM-10 (BLE-UART) ueber USART1
 * (PA9 = TX, PA10 = RX) auf dem STM32L432KB.
 ******************************************************************************
 */
#ifndef RC_RECEIVER_H
#define RC_RECEIVER_H

#include <stdint.h>
#include <stdbool.h>

/* Reine Ereignisquelle fuer die HSM (rc_hsm.c): kein Failsafe, keine PWM. */
void RC_Receiver_Init(void);     /* USART1 + Interrupt konfigurieren        */

/* true = neues gueltiges Frame; steer -100 ... +100, throttle -100 ... +100 */
bool RC_Receiver_PollFrame(int8_t *steer, int8_t *throttle);

/* true = seit dem letzten Aufruf ist ein UART-Fehler aufgetreten           */
bool RC_Receiver_TakeUartError(void);

#endif /* RC_RECEIVER_H */
