/**
 ******************************************************************************
 * rc_battery.h
 *
 * Ueberwachung des 2S-LiPo ueber den Balancer-Stecker (JST-XH, 3-polig)
 ******************************************************************************
 */
#ifndef RC_BATTERY_H
#define RC_BATTERY_H

#include <stdint.h>
#include <stdbool.h>

void     RC_Battery_Init(void);       /* ADC1 + PA4/PA5 konfigurieren          */
void     RC_Battery_Task(void);       /* zyklisch aufrufen                     */
uint32_t RC_Battery_Cell1_mV(void);   /* Zelle 1 in Millivolt                  */
uint32_t RC_Battery_Cell2_mV(void);   /* Zelle 2 in Millivolt                  */
bool     RC_Battery_IsCritical(void); /* true = Motoren aus (bis zum Neustart) */

#endif /* RC_BATTERY_H */
