#ifndef VOLTAGE_CHECK_H
#define VOLTAGE_CHECK_H

#include "Config.h"

/* 배터리 전압 상태 (사양 5.4 / 5.5.1 / 5.5.2, 표 5-10) */
#define VOLT_NORMAL               0U   /* 9 ~ 16V                                     */
#define VOLT_LOW_HYSTERESIS       1U   /* 8.5 ~ 9V   : 저전압 확정 전                  */
#define VOLT_LOW_CHECKING_OPEN    2U   /* 8.5V 이하  : 3초 판정 중                     */
#define VOLT_LOW_OPEN             3U   /* 7 ~ 9V     : 저전압 확정, Open 시도 (9V 해제) */
#define VOLT_LOW_STOP             4U   /* 7V 이하    : 즉시 정지                       */
#define VOLT_HIGH_HYSTERESIS      5U   /* 16 ~ 16.5V : 고전압 확정 전                  */
#define VOLT_HIGH_CHECKING_OPEN   6U   /* 16.5V 이상 : 3초 판정 중                     */
#define VOLT_HIGH_OPEN            7U   /* 16 ~ 18V   : 고전압 확정, Open 시도 (16V 해제) */
#define VOLT_HIGH_STOP            8U   /* 18V 이상   : 즉시 정지                       */

void    VoltageCheck_Update(void);              /* 매 루프. App_HwCheck 에서 ADC_GetStatus 다음에 호출 */
uint8_t VoltageCheck_GetState(void);            /* VOLT_*                                             */
uint8_t VoltageCheck_IsNormal(void);            /* 1 = VOLT_NORMAL (9 ~ 16V, 고장 진단 전압 범위)     */
uint8_t VoltageCheck_IsLow(void);               /* 1 = 저전압 확정 (LOW_OPEN / LOW_STOP)              */
uint8_t VoltageCheck_IsHigh(void);              /* 1 = 고전압 확정 (HIGH_OPEN / HIGH_STOP)            */
uint8_t VoltageCheck_IsStopRequired(void);      /* 1 = 즉시 정지 (7V 이하 / 18V 이상)                 */

#endif
