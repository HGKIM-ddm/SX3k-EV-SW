#ifndef FAULT_CHECK_H
#define FAULT_CHECK_H

#include "Config.h"

/* nFAULT 판정 결과 */
#define FAULT_REASON_NONE       (0U)
#define FAULT_REASON_SHORT      (1U)   /* OCP  */
#define FAULT_REASON_OPEN       (2U)   /* OL   */
#define FAULT_REASON_OVERTEMP   (3U)   /* OTSD */
#define FAULT_REASON_VOLT       (4U)   /* 전압 이상 */
#define FAULT_REASON_UNKNOWN    (5U)   /* 판정 불가 */

void         FaultCheck_Sample(void);          /* App_HwCheck 에서 호출 */
void         FaultCheck_OnMotorStart(void);    /* Motor_On() 에서 호출              */
void         FaultCheck_OnMotorStop(void);     /* Motor_Off() 에서 호출             */
void         FaultCheck_Clear(void);

unsigned int FaultCheck_GetOverCurrent(void);  /* OVER_CURRENT(0x800) / NO_ERROR   */
unsigned int FaultCheck_GetOpenLoad(void);     /* MOTOR_FAULT (0x100) / NO_ERROR   */
uint16_t     FaultCheck_GetLatency(void);      /* 실측용 : nFAULT 지연시간 [ms]     */
uint16_t     FaultCheck_GetBatteryAdc(void);   /* 실측용 : 폴트 순간 배터리 ADC     */
uint8_t      FaultCheck_IsFaultActive(void);   /* 1 = nFAULT Low 확정 상태          */

uint8_t      FaultCheck_IsDeciding(void);
uint8_t      FaultCheck_IsHold(void);
uint8_t      FaultCheck_GetHoldReason(void);
uint8_t      FaultCheck_GetLastReason(void);
uint8_t      FaultCheck_IsVoltOk(void);
void         FaultCheck_ReleaseHold(void);

#endif
