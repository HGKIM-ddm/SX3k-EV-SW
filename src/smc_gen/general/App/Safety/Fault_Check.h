#ifndef FAULT_CHECK_H
#define FAULT_CHECK_H

#include "Config.h"

/* nFAULT 분류 결과 */
#define FAULT_RESULT_NONE        0U
#define FAULT_RESULT_SHORT       1U   /* 구동 시작 후 20ms 이내 nFAULT : 단락 (OCP) */
#define FAULT_RESULT_OPEN        2U   /* 구동 시작 후 20ms 이후 nFAULT : 단선 (OL)  */

void     FaultCheck_Sample(void);                /* 매 루프. App_HwCheck 에서 호출                    */
void     FaultCheck_OnMotorStart(void);          /* Motor_On() 에서 호출                              */
void     FaultCheck_OnMotorStop(void);           /* Motor_Off() 에서 호출                             */
void     FaultCheck_Clear(void);                 /* 드라이버 Fault 해제 펄스와 짝으로 분류 결과 초기화 */

uint8_t  FaultCheck_GetResult(void);             /* FAULT_RESULT_*                                    */
uint8_t  FaultCheck_IsFaultActive(void);         /* 1 = 구동 중 nFAULT Low 확정 (스톨 판정 중지용)     */
uint8_t  FaultCheck_IsPinLowWhileStopped(void);  /* 1 = 정지 상태에서 nFAULT Low (과열 등 자동 복귀형) */
uint16_t FaultCheck_GetLatency(void);            /* 실측용 : nFAULT 지연시간 [ms]                     */
uint16_t FaultCheck_GetBatteryAdc(void);         /* 실측용 : 폴트 순간 배터리 ADC                     */

#endif
