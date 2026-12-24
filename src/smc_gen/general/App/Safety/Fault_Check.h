#ifndef FAULT_CHECK_H
#define FAULT_CHECK_H

#include "Config.h"

/* 폴트 분류 결과 (DRV8889 SPI 상태 비트) */
#define FAULT_RESULT_NONE        0U
#define FAULT_RESULT_SHORT       1U   /* OCP : 회로 단락                     */
#define FAULT_RESULT_OPEN        2U   /* OL  : 모터 에러                     */

void     FaultCheck_Sample(void);                /* 매 루프. App_HwCheck 에서 호출                    */
void     FaultCheck_OnMotorStart(void);          /* Motor_On() 에서 호출                              */
void     FaultCheck_OnMotorStop(void);           /* Motor_Off() 에서 호출                             */
void     FaultCheck_Clear(void);                 /* 드라이버 Fault 해제 펄스와 짝으로 분류 결과 초기화 */

uint8_t  FaultCheck_GetResult(void);             /* FAULT_RESULT_*                                    */
uint8_t  FaultCheck_IsFaultActive(void);         /* 1 = 구동 중 폴트 비트 확정 (스톨 판정 중지용)     */
uint8_t  FaultCheck_IsPinLowWhileStopped(void);  /* DRV8889 는 항상 0 (DRV8434A 와 이름 맞춤)        */
uint16_t FaultCheck_GetLatency(void);            /* 실측용 : 구동 시작 ~ 폴트 검출 시간 [ms]          */
uint16_t FaultCheck_GetBatteryAdc(void);         /* 실측용 : 폴트 순간 배터리 ADC                     */

#endif
