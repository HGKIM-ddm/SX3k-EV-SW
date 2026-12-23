#ifndef ERROR_CHECK_H
#define ERROR_CHECK_H

#include "Config.h"
#include "Limp_Home.h"

void    Error_Check(void);             /* 매 루프. App_HwCheck 마지막에 호출 (고장 진단 FSM)       */
void    Error_SendInitialValue(void);  /* 모터 정지 + Initial value 송신 (Position 0x07, During) */
uint8_t Error_HasFaultHistory(void);   /* 1 = 이번 D/C 에 회로 단락 / 모터 에러 검출 이력           */
void    Error_ResetFaultCount(void);   /* 위치 초기화 정상 완료 : 회로 단락 / 모터 에러 횟수 초기화 */
void    Error_ResetDriveCycle(void);   /* 새 D/C (리셋 없는 Wake) : 확정 고장 해제, 재진단         */

#endif
