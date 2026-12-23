#ifndef LDC_CHECK_H
#define LDC_CHECK_H

#include "Config.h"

/* 시동 신호(LDCRdy) 상태 (값이 LDC_ON 이상이면 시동 ON + 500ms 를 한 번 거친 상태) */
#define LDC_OFF                       0U   /* 리셋 후 시동이 한 번도 안 켜짐 : Initial value, 명령 무시   */
#define LDC_ON_WAIT                   1U   /* 시동 ON, 500ms 전 : 에러 진단 안 함                          */
#define LDC_ON                        2U   /* 시동 ON, 500ms 지남 : 에러 진단 + LIMP HOME                 */
#define LDC_OFF_COMMAND_ACCEPT        3U   /* 시동 OFF 후 300ms 전 : 명령 수행                             */
#define LDC_OFF_COMMAND_IGNORE        4U   /* 시동 OFF 후 300ms 지남 : 명령 무시, 구동 끝나면 위치 백업  */

#define LDC_ON_ERROR_CHECK_TIME       500U /* ms. 시동 ON 후 이 시간 지나면 에러 진단 (사양 3.6 / 5.5) */
#define LDC_OFF_COMMAND_IGNORE_TIME   300U /* ms. 시동 OFF 후 이 시간 지나면 명령 무시 (사양 5.3.11)  */

void    LdcCheck_Update(void);                  /* 매 루프. App_HwCheck 에서 호출                          */
void    LdcCheck_ResetLdcOn(void);              /* 리셋 없는 Wake : 500ms 타이머 0 → 다시 500ms 대기     */
uint8_t LdcCheck_GetState(void);                /* LDC_OFF / LDC_ON_WAIT / LDC_ON / LDC_OFF_COMMAND_*      */
uint8_t LdcCheck_IsErrorCheckStart(void);       /* 1 = 시동 ON 후 500ms 지남 (Wake 전까지 유지)           */

#endif
