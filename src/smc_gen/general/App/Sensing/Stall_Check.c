#include "Stall_Check.h"
#include "Service.h"

/***********************************************************************************************************************
 * Stall Detection  (DRV8889A-Q1 내장 스톨 검출)
 *
 *  드라이버가 TRQ_COUNT 를 STALL_TH 와 비교해 STL 비트를 세운다 (STL_REP = OFF : nFAULT 미보고).
 *  MCU 는 SPI 로 읽은 STL 비트를 누적해서 스톨을 판정한다.
 *  임계값은 CTRL6(STALL_TH) 레지스터에 쓴다. 차속별 임계값은 적용하지 않는다.
 **********************************************************************************************************************/
static uint8_t current_stall_th = STALL_TH;
static uint8_t prev_stall_th    = 0xFFU;     /* 마지막으로 CTRL6 에 쓴 값 (0xFF = 다음에 무조건 쓰기) */

/***********************************************************************************************************************
 * Function Name: StallCheck_ChangeStallTh
 * Description  : 동작 상태에 따라 스톨 임계값을 고르고, 바뀔 때만 CTRL6 에 쓴다.
 *                위치 초기화 / Sleep 최종 구동 / FS / LIMP HOME / 안티핀치 : INIT_STALL_TH, 그 외 : STALL_TH_NORMAL_VOLTAGE
 * Called By    : Spi_Check (SPI 데이터 처리 시)
 ***********************************************************************************************************************/
void StallCheck_ChangeStallTh(void)
{
    uint8_t stall_th;

    if ((aaf_step == AAF_INITIALIZATION) ||
        (sleep_step >= 3U) ||
        (fail_safety_flag == ON) ||
        (LIMP_HOME_step > 0U) ||
        (antipinch_action_on == ON))
    {
        stall_th = INIT_STALL_TH;
    }
    else
    {
        stall_th = STALL_TH_NORMAL_VOLTAGE;
    }

    if (stall_th != prev_stall_th)          /* 값이 바뀔 때만 SPI 쓰기 */
    {
        Drv8889_WriteCtrl6(stall_th);
        prev_stall_th    = stall_th;
        current_stall_th = stall_th;
    }
}

/***********************************************************************************************************************
 * Function Name: StallCheck_ResetStallTh
 * Description  : 드라이버 레지스터를 다시 설정한 뒤 호출 : 다음 판정 때 CTRL6 을 다시 쓴다
 * Called By    : Motor_Wakeup
 ***********************************************************************************************************************/
void StallCheck_ResetStallTh(void)
{
    prev_stall_th = 0xFFU;
}

/***********************************************************************************************************************
 * Function Name: StallCheck_GetStallTh
 * Description  : 현재 CTRL6 에 쓴 스톨 임계값
 ***********************************************************************************************************************/
uint16_t StallCheck_GetStallTh(void)
{
    return (uint16_t)current_stall_th;
}

/***********************************************************************************************************************
 * Function Name: Stall_Check
 * Description  : STL 비트가 cumulative_stall_count 번 연속이면 스톨 확정
 * Called By    : Spi_Check (SPI 데이터 처리 시, nFAULT 계열 폴트가 없을 때만)
 ***********************************************************************************************************************/
void Stall_Check(void)
{
    if ((motor_start == ON)
        && (AAF_Maximum_Torque_Test_Mode == OFF)
        && (G_Timer1ms.Stall >= STALL_CHK_WAIT_TIME))
    {
        if (Drv8889_IsStallBitSet() != 0U)
        {
            stall_count++;

            if (stall_count >= cumulative_stall_count)
            {
                motor_stall_flag = MOTOR_STALL;
                stall_count      = cumulative_stall_count;
            }
        }
        else
        {
            stall_count = 0U;
        }
    }
    else
    {
        stall_count = 0U;
    }
}
