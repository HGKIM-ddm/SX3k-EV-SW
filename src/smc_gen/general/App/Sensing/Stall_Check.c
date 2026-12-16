#include "Stall_Check.h"

/***********************************************************************************************************************
 * MCU assisted Stall Detection  (DRV8434A-Q1 / SLOSEC6 Table 6-6)
 *
 *  드라이버는 스톨을 감지해도 출력을 끊지 않는다 (Table 6-7 : STALL = Report Only,
 *  H-Bridge / Indexer 모두 Operating). 모터를 세우는 주체는 전적으로 MCU다.
 *
 *  구성 :
 *    STL_MODE = GND      → TRQ_CNT 핀이 토크카운트 아날로그 전압 출력
 *    STL_REP  = MCU Low  → 드라이버 자체 스톨보고 차단 (데이터시트 요구사항)
 *                          nFAULT 는 OCP / OL 전용으로 남는다
 *    ENABLE   = Hi-Z     → 토크카운트 x8 스케일링
 *
 *  임계값은 SW 변수로만 관리한다. 드라이버 학습값(중간값)을 그대로 쓰면
 *  토크카운트가 바닥까지 떨어질 때까지 기다리게 되므로 그보다 위에서 자른다.
 *
 *  ※ 12bit ADC / AVREFH 5.0V 기준 → 819 counts / V
 **********************************************************************************************************************/
static uint16_t current_stall_th = STALL_TH;

/* 차속 구간별 스톨 임계값 (풍압 ∝ 차속² 기준) */
static const uint8_t  stall_th_speed_table[STALL_TH_TABLE_SIZE] = {60U, 90U, 120U, 150U, 180U};
static const uint16_t stall_th_value_table[STALL_TH_TABLE_SIZE] = {677U, 603U, 500U, 364U, 200U};

/***********************************************************************************************************************
 * Function Name: StallCheck_GetSpeedStallTh
 * Description  : 차속 구간에 해당하는 스톨 임계값을 구한다. 테이블 첫 차속 미만은 STALL_TH.
 * Arguments    : speed - 차속 (km/h)
 * Return Value : 스톨 임계값 (ADC count)
 ***********************************************************************************************************************/
static uint16_t StallCheck_GetSpeedStallTh(unsigned int speed)
{
    uint8_t  index;
    uint16_t stall_th = STALL_TH;

    for (index = 0U; index < STALL_TH_TABLE_SIZE; index++)
    {
        if (speed >= stall_th_speed_table[index])
        {
            stall_th = stall_th_value_table[index];
        }
    }

    return stall_th;
}

/***********************************************************************************************************************
 * Function Name: StallCheck_ChangeStallTh
 * Description  : 차속에 따라 SW 스톨 임계값을 선택한다.
 *                정지 중에만 갱신하고, 구동 중에는 고정한다.
 * Called By    : ADC_TrqCountSample (2 ms 주기, 모터 정지 여부와 무관하게 호출)
 ***********************************************************************************************************************/
void StallCheck_ChangeStallTh(void)
{
    unsigned int speed = CR_Mcu_VehSpdInt_Kph;

    /* 구동 중 임계값 변경 방지 */
    if (motor_start == ON)
    {
        return;
    }

    if (speed == ERROR_SPEED)
    {
        speed = 0U;
    }
    //현재 stall_th 값
    current_stall_th = StallCheck_GetSpeedStallTh(speed);
}

/***********************************************************************************************************************
 * Function Name: StallCheck_GetStallTh
 * Description  : 현재 적용중인 SW 스톨 임계값 (디버깅 / LIN 진단용)
 ***********************************************************************************************************************/
uint16_t StallCheck_GetStallTh(void)
{
    return current_stall_th;
}

/***********************************************************************************************************************
 * Function Name: Stall_Check
 * Description  : 토크카운트 이동평균값과 SW 임계값을 비교하여 스톨을 판정한다.
 * Called By    : ADC_TrqCountSample (2 ms 주기)
 *
 *  확정시간 = 필터 8 ms + (cumulative_stall_count x 2 ms)
 ***********************************************************************************************************************/
void Stall_Check(void)
{
    if ((motor_start == ON)
        && (AAF_Maximum_Torque_Test_Mode == OFF)
        && (trq_cnt_valid == 1U)
        && (G_Timer1ms.StallTime >= STALL_CHK_WAIT_TIME))
    {
        if (trq_cnt_avg <= (unsigned int)current_stall_th)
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

