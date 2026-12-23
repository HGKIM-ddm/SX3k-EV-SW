#include "Fault_Check.h"
#include "Service.h"

static uint8_t  prev_fault_low       = 0U;                  /* 1 = 직전까지 nFAULT Low 확정  */
static uint8_t  fault_debounce_count = 0U;                  /* 디바운스 카운터                 */
static uint8_t  fault_result_set     = 0U;                  /* 1 = 이번 구동 분류 결과 확정    */
static uint8_t  fault_result         = FAULT_RESULT_NONE;   /* FAULT_RESULT_*                  */
static uint16_t fault_latency_ms     = 0U;
static uint16_t fault_battery_adc    = 0U;

/***********************************************************************************************************************
 * Function Name: FaultCheck_OnMotorStart
 * Description  : 모터 인에이블 시점 기준시각을 잡는다.
 * Called By    : Motor_On()
 ***********************************************************************************************************************/
void FaultCheck_OnMotorStart(void)
{
    prev_fault_low       = 0U;
    fault_debounce_count = 0U;

    G_Timer1ms.MotorRun             = 0U;
    G_Timer1msFlag.MotorRunFlag = 1U;
}

/***********************************************************************************************************************
 * Function Name: FaultCheck_OnMotorStop
 * Description  : 경과시간 타이머 정지.
 * Called By    : Motor_Off()
 ***********************************************************************************************************************/
void FaultCheck_OnMotorStop(void)
{
    prev_fault_low       = 0U;
    fault_debounce_count = 0U;

    G_Timer1msFlag.MotorRunFlag = 0U;
    G_Timer1ms.MotorRun             = 0U;
}

/***********************************************************************************************************************
 * Function Name: FaultCheck_Clear
 * Description  : 분류 결과 초기화. Drv8434a_FaultClear() 와 짝으로 호출한다.
 * Called By    : Error_Check (재시도)
 ***********************************************************************************************************************/
void FaultCheck_Clear(void)
{
    fault_result         = FAULT_RESULT_NONE;
    fault_result_set     = 0U;
    prev_fault_low       = 0U;
    fault_debounce_count = 0U;
}

uint8_t FaultCheck_GetResult(void)
{
    return fault_result;
}

uint8_t FaultCheck_IsFaultActive(void)
{
    return prev_fault_low;      /* 1 = nFAULT Low 확정 상태 */
}

/***********************************************************************************************************************
 * Function Name: FaultCheck_IsPinLowWhileStopped
 * Description  : 정지 상태에서 nFAULT Low. 해제 펄스 후에도 유지되면 과열(OTSD) 등 자동 복귀형 Fault.
 * Called By    : Error_Check (재시도 재판정)
 ***********************************************************************************************************************/
uint8_t FaultCheck_IsPinLowWhileStopped(void)
{
    if (motor_start == ON)
    {
        return 0U;
    }

    return Drv8434a_IsFault();
}

uint16_t FaultCheck_GetLatency(void)
{
    return fault_latency_ms;
}

uint16_t FaultCheck_GetBatteryAdc(void)
{
    return fault_battery_adc;
}

/***********************************************************************************************************************
 * Function Name: FaultCheck_Sample
 * Description  : nFAULT 하강에지를 감시하고 지연시간으로 원인을 분류한다.
 *                - 하강에지 확정(prev_fault_low) : 전압과 무관하게 갱신 (Adc_Check 의 스톨 판정 중지에 사용)
 *                - 단락/단선 분류 : 진단 전압 범위(9~16V)에서만 (사양 5.5.7.3 / 5.5.8).
 *                  범위 밖 nFAULT 는 분류 안 함 (모터 정지는 Error_StopOnFaultOutOfRange).
 * Called By    : App_HwCheck
 *
 *  ※ 지연시간에는 디바운스 FAULT_DEBOUNCE_COUNT(=2 ms) 가 포함된다.
 *    경계 20 ms(FAULT_SHORT_OPEN_BOUNDARY) 대비 무시 가능한 크기다.
 ***********************************************************************************************************************/
void FaultCheck_Sample(void)
{
    uint8_t fault_pin_low;

    /* 정지/홀딩 구간은 평가하지 않는다 (전기각 0/90/180/270 도 OL 오검출 방지) */
    if (motor_start != ON)
    {
        prev_fault_low       = 0U;
        fault_debounce_count = 0U;
        return;
    }

    fault_pin_low = Drv8434a_IsFault();     /* 1 = nFAULT Low = 폴트 */

    if (fault_pin_low == 0U)
    {
        fault_debounce_count = 0U;
        prev_fault_low       = 0U;
        return;
    }

    if (prev_fault_low == 1U)               /* 이미 확정한 Low 가 유지 중 : 중복 처리 방지 */
    {
        return;
    }

    fault_debounce_count++;

    if (fault_debounce_count < FAULT_DEBOUNCE_COUNT)
    {
        return;
    }

    prev_fault_low = 1U;                    /* 하강에지 확정 : 스톨 판정 중지 (전압 무관) */

    if (fault_result_set == 1U)             /* 이번 사이클에서 이미 분류함 */
    {
        return;
    }

    /* 단락/단선 분류는 진단 전압 범위(9~16V)에서만 */
    if (VoltageCheck_IsNormal() == 0U)
    {
        return;
    }

    fault_result_set  = 1U;
    fault_latency_ms  = (uint16_t)G_Timer1ms.MotorRun;
    fault_battery_adc = (uint16_t)bat_adc;  /* 폴트 순간 ADC (평균 아님) */

    if (fault_latency_ms < FAULT_SHORT_OPEN_BOUNDARY)
    {
        fault_result = FAULT_RESULT_SHORT;       /* tOCP 2 us  : 즉시 → 단락  */
    }
    else
    {
        fault_result = FAULT_RESULT_OPEN;        /* tOL 65 ms  : 지연 → 단선  */
    }
}
