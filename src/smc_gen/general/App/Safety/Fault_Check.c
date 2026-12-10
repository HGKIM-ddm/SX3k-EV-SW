#include "Fault_Check.h"
#include "Service.h"

/* nFAULT 원인 판정 (DRV8434A)
 *  출력 OFF 10~15ms (펄스 전) / nSLEEP 펄스 / 17~22ms (펄스 후)
 *  펄스 전 High              : OCP  → 단락
 *  펄스 전 Low , 펄스 후 High : OL   → 단선
 *  펄스 전 Low , 펄스 후 Low  : OTSD → 과열 (보류)
 *  전압 이상 / 그 외          : 보류
 */

#define FAULT_STEP_IDLE           (0U)
#define FAULT_STEP_BEFORE_PULSE   (1U)
#define FAULT_STEP_AFTER_PULSE    (2U)

#define FAULT_SEEN_LOW            (0x01U)
#define FAULT_SEEN_HIGH           (0x02U)

static uint8_t      fault_low_confirmed  = 0U;   /* 1 = nFAULT Low 확정 */
static uint8_t      fault_debounce_count = 0U;
static uint8_t      fault_decided        = 0U;   /* 1 = 판정 완료 (Clear 전까지) */

static unsigned int fault_over_current = NO_ERROR;
static unsigned int fault_open_load    = NO_ERROR;
static uint16_t     fault_latency_ms   = 0U;
static uint16_t     fault_battery_adc  = 0U;

static uint8_t      fault_decision_step   = FAULT_STEP_IDLE;
static uint8_t      fault_before_pulse    = 0U;
static uint8_t      fault_after_pulse     = 0U;
static uint8_t      fault_volt_error      = 0U;
static uint8_t      fault_motor_restarted = 0U;
static uint8_t      fault_last_reason     = FAULT_REASON_NONE;
static uint8_t      fault_hold            = 0U;
static uint8_t      fault_hold_reason     = FAULT_REASON_NONE;

/***********************************************************************************************************************
 * Function Name: FaultCheck_OnMotorStart
 * Description  : 모터 인에이블 시점 기준시각을 잡는다.
 * Called By    : Motor_On()
 ***********************************************************************************************************************/
void FaultCheck_OnMotorStart(void)
{
    fault_low_confirmed  = 0U;
    fault_debounce_count = 0U;

    G_Timer1ms.MotorRunTime         = 0U;
    G_Timer1msFlag.MotorRunTimeFlag = 1U;
}

/***********************************************************************************************************************
 * Function Name: FaultCheck_OnMotorStop
 * Description  : 경과시간 타이머 정지.
 * Called By    : Motor_Off()
 ***********************************************************************************************************************/
void FaultCheck_OnMotorStop(void)
{
    fault_low_confirmed  = 0U;
    fault_debounce_count = 0U;

    G_Timer1msFlag.MotorRunTimeFlag = 0U;
    G_Timer1ms.MotorRunTime         = 0U;
}

/***********************************************************************************************************************
 * Function Name: FaultCheck_Clear
 * Description  : 판정 결과 초기화 (보류 상태 제외)
 ***********************************************************************************************************************/
void FaultCheck_Clear(void)
{
    fault_over_current   = NO_ERROR;
    fault_open_load      = NO_ERROR;
    fault_decided        = 0U;
    fault_low_confirmed  = 0U;
    fault_debounce_count = 0U;
}

unsigned int FaultCheck_GetOverCurrent(void)
{
    return fault_over_current;
}

unsigned int FaultCheck_GetOpenLoad(void)
{
    return fault_open_load;
}

uint16_t FaultCheck_GetLatency(void)
{
    return fault_latency_ms;
}

uint16_t FaultCheck_GetBatteryAdc(void)
{
    return fault_battery_adc;
}

uint8_t FaultCheck_IsFaultActive(void)
{
    return fault_low_confirmed;   /* 1 = nFAULT Low 확정 상태 */
}

uint8_t FaultCheck_IsDeciding(void)
{
    return (fault_decision_step != FAULT_STEP_IDLE) ? 1U : 0U;
}

uint8_t FaultCheck_IsHold(void)
{
    return fault_hold;
}

uint8_t FaultCheck_GetHoldReason(void)
{
    return fault_hold_reason;
}

uint8_t FaultCheck_GetLastReason(void)
{
    return fault_last_reason;
}

/***********************************************************************************************************************
 * Function Name: FaultCheck_IsVoltOk
 * Description  : 판정 가능한 전압 상태 확인 (NRST, 과·저전압, 순시 9~16V)
 ***********************************************************************************************************************/
uint8_t FaultCheck_IsVoltOk(void)
{
    uint8_t volt_normal = 1U;   /* 1 = 정상 */

    if (lin_nrst_low_flag == ON)
    {
        volt_normal = 0U;
    }
    else if ((AAFx_Low_Volt == UNDER_VOLTAGE) || (AAFx_Over_Volt == OVER_VOLTAGE))
    {
        volt_normal = 0U;
    }
    else if ((Under_Voltage_Deceted != 0U) || (Over_Voltage_Deceted != 0U))
    {
        volt_normal = 0U;
    }
    else if ((bat_adc < ADC_UNDER_VOLTAGE_9V) || (bat_adc > ADC_OVER_VOLTAGE_16V))
    {
        volt_normal = 0U;
    }
    else
    {
        /* 1 = 정상 */
    }

    return volt_normal;
}

/***********************************************************************************************************************
 * Function Name: FaultCheck_ReleaseHold
 * Description  : 보류 해제
 ***********************************************************************************************************************/
void FaultCheck_ReleaseHold(void)
{
    fault_hold        = 0U;
    fault_hold_reason = FAULT_REASON_NONE;

    FaultCheck_Clear();
}

/***********************************************************************************************************************
 * Function Name: FaultCheck_StartDecision
 * Description  : 출력 OFF 후 판정 시작
 ***********************************************************************************************************************/
static void FaultCheck_StartDecision(void)
{
    Motor_Off();

    fault_before_pulse    = 0U;
    fault_after_pulse     = 0U;
    fault_motor_restarted = 0U;
    fault_volt_error      = (FaultCheck_IsVoltOk() == 1U) ? 0U : 1U;

    G_Timer1ms.FaultDecision         = 0U;
    G_Timer1msFlag.FaultDecisionFlag = 1U;

    fault_decision_step = FAULT_STEP_BEFORE_PULSE;
}

/***********************************************************************************************************************
 * Function Name: FaultCheck_FinishDecision
 * Description  : 판정
 ***********************************************************************************************************************/
static void FaultCheck_FinishDecision(void)
{
    uint8_t reason;

    G_Timer1msFlag.FaultDecisionFlag = 0U;
    G_Timer1ms.FaultDecision         = 0U;
    fault_decision_step              = FAULT_STEP_IDLE;

    if (fault_volt_error == 1U)
    {
        reason = FAULT_REASON_VOLT;
    }
    else if (fault_motor_restarted == 1U)
    {
        reason = FAULT_REASON_UNKNOWN;
    }
    else if (fault_before_pulse == FAULT_SEEN_HIGH)
    {
        reason = (fault_latency_ms < FAULT_SHORT_MAX_LATENCY) ? FAULT_REASON_SHORT : FAULT_REASON_UNKNOWN;
    }
    else if (fault_before_pulse == FAULT_SEEN_LOW)
    {
        if (fault_after_pulse == FAULT_SEEN_HIGH)
        {
            reason = (fault_latency_ms >= FAULT_OPEN_MIN_LATENCY) ? FAULT_REASON_OPEN : FAULT_REASON_UNKNOWN;
        }
        else if (fault_after_pulse == FAULT_SEEN_LOW)
        {
            reason = FAULT_REASON_OVERTEMP;
        }
        else
        {
            reason = FAULT_REASON_UNKNOWN;
        }
    }
    else
    {
        reason = FAULT_REASON_UNKNOWN;
    }

    fault_last_reason = reason;

    switch (reason)
    {
    case FAULT_REASON_SHORT:
        fault_over_current   = OVER_CURRENT;
        motor_Open_chk_count = 0U;
        break;

    case FAULT_REASON_OPEN:
        fault_open_load       = MOTOR_FAULT;
        motor_Short_chk_count = 0U;
        break;

    default:
        motor_Short_chk_count = 0U;
        motor_Open_chk_count  = 0U;

        fault_hold        = 1U;
        fault_hold_reason = reason;
        break;
    }
}

/***********************************************************************************************************************
 * Function Name: FaultCheck_DuringDecision
 * Description  : 판정 진행
 ***********************************************************************************************************************/
static void FaultCheck_DuringDecision(void)
{
    unsigned int elapsed_ms = G_Timer1ms.FaultDecision;

    /* 판정 중 재구동 시 무효 */
    if (motor_start == ON)
    {
        Motor_Off();
        fault_motor_restarted = 1U;
    }

    if (FaultCheck_IsVoltOk() == 0U)
    {
        fault_volt_error = 1U;
    }

    switch (fault_decision_step)
    {
    case FAULT_STEP_BEFORE_PULSE:
        if (elapsed_ms >= FAULT_PULSE_TIME)
        {
            Drv8434a_FaultClear();
            fault_decision_step = FAULT_STEP_AFTER_PULSE;
        }
        else if (elapsed_ms >= FAULT_BEFORE_PULSE_START)
        {
            fault_before_pulse |= (Drv8434a_IsFault() == 1U) ? FAULT_SEEN_LOW : FAULT_SEEN_HIGH;
        }
        else
        {
            /* wait */
        }
        break;

    case FAULT_STEP_AFTER_PULSE:
        if (elapsed_ms >= FAULT_AFTER_PULSE_END)
        {
            FaultCheck_FinishDecision();
        }
        else if (elapsed_ms >= FAULT_AFTER_PULSE_START)
        {
            fault_after_pulse |= (Drv8434a_IsFault() == 1U) ? FAULT_SEEN_LOW : FAULT_SEEN_HIGH;
        }
        else
        {
            /* wait */
        }
        break;

    default:
        fault_decision_step              = FAULT_STEP_IDLE;
        G_Timer1msFlag.FaultDecisionFlag = 0U;
        break;
    }
}

/***********************************************************************************************************************
 * Function Name: FaultCheck_Sample
 * Description  : nFAULT 감시
 ***********************************************************************************************************************/
void FaultCheck_Sample(void)
{
    uint8_t nfault_low;

    if (fault_decision_step != FAULT_STEP_IDLE)
    {
        FaultCheck_DuringDecision();
        return;
    }

    /* 보류 중 구동 금지 */
    if (fault_hold == 1U)
    {
        if (motor_start == ON)
        {
            Motor_Off();
        }
        return;
    }

    /* 정지/홀딩 구간 제외 (OL 오검출 방지) */
    if (motor_start != ON)
    {
        fault_low_confirmed  = 0U;
        fault_debounce_count = 0U;
        return;
    }

    /* 과·저전압은 Error_CheckVoltage 에서 처리 */
    if ((AAFx_Low_Volt == UNDER_VOLTAGE) || (AAFx_Over_Volt == OVER_VOLTAGE))
    {
        fault_debounce_count = 0U;
        return;
    }

    nfault_low = Drv8434a_IsFault();

    if (nfault_low == 0U)
    {
        fault_debounce_count = 0U;
        fault_low_confirmed  = 0U;
        return;
    }

    if (fault_low_confirmed == 1U)
    {
        return;
    }

    fault_debounce_count++;

    if (fault_debounce_count < FAULT_DEBOUNCE_COUNT)
    {
        return;
    }

    fault_low_confirmed = 1U;

    if (fault_decided == 1U)
    {
        return;
    }

    fault_decided     = 1U;
    fault_latency_ms  = (uint16_t)G_Timer1ms.MotorRunTime;
    fault_battery_adc = (uint16_t)bat_adc;

    FaultCheck_StartDecision();
}
