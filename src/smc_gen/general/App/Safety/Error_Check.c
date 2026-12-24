#include "Error_Check.h"
#include "Service.h"

/* 고장 진단 단계 : 같은 진단 조건끼리 묶어 순서대로 진행 (사양 3.6 / 5.2.8 / 5.5) */
#define ERROR_WAIT              0U   /* 진단 시작 대기 : 첫 LDCRdy 0 -> 1 후 500ms              */
#define ERROR_ANY_VOLTAGE       1U   /* 전압 무관 진단 : 저/고전압 조치, 확정 고장 유지         */
#define ERROR_NORMAL_VOLTAGE    2U   /* 9~16V 조건 진단 : LIMP HOME, 회로 단락, 모터 에러, 회로 단선 */

/* 드라이버 고장 처리 단계 (회로 단락 / 모터 에러) */
#define DRIVER_FAULT_STEP_NORMAL              0U   /* 검출 대기                                        */
#define DRIVER_FAULT_STEP_DETECTED            1U   /* 검출 : 모터 정지, 200ms 후 드라이버 Fault 해제    */
#define DRIVER_FAULT_STEP_CLEARED             2U   /* 드라이버 Fault 해제 : 1000ms 시점 재판정          */
#define DRIVER_FAULT_STEP_CONFIRMED           3U   /* 10초 동안 10회 : 확정, 다음 D/C 까지 유지         */

static uint8_t error_step             = ERROR_WAIT;
static uint8_t prev_volt_state        = VOLT_NORMAL;               /* 직전에 처리한 전압 상태 */

static uint8_t short_step             = DRIVER_FAULT_STEP_NORMAL;  /* 회로 단락 처리 단계              */
static uint8_t short_count            = 0U;                        /* 회로 단락 10초 창 안 검출 횟수   */
static uint8_t short_history          = 0U;                        /* 1 = 이번 D/C 검출 이력           */

static uint8_t open_step              = DRIVER_FAULT_STEP_NORMAL;  /* 모터 에러 처리 단계              */
static uint8_t open_count             = 0U;                        /* 모터 에러 10초 창 안 검출 횟수   */
static uint8_t open_history           = 0U;                        /* 1 = 이번 D/C 검출 이력           */

static uint8_t fault_stop_out_of_range = 0U;                       /* 1 = 9~16V 밖 nFAULT 로 정지 중   */
static uint8_t driver_clear_request    = 0U;                       /* 1 = 메인 루프에서 드라이버 Fault 해제 */

/***********************************************************************************************************************
 * Function Name: Error_IsFaultConfirmed
 * Return Value : 1 = 회로 단락 또는 모터 에러 확정
 ***********************************************************************************************************************/
static uint8_t Error_IsFaultConfirmed(void)
{
    if ((AAFx_Motor_Fault == 1U) || (AAFx_Circuit_Short == AAF_CIRCUIT_SHORT))
    {
        return 1U;
    }

    return 0U;
}

/***********************************************************************************************************************
 * Function Name: Error_HandleVoltage
 * Description  : Voltage_Check 판정 결과에 따른 조치 (사양 5.4 / 5.5.1 / 5.5.2)
 *                - 저/고전압 확정 : Low/Over_Volt 송신, DTC, 위치 미확정, Open 시도 시작
 *                - 즉시 정지 후 Open 시도 구간 복귀 : Open 시도 재시작
 *                - 해제 : 송신 신호 해제, Open 시도 종료 후 위치 초기화
 * Return Value : 1 = 즉시 정지 (7V 이하 / 18V 이상)
 ***********************************************************************************************************************/
static uint8_t Error_HandleVoltage(void)
{
    uint8_t state    = VoltageCheck_GetState();
    uint8_t previous = prev_volt_state;

    prev_volt_state = state;

    /* 1. 송신 신호 / 해제 */
    if (VoltageCheck_IsLow() == 1U)
    {
        AAFx_Low_Volt = UNDER_VOLTAGE;
    }
    else if (AAFx_Low_Volt == UNDER_VOLTAGE)
    {
        AAFx_Low_Volt = NO_ERROR;
        Protection_ReleaseVoltageOpen();
    }
    else
    {
        /* 저전압 아님 */
    }

    if (VoltageCheck_IsHigh() == 1U)
    {
        AAFx_Over_Volt = OVER_VOLTAGE;
    }
    else if (AAFx_Over_Volt == OVER_VOLTAGE)
    {
        AAFx_Over_Volt = NO_ERROR;
        Protection_ReleaseVoltageOpen();
    }
    else
    {
        /* 고전압 아님 */
    }

    /* 2. Open 시도 구간 진입 */
    if (state != previous)
    {
        if (state == VOLT_LOW_OPEN)
        {
            if (previous == VOLT_LOW_STOP)
            {
                Protection_RestartVoltageOpen();     /* 7V 이하 -> 7~9V 복귀 */
            }
            else
            {
                DTC_Status |= DTC_BIT_LOW_VOLTAGE;
                Error_SendInitialValue();
                Protection_StartVoltageOpen();
            }
        }
        else if (state == VOLT_HIGH_OPEN)
        {
            if (previous == VOLT_HIGH_STOP)
            {
                Protection_RestartVoltageOpen();     /* 18V 이상 -> 16~18V 복귀 */
            }
            else
            {
                DTC_Status |= DTC_BIT_HIGH_VOLTAGE;
                Error_SendInitialValue();
                Protection_StartVoltageOpen();
            }
        }
        else
        {
            /* Open 시도 구간 아님 */
        }
    }

    /* 3. 7V 이하 / 18V 이상 : 즉시 정지 */
    if (VoltageCheck_IsStopRequired() == 1U)
    {
        Error_SendInitialValue();
        return 1U;
    }

    return 0U;
}

/***********************************************************************************************************************
 * Function Name: Error_SleepDriverOnAbnormal
 * Description  : 위치 초기화 최종 실패(Abnormal Initialization) : 모터 드라이버 Sleep
 ***********************************************************************************************************************/
static void Error_SleepDriverOnAbnormal(void)
{
    if (AAFx_InitStatus == ABNORMAL_FINISHED_INITIALIZATION)
    {
        Motor_Sleep();
    }
}

/***********************************************************************************************************************
 * Function Name: Error_StopOnDriverFault
 * Description  : 회로 단락 / 모터 에러 검출 : 모터 정지 + 위치 미확정 (사양 : 고장 발생 시 모터 정지)
 ***********************************************************************************************************************/
static void Error_StopOnDriverFault(void)
{
    Motor_Off();
    AAFx_InitStatus      = DURING_INITIALIZATION;
    AAF_Tx_Position      = UNKNOWN_POSITION;
    AAFx_Position_Status = UNKNOWN_STATUS;
}

/***********************************************************************************************************************
 * Function Name: Error_ClearDriverFault
 * Description  : 드라이버 Fault 해제 (SPI CLR_FLT) + 폴트 분류 결과 / 스톨 상태 초기화
 ***********************************************************************************************************************/
static void Error_ClearDriverFault(void)
{
    Drv8889_FaultClear();
    FaultCheck_Clear();
    motor_stall_flag = MOTOR_NORMAL;
    G_Timer1ms.Stall = 0U;
}

/***********************************************************************************************************************
 * Function Name: Error_StopOnFaultOutOfRange
 * Description  : 9~16V 밖(저/고전압 확정 전 : 히스테리시스 구간, 3초 판정 중)에서 nFAULT 가 뜨면
 *                모터만 정지하고 위치 미확정(87 50 00)으로 둔다. 단락/단선 판정과 횟수는 안 셈 (사양 : 9~16V 에서만 진단).
 *                9~16V 로 돌아오면 드라이버 Fault 해제 + 위치 초기화.
 *                ※ 저/고전압 확정 구간은 Error_HandleVoltage 가 처리한다.
 ***********************************************************************************************************************/
static void Error_StopOnFaultOutOfRange(void)
{
    if (VoltageCheck_IsNormal() == 1U)
    {
        if (fault_stop_out_of_range == 1U)
        {
            Error_ClearDriverFault();
            Re_InitRequest();
            fault_stop_out_of_range = 0U;
        }
        return;
    }

    if ((VoltageCheck_IsLow() == 1U) || (VoltageCheck_IsHigh() == 1U))
    {
        return;
    }

    if ((motor_start == ON) && (FaultCheck_IsFaultActive() == 1U))
    {
        Error_StopOnDriverFault();
        fault_stop_out_of_range = 1U;
    }
}

/***********************************************************************************************************************
 * Function Name: Error_ConfirmDriverFault
 * Description  : 회로 단락 / 모터 에러 확정 : 모터 정지 + 드라이버 Sleep + DTC 저장 (송신 신호는 호출부에서 설정)
 ***********************************************************************************************************************/
static void Error_ConfirmDriverFault(uint8_t dtc_bit)
{
    Motor_Off();
    Motor_Sleep();
    DTC_Status |= dtc_bit;
    FDL_Write();
}

/***********************************************************************************************************************
 * Function Name: Error_CheckShort
 * Description  : 회로 단락 (사양 5.5.7.3 : 모터 정지, 10초 동안 10회 시 송신, 10초 이내 정상 복귀 시 위치 초기화)
 *                검출 → 모터 정지 → 200ms 드라이버 Fault 해제 → 1000ms 재판정
 *                - 정지 상태에서도 nFAULT Low : 과열(OTSD) 등 자동 복귀형. 100ms 마다 재확인
 *                - 재판정 시점에 다시 검출 : 다음 주기에 재검출
 *                - 정상 : 위치 초기화
 ***********************************************************************************************************************/
static void Error_CheckShort(void)
{
    /* 첫 검출부터 10초 창 : 10초 안에 10회가 안 되면 횟수 초기화 */
    if (short_count == 0U)
    {
        G_Timer1msFlag.ShortWindowFlag = 0U;
        G_Timer1ms.ShortWindow = 0U;
    }
    else if (G_Timer1msFlag.ShortWindowFlag == 0U)
    {
        G_Timer1ms.ShortWindow = 0U;
        G_Timer1msFlag.ShortWindowFlag = 1U;
    }
    else if (G_Timer1ms.ShortWindow >= FAULT_WINDOW_TIME)
    {
        if (short_count < FAULT_CONFIRM_COUNT)
        {
            short_count = 0U;
        }
        G_Timer1msFlag.ShortWindowFlag = 0U;
        G_Timer1ms.ShortWindow = 0U;
    }
    else
    {
        /* 10초 경과 대기 */
    }

    switch (short_step)
    {
    case DRIVER_FAULT_STEP_NORMAL:
        if (FaultCheck_GetResult() == FAULT_RESULT_SHORT)
        {
            Error_StopOnDriverFault();
            G_Timer1ms.ShortRetry = 0U;
            G_Timer1msFlag.ShortRetryFlag = 1U;
            short_count++;
            short_history = 1U;
            short_step = DRIVER_FAULT_STEP_DETECTED;
        }
        break;

    case DRIVER_FAULT_STEP_DETECTED:
        if (G_Timer1ms.ShortRetry >= FAULT_CLEAR_DELAY)
        {
            Error_ClearDriverFault();
            short_step = DRIVER_FAULT_STEP_CLEARED;
        }
        break;

    case DRIVER_FAULT_STEP_CLEARED:
        if (G_Timer1ms.ShortRetry >= FAULT_RETRY_JUDGE_TIME)
        {
            if (FaultCheck_IsPinLowWhileStopped() == 1U)
            {
                G_Timer1ms.ShortRetry = FAULT_RETRY_JUDGE_TIME - FAULT_COOLING_RECHECK_TIME;
            }
            else if (FaultCheck_GetResult() == FAULT_RESULT_SHORT)
            {
                short_step = DRIVER_FAULT_STEP_NORMAL;
            }
            else
            {
                Re_InitRequest();
                G_Timer1msFlag.ShortRetryFlag = 0U;
                G_Timer1ms.ShortRetry = 0U;
                short_step = DRIVER_FAULT_STEP_NORMAL;
            }
        }
        break;

    default:
        break;
    }

    /* 10초 동안 10회 : 확정 */
    if (((short_step == DRIVER_FAULT_STEP_DETECTED) || (short_step == DRIVER_FAULT_STEP_CLEARED)) &&
        (short_count >= FAULT_CONFIRM_COUNT))
    {
        AAFx_Circuit_Short = AAF_CIRCUIT_SHORT;
        Error_ConfirmDriverFault(DTC_BIT_CIRCUIT_SHORT);
        G_Timer1msFlag.ShortRetryFlag = 0U;
        short_step = DRIVER_FAULT_STEP_CONFIRMED;
    }
}

/***********************************************************************************************************************
 * Function Name: Error_CheckOpen
 * Description  : 모터 에러 (사양 5.5.8 : 모터 Open 시 모터 정지, 10초 동안 10회 시 송신, 10초 이내 정상 복귀 시 위치 초기화)
 *                처리 순서는 Error_CheckShort 와 같다.
 ***********************************************************************************************************************/
static void Error_CheckOpen(void)
{
    /* 첫 검출부터 10초 창 : 10초 안에 10회가 안 되면 횟수 초기화 */
    if (open_count == 0U)
    {
        G_Timer1msFlag.OpenWindowFlag = 0U;
        G_Timer1ms.OpenWindow = 0U;
    }
    else if (G_Timer1msFlag.OpenWindowFlag == 0U)
    {
        G_Timer1ms.OpenWindow = 0U;
        G_Timer1msFlag.OpenWindowFlag = 1U;
    }
    else if (G_Timer1ms.OpenWindow >= FAULT_WINDOW_TIME)
    {
        if (open_count < FAULT_CONFIRM_COUNT)
        {
            open_count = 0U;
        }
        G_Timer1msFlag.OpenWindowFlag = 0U;
        G_Timer1ms.OpenWindow = 0U;
    }
    else
    {
        /* 10초 경과 대기 */
    }

    switch (open_step)
    {
    case DRIVER_FAULT_STEP_NORMAL:
        if (FaultCheck_GetResult() == FAULT_RESULT_OPEN)
        {
            Error_StopOnDriverFault();
            G_Timer1ms.OpenRetry = 0U;
            G_Timer1msFlag.OpenRetryFlag = 1U;
            open_count++;
            open_history = 1U;
            open_step = DRIVER_FAULT_STEP_DETECTED;
        }
        break;

    case DRIVER_FAULT_STEP_DETECTED:
        if (G_Timer1ms.OpenRetry >= FAULT_CLEAR_DELAY)
        {
            Error_ClearDriverFault();
            open_step = DRIVER_FAULT_STEP_CLEARED;
        }
        break;

    case DRIVER_FAULT_STEP_CLEARED:
        if (G_Timer1ms.OpenRetry >= OPEN_RETRY_JUDGE_TIME)
        {
            if (FaultCheck_IsPinLowWhileStopped() == 1U)
            {
                G_Timer1ms.OpenRetry = OPEN_RETRY_JUDGE_TIME - FAULT_COOLING_RECHECK_TIME;
            }
            else if (FaultCheck_GetResult() == FAULT_RESULT_OPEN)
            {
                open_step = DRIVER_FAULT_STEP_NORMAL;
            }
            else
            {
                Re_InitRequest();
                G_Timer1msFlag.OpenRetryFlag = 0U;
                G_Timer1ms.OpenRetry = 0U;
                open_step = DRIVER_FAULT_STEP_NORMAL;
            }
        }
        break;

    default:
        break;
    }

    /* 10초 동안 10회 : 확정 */
    if (((open_step == DRIVER_FAULT_STEP_DETECTED) || (open_step == DRIVER_FAULT_STEP_CLEARED)) &&
        (open_count >= FAULT_CONFIRM_COUNT))
    {
        AAFx_Motor_Fault = 1U;
        Error_ConfirmDriverFault(DTC_BIT_MOTOR_FAULT);
        G_Timer1msFlag.OpenRetryFlag = 0U;
        open_step = DRIVER_FAULT_STEP_CONFIRMED;
    }
}

/***********************************************************************************************************************
 * Function Name: Error_CheckCircuitOpen
 * Description  : 회로 단선 (사양 5.5.6.3 : 마이컴 내부 Flash/ROM 에러). Flash 접근 실패 D/C 누적 (SX3k EV 한정).
 *                정상 종료로 Flash 기록 이력이 있을 때만 판정 (첫 전원 인가 시 빈 Flash 오판정 방지)
 ***********************************************************************************************************************/
static void Error_CheckCircuitOpen(void)
{
    if (First_Powerchk == 1U)
    {
        if (fdl_fail >= CIRCUIT_OPEN_CONFIRM_COUNT)
        {
            AAFx_Circuit_Open = AAF_CIRCUIT_OPEN;
        }
        else
        {
            AAFx_Circuit_Open = NO_ERROR;
        }
    }
}

/***********************************************************************************************************************
 * Function Name: Error_Check
 * Description  : 에러 진단. 진단 조건이 같은 것끼리 묶어 순서대로 진행한다.
 *                ERROR_WAIT           : 시동(LDCRdy 1) 후 500ms 지날 때까지 대기
 *                ERROR_ANY_VOLTAGE    : 전압과 상관없는 진단. 9~16V 이면 다음 단계로
 *                ERROR_NORMAL_VOLTAGE : 9~16V 에서만 하는 진단. 끝나면 ERROR_ANY_VOLTAGE 로
 *                시동이 꺼져도 진단은 계속하고, LIMP HOME 카운트만 0 으로 만든다 (SX3k EV 한정).
 * Called By    : App_HwCheck (Voltage_Check / Ldc_Check / Fault_Check 갱신 후)
 ***********************************************************************************************************************/
void Error_Check(void)
{
    /* 새 D/C 시작 : 드라이버 Fault 해제 */
    if (driver_clear_request == 1U)
    {
        driver_clear_request = 0U;
        Error_ClearDriverFault();
    }

    /* 시동(LDCRdy 1) 후 500ms 안 지났으면 대기 (리셋 없는 Wake 후에도 다시 500ms 대기) */
    if (LdcCheck_IsErrorCheckStart() == 0U)
    {
        error_step = ERROR_WAIT;
    }

    /* 시동 ON + 500ms 상태가 아니면 LIMP HOME 카운트 0 (다른 진단은 계속) */
    if (LdcCheck_GetState() != LDC_ON)
    {
        LimpHome_ResetCount();
    }

    switch (error_step)
    {
    case ERROR_WAIT:
        if (LdcCheck_IsErrorCheckStart() == 1U)
        {
            error_step = ERROR_ANY_VOLTAGE;
        }
        break;

    case ERROR_ANY_VOLTAGE:
        /* 1. 전압 보호 : 7V 이하 / 18V 이상이면 즉시 정지, 이 단계 유지 */
        if (Error_HandleVoltage() == 1U)
        {
            break;
        }

        /* 2. 회로 단락 / 모터 에러 확정 : 다음 D/C 까지 정지 + 위치 미확정 유지 */
        if (Error_IsFaultConfirmed() == 1U)
        {
            Error_SendInitialValue();
        }

        /* 3. 위치 초기화 최종 실패 : 드라이버 Sleep */
        Error_SleepDriverOnAbnormal();

        /* 4. 9~16V 밖 nFAULT : 판정 없이 정지만 (가짜 도착 위치 송신 방지) */
        Error_StopOnFaultOutOfRange();

        /* 진단 조건 : 9V 이상 16V 이하 */
        if (VoltageCheck_IsNormal() == 1U)
        {
            error_step = ERROR_NORMAL_VOLTAGE;
        }
        break;

    case ERROR_NORMAL_VOLTAGE:
        /* 1. LIMP HOME : 시동 ON + 500ms 일 때만 카운트 (사양 3.6) */
        if (LdcCheck_GetState() == LDC_ON)
        {
            LimpHome_UpdateCount();
        }

        /* 2. 회로 단락 / 모터 에러 (사양 5.5.7.3 / 5.5.8). 확정 후에는 진단 안 함 */
        if (Error_IsFaultConfirmed() == 0U)
        {
            Error_CheckShort();
        }
        if (Error_IsFaultConfirmed() == 0U)
        {
            Error_CheckOpen();
        }

        /* 3. 회로 단선 (사양 5.5.6.3) */
        Error_CheckCircuitOpen();

        error_step = ERROR_ANY_VOLTAGE;
        break;

    default:
        error_step = ERROR_WAIT;
        break;
    }
}

/***********************************************************************************************************************
 * Function Name: Error_HasFaultHistory
 * Description  : 이번 D/C 에 회로 단락 / 모터 에러 검출 이력 (Sleep : 다음 시동 위치 초기화 판단)
 ***********************************************************************************************************************/
uint8_t Error_HasFaultHistory(void)
{
    if ((short_history == 1U) || (open_history == 1U))
    {
        return 1U;
    }

    return 0U;
}

/***********************************************************************************************************************
 * Function Name: Error_ResetFaultCount
 * Description  : 위치 초기화 정상 완료 : 회로 단락 / 모터 에러 횟수 초기화
 * Called By    : Init_Move
 ***********************************************************************************************************************/
void Error_ResetFaultCount(void)
{
    short_count     = 0U;
    open_count      = 0U;
}

/***********************************************************************************************************************
 * Function Name: Error_ResetDriveCycle
 * Description  : 새 D/C 시작 (LIN Bus Inactive 확정 후 리셋 없는 Wake) : 확정 고장 해제, 처음부터 재진단
 * Called By    : Sleep_Wakeup
 ***********************************************************************************************************************/
void Error_ResetDriveCycle(void)
{
    error_step      = ERROR_WAIT;
    prev_volt_state = VOLT_NORMAL;

    short_step    = DRIVER_FAULT_STEP_NORMAL;
    short_count   = 0U;
    short_history = 0U;

    open_step     = DRIVER_FAULT_STEP_NORMAL;
    open_count    = 0U;
    open_history  = 0U;

    fault_stop_out_of_range = 0U;

    G_Timer1msFlag.ShortRetryFlag = 0U;
    G_Timer1ms.ShortRetry             = 0U;
    G_Timer1msFlag.OpenRetryFlag      = 0U;
    G_Timer1ms.OpenRetry              = 0U;

    AAFx_Circuit_Short = NO_ERROR;
    AAFx_Motor_Fault   = 0U;

    /* LIN 인터럽트에서도 불린다 : SPI 통신은 여기서 하지 않고 Error_Check 에서 한다 */
    FaultCheck_Clear();
    driver_clear_request = 1U;
}

/***********************************************************************************************************************
 * Function Name: Error_SendInitialValue
 * Description  : 모터 정지 + Initial value 송신 (Position 0x07 Unknown, InitStatus During)
 ***********************************************************************************************************************/
void Error_SendInitialValue(void)
{
    Motor_Off();

    AAF_Tx_Position      = UNKNOWN_POSITION;
    AAFx_Position_Status = UNKNOWN_STATUS;
    AAFx_InitStatus      = DURING_INITIALIZATION;
    aaf_step             = FINISHED_OPERATE;
}
