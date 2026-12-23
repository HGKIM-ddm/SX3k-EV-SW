#include "Ldc_Check.h"
#include "Service.h"

static uint8_t ldc_state = LDC_OFF;

/***********************************************************************************************************************
 * Function Name: LdcCheck_UpdateLdcOn
 * Description  : 시동 ON(LDCRdy 1) 후 500ms 재는 타이머 (사양 : 시동 후 500ms 지나면 에러 진단)
 *                500 이 되면 멈추고 그 값을 유지한다. 시동이 다시 꺼져도 유지 (SX3k EV 한정).
 *                500ms 가 되기 전에 시동이 꺼지면 0 으로 돌린다.
 ***********************************************************************************************************************/
static void LdcCheck_UpdateLdcOn(void)
{
    if (G_Timer1ms.LdcOn >= LDC_ON_ERROR_CHECK_TIME)
    {
        G_Timer1msFlag.LdcOnFlag = 0U;
        G_Timer1ms.LdcOn         = LDC_ON_ERROR_CHECK_TIME;    /* 500 에서 멈춤 = 500ms 지난 적 있음 */
    }
    else if (LDCRdy == ON)
    {
        G_Timer1msFlag.LdcOnFlag = 1U;
    }
    else if (LDCRdy == OFF)
    {
        G_Timer1msFlag.LdcOnFlag = 0U;
        G_Timer1ms.LdcOn         = 0U;
    }
    else
    {
        /* LDCRdy 2, 3 (무효값) : 그대로 */
    }
}

/***********************************************************************************************************************
 * Function Name: LdcCheck_UpdateLdcOff
 * Description  : 시동 OFF(LDCRdy 1 -> 0) 후 300ms 재는 타이머 (사양 5.3.11 : 300ms 동안은 명령 수행, 이후 무시)
 *                시동이 한 번이라도 켜졌던 경우만 잰다. 300 이 되면 멈춘다. 시동이 켜지면 0.
 ***********************************************************************************************************************/
static void LdcCheck_UpdateLdcOff(void)
{
    if (LDCRdy == ON)
    {
        G_Timer1msFlag.LdcOffFlag = 0U;
        G_Timer1ms.LdcOff         = 0U;
    }
    else if ((LDCRdy == OFF) && (ldc_state != LDC_OFF))
    {
        if (G_Timer1ms.LdcOff >= LDC_OFF_COMMAND_IGNORE_TIME)
        {
            G_Timer1msFlag.LdcOffFlag = 0U;
            G_Timer1ms.LdcOff         = LDC_OFF_COMMAND_IGNORE_TIME;   /* 300 에서 멈춤 */
        }
        else
        {
            G_Timer1msFlag.LdcOffFlag = 1U;
        }
    }
    else
    {
        /* 시동이 켜진 적 없음, 또는 LDCRdy 2, 3 : 그대로 */
    }
}

/***********************************************************************************************************************
 * Function Name: LdcCheck_SetOn
 * Description  : 시동 ON : 500ms 지난 적 있으면 바로 LDC_ON, 없으면 LDC_ON_WAIT 에서 500ms 대기
 ***********************************************************************************************************************/
static void LdcCheck_SetOn(void)
{
    if (G_Timer1ms.LdcOn >= LDC_ON_ERROR_CHECK_TIME)
    {
        ldc_state = LDC_ON;
    }
    else
    {
        ldc_state = LDC_ON_WAIT;
    }
}

/***********************************************************************************************************************
 * Function Name: LdcCheck_UpdateState
 * Description  : 시동 신호(LDCRdy) 상태 (사양 3.6 / 5.3.11). LdcOn / LdcOff 타이머 값으로 상태를 정한다.
 *                LDC_OFF_COMMAND_IGNORE 가 되면 Step_InitAndCheck 가 위치 백업 + Initial value 송신을 한다.
 ***********************************************************************************************************************/
static void LdcCheck_UpdateState(void)
{
    switch (ldc_state)
    {
    case LDC_OFF:
        if (LDCRdy == ON)
        {
            LdcCheck_SetOn();
        }
        break;

    case LDC_ON_WAIT:
        if (LDCRdy == OFF)
        {
            ldc_state = LDC_OFF_COMMAND_ACCEPT;
        }
        else if (G_Timer1ms.LdcOn >= LDC_ON_ERROR_CHECK_TIME)
        {
            ldc_state = LDC_ON;
        }
        else
        {
            /* 500ms 대기 */
        }
        break;

    case LDC_ON:
        if (LDCRdy == OFF)
        {
            ldc_state = LDC_OFF_COMMAND_ACCEPT;
        }
        break;

    case LDC_OFF_COMMAND_ACCEPT:
        if (LDCRdy == ON)
        {
            LdcCheck_SetOn();
        }
        else if (G_Timer1ms.LdcOff >= LDC_OFF_COMMAND_IGNORE_TIME)
        {
            ldc_state = LDC_OFF_COMMAND_IGNORE;
        }
        else
        {
            /* 300ms 명령 수행 */
        }
        break;

    case LDC_OFF_COMMAND_IGNORE:
        if (LDCRdy == ON)
        {
            LdcCheck_SetOn();
        }
        break;

    default:
        ldc_state = LDC_OFF;
        break;
    }
}

/***********************************************************************************************************************
 * Function Name: LdcCheck_Update
 * Description  : 타이머 2개 갱신 → 상태 결정
 * Called By    : App_HwCheck
 ***********************************************************************************************************************/
void LdcCheck_Update(void)
{
    LdcCheck_UpdateLdcOn();
    LdcCheck_UpdateLdcOff();
    LdcCheck_UpdateState();
}

/***********************************************************************************************************************
 * Function Name: LdcCheck_ResetLdcOn
 * Description  : 리셋 없는 Wake (새 D/C) : 500ms 타이머를 0 으로 → 다음 시동 ON 후 500ms 지나야 다시 진단.
 *                시동이 켜진 적 있는지(LDC_OFF 여부)는 그대로 둔다.
 * Called By    : Sleep_Wakeup
 ***********************************************************************************************************************/
void LdcCheck_ResetLdcOn(void)
{
    G_Timer1msFlag.LdcOnFlag = 0U;
    G_Timer1ms.LdcOn         = 0U;

    if (ldc_state == LDC_ON)
    {
        ldc_state = LDC_ON_WAIT;
    }
}

uint8_t LdcCheck_GetState(void)
{
    return ldc_state;
}

/***********************************************************************************************************************
 * Function Name: LdcCheck_IsErrorCheckStart
 * Description  : 시동 ON 후 500ms 지났는가 (1 = 에러 진단 시작)
 ***********************************************************************************************************************/
uint8_t LdcCheck_IsErrorCheckStart(void)
{
    if ((ldc_state >= LDC_ON) && (G_Timer1ms.LdcOn >= LDC_ON_ERROR_CHECK_TIME))
    {
        return 1U;
    }

    return 0U;
}
