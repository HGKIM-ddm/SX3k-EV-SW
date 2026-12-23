#include "Voltage_Check.h"
#include "Service.h"

static uint8_t voltage_state = VOLT_NORMAL;

/***********************************************************************************************************************
 * Function Name: VoltageCheck_IsValid
 * Description  : 배터리 전압 평균(adc_avr) 사용 가능 여부. 10샘플이 모이기 전에는 판정하지 않는다.
 ***********************************************************************************************************************/
static uint8_t VoltageCheck_IsValid(void)
{
    if ((adc_chk_ok_flag < 10U) || (adc_avr == 0U))
    {
        return 0U;
    }

    return 1U;
}

/***********************************************************************************************************************
 * Function Name: VoltageCheck_SetState
 * Description  : 상태 전환 + 3초 판정 타이머 정지
 ***********************************************************************************************************************/
static void VoltageCheck_SetState(uint8_t next_state)
{
    voltage_state = next_state;

    G_Timer1msFlag.VoltCheckingOpenFlag = 0U;
    G_Timer1ms.VoltCheckingOpen             = 0U;
}

/***********************************************************************************************************************
 * Function Name: VoltageCheck_StartCheckingOpen
 * Description  : 3초 판정 상태로 전환 + 판정 타이머 시작
 ***********************************************************************************************************************/
static void VoltageCheck_StartCheckingOpen(uint8_t next_state)
{
    voltage_state = next_state;

    G_Timer1ms.VoltCheckingOpen             = 0U;
    G_Timer1msFlag.VoltCheckingOpenFlag = 1U;
}

/***********************************************************************************************************************
 * Function Name: VoltageCheck_SetNormalOrHysteresis
 * Description  : 확정 전 구간 복귀 : 9 ~ 16V 면 NORMAL, 8.5 ~ 9V / 16 ~ 16.5V 면 HYSTERESIS
 ***********************************************************************************************************************/
static void VoltageCheck_SetNormalOrHysteresis(void)
{
    if (adc_avr < ADC_LOW_VOLTAGE_9V)
    {
        VoltageCheck_SetState(VOLT_LOW_HYSTERESIS);
    }
    else if (adc_avr > ADC_HIGH_VOLTAGE_16V)
    {
        VoltageCheck_SetState(VOLT_HIGH_HYSTERESIS);
    }
    else
    {
        VoltageCheck_SetState(VOLT_NORMAL);
    }
}

/***********************************************************************************************************************
 * Function Name: VoltageCheck_Update
 * Description  : 배터리 전압 상태 판정 (사양 5.4 / 5.5.1 / 5.5.2)
 *                - 저전압 : 8.5V 이하 3초 유지 시 확정, 9V 이상 해제 (히스테리시스 0.5V), 7V 이하 즉시 정지
 *                - 고전압 : 16.5V 이상 3초 유지 시 확정, 16V 이하 해제, 18V 이상 즉시 정지
 *                - 즉시 정지 후 7 ~ 9V / 16 ~ 18V 로 돌아오면 Open 시도 구간(LOW_OPEN / HIGH_OPEN)으로 복귀
 *                판정만 한다. 모터 정지 / Open 시도 / 송신 신호는 Error_Check 가 처리한다.
 * Called By    : App_HwCheck
 ***********************************************************************************************************************/
void VoltageCheck_Update(void)
{
    if (VoltageCheck_IsValid() == 0U)
    {
        return;
    }

    switch (voltage_state)
    {
    case VOLT_NORMAL:
    case VOLT_LOW_HYSTERESIS:
    case VOLT_HIGH_HYSTERESIS:
        if (adc_avr <= ADC_LOW_VOLTAGE_7V)
        {
            VoltageCheck_SetState(VOLT_LOW_STOP);
        }
        else if (adc_avr >= ADC_HIGH_VOLTAGE_18V)
        {
            VoltageCheck_SetState(VOLT_HIGH_STOP);
        }
        else if (adc_avr <= ADC_LOW_VOLTAGE_8_5V)
        {
            VoltageCheck_StartCheckingOpen(VOLT_LOW_CHECKING_OPEN);
        }
        else if (adc_avr >= ADC_HIGH_VOLTAGE_16_5V)
        {
            VoltageCheck_StartCheckingOpen(VOLT_HIGH_CHECKING_OPEN);
        }
        else
        {
            VoltageCheck_SetNormalOrHysteresis();
        }
        break;

    /* ---------------------------------------------------------------- 저전압 */
    case VOLT_LOW_CHECKING_OPEN:
        if (adc_avr <= ADC_LOW_VOLTAGE_7V)
        {
            VoltageCheck_SetState(VOLT_LOW_STOP);
        }
        else if (adc_avr > ADC_LOW_VOLTAGE_8_5V)
        {
            VoltageCheck_SetNormalOrHysteresis();               /* 3초 안에 회복 : 미확정 */
        }
        else if (G_Timer1ms.VoltCheckingOpen >= VOLT_CHECKING_OPEN_TIME)
        {
            VoltageCheck_SetState(VOLT_LOW_OPEN);
        }
        else
        {
            /* 3초 판정 중 */
        }
        break;

    case VOLT_LOW_OPEN:
        if (adc_avr <= ADC_LOW_VOLTAGE_7V)
        {
            VoltageCheck_SetState(VOLT_LOW_STOP);
        }
        else if (adc_avr >= ADC_LOW_VOLTAGE_9V)
        {
            VoltageCheck_SetState(VOLT_NORMAL);
        }
        else
        {
            /* 7 ~ 9V 유지 */
        }
        break;

    case VOLT_LOW_STOP:
        if (adc_avr >= ADC_LOW_VOLTAGE_9V)
        {
            VoltageCheck_SetState(VOLT_NORMAL);
        }
        else if (adc_avr > ADC_LOW_VOLTAGE_7V)
        {
            VoltageCheck_SetState(VOLT_LOW_OPEN);               /* 7 ~ 9V 복귀 : Open 시도 구간 */
        }
        else
        {
            /* 7V 이하 유지 */
        }
        break;

    /* ---------------------------------------------------------------- 고전압 */
    case VOLT_HIGH_CHECKING_OPEN:
        if (adc_avr >= ADC_HIGH_VOLTAGE_18V)
        {
            VoltageCheck_SetState(VOLT_HIGH_STOP);
        }
        else if (adc_avr < ADC_HIGH_VOLTAGE_16_5V)
        {
            VoltageCheck_SetNormalOrHysteresis();               /* 3초 안에 회복 : 미확정 */
        }
        else if (G_Timer1ms.VoltCheckingOpen >= VOLT_CHECKING_OPEN_TIME)
        {
            VoltageCheck_SetState(VOLT_HIGH_OPEN);
        }
        else
        {
            /* 3초 판정 중 */
        }
        break;

    case VOLT_HIGH_OPEN:
        if (adc_avr >= ADC_HIGH_VOLTAGE_18V)
        {
            VoltageCheck_SetState(VOLT_HIGH_STOP);
        }
        else if (adc_avr <= ADC_HIGH_VOLTAGE_16V)
        {
            VoltageCheck_SetState(VOLT_NORMAL);
        }
        else
        {
            /* 16 ~ 18V 유지 */
        }
        break;

    case VOLT_HIGH_STOP:
        if (adc_avr <= ADC_HIGH_VOLTAGE_16V)
        {
            VoltageCheck_SetState(VOLT_NORMAL);
        }
        else if (adc_avr < ADC_HIGH_VOLTAGE_18V)
        {
            VoltageCheck_SetState(VOLT_HIGH_OPEN);              /* 16 ~ 18V 복귀 : Open 시도 구간 */
        }
        else
        {
            /* 18V 이상 유지 */
        }
        break;

    default:
        VoltageCheck_SetState(VOLT_NORMAL);
        break;
    }
}

uint8_t VoltageCheck_GetState(void)
{
    return voltage_state;
}

/***********************************************************************************************************************
 * Function Name: VoltageCheck_IsNormal
 * Description  : 고장 진단 전압 범위 (사양 : Actuator 전압 작동 범위 9V 이상 16V 이하에서 고장 진단) = VOLT_NORMAL
 ***********************************************************************************************************************/
uint8_t VoltageCheck_IsNormal(void)
{
    if (VoltageCheck_IsValid() == 0U)
    {
        return 0U;
    }

    return (voltage_state == VOLT_NORMAL) ? 1U : 0U;
}

uint8_t VoltageCheck_IsLow(void)
{
    return ((voltage_state == VOLT_LOW_OPEN) || (voltage_state == VOLT_LOW_STOP)) ? 1U : 0U;
}

uint8_t VoltageCheck_IsHigh(void)
{
    return ((voltage_state == VOLT_HIGH_OPEN) || (voltage_state == VOLT_HIGH_STOP)) ? 1U : 0U;
}

uint8_t VoltageCheck_IsStopRequired(void)
{
    return ((voltage_state == VOLT_LOW_STOP) || (voltage_state == VOLT_HIGH_STOP)) ? 1U : 0U;
}
