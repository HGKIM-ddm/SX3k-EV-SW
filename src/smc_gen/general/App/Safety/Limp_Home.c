#include "Limp_Home.h"
#include "Service.h"

/***********************************************************************************************************************
 * Function Name: LimpHome_Abort
 * Description  : 상위 모드(Protection/Sleep) 선점 시 시퀀스 초기화.
 *                상위 모드 해제 후 카운트가 진입 조건 이상이면 case 0부터 재진입
 * Called By    : Service_ChangeMode
 ***********************************************************************************************************************/
void LimpHome_Abort(void)
{
    if (LIMP_HOME_step != 0U)
    {
        lin_aaf_command      = UNKNOWN_POSITION;
        AAF_Tx_Position      = UNKNOWN_POSITION;
        AAFx_Position_Status = UNKNOWN_STATUS;
        AAFx_InitStatus      = DURING_INITIALIZATION;
        reinit_request_flag  = ON;
    }
    LIMP_HOME_step = 0U;
}

/***********************************************************************************************************************
 * Function Name: LimpHome_UpdateCount
 * Description  : LIN 통신 상태에 따라 Limp Home 카운터를 증감시킴.
 *                - 정상 통신 시 4 감소, 에러 발생 시 2 증가.
 *                - 진단 조건(LDCRdy 1 + 500ms 이후, 9V~16V)은 Error_Check 가 판단한 뒤 호출한다.
 * Called By    : Error_Check
 ***********************************************************************************************************************/
void LimpHome_UpdateCount(void)
{
    /* LIN 통신 에러 발생 시 카운트 증가 */
    if (g_lin_error_flag == 1U)
    {
        g_lin_error_flag = 0U; // 플래그 소모
        if (LIMP_HOME_Count <= 160U)
        {
            LIMP_HOME_Count += 2U;
        }
    }
    /* LIN 통신 정상 수신 시 카운트 감소 */
    else if (g_lin_comm_ok_flag == 1U)
    {
        g_lin_comm_ok_flag = 0U; // 플래그 소모
        if (LIMP_HOME_Count > 0U)
        {
            LIMP_HOME_Count = (LIMP_HOME_Count >= 4U) ? (LIMP_HOME_Count - 4U) : 0U;
        }
    }
    else
    {
        //invalid
    }
}

/***********************************************************************************************************************
 * Function Name: LimpHome_ResetCount
 * Description  : LDCRdy 1 이 아니면 LIMP Home 진단 안 함 + 카운트 초기화 (사양 3.6 : LDCRdy 500ms 이후 진단)
 * Called By    : Error_Check
 ***********************************************************************************************************************/
void LimpHome_ResetCount(void)
{
    LIMP_HOME_Count    = 0U;
    g_lin_error_flag   = 0U;
    g_lin_comm_ok_flag = 0U;
}

void Limp_Home(void)
{
	if ((LIMP_HOME_Count < LIMP_HOME_ENTRY_COUNT) && (LIMP_HOME_step == 2U))
	{
		LIMP_HOME_Count = 0U;
		LIMP_HOME_step = 0U;

		/* LDCRdy 0 에서 해제(카운트 초기화) 시 위치 초기화는 LDCRdy 1 수신 후 */
		Re_InitRequest();
	}
	switch (LIMP_HOME_step)
	{
	case 0:
		if ((LIMP_HOME_Count >= LIMP_HOME_ENTRY_COUNT))
		{
			if ((AAF_Tx_Position != OPEN))
			{
				Motor_Open();					 // dir OPEN
				Motor_On();						 // drv on

				G_Timer1msFlag.StallCheckFlag = ON;	 // test
				motor_stall_flag = MOTOR_NORMAL; // stall reset
				G_Timer1ms.Stall = 0U;			 // stall reset
				LIMP_HOME_step = 1U;
				G_Timer1msFlag.InitCheckFlag = 1U; // test
			}
			else
			{
				LIMP_HOME_step = 1U;
			}
		}
		break;
	case 1:
		if ((step_position <= (step_position_open + limit_step_position)) || (motor_stall_flag == MOTOR_STALL))
		{
			Motor_Off();
			G_Timer1msFlag.InitCheckFlag = 0U;
			G_Timer1ms.InitCheck = 0U;
			AAF_Tx_Position = UNKNOWN_POSITION;
			AAFx_Position_Status = UNKNOWN_STATUS;
			AAFx_InitStatus = DURING_INITIALIZATION;
			aaf_step = FINISHED_OPERATE;
			LIMP_HOME_step = 2U;
		}
		else if ((AAF_Tx_Position == OPEN) && (AAFx_Position_Status == OPEN_STATUS))
		{
			AAF_Tx_Position = UNKNOWN_POSITION;
			AAFx_Position_Status = UNKNOWN_STATUS;
			AAFx_InitStatus = DURING_INITIALIZATION;
			aaf_step = FINISHED_OPERATE;
			LIMP_HOME_step = 2U;
		}
		else
		{
            //invalid
		}
		break;
	case 2:
		if (AAFx_Position_Status == OPEN_STATUS)
		{
			FDL_Write();
		}
		break;

	default:
		break;
	}
}

