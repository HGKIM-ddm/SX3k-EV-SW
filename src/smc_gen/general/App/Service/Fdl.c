#include "Fdl.h"
#include "Service.h"

void FDL_Init(void)
{
	FDL_Open();
	ret = function_FDL_init();

	G_Timer1msFlag.FdlErrorCheckFlag = 1U;
	if (ret < (char)0) // error
	{
		while (1)
		{
			if (G_Timer1ms.FdlErrorCheck >= 100U)
			{
				fdl_fail += 1U;
				break;
			}
		}
	}

	G_Timer1msFlag.FdlErrorCheckFlag = 0U;
	G_Timer1ms.FdlErrorCheck = 0U;
}

void FDL_Write(void)
{
	G_Timer1msFlag.FdlErrorCheckFlag = 0U;
	G_Timer1ms.FdlErrorCheck = 0U;
	close_memory_write = step_position_close;
	open_memory_write = step_position_open;
	now_step_memory_write = step_position;
	position_init_complete_memory_write = position_init_complete;
	limit_memory_write = limit_step_position;

	if ((AAF_LINOut == OFF) && (normal_shutdown_wait == ON) && (reinit_request_flag == OFF))
	{
		position_memory_write = AAF_Tx_Position_Temporary;
		position_status_memory_write = AAFx_Position_Status_Temporary;
		AAFx_InitStatus_memory_write = AAFx_InitStatus_Temporary;
	}
	else
	{
		position_memory_write = AAF_Tx_Position;
		position_status_memory_write = AAFx_Position_Status;
		AAFx_InitStatus_memory_write = AAFx_InitStatus;
	}

	DTC_memory_write |= DTC_Status;
	shutdown_state_memory_write = shutdown_state;
	First_Powerchk_memory_write = First_Powerchk;

	w_buff[0] = close_memory_write & 0x00FFU; // write 2byte read 4byte ?븯?쐞
	w_buff[1] = (close_memory_write & 0xFF00U) >> 8U;

	w_buff[2] = open_memory_write & 0x00FFU; // write 2byte read 4byte ?긽?쐞
	w_buff[3] = (open_memory_write & 0xFF00U) >> 8U;

	w_buff[4] = now_step_memory_write & 0x00FFU; // write 2byte read 4byte
	w_buff[5] = (now_step_memory_write & 0xFF00U) >> 8U;

	w_buff[6] = position_memory_write & 0xFFU; // write 2byte read 4byte position+evrdy
	w_buff[7] = (position_init_complete_memory_write & 0xFFU);

	w_buff[8] = limit_memory_write & 0x00FFU; // write 2byte read 4byte limitstep
	w_buff[9] = (limit_memory_write & 0xFF00U) >> 8U;

	w_buff[10] = position_status_memory_write & 0x0FU; // write 2byte read 4byte limitstep
	w_buff[11] = (AAFx_InitStatus_memory_write & 0x0FU);

	w_buff[12] = DTC_memory_write & 0x00FFU; // write 2byte read 4byte limitstep
	w_buff[13] = (DTC_memory_write & 0xFF00U) >> 8U;

	w_buff[14] = shutdown_state_memory_write & 0x00FFU; // write 2byte read 4byte limitstep
	w_buff[15] = (shutdown_state_memory_write & 0xFF00U) >> 8U;

	w_buff[16] = First_Powerchk_memory_write & 0x00FFU; // write 2byte read 4byte limitstep
	w_buff[17] = (First_Powerchk_memory_write & 0xFF00U) >> 8U;

	// w_buff[18] = FW_VERSION & 0x00FFU;
	// w_buff[19] = (FW_VERSION & 0xFF00U) >> 8U;   // 0x00

	#ifdef ENABLE_AAF_UI
	/* 스텝 상위 16비트 (REFERENCE_POSITION 80000 대응) */
	w_buff[18] = (close_memory_write >> 16U) & 0x00FFU;
	w_buff[19] = (close_memory_write >> 24U) & 0x00FFU;

	w_buff[20] = (open_memory_write >> 16U) & 0x00FFU;
	w_buff[21] = (open_memory_write >> 24U) & 0x00FFU;

	w_buff[22] = (now_step_memory_write >> 16U) & 0x00FFU;
	w_buff[23] = (now_step_memory_write >> 24U) & 0x00FFU;
	#endif

	ret = function_FDL_erease(0U, 1U);

	G_Timer1msFlag.FdlErrorCheckFlag = 1U;

	if (ret < (char)0) // error
	{
		while (1)
		{
			if (G_Timer1ms.FdlErrorCheck >= 100U)
			{
				fdl_fail += 1U;
				break;
			}
		}
	}

	#ifdef ENABLE_AAF_UI
	ret = function_FDL_write(w_buff, 0U, 6U); // 4byte word x 6 = 24byte
	#else
	ret = function_FDL_write(w_buff, 0U, 10U); // KR
	#endif

	G_Timer1msFlag.FdlErrorCheckFlag = 1;

	if (ret < 0) // error
	{
		while (1)
		{
			if (G_Timer1ms.FdlErrorCheck >= 100U)
			{
				fdl_fail += 1U;
				break;
			}
		}
	}

	G_Timer1msFlag.FdlErrorCheckFlag = 0U;
	G_Timer1ms.FdlErrorCheck = 0U;
}

void FDL_Read(void)
{

	#ifdef ENABLE_AAF_UI
	ret = function_FDL_read(r_buff, 0U, 6U); // 4byte word x 6 = 24byte
	#else
	ret = function_FDL_read(r_buff, 0U, 5U);
	#endif

	G_Timer1msFlag.FdlErrorCheckFlag = 1U;

	if (ret < (char)0) // error
	{
		//초기화
		close_memory_read           = 0U;
        open_memory_read            = 0U;
        now_step_memory_read        = 0U;
        position_memory_read        = UNKNOWN_POSITION;
        position_init_complete_memory_read = OFF;
        limit_memory_read           = 0U;
        position_status_memory_read = UNKNOWN_STATUS;
        AAFx_InitStatus_memory_read = DURING_INITIALIZATION;
        DTC_memory_read             = 0U;
        shutdown_state_memory_read  = SHUTDOWN_STATE_ERROR;
        First_Powerchk_memory_read  = 0U;


		while (1)
		{
			if (G_Timer1ms.FdlErrorCheck >= 100U)
			{
				fdl_fail += 1U;
				break;
			}
		}

		return;
	}

	G_Timer1msFlag.FdlErrorCheckFlag = 0U;
	G_Timer1ms.FdlErrorCheck = 0U;

	close_memory_read = (unsigned int)r_buff[0U] & 0xFFFFu;
	open_memory_read = (unsigned int)(r_buff[0U] >> 16U) & 0xFFFFu;

	now_step_memory_read = (unsigned int)r_buff[1U] & 0xFFFFu;

	position_Initial_combined_read = (unsigned int)(r_buff[1U] >> 16U) & 0xFFFFu;
	position_memory_read = (unsigned int)position_Initial_combined_read & 0xFFu;
	position_init_complete_memory_read = (unsigned int)(position_Initial_combined_read >> 8U) & 0xFFu;

	limit_memory_read = (unsigned int)r_buff[2U] & 0xFFFFu;

	position_Initstatus_combined_read = (unsigned int)(r_buff[2U] >> 16U) & 0xFFFFu;
	position_status_memory_read = (unsigned int)position_Initstatus_combined_read & 0x0Fu;
	AAFx_InitStatus_memory_read = (unsigned int)(position_Initstatus_combined_read >> 8U) & 0x0Fu;

	DTC_memory_read = (unsigned int)(r_buff[3U]) & 0xFFFFu;

	shutdown_state_memory_read = (unsigned int)(r_buff[3U] >> 16U) & 0xFu;
	First_Powerchk_memory_read = (unsigned int)(r_buff[4U]) & 0xFu;

	#ifdef ENABLE_AAF_UI
	/* 스텝 상위 16비트 복원 */
	close_memory_read    |= ((unsigned int)(r_buff[4U] >> 16U) & 0xFFFFu) << 16U;
	open_memory_read     |= ((unsigned int)r_buff[5U] & 0xFFFFu) << 16U;
	now_step_memory_read |= ((unsigned int)(r_buff[5U] >> 16U) & 0xFFFFu) << 16U;
	#endif
	
	if (position_status_memory_read >= MEMORY_RANGE_BREAK)
	{
		position_status_memory_read = MEMORY_RANGE_INIT;
	}
	if (AAFx_InitStatus_memory_read >= MEMORY_RANGE_BREAK)
	{
		AAFx_InitStatus_memory_read = MEMORY_RANGE_INIT;
	}
}

void Position_Temporary_write(void)
{
    AAF_Tx_Position_Temporary = AAF_Tx_Position;
    AAFx_Position_Status_Temporary = AAFx_Position_Status;
    AAFx_InitStatus_Temporary = AAFx_InitStatus;

    AAF_Tx_Position = UNKNOWN_POSITION;
    AAFx_Position_Status = UNKNOWN_STATUS;
    AAFx_InitStatus = DURING_INITIALIZATION;

    normal_shutdown_wait = ON;
}

void Position_Temporary_read(void)
{
    AAF_Tx_Position = AAF_Tx_Position_Temporary;
    AAFx_Position_Status = AAFx_Position_Status_Temporary;
    AAFx_InitStatus = AAFx_InitStatus_Temporary;

    normal_shutdown_wait = OFF;
}
