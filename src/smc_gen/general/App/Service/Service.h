#ifndef SERVICE_H
#define SERVICE_H

#include "Config.h"
#include "Dio.h"
#include "Drv8889.h"
#include "Spi_Check.h"
#include "Adc_Check.h"
#include "Voltage_Check.h"
#include "Stall_Check.h"

#include "AntiPinch.h"
#include "Error_Check.h"
#include "FailSafety_Mode.h"
#include "Fdl.h"
#include "Init_Move.h"
#include "Limp_Home.h"
#include "Lin_Check.h"
#include "Ldc_Check.h"
#include "Sleep.h"
#include "Motor.h"
#include "Operating_Mode.h"
#include "Protection_Mode.h"
#include "Re_Init.h"
#include "HighSpeed_Mode.h"
#include "Fault_Check.h"

/* 숫자가 클수록 우선순위 높음 */
typedef enum
{
    ACT_MODE_NORMAL = 0U,    /* Operating_Mode + AntiPinch */
    ACT_MODE_LIMPHOME,
    ACT_MODE_PROTECTION,
    ACT_MODE_FAILSAFE,       /* FS 진행 중 ~ DTC 확정 : Sleep 외 선점 불가 */
    ACT_MODE_SLEEP,
    ACT_MODE_TORQUE_TEST
} ActMode_t;

void AAF_SetType(void);
void App_HwCheck(void);
void App_SwLogic(void);

#endif


