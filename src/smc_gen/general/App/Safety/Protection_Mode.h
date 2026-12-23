#ifndef PROTECTION_MODE_H
#define PROTECTION_MODE_H

#include "Config.h"

void Protection_Mode(void);
void ProtectionMode_Check(void);
void Protection_Abort(void);
void Protection_StartVoltageOpen(void);     /* 저/고전압 확정 : Open 시도 시작          */
void Protection_RestartVoltageOpen(void);   /* 즉시 정지 후 Open 시도 구간 복귀 : 재시작 */
void Protection_ReleaseVoltageOpen(void);   /* 저/고전압 해제                           */

#endif


