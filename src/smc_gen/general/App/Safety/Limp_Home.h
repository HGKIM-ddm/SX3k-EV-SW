#ifndef LIMP_HOME_H
#define LIMP_HOME_H

#include "Config.h"

void LimpHome_UpdateCount(void);
void LimpHome_ResetCount(void);   /* LDCRdy 1 아님 : 카운트 + LIN 정상/에러 플래그 초기화 */

void Limp_Home(void);
void LimpHome_Abort(void);


#endif
