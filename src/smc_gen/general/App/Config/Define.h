#ifndef DEFINE_H
#define DEFINE_H

/***********************************************************************************************************************
 * 0. Macro
***********************************************************************************************************************/


/* ====================================================================
 * Tuning
 * ==================================================================== */
//For TC TEST DEFAULT 180 3minute
#define MINUTE_3 180U 

//For Torque Test
#define ENABLE_AAF_UI

//For Step Range Test (위치초기화 스텝 범위 측정)
#define STEP_CHECK_TEST

//For Bootloader
#define UDS

//For Torque Lin Communication
// #define ENABLE_TORQUE_LIN_COMMUNICATION

//Current CodeName
#define VEHICLE_CODENAME SX3K_EV_AAF1

/* ====================================================================
 * Serial Information
 * ==================================================================== */

/* LIN ID */
#define LIN_ID     0x28U

/* 차종 */
#define SX3K_KR    0x02U   /* SX3k 내수 */

/* 엔진 */
#define ENG_EV     0x40U

/* 사양 */
#define STD        0x01U

/* 펌웨어 버전 : 상위 니블 Major / 하위 니블 Minor */
#define FW_VER_MAJOR  1        // 0.x : drv8889, 1.x : drv8434a
#define FW_VER_MINOR  1
#define FW_VER_PATCH  0        // ECU_VER 표기 전용 (미사용 0 고정)
#define FW_VERSION    ((uint8_t)(((FW_VER_MAJOR) << 4U) | (FW_VER_MINOR)))

/* 릴리즈 날짜 : 상위 니블 연도 끝자리 / 하위 니블 월 */
#define REL_YEAR      6        // 2026
#define REL_MONTH     11        // 11월
#define RELEASE_DATE  ((uint8_t)(((REL_YEAR) << 4U) | (REL_MONTH)))

/* 매크로 -> 문자열 */
#define STR_(x)  #x
#define STR(x)   STR_(x)

 /* ==================================================================== */

//1ms timer macro
#define TIMER_1MS(NAME) \
    if (G_Timer1msFlag.NAME##Flag == 1) { \
        G_Timer1ms.NAME++; \
    }

// 1us timer macro
#define TIMER_1US(NAME) \
    if (G_Timer1usFlag.NAME##Flag == 1) { \
        G_Timer1us.NAME++; \
    }

/* ====================================================================
 * Code Name (EV only)
 * ==================================================================== */
// --- SX3K EV (3ea) ---
#define SX3K_EV_AAF1 1
#define SX3K_EV_AAF2 2
#define SX3K_EV_AAF3 3

// --------------------------------------------------------------------
// SX3K EV
// --------------------------------------------------------------------
#if (VEHICLE_CODENAME == SX3K_EV_AAF1)
#define CONFIG_AAF_ANGLE 110
#define CONFIG_AAF_TYPE EXTERNAL_TYPE
#define CONFIG_AAF_LOCATION RH_TYPE
#define CONFIG_AAF_INDEX AAF_1
#define CONFIG_AAF_TOTAL AAFx1
#define CONFIG_SENSOR_TOTAL SENSOR_NO
#define LDC_OFF_IGNORE_TIME 300U

#else
// error
#endif

//Range
#if (CONFIG_AAF_ANGLE == 68)
    #define AAF_FULL_ANGLE              68U
    #define STEP_POSITION_MINIMUM_RANGE 9000U
    #define STEP_POSITION_MAXIMUM_RANGE 13000U                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                           
#elif (CONFIG_AAF_ANGLE == 72)
    #define AAF_FULL_ANGLE              72U
    #define STEP_POSITION_MINIMUM_RANGE 9000U
    #define STEP_POSITION_MAXIMUM_RANGE 13000U
#elif (CONFIG_AAF_ANGLE == 90)
    #define AAF_FULL_ANGLE              90U
    #define STEP_POSITION_MINIMUM_RANGE 12000U
    #define STEP_POSITION_MAXIMUM_RANGE 15500U
#elif (CONFIG_AAF_ANGLE == 110)
    #define AAF_FULL_ANGLE              110U
    #define STEP_POSITION_MINIMUM_RANGE 18000U 
    #define DEFAULT_STEP_POSITION       21500U /* 기준 스텝 (±16.3%) */
    #define STEP_POSITION_MAXIMUM_RANGE 25000U    
#endif

/* ====================================================================
 * LIN Communication (EV)
 * ==================================================================== */
#define AAF_1ST_OPEN_ANGLE 60U //@@ 기존 83 에서 변경 예정 25% -> 75% 전체 110
#define AAF_2ST_OPEN_ANGLE 30U // @@ 기존 55에서 변경 예정 50% -> 50% 전체 110

/***********************************************************************************************************************
 * 1. System Defines
***********************************************************************************************************************/
#define R_WUF_RESET           (uint32_t)0x00
#define R_WUF_INTP4           (uint32_t)(1<<10)
#define R_WUF_INTP5           (uint32_t)(1<<11)
#define R_WUF_INTP6           (uint32_t)(1<<20)
#define R_WUF_INTP10           (uint32_t)(1<<12)
#define R_WUF_ERROR           (uint32_t)0xff

#ifndef protected_write
#define protected_write(preg,pstatus,reg,value)   do{\
                                                  (preg)=0xa5u;\
                                                  (reg)=(value);\
                                                  (reg)=~(value);\
                                                  (reg)=(value);\
                                                  }while((pstatus)==1u)
#endif
/***********************************************************************************************************************
 * 2. General Defines
***********************************************************************************************************************/
#define OFF 0U
#define ON 1U
#define FAIL 0U
#define PASS 1U
#ifndef TRUE
    #define TRUE  1
#endif

#ifndef FALSE
    #define FALSE 0
#endif
#define WAITING 2U
#define WAIT 0U
#define COMPLETE 1U
#define NO_ERROR 0U
#define ERROR 1U
#define Initial_Value 0U

/***********************************************************************************************************************
 * 3. Motor Defines 
***********************************************************************************************************************/
#define TRQ_BUF_SIZE 4U
#define TRQ_SAMPLE_PERIOD 2U

#define STALL_TH 737U 

#define STALL_CNT_DEFAULT 30000U
#define STALL_CHK_WAIT_TIME 250U // 250

#define MOTOR_NORMAL 0U
#define MOTOR_STALL 1U
#define MOTOR_FAULT 0x100U

#define FAULT_SHORT_OPEN_BOUNDARY (20U)   /* ms. 단락(tOCP 2us) / 단선(tOL 65ms) 경계 */
#define FAULT_DEBOUNCE_COUNT       (2U)   /* 1ms x 2 연속 Low 이어야 에지 확정       */
#define FAULT_TIMER_10_SEC       (10000U) /* ms. 단락/단선 10초 동안 10회 판정 */

//For Torque Count Test
#define TRQ_COUNT_BUF_SIZE   (3000U)


/***********************************************************************************************************************
 * 3. Position & Movement Defines
***********************************************************************************************************************/
#define CLOSE 0U
#define OPEN_1ST 1U
#define OPEN_2ND 2U
#define OPEN 3U
#define DIAG_MODE_OPEN 4U
#define DIAG_MODE_CLOSE 5U
#define DIAG_MODE_AUTO 6U
#define UNKOWN_POSITION 7U

#define Unknown_Status 0U
#define Open_Status 1U
#define Close_Status 2U
#define FlapMoving_Status 3U

#define FLAP_START 0U
#define FLAP_MOVING 1U
#define FLAP_STOP 7U

#define START_INITIALIZATION 0U
#define CHECK_TRAVELRANGE 1U
#define TRAVEL_RANGE_ERROR 2U
#define NORMAL_INITIALIZATION 3U
#define WAIT_INITIALIZATION 4U

#define DURING_INITIALIZATION 0U
#define NORMAL_FINISHED_INITIALIZATION 1U
#define ABNORMAL_FINISHED_INITIALIZATION 2U

#define INITIALIZATION 1U
#define ANTIWAIT 2U

/***********************************************************************************************************************
 * 4. Step, RPM & Timing Defines
***********************************************************************************************************************/

#ifdef ENABLE_AAF_UI
#define REFERENCE_POSITION 80000U       /* 단품: 스토퍼 없음, 8초 타임아웃 시 언더플로 방지 */
#else
#define REFERENCE_POSITION 30000U
#endif
#define ERROR_RANGE 5U

#ifdef ENABLE_AAF_UI
#define POSITION_MAXIMUM_RANGE 110000U  /* REFERENCE_POSITION + 행정 + limit + 여유 */
#else
#define POSITION_MAXIMUM_RANGE 70000U
#endif
#define LIMITSTEP_MAXIMUM_RANGE 3000U

#define MOTOR_WAIT_TIME 50U // 30default

#define LIN_BUS_CHK_TIME_4_SEC 4000U

/***********************************************************************************************************************
 * 5. ADC & Voltage Thresholds Defines
***********************************************************************************************************************/
#define ADC_UNDER_VOLTAGE_7V 618U	 
#define ADC_UNDER_VOLTAGE_8_5V 764U	 //714
#define ADC_UNDER_VOLTAGE_9V 814U
#define ADC_VOLTAGE_10V 914U   
#define ADC_VOLTAGE_10_5V 964U 
#define ADC_VOLTAGE_14V 1313U	
#define ADC_VOLTAGE_15V 1412U
#define ADC_OVER_VOLTAGE_16V 1512U	 
#define ADC_OVER_VOLTAGE_16_5V 1561U //1611
#define ADC_OVER_VOLTAGE_18V 1710U	 

#define LOW_VOLTAGE 1U
#define NORMAL_VOLTAGE 2U
#define HIGH_VOLTAGE 3U

/***********************************************************************************************************************
 * 6. Stall Check & Motor Faults
***********************************************************************************************************************/



/***********************************************************************************************************************
 * 7. AAF Specifics
***********************************************************************************************************************/
#define AAF_ERROR_ANGLE 5U // V
#define SLEEP_BACKOFF_DIVIDER 2U
#define SLEEP_GUARD_TIME 30000U 
#define LIMP_HOME_ENTRY_COUNT   80U

#define AAF_WAITING 0U
#define AAF_OPERATE 1U
#define TRAVEL_RANGE_COMPLETE_CHECK 2U
#define CHECK_AAF_CONDITION 3U
#define AAF_INITIALIZATION 4U
#define FINISHED_OPERATE 5U

#define AAF_1 1U
#define AAF_2 2U
#define AAF_3 3U
#define INTERNAL_TYPE 0U
#define EXTERNAL_TYPE 1U

#define AAFx1 1U
#define AAFx2 2U
#define AAFx3 3U

/***********************************************************************************************************************
 * 8. Faults & Error Codes
***********************************************************************************************************************/
#define AAF_CIRCUIT_OPEN 1U
#define AAF_CIRCUIT_SHORT 1U
#define UNDER_VOLTAGE 1U
#define OVER_VOLTAGE 1U
#define OVER_CURRENT 0x800U
#define HIGH_TEMPERATURE 0x200U

#define OPEN_CIRCUIT 1U
#define SHORT_CIRCUIT_BATTERY 1U
#define SHORT_CIRCUIT_GROUND 1U
#define No_ErrorStatus 0U
#define Open_ErrorStatus 1U
#define Close_ErrorStatus 2U

// --- Sensors & Types ---
#define SENSOR_NO 0U
#define SENSOR_X1 1U
#define SENSOR_X2 2U
#define SENSOR_X3 3U
#define SENSOR_X4 4U

#define RH_TYPE 0U
#define LH_TYPE 1U

/* 종료 상태 (shutdown_state). Flash 저장값이므로 값 변경 금지 */
#define SHUTDOWN_STATE_ERROR  0U   /* 미종료 : 지금 전원이 끊기면 비정상 종료 */
#define SHUTDOWN_STATE_NORMAL 1U   /* MCU_Sleep 까지 정상 종료 */

/* LDCRdy 신호 상태 (ldc_state) */
#define LDC_STATE_NOT_READY           0U   /* 전원 인가 후 Ready 수신 이력 없음 */
#define LDC_STATE_READY               1U   /* LDCRdy = 1 */
#define LDC_STATE_OFF_COMMAND_ACCEPT  2U   /* LDCRdy 1 -> 0 수신, 300ms 동안 마스터 명령 수행 */
#define LDC_STATE_OFF_COMMAND_IGNORE  3U   /* 300ms 경과 : 명령 무시 (진행 중 구동 완료 후 위치 백업) */

/* 위치 정보 점검 단계 (step_check_state) */
#define STEP_CHECK_WAIT               0U   /* 이번 전원 사이클 Flash 미로드 */
#define STEP_CHECK_DONE               1U   /* Flash 로드 + Step_Check 완료 */
#define STEP_CHECK_SAVED              2U   /* 이번 사이클 위치 초기화 정상 완료 후 Flash 저장 */

#define Memory_Range_Init 0U
#define Memory_Range_Break 15U

#define ADC_Detect_Time 3000U

/***********************************************************************************************************************
 * 9. High Speed Mode (EV)
***********************************************************************************************************************/
// #define AAF_HIGH_SPEED_MODE_ENABLE        
#define NORMAL_DRIVE_MODE             0U // 정상 주행모드 상태값
#define HIGH_SPEED_DRIVE_MODE         1U // 고속 주행모드 상태값
#define ENTER_HIGH_SPEED          145U // 145km/h 이상이면 고속 주행모드 진입
#define EXIT_HIGH_SPEED           135U //135km/h 미만이면 정상 복귀 조건 시작
#define EXIT_HIGH_SPEED_TIME       10000U //135km/h 미만 상태가 10초 유지되어야 정상 복귀
#define ERROR_SPEED     0xFFU // 차속 0xFF는 Error ID라서 0으로 처리


#endif


