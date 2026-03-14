/*
 * delay.h
 *
 *  Created on: 02-Jun-2023
 *      Author: Administrator
 */

#ifndef DELAY_H_
#define DELAY_H_

#include "stdbool.h"
#include "stdint.h"
#include "PLC.h"

extern void communication_routine_change();
extern void RFID();
extern void RFID_SENSING();
extern void RFID_RESET_CONDITION_CHECK();
extern bool module_plc_communication_flag;
extern bool MODULE_CAN_TRANSFER_STOP;
extern bool MODULE_CAN_TRANSFER_COMPLETE_FLAG;
extern void delay(uint32_t us, bool *delayCompleted);
extern void delay2(uint32_t us, bool *delayCompleted);
extern void delay3(uint32_t us, bool *delayCompleted);
extern void delay4(uint32_t us, bool *delayCompleted);
extern void delay5(uint32_t us, bool *delayCompleted);
extern uint32_t counter;
extern bool delayflag;
extern bool delayCompleted;
extern uint32_t counter2;
extern bool delay2flag;
extern bool delay2Completed;
extern uint32_t counter3;
extern bool delay3flag;
extern bool delay3Completed;
extern uint32_t counter4;
extern bool delay4flag;
extern bool delay4Completed;
extern uint32_t counter5;
extern bool delay5flag;
extern bool delay5Completed;
extern uint32_t counter6;
extern uint32_t counter8;
extern bool delay6flag;
extern bool delay6Completed;
extern uint32_t counter7;
extern bool delay7flag;
extern bool delay8flag;
extern bool delay9flag;
extern bool delay10flag;
extern bool delay11flag;
extern bool delay14flag;
extern bool delay15flag;
extern bool delay16flag;
extern bool delay17flag;
extern bool delay18flag;
extern bool delay19flag;
extern bool delay7Completed;
extern bool delay16Completed;

extern uint32_t counter;
extern uint32_t counter2;
extern uint32_t counter3;
extern uint32_t counter4;
//extern bool startenergycounterflag[4];
//extern bool energy_calc_on_meterfault[4];
//extern uint32_t energycounter[4];
extern void fastLoop();
extern void Delay(uint32_t, bool *);
extern void Delay2(uint32_t, bool *);
extern void Delay3(uint32_t, bool *);
extern bool delayflag;
extern bool delay2flag;
extern bool delay3flag;
extern bool delay4flag;
extern bool delay6flag;
extern bool delay1Completed;
extern bool delay2Completed;
extern bool delay3Completed;
extern bool delay4Completed;
extern bool delay5Completed;
extern bool delay6Completed;
extern bool delay7Completed;
extern bool delay8Completed;
extern bool delay9Completed;
extern bool delay14Completed;
extern bool delay15Completed;
extern bool delay16Completed;
extern bool delay22Completed;
extern bool delay23Completed;
extern bool delay24Completed;
extern bool delay25Completed;
extern bool delay26Completed;
extern bool delay27Completed;
extern bool delay31Completed;
extern bool delay32Completed;
extern bool delay33Completed;
extern bool delay34Completed;
extern bool delay37Completed;
extern bool delay38Completed;
extern bool delay39Completed;
extern bool delay40Completed;
extern bool delay41Completed;
extern bool delay42Completed;
extern uint32_t delaycounter;
extern uint32_t delaycounter2;
extern uint32_t delaycounter3;
extern uint32_t whilecounter;
extern uint8_t whilecounterarray[4];
extern uint8_t gpiointerruptflag;
extern void faultRead();
extern void initialfaultcheck();
extern uint8_t faultflag;
extern bool acmetercommflag;
extern bool dcmetercommflag;
extern bool dc2metercommflag;
extern bool acmetercommfailure;
extern bool dcmetercommfailure;
extern bool dc2metercommfailure;
extern bool PEMcommflag[8], moduleFaultflag[8], PEMcommfailure, PEMCommRecoveredFlag, ACCONTACTORFIRSTTIMEON;
extern bool firstfaultcheckflag, firstfaultcheckflag2;
extern bool firsttimefault, firsttimefault2;
extern bool PEMflag;
extern bool OCPPflag;
extern bool ACDCMeterflag;
extern bool PLCflag;
extern bool HMIflag;
extern uint8_t gunstatus, gunstatus2, last_gunstatus[4];
extern bool handlefaultoperation_1, handlefaultoperation_2;
#define debuggingLPUART LPUART5_PERIPHERAL
extern int32_t CAN1_INTERRUPT_STATUS;
extern bool overcurrent[4];
extern bool undervoltage[4];
extern bool undervoltage_hmidisplay[4];
extern bool overcurrent_hmidisplay[4];
//#define demandpowerThreshold	1000
//#define demandwaittime			30000000
extern uint8_t display_counter[30];
extern bool showfaultfirsttime[30];
extern uint8_t savecurrentroutine;
extern void changeroutine();
extern void setCommSelection(uint8_t normal_comm_sequence, uint8_t updated_communication_sequence, uint8_t save_current_routine);
extern bool firsttimeenter;
extern bool demandAbove25[8];
extern bool RFID_REMOTE_STOP_FLAG[4];
extern uint8_t SDCARD_TX_RX_TIMEOUT_COUNTER, SDCARD_TX_RX_TIMEOUT_COUNTER2, SDCARD_TX_RX_TIMEOUT_COUNTER3;
extern bool SDCARD_TX_RX_TIMEOUT_FLAG, SDCARD_TX_RX_TIMEOUT_FLAG2, SDCARD_TX_RX_TIMEOUT_FLAG3;
extern void DATA_LOGGING(bool);
extern void SD_Card_Test(void);
extern bool teraterm_control_enabled;
extern bool METER_COMM_ENABLED, HMI_COMM_ENABLED, OCPP_COMM_ENABLED, TEMP_COMM_ENABLED, RFID_COMM_ENABLED, meter_disable_flag;
extern bool autocharge_acknowledgement;
extern uint8_t autocharge_gun_command, autocharge_gun_command2;
extern bool reset_autocharge_gun_command_flag, reset_autocharge_gun_command2_flag;
extern bool autocharge_authorize_mac_flag;
extern bool MAC_authorize_flagset[4];
extern uint8_t dcmetercommcounter;
extern uint8_t dc2metercommcounter;
extern uint8_t acmetercommcounter;
extern volatile bool tx4OnGoing;
extern volatile bool rx4OnGoing;
extern volatile bool rx4BufferEmpty;
extern volatile bool tx4BufferFull;
extern uint8_t otheroperation_counter;
extern bool MODULECOMM, MODULE_COMM_DISABLED_FLAG;
extern bool MULTIPLE_GUN_CHARGING_FLAG;
extern uint8_t MULTIPLE_CHARGING_GUN_NO;
extern uint8_t no_of_modules_alive[4];
extern bool charginginitiateflag, charginginitiateflag2;
extern bool delay45Completed;
extern bool delay46Completed;
extern bool delay47Completed;
extern bool delay48Completed;
extern bool delay22flag;
extern bool delay23flag;
extern bool delay24flag;
extern snvs_hp_rtc_datetime_t date_time, start_time[4], stop_time[4];
extern bool sudden_drop_flag[4];
extern bool plcresetongunconnectionflag[4];
extern bool unplug_delay_display[4];
extern uint8_t session_end_reason[4];
extern bool waiting_time_check_plc_comm[4];
extern bool no_powerloss_flag;
extern uint8_t evdisconnect_reset_flag[4];
extern bool charging_initiated_flag[4];
#define UNDERVOLTAGE_VAL	160
#define PLC_RESET_COUNTER	1
#define QRCODE_MAX_LENGTH	30
extern uint8_t QRCodeArray[4][QRCODE_MAX_LENGTH], QRCodeArraylength[4];
extern bool emergency_status[2];
extern bool powerloss_status[2];
extern bool groundfault_status[2];
extern bool isolation1_status[2];
extern bool isolation2_status[2];
extern uint8_t plc_error_log[25], vehicle_error_log[25];
extern bool poll_flag[10];
extern uint32_t poll_counter[10];
extern uint32_t Display_counter;
extern uint32_t Charging_state_counter;
extern bool Charging_state_flag;
extern bool display_flag;
extern bool timeout_flag[30];
extern bool timeout_complete_flag[30];
extern uint32_t timeout_counter[30];
extern bool onetimeflag;
extern bool poll_time[4];
extern bool instantaneous_gun_detect_flag;
extern bool rectifier_fault_detect_on;
extern bool initialSOCdisplayflag;
//extern bool hold_flag[6];
extern bool demand_above_threshold_flag[4];
extern uint32_t ID, receive_ID;
extern uint8_t IDno, receive_IDno;
extern uint16_t readoutput_counter[4];
extern bool one_sec_passed_flag[4];

//extern bool auto_charge_flag;
//extern bool plug_n_play, plug_n_play2;
//extern bool SDCARD_enable_flag;

typedef struct{
	uint8_t day;
	uint8_t month;
	uint8_t year;
	uint8_t hour;
	uint8_t min;
	uint8_t sec;
}START_SCHEDULE;

typedef struct{
	uint8_t day;
	uint8_t month;
	uint8_t year;
	uint8_t hour;
	uint8_t min;
	uint8_t sec;
}RESERVED;

typedef struct{
	uint8_t hour;
	uint8_t min;
}RESERVATION_COUNTER;

extern uint8_t stacklevel[4];
extern uint8_t chargingprofilekind[4];
extern bool recurrencykind[4];
extern bool chargingrateunit[4];
extern uint8_t chargingprofiletype[4];
extern uint8_t number_of_schedules[4];
extern bool schedulecompleteflag[4];
extern uint8_t length[4];

extern uint32_t duration[4];
extern START_SCHEDULE start_schedule[4];
extern uint32_t smartchargingschedule_CPMP[3][2];
extern uint32_t smartchargingschedule_TXDP[3][2];
extern uint32_t smartchargingschedule_TXP[3][2];
extern uint32_t smartchargingschedule_2_TXDP[3][2];
extern uint32_t smartchargingschedule_2_TXP[3][2];

extern uint32_t smartchargingschedule_A_CPMP[3][2];
extern uint32_t smartchargingschedule_A_TXDP[3][2];
extern uint32_t smartchargingschedule_A_TXP[3][2];
extern uint32_t smartchargingschedule_2A_TXDP[3][2];
extern uint32_t smartchargingschedule_2A_TXP[3][2];

extern uint32_t finalschedule_1[6][2];
extern uint32_t finalschedule_2[6][2];

extern uint32_t total_time_sec[4];
extern uint32_t total_time_sec_final;

extern uint8_t authkey[50];
extern uint8_t url[50];
extern uint8_t cpid[30];

extern RESERVED reserved[4];
extern RESERVATION_COUNTER reservation_counter[4];
extern uint8_t auth_key_save_ack;
extern uint8_t url_save_ack;
extern uint8_t cpid_save_ack;
extern uint8_t reserved_gun;

extern uint8_t powerloss_data_from_esp32[4];
extern bool commissioning_var[4];
extern uint8_t MODULE_MAX_ADDRESS;
extern uint8_t NO_OF_MODULES_PER_GUN;
extern uint16_t SECC_KW_MAXGUNS;
extern uint32_t demandpowerThreshold;
extern uint16_t MAX_VOLTAGE;
extern uint16_t MAX_CURRENT;
extern uint16_t MAX_CURRENT2;
extern uint16_t MAX_CURRENT3;
extern uint32_t MAX_POWER2;
extern uint32_t MAX_POWER3;
extern uint32_t MAX_POWER;

#define MAX_COUNTER_ESPCOMM	2

#define SCHEDULE_DISPLAY_COUNTER_MAX	3000

#define ENERGY_EFFICIENT_FLAG	0				//if 1 :- AC contactor ON after authentication. 0 :- AC contactor ON after pluggedIN.
#if(ENERGY_EFFICIENT_FLAG)
	#define PEM_FAULT_SENSING_WAITIME 5000000
#else
	#define PEM_FAULT_SENSING_WAITIME 30000000
#endif
#define RFID_DISPLAY_RESET	10000000
#define SYSTEM_REBOOT_TIME_IDLE	36000000000	//10hrs
#define MAX_RETRY_CYCLES	3
#define PLC_RESET_TIME 10000
#define SDCARD_enable_flag 0
#define auto_charge_flag 0
#define plug_n_play 1
#define plug_n_play2 1

#define AC_meter_make 1 			// 0 - Selec, 1 - Elmeasure, 2 - Setrans BMS
#define DC_meter_make 1				// 0 - Rishabh, 1 - Elmeasure, 2 - Custom

#define RBMS_VOLTAGE_UNIT 0.1
#define RBMS_CURRENT_UNIT 0.1
#define CIRCUIT_BREAKER_STATUS_MASK 0x000F
#define POSITIVE_MAINCONTACTOR_STATUS_MASK 0x00F0
#define AUXILARY_DISCHARGECONTACTOR_STATUS_MASK 0x0F00
#define NEGATIVE_CONTACTOR_STATUS_MASK 0xF000
#define CIRCUIT_BREAKER_STATUS_SHIFT 0
#define POSITIVE_MAINCONTACTOR_STATUS_SHIFT 4
#define AUXILARY_DISCHARGECONTACTOR_STATUS_SHIFT 8
#define NEGATIVE_CONTACTOR_STATUS_SHIFT 12

#define	SINGLE_GUN						1
#define	DUAL_GUN						2
#define	TRIPLE_GUN						3
#define	QUADRUPLE_GUN					4

#define no_of_guns												DUAL_GUN

enum{
	GUN_NOT_DETECTED,
	GUN_DETECTED,
};

//#ifdef no_of_guns
//#if no_of_guns > 0
//	#define NO_OF_MODULES_PER_GUN 		(MODULE_MAX_ADDRESS / no_of_guns)
//	#if NO_OF_MODULES_PER_GUN == 1 && kw_rating == 60
//		#define demandpowerThreshold	24000
//		#define MAX_VOLTAGE 1000
//		#define MAX_CURRENT 200
//		#define MAX_CURRENT2 100
//		#define MAX_CURRENT3 0
//		#define MAX_POWER2 30000
//		#define MAX_POWER3 0
//		#define MAX_POWER 60000
//	#elif NO_OF_MODULES_PER_GUN == 1 && kw_rating == 30
//		#define demandpowerThreshold	35000
//		#define MAX_VOLTAGE 1000
//		#define MAX_CURRENT 70
//		#define MAX_CURRENT2 70
//		#define MAX_CURRENT3 0
//		#define MAX_POWER2 30000
//		#define MAX_POWER3 0
//		#define MAX_POWER 30000
//	#elif NO_OF_MODULES_PER_GUN == 2 && kw_rating == 120
//		#define demandpowerThreshold	45000
//		#define MAX_VOLTAGE 1000
//		#define MAX_CURRENT 250
//		#define MAX_CURRENT2 125
//		#define MAX_CURRENT3 0
//		#define MAX_POWER2 60000
//		#define MAX_POWER3 0
//		#define MAX_POWER 120000
//	#elif NO_OF_MODULES_PER_GUN == 4 && kw_rating == 240
//		#define demandpowerThreshold	100000
//		#define MAX_VOLTAGE 1000
//		#define MAX_CURRENT 240
//		#define MAX_CURRENT2 120
//		#define MAX_CURRENT3 0
//		#define MAX_POWER2 120000
//		#define MAX_POWER3 0
//		#define MAX_POWER 240000
//	#endif
//#endif
//#endif

#define RAMP_TIME_MODULE_CHANGEOVER		2

#define demandwaittime			3000000
#define connected_timeout		180000000
#endif /* DELAY_H_ */
