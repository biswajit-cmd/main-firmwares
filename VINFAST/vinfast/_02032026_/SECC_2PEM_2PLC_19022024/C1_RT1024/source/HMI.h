/*
 * HMI.h
 *
 *  Created on: 28-Aug-2023
 *      Author: Administrator
 */

#ifndef HMI_H_
#define HMI_H_

#include "stdbool.h"
#include "stdint.h"
#include "peripherals.h"
#include "delay.h"
#include "FLOAT2BYTE.h"
#include "modbus.h"

typedef enum HMI_MESSAGE_NUMBER{
	page1,
	page4,
	page5,
	page6,
	page7	=	5,
	page8,
	page10,
	page11,
	page22 	=	10,
	page12 	= 	13,
	page15,
	page13,
	page14,
	page30,
	page32,
	page31,
	page33,
	page35 	= 	35,
	page17 	= 	48,
	page18,
	page19,
	page20,
	page21,
	page24,
	page25,
	page26,
	page27,
	page28,
	Setting_parameter,
	Allpage,
	/*Setting_parameter_2,*/
}HMI_MESSAGE_NUMBER;

//typedef enum HMI_MESSAGE_NUMBER{
//	Display_parameter,
////	Hardware_faults,
//	GUN1_charging_parameter,
//	GUN2_charging_parameter,
//	AC_parameter,
//	GUN1_DC_parameter,
//	GUN2_DC_parameter,
//	GUN1_charging_summary,
//	GUN2_charging_summary,
//	Setting_parameter,
////	Gunselection_parameter,
////	rate_set,
////	amount_based_charging_GUN1,
////	unit_based_charging_GUN1,
////	amount_based_charging_GUN2,
////	unit_based_charging_GUN2,
////	amount_unit_display,
//	QRCodeDisplay,
//	QRCodeDisplay2,
//	read_time,
//	transaction_logs,
//	event_logs,
//}HMI_MESSAGE_NUMBER;

typedef enum WIFI_STATUS{
	wifi_disconnected,
	wifi_connected = 0b1,
}WIFI_STATUS;
typedef enum ETHERNET_STATUS{
	ethernet_disconnected,
	ethernet_connected = 0b10,
}ETHERNET_STATUS;
typedef enum CMS_STATUS{
	cms_disconnected,
	cms_connected = 0b100,
}CMS_STATUS;
typedef enum GSM_STATUS{
	gsm_disconnected,
	gsm_strength_level1 = 0b1000,
	gsm_strength_level2 = 0b10000,
	gsm_strength_level3 = 0b100000,
	gsm_strength_level4 = 0b1000000,
}GSM_STATUS;

extern bool HMICommflag;
extern bool delay17Completed;
extern bool delay18Completed;
extern bool readflag;
extern bool writeflag;
extern uint8_t receiveddata[20];
extern uint8_t senddata[100];
//extern float demoarray[20];
extern void hmifunc();
extern bool hmimessageselection;
extern uint8_t gunselection;
extern bool logs_display_selection, last_logs_display_selection;
extern uint8_t meterhmicounter;
extern HMI_MESSAGE_NUMBER hmi_message_number;
extern WIFI_STATUS wifi_status;
extern ETHERNET_STATUS ethernet_status;
extern CMS_STATUS cms_status;
extern GSM_STATUS gsm_status;
extern uint8_t chargingMode, chargingMode2;
extern bool allowratereset, settingsetflag;
extern float total_quantity[4];
extern uint16_t amount_gun[4], unit_gun[4], rate;
extern bool setvalue_unit_charging[4], lastsetvalue_unit_charging[4], setvalue_amount_charging[4], lastsetvalue_amount_charging[4], setvalue_ratesetflag, lastsetvalue_ratesetflag;
extern uint8_t displayflag_gun[4];
extern bool showGUNsummaryflag[4], showGUNsummaryonceflag[4];
extern uint8_t hrs, mins, hrs2, mins2, SEC_COUNTER_GUN2, SEC_COUNTER_GUN1;
extern uint32_t TIME_COUNTER_GUN1, TIME_COUNTER_GUN2;
extern uint8_t index_transaction_logs, index_fault_logs;
extern uint16_t tr_address, event_address;
extern uint8_t COUNTER_QRCODEDISPLAY;
#endif /* HMI_H_ */
