/*
 * ocpp.h
 *
 *  Created on: 14-Sep-2023
 *      Author: Administrator
 */

#ifndef OCPP_H_
#define OCPP_H_

#include "stdbool.h"
#include "stdint.h"
#include "fsl_lpuart.h"
#include "peripherals.h"

extern bool delay19Completed, delay20Completed, delay21Completed, ocppwriteflag, ocppreadflag;
extern uint8_t ocppsenddata[120];
extern uint8_t ocppreceiveddata[9];
extern uint8_t ocpp_comm_status;
extern void OCPP_COMM();
extern void ocpprequestframe();
extern uint8_t error_codes;
extern uint8_t gunstatus_returned, ethernet_status, wifi_status, gsm_status, cms_status;
extern bool request_ocpp_flag;
extern uint8_t counter_ocpp;
extern bool OCPPFlag;
extern uint8_t gun_command, txn_status, last_txn_status[4], rfid_status,  last_rfid_status, rfid_status2, txn_status2;
extern uint8_t gun_command2;
extern uint8_t gunstatus_display;
extern uint8_t gunstatus2_display;
extern uint8_t QRCodeArray[4][12];
extern uint32_t transaction_id[4];
extern bool evdisconnect_ocpp_updated[4];
extern bool ocpp_comm_failure;
extern uint8_t unlock_connector[4];
extern bool unlock_connector_flag[4];
#endif /* OCPP_H_ */
