/*
 * ocpp.c
 *
 *  Created on: 14-Sep-2023
 *      Author: Administrator
 */
#include "FLOAT2BYTE.h"
#include "ocpp.h"
#include "math.h"
#include "modbus.h"
#include "plc.h"
#include "delay.h"
#include "RFID.h"
#include "CAN.h"
#include "ADC.h"
#include "HMI.h"

bool delay19Completed = false, delay20Completed = false, delay21Completed = false, ocppwriteflag = false, ocppreadflag = false;
uint8_t ocppsenddata[256] = {0};
uint8_t ocppreceiveddata[9] = {0, 0, 0, 0, 0, 0, 3, 0, 0};
bool reset_acknowledgement = 0;
//float demoarray[20] = {256.78, 523.36, 248.56, 635.66, 25.13, 256.65, 325.96, 756.23, 6532.36, 895.89, 12.75, 36.36, 16.15, 896.69, 258.32, 651.85, 29.36, 26.24, 54.15, 5.87};
void OCPP_COMM();
void ocpprequestframe();
bool reset_failure = 0;
bool request_ocpp_flag = 0;
uint8_t counter_ocpp = 0;
bool date_time_setting_flag = 0;
bool evdisconnect_ocpp_updated[4] = {0};
uint8_t counter_plc_vehicle_error[4] = {0};
bool ocpp_comm_failure = 0;
uint8_t fault_counter[4] = {0};
uint8_t ocpp_comm_counter = 0;
uint8_t unlock_connector[4] = {0};
bool unlock_connector_flag[4] = {0};
uint8_t counter_rfid_invalid_expired[4] = {0};
bool invalid_expired_blocked_rfid = 0;

uint8_t stacklevel[4] = {0};
uint8_t chargingprofilekind[4] = {0};
bool recurrencykind[4] = {0};
bool chargingrateunit[4] = {0};
uint8_t chargingprofiletype[4] = {0};
uint8_t number_of_schedules[4] = {0};
bool schedulecompleteflag[4] = {0};
uint8_t length[4];

uint32_t duration[4] = {0};
START_SCHEDULE start_schedule[4] = {{0,0,0,0,0,0},{0,0,0,0,0,0},{0,0,0,0,0,0},{0,0,0,0,0,0}};

uint32_t smartchargingschedule_CPMP[3][2] = {{0, 0},{0, 0},{0, 0}};
uint32_t smartchargingschedule_TXDP[3][2] = {{0, 0},{0, 0},{0, 0}};
uint32_t smartchargingschedule_TXP[3][2] = {{0, 0},{0, 0},{0, 0}};
uint32_t smartchargingschedule_2_TXDP[3][2] = {{0, 0},{0, 0},{0, 0}};
uint32_t smartchargingschedule_2_TXP[3][2] = {{0, 0},{0, 0},{0, 0}};

uint32_t smartchargingschedule_A_CPMP[3][2] = {{0, 0},{0, 0},{0, 0}};
uint32_t smartchargingschedule_A_TXDP[3][2] = {{0, 0},{0, 0},{0, 0}};
uint32_t smartchargingschedule_A_TXP[3][2] = {{0, 0},{0, 0},{0, 0}};
uint32_t smartchargingschedule_2A_TXDP[3][2] = {{0, 0},{0, 0},{0, 0}};
uint32_t smartchargingschedule_2A_TXP[3][2] = {{0, 0},{0, 0},{0, 0}};

uint32_t finalschedule_1[6][2] = {{0,0},{0,0},{0,0},{0,0},{0,0},{0,0}};
uint32_t finalschedule_2[6][2] = {{0,0},{0,0},{0,0},{0,0},{0,0},{0,0}};

uint32_t total_time_sec[4] = {0};
uint32_t total_time_sec_final = 0;

uint8_t authkey[50] = {0};
uint8_t url[50] = {0};
uint8_t cpid[30] = {0};

RESERVED reserved[4] = {{0,0,0,0,0,0},{0,0,0,0,0,0},{0,0,0,0,0,0},{0,0,0,0,0,0}};
RESERVATION_COUNTER reservation_counter[4] = {{0,0},{0,0},{0,0},{0,0}};
uint8_t auth_key_save_ack = 0;
uint8_t url_save_ack = 0;
uint8_t cpid_save_ack = 0;
uint8_t reserved_gun = 0;
uint8_t bypass_config = 0;
uint8_t no_of_gun_config = 0;
uint8_t meter_type_ac = 0;
uint8_t meter_type_dc = 0;
uint8_t charging_mode_config = 0;
uint8_t rectifier_type_config = 0;
uint8_t power_config = 0;

volatile bool rxBufferEmpty             	= true;
volatile bool txBufferFull              	= true;
volatile bool txOnGoing                 	= false;
volatile bool rxOnGoing                		= false;

void esp32_callback_function(LPUART_Type *base, lpuart_handle_t *handle, status_t status, void *userData)
{
    if (kStatus_LPUART_TxIdle == status)
    {
        txBufferFull = false;
//        if(plc1_vehicle_error == 1 && counter_plc_vehicle_error[0] >= 5)
//        {
//        	evdisconnect_ocpp_updated[0] = 1;
//        	counter_plc_vehicle_error[0] = 0;
//        }
//        else if(plc1_vehicle_error == 1)
//        	counter_plc_vehicle_error[0]++;
//        else
//        	counter_plc_vehicle_error[0] = 0;
//
//        if(plc2_vehicle_error == 1 && counter_plc_vehicle_error[1] >= 5)
//        {
//        	evdisconnect_ocpp_updated[1] = 1;
//        	counter_plc_vehicle_error[1] = 0;
//        }
//        else if(plc2_vehicle_error == 1)
//        	counter_plc_vehicle_error[1]++;
//        else
//        	counter_plc_vehicle_error[1] = 0;

        hardware_fault_reset_ocpp();

//        if(gunstatus == 3 && fault_counter[0] >= 5)
//        {
//        	gunstatus = 5;
//        	fault_counter[0] = 0;
//        }
//        else if(gunstatus == 3)
//        	fault_counter[0]++;
//        else
//        	fault_counter[0] = 0;
//
//        if(gunstatus2 == 3 && fault_counter[1] >= 5)
//        {
//        	gunstatus2 = 5;
//        	fault_counter[1] = 0;
//        }
//        else if(gunstatus2 == 3)
//        	fault_counter[1]++;
//        else
//        	fault_counter[1] = 0;
    }

    if (kStatus_LPUART_RxIdle == status)
    {
        rxBufferEmpty = false;
        for(int i=0; i<no_of_guns; i++)
        {
        	if(schedulecompleteflag[i] == 1/* && counter_schedulecompleteflag[i] >= 2*/)
        	{
        		schedulecompleteflag[i] = 0;
//        		counter_schedulecompleteflag[i] = 0;
        	}
//        	else if(schedulecompleteflag[i] == 1)
//        		counter_schedulecompleteflag[i]++;
//        	else
//        		counter_schedulecompleteflag[i] = 0;
        }
    }
}

void reset_receive_buffer()
{
	for(int i=0; i<LPUART1_RX_BUFFER_SIZE; i++)
		LPUART1_rxBuffer[i] = 0;
}

void OCPP_COMM()
{
//	uint8_t Request[90] = {0x00};
	if(!txOnGoing)
	{
		txOnGoing = true;
		ocpprequestframe();
		/* SlaveID = modbusRequest[0] 												=> 1 byte
		 * FunctionCode = modbusRequest[1] 											=> 1 byte
		 * starting register address = modbusRequest[2] * 256 + modbusRequest[3]	=> 2 bytes
		 * quantity of registers = modbusRequest[4] * 256 + modbusRequest[5]		=> 2 bytes
		 * request CRC low byte														=> 1 byte
		 * request CRC high byte													=> 1 byte
		 * Total modbusRequest array size = no. of bytes of SlaveID + no. of bytes of FunctionCode + no. of bytes of starting register address + no. of bytes of quantity of registers + no. of bytes of CRC
		 * = 1 + 1 + 2 + 2 + 1 + 1 = 8 bytes
		 * */
		LPUART1_txTransfer.data = &ocppsenddata[0];
	    LPUART1_txTransfer.dataSize = 104;
	    status_t write_status = LPUART_TransferSendNonBlocking(LPUART1_PERIPHERAL, &LPUART1_handle, &LPUART1_txTransfer);
//	    ResetUID();
//		if(1 == ((gunstatus & 0b00001000) >> 3) && counter_rfid_invalid_expired[0] >= 10)
//		{
//			gunstatus &= 0b11110111;
//			counter_rfid_invalid_expired[0] = 0;
//		}
//		else if(1 == ((gunstatus & 0b00001000) >> 3))
//		{
//			counter_rfid_invalid_expired[0]++;
//		}
//		if(1 == ((gunstatus2 & 0b00001000) >> 3) && counter_rfid_invalid_expired[1] >= 10)
//		{
//			gunstatus2 &= 0b11110111;
//			counter_rfid_invalid_expired[1] = 0;
//		}
//		else if(1 == ((gunstatus2 & 0b00001000) >> 3))
//		{
//			counter_rfid_invalid_expired[1]++;
//		}
//		if(autocharge_authorize_mac_flag == 1)
//			autocharge_authorize_mac_flag = 0;
	}
	if(txOnGoing && !txBufferFull)
	{
		if(!rxOnGoing)
		{
			rxOnGoing = true;
			/* SlaveID = modbusRequest[0]																						=> 1 byte
			 * FunctionCode = modbusRequest[1]																					=> 1 byte
			 * bytecount = 2 * quantity of registers	=>	quantity of registers = modbusRequest[4]*256+modbusRequest[5]		=> 1 byte
			 * register value in bytes[0:2*quantity of registers-1]																=> (2 * quantity of registers) bytes
			 * CRC low byte																										=> 1 byte
			 * CRC high byte																									=> 1 byte
			 * Total modbusResponse array size = no. of bytes of SlaveID + no. of bytes of FunctionCode + no. of bytes of bytecount + no. of bytes of register value + no. of bytes of CRC
			 * = 1 + 1 + 1 + 2 * quantity of registers + 1 + 1
			 * = 2 * (modbusRequest[4] * 256 + modbusRequest[5]) + 5
			 * = 2 * modbusRequest[5] + 5 => modbusRequest[4] = 0 => starting register address = 0
			 * */
			LPUART1_rxTransfer.data = &LPUART1_rxBuffer[0];
			LPUART1_rxTransfer.dataSize = 126+2*QRCODE_MAX_LENGTH;
			status_t read_status = LPUART_TransferReceiveNonBlocking(LPUART1_PERIPHERAL, &LPUART1_handle, &LPUART1_rxTransfer, NULL);
			timeout_complete_flag[4] = 0;
			timeout_counter[4] = 0;
			timeout_flag[4] = 1;
		}
		if(timeout_complete_flag[4] == 1)
		{
			poll_flag[3] = 0;
			timeout_complete_flag[4] = 0;
			timeout_counter[4] = 0;
			timeout_flag[4] = 0;
			delay25Completed = false;
			txOnGoing = false;
			txBufferFull = true;
			rxOnGoing = false;
			rxBufferEmpty = true;
			module_plc_communication_flag = 1;
			last_CommSelection = CommSelection;
			if(ocpp_comm_counter >= 5)
			{
				ocpp_comm_failure = 1;
				ocpp_comm_counter = 0;
			}
			else
				ocpp_comm_counter++;
//			CommSelection = 1;
//			CommSelection = 6;
//			setCommSelection(6,3,5);
			WDOG_Refresh(WDOG1);
//			firsttimeenter = 1;
//			espcomm = false;
//			metercomm = true;
//			hmicomm = false;
		}
//		if(!delay25Completed)
//			Delay(300000, &delay25Completed);
//		else
//		{
//			delay25Completed = false;
//			txOnGoing = false;
//			txBufferFull = true;
//			rxOnGoing = false;
//			rxBufferEmpty = true;
//			module_plc_communication_flag = 1;
//			last_CommSelection = CommSelection;
//			if(ocpp_comm_counter >= 5)
//			{
//				ocpp_comm_failure = 1;
//				ocpp_comm_counter = 0;
//			}
//			else
//				ocpp_comm_counter++;
////			CommSelection = 1;
////			CommSelection = 6;
////			setCommSelection(6,3,5);
//			WDOG_Refresh(WDOG1);
//			firsttimeenter = 1;
////			espcomm = false;
////			metercomm = true;
////			hmicomm = false;
//		}
		if(rxOnGoing && !rxBufferEmpty)
		{
			static snvs_hp_rtc_datetime_t date_time_initialize;
			poll_flag[3] = 0;
			timeout_complete_flag[4] = 0;
			timeout_counter[4] = 0;
			timeout_flag[4] = 0;
			delayflag = false;
			delay25Completed = false;
			txOnGoing = false;
			txBufferFull = true;
			rxOnGoing = false;
			rxBufferEmpty = true;
			uint8_t ocpp_status;
			uint8_t reset_codes;
			static uint8_t last_reset_code = 1;
//			espcomm = false;
//			metercomm = true;
//			hmicomm = false;
			int i;
			for(i=0; i<10; i++)
			{
//				if(i<=2)
//				{
					if(LPUART1_rxBuffer[i] == 1 && LPUART1_rxBuffer[i+1] == 4 && LPUART1_rxBuffer[i+2] == 4/* && (LPUART1_rxBuffer[i+6] == 0x00 || LPUART1_rxBuffer[i+6] == 0x01 || LPUART1_rxBuffer[i+6] == 0x02)*/)
					{
//						LPUART_WriteBlocking(LPUART5, &LPUART1_rxBuffer[0], 8);
//						LPUART_WriteBlocking(LPUART5, "\n", 1);

						gun_command = LPUART1_rxBuffer[i+3] & 0b11;
						rfid_status = (LPUART1_rxBuffer[i+3] >> 2) & 0b11;
						txn_status = (LPUART1_rxBuffer[i+3] >> 4) & 0b1111;
		//				gun_command = ocppreceiveddata[3] & 0x01;
		//				gun_command2 = (ocppreceiveddata[3]>>1) & 0x01;
						ocpp_status = LPUART1_rxBuffer[i+4];
						gun_command2 = LPUART1_rxBuffer[i+5] & 0b11;
						rfid_status2 = (LPUART1_rxBuffer[i+5] >> 2) & 0b11;
						txn_status2 = (LPUART1_rxBuffer[i+5] >> 4) & 0b1111;
						reset_codes = LPUART1_rxBuffer[i+6] & 0b11;
						unlock_connector[0] = (LPUART1_rxBuffer[i+6] >> 3) & 0b11;
						unlock_connector[1] = (LPUART1_rxBuffer[i+6] >> 6) & 0b11;
//						QRCodeArraylength[0] = LPUART1_rxBuffer[i+7];
//						QRCodeArraylength[1] = LPUART1_rxBuffer[i+33];
//						if(2 == gun_command)
//							rfid_auth_flag_onetime_update = 0;
//						if(2 == gun_command2)
//							rfid_auth_flag_onetime_update2 = 0;
//						if(!date_time_setting_flag)
//						{
//							date_time_initialize.second = LPUART1_rxBuffer[i+35];
//							date_time_initialize.minute = LPUART1_rxBuffer[i+36];
//							date_time_initialize.hour = LPUART1_rxBuffer[i+37];
//							date_time_initialize.day = LPUART1_rxBuffer[i+38];
//							date_time_initialize.month = LPUART1_rxBuffer[i+39];
//							date_time_initialize.year = LPUART1_rxBuffer[i+40] + 2000;
//						}

						uint8_t j;
						for(j=0; j<QRCODE_MAX_LENGTH; j++)
							QRCodeArray[0][j] = LPUART1_rxBuffer[i+7+j];
						switch(no_of_guns)
						{
						case DUAL_GUN:
							for(j=0; j<QRCODE_MAX_LENGTH; j++)
								QRCodeArray[1][j] = LPUART1_rxBuffer[i+7+QRCODE_MAX_LENGTH+j];
							break;
						case TRIPLE_GUN:
							break;
						case QUADRUPLE_GUN:
							break;
						default:
							break;
						}

						stacklevel[0] = LPUART1_rxBuffer[i+7+2*QRCODE_MAX_LENGTH] & 0b1111;
						chargingprofilekind[0] = (LPUART1_rxBuffer[i+7+2*QRCODE_MAX_LENGTH] >> 4) & 0b11;
						recurrencykind[0] = (LPUART1_rxBuffer[i+7+2*QRCODE_MAX_LENGTH] >> 6) & 0b1;
						chargingrateunit[0] = (LPUART1_rxBuffer[i+7+2*QRCODE_MAX_LENGTH] >> 7) & 0b1;
						chargingprofiletype[0] = LPUART1_rxBuffer[i+8+2*QRCODE_MAX_LENGTH] & 0b11;
						number_of_schedules[0] = (LPUART1_rxBuffer[i+8+2*QRCODE_MAX_LENGTH] >> 2) & 0b111111;
//						if(chargingrateunit[0] == 0)
//						{
							start_schedule[0].day = LPUART1_rxBuffer[i+9+2*QRCODE_MAX_LENGTH];
							start_schedule[0].month = LPUART1_rxBuffer[i+10+2*QRCODE_MAX_LENGTH];
							start_schedule[0].year = LPUART1_rxBuffer[i+11+2*QRCODE_MAX_LENGTH];
							start_schedule[0].hour = LPUART1_rxBuffer[i+12+2*QRCODE_MAX_LENGTH];
							start_schedule[0].min = LPUART1_rxBuffer[i+13+2*QRCODE_MAX_LENGTH];
							start_schedule[0].sec = LPUART1_rxBuffer[i+14+2*QRCODE_MAX_LENGTH];
							duration[0] = LPUART1_rxBuffer[i+15+2*QRCODE_MAX_LENGTH] * 65536 + LPUART1_rxBuffer[i+16+2*QRCODE_MAX_LENGTH] * 256 + LPUART1_rxBuffer[i+17+2*QRCODE_MAX_LENGTH];
							smartchargingschedule_CPMP[0][0] = LPUART1_rxBuffer[i+18+2*QRCODE_MAX_LENGTH] * 65536 + LPUART1_rxBuffer[i+19+2*QRCODE_MAX_LENGTH] * 256 + LPUART1_rxBuffer[i+20+2*QRCODE_MAX_LENGTH];
							smartchargingschedule_CPMP[0][1] = LPUART1_rxBuffer[i+21+2*QRCODE_MAX_LENGTH] * 65536 + LPUART1_rxBuffer[i+22+2*QRCODE_MAX_LENGTH] * 256 + LPUART1_rxBuffer[i+23+2*QRCODE_MAX_LENGTH];
							smartchargingschedule_CPMP[1][0] = LPUART1_rxBuffer[i+24+2*QRCODE_MAX_LENGTH] * 65536 + LPUART1_rxBuffer[i+25+2*QRCODE_MAX_LENGTH] * 256 + LPUART1_rxBuffer[i+26+2*QRCODE_MAX_LENGTH];
							smartchargingschedule_CPMP[1][1] = LPUART1_rxBuffer[i+27+2*QRCODE_MAX_LENGTH] * 65536 + LPUART1_rxBuffer[i+28+2*QRCODE_MAX_LENGTH] * 256 + LPUART1_rxBuffer[i+29+2*QRCODE_MAX_LENGTH];
							smartchargingschedule_CPMP[2][0] = LPUART1_rxBuffer[i+30+2*QRCODE_MAX_LENGTH] * 65536 + LPUART1_rxBuffer[i+31+2*QRCODE_MAX_LENGTH] * 256 + LPUART1_rxBuffer[i+32+2*QRCODE_MAX_LENGTH];
							smartchargingschedule_CPMP[2][1] = LPUART1_rxBuffer[i+33+2*QRCODE_MAX_LENGTH] * 65536 + LPUART1_rxBuffer[i+34+2*QRCODE_MAX_LENGTH] * 256 + LPUART1_rxBuffer[i+35+2*QRCODE_MAX_LENGTH];
//						}
//						else
//						{
//							smartchargingschedule_A_CPMP[0][0] = LPUART1_rxBuffer[i+49] * 65536 + LPUART1_rxBuffer[i+50] * 256 + LPUART1_rxBuffer[i+51];
//							smartchargingschedule_A_CPMP[0][1] = LPUART1_rxBuffer[i+52];
//							smartchargingschedule_A_CPMP[1][0] = LPUART1_rxBuffer[i+53] * 65536 + LPUART1_rxBuffer[i+54] * 256 + LPUART1_rxBuffer[i+55];
//							smartchargingschedule_A_CPMP[1][1] = LPUART1_rxBuffer[i+56];
//							smartchargingschedule_A_CPMP[2][0] = LPUART1_rxBuffer[i+57] * 65536 + LPUART1_rxBuffer[i+58] * 256 + LPUART1_rxBuffer[i+59];
//							smartchargingschedule_A_CPMP[2][1] = LPUART1_rxBuffer[i+60];
//						}

						stacklevel[1] = LPUART1_rxBuffer[i+36+2*QRCODE_MAX_LENGTH] & 0b1111;
						chargingprofilekind[1] = (LPUART1_rxBuffer[i+36+2*QRCODE_MAX_LENGTH] >> 4) & 0b11;
						recurrencykind[1] = (LPUART1_rxBuffer[i+36+2*QRCODE_MAX_LENGTH] >> 6) & 0b1;
						chargingrateunit[1] = (LPUART1_rxBuffer[i+36+2*QRCODE_MAX_LENGTH] >> 7) & 0b1;
						chargingprofiletype[1] = LPUART1_rxBuffer[i+37+2*QRCODE_MAX_LENGTH] & 0b11;
						number_of_schedules[1] = (LPUART1_rxBuffer[i+37+2*QRCODE_MAX_LENGTH] >> 2) & 0b111111;
//						if(chargingrateunit[1] == 0)
//						{
						start_schedule[1].day = LPUART1_rxBuffer[i+38+2*QRCODE_MAX_LENGTH];
						start_schedule[1].month = LPUART1_rxBuffer[i+39+2*QRCODE_MAX_LENGTH];
						start_schedule[1].year = LPUART1_rxBuffer[i+40+2*QRCODE_MAX_LENGTH];
						start_schedule[1].hour = LPUART1_rxBuffer[i+41+2*QRCODE_MAX_LENGTH];
						start_schedule[1].min = LPUART1_rxBuffer[i+42+2*QRCODE_MAX_LENGTH];
						start_schedule[1].sec = LPUART1_rxBuffer[i+43+2*QRCODE_MAX_LENGTH];
						duration[1] = LPUART1_rxBuffer[i+44+2*QRCODE_MAX_LENGTH] * 65536 + LPUART1_rxBuffer[i+45+2*QRCODE_MAX_LENGTH] * 256 + LPUART1_rxBuffer[i+46+2*QRCODE_MAX_LENGTH];
						smartchargingschedule_TXDP[0][0] = LPUART1_rxBuffer[i+47+2*QRCODE_MAX_LENGTH] * 65536 + LPUART1_rxBuffer[i+48+2*QRCODE_MAX_LENGTH] * 256 + LPUART1_rxBuffer[i+49+2*QRCODE_MAX_LENGTH];
						smartchargingschedule_TXDP[0][1] = LPUART1_rxBuffer[i+50+2*QRCODE_MAX_LENGTH] * 65536 + LPUART1_rxBuffer[i+51+2*QRCODE_MAX_LENGTH] * 256 + LPUART1_rxBuffer[i+52+2*QRCODE_MAX_LENGTH];
						smartchargingschedule_TXDP[1][0] = LPUART1_rxBuffer[i+53+2*QRCODE_MAX_LENGTH] * 65536 + LPUART1_rxBuffer[i+54+2*QRCODE_MAX_LENGTH] * 256 + LPUART1_rxBuffer[i+55+2*QRCODE_MAX_LENGTH];
						smartchargingschedule_TXDP[1][1] = LPUART1_rxBuffer[i+56+2*QRCODE_MAX_LENGTH] * 65536 + LPUART1_rxBuffer[i+57+2*QRCODE_MAX_LENGTH] * 256 + LPUART1_rxBuffer[i+58+2*QRCODE_MAX_LENGTH];
						smartchargingschedule_TXDP[2][0] = LPUART1_rxBuffer[i+59+2*QRCODE_MAX_LENGTH] * 65536 + LPUART1_rxBuffer[i+60+2*QRCODE_MAX_LENGTH] * 256 + LPUART1_rxBuffer[i+61+2*QRCODE_MAX_LENGTH];
						smartchargingschedule_TXDP[2][1] = LPUART1_rxBuffer[i+62+2*QRCODE_MAX_LENGTH] * 65536 + LPUART1_rxBuffer[i+63+2*QRCODE_MAX_LENGTH] * 256 + LPUART1_rxBuffer[i+64+2*QRCODE_MAX_LENGTH];
//						}
//						else
//						{
//							smartchargingschedule_A_TXDP[0][0] = LPUART1_rxBuffer[i+63] * 65536 + LPUART1_rxBuffer[i+64] * 256 + LPUART1_rxBuffer[i+65];
//							smartchargingschedule_A_TXDP[0][1] = LPUART1_rxBuffer[i+66];
//							smartchargingschedule_A_TXDP[1][0] = LPUART1_rxBuffer[i+67] * 65536 + LPUART1_rxBuffer[i+68] * 256 + LPUART1_rxBuffer[i+69];
//							smartchargingschedule_A_TXDP[1][1] = LPUART1_rxBuffer[i+70];
//							smartchargingschedule_A_TXDP[2][0] = LPUART1_rxBuffer[i+71] * 65536 + LPUART1_rxBuffer[i+72] * 256 + LPUART1_rxBuffer[i+73];
//							smartchargingschedule_A_TXDP[2][1] = LPUART1_rxBuffer[i+74];
//						}

						stacklevel[2] = LPUART1_rxBuffer[i+65+2*QRCODE_MAX_LENGTH] & 0b1111;
						chargingprofilekind[2] = (LPUART1_rxBuffer[i+65+2*QRCODE_MAX_LENGTH] >> 4) & 0b11;
						recurrencykind[2] = (LPUART1_rxBuffer[i+65+2*QRCODE_MAX_LENGTH] >> 6) & 0b1;
						chargingrateunit[2] = (LPUART1_rxBuffer[i+65+2*QRCODE_MAX_LENGTH] >> 7) & 0b1;
						chargingprofiletype[2] = LPUART1_rxBuffer[i+66+2*QRCODE_MAX_LENGTH] & 0b11;
						number_of_schedules[2] = (LPUART1_rxBuffer[i+66+2*QRCODE_MAX_LENGTH] >> 2) & 0b111111;
//						if(chargingrateunit[2] == 0)
//						{
						start_schedule[2].day = LPUART1_rxBuffer[i+67+2*QRCODE_MAX_LENGTH];
						start_schedule[2].month = LPUART1_rxBuffer[i+68+2*QRCODE_MAX_LENGTH];
						start_schedule[2].year = LPUART1_rxBuffer[i+69+2*QRCODE_MAX_LENGTH];
						start_schedule[2].hour = LPUART1_rxBuffer[i+70+2*QRCODE_MAX_LENGTH];
						start_schedule[2].min = LPUART1_rxBuffer[i+71+2*QRCODE_MAX_LENGTH];
						start_schedule[2].sec = LPUART1_rxBuffer[i+72+2*QRCODE_MAX_LENGTH];
						duration[2] = LPUART1_rxBuffer[i+73+2*QRCODE_MAX_LENGTH] * 65536 + LPUART1_rxBuffer[i+74+2*QRCODE_MAX_LENGTH] * 256 + LPUART1_rxBuffer[i+75+2*QRCODE_MAX_LENGTH];
						smartchargingschedule_2_TXDP[0][0] = LPUART1_rxBuffer[i+76+2*QRCODE_MAX_LENGTH] * 65536 + LPUART1_rxBuffer[i+77+2*QRCODE_MAX_LENGTH] * 256 + LPUART1_rxBuffer[i+78+2*QRCODE_MAX_LENGTH];
						smartchargingschedule_2_TXDP[0][1] = LPUART1_rxBuffer[i+79+2*QRCODE_MAX_LENGTH] * 65536 + LPUART1_rxBuffer[i+80+2*QRCODE_MAX_LENGTH] * 256 + LPUART1_rxBuffer[i+81+2*QRCODE_MAX_LENGTH];
						smartchargingschedule_2_TXDP[1][0] = LPUART1_rxBuffer[i+82+2*QRCODE_MAX_LENGTH] * 65536 + LPUART1_rxBuffer[i+83+2*QRCODE_MAX_LENGTH] * 256 + LPUART1_rxBuffer[i+84+2*QRCODE_MAX_LENGTH];
						smartchargingschedule_2_TXDP[1][1] = LPUART1_rxBuffer[i+85+2*QRCODE_MAX_LENGTH] * 65536 + LPUART1_rxBuffer[i+86+2*QRCODE_MAX_LENGTH] * 256 + LPUART1_rxBuffer[i+87+2*QRCODE_MAX_LENGTH];
						smartchargingschedule_2_TXDP[2][0] = LPUART1_rxBuffer[i+88+2*QRCODE_MAX_LENGTH] * 65536 + LPUART1_rxBuffer[i+89+2*QRCODE_MAX_LENGTH] * 256 + LPUART1_rxBuffer[i+90+2*QRCODE_MAX_LENGTH];
						smartchargingschedule_2_TXDP[2][1] = LPUART1_rxBuffer[i+91+2*QRCODE_MAX_LENGTH] * 65536 + LPUART1_rxBuffer[i+92+2*QRCODE_MAX_LENGTH] * 256 + LPUART1_rxBuffer[i+93+2*QRCODE_MAX_LENGTH];

						reserved_gun = LPUART1_rxBuffer[i+103+2*QRCODE_MAX_LENGTH];

						if(reserved_gun != 0)
						{
							reserved[reserved_gun - 1].day = LPUART1_rxBuffer[i+94+2*QRCODE_MAX_LENGTH];
							reserved[reserved_gun - 1].month = LPUART1_rxBuffer[i+95+2*QRCODE_MAX_LENGTH];
							reserved[reserved_gun - 1].year = LPUART1_rxBuffer[i+96+2*QRCODE_MAX_LENGTH];
							reserved[reserved_gun - 1].hour = LPUART1_rxBuffer[i+97+2*QRCODE_MAX_LENGTH];
							reserved[reserved_gun - 1].min = LPUART1_rxBuffer[i+98+2*QRCODE_MAX_LENGTH];
							reserved[reserved_gun - 1].sec = LPUART1_rxBuffer[i+99+2*QRCODE_MAX_LENGTH];
							display("res", 3);
							displaydecimaldata8bit(&reserved_gun, 1);
							displaydecimaldata8bit(&(reserved[reserved_gun - 1].day), 1);
							displaydecimaldata8bit(&(reserved[reserved_gun - 1].month), 1);
							displaydecimaldata8bit(&(reserved[reserved_gun - 1].year), 1);
							displaydecimaldata8bit(&(reserved[reserved_gun - 1].hour), 1);
							displaydecimaldata8bit(&(reserved[reserved_gun - 1].min), 1);
							displaydecimaldata8bit(&(reserved[reserved_gun - 1].sec), 1);
							display("res_count", 9);
							displaydecimaldata8bit(&reserved_gun, 1);
							displaydecimaldata8bit(&(reservation_counter[reserved_gun - 1].hour), 1);
							displaydecimaldata8bit(&(reservation_counter[reserved_gun - 1].min), 1);

						}
//						auth_key_save_ack = LPUART1_rxBuffer[i+100+2*QRCODE_MAX_LENGTH];
//						url_save_ack = LPUART1_rxBuffer[i+101+2*QRCODE_MAX_LENGTH];
//						cpid_save_ack = LPUART1_rxBuffer[i+102+2*QRCODE_MAX_LENGTH];
						powerloss_data_from_esp32[0] = LPUART1_rxBuffer[i+104+2*QRCODE_MAX_LENGTH];
						powerloss_data_from_esp32[1] = LPUART1_rxBuffer[i+105+2*QRCODE_MAX_LENGTH];
						display("ESP_POWERLOSS: ", 15);
						displaydecimaldata8bit(&powerloss_data_from_esp32[0], 2);
						rfid_auth_flag = LPUART1_rxBuffer[i+106+2*QRCODE_MAX_LENGTH];
						bypass_config = LPUART1_rxBuffer[i+107+2*QRCODE_MAX_LENGTH];
						no_of_gun_config = LPUART1_rxBuffer[i+108+2*QRCODE_MAX_LENGTH];
						meter_type_ac = LPUART1_rxBuffer[i+109+2*QRCODE_MAX_LENGTH];
						meter_type_dc = LPUART1_rxBuffer[i+110+2*QRCODE_MAX_LENGTH];
						charging_mode_config = LPUART1_rxBuffer[i+111+2*QRCODE_MAX_LENGTH];
						rectifier_type_config = LPUART1_rxBuffer[i+112+2*QRCODE_MAX_LENGTH];
						power_config = LPUART1_rxBuffer[i+113+2*QRCODE_MAX_LENGTH];
//						reserved_gun = LPUART1_rxBuffer[i+103+2*QRCODE_MAX_LENGTH];

//						}
//						else
//						{
//							smartchargingschedule_2A_TXDP[0][0] = LPUART1_rxBuffer[i+77] * 65536 + LPUART1_rxBuffer[i+78] * 256 + LPUART1_rxBuffer[i+79];
//							smartchargingschedule_2A_TXDP[0][1] = LPUART1_rxBuffer[i+80];
//							smartchargingschedule_2A_TXDP[1][0] = LPUART1_rxBuffer[i+81] * 65536 + LPUART1_rxBuffer[i+82] * 256 + LPUART1_rxBuffer[i+83];
//							smartchargingschedule_2A_TXDP[1][1] = LPUART1_rxBuffer[i+84];
//							smartchargingschedule_2A_TXDP[2][0] = LPUART1_rxBuffer[i+85] * 65536 + LPUART1_rxBuffer[i+86] * 256 + LPUART1_rxBuffer[i+87];
//							smartchargingschedule_2A_TXDP[2][1] = LPUART1_rxBuffer[i+88];
//						}

//						static uint8_t last_auto_charge_flag2 = 2;
//						auto_charge_flag2 = LPUART1_rxBuffer[i+7+2*QRCODE_MAX_LENGTH];
//						if(auto_charge_flag2 == 0 && last_auto_charge_flag2 != auto_charge_flag2 && last_auto_charge_flag2 == 1)
//							NVIC_SystemReset();
//						last_auto_charge_flag2 = auto_charge_flag2;
						if(i<=2)
						{
//							switch(no_of_guns)
//							{
//							case DUAL_GUN:
//								for(j=0; j<12; j++)
//									QRCodeArray[1][j] = LPUART1_rxBuffer[i+19+j];
//								break;
//							case TRIPLE_GUN:
//								break;
//							case QUADRUPLE_GUN:
//								break;
//							default:
//								break;
//							}
							if(gun_command == 0x01)
								transaction_id[0] = LPUART1_rxBuffer[i+114+2*QRCODE_MAX_LENGTH]*16777216+LPUART1_rxBuffer[i+115+2*QRCODE_MAX_LENGTH]*65536+LPUART1_rxBuffer[i+116+2*QRCODE_MAX_LENGTH]*256+LPUART1_rxBuffer[i+117+2*QRCODE_MAX_LENGTH];
							if(gun_command2 == 0x01)
								transaction_id[1] = LPUART1_rxBuffer[i+114+2*QRCODE_MAX_LENGTH]*16777216+LPUART1_rxBuffer[i+115+2*QRCODE_MAX_LENGTH]*65536+LPUART1_rxBuffer[i+116+2*QRCODE_MAX_LENGTH]*256+LPUART1_rxBuffer[i+117+2*QRCODE_MAX_LENGTH];
							date_time_initialize.second = LPUART1_rxBuffer[i+118+2*QRCODE_MAX_LENGTH];
							date_time_initialize.minute = LPUART1_rxBuffer[i+119+2*QRCODE_MAX_LENGTH];
							date_time_initialize.hour = LPUART1_rxBuffer[i+120+2*QRCODE_MAX_LENGTH];
							date_time_initialize.day = LPUART1_rxBuffer[i+121+2*QRCODE_MAX_LENGTH];
							date_time_initialize.month = LPUART1_rxBuffer[i+122+2*QRCODE_MAX_LENGTH];
							date_time_initialize.year = LPUART1_rxBuffer[i+123+2*QRCODE_MAX_LENGTH] + 2000;
						}
						else
						{
//							switch(no_of_guns)
//							{
//							case DUAL_GUN:
//								for(j=0; j<12; j++)
//									QRCodeArray[1][j] = LPUART1_rxBuffer[i+19+j];
////								if(i<=6)
////								{
////									for(j=0; j<12; j++)
////										QRCodeArray[1][j] = LPUART1_rxBuffer[i+19+j];
////								}
////								else
////								{
////									for(j=0;j<(37-(i+19));j++)
////										QRCodeArray[1][j] = LPUART1_rxBuffer[i+19+j];
////									for(k=0;k<(12-j);k++)
////										QRCodeArray[1][k+j] = LPUART1_rxBuffer[k];
////								}
//								break;
//							case TRIPLE_GUN:
//								break;
//							case QUADRUPLE_GUN:
//								break;
//							default:
//								break;
//							}
							switch(i)
							{
								case 3:
									if(gun_command == 0x01)
										transaction_id[0] = LPUART1_rxBuffer[i+114+2*QRCODE_MAX_LENGTH]*16777216+LPUART1_rxBuffer[i+115+2*QRCODE_MAX_LENGTH]*65536+LPUART1_rxBuffer[i+116+2*QRCODE_MAX_LENGTH]*256+LPUART1_rxBuffer[i+117+2*QRCODE_MAX_LENGTH];
									if(gun_command2 == 0x01)
										transaction_id[1] = LPUART1_rxBuffer[i+114+2*QRCODE_MAX_LENGTH]*16777216+LPUART1_rxBuffer[i+115+2*QRCODE_MAX_LENGTH]*65536+LPUART1_rxBuffer[i+116+2*QRCODE_MAX_LENGTH]*256+LPUART1_rxBuffer[i+117+2*QRCODE_MAX_LENGTH];
									date_time_initialize.second = LPUART1_rxBuffer[i+118+2*QRCODE_MAX_LENGTH];
									date_time_initialize.minute = LPUART1_rxBuffer[i+119+2*QRCODE_MAX_LENGTH];
									date_time_initialize.hour = LPUART1_rxBuffer[i+120+2*QRCODE_MAX_LENGTH];
									date_time_initialize.day = LPUART1_rxBuffer[i+121+2*QRCODE_MAX_LENGTH];
									date_time_initialize.month = LPUART1_rxBuffer[i+122+2*QRCODE_MAX_LENGTH];
									date_time_initialize.year = LPUART1_rxBuffer[i-3] + 2000;
									break;
								case 4:
									if(gun_command == 0x01)
										transaction_id[0] = LPUART1_rxBuffer[i+114+2*QRCODE_MAX_LENGTH]*16777216+LPUART1_rxBuffer[i+115+2*QRCODE_MAX_LENGTH]*65536+LPUART1_rxBuffer[i+116+2*QRCODE_MAX_LENGTH]*256+LPUART1_rxBuffer[i+117+2*QRCODE_MAX_LENGTH];
									if(gun_command2 == 0x01)
										transaction_id[1] = LPUART1_rxBuffer[i+114+2*QRCODE_MAX_LENGTH]*16777216+LPUART1_rxBuffer[i+115+2*QRCODE_MAX_LENGTH]*65536+LPUART1_rxBuffer[i+116+2*QRCODE_MAX_LENGTH]*256+LPUART1_rxBuffer[i+117+2*QRCODE_MAX_LENGTH];
									date_time_initialize.second = LPUART1_rxBuffer[i+118+2*QRCODE_MAX_LENGTH];
									date_time_initialize.minute = LPUART1_rxBuffer[i+119+2*QRCODE_MAX_LENGTH];
									date_time_initialize.hour = LPUART1_rxBuffer[i+120+2*QRCODE_MAX_LENGTH];
									date_time_initialize.day = LPUART1_rxBuffer[i+121+2*QRCODE_MAX_LENGTH];
									date_time_initialize.month = LPUART1_rxBuffer[i-4];
									date_time_initialize.year = LPUART1_rxBuffer[i-3] + 2000;
									break;
								case 5:
									if(gun_command == 0x01)
										transaction_id[0] = LPUART1_rxBuffer[i+114+2*QRCODE_MAX_LENGTH]*16777216+LPUART1_rxBuffer[i+115+2*QRCODE_MAX_LENGTH]*65536+LPUART1_rxBuffer[i+116+2*QRCODE_MAX_LENGTH]*256+LPUART1_rxBuffer[i+117+2*QRCODE_MAX_LENGTH];
									if(gun_command2 == 0x01)
										transaction_id[1] = LPUART1_rxBuffer[i+114+2*QRCODE_MAX_LENGTH]*16777216+LPUART1_rxBuffer[i+115+2*QRCODE_MAX_LENGTH]*65536+LPUART1_rxBuffer[i+116+2*QRCODE_MAX_LENGTH]*256+LPUART1_rxBuffer[i+117+2*QRCODE_MAX_LENGTH];
									date_time_initialize.second = LPUART1_rxBuffer[i+118+2*QRCODE_MAX_LENGTH];
									date_time_initialize.minute = LPUART1_rxBuffer[i+119+2*QRCODE_MAX_LENGTH];
									date_time_initialize.hour = LPUART1_rxBuffer[i+120+2*QRCODE_MAX_LENGTH];
									date_time_initialize.day = LPUART1_rxBuffer[i-5];
									date_time_initialize.month = LPUART1_rxBuffer[i-4];
									date_time_initialize.year = LPUART1_rxBuffer[i-3] + 2000;
									break;
								case 6:
									if(gun_command == 0x01)
										transaction_id[0] = LPUART1_rxBuffer[i+114+2*QRCODE_MAX_LENGTH]*16777216+LPUART1_rxBuffer[i+115+2*QRCODE_MAX_LENGTH]*65536+LPUART1_rxBuffer[i+116+2*QRCODE_MAX_LENGTH]*256+LPUART1_rxBuffer[i+117+2*QRCODE_MAX_LENGTH];
									if(gun_command2 == 0x01)
										transaction_id[1] = LPUART1_rxBuffer[i+114+2*QRCODE_MAX_LENGTH]*16777216+LPUART1_rxBuffer[i+115+2*QRCODE_MAX_LENGTH]*65536+LPUART1_rxBuffer[i+116+2*QRCODE_MAX_LENGTH]*256+LPUART1_rxBuffer[i+117+2*QRCODE_MAX_LENGTH];
									date_time_initialize.second = LPUART1_rxBuffer[i+118+2*QRCODE_MAX_LENGTH];
									date_time_initialize.minute = LPUART1_rxBuffer[i+119+2*QRCODE_MAX_LENGTH];
									date_time_initialize.hour = LPUART1_rxBuffer[i-6];
									date_time_initialize.day = LPUART1_rxBuffer[i-5];
									date_time_initialize.month = LPUART1_rxBuffer[i-4];
									date_time_initialize.year = LPUART1_rxBuffer[i-3] + 2000;
									break;
								case 7:
									if(gun_command == 0x01)
										transaction_id[0] = LPUART1_rxBuffer[i+114+2*QRCODE_MAX_LENGTH]*16777216+LPUART1_rxBuffer[i+115+2*QRCODE_MAX_LENGTH]*65536+LPUART1_rxBuffer[i+116+2*QRCODE_MAX_LENGTH]*256+LPUART1_rxBuffer[i+117+2*QRCODE_MAX_LENGTH];
									if(gun_command2 == 0x01)
										transaction_id[1] = LPUART1_rxBuffer[i+114+2*QRCODE_MAX_LENGTH]*16777216+LPUART1_rxBuffer[i+115+2*QRCODE_MAX_LENGTH]*65536+LPUART1_rxBuffer[i+116+2*QRCODE_MAX_LENGTH]*256+LPUART1_rxBuffer[i+117+2*QRCODE_MAX_LENGTH];
									date_time_initialize.second = LPUART1_rxBuffer[i+118+2*QRCODE_MAX_LENGTH];
									date_time_initialize.minute = LPUART1_rxBuffer[i-7];
									date_time_initialize.hour = LPUART1_rxBuffer[i-6];
									date_time_initialize.day = LPUART1_rxBuffer[i-5];
									date_time_initialize.month = LPUART1_rxBuffer[i-4];
									date_time_initialize.year = LPUART1_rxBuffer[i-3] + 2000;
									break;
								case 8:
									if(gun_command == 0x01)
										transaction_id[0] = LPUART1_rxBuffer[i+114+2*QRCODE_MAX_LENGTH]*16777216+LPUART1_rxBuffer[i+115+2*QRCODE_MAX_LENGTH]*65536+LPUART1_rxBuffer[i+116+2*QRCODE_MAX_LENGTH]*256+LPUART1_rxBuffer[i+117+2*QRCODE_MAX_LENGTH];
									if(gun_command2 == 0x01)
										transaction_id[1] = LPUART1_rxBuffer[i+114+2*QRCODE_MAX_LENGTH]*16777216+LPUART1_rxBuffer[i+115+2*QRCODE_MAX_LENGTH]*65536+LPUART1_rxBuffer[i+116+2*QRCODE_MAX_LENGTH]*256+LPUART1_rxBuffer[i+117+2*QRCODE_MAX_LENGTH];
									date_time_initialize.second = LPUART1_rxBuffer[i-8];
									date_time_initialize.minute = LPUART1_rxBuffer[i-7];
									date_time_initialize.hour = LPUART1_rxBuffer[i-6];
									date_time_initialize.day = LPUART1_rxBuffer[i-5];
									date_time_initialize.month = LPUART1_rxBuffer[i-4];
									date_time_initialize.year = LPUART1_rxBuffer[i-3] + 2000;
									break;
								case 9:
									if(gun_command == 0x01)
										transaction_id[0] = LPUART1_rxBuffer[i+114+2*QRCODE_MAX_LENGTH]*16777216+LPUART1_rxBuffer[i+115+2*QRCODE_MAX_LENGTH]*65536+LPUART1_rxBuffer[i+116+2*QRCODE_MAX_LENGTH]*256+LPUART1_rxBuffer[i-9];
									if(gun_command2 == 0x01)
										transaction_id[1] = LPUART1_rxBuffer[i+114+2*QRCODE_MAX_LENGTH]*16777216+LPUART1_rxBuffer[i+115+2*QRCODE_MAX_LENGTH]*65536+LPUART1_rxBuffer[i+116+2*QRCODE_MAX_LENGTH]*256+LPUART1_rxBuffer[i-9];
									date_time_initialize.second = LPUART1_rxBuffer[i-8];
									date_time_initialize.minute = LPUART1_rxBuffer[i-7];
									date_time_initialize.hour = LPUART1_rxBuffer[i-6];
									date_time_initialize.day = LPUART1_rxBuffer[i-5];
									date_time_initialize.month = LPUART1_rxBuffer[i-4];
									date_time_initialize.year = LPUART1_rxBuffer[i-3] + 2000;
									break;
							}
						}
						ocpp_comm_failure = 0;
						ocpp_comm_counter = 0;
						break;
					}
//				}
//				else if(i>2 && i<=6)
//				{
//					if(LPUART1_rxBuffer[i] == 1 && LPUART1_rxBuffer[i+1] == 4 && LPUART1_rxBuffer[i+2] == 4 && (LPUART1_rxBuffer[i-3] == 0x00 || LPUART1_rxBuffer[i-3] == 0x01 || LPUART1_rxBuffer[i-3] == 0x02))
//					{
////						LPUART_WriteBlocking(LPUART5, &LPUART1_rxBuffer[0], 8);
////						LPUART_WriteBlocking(LPUART5, "\n", 1);
//
//						if(i<6)
//						{
//							gun_command = LPUART1_rxBuffer[i+3] & 0b11;
//							rfid_status = (LPUART1_rxBuffer[i+3] >> 2) & 0b11;
//							txn_status = (LPUART1_rxBuffer[i+3] >> 4) & 0b1111;
//						}
//						else
//						{
//							gun_command = LPUART1_rxBuffer[i-6] & 0b11;
//							rfid_status = (LPUART1_rxBuffer[i-6] >> 2) & 0b11;
//							txn_status = (LPUART1_rxBuffer[i-6] >> 4) & 0b1111;
//						}
//		//				gun_command = ocppreceiveddata[3] & 0x01;
//		//				gun_command2 = (ocppreceiveddata[3]>>1) & 0x01;
//						if(i<5)
//							ocpp_status = LPUART1_rxBuffer[i+4];
//						else
//							ocpp_status = LPUART1_rxBuffer[i-5];
//						if(i<4)
//							gun_command2 = LPUART1_rxBuffer[i+5] & 0b11;
//						else
//							gun_command2 = LPUART1_rxBuffer[i-4] & 0b11;
//						reset_codes = LPUART1_rxBuffer[i-3];
//
//						break;
//					}
//				}
//				else if(i == 7)
//				{
//					if(LPUART1_rxBuffer[i] == 1 && LPUART1_rxBuffer[i+1] == 4 && LPUART1_rxBuffer[i-7] == 4 && (LPUART1_rxBuffer[i-3] == 0x00 || LPUART1_rxBuffer[i-3] == 0x01 || LPUART1_rxBuffer[i-3] == 0x02))
//					{
////						LPUART_WriteBlocking(LPUART5, &LPUART1_rxBuffer[0], 8);
////						LPUART_WriteBlocking(LPUART5, "\n", 1);
//
//						gun_command = LPUART1_rxBuffer[i-6] & 0b11;
//						rfid_status = (LPUART1_rxBuffer[i-6] >> 2) & 0b11;
//						txn_status = (LPUART1_rxBuffer[i-6] >> 4) & 0b1111;
//		//				gun_command = ocppreceiveddata[3] & 0x01;
//		//				gun_command2 = (ocppreceiveddata[3]>>1) & 0x01;
//						ocpp_status = LPUART1_rxBuffer[i-5];
//						gun_command2 = LPUART1_rxBuffer[i-4] & 0b11;
//						rfid_status2 = (LPUART1_rxBuffer[i-4] >> 2) & 0b11;
//						txn_status2 = (LPUART1_rxBuffer[i-4] >> 4) & 0b1111;
//						reset_codes = LPUART1_rxBuffer[i-3];
//
//						break;
//					}
//				}
//				else
//				{
//					if(LPUART1_rxBuffer[i] == 1 && LPUART1_rxBuffer[i-8] == 4 && LPUART1_rxBuffer[i-7] == 4 && (LPUART1_rxBuffer[i-3] == 0x00 || LPUART1_rxBuffer[i-3] == 0x01 || LPUART1_rxBuffer[i-3] == 0x02))
//					{
////						LPUART_WriteBlocking(LPUART5, &LPUART1_rxBuffer[0], 8);
////						LPUART_WriteBlocking(LPUART5, "\n", 1);
//
//						gun_command = LPUART1_rxBuffer[i-6] & 0b11;
//						rfid_status = (LPUART1_rxBuffer[i-6] >> 2) & 0b11;
//						txn_status = (LPUART1_rxBuffer[i-6] >> 4) & 0b11;
//		//				gun_command = ocppreceiveddata[3] & 0x01;
//		//				gun_command2 = (ocppreceiveddata[3]>>1) & 0x01;
//						ocpp_status = LPUART1_rxBuffer[i-5];
//						gun_command2 = LPUART1_rxBuffer[i-4] & 0b11;
//						rfid_status2 = (LPUART1_rxBuffer[i-4] >> 2) & 0b11;
//						txn_status2 = (LPUART1_rxBuffer[i-4] >> 4) & 0b1111;
//						reset_codes = LPUART1_rxBuffer[i-3];
//
//						break;
//					}
//				}
			}
			if(i<10)
			{

				display("OCPP\n\r", 6);
//				SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//				LPUART_WriteBlocking(debuggingLPUART, &ocppreceiveddata[0], 9);
    	        displaydecimaldata8bit(&LPUART1_rxBuffer[0], 187);
//    	        SDK_DelayAtLeastUs(50, CLOCK_GetFreq(kCLOCK_CpuClk));
    	        display("\n\r", 2);
//    	        SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));

			if(firsttimefault == 1 && (chargeinfo.ControlPilotState == 1 || chargeinfo.ControlPilotState == 2 || chargeinfo.ControlPilotState == 3) && !plug_n_play)
			{
				if(gunstatus == 0 && gun_command == 1 && (txn_status == 0 || txn_status == 5 || txn_status == 6 || txn_status == 7)/* && cms_status == cms_connected/* && gunselection == 1*/)
				{
//					if(rfid_auth_flag == 4 || rfid_auth_flag == 1)
//					{
////						rfid_gun_map[0] = temp_rfid;
//						if(!rfid_auth_flag_onetime_update)
//						{
////							rfid_auth_flag = 1;
//							rfid_auth_flag_onetime_update = 1;
//						}
//					}
//					else
//					{
//						if(!rfid_auth_flag_onetime_update)
//						{
//							rfid_auth_flag = 22;
//							rfid_auth_flag_onetime_update = 1;
//						}
//					}

					if(!rfid_auth_flag_onetime_update)
					{
						rfid_auth_flag = 22;
						rfid_auth_flag_onetime_update = 1;
					}

//						LPUART_WriteBlocking(debuggingLPUART, "OCPP2\n", 6);
//						LPUART_WriteBlocking(debuggingLPUART, &evsedcstatus.EVSEStatusCode, 1);
					//				LPUART_WriteBlocking(debuggingLPUART, "OCPP\n", 5);
//										display("OCPP2\n\r", 7);
					//				LPUART_WriteBlocking(debuggingLPUART, &ocppreceiveddata[0], 9);
//						    	        displaydecimaldata((uint32_t*)&evsedcstatus.EVSEStatusCode, 1);
//						    	        display("\n\r", 2);
					if(evsedcstatus.EVSEStatusCode == 0x0c/* && rfid_auth_flag != 22 && rfid_auth_flag != 1*/)
					{
						evsedcstatus.EVSEStatusCode = 0x01;
						if(gunstatus == 0 && (gun_command == 1 || gun_command == 2))
							gunstatus = 1;
						charging_flag[0] = 1;
					}
			//    	    								rfid = false;
//					if(!rfid_auth_flag_onetime_update)
//					{
//						rfid_auth_flag = 1;
//						rfid_auth_flag_onetime_update = 1;
//					}
//						gunselection = 0;
					counter_ocpp = 0;
//										ResetUID();
			//    	    								LPUART_WriteBlocking(LPUART1_PERIPHERAL, "\nstart!\n", 8);	/*........7-Byte RFID.........*/
			//    	    								LPUART_WriteBlocking(LPUART1_PERIPHERAL, &uid.uidByte[0], 7);	/*........7-Byte RFID.........*/
				}
				else if((gunstatus == 0 || gunstatus == 1 || gunstatus == 2) && gun_command == 3/* && cms_status == cms_connected/* && gunselection == 1*/)
				{
//					if(rfid_auth_flag == 4 || rfid_auth_flag == 1)
//					{
//						if(!rfid_auth_flag_onetime_update)
//						{
////							rfid_auth_flag = 1;
//							gunstatus_display = 24;
//							rfid_auth_flag_onetime_update = 1;
//							if(session_end_reason[0] == 30)
//								session_end_reason[0] = 24;
//						}
//					}
//					else
//					{
//						if(!rfid_auth_flag_onetime_update)
//						{
//							rfid_auth_flag = 22;
//							gunstatus_display = 25;
//							rfid_auth_flag_onetime_update = 1;
//							if(session_end_reason[0] == 30)
//								session_end_reason[0] = 25;
//						}
//					}

					if(!rfid_auth_flag_onetime_update)
					{
						rfid_auth_flag = 22;
						gunstatus_display = 25;
						rfid_auth_flag_onetime_update = 1;
						if(session_end_reason[0] == 30)
							session_end_reason[0] = 25;
					}
//					rfid_gun_map[0] = 0x00000000;
					temp_rfid = 0x00000000;
					display("\n\rstop rfid_remote charge...\n\r", 30);
					if(evsedcstatus.EVSEStatusCode == 0x01)
						evsedcstatus.EVSEStatusCode = 0x02;
					if(1 == GPIO_PinRead(GPIO2, 19U))
					{
						GPIO_PinWrite(GPIO2, 19U, 0U);
						display("\n\rF10",5);
					}
					RFID_REMOTE_STOP_FLAG[0] = 1;
			//    	    								rfid = false;
//					if(!rfid_auth_flag_onetime_update)
//					{
//						rfid_auth_flag = 1;
//						rfid_auth_flag_onetime_update = 1;
//					}
//						gunselection = 0;
					counter_ocpp = 0;
//										ResetUID();
			//    	    								LPUART_WriteBlocking(LPUART1_PERIPHERAL, "\nstop!\n", 7);	/*........7-Byte RFID.........*/
			//    	    								LPUART_WriteBlocking(LPUART1_PERIPHERAL, &uid.uidByte[0], 7);	/*........7-Byte RFID.........*/
				}
			}
			if(firsttimefault2 == 1 && (chargeinfo_1.ControlPilotState_1 == 1 || chargeinfo_1.ControlPilotState_1 == 2 || chargeinfo_1.ControlPilotState_1 == 3) && !plug_n_play2)
			{
				if(gunstatus2 == 0 && gun_command2 == 1 && (txn_status2 == 0 || txn_status2 == 5 || txn_status2 == 6 || txn_status2 == 7)/* && cms_status == cms_connected/* && gunselection == 2*/)
				{
//					if(rfid_auth_flag == 4 || rfid_auth_flag == 1)
//					{
////						rfid_gun_map[1] = temp_rfid;
//						if(!rfid_auth_flag_onetime_update2)
//						{
////							rfid_auth_flag = 1;
//							rfid_auth_flag_onetime_update2 = 1;
//						}
//					}
//					else
//					{
//						if(!rfid_auth_flag_onetime_update2)
//						{
//							rfid_auth_flag = 22;
//							rfid_auth_flag_onetime_update2 = 1;
//						}
//					}
					if(!rfid_auth_flag_onetime_update2)
					{
						rfid_auth_flag = 22;
						rfid_auth_flag_onetime_update2 = 1;
					}
					if(evsedcstatus_1.EVSEStatusCode_1 == 0x0c/* && rfid_auth_flag != 22 && rfid_auth_flag != 1*/)
					{
						evsedcstatus_1.EVSEStatusCode_1 = 0x01;
						if(gunstatus2 == 0 && (gun_command2 == 1 || gun_command2 == 2))
							gunstatus2 = 1;
						charging_flag[1] = 1;
						display("\n\rocpp function...\n\r", 20);
					}
			//    	    								rfid = false;
//					if(!rfid_auth_flag_onetime_update2)
//					{
//						rfid_auth_flag = 1;
//						rfid_auth_flag_onetime_update2 = 1;
//					}
//						gunselection = 0;
					counter_ocpp = 0;
//										ResetUID();
			//    	    								LPUART_WriteBlocking(LPUART1_PERIPHERAL, "\nstart!\n", 8);	/*........7-Byte RFID.........*/
			//    	    								LPUART_WriteBlocking(LPUART1_PERIPHERAL, &uid.uidByte[0], 7);	/*........7-Byte RFID.........*/
				}
				else if((gunstatus2 == 0 || gunstatus2 == 1 || gunstatus2 == 2) && gun_command2 == 3/* && cms_status == cms_connected/* && gunselection == 2*/)
				{
//					if(rfid_auth_flag == 4 || rfid_auth_flag == 1)
//					{
//						if(!rfid_auth_flag_onetime_update2)
//						{
////							rfid_auth_flag = 1;
//							gunstatus2_display = 24;
//							rfid_auth_flag_onetime_update2 = 1;
//							if(session_end_reason[1] == 30)
//								session_end_reason[1] = 24;
//						}
//					}
//					else
//					{
//						if(!rfid_auth_flag_onetime_update2)
//						{
//							rfid_auth_flag = 22;
//							gunstatus2_display = 25;
//							rfid_auth_flag_onetime_update2 = 1;
//							if(session_end_reason[1] == 30)
//								session_end_reason[1] = 25;
//						}
//					}
					if(!rfid_auth_flag_onetime_update2)
					{
						rfid_auth_flag = 22;
						gunstatus2_display = 25;
						rfid_auth_flag_onetime_update2 = 1;
						if(session_end_reason[1] == 30)
							session_end_reason[1] = 25;
					}
//					rfid_gun_map[1] = 0x00000000;
					temp_rfid = 0x00000000;
					if(evsedcstatus_1.EVSEStatusCode_1 == 0x01)
						evsedcstatus_1.EVSEStatusCode_1 = 0x02;
					if(1 == GPIO_PinRead(GPIO2, 21U))
					{
						GPIO_PinWrite(GPIO2, 21U, 0U);
						display("\n\rF11",5);
					}
					RFID_REMOTE_STOP_FLAG[1] = 1;
			//    	    								rfid = false;
//					if(!rfid_auth_flag_onetime_update2)
//					{
//						rfid_auth_flag = 1;
//						rfid_auth_flag_onetime_update2 = 1;
//					}
//						gunselection = 0;
					counter_ocpp = 0;
//										ResetUID();
			//    	    								LPUART_WriteBlocking(LPUART1_PERIPHERAL, "\nstop!\n", 7);	/*........7-Byte RFID.........*/
			//    	    								LPUART_WriteBlocking(LPUART1_PERIPHERAL, &uid.uidByte[0], 7);	/*........7-Byte RFID.........*/
				}
			}

			static uint8_t counter_stop[4] = {0};

			if(gunstatus == 1 && gun_command == 3 && !plug_n_play)
			{
				display("\n\rstop rfid_remote charge...\n\r", 30);
				if(evsedcstatus.EVSEStatusCode == 0x01)
					evsedcstatus.EVSEStatusCode = 0x02;
				if(1 == GPIO_PinRead(GPIO2, 19U))
				{
					GPIO_PinWrite(GPIO2, 19U, 0U);
					display("\n\rF10",5);
				}
				gunstatus = 0;
				counter_stop[0] = 0;
				counter_evdisconnect[0] = 0;
				evdisconnect_reset_flag[0] = 0;
				gunstatus_display_finished_timeout = PLC_RESET_COUNTER;
				SNVS_HP_RTC_GetDatetime(SNVS_PERIPHERAL, &date_time);
				stop_time[0].year = date_time.year;
				stop_time[0].month = date_time.month;
				stop_time[0].day = date_time.day;
				stop_time[0].hour = date_time.hour;
				stop_time[0].minute = date_time.minute;
				stop_time[0].second = date_time.second;
				if(auto_charge_flag)
				{
					autocharge_gun_command = 3;
//					autocharge_macid = 0;
					if(!dual_gun_simultaneous_charging_flag[1])
					{
						autocharge_authorize_mac_flag = 0;
						autocharge_macid = 0;
					}
					evsedcstatus.EVSEProcessingCA = 0x03;
					evsedcstatus.EVSEProcessingCC = 0x03;
					evsedcstatus.EVSEProcessingCPD = 0x03;
				}
			}
			else if(gunstatus == 2 && gun_command == 3 && !plug_n_play)
			{
				if(counter_stop[0] >= 2)
				{
					gunstatus = 0;
					SNVS_HP_RTC_GetDatetime(SNVS_PERIPHERAL, &date_time);
					stop_time[0].year = date_time.year;
					stop_time[0].month = date_time.month;
					stop_time[0].day = date_time.day;
					stop_time[0].hour = date_time.hour;
					stop_time[0].minute = date_time.minute;
					stop_time[0].second = date_time.second;
					if(auto_charge_flag)
					{
						autocharge_gun_command = 3;
	//					autocharge_macid = 0;
						if(!dual_gun_simultaneous_charging_flag[1])
						{
							autocharge_authorize_mac_flag = 0;
							autocharge_macid = 0;
						}
						evsedcstatus.EVSEProcessingCA = 0x03;
						evsedcstatus.EVSEProcessingCC = 0x03;
						evsedcstatus.EVSEProcessingCPD = 0x03;
					}
					counter_stop[0] = 0;
				}
				else
				{
					counter_stop[0]++;
				}
			}
			else
				counter_stop[0] = 0;

			if(gunstatus2 == 1 && gun_command2 == 3 && !plug_n_play2)
			{
				display("\n\rstop rfid_remote charge...\n\r", 30);
				if(evsedcstatus_1.EVSEStatusCode_1 == 0x01)
					evsedcstatus_1.EVSEStatusCode_1 = 0x02;
				if(1 == GPIO_PinRead(GPIO2, 21U))
				{
					GPIO_PinWrite(GPIO2, 21U, 0U);
					display("\n\rF11",5);
				}
				gunstatus2 = 0;
				counter_stop[1] = 0;
				counter_evdisconnect[1] = 0;
				evdisconnect_reset_flag[1] = 0;
				gunstatus2_display_finished_timeout = PLC_RESET_COUNTER;
				SNVS_HP_RTC_GetDatetime(SNVS_PERIPHERAL, &date_time);
									    								stop_time[1].year = date_time.year;
									    								stop_time[1].month = date_time.month;
									    								stop_time[1].day = date_time.day;
									    								stop_time[1].hour = date_time.hour;
									    								stop_time[1].minute = date_time.minute;
									    								stop_time[1].second = date_time.second;
								    									if(auto_charge_flag)
								    									{
								    										autocharge_gun_command2 = 3;
				//				    										autocharge_macid = 0;
								    										if(!dual_gun_simultaneous_charging_flag[0])
								    										{
								    											autocharge_authorize_mac_flag = 0;
								    											autocharge_macid = 0;
								    										}
								    										evsedcstatus_1.EVSEProcessingCA_1 = 0x03;
								    										evsedcstatus_1.EVSEProcessingCC_1 = 0x03;
								    										evsedcstatus_1.EVSEProcessingCPD_1 = 0x03;
								    									}
			}
			else if(gunstatus2 == 2 && gun_command2 == 3 && !plug_n_play2)
			{
				if(counter_stop[1] >= 2)
				{
					gunstatus2 = 0;
					counter_stop[1] = 0;
					SNVS_HP_RTC_GetDatetime(SNVS_PERIPHERAL, &date_time);
										    								stop_time[1].year = date_time.year;
										    								stop_time[1].month = date_time.month;
										    								stop_time[1].day = date_time.day;
										    								stop_time[1].hour = date_time.hour;
										    								stop_time[1].minute = date_time.minute;
										    								stop_time[1].second = date_time.second;
									    									if(auto_charge_flag)
									    									{
									    										autocharge_gun_command2 = 3;
					//				    										autocharge_macid = 0;
									    										if(!dual_gun_simultaneous_charging_flag[0])
									    										{
									    											autocharge_authorize_mac_flag = 0;
									    											autocharge_macid = 0;
									    										}
									    										evsedcstatus_1.EVSEProcessingCA_1 = 0x03;
									    										evsedcstatus_1.EVSEProcessingCC_1 = 0x03;
									    										evsedcstatus_1.EVSEProcessingCPD_1 = 0x03;
									    									}
				}
				else
				{
					counter_stop[1]++;
				}
			}
			else
				counter_stop[1] = 0;

			static uint8_t last_guncommand[4] = {0};

			if((gunstatus2_display == 19 || GPIO_PinRead(GPIO2, 1U) || powerloss_status[0]) && (gun_command2 == 1 || gun_command2 == 2 || (last_guncommand[1] != gun_command2 && gun_command2 == 0)))
			{
//				if(gunstatus2 == 0)
//					gunstatus2 = 3;
//				else if(gunstatus2 == 3)
//					gunstatus2 = 0;
				if(gunstatus2 == 3)
				{
					gunstatus2 = 0;
					SNVS_HP_RTC_GetDatetime(SNVS_PERIPHERAL, &date_time);
										    								stop_time[1].year = date_time.year;
										    								stop_time[1].month = date_time.month;
										    								stop_time[1].day = date_time.day;
										    								stop_time[1].hour = date_time.hour;
										    								stop_time[1].minute = date_time.minute;
										    								stop_time[1].second = date_time.second;
									    									if(auto_charge_flag)
									    									{
									    										autocharge_gun_command2 = 3;
					//				    										autocharge_macid = 0;
									    										if(!dual_gun_simultaneous_charging_flag[0])
									    										{
									    											autocharge_authorize_mac_flag = 0;
									    											autocharge_macid = 0;
									    										}
									    										evsedcstatus_1.EVSEProcessingCA_1 = 0x03;
									    										evsedcstatus_1.EVSEProcessingCC_1 = 0x03;
									    										evsedcstatus_1.EVSEProcessingCPD_1 = 0x03;
									    									}
				}
			}
			last_guncommand[1] = gun_command2;
			if((gunstatus_display == 19 || GPIO_PinRead(GPIO2, 1U) || powerloss_status[0]) && (gun_command == 1 || gun_command == 2 || (last_guncommand[0] != gun_command && gun_command == 0)))
			{
//				if(gunstatus == 0)
//					gunstatus = 3;
//				else if(gunstatus == 3)
//					gunstatus = 0;
				if(gunstatus == 3)
				{
					gunstatus = 0;
					SNVS_HP_RTC_GetDatetime(SNVS_PERIPHERAL, &date_time);
					stop_time[0].year = date_time.year;
					stop_time[0].month = date_time.month;
					stop_time[0].day = date_time.day;
					stop_time[0].hour = date_time.hour;
					stop_time[0].minute = date_time.minute;
					stop_time[0].second = date_time.second;
					if(auto_charge_flag)
					{
						autocharge_gun_command = 3;
	//					autocharge_macid = 0;
						if(!dual_gun_simultaneous_charging_flag[1])
						{
							autocharge_authorize_mac_flag = 0;
							autocharge_macid = 0;
						}
						evsedcstatus.EVSEProcessingCA = 0x03;
						evsedcstatus.EVSEProcessingCC = 0x03;
						evsedcstatus.EVSEProcessingCPD = 0x03;
					}
				}
			}
			last_guncommand[0] = gun_command;

			if(auto_charge_flag && ((gun_command >= 1 && evsedcstatus.EVSEStatusCode == 1) || gun_command == 3))
			{
				if(evsedcstatus.EVSEProcessingCA == 2 || evsedcstatus.EVSEProcessingCA == 1)
					evsedcstatus.EVSEProcessingCA = 0;
				if(evsedcstatus.EVSEProcessingCPD == 2 || evsedcstatus.EVSEProcessingCPD == 1)
					evsedcstatus.EVSEProcessingCPD = 0;
				if(evsedcstatus.EVSEProcessingCC == 2 || evsedcstatus.EVSEProcessingCC == 1)
					evsedcstatus.EVSEProcessingCC = 0;
			}

			if(auto_charge_flag && ((gun_command2 >= 1 && evsedcstatus_1.EVSEStatusCode_1 == 1) || gun_command2 == 3))
			{
				if(evsedcstatus_1.EVSEProcessingCA_1 == 2 || evsedcstatus_1.EVSEProcessingCA_1 == 1)
					evsedcstatus_1.EVSEProcessingCA_1 = 0;
				if(evsedcstatus_1.EVSEProcessingCPD_1 == 2 || evsedcstatus_1.EVSEProcessingCPD_1 == 1)
					evsedcstatus_1.EVSEProcessingCPD_1 = 0;
				if(evsedcstatus_1.EVSEProcessingCC_1 == 2 || evsedcstatus_1.EVSEProcessingCC_1 == 1)
					evsedcstatus_1.EVSEProcessingCC_1 = 0;
			}

			switch(power_config)
			{
			case 1:
				MODULE_MAX_ADDRESS = 2;
				NO_OF_MODULES_PER_GUN = MODULE_MAX_ADDRESS / no_of_guns;
				SECC_KW_MAXGUNS	= 130;
				demandpowerThreshold = 240000;
				MAX_VOLTAGE = 1000;
				MAX_CURRENT = 70;
				MAX_CURRENT2 = 70;
				MAX_CURRENT3 = 0;
				MAX_POWER2 = 30000;
				MAX_POWER3 = 0;
				MAX_POWER = 30000;
				countactivemodule = 1 * NO_OF_MODULES_PER_GUN;
				countactivemodule2 = 1 * NO_OF_MODULES_PER_GUN;
				break;
			case 2:
				MODULE_MAX_ADDRESS = 2;
				NO_OF_MODULES_PER_GUN = MODULE_MAX_ADDRESS / no_of_guns;
				SECC_KW_MAXGUNS	= 260;
				demandpowerThreshold = 24000;
				MAX_VOLTAGE = 1000;
				MAX_CURRENT = 200;
				MAX_CURRENT2 = 100;
				MAX_CURRENT3 = 0;
				MAX_POWER2 = 30000;
				MAX_POWER3 = 0;
				MAX_POWER = 60000;
				countactivemodule = 1 * NO_OF_MODULES_PER_GUN;
				countactivemodule2 = 1 * NO_OF_MODULES_PER_GUN;
				break;
			case 3:
				MODULE_MAX_ADDRESS = 4;
				NO_OF_MODULES_PER_GUN = MODULE_MAX_ADDRESS / no_of_guns;
				SECC_KW_MAXGUNS	= 2120;
				demandpowerThreshold = 45000;
				MAX_VOLTAGE = 1000;
				MAX_CURRENT = 250;
				MAX_CURRENT2 = 125;
				MAX_CURRENT3 = 0;
				MAX_POWER2 = 60000;
				MAX_POWER3 = 0;
				MAX_POWER = 120000;
				countactivemodule = 1 * NO_OF_MODULES_PER_GUN;
				countactivemodule2 = 1 * NO_OF_MODULES_PER_GUN;
				break;
			case 4:
				MODULE_MAX_ADDRESS = 8;
				NO_OF_MODULES_PER_GUN = MODULE_MAX_ADDRESS / no_of_guns;
				SECC_KW_MAXGUNS	= 2240;
				demandpowerThreshold = 100000;
				MAX_VOLTAGE = 1000;
				MAX_CURRENT = 240;
				MAX_CURRENT2 = 120;
				MAX_CURRENT3 = 0;
				MAX_POWER2 = 120000;
				MAX_POWER3 = 0;
				MAX_POWER = 240000;
				countactivemodule = 1 * NO_OF_MODULES_PER_GUN;
				countactivemodule2 = 1 * NO_OF_MODULES_PER_GUN;
				break;
			}

//				if(txn_status == 1 && rfid_status == 0)
//				{
//					rfid_auth_flag = 3;
//					gunstatus = 4;
//					gunstatus2 = 4;
//				}
//				else if(txn_status == 0 && (rfid_status == 1 || rfid_status == 2 || rfid_status == 3))
//				{
//					gunstatus = 4;
//					gunstatus2 = 4;
//					rfid_auth_flag = 2;
//				}
//				else if(txn_status == 2 || txn_status == 3)
//				{
//					gunstatus = 4;
//					gunstatus2 = 4;
//					rfid_auth_flag = 2;
//				}
//				gunstatus_returned = (uint8_t)(ocpp_status & 0x01);
//			if(gunstatus == 4)
//				gunstatus = 0;
//			if(gunstatus2 == 4)
//				gunstatus2 = 0;
			switch(gunselection)
			{
				case 1:
					switch(rfid_status)
					{
					case 1:
//				if(last_rfid_status != rfid_status)
//				{
						rfid_auth_flag = 3;
//				gunstatus |= 0b00001000;
//				gunstatus2 |= 0b00001000;
						invalid_expired_blocked_rfid = 1;
						reset_autocharge_gun_command_flag = 1;
//						reset_autocharge_gun_command2_flag = 1;
						display("blocked\n\r", 9);
//				}
//				if(autocharge_gun_command)
//					autocharge_gun_command = 0;
//				if(autocharge_gun_command2)
//					autocharge_gun_command2 = 0;
						break;
					case 2:
//				if(last_rfid_status != rfid_status)
//				{
						rfid_auth_flag = 2;
//				gunstatus |= 0b00001000;
//				gunstatus2 |= 0b00001000;
						invalid_expired_blocked_rfid = 1;
						reset_autocharge_gun_command_flag = 1;
//				reset_autocharge_gun_command2_flag = 1;
						display("invalid\n\r", 9);
//				}
//				if(autocharge_gun_command)
//					autocharge_gun_command = 0;
//				if(autocharge_gun_command2)
//					autocharge_gun_command2 = 0;
						break;
					case 3:
//				if(last_rfid_status != rfid_status)
//				{
						rfid_auth_flag = 24;
//				gunstatus |= 0b00001000;
//				gunstatus2 |= 0b00001000;
						invalid_expired_blocked_rfid = 1;
						reset_autocharge_gun_command_flag = 1;
//				reset_autocharge_gun_command2_flag = 1;
						display("expired\n\r", 9);
//				}
//				if(autocharge_gun_command == 2)
//					autocharge_gun_command = 0;
//				if(autocharge_gun_command2 == 2)
//					autocharge_gun_command2 = 0;
						break;
					default:
//				if(last_rfid_status != rfid_status)
//				{
//					gunstatus &= 0b11110111;
//					gunstatus2 &= 0b11110111;
						invalid_expired_blocked_rfid = 0;
//				}
						break;
					}
					break;
				case 2:
					switch(rfid_status2)
					{
					case 1:
//				if(last_rfid_status != rfid_status)
//				{
						rfid_auth_flag = 3;
//				gunstatus |= 0b00001000;
//				gunstatus2 |= 0b00001000;
						invalid_expired_blocked_rfid = 1;
//				reset_autocharge_gun_command_flag = 1;
						reset_autocharge_gun_command2_flag = 1;
						display("blocked\n\r", 9);
//				}
//				if(autocharge_gun_command)
//					autocharge_gun_command = 0;
//				if(autocharge_gun_command2)
//					autocharge_gun_command2 = 0;
						break;
					case 2:
//				if(last_rfid_status != rfid_status)
//				{
						rfid_auth_flag = 2;
//				gunstatus |= 0b00001000;
//				gunstatus2 |= 0b00001000;
						invalid_expired_blocked_rfid = 1;
//				reset_autocharge_gun_command_flag = 1;
						reset_autocharge_gun_command2_flag = 1;
						display("invalid\n\r", 9);
//				}
//				if(autocharge_gun_command)
//					autocharge_gun_command = 0;
//				if(autocharge_gun_command2)
//					autocharge_gun_command2 = 0;
						break;
					case 3:
//				if(last_rfid_status != rfid_status)
//				{
						rfid_auth_flag = 24;
//				gunstatus |= 0b00001000;
//				gunstatus2 |= 0b00001000;
						invalid_expired_blocked_rfid = 1;
//				reset_autocharge_gun_command_flag = 1;
						reset_autocharge_gun_command2_flag = 1;
						display("expired\n\r", 9);
//				}
//				if(autocharge_gun_command == 2)
//					autocharge_gun_command = 0;
//				if(autocharge_gun_command2 == 2)
//					autocharge_gun_command2 = 0;
						break;
					default:
//				if(last_rfid_status != rfid_status)
//				{
//					gunstatus &= 0b11110111;
//					gunstatus2 &= 0b11110111;
						invalid_expired_blocked_rfid = 0;
//				}
						break;
					}
					break;
				default:
					break;
			}
//			if(txn_status == 1 && rfid_status == 0)
//			{
//			//					rfid_auth_flag = 3;
//				gunstatus = 4;
////				gunstatus2 = 4;
//			}
//			else if(txn_status == 0 && (rfid_status == 1 || rfid_status == 2 || rfid_status == 3))
//			{
//				gunstatus = 4;
////				gunstatus2 = 4;
//			//					rfid_auth_flag = 2;
//			}
//			else if(txn_status == 2 || txn_status == 3)
//			{
//				gunstatus = 4;
////				gunstatus2 = 4;
//			//					rfid_auth_flag = 2;
//			}
//			else if(txn_status == 13)
//			{
//				gunstatus_display = 23;
//			}

//			if(txn_status == 13)
//			{
//				gunstatus_display = 23;
//			}

			switch(txn_status)
			{
			case 1:
//				if(last_txn_status[0] != txn_status)
//				{
//				gunstatus |= 0b00001000;
//				reset_autocharge_gun_command_flag = 1;
//				}
				reset_autocharge_gun_command_flag = 1;
//				if(autocharge_gun_command)
	//				autocharge_gun_command = 0;
				break;
			case 2:
//				if(last_txn_status[0] != txn_status)
//				{
//				gunstatus |= 0b00001000;
//				reset_autocharge_gun_command_flag = 1;
//				}
				reset_autocharge_gun_command_flag = 1;
//				if(autocharge_gun_command)
//					autocharge_gun_command = 0;
				break;
			case 3:
//				if(last_txn_status[0] != txn_status)
//				{
//				gunstatus |= 0b00001000;
//				reset_autocharge_gun_command_flag = 1;
//				}
				reset_autocharge_gun_command_flag = 1;
//				if(autocharge_gun_command)
//					autocharge_gun_command = 0;
				break;
			case 13:
				gunstatus_display = 23;
				if(session_end_reason[0] == 30)
					session_end_reason[0] = 23;
//				if(last_txn_status[0] != txn_status)
//				{
//					gunstatus &= 0b11110111;
//				}
				break;
			default:
//				if(last_txn_status[0] != txn_status)
//				{
//					gunstatus &= 0b11110111;
//				}
				break;
			}

//			if(txn_status2 == 1 && rfid_status == 0)
//			{
//			//					rfid_auth_flag = 3;
////				gunstatus = 4;
//				gunstatus2 = 4;
//			}
//			else if(txn_status2 == 0 && (rfid_status == 1 || rfid_status == 2 || rfid_status == 3))
//			{
////				gunstatus = 4;
//				gunstatus2 = 4;
//			//					rfid_auth_flag = 2;
//			}
//			else if(txn_status2 == 2 || txn_status2 == 3)
//			{
////				gunstatus = 4;
//				gunstatus2 = 4;
//			//					rfid_auth_flag = 2;
//			}
//			else if(txn_status2 == 13)
//			{
//				gunstatus2_display = 23;
//			}

			switch(txn_status2)
			{
			case 1:
//				if(last_txn_status[1] != txn_status2)
//				{
//				gunstatus2 |= 0b00001000;
//				reset_autocharge_gun_command2_flag = 1;
//				}
				reset_autocharge_gun_command2_flag = 1;
//				if(autocharge_gun_command2)
//					autocharge_gun_command2 = 0;
				break;
			case 2:
//				if(last_txn_status[1] != txn_status2)
//				{
//				gunstatus2 |= 0b00001000;
//				reset_autocharge_gun_command2_flag = 1;
//				}
				reset_autocharge_gun_command2_flag = 1;
//				if(autocharge_gun_command2)
//					autocharge_gun_command2 = 0;
				break;
			case 3:
//				if(last_txn_status[1] != txn_status2)
//				{
//				gunstatus2 |= 0b00001000;
//				reset_autocharge_gun_command2_flag = 1;
//				}
				reset_autocharge_gun_command2_flag = 1;
//				if(autocharge_gun_command2)
//					autocharge_gun_command2 = 0;
				break;
			case 13:
				gunstatus2_display = 23;
				if(session_end_reason[1] == 30)
					session_end_reason[1] = 23;
//				if(last_txn_status[1] != txn_status2)
//				{
//					gunstatus2 &= 0b11110111;
//				}
				break;
			default:
//				if(last_txn_status[1] != txn_status2)
//				{
//					gunstatus2 &= 0b11110111;
//				}
				break;
			}
			last_rfid_status = rfid_status;
			last_txn_status[0] = txn_status;
			last_txn_status[1] = txn_status2;

//			if(txn_status2 == 13)
//			{
//				gunstatus2_display = 23;
//			}

			if(ocpp_status == 3 || ocpp_status == 19)
				ethernet_status = ethernet_connected;
			else
				ethernet_status = ethernet_disconnected;
			if(ocpp_status == 5 || ocpp_status == 21)
				wifi_status = wifi_connected;
			else
				wifi_status = wifi_disconnected;
			if(ocpp_status == 9 || ocpp_status == 25)
				gsm_status = gsm_strength_level4;
			else
				gsm_status = gsm_disconnected;
			if(ocpp_status == 19 || ocpp_status == 21 || ocpp_status == 25)
			{
				static uint8_t date_time_setting_counter = 0;
				cms_status = cms_connected;
				if(date_time_setting_counter >= 0 && date_time_setting_counter < 5)
					date_time_setting_counter++;
				if(!date_time_setting_flag && date_time_setting_counter > 4)
				{
					if(date_time_initialize.year != 0 && date_time_initialize.month != 0 && date_time_initialize.day != 0)
					{
					snvs_lp_srtc_datetime_t date_time_setting;
					date_time_setting.year = date_time_initialize.year;
					date_time_setting.month = date_time_initialize.month;
					date_time_setting.day = date_time_initialize.day;
					date_time_setting.hour = date_time_initialize.hour;
					date_time_setting.minute = date_time_initialize.minute;
					date_time_setting.second = date_time_initialize.second;
					SNVS_LP_SRTC_SetDatetime(SNVS_2_PERIPHERAL, &date_time_setting);
					SNVS_LP_SRTC_StartTimer(SNVS_2_PERIPHERAL);
					SNVS_HP_RTC_TimeSynchronize(SNVS_PERIPHERAL);
					SNVS_HP_RTC_StartTimer(SNVS_PERIPHERAL);
					date_time_setting_flag = 1;
					display("\n\rdatetimeset\n\r", 15);
					}
				}
			}
			else
				cms_status = cms_disconnected;

		    if(reset_acknowledgement)
		    {
//				SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
				display("controller reset 2\n\r", 20);
//				SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
		    	reset_failure = 1;
		    	__NVIC_SystemReset();					//Software reset
		    }
//		    static uint8_t last_reset_code = 1;
			if((reset_codes == 1 || reset_codes == 2) && last_reset_code != reset_codes && last_reset_code == 0 && !plug_n_play && !plug_n_play2)
			    reset_acknowledgement = 1;
			last_reset_code = reset_codes;

			if((unlock_connector[0] == 1 || unlock_connector[0] == 2) && unlock_connector_flag[0] == 0)
			{
				if(evsedcstatus.EVSEStatusCode == 0x01)
				{
					evsedcstatus.EVSEStatusCode = 0x02;
					counter_evdisconnect[0] = 0;
					evdisconnect_reset_flag[0] = 0;
					if(gunstatus == 1)
						gunstatus_display_finished_timeout = PLC_RESET_COUNTER;
				}
				else
				{
					if(gunstatus_display_finished_timeout != PLC_RESET_COUNTER)
						gunstatus_display_finished_timeout = PLC_RESET_COUNTER;
				}
				unlock_connector_flag[0] = 1;
			}
			if((unlock_connector[1] == 1 || unlock_connector[1] == 2) && unlock_connector_flag[1] == 0)
			{
				if(evsedcstatus_1.EVSEStatusCode_1 == 0x01)
				{
					evsedcstatus_1.EVSEStatusCode_1 = 0x02;
					counter_evdisconnect[1] = 0;
					evdisconnect_reset_flag[1] = 0;
					if(gunstatus2 == 1)
						gunstatus2_display_finished_timeout = PLC_RESET_COUNTER;
				}
				else
				{
					if(gunstatus2_display_finished_timeout != PLC_RESET_COUNTER)
						gunstatus2_display_finished_timeout = PLC_RESET_COUNTER;
				}
				unlock_connector_flag[1] = 1;
			}
//			else if(reset_codes == 2)
//			{
//				reset_failure = 1;
//				__NVIC_SystemReset();
////				if(0 == GPIO_PinRead(GPIO2, 29U))		//Hardware reset
////					GPIO_PinWrite(GPIO2, 29U, 1U);
//			}
			ocpp_comm_status = 0;
			}
			else
			{
				if(ocpp_comm_counter >= 5)
				{
					ocpp_comm_failure = 1;
					ocpp_comm_counter = 0;
				}
				else
					ocpp_comm_counter++;
			}
			reset_receive_buffer();
			module_plc_communication_flag = 1;
			last_CommSelection = CommSelection;
//			CommSelection = 1;
//			CommSelection = 6;
//			setCommSelection(6,3,5);
			WDOG_Refresh(WDOG1);
//			firsttimeenter = 1;
			if(auto_charge_flag)
			{
				if(autocharge_authorize_mac_flag == 1 && gun_command != 0 && dual_gun_simultaneous_charging_flag[0] == 1)
				{
					autocharge_authorize_mac_flag = 0;
					dual_gun_simultaneous_charging_flag[0] = 0;
				}
				if(autocharge_authorize_mac_flag == 1 && gun_command2 != 0 && dual_gun_simultaneous_charging_flag[1] == 1)
				{
					autocharge_authorize_mac_flag = 0;
					dual_gun_simultaneous_charging_flag[1] = 0;
				}
			}
//			SDK_DelayAtLeastUs(1000, CLOCK_GetFreq(kCLOCK_CpuClk));
		}
	}
}

//void OCPP_COMM()
//{
//	if(!ocppwriteflag)						//.....flag used to read once and wait for 700us for the read operation to complete.....To read 8 bytes of message request it needs nearly 700us......
//	{
//		ocpprequestframe();
//		LPUART_WriteBlocking(LPUART1_PERIPHERAL, &ocppsenddata[0], 90);
////		if(request_ocpp_flag == 1)
////			LPUART_WriteBlocking(LPUART1_PERIPHERAL, &ocppsenddata[0], 71);		//.......Send the modbus response to the master.......
////		else if(request_ocpp_flag == 0)
////			LPUART_WriteBlocking(LPUART1_PERIPHERAL, &ocppsenddata[0], 24);		//.......Send the modbus response to the master.......
//		ocppwriteflag = true;				//.....flag set to true to send the response once, against every request received.........
//		ResetUID();
//	}
//	if(!delay19Completed)						//.....flag used to generate a delay of 700us....
//		Delay(5000, &delay19Completed);		//.....700us delay to wait for the modbus request to be received completely.....
//	else
//	{
//		if(!ocppreadflag)					//.....flag used to write the modbus response once after 700us wait time.....
//		{
//			LPUART_ReadBlocking(LPUART1_PERIPHERAL, &ocppreceiveddata[0], 9);		//.....polling read function.....
//			ocppreadflag = true;				//.....flag set to true to send the response once, against every request received.........
//		}
//		if(!delay20Completed)		//.....flag used to generate a delay of 10us.....
//			Delay(900, &delay20Completed);
//		else
//		{
//			if(ocppreceiveddata[0] == 0x01 && ocppreceiveddata[1] == 0x04 && ocppreceiveddata[2] == 0x04 && (ocppreceiveddata[6] == 0x00 || ocppreceiveddata[6] == 0x01 || ocppreceiveddata[6] == 0x02))		//.........To send the response when slaveID is 0x01(1) and function code is 0x04(4) and quantity of register is 0x28(40) for 20 float values and 0x14(20) for 20 16-bit integer values........
//			{
////				LPUART_WriteBlocking(debuggingLPUART, "OCPP\n", 5);
////				uint32_t tempReceivedData[9];
////				for(uint8_t i=0; i<9; i++)
////					tempReceivedData[i] = (uint32_t)ocppreceiveddata[i];
//				display("OCPP\n\r", 6);
//				SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
////				LPUART_WriteBlocking(debuggingLPUART, &ocppreceiveddata[0], 9);
//    	        displaydecimaldata8bit(&ocppreceiveddata[0], 9);
////    	        SDK_DelayAtLeastUs(50, CLOCK_GetFreq(kCLOCK_CpuClk));
//    	        display("\n\r", 2);
//    	        SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//
//				gun_command = ocppreceiveddata[3] & 0b11;
//				rfid_status = (ocppreceiveddata[3] >> 2) & 0b11;
//				txn_status = (ocppreceiveddata[3] >> 4) & 0b11;
////				gun_command = ocppreceiveddata[3] & 0x01;
////				gun_command2 = (ocppreceiveddata[3]>>1) & 0x01;
//				uint8_t ocpp_status = ocppreceiveddata[4];
//				gun_command2 = ocppreceiveddata[5] & 0b11;
//				uint8_t reset_codes = ocppreceiveddata[6];
//				if(firsttimefault == 1 && (chargeinfo.ControlPilotState == 1 || chargeinfo.ControlPilotState == 2 || chargeinfo.ControlPilotState == 3))
//				{
//					if(gunstatus == 0 && gun_command == 1 && gunselection == 1)
//					{
//						rfid_gun_map[0] = temp_rfid;
////						LPUART_WriteBlocking(debuggingLPUART, "OCPP2\n", 6);
////						LPUART_WriteBlocking(debuggingLPUART, &evsedcstatus.EVSEStatusCode, 1);
//						//				LPUART_WriteBlocking(debuggingLPUART, "OCPP\n", 5);
////										display("OCPP2\n\r", 7);
//						//				LPUART_WriteBlocking(debuggingLPUART, &ocppreceiveddata[0], 9);
////						    	        displaydecimaldata((uint32_t*)&evsedcstatus.EVSEStatusCode, 1);
////						    	        display("\n\r", 2);
//						if(evsedcstatus.EVSEStatusCode == 0x0c)
//							evsedcstatus.EVSEStatusCode = 0x01;
//				//    	    								rfid = false;
//						if(!rfid_auth_flag_onetime_update)
//						{
//							rfid_auth_flag = 1;
//							rfid_auth_flag_onetime_update = 1;
//						}
////						gunselection = 0;
//						counter_ocpp = 0;
////										ResetUID();
//				//    	    								LPUART_WriteBlocking(LPUART1_PERIPHERAL, "\nstart!\n", 8);	/*........7-Byte RFID.........*/
//				//    	    								LPUART_WriteBlocking(LPUART1_PERIPHERAL, &uid.uidByte[0], 7);	/*........7-Byte RFID.........*/
//					}
//					else if((gunstatus == 1 || gunstatus == 2) && gun_command == 3 && gunselection == 1)
//					{
//						rfid_gun_map[0] = 0x00000000;
//						evsedcstatus.EVSEStatusCode = 0x02;
//				//    	    								rfid = false;
//						if(!rfid_auth_flag_onetime_update)
//						{
//							rfid_auth_flag = 1;
//							rfid_auth_flag_onetime_update = 1;
//						}
////						gunselection = 0;
//						counter_ocpp = 0;
////										ResetUID();
//				//    	    								LPUART_WriteBlocking(LPUART1_PERIPHERAL, "\nstop!\n", 7);	/*........7-Byte RFID.........*/
//				//    	    								LPUART_WriteBlocking(LPUART1_PERIPHERAL, &uid.uidByte[0], 7);	/*........7-Byte RFID.........*/
//					}
//				}
//				if(firsttimefault2 == 1 && (chargeinfo_1.ControlPilotState_1 == 1 || chargeinfo_1.ControlPilotState_1 == 2 || chargeinfo_1.ControlPilotState_1 == 3))
//				{
//					if(gunstatus2 == 0 && gun_command2 == 1 && gunselection == 2)
//					{
//						rfid_gun_map[1] = temp_rfid;
//						if(evsedcstatus_1.EVSEStatusCode_1 == 0x0c)
//							evsedcstatus_1.EVSEStatusCode_1 = 0x01;
//				//    	    								rfid = false;
//						if(!rfid_auth_flag_onetime_update2)
//						{
//							rfid_auth_flag = 1;
//							rfid_auth_flag_onetime_update2 = 1;
//						}
////						gunselection = 0;
//						counter_ocpp = 0;
////										ResetUID();
//				//    	    								LPUART_WriteBlocking(LPUART1_PERIPHERAL, "\nstart!\n", 8);	/*........7-Byte RFID.........*/
//				//    	    								LPUART_WriteBlocking(LPUART1_PERIPHERAL, &uid.uidByte[0], 7);	/*........7-Byte RFID.........*/
//					}
//					else if((gunstatus2 == 1 || gunstatus2 == 2) && gun_command2 == 3 && gunselection == 2)
//					{
//						rfid_gun_map[1] = 0x00000000;
//						evsedcstatus_1.EVSEStatusCode_1 = 0x02;
//				//    	    								rfid = false;
//						if(!rfid_auth_flag_onetime_update2)
//						{
//							rfid_auth_flag = 1;
//							rfid_auth_flag_onetime_update2 = 1;
//						}
////						gunselection = 0;
//						counter_ocpp = 0;
////										ResetUID();
//				//    	    								LPUART_WriteBlocking(LPUART1_PERIPHERAL, "\nstop!\n", 7);	/*........7-Byte RFID.........*/
//				//    	    								LPUART_WriteBlocking(LPUART1_PERIPHERAL, &uid.uidByte[0], 7);	/*........7-Byte RFID.........*/
//					}
//				}
////				if(txn_status == 1 && rfid_status == 0)
////				{
////					rfid_auth_flag = 3;
////					gunstatus = 4;
////					gunstatus2 = 4;
////				}
////				else if(txn_status == 0 && (rfid_status == 1 || rfid_status == 2 || rfid_status == 3))
////				{
////					gunstatus = 4;
////					gunstatus2 = 4;
////					rfid_auth_flag = 2;
////				}
////				else if(txn_status == 2 || txn_status == 3)
////				{
////					gunstatus = 4;
////					gunstatus2 = 4;
////					rfid_auth_flag = 2;
////				}
////				gunstatus_returned = (uint8_t)(ocpp_status & 0x01);
//				if(ocpp_status == 3 || ocpp_status == 19)
//					ethernet_status = 0;
//				else
//					ethernet_status = 1;
//				if(ocpp_status == 5 || ocpp_status == 21)
//					wifi_status = 0;
//				else
//					wifi_status = 1;
//				if(ocpp_status == 9 || ocpp_status == 25)
//					gsm_status = 0;
//				else
//					gsm_status = 1;
//				if(ocpp_status == 19 || ocpp_status == 21 || ocpp_status == 25)
//					cms_status = 0;
//				else
//					cms_status = 1;
//			    if(reset_acknowledgement)
//			    {
//			    	reset_failure = 1;
//			    	__NVIC_SystemReset();					//Software reset
//			    }
//				if(reset_codes == 1)
//				    reset_acknowledgement = 1;
//				else if(reset_codes == 2)
//				{
//					reset_failure = 1;
//					if(0 == GPIO_PinRead(GPIO2, 29U))		//Hardware reset
//						GPIO_PinWrite(GPIO2, 29U, 1U);
//				}
//				ocpp_comm_status = 0;
//				for(int i=0; i<9; i++)
//    				ocppreceiveddata[i] = 0x00;
//				ocppreceiveddata[6] = 0x03;
//			}
//
//    		if(!delay21Completed)		//.....flag used to generate a delay of 10us.....
//    			Delay(10, &delay21Completed);			        		/*.....Delay of 10us after every modbus operation(request received and response send)....To make sure if any request is not received properly then receive the request again....*/
//    		else
//    		{
////    			faultRead();
////    			for(uint8_t i=0; i<20; i++)
////    				demoarray[i] = ((float)rand()/RAND_MAX)*(float)(1000.0);
//    			static uint8_t delaycounter = 0;
//        		delay19Completed = false;
//        		ocppreadflag = false;
//        		ocppwriteflag = false;
//        		delaycounter++;
//        		if(delaycounter == 1)			//.....Can control the number of times user wants to perform modbus operation in 1sec.....Increase the delaycounter.....
//        		{
////        			OCPPflag = 1;
//    	            CommSelection = 6;
//        			delaycounter = 0;
//        		}
//        		delay20Completed = false;
//        		delay21Completed = false;
//    		}
//		}
//	}
//}

void ocpprequestframe()
{
//	RFID_RESET_CONDITION_CHECK();
	SNVS_HP_RTC_GetDatetime(SNVS_PERIPHERAL, &date_time);
//	LPUART_WriteBlocking(debuggingLPUART, &uid.uidByte[0], 7);
//	uint32_t tempOCPPRFID[7];
//	for(uint8_t i=0; i<7; i++)
//		tempOCPPRFID[i] = (uint32_t)uid.uidByte[i];
	if(auto_charge_flag)
	{
		pluggedIN = pluggedIN && commissioning_var[0];
		pluggedIN2 = pluggedIN2 && commissioning_var[1];
	}
		ocppsenddata[0] = 0x01;			//.....response byte 1 = slaveID(0x01=1).......
		ocppsenddata[1] = 0x04;			//.....response byte 2 = functioncode(0x04=4)......
		ocppsenddata[2] = 91;						//.....response byte 3 = bytecount(2*quantity of register = 2*0x14 = 2*20 = 40)......left shift by 1 doubles the quantity of register hence giving bytecount.......
		ocppsenddata[3] = uid.uidByte[0];
		ocppsenddata[4] = uid.uidByte[1];
		ocppsenddata[5] = uid.uidByte[2];
		ocppsenddata[6] = uid.uidByte[3];
		ocppsenddata[7] = uid.uidByte[4];
		ocppsenddata[8] = uid.uidByte[5];
		ocppsenddata[9] = uid.uidByte[6];
		if((uid.uidByte[0] || uid.uidByte[1] || uid.uidByte[2] || uid.uidByte[3] || uid.uidByte[4] || uid.uidByte[5] || uid.uidByte[6]) && _7byteflag)
			ocppsenddata[63] = 3;
		else if((uid.uidByte[0] || uid.uidByte[1] || uid.uidByte[2] || uid.uidByte[3] || uid.uidByte[4] || uid.uidByte[5] || uid.uidByte[6]) && (!(_7byteflag)))
			ocppsenddata[63] = 1;
		else
			ocppsenddata[63] = 0;
		if(autocharge_authorize_mac_flag)
			ocppsenddata[63] |= 4;
		else
			ocppsenddata[63] |= 0;
		if(plug_n_play && plug_n_play2)
			ocppsenddata[63] |= 24;
		else if(plug_n_play && !plug_n_play2)
			ocppsenddata[63] |= 8;
		else if(!plug_n_play && plug_n_play2)
			ocppsenddata[63] |= 16;
		else
			ocppsenddata[63] |= 0;
		if(unlock_connector_flag[0] && unlock_connector_flag[1])
			ocppsenddata[63] |= 96;
		else if(unlock_connector_flag[0] && !unlock_connector_flag[1])
			ocppsenddata[63] |= 32;
		else if(unlock_connector_flag[1] && !unlock_connector_flag[0])
			ocppsenddata[63] |= 64;
		else
			ocppsenddata[63] |= 0;
		if(auto_charge_flag)
			ocppsenddata[63] |= 128;
		else
			ocppsenddata[63] |= 0;
		if(invalid_expired_blocked_rfid)
			ocppsenddata[63] += 128;
		else
			ocppsenddata[63] += 0;
		ocppsenddata[10] = gunstatus;
		uint32_t temporary = FLOAT2HEX((gun1temp[0]+gun1temp[1])/2);
		ocppsenddata[13] = (uint8_t)(temporary >> 8);
		ocppsenddata[14] = (uint8_t)(temporary);
		ocppsenddata[11] = (uint8_t)(temporary >> 24);
		ocppsenddata[12] = (uint8_t)(temporary >> 16);
		if(evstatusdisplay.EVSoC <= 100)
			ocppsenddata[15] = (uint8_t)evstatusdisplay.EVSoC;
		ocppsenddata[16] = (uint8_t)(evsedcstatus.EVSEPresentVoltage>>8);
		ocppsenddata[17] = (uint8_t)(evsedcstatus.EVSEPresentVoltage);
		ocppsenddata[18] = (uint8_t)(evsedcstatus.EVSEPresentCurrent>>8);
		ocppsenddata[19] = (uint8_t)(evsedcstatus.EVSEPresentCurrent);
		temporary = FLOAT2HEX(param[12]);
		ocppsenddata[22] = (uint8_t)(temporary >> 8);
		ocppsenddata[23] = (uint8_t)(temporary);
		ocppsenddata[20] = (uint8_t)(temporary >> 24);
		ocppsenddata[21] = (uint8_t)(temporary >> 16);
		temporary = FLOAT2HEX(param[14]);
		ocppsenddata[26] = (uint8_t)(temporary >> 8);
		ocppsenddata[27] = (uint8_t)(temporary);
		ocppsenddata[24] = (uint8_t)(temporary >> 24);
		ocppsenddata[25] = (uint8_t)(temporary >> 16);
		temporary = FLOAT2HEX(param[16]);
		ocppsenddata[30] = (uint8_t)(temporary >> 8);
		ocppsenddata[31] = (uint8_t)(temporary);
		ocppsenddata[28] = (uint8_t)(temporary >> 24);
		ocppsenddata[29] = (uint8_t)(temporary >> 16);
		ocppsenddata[32] = (uint8_t)(param[9] * 100);
		for(uint8_t i=0; i<3; i++)				//.....response byte 4 to 83 = 80 databytes stored (msb first) = 40 register(demoarray) data stored = 20 float values........Right shift quantity of register divides the quantity by 2 and gives number of float values.....
		{
			/*.........breaking float values to their corresponding 4-bytes.........IEEE method........*/
			uint32_t temporary = FLOAT2HEX(param[i+4]);
			ocppsenddata[35 + (i << 2)] = (uint8_t)(temporary >> 8);
			ocppsenddata[36 + (i << 2)] = (uint8_t)(temporary);
			ocppsenddata[33 + (i << 2)] = (uint8_t)(temporary >> 24);
			ocppsenddata[34 + (i << 2)] = (uint8_t)(temporary >> 16);
		}
		for(uint8_t i=0; i<3; i++)				//.....response byte 4 to 83 = 80 databytes stored (msb first) = 40 register(demoarray) data stored = 20 float values........Right shift quantity of register divides the quantity by 2 and gives number of float values.....
		{
			/*.........breaking float values to their corresponding 4-bytes.........IEEE method........*/
			uint32_t temporary = FLOAT2HEX(param[i]);
			ocppsenddata[47 + (i << 2)] = (uint8_t)(temporary >> 8);
			ocppsenddata[48 + (i << 2)] = (uint8_t)(temporary);
			ocppsenddata[45 + (i << 2)] = (uint8_t)(temporary >> 24);
			ocppsenddata[46 + (i << 2)] = (uint8_t)(temporary >> 16);
		}
		temporary = FLOAT2HEX(param[11]);
		ocppsenddata[59] = (uint8_t)(temporary >> 8);
		ocppsenddata[60] = (uint8_t)(temporary);
		ocppsenddata[57] = (uint8_t)(temporary >> 24);
		ocppsenddata[58] = (uint8_t)(temporary >> 16);
//		ocppsenddata[61] = (uint8_t)GPIO_PinRead(GPIO2, 0U) + (uint8_t)GPIO_PinRead(GPIO2, 1U) * 2 + (uint8_t)GPIO_PinRead(GPIO2, 2U) * 4 + (uint8_t)GPIO_PinRead(GPIO2, 3U) * 8 + (uint8_t)GPIO_PinRead(GPIO2, 4U) * 16 + (uint8_t)overtemp[0] * 32 + (uint8_t)overtemp[1] * 64;
		ocppsenddata[61] = (uint8_t)emergency_status[0] + (uint8_t)powerloss_status[0] * 2 + (uint8_t)groundfault_status[0] * 4 + (uint8_t)isolation1_status[0] * 8 + (uint8_t)isolation2_status[0] * 16 + (uint8_t)overtemp[0] * 32 + (uint8_t)overtemp[1] * 64;
		ocppsenddata[62] = (uint8_t)acmetercommfailure + (uint8_t)dcmetercommfailure * 2 + (uint8_t)acundervoltageflag * 4 + (uint8_t)acovervoltageflag * 8 + (uint8_t)(!CheckGunWiseModuleWorking(1) && rectifier_fault_detect_on) * 16 + (uint8_t)plc_failure * 32 + (uint8_t)(!CheckGunWiseModuleWorking(2) && rectifier_fault_detect_on) * 64 + (uint8_t)reset_failure * 128;
//		ocppsenddata[63] = rfid_tapped;
		ocppsenddata[64] = (uint8_t)plc1_vehicle_error + (uint8_t)plc2_vehicle_error * 2 + (uint8_t)dc2metercommfailure * 4 + (uint8_t)plc2_failure * 8 + (uint8_t)pluggedIN * 16 + (uint8_t)pluggedIN2 * 32 + (uint8_t)reset_acknowledgement * 128;
		if(/*(auto_charge_flag && gunstatus!=2 && gunstatus!=3 && autocharge_gun_command >= 1) || */gunstatus_display == 6)
		{
//			ocppsenddata[61] = 0; ocppsenddata[62]=0; ocppsenddata[64]=0;
//			plc1_vehicle_error = 0;
//			plc_failure = 0;
			ocppsenddata[62] = (uint8_t)acmetercommfailure + (uint8_t)dcmetercommfailure * 2 + (uint8_t)acundervoltageflag * 4 + (uint8_t)acovervoltageflag * 8 + (uint8_t)(!CheckGunWiseModuleWorking(1) && rectifier_fault_detect_on) * 16 + (uint8_t)0 * 32 + (uint8_t)(!CheckGunWiseModuleWorking(2) && rectifier_fault_detect_on) * 64 + (uint8_t)reset_failure * 128;
			ocppsenddata[64] = (uint8_t)plc1_vehicle_error + (uint8_t)plc2_vehicle_error * 2 + (uint8_t)dc2metercommfailure * 4 + (uint8_t)plc2_failure * 8 + (uint8_t)pluggedIN * 16 + (uint8_t)pluggedIN2 * 32 + (uint8_t)reset_acknowledgement * 128;
		}
		if(/*(auto_charge_flag && gunstatus2!=2 && gunstatus2!=3 && autocharge_gun_command2 >= 1) || */gunstatus2_display == 6)
		{
//			ocppsenddata[61] = 0; ocppsenddata[62]=0; ocppsenddata[64]=0;
//			plc2_vehicle_error = 0;
//			plc2_failure = 0;
			ocppsenddata[64] = (uint8_t)plc1_vehicle_error + (uint8_t)plc2_vehicle_error * 2 + (uint8_t)dc2metercommfailure * 4 + (uint8_t)0 * 8 + (uint8_t)pluggedIN * 16 + (uint8_t)pluggedIN2 * 32 + (uint8_t)reset_acknowledgement * 128;
		}
		if(/*(auto_charge_flag && gunstatus!=2 && gunstatus!=3 && autocharge_gun_command >= 1 && gunstatus2!=2 && gunstatus2!=3 && autocharge_gun_command2 >= 1) || */(gunstatus_display == 6 && gunstatus2_display == 6))
		{
//			ocppsenddata[61] = 0; ocppsenddata[62]=0; ocppsenddata[64]=0;
//			plc1_vehicle_error = 0;
//			plc_failure = 0;
			ocppsenddata[62] = (uint8_t)acmetercommfailure + (uint8_t)dcmetercommfailure * 2 + (uint8_t)acundervoltageflag * 4 + (uint8_t)acovervoltageflag * 8 + (uint8_t)(!CheckGunWiseModuleWorking(1) && rectifier_fault_detect_on) * 16 + (uint8_t)0 * 32 + (uint8_t)(!CheckGunWiseModuleWorking(2) && rectifier_fault_detect_on) * 64 + (uint8_t)reset_failure * 128;
			ocppsenddata[64] = (uint8_t)plc1_vehicle_error + (uint8_t)plc2_vehicle_error * 2 + (uint8_t)dc2metercommfailure * 4 + (uint8_t)0 * 8 + (uint8_t)pluggedIN * 16 + (uint8_t)pluggedIN2 * 32 + (uint8_t)reset_acknowledgement * 128;
		}
		if((!firsttimefault && !firsttimefault2 && !pluggedIN && !pluggedIN2) || (plc_failure && plc2_failure))
		{
//			ocppsenddata[61] = 0; ocppsenddata[62]=0; ocppsenddata[64]=0;
			ocppsenddata[62] = (uint8_t)acmetercommfailure + (uint8_t)dcmetercommfailure * 2 + (uint8_t)acundervoltageflag * 4 + (uint8_t)acovervoltageflag * 8 + (uint8_t)0 * 16 + (uint8_t)plc_failure * 32 + (uint8_t)0 * 64 + (uint8_t)reset_failure * 128;
		}
		ocppsenddata[65] = (uint8_t)(readalarmstatus[0] >> 24);
		ocppsenddata[66] = (uint8_t)(readalarmstatus[0] >> 16);
		ocppsenddata[67] = (uint8_t)(readalarmstatus[0] >> 8);
		ocppsenddata[68] = (uint8_t)(readalarmstatus[0]);
		ocppsenddata[69] = (uint8_t)(readalarmstatus[1] >> 24);
		ocppsenddata[70] = (uint8_t)(readalarmstatus[1] >> 16);
		ocppsenddata[71] = (uint8_t)(readalarmstatus[1] >> 8);
		ocppsenddata[72] = (uint8_t)(readalarmstatus[1]);
		temporary = FLOAT2HEX(param[15]);
		ocppsenddata[75] = (uint8_t)(temporary >> 8);
		ocppsenddata[76] = (uint8_t)(temporary);
		ocppsenddata[73] = (uint8_t)(temporary >> 24);
		ocppsenddata[74] = (uint8_t)(temporary >> 16);
		ocppsenddata[77] = (uint8_t)(evsedcstatus_1.EVSEPresentVoltage_1>>8);
		ocppsenddata[78] = (uint8_t)(evsedcstatus_1.EVSEPresentVoltage_1);
		ocppsenddata[79] = (uint8_t)(evsedcstatus_1.EVSEPresentCurrent_1>>8);
		ocppsenddata[80] = (uint8_t)(evsedcstatus_1.EVSEPresentCurrent_1);
		if(evstatusdisplay_1.EVSoC_1 <= 100)
			ocppsenddata[81] = (uint8_t)evstatusdisplay_1.EVSoC_1;
		temporary = FLOAT2HEX((gun2temp[0]+gun2temp[1])/2);
		ocppsenddata[84] = (uint8_t)(temporary >> 8);
		ocppsenddata[85] = (uint8_t)(temporary);
		ocppsenddata[82] = (uint8_t)(temporary >> 24);
		ocppsenddata[83] = (uint8_t)(temporary >> 16);
		ocppsenddata[86] = gunstatus2;
		ocppsenddata[87] = gunselection;
		ocppsenddata[88] = (uint8_t)(autocharge_macid >> 40);
		ocppsenddata[89] = (uint8_t)(autocharge_macid >> 32);
		ocppsenddata[90] = (uint8_t)(autocharge_macid >> 24);
		ocppsenddata[91] = (uint8_t)(autocharge_macid >> 16);
		ocppsenddata[92] = (uint8_t)(autocharge_macid >> 8);
		ocppsenddata[93] = (uint8_t)(autocharge_macid);
		if(date_time.year >= 2025)
		{
		ocppsenddata[94] = (uint8_t)(date_time.day);
		ocppsenddata[95] = (uint8_t)(date_time.hour);
		ocppsenddata[96] = (uint8_t)(date_time.minute);
		ocppsenddata[97] = (uint8_t)(date_time.month);
		ocppsenddata[98] = (uint8_t)(date_time.second);
		ocppsenddata[99] = (uint8_t)(date_time.year - 2000);
		}
		else
		{
			ocppsenddata[94] = 0;
			ocppsenddata[95] = 0;
			ocppsenddata[96] = 0;
			ocppsenddata[97] = 0;
			ocppsenddata[98] = 0;
			ocppsenddata[99] = 0;
		}

		ocppsenddata[100] = (uint8_t)(schedulecompleteflag[0]);
		ocppsenddata[101] = (uint8_t)(schedulecompleteflag[1]);

//		for(uint8_t i = 0; i<50; i++)
//			ocppsenddata[102 + i] = authkey[i];
//		for(uint8_t i = 0; i<50; i++)
//			ocppsenddata[152 + i] = url[i];
//		for(uint8_t i = 0; i<30; i++)
//			ocppsenddata[202 + i] = cpid[i];
		calculate_CRC(&ocppsenddata[102], &ocppsenddata[0], 102);

//		SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
		display("OCPP RFID: ", 11);
//		SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
	    displaydecimaldata8bit(&uid.uidByte[0], 7);
	//    SDK_DelayAtLeastUs(50, CLOCK_GetFreq(kCLOCK_CpuClk));
	    display("\n\r", 2);
//	    SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));

//	if(request_ocpp_flag == 1)
//	{
//		ocppsenddata[0] = 0x01;			//.....response byte 1 = slaveID(0x01=1).......
//		ocppsenddata[1] = 0x04;			//.....response byte 2 = functioncode(0x04=4)......
//		ocppsenddata[2] = 66;						//.....response byte 3 = bytecount(2*quantity of register = 2*0x14 = 2*20 = 40)......left shift by 1 doubles the quantity of register hence giving bytecount.......
//		ocppsenddata[3] = uid.uidByte[0];
//		ocppsenddata[4] = uid.uidByte[1];
//		ocppsenddata[5] = uid.uidByte[2];
//		ocppsenddata[6] = uid.uidByte[3];
//		ocppsenddata[7] = uid.uidByte[4];
//		ocppsenddata[8] = uid.uidByte[5];
//		ocppsenddata[9] = uid.uidByte[6];
//		ocppsenddata[10] = gunstatus;
//		uint32_t temporary = convertFloatToHexString((temp[0]+temp[1])/2);
//		ocppsenddata[13] = (uint8_t)(temporary >> 8);
//		ocppsenddata[14] = (uint8_t)(temporary);
//		ocppsenddata[11] = (uint8_t)(temporary >> 24);
//		ocppsenddata[12] = (uint8_t)(temporary >> 16);
//		ocppsenddata[15] = (uint8_t)evstatusdisplay.EVSoC;
//		ocppsenddata[16] = (uint8_t)(evsedcstatus.EVSEPresentVoltage>>8);
//		ocppsenddata[17] = (uint8_t)(evsedcstatus.EVSEPresentVoltage);
//		ocppsenddata[18] = (uint8_t)(evsedcstatus.EVSEPresentCurrent>>8);
//		ocppsenddata[19] = (uint8_t)(evsedcstatus.EVSEPresentCurrent);
//		temporary = convertFloatToHexString(param[12]);
//		ocppsenddata[22] = (uint8_t)(temporary >> 8);
//		ocppsenddata[23] = (uint8_t)(temporary);
//		ocppsenddata[20] = (uint8_t)(temporary >> 24);
//		ocppsenddata[21] = (uint8_t)(temporary >> 16);
//		temporary = convertFloatToHexString(param[8]);
//		ocppsenddata[26] = (uint8_t)(temporary >> 8);
//		ocppsenddata[27] = (uint8_t)(temporary);
//		ocppsenddata[24] = (uint8_t)(temporary >> 24);
//		ocppsenddata[25] = (uint8_t)(temporary >> 16);
//		temporary = convertFloatToHexString(param[13]);
//		ocppsenddata[30] = (uint8_t)(temporary >> 8);
//		ocppsenddata[31] = (uint8_t)(temporary);
//		ocppsenddata[28] = (uint8_t)(temporary >> 24);
//		ocppsenddata[29] = (uint8_t)(temporary >> 16);
//		ocppsenddata[32] = (uint8_t)(param[9] * 100);
//		for(uint8_t i=0; i<3; i++)				//.....response byte 4 to 83 = 80 databytes stored (msb first) = 40 register(demoarray) data stored = 20 float values........Right shift quantity of register divides the quantity by 2 and gives number of float values.....
//		{
//			/*.........breaking float values to their corresponding 4-bytes.........IEEE method........*/
//			uint32_t temporary = convertFloatToHexString(param[i+4]);
//			ocppsenddata[35 + (i << 2)] = (uint8_t)(temporary >> 8);
//			ocppsenddata[36 + (i << 2)] = (uint8_t)(temporary);
//			ocppsenddata[33 + (i << 2)] = (uint8_t)(temporary >> 24);
//			ocppsenddata[34 + (i << 2)] = (uint8_t)(temporary >> 16);
//		}
//		for(uint8_t i=0; i<3; i++)				//.....response byte 4 to 83 = 80 databytes stored (msb first) = 40 register(demoarray) data stored = 20 float values........Right shift quantity of register divides the quantity by 2 and gives number of float values.....
//		{
//			/*.........breaking float values to their corresponding 4-bytes.........IEEE method........*/
//			uint32_t temporary = convertFloatToHexString(param[i]);
//			ocppsenddata[47 + (i << 2)] = (uint8_t)(temporary >> 8);
//			ocppsenddata[48 + (i << 2)] = (uint8_t)(temporary);
//			ocppsenddata[45 + (i << 2)] = (uint8_t)(temporary >> 24);
//			ocppsenddata[46 + (i << 2)] = (uint8_t)(temporary >> 16);
//		}
//		temporary = convertFloatToHexString(param[11]);
//		ocppsenddata[59] = (uint8_t)(temporary >> 8);
//		ocppsenddata[60] = (uint8_t)(temporary);
//		ocppsenddata[57] = (uint8_t)(temporary >> 24);
//		ocppsenddata[58] = (uint8_t)(temporary >> 16);
//		ocppsenddata[61] = (uint8_t)GPIO_PinRead(GPIO2, 0U) + (uint8_t)GPIO_PinRead(GPIO2, 1U) * 2 + (uint8_t)GPIO_PinRead(GPIO2, 2U) * 4 + (uint8_t)GPIO_PinRead(GPIO2, 3U) * 8 + (uint8_t)GPIO_PinRead(GPIO2, 4U) * 16 + (uint8_t)overtemp[0] * 32 + (uint8_t)overtemp[1] * 64;
//		ocppsenddata[62] = (uint8_t)acmetercommfailure + (uint8_t)dcmetercommfailure * 2 + (uint8_t)acundervoltageflag * 4 + (uint8_t)acovervoltageflag * 8 + (uint8_t)PEMcommflag * 16 + (uint8_t)plc_status[0] * 32 + (uint8_t)reset_failure * 128;
//		ocppsenddata[63] = rfid_tapped;
//		ocppsenddata[64] = (uint8_t)plc1_vehicle_error + (uint8_t)plc2_vehicle_error * 2 + (uint8_t)dc2metercommfailure * 4 + (uint8_t)plc2_status[0] * 8;
//		ocppsenddata[65] = (uint8_t)(readalarmstatus[0] >> 24);
//		ocppsenddata[66] = (uint8_t)(readalarmstatus[0] >> 16);
//		ocppsenddata[67] = (uint8_t)(readalarmstatus[0] >> 8);
//		ocppsenddata[68] = (uint8_t)(readalarmstatus[0]);
//		calculate_CRC(&ocppsenddata[69], &ocppsenddata[0], 69);
//	}
//	else if(request_ocpp_flag == 0)
//	{
//		ocppsenddata[0] = 0x01;			//.....response byte 1 = slaveID(0x01=1).......
//		ocppsenddata[1] = 0x04;			//.....response byte 2 = functioncode(0x04=4)......
//		ocppsenddata[2] = 19;
//		ocppsenddata[3] = (uint8_t)(readalarmstatus[1] >> 24);
//		ocppsenddata[4] = (uint8_t)(readalarmstatus[1] >> 16);
//		ocppsenddata[5] = (uint8_t)(readalarmstatus[1] >> 8);
//		ocppsenddata[6] = (uint8_t)(readalarmstatus[1]);
//		uint32_t temporary = convertFloatToHexString(param[15]);
//		ocppsenddata[9] = (uint8_t)(temporary >> 8);
//		ocppsenddata[10] = (uint8_t)(temporary);
//		ocppsenddata[7] = (uint8_t)(temporary >> 24);
//		ocppsenddata[8] = (uint8_t)(temporary >> 16);
//		ocppsenddata[11] = (uint8_t)(evsedcstatus_1.EVSEPresentVoltage_1>>8);
//		ocppsenddata[12] = (uint8_t)(evsedcstatus_1.EVSEPresentVoltage_1);
//		ocppsenddata[13] = (uint8_t)(evsedcstatus_1.EVSEPresentCurrent_1>>8);
//		ocppsenddata[14] = (uint8_t)(evsedcstatus_1.EVSEPresentCurrent_1);
//		ocppsenddata[15] = (uint8_t)evstatusdisplay_1.EVSoC_1;
//		temporary = convertFloatToHexString((temp[2]+temp[3])/2);
//		ocppsenddata[18] = (uint8_t)(temporary >> 8);
//		ocppsenddata[19] = (uint8_t)(temporary);
//		ocppsenddata[16] = (uint8_t)(temporary >> 24);
//		ocppsenddata[17] = (uint8_t)(temporary >> 16);
//		ocppsenddata[20] = gunstatus2;
//		ocppsenddata[21] = gunselection;
//		calculate_CRC(&ocppsenddata[22], &ocppsenddata[0], 22);
//	}
}

void hardware_fault_reset_ocpp()
{
	static uint8_t counter_hardwarefault[5] = {0};
    if(emergency_status[0] == 1 && counter_hardwarefault[0] >= 2)
    {
    	counter_hardwarefault[0] = 0;
    	emergency_status[0] = 0;
    }
    else if(emergency_status[0] == 1)
    	counter_hardwarefault[0]++;
    else
    	counter_hardwarefault[0] = 0;

    if(powerloss_status[0] == 1 && counter_hardwarefault[1] >= 2)
    {
    	counter_hardwarefault[1] = 0;
    	powerloss_status[0] = 0;
    }
    else if(powerloss_status[0] == 1)
    	counter_hardwarefault[1]++;
    else
    	counter_hardwarefault[1] = 0;

    if(groundfault_status[0] == 1 && counter_hardwarefault[2] >= 2)
    {
    	counter_hardwarefault[2] = 0;
    	groundfault_status[0] = 0;
    }
    else if(groundfault_status[0] == 1)
    	counter_hardwarefault[2]++;
    else
    	counter_hardwarefault[2] = 0;

    if(isolation1_status[0] == 1 && counter_hardwarefault[3] >= 2)
    {
    	counter_hardwarefault[3] = 0;
    	isolation1_status[0] = 0;
    }
    else if(isolation1_status[0] == 1)
    	counter_hardwarefault[3]++;
    else
    	counter_hardwarefault[3] = 0;

    if(isolation2_status[0] == 1 && counter_hardwarefault[4] >= 2)
    {
    	counter_hardwarefault[4] = 0;
    	isolation2_status[0] = 0;
    }
    else if(isolation2_status[0] == 1)
    	counter_hardwarefault[4]++;
    else
    	counter_hardwarefault[4] = 0;
}

void reservation_counter_generate()
{
	uint32_t temp = 0;
//	for(int i = 0; i<no_of_guns; i++)
//	{
	if(date_time.year >= 2025 && txn_status == 12 && reserved[0].year != 0 && (date_time.year < (reserved[0].year + 2000) || (date_time.year == (reserved[0].year + 2000) && reserved[0].month >= date_time.month)))
	{
		if(date_time.year == (reserved[0].year + 2000)  && reserved[0].month == date_time.month && reserved[0].day == date_time.day)
			temp = (reserved[0].hour * 3600 + reserved[0].min * 60 + reserved[0].sec) - (date_time.hour * 3600 + date_time.minute * 60 + date_time.second);
		else if(date_time.year == (reserved[0].year + 2000) && reserved[0].month == date_time.month && reserved[0].day < date_time.day)
			temp = 0;
		else
		{
			temp = 86400 - (date_time.hour*3600 + date_time.minute*60 + date_time.second) + (reserved[0].hour*3600 + reserved[0].min*60 + reserved[0].sec);
			if(temp >= 86400)
				temp = 86400;
		}
		reservation_counter[0].hour = (uint8_t)(temp / 3600);
		reservation_counter[0].min = (uint8_t)((temp % 3600) / 60);
	}
	else
	{
		reservation_counter[0].hour = 0;
		reservation_counter[0].min = 0;
	}
//	}
	if(date_time.year >= 2025 && txn_status2 == 12 && reserved[1].year != 0 && (date_time.year < (reserved[1].year + 2000) || (date_time.year == (reserved[1].year + 2000) && reserved[1].month >= date_time.month)))
	{
		if(date_time.year == (reserved[1].year + 2000)  && reserved[1].month == date_time.month && reserved[1].day == date_time.day)
			temp = (reserved[1].hour * 3600 + reserved[1].min * 60 + reserved[1].sec) - (date_time.hour * 3600 + date_time.minute * 60 + date_time.second);
		else if(date_time.year == (reserved[1].year + 2000) && reserved[1].month == date_time.month && reserved[1].day < date_time.day)
			temp = 0;
		else
		{
			temp = 86400 - (date_time.hour*3600 + date_time.minute*60 + date_time.second) + (reserved[1].hour*3600 + reserved[1].min*60 + reserved[1].sec);
			if(temp >= 86400)
				temp = 86400;
		}
		reservation_counter[1].hour = (uint8_t)(temp / 3600);
		reservation_counter[1].min = (uint8_t)((temp % 3600) / 60);
	}
	else
	{
		reservation_counter[1].hour = 0;
		reservation_counter[1].min = 0;
	}
}
