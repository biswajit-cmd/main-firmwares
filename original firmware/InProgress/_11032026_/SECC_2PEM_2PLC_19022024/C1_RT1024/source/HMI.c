/*
 * HMI.c
 *
 *  Created on: 28-Aug-2023
 *      Author: Administrator
 */

#ifndef HMI_C_
#define HMI_C_

#include "HMI.h"
#include "PLC.h"
#include "RFID.h"
#include "ocpp.h"
#include "ADC.h"
#include "datalogging.h"

bool delay17Completed = false, delay18Completed = false, readflag = false, writeflag = false;
uint8_t receiveddata[20] = {0}, senddata[100] = {0};
bool gunselectionpage=0;
uint8_t pageno = page1;
bool qrcodedisplayflag = 0;
bool initialSOCdisplayflag = 0;
//float demoarray[20] = {256.78, 523.36, 248.56, 635.66, 25.13, 256.65, 325.96, 756.23, 6532.36, 895.89, 12.75, 36.36, 16.15, 896.69, 258.32, 651.85, 29.36, 26.24, 54.15, 5.87};
void hmifunc();
uint32_t time_measure(uint8_t);

HMI_MESSAGE_NUMBER hmi_message_number=page1;
volatile bool tx4OnGoing                 	= false;
volatile bool rx4OnGoing                 	= false;
volatile bool rx4BufferEmpty            	= true;
volatile bool tx4BufferFull             	= true;

uint8_t hrs = 0, mins = 0, hrs2 = 0, mins2 = 0, SEC_COUNTER_GUN2 = 0, SEC_COUNTER_GUN1 = 0;
uint32_t TIME_COUNTER_GUN2 = 0, TIME_COUNTER_GUN1 = 0;
uint8_t index_transaction_logs = 2, index_fault_logs = 2;
uint16_t tr_address = 0x2000, event_address = 0x2fa0;

void reset_receive_buffer4()
{
	for(int i=0; i<LPUART4_RX_BUFFER_SIZE; i++)
		LPUART4_rxBuffer[i] = 0;
}

void hmi_callback_function(LPUART_Type *base, lpuart_handle_t *handle, status_t status, void *userData)
{
    if (kStatus_LPUART_TxIdle == status)
        tx4BufferFull = false;

    if (kStatus_LPUART_RxIdle == status)
        rx4BufferEmpty = false;
}

void switchhmimessage_comm_successful(bool successflag)
{
	switch(pageno)
	{
	case page1:
		if(hmi_message_number == Setting_parameter)
		{
			hmi_message_number = page1;
			if(successflag)
				display("Set\n\r", 5);
		}
		else if(hmi_message_number == page1)
		{
			hmi_message_number = Allpage;
			if(successflag)
				display("page1\n\r", 7);
		}
		else if(hmi_message_number == Allpage)
		{
			poll_flag[1] = 0;
			hmi_message_number = Setting_parameter;
			if(successflag)
				display("allpage\n\r", 9);
		}
		break;
	case page4:
		if(hmi_message_number == Setting_parameter)
		{
			hmi_message_number = page4;
			if(successflag)
				display("Set\n\r", 5);
		}
		else if(hmi_message_number == page4)
		{
			hmi_message_number = Allpage;
			if(successflag)
				display("page4\n\r", 7);
		}
		else if(hmi_message_number == Allpage)
		{
			poll_flag[1] = 0;
			hmi_message_number = Setting_parameter;
			if(successflag)
				display("allpage\n\r", 9);
		}
		break;
	case page5:
		if(hmi_message_number == Setting_parameter)
		{
			hmi_message_number = page5;
			if(successflag)
				display("Set\n\r", 5);
		}
		else if(hmi_message_number == page5)
		{
			hmi_message_number = Allpage;
			if(successflag)
				display("page5\n\r", 7);
		}
		else if(hmi_message_number == Allpage)
		{
			poll_flag[1] = 0;
			hmi_message_number = Setting_parameter;
			if(successflag)
				display("allpage\n\r", 9);
		}
		break;
	case page6:
		if(hmi_message_number == Setting_parameter)
		{
			hmi_message_number = page6;
			if(successflag)
				display("Set\n\r", 5);
		}
		else if(hmi_message_number == page6)
		{
			hmi_message_number = Allpage;
			if(successflag)
				display("page6\n\r", 7);
		}
		else if(hmi_message_number == Allpage)
		{
			poll_flag[1] = 0;
			hmi_message_number = Setting_parameter;
			if(successflag)
				display("allpage\n\r", 9);
		}
		break;
	case page7:
		if(hmi_message_number == Setting_parameter)
		{
			hmi_message_number = page7;
			if(successflag)
				display("Set\n\r", 5);
		}
		else if(hmi_message_number == page7)
		{
			hmi_message_number = Allpage;
			if(successflag)
				display("page7\n\r", 7);
		}
		else if(hmi_message_number == Allpage)
		{
			poll_flag[1] = 0;
			hmi_message_number = Setting_parameter;
			if(successflag)
				display("allpage\n\r", 9);
		}
		break;
	case page8:
		if(hmi_message_number == Setting_parameter)
		{
			hmi_message_number = page8;
			if(successflag)
				display("Set\n\r", 5);
		}
		else if(hmi_message_number == page8)
		{
			hmi_message_number = Allpage;
			if(successflag)
				display("page8\n\r", 7);
		}
		else if(hmi_message_number == Allpage)
		{
			poll_flag[1] = 0;
			hmi_message_number = Setting_parameter;
			if(successflag)
				display("allpage\n\r", 9);
		}
		break;
	case page10:
		if(hmi_message_number == Setting_parameter)
		{
			hmi_message_number = page10;
			if(successflag)
				display("Set\n\r", 5);
		}
		else if(hmi_message_number == page10)
		{
			hmi_message_number = Allpage;
			if(successflag)
				display("page10\n\r", 8);
		}
		else if(hmi_message_number == Allpage)
		{
			poll_flag[1] = 0;
			hmi_message_number = Setting_parameter;
			if(successflag)
				display("allpage\n\r", 9);
		}
		break;
	case page11:
		if(hmi_message_number == Setting_parameter)
		{
			hmi_message_number = page11;
			if(successflag)
				display("Set\n\r", 5);
		}
		else if(hmi_message_number == page11)
		{
			hmi_message_number = Allpage;
			if(successflag)
				display("page11\n\r", 8);
		}
		else if(hmi_message_number == Allpage)
		{
			poll_flag[1] = 0;
			hmi_message_number = Setting_parameter;
			if(successflag)
				display("allpage\n\r", 9);
		}
		break;
	case page12:
		if(hmi_message_number == Setting_parameter)
		{
			hmi_message_number = Allpage;
			if(successflag)
				display("Set\n\r", 5);
		}
		else if(hmi_message_number == Allpage)
		{
			poll_flag[1] = 0;
			hmi_message_number = Setting_parameter;
			if(successflag)
				display("allpage\n\r", 9);
		}
		break;
	case page13:
		if(hmi_message_number == Setting_parameter)
		{
			hmi_message_number = Allpage;
			if(successflag)
				display("Set\n\r", 5);
		}
		else if(hmi_message_number == Allpage)
		{
			poll_flag[1] = 0;
			hmi_message_number = Setting_parameter;
			if(successflag)
				display("allpage\n\r", 9);
		}
		break;
	case page14:
		if(hmi_message_number == Setting_parameter)
		{
			hmi_message_number = Allpage;
			if(successflag)
				display("Set\n\r", 5);
		}
		else if(hmi_message_number == Allpage)
		{
			poll_flag[1] = 0;
			hmi_message_number = Setting_parameter;
			if(successflag)
				display("allpage\n\r", 9);
		}
		break;
	case page15:
		if(hmi_message_number == Setting_parameter)
		{
			hmi_message_number = Allpage;
			if(successflag)
				display("Set\n\r", 5);
		}
		else if(hmi_message_number == Allpage)
		{
			poll_flag[1] = 0;
			hmi_message_number = Setting_parameter;
			if(successflag)
				display("allpage\n\r", 9);
		}
		break;
	case page17:
		if(hmi_message_number == Setting_parameter)
		{
			hmi_message_number = Allpage;
			if(successflag)
				display("Set\n\r", 5);
		}
		else if(hmi_message_number == Allpage)
		{
			poll_flag[1] = 0;
			hmi_message_number = Setting_parameter;
			if(successflag)
				display("allpage\n\r", 9);
		}
		break;
	case page18:
		if(hmi_message_number == Setting_parameter)
		{
			hmi_message_number = Allpage;
			if(successflag)
				display("Set\n\r", 5);
		}
		else if(hmi_message_number == Allpage)
		{
			poll_flag[1] = 0;
			hmi_message_number = Setting_parameter;
			if(successflag)
				display("allpage\n\r", 9);
		}
		break;
	case page19:
		if(hmi_message_number == Setting_parameter)
		{
			hmi_message_number = Allpage;
			if(successflag)
				display("Set\n\r", 5);
		}
		else if(hmi_message_number == Allpage)
		{
			poll_flag[1] = 0;
			hmi_message_number = Setting_parameter;
			if(successflag)
				display("allpage\n\r", 9);
		}
		break;
	case page20:
		if(hmi_message_number == Setting_parameter)
		{
			hmi_message_number = Allpage;
			if(successflag)
				display("Set\n\r", 5);
		}
		else if(hmi_message_number == Allpage)
		{
			poll_flag[1] = 0;
			hmi_message_number = Setting_parameter;
			if(successflag)
				display("allpage\n\r", 9);
		}
		break;
	case page21:
		if(hmi_message_number == Setting_parameter)
		{
			hmi_message_number = Allpage;
			if(successflag)
				display("Set\n\r", 5);
		}
		else if(hmi_message_number == Allpage)
		{
			poll_flag[1] = 0;
			hmi_message_number = Setting_parameter;
			if(successflag)
				display("allpage\n\r", 9);
		}
		break;
	case page22:
		if(hmi_message_number == Setting_parameter)
		{
			hmi_message_number = Allpage;
			if(successflag)
				display("Set\n\r", 5);
		}
		else if(hmi_message_number == Allpage)
		{
			poll_flag[1] = 0;
			hmi_message_number = Setting_parameter;
			if(successflag)
				display("allpage\n\r", 9);
		}
		break;
	case page24:
		if(hmi_message_number == Setting_parameter)
		{
			hmi_message_number = Allpage;
			if(successflag)
				display("Set\n\r", 5);
		}
		else if(hmi_message_number == Allpage)
		{
			poll_flag[1] = 0;
			hmi_message_number = Setting_parameter;
			if(successflag)
				display("allpage\n\r", 9);
		}
		break;
	case page25:
		if(hmi_message_number == Setting_parameter)
		{
			hmi_message_number = Allpage;
			if(successflag)
				display("Set\n\r", 5);
		}
		else if(hmi_message_number == Allpage)
		{
			poll_flag[1] = 0;
			hmi_message_number = Setting_parameter;
			if(successflag)
				display("allpage\n\r", 9);
		}
		break;
	case page26:
		if(hmi_message_number == Setting_parameter)
		{
			hmi_message_number = Allpage;
			if(successflag)
				display("Set\n\r", 5);
		}
		else if(hmi_message_number == Allpage)
		{
			poll_flag[1] = 0;
			hmi_message_number = Setting_parameter;
			if(successflag)
				display("allpage\n\r", 9);
		}
		break;
	case page27:
		if(hmi_message_number == Setting_parameter)
		{
			hmi_message_number = Allpage;
			if(successflag)
				display("Set\n\r", 5);
		}
		else if(hmi_message_number == Allpage)
		{
			poll_flag[1] = 0;
			hmi_message_number = Setting_parameter;
			if(successflag)
				display("allpage\n\r", 9);
		}
		break;
	case page28:
		if(hmi_message_number == Setting_parameter)
		{
			hmi_message_number = Allpage;
			if(successflag)
				display("Set\n\r", 5);
		}
		else if(hmi_message_number == Allpage)
		{
			poll_flag[1] = 0;
			hmi_message_number = Setting_parameter;
			if(successflag)
				display("allpage\n\r", 9);
		}
		break;
	case page30:
		if(hmi_message_number == Setting_parameter)
		{
			hmi_message_number = page30;
			if(successflag)
				display("Set\n\r", 5);
		}
		else if(hmi_message_number == page30)
		{
			hmi_message_number = Allpage;
			if(successflag)
				display("page30\n\r", 8);
		}
		else if(hmi_message_number == Allpage)
		{
			poll_flag[1] = 0;
			hmi_message_number = Setting_parameter;
			if(successflag)
				display("allpage\n\r", 9);
		}
		break;
	case page31:
		if(hmi_message_number == Setting_parameter)
		{
			hmi_message_number = page31;
			if(successflag)
				display("Set\n\r", 5);
		}
		else if(hmi_message_number == page31)
		{
			hmi_message_number = Allpage;
			if(successflag)
				display("page31\n\r", 8);
		}
		else if(hmi_message_number == Allpage)
		{
			poll_flag[1] = 0;
			hmi_message_number = Setting_parameter;
			if(successflag)
				display("allpage\n\r", 9);
		}
		break;
	case page32:
		if(hmi_message_number == Setting_parameter)
		{
			hmi_message_number = page32;
			if(successflag)
				display("Set\n\r", 5);
		}
		else if(hmi_message_number == page32)
		{
			hmi_message_number = Allpage;
			if(successflag)
				display("page32\n\r", 8);
		}
		else if(hmi_message_number == Allpage)
		{
			poll_flag[1] = 0;
			hmi_message_number = Setting_parameter;
			if(successflag)
				display("allpage\n\r", 9);
		}
		break;
	case page33:
		if(hmi_message_number == Setting_parameter)
		{
			hmi_message_number = page33;
			if(successflag)
				display("Set\n\r", 5);
		}
		else if(hmi_message_number == page33)
		{
			hmi_message_number = Allpage;
			if(successflag)
				display("page33\n\r", 8);
		}
		else if(hmi_message_number == Allpage)
		{
			poll_flag[1] = 0;
			hmi_message_number = Setting_parameter;
			if(successflag)
				display("allpage\n\r", 9);
		}
		break;
	case page35:
		if(hmi_message_number == Setting_parameter)
		{
			hmi_message_number = Allpage;
			if(successflag)
				display("Set\n\r", 5);
		}
		else if(hmi_message_number == Allpage)
		{
			poll_flag[1] = 0;
			hmi_message_number = Setting_parameter;
			if(successflag)
				display("allpage\n\r", 9);
		}
		break;
	case 70:
		if(hmi_message_number == Setting_parameter)
		{
			hmi_message_number = 70;
			if(successflag)
				display("Set\n\r", 5);
		}
		else if(hmi_message_number == 70)
		{
			hmi_message_number = Allpage;
			if(successflag)
				display("page30\n\r", 8);
		}
		else if(hmi_message_number == Allpage)
		{
			poll_flag[1] = 0;
			hmi_message_number = Setting_parameter;
			if(successflag)
				display("allpage\n\r", 9);
		}
		break;
	case 71:
		if(hmi_message_number == Setting_parameter)
		{
			hmi_message_number = 71;
			if(successflag)
				display("Set\n\r", 5);
		}
		else if(hmi_message_number == 71)
		{
			hmi_message_number = Allpage;
			if(successflag)
				display("page30\n\r", 8);
		}
		else if(hmi_message_number == Allpage)
		{
			poll_flag[1] = 0;
			hmi_message_number = Setting_parameter;
			if(successflag)
				display("allpage\n\r", 9);
		}
		break;
	case 72:
		if(hmi_message_number == Setting_parameter)
		{
			hmi_message_number = 72;
			if(successflag)
				display("Set\n\r", 5);
		}
		else if(hmi_message_number == 72)
		{
			hmi_message_number = Allpage;
			if(successflag)
				display("page31\n\r", 8);
		}
		else if(hmi_message_number == Allpage)
		{
			poll_flag[1] = 0;
			hmi_message_number = Setting_parameter;
			if(successflag)
				display("allpage\n\r", 9);
		}
		break;
	case 73:
		if(hmi_message_number == Setting_parameter)
		{
			hmi_message_number = 73;
			if(successflag)
				display("Set\n\r", 5);
		}
		else if(hmi_message_number == 73)
		{
			hmi_message_number = Allpage;
			if(successflag)
				display("page31\n\r", 8);
		}
		else if(hmi_message_number == Allpage)
		{
			poll_flag[1] = 0;
			hmi_message_number = Setting_parameter;
			if(successflag)
				display("allpage\n\r", 9);
		}
		break;
	case 74:
		if(hmi_message_number == Setting_parameter)
		{
			hmi_message_number = 74;
			if(successflag)
				display("Set\n\r", 5);
		}
		else if(hmi_message_number == 74)
		{
			hmi_message_number = Allpage;
			if(successflag)
				display("page32\n\r", 8);
		}
		else if(hmi_message_number == Allpage)
		{
			poll_flag[1] = 0;
			hmi_message_number = Setting_parameter;
			if(successflag)
				display("allpage\n\r", 9);
		}
		break;
	case 75:
		if(hmi_message_number == Setting_parameter)
		{
			hmi_message_number = 75;
			if(successflag)
				display("Set\n\r", 5);
		}
		else if(hmi_message_number == 75)
		{
			hmi_message_number = Allpage;
			if(successflag)
				display("page32\n\r", 8);
		}
		else if(hmi_message_number == Allpage)
		{
			poll_flag[1] = 0;
			hmi_message_number = Setting_parameter;
			if(successflag)
				display("allpage\n\r", 9);
		}
		break;
	case 76:
		if(hmi_message_number == Setting_parameter)
		{
			hmi_message_number = 76;
			if(successflag)
				display("Set\n\r", 5);
		}
		else if(hmi_message_number == 76)
		{
			hmi_message_number = Allpage;
			if(successflag)
				display("page33\n\r", 8);
		}
		else if(hmi_message_number == Allpage)
		{
			poll_flag[1] = 0;
			hmi_message_number = Setting_parameter;
			if(successflag)
				display("allpage\n\r", 9);
		}
		break;
	case 77:
		if(hmi_message_number == Setting_parameter)
		{
			hmi_message_number = 77;
			if(successflag)
				display("Set\n\r", 5);
		}
		else if(hmi_message_number == 77)
		{
			hmi_message_number = Allpage;
			if(successflag)
				display("page33\n\r", 8);
		}
		else if(hmi_message_number == Allpage)
		{
			poll_flag[1] = 0;
			hmi_message_number = Setting_parameter;
			if(successflag)
				display("allpage\n\r", 9);
		}
		break;
	default:
		if(hmi_message_number == Setting_parameter)
		{
			hmi_message_number = Allpage;
			if(successflag)
				display("Set\n\r", 5);
		}
		else if(hmi_message_number == Allpage)
		{
			poll_flag[1] = 0;
			hmi_message_number = Setting_parameter;
			if(successflag)
				display("allpage\n\r", 9);
		}
		break;
	}
}

void hmi_parameter_send_receive(uint8_t *Request, uint8_t *length)
{
	uint32_t temp;
	switch(hmi_message_number)
	{
	case Setting_parameter:
			*(Request+0) = 0x5A;
			*(Request+1) = 0x03;
			*(Request+2) = 0x30;
			*(Request+3) = 0x00;
			*(Request+4) = 0x00;
			*(Request+5) = 0x05;
			calculate_CRC(&(*(Request+6)), &(*(Request+0)), 6);
			*length = 8;
			break;
	case Allpage:
		if(ocpp_comm_failure == 1)
		{
			wifi_status = wifi_disconnected;
			ethernet_status = ethernet_disconnected;
			cms_status = cms_disconnected;
			gsm_status = gsm_disconnected;
		}
			*(Request+0) = 0x5A;
			*(Request+1) = 0x10;
			*(Request+2) = 0x10;
			*(Request+3) = 0x00;
			*(Request+4) = 0x00;
			*(Request+5) = 0x0A;
			*(Request+6) = *(Request+5) * 2;
			*(Request+7) = 0x00;																//0x1000 - high byte (network details)
			*(Request+8) = wifi_status + ethernet_status + cms_status + gsm_status;				//0x1000 - low byte  (network details)
			*(Request+9) = 0x00;																//0x1000 - low byte  (network details)
			*(Request+10) = rfid_auth_flag;														//0x1000 - low byte  (network details)
			*(Request+11) = 0;																	//0x1000 - low byte  (network details)
			*(Request+12) = SECC_VERSION;																	//0x1000 - low byte  (network details)
			*(Request+13) = 0;																	//0x1003 - high byte (Software version)
			*(Request+14) = SECC_RELEASE;																	//0x1003 - low byte  (Software version)
			*(Request+15) = (uint8_t)(SECC_KW_MAXGUNS >> 8);																	//0x1004 - high byte (Software version)
			*(Request+16) = (uint8_t)(SECC_KW_MAXGUNS);																	//0x1004 - low byte  (Software version)
//			*(Request+13) = (uint8_t)(((uint16_t)param[12]) >> 8);																//0x1003 - high byte (Software version)
//			*(Request+14) = (uint8_t)(((uint16_t)param[12]));																	//0x1003 - low byte  (Software version)
//			*(Request+15) = (uint8_t)(((uint16_t)param[15]) >> 8);																	//0x1004 - high byte (Software version)
//			*(Request+16) = (uint8_t)(((uint16_t)param[15]));
			*(Request+17) = 0x00;																//0x1005 - high byte (GUN1 charging mode display)
			*(Request+18) = chargingMode+8;														//0x1005 - low byte  (GUN1 charging mode display)
			*(Request+19) = 0x00;																//0x1006 - high byte (GUN selected display)
			*(Request+20) = gunselection+5;														//0x1006 - low byte  (GUN selected display)
			*(Request+21) = 0x00;																//0x1007 - high byte (GUN2 charging mode display)
			*(Request+22) = chargingMode2+11;													//0x1007 - low byte  (GUN2 charging mode display)
			*(Request+23) = 0x00;																//0x100F - high byte (GUN1 status display)
			*(Request+24) = gunstatus_display;													//0x100F - low byte  (GUN1 status display)
			*(Request+25) = 0x00;																//0x1010 - high byte (GUN2 status display)
			*(Request+26) = gunstatus2_display;
			calculate_CRC(&(*(Request+27)), &(*(Request+0)), 27);
			*length = 29;
			break;
		case page1:
			if(evstatusdisplay.EVSoC > 100)
				evstatusdisplay.EVSoC = 0;
			if(evstatusdisplay_1.EVSoC_1 > 100)
				evstatusdisplay_1.EVSoC_1 = 0;
			*(Request+0) = 0x5A;
			*(Request+1) = 0x10;
			*(Request+2) = 0x10;
			*(Request+3) = 0x0F;
			*(Request+4) = 0x00;
			*(Request+5) = 0x12;
			*(Request+6) = *(Request+5) * 2;
			*(Request+7) = 0x00;																//0x100F - high byte (GUN1 status display)
			*(Request+8) = gunstatus_display;													//0x100F - low byte  (GUN1 status display)
			*(Request+9) = 0x00;																//0x1010 - high byte (GUN2 status display)
			*(Request+10) = gunstatus2_display;
			if(chargeinfo.StateMachineState >= 2 && chargeinfo.StateMachineState <= 6)
			{
			*(Request+11) = (uint8_t)((evsedcstatus.EVSEPresentVoltage + 1)>>8);
			*(Request+12) = (uint8_t)(evsedcstatus.EVSEPresentVoltage + 1);
			*(Request+13) = (uint8_t)((evsedcstatus.EVSEPresentCurrent + 1)>>8);
			*(Request+14) = (uint8_t)(evsedcstatus.EVSEPresentCurrent + 1);
			}
			else
			{
				*(Request+11) = 0x00;
				*(Request+12) = 0x00;
				*(Request+13) = 0x00;
				*(Request+14) = 0x00;
			}
			if(chargeinfo.StateMachineState == 6)
				temp = FLOAT2HEX(param[12] - initialEnergy);
			else
				temp = FLOAT2HEX(0.00);
			*(Request+15) = (uint8_t)(temp >> 24);
			*(Request+16) = (uint8_t)(temp >> 16);
			*(Request+17) = (uint8_t)(temp >> 8);
			*(Request+18) = (uint8_t)(temp);
			if(chargeinfo.StateMachineState >= 2 && chargeinfo.StateMachineState <= 6)
			{
			temp = FLOAT2HEX((evsedcstatus.EVSEPresentVoltage + 1) * (evsedcstatus.EVSEPresentCurrent + 1) / 1000);
			}
			else
			{
				temp = FLOAT2HEX(0);
			}
			*(Request+19) = (uint8_t)(temp >> 24);
			*(Request+20) = (uint8_t)(temp >> 16);
			*(Request+21) = (uint8_t)(temp >> 8);
			*(Request+22) = (uint8_t)(temp);
			if(chargeinfo_1.StateMachineState_1 >= 2 && chargeinfo_1.StateMachineState_1 <= 6)
			{
			*(Request+23) = (uint8_t)((evsedcstatus_1.EVSEPresentVoltage_1 + 1)>>8);
			*(Request+24) = (uint8_t)(evsedcstatus_1.EVSEPresentVoltage_1 + 1);
			*(Request+25) = (uint8_t)((evsedcstatus_1.EVSEPresentCurrent_1 + 1)>>8);
			*(Request+26) = (uint8_t)(evsedcstatus_1.EVSEPresentCurrent_1 + 1);
			}
			else
			{
				*(Request+23) = 0x00;
				*(Request+24) = 0x00;
				*(Request+25) = 0x00;
				*(Request+26) = 0x00;
			}
			if(chargeinfo_1.StateMachineState_1 == 6)
				temp = FLOAT2HEX(param[15] - initialEnergy2);
			else
				temp = FLOAT2HEX(0.00);
			*(Request+27) = (uint8_t)(temp >> 24);
			*(Request+28) = (uint8_t)(temp >> 16);
			*(Request+29) = (uint8_t)(temp >> 8);
			*(Request+30) = (uint8_t)(temp);
			if(chargeinfo_1.StateMachineState_1 >= 2 && chargeinfo_1.StateMachineState_1 <= 6)
			{
			temp = FLOAT2HEX((evsedcstatus_1.EVSEPresentVoltage_1 + 1) * (evsedcstatus_1.EVSEPresentCurrent_1 + 1) / 1000);
			}
			else
			{
				temp = FLOAT2HEX(0);
			}
			*(Request+31) = (uint8_t)(temp >> 24);
			*(Request+32) = (uint8_t)(temp >> 16);
			*(Request+33) = (uint8_t)(temp >> 8);
			*(Request+34) = (uint8_t)(temp);
			*(Request+35) = 0x00;
			if(chargeinfo.StateMachineState == 6 && gunstatus_display == 5 && gunstatus == 2)
				*(Request+36) = (uint8_t)evstatusdisplay.EVSoC + 1;
			else
				*(Request+36) = 0x00;
			*(Request+37) = 0x00;
			if(chargeinfo_1.StateMachineState_1 == 6 && gunstatus2_display == 5 && gunstatus2 == 2)
				*(Request+38) = (uint8_t)evstatusdisplay_1.EVSoC_1 + 1;
			else
				*(Request+38) = 0x00;
			*(Request+39) = (uint8_t)(evsedcmaxlimit.EVSEMaxCurrent >> 8);
			*(Request+40) = (uint8_t)(evsedcmaxlimit.EVSEMaxCurrent);
			*(Request+41) = (uint8_t)(kw_rating >> 8);
			*(Request+42) = (uint8_t)(kw_rating);
			calculate_CRC(&(*(Request+43)), &(*(Request+0)), 43);
			*length = 45;
			break;
		case page4:
			if(evstatusdisplay.EVSoC > 100)
				evstatusdisplay.EVSoC = 0;
			if(evdcchargetargets.EVTargetVoltage == 6553)
				evdcchargetargets.EVTargetVoltage = 0;
			if(evdcchargetargets.EVTargetCurrent == 3303)
				evdcchargetargets.EVTargetCurrent = 0;
			if(initialSOC != evstatusdisplay.EVSoC && chargeinfo.StateMachineState == 0x06 && !initialSOCdisplayflag)
			{
				initialSOC = evstatusdisplay.EVSoC;
				initialSOCdisplayflag = 1;
			}
			*(Request+0) = 0x5A;
			*(Request+1) = 0x10;
			*(Request+2) = 0x11;
			*(Request+3) = 0x01;
			*(Request+4) = 0x00;
			*(Request+5) = 0x13;
			*(Request+6) = *(Request+5) * 2;
			*(Request+7) = 0x00;
			*(Request+8) = 0x00;
			*(Request+9) = 0x00;
			if(chargeinfo.StateMachineState == 0x06)
				*(Request+10) = initialSOC;
			else
				*(Request+10) = 0x00;
			*(Request+11) = (uint8_t)(evdcchargetargets.EVTargetVoltage>>8);
			*(Request+12) = (uint8_t)(evdcchargetargets.EVTargetVoltage);
			*(Request+13) = (uint8_t)(evdcchargetargets.EVTargetCurrent>>8);
			*(Request+14) = (uint8_t)(evdcchargetargets.EVTargetCurrent);
			*(Request+15) = (uint8_t)(evsedcstatus.EVSEPresentVoltage>>8);
			*(Request+16) = (uint8_t)(evsedcstatus.EVSEPresentVoltage);
			*(Request+17) = (uint8_t)(evsedcstatus.EVSEPresentCurrent>>8);
			*(Request+18) = (uint8_t)(evsedcstatus.EVSEPresentCurrent);
			*(Request+19) = 0x00;
			if(chargeinfo.StateMachineState == 0x06)
				*(Request+20) = (uint8_t)evstatusdisplay.EVSoC;
			else
				*(Request+20) = 0x00;
			*(Request+21) = 0x00;
			*(Request+22) = mins;
			*(Request+23) = 0x00;
			*(Request+24) = hrs;
			if(chargeinfo.StateMachineState == 6)
				temp = FLOAT2HEX(param[12] - initialEnergy);
			else
				temp = FLOAT2HEX(0.00);
			*(Request+25) = (uint8_t)(temp >> 24);
			*(Request+26) = (uint8_t)(temp >> 16);
			*(Request+27) = (uint8_t)(temp >> 8);
			*(Request+28) = (uint8_t)(temp);
			temp = FLOAT2HEX(gun1temp[0]);
			*(Request+29) = (uint8_t)(temp >> 24);
			*(Request+30) = (uint8_t)(temp >> 16);
			*(Request+31) = (uint8_t)(temp >> 8);
			*(Request+32) = (uint8_t)(temp);
			temp = FLOAT2HEX(gun1temp[1]);
			*(Request+33) = (uint8_t)(temp >> 24);
			*(Request+34) = (uint8_t)(temp >> 16);
			*(Request+35) = (uint8_t)(temp >> 8);
			*(Request+36) = (uint8_t)(temp);
			*(Request+41) = (uint8_t)(rate>>8);
			*(Request+42) = (uint8_t)(rate);
			*(Request+43) = 0x00;																//0x100F - high byte (GUN1 status display)
			*(Request+44) = gunstatus_display;
			calculate_CRC(&(*(Request+45)), &(*(Request+0)), 45);
			*length = 47;
			break;
		case page5:
			if(evstatusdisplay_1.EVSoC_1 > 100)
				evstatusdisplay_1.EVSoC_1 = 0;
			if(evdcchargetargets_1.EVTargetVoltage_1 == 6553)
				evdcchargetargets_1.EVTargetVoltage_1 = 0;
			if(evdcchargetargets_1.EVTargetCurrent_1 == 3303)
				evdcchargetargets_1.EVTargetCurrent_1 = 0;
			*(Request+0) = 0x5A;
			*(Request+1) = 0x10;
			*(Request+2) = 0x12;
			*(Request+3) = 0x01;
			*(Request+4) = 0x00;
			*(Request+5) = 0x13;
			*(Request+6) = *(Request+5) * 2;
			*(Request+7) = 0x00;
			*(Request+8) = 0x00;
			*(Request+9) = 0x00;
			*(Request+10) = initialSOC2;
			*(Request+11) = (uint8_t)(evdcchargetargets_1.EVTargetVoltage_1>>8);
			*(Request+12) = (uint8_t)(evdcchargetargets_1.EVTargetVoltage_1);
			*(Request+13) = (uint8_t)(evdcchargetargets_1.EVTargetCurrent_1>>8);
			*(Request+14) = (uint8_t)(evdcchargetargets_1.EVTargetCurrent_1);
			*(Request+15) = (uint8_t)(evsedcstatus_1.EVSEPresentVoltage_1>>8);
			*(Request+16) = (uint8_t)(evsedcstatus_1.EVSEPresentVoltage_1);
			*(Request+17) = (uint8_t)(evsedcstatus_1.EVSEPresentCurrent_1>>8);
			*(Request+18) = (uint8_t)(evsedcstatus_1.EVSEPresentCurrent_1);
			*(Request+19) = 0x00;
			*(Request+20) = (uint8_t)evstatusdisplay_1.EVSoC_1;
			*(Request+21) = 0x00;
			*(Request+22) = mins2;
			*(Request+23) = 0x00;
			*(Request+24) = hrs2;
			if(chargeinfo_1.StateMachineState_1 == 6)
				temp = FLOAT2HEX(param[15] - initialEnergy2);
			else
				temp = FLOAT2HEX(0.00);
			*(Request+25) = (uint8_t)(temp >> 24);
			*(Request+26) = (uint8_t)(temp >> 16);
			*(Request+27) = (uint8_t)(temp >> 8);
			*(Request+28) = (uint8_t)(temp);
			temp = FLOAT2HEX(gun2temp[0]);
			*(Request+29) = (uint8_t)(temp >> 24);
			*(Request+30) = (uint8_t)(temp >> 16);
			*(Request+31) = (uint8_t)(temp >> 8);
			*(Request+32) = (uint8_t)(temp);
			temp = FLOAT2HEX(gun2temp[1]);
			*(Request+33) = (uint8_t)(temp >> 24);
			*(Request+34) = (uint8_t)(temp >> 16);
			*(Request+35) = (uint8_t)(temp >> 8);
			*(Request+36) = (uint8_t)(temp);
			*(Request+41) = (uint8_t)(rate>>8);
			*(Request+42) = (uint8_t)(rate);
			*(Request+43) = 0x00;																//0x100F - high byte (GUN1 status display)
			*(Request+44) = gunstatus2_display;
			calculate_CRC(&(*(Request+45)), &(*(Request+0)), 45);
			*length = 47;
			break;
		case page6:
			if(AC_meter_make == 0x00 || AC_meter_make == 0x01)
			{
				*(Request+0) = 0x5A;
				*(Request+1) = 0x10;
				*(Request+2) = 0x50;
				*(Request+3) = 0x00;
				*(Request+4) = 0x00;
				*(Request+5) = 0x18;
				*(Request+6) = *(Request+5) * 2;
				for(int i=0; i<4; i++)
				{
					temp = FLOAT2HEX(param[i]);
					*(Request + 7 + 4*i) = (uint8_t)(temp >> 24);
					*(Request + 8 + 4*i) = (uint8_t)(temp >> 16);
					*(Request + 9 + 4*i) = (uint8_t)(temp >> 8);
					*(Request + 10 + 4*i) = (uint8_t)(temp);
				}
				for(int i=0; i<4; i++)
				{
					temp = FLOAT2HEX(param[i+4]);
					*(Request + 23 + 4*i) = (uint8_t)(temp >> 24);
					*(Request + 24 + 4*i) = (uint8_t)(temp >> 16);
					*(Request + 25 + 4*i) = (uint8_t)(temp >> 8);
					*(Request + 26 + 4*i) = (uint8_t)(temp);
				}
				temp = FLOAT2HEX(param[8]);
				*(Request + 39) = (uint8_t)(temp >> 24);
				*(Request + 40) = (uint8_t)(temp >> 16);
				*(Request + 41) = (uint8_t)(temp >> 8);
				*(Request + 42) = (uint8_t)(temp);
				temp = FLOAT2HEX(param[17]);
				*(Request + 43) = (uint8_t)(temp >> 24);
				*(Request + 44) = (uint8_t)(temp >> 16);
				*(Request + 45) = (uint8_t)(temp >> 8);
				*(Request + 46) = (uint8_t)(temp);
				temp = FLOAT2HEX(param[10]);
				*(Request + 47) = (uint8_t)(temp >> 24);
				*(Request + 48) = (uint8_t)(temp >> 16);
				*(Request + 49) = (uint8_t)(temp >> 8);
				*(Request + 50) = (uint8_t)(temp);
				temp = FLOAT2HEX(param[9]);
				*(Request + 51) = (uint8_t)(temp >> 24);
				*(Request + 52) = (uint8_t)(temp >> 16);
				*(Request + 53) = (uint8_t)(temp >> 8);
				*(Request + 54) = (uint8_t)(temp);
				calculate_CRC(&(*(Request+55)), &(*(Request+0)), 55);
				*length = 57;
			}
			else if(AC_meter_make == 0x02)
			{
				*(Request+0) = 0x5A;
				*(Request+1) = 0x10;
				*(Request+2) = 0x50;
				*(Request+3) = 0x00;
				*(Request+4) = 0x00;
				*(Request+5) = 0x1b;
				*(Request+6) = *(Request+5) * 2;
				for(int i=0; i<9; i++)
				{
					temp = FLOAT2HEX(param[i]);
					*(Request + 7 + 4*i) = (uint8_t)(temp >> 24);
					*(Request + 8 + 4*i) = (uint8_t)(temp >> 16);
					*(Request + 9 + 4*i) = (uint8_t)(temp >> 8);
					*(Request + 10 + 4*i) = (uint8_t)(temp);
				}
				for(int i=0; i<9; i++)
				{
					*(Request + 43 + 2*i) = (uint8_t)(RBMS[i] >> 8);
					*(Request + 44 + 2*i) = (uint8_t)(RBMS[i] >> 0);
				}
				calculate_CRC(&(*(Request+61)), &(*(Request+0)), 61);
				*length = 63;
			}
			break;
		case page7:
			*(Request+0) = 0x5A;
			*(Request+1) = 0x10;
			*(Request+2) = 0x51;
			*(Request+3) = 0x00;
			*(Request+4) = 0x00;
			*(Request+5) = 0x12;
			*(Request+6) = *(Request+5) * 2;
			temp = FLOAT2HEX((float)evsedcstatus.EVSEPresentVoltage);
			*(Request+7) = (uint8_t)(temp >> 24);
			*(Request+8) = (uint8_t)(temp >> 16);
			*(Request+9) = (uint8_t)(temp >> 8);
			*(Request+10) = (uint8_t)(temp);
			temp = FLOAT2HEX((float)evsedcstatus.EVSEPresentCurrent);
			*(Request+11) = (uint8_t)(temp >> 24);
			*(Request+12) = (uint8_t)(temp >> 16);
			*(Request+13) = (uint8_t)(temp >> 8);
			*(Request+14) = (uint8_t)(temp);
			temp = FLOAT2HEX(param[14]);
			*(Request+15) = (uint8_t)(temp >> 24);
			*(Request+16) = (uint8_t)(temp >> 16);
			*(Request+17) = (uint8_t)(temp >> 8);
			*(Request+18) = (uint8_t)(temp);
			temp = FLOAT2HEX(param[12]);
			*(Request+19) = (uint8_t)(temp >> 24);
			*(Request+20) = (uint8_t)(temp >> 16);
			*(Request+21) = (uint8_t)(temp >> 8);
			*(Request+22) = (uint8_t)(temp);
			temp = FLOAT2HEX((float)evsedcmaxlimit.EVSEMaxVoltage);
			*(Request+27) = (uint8_t)(temp >> 24);
			*(Request+28) = (uint8_t)(temp >> 16);
			*(Request+29) = (uint8_t)(temp >> 8);
			*(Request+30) = (uint8_t)(temp);
			temp = FLOAT2HEX((float)evsedcmaxlimit.EVSEMaxCurrent);
			*(Request+35) = (uint8_t)(temp >> 24);
			*(Request+36) = (uint8_t)(temp >> 16);
			*(Request+37) = (uint8_t)(temp >> 8);
			*(Request+38) = (uint8_t)(temp);
			calculate_CRC(&(*(Request+43)), &(*(Request+0)), 43);
			*length = 45;
			break;
		case page8:
			*(Request+0) = 0x5A;
			*(Request+1) = 0x10;
			*(Request+2) = 0x52;
			*(Request+3) = 0x00;
			*(Request+4) = 0x00;
			*(Request+5) = 0x12;
			*(Request+6) = *(Request+5) * 2;
			temp = FLOAT2HEX((float)evsedcstatus_1.EVSEPresentVoltage_1);
			*(Request+7) = (uint8_t)(temp >> 24);
			*(Request+8) = (uint8_t)(temp >> 16);
			*(Request+9) = (uint8_t)(temp >> 8);
			*(Request+10) = (uint8_t)(temp);
			temp = FLOAT2HEX((float)evsedcstatus_1.EVSEPresentCurrent_1);
			*(Request+11) = (uint8_t)(temp >> 24);
			*(Request+12) = (uint8_t)(temp >> 16);
			*(Request+13) = (uint8_t)(temp >> 8);
			*(Request+14) = (uint8_t)(temp);
			temp = FLOAT2HEX(param[16]);
			*(Request+15) = (uint8_t)(temp >> 24);
			*(Request+16) = (uint8_t)(temp >> 16);
			*(Request+17) = (uint8_t)(temp >> 8);
			*(Request+18) = (uint8_t)(temp);
			temp = FLOAT2HEX(param[15]);
			*(Request+19) = (uint8_t)(temp >> 24);
			*(Request+20) = (uint8_t)(temp >> 16);
			*(Request+21) = (uint8_t)(temp >> 8);
			*(Request+22) = (uint8_t)(temp);
			temp = FLOAT2HEX((float)evsedcmaxlimit_1.EVSEMaxVoltage_1);
			*(Request+27) = (uint8_t)(temp >> 24);
			*(Request+28) = (uint8_t)(temp >> 16);
			*(Request+29) = (uint8_t)(temp >> 8);
			*(Request+30) = (uint8_t)(temp);
			temp = FLOAT2HEX((float)evsedcmaxlimit_1.EVSEMaxCurrent_1);
			*(Request+35) = (uint8_t)(temp >> 24);
			*(Request+36) = (uint8_t)(temp >> 16);
			*(Request+37) = (uint8_t)(temp >> 8);
			*(Request+38) = (uint8_t)(temp);
			calculate_CRC(&(*(Request+43)), &(*(Request+0)), 43);
			*length = 45;
			break;
		case page10:
			if(stop_time[0].year!=0 || stop_time[0].month!=0 || stop_time[0].day!=0 || stop_time[0].hour!=0 || stop_time[0].minute!=0 || stop_time[0].second!=0)
				temp = time_measure(1);
			else
				temp = 0;
//			temp = mins + hrs * 60;
			*(Request+0) = 0x5A;
			*(Request+1) = 0x10;
			*(Request+2) = 0x11;
			*(Request+3) = 0x50;
			*(Request+4) = 0x00;
			*(Request+5) = 0x14;
			*(Request+6) = *(Request+5) * 2;
			*(Request+7) = (uint8_t)(evmac[0]>>56);
			*(Request+8) = (uint8_t)(evmac[0]>>48);
			*(Request+9) = (uint8_t)(evmac[0]>>40);
			*(Request+10) = (uint8_t)(evmac[0]>>32);
			*(Request+11) = (uint8_t)(evmac[0]>>24);
			*(Request+12) = (uint8_t)(evmac[0]>>16);
			*(Request+13) = (uint8_t)(evmac[0]>>8);
			*(Request+14) = (uint8_t)(evmac[0]);
//			for(int i=0; i<*(Request+5) - 12; i++)
//			{
//				*(Request + 15 + 2*i) = 0;
//				*(Request + 16 + 2*i) = 0;
//			}
			*(Request+15) = start_time[0].day;
			*(Request+16) = start_time[0].month;
			*(Request+17) = (uint8_t)(start_time[0].year >> 8);
			*(Request+18) = (uint8_t)(start_time[0].year);
			*(Request+19) = start_time[0].hour;
			*(Request+20) = start_time[0].minute;
			*(Request+21) = start_time[0].second;
			*(Request+22) = 0;
			*(Request+23) = stop_time[0].day;
			*(Request+24) = stop_time[0].month;
			*(Request+25) = (uint8_t)(stop_time[0].year >> 8);
			*(Request+26) = (uint8_t)(stop_time[0].year);
			*(Request+27) = stop_time[0].hour;
			*(Request+28) = stop_time[0].minute;
			*(Request+29) = stop_time[0].second;
			*(Request+30) = 0;
			*(Request+31) = (uint8_t)(temp>>8);
			*(Request+32) = (uint8_t)(temp);
			*(Request+33) = 0;
			*(Request+34) = StartSOC;
			*(Request+35) = 0;
			*(Request+36) = EndSOC;
			temp = FLOAT2HEX(SessionEnergyConsumption);
			*(Request+37) = (uint8_t)(temp >> 24);
			*(Request+38) = (uint8_t)(temp >> 16);
			*(Request+39) = (uint8_t)(temp >> 8);
			*(Request+40) = (uint8_t)(temp);
			*(Request+41) = 0;
			*(Request+42) = session_end_reason[0];
			temp = FLOAT2HEX(SessionEnergyConsumption * rate);							//GUN1 Display amount(rs) = units consumed in the session(kWh) * rate(rs/kWh)
			*(Request+43) = (uint8_t)(temp >> 24);
			*(Request+44) = (uint8_t)(temp >> 16);
			*(Request+45) = (uint8_t)(temp >> 8);
			*(Request+46) = (uint8_t)(temp);
			calculate_CRC(&(*(Request+47)), &(*(Request+0)), 47);
			*length = 49;
			break;
		case page11:
			if(stop_time[1].year!=0 || stop_time[1].month!=0 || stop_time[1].day!=0 || stop_time[1].hour!=0 || stop_time[1].minute!=0 || stop_time[1].second!=0)
				temp = time_measure(2);
			else
				temp = 0;
//			temp = mins2 + hrs2 * 60;
			*(Request+0) = 0x5A;
			*(Request+1) = 0x10;
			*(Request+2) = 0x12;
			*(Request+3) = 0x50;
			*(Request+4) = 0x00;
			*(Request+5) = 0x14;
			*(Request+6) = *(Request+5) * 2;
			*(Request+7) = (uint8_t)(evmac[1]>>56);
			*(Request+8) = (uint8_t)(evmac[1]>>48);
			*(Request+9) = (uint8_t)(evmac[1]>>40);
			*(Request+10) = (uint8_t)(evmac[1]>>32);
			*(Request+11) = (uint8_t)(evmac[1]>>24);
			*(Request+12) = (uint8_t)(evmac[1]>>16);
			*(Request+13) = (uint8_t)(evmac[1]>>8);
			*(Request+14) = (uint8_t)(evmac[1]);
//			for(int i=0; i<*(Request+5) - 12; i++)
//			{
//				*(Request + 15 + 2*i) = 0;
//				*(Request + 16 + 2*i) = 0;
//			}
			*(Request+15) = start_time[1].day;
			*(Request+16) = start_time[1].month;
			*(Request+17) = (uint8_t)(start_time[1].year >> 8);
			*(Request+18) = (uint8_t)(start_time[1].year);
			*(Request+19) = start_time[1].hour;
			*(Request+20) = start_time[1].minute;
			*(Request+21) = start_time[1].second;
			*(Request+22) = 0;
			*(Request+23) = stop_time[1].day;
			*(Request+24) = stop_time[1].month;
			*(Request+25) = (uint8_t)(stop_time[1].year >> 8);
			*(Request+26) = (uint8_t)(stop_time[1].year);
			*(Request+27) = stop_time[1].hour;
			*(Request+28) = stop_time[1].minute;
			*(Request+29) = stop_time[1].second;
			*(Request+30) = 0;
			*(Request+31) = (uint8_t)(temp>>8);
			*(Request+32) = (uint8_t)(temp);
			*(Request+33) = 0;
			*(Request+34) = StartSOC2;
			*(Request+35) = 0;
			*(Request+36) = EndSOC2;
			temp = FLOAT2HEX(SessionEnergyConsumption2);
			*(Request+37) = (uint8_t)(temp >> 24);
			*(Request+38) = (uint8_t)(temp >> 16);
			*(Request+39) = (uint8_t)(temp >> 8);
			*(Request+40) = (uint8_t)(temp);
			*(Request+41) = 0;
			*(Request+42) = session_end_reason[1];
			temp = FLOAT2HEX(SessionEnergyConsumption2 * rate);								//GUN2 Display amount(rs) = units consumed in the session(kWh) * rate(rs/kWh)
			*(Request+43) = (uint8_t)(temp >> 24);
			*(Request+44) = (uint8_t)(temp >> 16);
			*(Request+45) = (uint8_t)(temp >> 8);
			*(Request+46) = (uint8_t)(temp);
			calculate_CRC(&(*(Request+47)), &(*(Request+0)), 47);
			*length = 49;
			break;
		case page30:
			*(Request+0) = 0x5A;
			*(Request+1) = 0x10;
			*(Request+2) = 0x11;
			*(Request+3) = 0x70;
			*(Request+4) = 0x00;
			*(Request+5) = 0x03;
			*(Request+6) = *(Request+5) * 2;
			*(Request+7) = (uint8_t)(rate>>8);
			*(Request+8) = (uint8_t)(rate);
			*(Request+9) = (uint8_t)(amount_gun[0]>>8);
			*(Request+10) = (uint8_t)(amount_gun[0]);
			*(Request+11) = (uint8_t)(unit_gun[0]>>8);
			*(Request+12) = (uint8_t)(unit_gun[0]);
			calculate_CRC(&(*(Request+13)), &(*(Request+0)), 13);
			*length = 15;
			break;
		case page31:
			*(Request+0) = 0x5A;
			*(Request+1) = 0x10;
			*(Request+2) = 0x12;
			*(Request+3) = 0x70;
			*(Request+4) = 0x00;
			*(Request+5) = 0x03;
			*(Request+6) = *(Request+5) * 2;
			*(Request+7) = (uint8_t)(rate>>8);
			*(Request+8) = (uint8_t)(rate);
			*(Request+9) = (uint8_t)(amount_gun[1]>>8);
			*(Request+10) = (uint8_t)(amount_gun[1]);
			*(Request+11) = (uint8_t)(unit_gun[1]>>8);
			*(Request+12) = (uint8_t)(unit_gun[1]);
			calculate_CRC(&(*(Request+13)), &(*(Request+0)), 13);
			*length = 15;
			break;
		case page32:
			*(Request+0) = 0x5A;
			*(Request+1) = 0x10;
			*(Request+2) = 0x11;
			*(Request+3) = 0x73;
			*(Request+4) = 0x00;
			*(Request+5) = 0x03;
			*(Request+6) = *(Request+5) * 2;
			*(Request+7) = (uint8_t)(rate>>8);
			*(Request+8) = (uint8_t)(rate);
			*(Request+9) = (uint8_t)(unit_gun[0]>>8);
			*(Request+10) = (uint8_t)(unit_gun[0]);
			*(Request+11) = (uint8_t)(amount_gun[0]>>8);
			*(Request+12) = (uint8_t)(amount_gun[0]);
			calculate_CRC(&(*(Request+13)), &(*(Request+0)), 13);
			*length = 15;
			break;
		case page33:
			*(Request+0) = 0x5A;
			*(Request+1) = 0x10;
			*(Request+2) = 0x12;
			*(Request+3) = 0x73;
			*(Request+4) = 0x00;
			*(Request+5) = 0x03;
			*(Request+6) = *(Request+5) * 2;
			*(Request+7) = (uint8_t)(rate>>8);
			*(Request+8) = (uint8_t)(rate);
			*(Request+9) = (uint8_t)(unit_gun[1]>>8);
			*(Request+10) = (uint8_t)(unit_gun[1]);
			*(Request+11) = (uint8_t)(amount_gun[1]>>8);
			*(Request+12) = (uint8_t)(amount_gun[1]);
			calculate_CRC(&(*(Request+13)), &(*(Request+0)), 13);
			*length = 15;
			break;
		case page35:
			if(!qrcodedisplayflag)
			{
				*(Request+0) = 0x5A;
				*(Request+1) = 0x10;
				*(Request+2) = 0x17;
				*(Request+3) = 0x00;
				*(Request+4) = 0x00;
				*(Request+5) = 0x06;
				*(Request+6) = *(Request+5) * 2;
				*(Request+7) = QRCodeArray[0][0];
				*(Request+8) = QRCodeArray[0][1];
				*(Request+9) = QRCodeArray[0][2];
				*(Request+10) = QRCodeArray[0][3];
				*(Request+11) = QRCodeArray[0][4];
				*(Request+12) = QRCodeArray[0][5];
				*(Request+13) = QRCodeArray[0][6];
				*(Request+14) = QRCodeArray[0][7];
				*(Request+15) = QRCodeArray[0][8];
				*(Request+16) = QRCodeArray[0][9];
				*(Request+17) = QRCodeArray[0][10];
				*(Request+18) = QRCodeArray[0][11];
				calculate_CRC(&(*(Request+19)), &(*(Request+0)), 19);
				qrcodedisplayflag = 1;
			}
			else
			{
				*(Request+0) = 0x5A;
				*(Request+1) = 0x10;
				*(Request+2) = 0x18;
				*(Request+3) = 0x00;
				*(Request+4) = 0x00;
				*(Request+5) = 0x06;
				*(Request+6) = *(Request+5) * 2;
				*(Request+7) = QRCodeArray[1][0];
				*(Request+8) = QRCodeArray[1][1];
				*(Request+9) = QRCodeArray[1][2];
				*(Request+10) = QRCodeArray[1][3];
				*(Request+11) = QRCodeArray[1][4];
				*(Request+12) = QRCodeArray[1][5];
				*(Request+13) = QRCodeArray[1][6];
				*(Request+14) = QRCodeArray[1][7];
				*(Request+15) = QRCodeArray[1][8];
				*(Request+16) = QRCodeArray[1][9];
				*(Request+17) = QRCodeArray[1][10];
				*(Request+18) = QRCodeArray[1][11];
				calculate_CRC(&(*(Request+19)), &(*(Request+0)), 19);
				qrcodedisplayflag = 0;
			}
			*length = 21;
			break;
		case 70:
			*(Request+0) = 0x5A;
			*(Request+1) = 0x10;
			*(Request+2) = 0x11;
			*(Request+3) = 0x70;
			*(Request+4) = 0x00;
			*(Request+5) = 0x03;
			*(Request+6) = *(Request+5) * 2;
			*(Request+7) = (uint8_t)(rate>>8);
			*(Request+8) = (uint8_t)(rate);
			*(Request+9) = (uint8_t)(amount_gun[0]>>8);
			*(Request+10) = (uint8_t)(amount_gun[0]);
			*(Request+11) = (uint8_t)(unit_gun[0]>>8);
			*(Request+12) = (uint8_t)(unit_gun[0]);
			calculate_CRC(&(*(Request+13)), &(*(Request+0)), 13);
			*length = 15;
			break;
		case 71:
			*(Request+0) = 0x5A;
			*(Request+1) = 0x10;
			*(Request+2) = 0x11;
			*(Request+3) = 0x70;
			*(Request+4) = 0x00;
			*(Request+5) = 0x03;
			*(Request+6) = *(Request+5) * 2;
			*(Request+7) = (uint8_t)(rate>>8);
			*(Request+8) = (uint8_t)(rate);
			*(Request+9) = (uint8_t)(amount_gun[0]>>8);
			*(Request+10) = (uint8_t)(amount_gun[0]);
			*(Request+11) = (uint8_t)(unit_gun[0]>>8);
			*(Request+12) = (uint8_t)(unit_gun[0]);
			calculate_CRC(&(*(Request+13)), &(*(Request+0)), 13);
			*length = 15;
			break;
		case 72:
			*(Request+0) = 0x5A;
			*(Request+1) = 0x10;
			*(Request+2) = 0x12;
			*(Request+3) = 0x70;
			*(Request+4) = 0x00;
			*(Request+5) = 0x03;
			*(Request+6) = *(Request+5) * 2;
			*(Request+7) = (uint8_t)(rate>>8);
			*(Request+8) = (uint8_t)(rate);
			*(Request+9) = (uint8_t)(amount_gun[1]>>8);
			*(Request+10) = (uint8_t)(amount_gun[1]);
			*(Request+11) = (uint8_t)(unit_gun[1]>>8);
			*(Request+12) = (uint8_t)(unit_gun[1]);
			calculate_CRC(&(*(Request+13)), &(*(Request+0)), 13);
			*length = 15;
			break;
		case 73:
			*(Request+0) = 0x5A;
			*(Request+1) = 0x10;
			*(Request+2) = 0x12;
			*(Request+3) = 0x70;
			*(Request+4) = 0x00;
			*(Request+5) = 0x03;
			*(Request+6) = *(Request+5) * 2;
			*(Request+7) = (uint8_t)(rate>>8);
			*(Request+8) = (uint8_t)(rate);
			*(Request+9) = (uint8_t)(amount_gun[1]>>8);
			*(Request+10) = (uint8_t)(amount_gun[1]);
			*(Request+11) = (uint8_t)(unit_gun[1]>>8);
			*(Request+12) = (uint8_t)(unit_gun[1]);
			calculate_CRC(&(*(Request+13)), &(*(Request+0)), 13);
			*length = 15;
			break;
		case 74:
			*(Request+0) = 0x5A;
			*(Request+1) = 0x10;
			*(Request+2) = 0x11;
			*(Request+3) = 0x73;
			*(Request+4) = 0x00;
			*(Request+5) = 0x03;
			*(Request+6) = *(Request+5) * 2;
			*(Request+7) = (uint8_t)(rate>>8);
			*(Request+8) = (uint8_t)(rate);
			*(Request+9) = (uint8_t)(unit_gun[0]>>8);
			*(Request+10) = (uint8_t)(unit_gun[0]);
			*(Request+11) = (uint8_t)(amount_gun[0]>>8);
			*(Request+12) = (uint8_t)(amount_gun[0]);
			calculate_CRC(&(*(Request+13)), &(*(Request+0)), 13);
			*length = 15;
			break;
		case 75:
			*(Request+0) = 0x5A;
			*(Request+1) = 0x10;
			*(Request+2) = 0x11;
			*(Request+3) = 0x73;
			*(Request+4) = 0x00;
			*(Request+5) = 0x03;
			*(Request+6) = *(Request+5) * 2;
			*(Request+7) = (uint8_t)(rate>>8);
			*(Request+8) = (uint8_t)(rate);
			*(Request+9) = (uint8_t)(unit_gun[0]>>8);
			*(Request+10) = (uint8_t)(unit_gun[0]);
			*(Request+11) = (uint8_t)(amount_gun[0]>>8);
			*(Request+12) = (uint8_t)(amount_gun[0]);
			calculate_CRC(&(*(Request+13)), &(*(Request+0)), 13);
			*length = 15;
			break;
		case 76:
			*(Request+0) = 0x5A;
			*(Request+1) = 0x10;
			*(Request+2) = 0x12;
			*(Request+3) = 0x73;
			*(Request+4) = 0x00;
			*(Request+5) = 0x03;
			*(Request+6) = *(Request+5) * 2;
			*(Request+7) = (uint8_t)(rate>>8);
			*(Request+8) = (uint8_t)(rate);
			*(Request+9) = (uint8_t)(unit_gun[1]>>8);
			*(Request+10) = (uint8_t)(unit_gun[1]);
			*(Request+11) = (uint8_t)(amount_gun[1]>>8);
			*(Request+12) = (uint8_t)(amount_gun[1]);
			calculate_CRC(&(*(Request+13)), &(*(Request+0)), 13);
			*length = 15;
			break;
		case 77:
			*(Request+0) = 0x5A;
			*(Request+1) = 0x10;
			*(Request+2) = 0x12;
			*(Request+3) = 0x73;
			*(Request+4) = 0x00;
			*(Request+5) = 0x03;
			*(Request+6) = *(Request+5) * 2;
			*(Request+7) = (uint8_t)(rate>>8);
			*(Request+8) = (uint8_t)(rate);
			*(Request+9) = (uint8_t)(unit_gun[1]>>8);
			*(Request+10) = (uint8_t)(unit_gun[1]);
			*(Request+11) = (uint8_t)(amount_gun[1]>>8);
			*(Request+12) = (uint8_t)(amount_gun[1]);
			calculate_CRC(&(*(Request+13)), &(*(Request+0)), 13);
			*length = 15;
			break;
		default:
			break;
	}
}

void hmifunc()
{
	static uint8_t Request[185] = {0x00};
	static uint8_t length = 0;
	if(!tx4OnGoing)
	{
		tx4OnGoing = true;
		hmi_parameter_send_receive(&Request[0], &length);
		/* SlaveID = modbusRequest[0] 												=> 1 byte
		 * FunctionCode = modbusRequest[1] 											=> 1 byte
		 * starting register address = modbusRequest[2] * 256 + modbusRequest[3]	=> 2 bytes
		 * quantity of registers = modbusRequest[4] * 256 + modbusRequest[5]		=> 2 bytes
		 * request CRC low byte														=> 1 byte
		 * request CRC high byte													=> 1 byte
		 * Total modbusRequest array size = no. of bytes of SlaveID + no. of bytes of FunctionCode + no. of bytes of starting register address + no. of bytes of quantity of registers + no. of bytes of CRC
		 * = 1 + 1 + 2 + 2 + 1 + 1 = 8 bytes
		 * */
		LPUART4_txTransfer.data = &Request[0];
	    LPUART4_txTransfer.dataSize = length;
	    status_t write_status = LPUART_TransferSendNonBlocking(LPUART4_PERIPHERAL, &LPUART4_handle, &LPUART4_txTransfer);
	}
	if(tx4OnGoing && !tx4BufferFull)
	{
		if(!rx4OnGoing)
		{
			rx4OnGoing = true;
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
			LPUART4_rxTransfer.data = &LPUART4_rxBuffer[0];
			if(hmi_message_number==Setting_parameter)
				LPUART4_rxTransfer.dataSize = 2 * Request[5] + 5;
			else
				LPUART4_rxTransfer.dataSize = 8;
			status_t read_status = LPUART_TransferReceiveNonBlocking(LPUART4_PERIPHERAL, &LPUART4_handle, &LPUART4_rxTransfer, NULL);
			timeout_complete_flag[3] = 0;
			timeout_counter[3] = 0;
			timeout_flag[3] = 1;
		}
		if(timeout_complete_flag[3] == 1)
		{
//			poll_flag[1] = 0;
			timeout_complete_flag[3] = 0;
			timeout_counter[3] = 0;
			timeout_flag[3] = 0;
			delay6flag = false;
			delay25Completed = false;
			tx4OnGoing = false;
			tx4BufferFull = true;
			rx4OnGoing = false;
			rx4BufferEmpty = true;
			switchhmimessage_comm_successful(0);
			module_plc_communication_flag = 1;
			last_CommSelection = CommSelection;
			WDOG_Refresh(WDOG1);
			firsttimeenter = 1;
			for(int i=0; i<57; i++)
				Request[i] = 0;
		}
//		if(!delay25Completed)
//			Delay(30000, &delay25Completed);
//		else
//		{
//			delay6flag = false;
//			delay25Completed = false;
//			tx4OnGoing = false;
//			tx4BufferFull = true;
//			rx4OnGoing = false;
//			rx4BufferEmpty = true;
//			switchhmimessage_comm_successful(0);
//			module_plc_communication_flag = 1;
//			last_CommSelection = CommSelection;
//			WDOG_Refresh(WDOG1);
//			firsttimeenter = 1;
//			for(int i=0; i<57; i++)
//				Request[i] = 0;
//		}
		if(rx4OnGoing && !rx4BufferEmpty)
		{
//			poll_flag[1] = 0;
			timeout_complete_flag[3] = 0;
			timeout_counter[3] = 0;
			timeout_flag[3] = 0;
			delay6flag = false;
			delayflag = false;
			delay25Completed = false;
			tx4OnGoing = false;
			tx4BufferFull = true;
			rx4OnGoing = false;
			rx4BufferEmpty = true;
			int i;
			for(i=0; i<10; i++)
			{
				if(LPUART4_rxBuffer[i] == Request[0] && LPUART4_rxBuffer[i+1] == Request[1] && LPUART4_rxBuffer[i+1] == 0x03 && LPUART4_rxBuffer[i+2] == 2 * Request[5])
				{
					if(hmi_message_number == Setting_parameter)
					{
//						static uint8_t lastpageno = page1;
						pageno = LPUART4_rxBuffer[i+4];
						if(pageno == page4 && pluggedIN && pluggedIN2)
							gunselection = 1;
						else if(pageno == page5 && pluggedIN && pluggedIN2)
							gunselection = 2;
						else if(pageno != page4 && pageno != page5 && pluggedIN && pluggedIN2)
							gunselection = 0;
//						else if((pageno == 70 || pageno == 71) && pageno != lastpageno && chargeinfo.StateMachineState < 6)
//						{
//							amount_gun[0] = LPUART4_rxBuffer[i+5]*256 + LPUART4_rxBuffer[i+6];
//							if(rate != 0)
//								unit_gun[0] = (uint16_t)(amount_gun[0] / rate);
//							else
//								unit_gun[0] = 0;
//							chargingMode = 1;
//						}
//						else if((pageno == 72 || pageno == 73) && pageno != lastpageno && chargeinfo_1.StateMachineState_1 < 6)
//						{
//							amount_gun[1] = LPUART4_rxBuffer[i+7]*256 + LPUART4_rxBuffer[i+8];
//							if(rate != 0)
//								unit_gun[1] = (uint16_t)(amount_gun[1] / rate);
//							else
//								unit_gun[1] = 0;
//							chargingMode2 = 1;
//						}
//						else if((pageno == 74 || pageno == 75) && pageno != lastpageno && chargeinfo.StateMachineState < 6)
//						{
//							unit_gun[0] = LPUART4_rxBuffer[i+9]*256 + LPUART4_rxBuffer[i+10];
//							amount_gun[0] = unit_gun[0] * rate;
//							chargingMode = 2;
//						}
//						else if((pageno == 76 || pageno == 77) && pageno != lastpageno && chargeinfo_1.StateMachineState_1 < 6)
//						{
//							unit_gun[1] = LPUART4_rxBuffer[i+11]*256 + LPUART4_rxBuffer[i+12];
//							amount_gun[1] = unit_gun[1] * rate;
//							chargingMode2 = 2;
//						}
//						lastpageno = pageno;
					}
					break;
				}
				else if(LPUART4_rxBuffer[i] == Request[0] && LPUART4_rxBuffer[i+1] == Request[1] && LPUART4_rxBuffer[i+1] == 0x10 && LPUART4_rxBuffer[i+5] == Request[5])
				{
					if(hmi_message_number == page4 || hmi_message_number == page1)
					{
						if(overcurrentHMIdisplay[0] == 1)
							overcurrentHMIdisplay[0] = 0;
						if(overcurrentGUN1)
							overcurrentGUN1 = 0;
						if(plc1_vehicle_error && (chargeinfo.StateMachineState == 0 || chargeinfo.StateMachineState == 1) && evdisconnect_ocpp_updated[0] == 1 && session_end_reason[0] == 26)
						{
							plc1_vehicle_error = 0;
							evdisconnect_ocpp_updated[0] = 0;
//							gunstatus_display = 6;
						}
//						if(gunstatus_display >= 7 && (chargeinfo.StateMachineState >= 7 || charging_flag[0] == 1))
//						{
//							gunstatus_display = 6;
////							charging_flag[0] = 0;
//						}
					}
					if(hmi_message_number == page5 || hmi_message_number == page1)
					{
						if(overcurrentHMIdisplay[1] == 1)
							overcurrentHMIdisplay[1] = 0;
						if(overcurrentGUN2)
							overcurrentGUN2 = 0;
						if(plc2_vehicle_error && (chargeinfo_1.StateMachineState_1 == 0 || chargeinfo_1.StateMachineState_1 == 1) && evdisconnect_ocpp_updated[1] == 1 && session_end_reason[1] == 26)
						{
							plc2_vehicle_error = 0;
							evdisconnect_ocpp_updated[1] = 0;
//							gunstatus2_display = 6;
						}
//						if(gunstatus2_display >= 7 && (chargeinfo_1.StateMachineState_1 >= 7 || charging_flag[1] == 1))
//						{
//							gunstatus2_display = 6;
////							charging_flag[1] = 0;
//						}
					}
					if(hmi_message_number == Allpage)
					{
						static uint8_t allpage_counter = 0;
//						if(rfid_auth_flag != 0 && rfid_auth_flag != 4)
//							rfid_auth_flag = 0;
						if(gunstatus_display == 4)
							charging_initiated_flag[0] = 1;
						if(gunstatus2_display == 4)
							charging_initiated_flag[1] = 1;
						if(allpage_counter >= 1)
						{
							if(overcurrentHMIdisplay[0] == 1)
								overcurrentHMIdisplay[0] = 0;
							if(overcurrentGUN1)
								overcurrentGUN1 = 0;
							if(plc1_vehicle_error && (chargeinfo.StateMachineState == 0 || chargeinfo.StateMachineState == 1) && evdisconnect_ocpp_updated[0] == 1 && session_end_reason[0] == 26)
							{
								plc1_vehicle_error = 0;
								evdisconnect_ocpp_updated[0] = 0;
//								gunstatus_display = 6;
							}
//							if(gunstatus_display >= 7 && (chargeinfo.StateMachineState >= 7 || charging_flag[0] == 1))
//								gunstatus_display = 6;

							if(overcurrentHMIdisplay[1] == 1)
								overcurrentHMIdisplay[1] = 0;
							if(overcurrentGUN2)
								overcurrentGUN2 = 0;
							if(plc2_vehicle_error && (chargeinfo_1.StateMachineState_1 == 0 || chargeinfo_1.StateMachineState_1 == 1) && evdisconnect_ocpp_updated[1] == 1 && session_end_reason[1] == 26)
							{
								plc2_vehicle_error = 0;
								evdisconnect_ocpp_updated[1] = 0;
//								gunstatus2_display = 6;
							}
//							if(gunstatus2_display >= 7 && (chargeinfo_1.StateMachineState_1 >= 7 || charging_flag[1] == 1))
//								gunstatus2_display = 6;

							allpage_counter = 0;
						}
						if(plc2_vehicle_error || plc1_vehicle_error || gunstatus2_display >= 7 || gunstatus_display >= 7 || overcurrentHMIdisplay[0] || overcurrentHMIdisplay[1] || overcurrentGUN2 || overcurrentGUN1)
							allpage_counter++;
						else
							allpage_counter = 0;
					}
					break;
				}
			}
			if(i<10)
				switchhmimessage_comm_successful(1);
			else
				switchhmimessage_comm_successful(0);
			for(int i=0; i<57; i++)
				Request[i] = 0;
			reset_receive_buffer4();
			module_plc_communication_flag = 1;
			last_CommSelection = CommSelection;
			WDOG_Refresh(WDOG1);
			firsttimeenter = 1;
		}
	}
}

uint32_t time_measure(uint8_t gunno)
{
	uint8_t tempmins, tempmins2;
	if(gunno == 1)
	{
		if(stop_time[0].hour < start_time[0].hour)
			tempmins = (((stop_time[0].hour + 24) * 60) + stop_time[0].minute) - ((start_time[0].hour * 60) + start_time[0].minute);
		else
			tempmins = ((stop_time[0].hour * 60) + stop_time[0].minute) - ((start_time[0].hour * 60) + start_time[0].minute);
		return tempmins;
	}
	else if(gunno == 2)
	{
		if(stop_time[1].hour < start_time[1].hour)
			tempmins2 = (((stop_time[1].hour + 24) * 60) + stop_time[1].minute) - ((start_time[1].hour * 60) + start_time[1].minute);
		else
			tempmins2 = ((stop_time[1].hour * 60) + stop_time[1].minute) - ((start_time[1].hour * 60) + start_time[1].minute);
		return tempmins2;
	}
	else
		return 0;
}

#endif /* HMI_C_ */
