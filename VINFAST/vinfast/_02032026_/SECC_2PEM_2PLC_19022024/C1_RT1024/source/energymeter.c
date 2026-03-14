/*
 * energymeter.c
 *
 *  Created on: 02-Jun-2023
 *      Author: Administrator
 */

#include "modbus.h"
#include "delay.h"
#include "math.h"
#include "PLC.h"

bool RS485_bases_IMD_enabled=0;
bool IMD_flag=0, IMD_RS485_ENABLED = 0;
uint8_t IMD_message_selection=0;
uint8_t IO_Status[4];
uint16_t imd_dc_voltage_sensed[4] = {0};
uint32_t total_insulation_resistance[4] = {1000000, 1000000, 1000000, 1000000};
uint32_t positive_insulation_resistance[4] = {1000000, 1000000, 1000000, 1000000};
uint32_t negetive_insulation_resistance[4] = {1000000, 1000000, 1000000, 1000000};
bool IMDcomm = 0;
uint8_t IMDcommcounter=0;
uint8_t modbusRequest[8]={0};

void metercommfunc(uint8_t *meter_type);

#define LPUART_BASE LPUART3_PERIPHERAL
uint8_t acmetercommcounter = 0;
uint8_t dcmetercommcounter = 0;
uint8_t dc2metercommcounter = 0;

volatile bool rx3BufferEmpty            	= true;
volatile bool tx3BufferFull             	= true;
volatile bool tx3OnGoing                 	= false;
volatile bool rx3OnGoing                 	= false;

float UInt32_t2Float(uint8_t *data)
{
//	uint32_t temp;
//	if(meter_type == 0 && AC_meter_make == 0)
//		temp = (uint32_t)(*(data+0)) * 16777216 + (uint32_t)(*(data+1)) * 65536 + (uint32_t)(*(data+2)) * 256 + (uint32_t)(*(data+3));
//	else if(meter_type == 0 && AC_meter_make == 1)
//		temp = (uint32_t)(*(data+2)) * 16777216 + (uint32_t)(*(data+3)) * 65536 + (uint32_t)(*(data+0)) * 256 + (uint32_t)(*(data+1));
//	else if(meter_type == 1 && DC_meter_make[0] == 0)
//		temp = (uint32_t)(*(data+0)) * 16777216 + (uint32_t)(*(data+1)) * 65536 + (uint32_t)(*(data+2)) * 256 + (uint32_t)(*(data+3));
//	else if(meter_type == 1 && DC_meter_make[0] == 1)
//		temp = (uint32_t)(*(data+2)) * 16777216 + (uint32_t)(*(data+3)) * 65536 + (uint32_t)(*(data+0)) * 256 + (uint32_t)(*(data+1));
//	else if(meter_type == 2 && DC_meter_make[1] == 0)
//		temp = (uint32_t)(*(data+0)) * 16777216 + (uint32_t)(*(data+1)) * 65536 + (uint32_t)(*(data+2)) * 256 + (uint32_t)(*(data+3));
//	else if(meter_type == 2 && DC_meter_make[1] == 1)
//		temp = (uint32_t)(*(data+2)) * 16777216 + (uint32_t)(*(data+3)) * 65536 + (uint32_t)(*(data+0)) * 256 + (uint32_t)(*(data+1));
//	float *returnvalue = (float*)&temp;
//	return *returnvalue;

	uint32_t temp;
	if((meter_type == 0 && AC_meter_make == 0) || (meter_type == 1 && DC_meter_make == 0) || (meter_type == 2 && DC_meter_make == 0))
		temp = (uint32_t)(*(data+0)) * 16777216 + (uint32_t)(*(data+1)) * 65536 + (uint32_t)(*(data+2)) * 256 + (uint32_t)(*(data+3));
	else if((meter_type == 0 && AC_meter_make == 1) || (meter_type == 1 && DC_meter_make == 1) || (meter_type == 2 && DC_meter_make == 1))
		temp = (uint32_t)(*(data+2)) * 16777216 + (uint32_t)(*(data+3)) * 65536 + (uint32_t)(*(data+0)) * 256 + (uint32_t)(*(data+1));
	float *returnvalue = (float*)&temp;
	return *returnvalue;
}

void meter_callback_function(LPUART_Type *base, lpuart_handle_t *handle, status_t status, void *userData)
{
    if (kStatus_LPUART_TxIdle == status)
    {
        tx3BufferFull = false;
        meterTXflag = 1;
    }
    if (kStatus_LPUART_RxIdle == status)
    {
        rx3BufferEmpty = false;
        meterRXflag = 1;
    }
}

void metercommfunc(uint8_t *meter_type)
{
//	uint8_t modbusRequest[8]={0};
//	if(!IMD_flag)
//	{
	if(0 == *meter_type)							//AC Meter
	{
		if(AC_meter_make == 0)					//Selec make 		- 0x01040000004671f8
		{
			modbusRequest[0] = 0x01; modbusRequest[1] = 0x04; modbusRequest[2] = 0x00; modbusRequest[3] = 0x00;
			modbusRequest[4] = 0x00; modbusRequest[5] = 0x46; modbusRequest[6] = 0x71; modbusRequest[7] = 0xf8;
		}
		else if(AC_meter_make == 1)				//Elmeasure make 	- 0x0103006400500429
		{
			modbusRequest[0] = 0x01; modbusRequest[1] = 0x03; modbusRequest[2] = 0x00; modbusRequest[3] = 0x64;
			modbusRequest[4] = 0x00; modbusRequest[5] = 0x50; modbusRequest[6] = 0x04; modbusRequest[7] = 0x29;
		}
		else if(AC_meter_make == 2)				//setrans RBMS 	- 0x01031100002440ED
		{
			modbusRequest[0] = 0x01; modbusRequest[1] = 0x03; modbusRequest[2] = 0x11; modbusRequest[3] = 0x00;
			modbusRequest[4] = 0x00; modbusRequest[5] = 0x24; modbusRequest[6] = 0x40; modbusRequest[7] = 0xED;
		}
	}
	else if(1 == *meter_type)					//GUN1 DC Meter
	{
		if(DC_meter_make == 0)				//Rishabh make		- 0x02040004000a31ff
		{
			modbusRequest[0] = 0x02; modbusRequest[1] = 0x04; modbusRequest[2] = 0x00; modbusRequest[3] = 0x04;
			modbusRequest[4] = 0x00; modbusRequest[5] = 0x0a; modbusRequest[6] = 0x31; modbusRequest[7] = 0xff;
		}
		else if(DC_meter_make == 1)			//Elmeasure make	- 0x02031008000a40fc
		{
			modbusRequest[0] = 0x02; modbusRequest[1] = 0x03; modbusRequest[2] = 0x10; modbusRequest[3] = 0x08;
			modbusRequest[4] = 0x00; modbusRequest[5] = 0x0a; modbusRequest[6] = 0x40; modbusRequest[7] = 0xfc;
		}
	}
	else if(2 == *meter_type)					//GUN2 DC Meter
	{
		if(DC_meter_make == 0)				//Rishabh make		- 0x03040004000a302e
		{
			modbusRequest[0] = 0x03; modbusRequest[1] = 0x04; modbusRequest[2] = 0x00; modbusRequest[3] = 0x04;
			modbusRequest[4] = 0x00; modbusRequest[5] = 0x0a; modbusRequest[6] = 0x30; modbusRequest[7] = 0x2e;
		}
		else if(DC_meter_make == 1)			//Elmeasure make	- 0x03031008000a412d
		{
			modbusRequest[0] = 0x03; modbusRequest[1] = 0x03; modbusRequest[2] = 0x10; modbusRequest[3] = 0x08;
			modbusRequest[4] = 0x00; modbusRequest[5] = 0x0a; modbusRequest[6] = 0x41; modbusRequest[7] = 0x2d;
		}
	}
//	}
//	else
//	{
//		if(IMD_message_selection == 0)
//		{
//			modbusRequest[0] = 0x06; modbusRequest[1] = 0x06; modbusRequest[2] = 0x01; modbusRequest[3] = 0x02;
//			modbusRequest[4] = 0x00; modbusRequest[5] = 0x11; modbusRequest[6] = 0xe8; modbusRequest[7] = 0x4d;
//		}
//		else if(IMD_message_selection == 1)
//		{
//			modbusRequest[0] = 0x06; modbusRequest[1] = 0x03; modbusRequest[2] = 0x00; modbusRequest[3] = 0x10;
//			modbusRequest[4] = 0x00; modbusRequest[5] = 0x04; modbusRequest[6] = 0x44; modbusRequest[7] = 0x7b;
//		}
//		else
//		{
//			modbusRequest[0] = 0x06; modbusRequest[1] = 0x03; modbusRequest[2] = 0x00; modbusRequest[3] = 0x1b;
//			modbusRequest[4] = 0x00; modbusRequest[5] = 0x01; modbusRequest[6] = 0xF5; modbusRequest[7] = 0xBA;
//		}
//	}
	if(!tx3OnGoing)
	{
		tx3OnGoing = true;
		/* SlaveID = modbusRequest[0] 												=> 1 byte
		 * FunctionCode = modbusRequest[1] 											=> 1 byte
		 * starting register address = modbusRequest[2] * 256 + modbusRequest[3]	=> 2 bytes
		 * quantity of registers = modbusRequest[4] * 256 + modbusRequest[5]		=> 2 bytes
		 * request CRC low byte														=> 1 byte
		 * request CRC high byte													=> 1 byte
		 * Total modbusRequest array size = no. of bytes of SlaveID + no. of bytes of FunctionCode + no. of bytes of starting register address + no. of bytes of quantity of registers + no. of bytes of CRC
		 * = 1 + 1 + 2 + 2 + 1 + 1 = 8 bytes
		 * */
		LPUART3_txTransfer.data = &modbusRequest[0];
	    LPUART3_txTransfer.dataSize = sizeof(modbusRequest)/sizeof(modbusRequest[0]);
	    status_t write_status = LPUART_TransferSendNonBlocking(LPUART3_PERIPHERAL, &LPUART3_handle, &LPUART3_txTransfer);
	}
//	if(tx3BufferFull)
//	{
//		if(!delay31Completed)
//			Delay6(500000, &delay31Completed);
//		else
//		{
//			delay31Completed = false;
//			tx3OnGoing = false;
//			tx3BufferFull = true;
//			rx3OnGoing = false;
//			rx3BufferEmpty = true;
////			CommSelection = 0;
//			setCommSelection(0,3,1);
//			WDOG_Refresh(WDOG1);
//			meter = false;
//			if(!IMD_flag)
//			{
//			if(0 == *meter_type)
//			{
//				*meter_type = 1;
//
//				if(!acmetercommflag)
//				{
//					acmetercommcounter++;
////					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
////					display("AC_Counter\n\r", 12);
////					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
////					displaydecimaldata8bit(&acmetercommcounter, 1);
////					display("\n\r", 2);
////					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//				}
//				else if(acmetercommflag)
//					acmetercommcounter = 0;
//				if(acmetercommcounter > 10)
//				{
//					acmetercommfailure = 1;
//					acmetercommcounter = 0;
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//					display("AC meter comm Fail:2\n\r", 22);
//				}
//				acmetercommflag = 0;
//			}
//			else if(1 == *meter_type)
//			{
//				if(no_of_gun == 1)
//				{
//					*meter_type = 0;
//					if(RS485_bases_IMD_enabled == 1)
//						IMD_flag = 1;
////					espcomm = false;
////					metercomm = false;
////					hmicomm = true;
//				}
//				else if(no_of_gun == 2)
//					*meter_type = 2;
//
//				if(!dcmetercommflag)
//				{
//					dcmetercommcounter++;
//					if(GPIO_PinRead(GPIO2, 19) && chargeinfo.StateMachineState == 6)
//						startenergycounterflag[0] = 1;
//					if(!GPIO_PinRead(GPIO2, 19) && chargeinfo.StateMachineState > 6 && energy_calc_on_meterfault[0])
//					{
//						startenergycounterflag[0] = 0;
//						energy_calc_on_meterfault[0] = 0;
//						param[12] = param[12] + param[14] * (float)(energycounter[0] / (uint32_t)(3600 * 100000));
//					}
////					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
////					display("DC_Counter\n\r", 12);
////					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
////					displaydecimaldata8bit(&dcmetercommcounter, 1);
////					display("\n\r", 2);
////					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//				}
//				else if(dcmetercommflag)
//					dcmetercommcounter = 0;
//				if(dcmetercommcounter > 10)
//				{
//					dcmetercommfailure = 1;
//					dcmetercommcounter = 0;
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//					display("DC meter comm Fail:2\n\r", 22);
//				}
//				dcmetercommflag = 0;
//			}
//			else if(2 == *meter_type)
//			{
//				*meter_type = 0;
//				if(RS485_bases_IMD_enabled == 1)
//					IMD_flag = 1;
////				espcomm = false;
////				metercomm = false;
////				hmicomm = true;
//
//				if(!dc2metercommflag)
//				{
//					dc2metercommcounter++;
//					if(GPIO_PinRead(GPIO2, 21) && chargeinfo_1.StateMachineState_1 == 6)
//						startenergycounterflag[1] = 1;
//					if(!GPIO_PinRead(GPIO2, 21) && chargeinfo_1.StateMachineState_1 > 6 && energy_calc_on_meterfault[1])
//					{
//						startenergycounterflag[1] = 0;
//						energy_calc_on_meterfault[1] = 0;
//						param[15] = param[15] + param[16] * (float)(energycounter[1] / (uint32_t)(3600 * 100000));
//					}
////					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
////					display("DC2_Counter\n\r", 13);
////					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
////					displaydecimaldata8bit(&dc2metercommcounter, 1);
////					display("\n\r", 2);
////					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//				}
//				else if(dc2metercommflag)
//					dc2metercommcounter = 0;
//				if(dc2metercommcounter > 10)
//				{
//					dc2metercommfailure = 1;
//					dc2metercommcounter = 0;
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//					display("DC2 meter comm Fail:2\n\r", 22);
//				}
//				dc2metercommflag = 0;
//
//			}
//			}
//			else
//			{
//				if(IMD_message_selection == 0)
//				{
//					IMD_message_selection = 1;
//				}
//				else if(IMD_message_selection == 1)
//				{
//					IMD_message_selection = 2;
//				}
//				else if(IMD_message_selection == 2)
//				{
//					IMD_message_selection = 0;
//				}
//				if(IO_Status == 0x04 || IO_Status == 0x06 || IO_Status == 0x84 || IO_Status == 0x86)
//				{
//					IMD_message_selection = 1;
//				}
//				if(!IMDcomm)
//				{
//					IMDcommcounter++;
////					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
////					display("IMD_Counter\n\r", 13);
////					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
////					displaydecimaldata8bit(&IMDcommcounter, 1);
////					display("\n\r", 2);
////					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//				}
//				else if(IMDcomm)
//					IMDcommcounter = 0;
//				if(IMDcommcounter > 10)
//				{
////					IMDcommfailure = 1;
//					IMDcommcounter = 0;
//					RS485_bases_IMD_enabled = 0;
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//					display("IMD comm Fail\n\r", 15);
//				}
//				IMDcomm = 0;
//				IMD_flag = 0;
//			}
//			LPUART_TransferCreateHandle(LPUART3_PERIPHERAL, &LPUART3_handle, meter_callback_function, NULL);
//		}
//	}
	if(tx3OnGoing && !tx3BufferFull)
	{
		if(!rx3OnGoing)
		{
			rx3OnGoing = true;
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
			LPUART3_rxTransfer.data = &LPUART3_rxBuffer[0];
			LPUART3_rxTransfer.dataSize = 2 * modbusRequest[5] + 5;
			status_t read_status = LPUART_TransferReceiveNonBlocking(LPUART3_PERIPHERAL, &LPUART3_handle, &LPUART3_rxTransfer, NULL);
		}
		if(!delay25Completed)
			Delay(500000, &delay25Completed);
		else
		{
			delay6flag = false;
//			delay31Completed = false;
			delay25Completed = false;
			tx3OnGoing = false;
			tx3BufferFull = true;
			rx3OnGoing = false;
			rx3BufferEmpty = true;
			module_plc_communication_flag = 1;
			last_CommSelection = CommSelection;
//			CommSelection = 1;
//			CommSelection = 0;
//			setCommSelection(0,3,1);
			WDOG_Refresh(WDOG1);
			firsttimeenter = 1;
			if(teraterm_control_enabled == 0 && METER_COMM_ENABLED && meter_disable_flag == 1)
				meter = false;
//			if(!IMD_flag)
//			{
			if(0 == *meter_type)
			{
				*meter_type = 1;

				if(!acmetercommflag)
				{
					acmetercommcounter++;
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//					display("AC_Counter\n\r", 12);
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//					displaydecimaldata8bit(&acmetercommcounter, 1);
//					display("\n\r", 2);
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
				}
				else if(acmetercommflag)
					acmetercommcounter = 0;
				if(acmetercommcounter > 10)
				{
					acmetercommfailure = 1;
					acmetercommcounter = 0;
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
					display("AC meter comm Fail:2\n\r", 22);
				}
				acmetercommflag = 0;
			}
			else if(1 == *meter_type)
			{
				if(no_of_guns == 1)
				{
					*meter_type = 0;
//					if(RS485_bases_IMD_enabled == 1)
//						IMD_flag = 1;
//					espcomm = false;
//					metercomm = false;
//					hmicomm = true;
				}
				else if(no_of_guns == 2)
					*meter_type = 2;

				if(!dcmetercommflag)
				{
					dcmetercommcounter++;
					if(GPIO_PinRead(GPIO2, 19) && chargeinfo.StateMachineState == 6)
						startenergycounterflag[0] = 1;
					if(!GPIO_PinRead(GPIO2, 19) && chargeinfo.StateMachineState > 6 && energy_calc_on_meterfault[0])
					{
						startenergycounterflag[0] = 0;
						energy_calc_on_meterfault[0] = 0;
						param[12] = param[12] + param[14] * (float)(energycounter[0] / (uint32_t)(3600 * 100000));
						finalEnergy = param[12];
					}
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//					display("DC_Counter\n\r", 12);
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//					displaydecimaldata8bit(&dcmetercommcounter, 1);
//					display("\n\r", 2);
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
				}
				else if(dcmetercommflag)
					dcmetercommcounter = 0;
				if(dcmetercommcounter > 10)
				{
					dcmetercommfailure = 1;
					if(energy_calc_on_meterfault[0])
					{
						startenergycounterflag[0] = 0;
						energy_calc_on_meterfault[0] = 0;
						param[12] = param[12] + param[14] * (float)(energycounter[0] / (uint32_t)(3600 * 100000));
						finalEnergy = param[12];
					}
					dcmetercommcounter = 0;
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
					display("DC meter comm Fail:2\n\r", 22);
				}
				dcmetercommflag = 0;
			}
			else if(2 == *meter_type)
			{
				*meter_type = 0;
//				if(RS485_bases_IMD_enabled == 1)
//					IMD_flag = 1;
//				espcomm = false;
//				metercomm = false;
//				hmicomm = true;

				if(!dc2metercommflag)
				{
					dc2metercommcounter++;
					if(GPIO_PinRead(GPIO2, 21) && chargeinfo_1.StateMachineState_1 == 6)
						startenergycounterflag[1] = 1;
					if(!GPIO_PinRead(GPIO2, 21) && chargeinfo_1.StateMachineState_1 > 6 && energy_calc_on_meterfault[1])
					{
						startenergycounterflag[1] = 0;
						energy_calc_on_meterfault[1] = 0;
						param[15] = param[15] + param[16] * (float)(energycounter[1] / (uint32_t)(3600 * 100000));
						finalEnergy2 = param[15];
					}
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//					display("DC2_Counter\n\r", 13);
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//					displaydecimaldata8bit(&dc2metercommcounter, 1);
//					display("\n\r", 2);
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
				}
				else if(dc2metercommflag)
					dc2metercommcounter = 0;
				if(dc2metercommcounter > 10)
				{
					dc2metercommfailure = 1;
					if(energy_calc_on_meterfault[1])
					{
						startenergycounterflag[1] = 0;
						energy_calc_on_meterfault[1] = 0;
						param[15] = param[15] + param[16] * (float)(energycounter[1] / (uint32_t)(3600 * 100000));
						finalEnergy2 = param[15];
					}
					dc2metercommcounter = 0;
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
					display("DC2 meter comm Fail:2\n\r", 22);
				}
				dc2metercommflag = 0;

			}
//			}
//			else
//			{
//				if(IMD_message_selection == 0)
//				{
//					IMD_message_selection = 1;
//				}
//				else if(IMD_message_selection == 1)
//				{
//					IMD_message_selection = 2;
//				}
//				else if(IMD_message_selection == 2)
//				{
//					IMD_message_selection = 0;
//				}
//				if(IO_Status == 0x04 || IO_Status == 0x06 || IO_Status == 0x84 || IO_Status == 0x86)
//				{
//					IMD_message_selection = 1;
//				}
//				if(!IMDcomm)
//				{
//					IMDcommcounter++;
////					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
////					display("IMD_Counter\n\r", 13);
////					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
////					displaydecimaldata8bit(&IMDcommcounter, 1);
////					display("\n\r", 2);
////					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//				}
//				else if(IMDcomm)
//					IMDcommcounter = 0;
//				if(IMDcommcounter > 10)
//				{
////					IMDcommfailure = 1;
//					IMDcommcounter = 0;
//					RS485_bases_IMD_enabled = 0;
////					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//					display("IMD comm Fail\n\r", 15);
//				}
//				IMDcomm = 0;
//				IMD_flag = 0;
//			}
			LPUART_TransferCreateHandle(LPUART3_PERIPHERAL, &LPUART3_handle, meter_callback_function, NULL);
		}
		if(rx3OnGoing && !rx3BufferEmpty)
		{
			delay6flag = false;
//			delay31Completed = false;
			delayflag = false;
			delay25Completed = false;
			tx3OnGoing = false;
			tx3BufferFull = true;
			rx3OnGoing = false;
			rx3BufferEmpty = true;

			int i;
			for(i=0; i<20; i++)
			{
//				if(!IMD_flag)
//				{
				if(LPUART3_rxBuffer[i] == modbusRequest[0] && LPUART3_rxBuffer[i+1] == modbusRequest[1] && LPUART3_rxBuffer[i+2] == 2 * modbusRequest[5])
				{
//					LPUART_WriteBlocking(LPUART5, &LPUART3_rxBuffer[0], 2 * modbusRequest[5] + 5);
//					LPUART_WriteBlocking(LPUART5, "\n", 1);
//					for(int j=0; j<(modbusRequest[5] / 2); j++)
//					{
//						uint32_t val = UInt32_t2Float(&LPUART3_rxBuffer[i+3+4*j]) * 100;
//						LPUART_WriteBlocking(LPUART5, &val, 4);
//						LPUART_WriteBlocking(LPUART5, "\n", 1);
//					}

					if(0 == *meter_type)
					{

        				acmetercommflag = 1;
        				acmetercommcounter = 0;
        				acmetercommfailure = 0;
//	        				LPUART_WriteBlocking(debuggingLPUART, "AC\n", 3);
        				display("AC\n\r", 4);

						if(AC_meter_make == 1)
						{

	        				param[0] = UInt32_t2Float(&LPUART3_rxBuffer[i+87]);					//V1N
	        				param[1] = UInt32_t2Float(&LPUART3_rxBuffer[i+91]);					//V2N
	        				param[2] = UInt32_t2Float(&LPUART3_rxBuffer[i+95]);					//V3N
	        				param[3] = UInt32_t2Float(&LPUART3_rxBuffer[i+83]);					//Avg VN
	        				param[4] = UInt32_t2Float(&LPUART3_rxBuffer[i+103]);				//I1
	        				param[5] = UInt32_t2Float(&LPUART3_rxBuffer[i+107]);				//I2
	        				param[6] = UInt32_t2Float(&LPUART3_rxBuffer[i+111]);				//I3
	        				param[7] = UInt32_t2Float(&LPUART3_rxBuffer[i+99]);					//Avg IN
	        				param[8] = UInt32_t2Float(&LPUART3_rxBuffer[i+3])/1000;				//Total KWatts
	        				param[13] = UInt32_t2Float(&LPUART3_rxBuffer[i+19])/1000;			//Total KVAR
	        				param[17] = UInt32_t2Float(&LPUART3_rxBuffer[i+51])/1000;			//Total KVA
	        				param[9] = UInt32_t2Float(&LPUART3_rxBuffer[i+35]);					//Avg pf
	        				param[10] = UInt32_t2Float(&LPUART3_rxBuffer[i+115]);				//Freq
	        				param[11] = UInt32_t2Float(&LPUART3_rxBuffer[i+119]);				//Total net Wh(mains)

	        				if((param[0] > 275.0) || (param[1] > 275.0) || (param[2] > 275.0))
	        					acovervoltageflag = 1;
	        				else if((param[0] < 165.0) || (param[1] < 165.0) || (param[2] < 165.0))
	        					acundervoltageflag = 1;
	        				else if(((param[0] <= 275.0) && (param[0] >= 165.0)) && ((param[1] <= 275.0) && (param[1] >= 165.0)) && ((param[2] <= 275.0) && (param[2] >= 165.0)))
	        				{
	        					acovervoltageflag = 0;
	        					acundervoltageflag = 0;
	        				}

//							line_voltage[3][0] = LPUART3_rxBuffer[i+83];
//							line_voltage[3][1] = LPUART3_rxBuffer[i+84];
//							line_voltage[3][2] = LPUART3_rxBuffer[i+85];
//							line_voltage[3][3] = LPUART3_rxBuffer[i+86];
//							for(int j=0; j<3; j++)
//							{
//								line_voltage[j][0] = LPUART3_rxBuffer[i+87+4*j];
//								line_voltage[j][1] = LPUART3_rxBuffer[i+88+4*j];
//								line_voltage[j][2] = LPUART3_rxBuffer[i+89+4*j];
//								line_voltage[j][3] = LPUART3_rxBuffer[i+90+4*j];
//							}
//							line_current[3][0] = LPUART3_rxBuffer[i+99];
//							line_current[3][1] = LPUART3_rxBuffer[i+100];
//							line_current[3][2] = LPUART3_rxBuffer[i+101];
//							line_current[3][3] = LPUART3_rxBuffer[i+102];
//							for(int j=0; j<3; j++)
//							{
//								line_current[j][0] = LPUART3_rxBuffer[i+103+4*j];
//								line_current[j][1] = LPUART3_rxBuffer[i+104+4*j];
//								line_current[j][2] = LPUART3_rxBuffer[i+105+4*j];
//								line_current[j][3] = LPUART3_rxBuffer[i+106+4*j];
//							}
//							active_power[0] = LPUART3_rxBuffer[i+3];
//							active_power[1] = LPUART3_rxBuffer[i+4];
//							active_power[2] = LPUART3_rxBuffer[i+5];
//							active_power[3] = LPUART3_rxBuffer[i+6];
//							apparent_power[0] = LPUART3_rxBuffer[i+51];
//							apparent_power[1] = LPUART3_rxBuffer[i+52];
//							apparent_power[2] = LPUART3_rxBuffer[i+53];
//							apparent_power[3] = LPUART3_rxBuffer[i+54];
//							frequency[0] = LPUART3_rxBuffer[i+115];
//							frequency[1] = LPUART3_rxBuffer[i+116];
//							frequency[2] = LPUART3_rxBuffer[i+117];
//							frequency[3] = LPUART3_rxBuffer[i+118];
//							pf[0] = LPUART3_rxBuffer[i+35];
//							pf[1] = LPUART3_rxBuffer[i+36];
//							pf[2] = LPUART3_rxBuffer[i+37];
//							pf[3] = LPUART3_rxBuffer[i+38];
						}
						else if(AC_meter_make == 0)
						{

	        				param[0] = UInt32_t2Float(&LPUART3_rxBuffer[i+3]);			//V1N
	        				param[1] = UInt32_t2Float(&LPUART3_rxBuffer[i+7]);			//V2N
	        				param[2] = UInt32_t2Float(&LPUART3_rxBuffer[i+11]);			//V3N
	        				param[3] = UInt32_t2Float(&LPUART3_rxBuffer[i+15]);			//Avg VN
	        				param[4] = UInt32_t2Float(&LPUART3_rxBuffer[i+35]);			//I1
	        				param[5] = UInt32_t2Float(&LPUART3_rxBuffer[i+39]);			//I2
	        				param[6] = UInt32_t2Float(&LPUART3_rxBuffer[i+43]);			//I3
	        				param[7] = UInt32_t2Float(&LPUART3_rxBuffer[i+47]);			//Avg IN
	        				param[8] = UInt32_t2Float(&LPUART3_rxBuffer[i+87]);			//Total kW
	        				param[13] = UInt32_t2Float(&LPUART3_rxBuffer[i+91]);		//Total kVAR
	        				param[17] = UInt32_t2Float(&LPUART3_rxBuffer[i+95]);		//Total kVA
	        				param[9] = UInt32_t2Float(&LPUART3_rxBuffer[i+111]);		//Avg pf
	        				param[10] = UInt32_t2Float(&LPUART3_rxBuffer[i+115]);		//Freq
	        				param[11] = UInt32_t2Float(&LPUART3_rxBuffer[i+119]);		//Total net kWh(mains)

	        				if((param[0] > 275.0) || (param[1] > 275.0) || (param[2] > 275.0))
	        					acovervoltageflag = 1;
	        				else if((param[0] < 165.0) || (param[1] < 165.0) || (param[2] < 165.0))
	        					acundervoltageflag = 1;
	        				else if(((param[0] <= 275.0) && (param[0] >= 165.0)) && ((param[1] <= 275.0) && (param[1] >= 165.0)) && ((param[2] <= 275.0) && (param[2] >= 165.0)))
	        				{
	        					acovervoltageflag = 0;
	        					acundervoltageflag = 0;
	        				}

//							line_voltage[3][0] = LPUART3_rxBuffer[i+15];
//							line_voltage[3][1] = LPUART3_rxBuffer[i+16];
//							line_voltage[3][2] = LPUART3_rxBuffer[i+17];
//							line_voltage[3][3] = LPUART3_rxBuffer[i+18];
//							for(int j=0; j<3; j++)
//							{
//								line_voltage[j][0] = LPUART3_rxBuffer[i+3+4*j];
//								line_voltage[j][1] = LPUART3_rxBuffer[i+4+4*j];
//								line_voltage[j][2] = LPUART3_rxBuffer[i+5+4*j];
//								line_voltage[j][3] = LPUART3_rxBuffer[i+6+4*j];
//							}
//							line_current[3][0] = LPUART3_rxBuffer[i+47];
//							line_current[3][1] = LPUART3_rxBuffer[i+48];
//							line_current[3][2] = LPUART3_rxBuffer[i+49];
//							line_current[3][3] = LPUART3_rxBuffer[i+50];
//							for(int j=0; j<3; j++)
//							{
//								line_current[j][0] = LPUART3_rxBuffer[i+35+4*j];
//								line_current[j][1] = LPUART3_rxBuffer[i+36+4*j];
//								line_current[j][2] = LPUART3_rxBuffer[i+37+4*j];
//								line_current[j][3] = LPUART3_rxBuffer[i+38+4*j];
//							}
//							active_power[0] = LPUART3_rxBuffer[i+87];
//							active_power[1] = LPUART3_rxBuffer[i+88];
//							active_power[2] = LPUART3_rxBuffer[i+89];
//							active_power[3] = LPUART3_rxBuffer[i+90];
//							apparent_power[0] = LPUART3_rxBuffer[i+95];
//							apparent_power[1] = LPUART3_rxBuffer[i+96];
//							apparent_power[2] = LPUART3_rxBuffer[i+97];
//							apparent_power[3] = LPUART3_rxBuffer[i+98];
//							frequency[0] = LPUART3_rxBuffer[i+115];
//							frequency[1] = LPUART3_rxBuffer[i+116];
//							frequency[2] = LPUART3_rxBuffer[i+117];
//							frequency[3] = LPUART3_rxBuffer[i+118];
//							pf[0] = LPUART3_rxBuffer[i+111];
//							pf[1] = LPUART3_rxBuffer[i+112];
//							pf[2] = LPUART3_rxBuffer[i+113];
//							pf[3] = LPUART3_rxBuffer[i+114];
						}
						else if(AC_meter_make == 2)
						{
	        				param[0] = (float)(LPUART3_rxBuffer[i+3]*256+LPUART3_rxBuffer[i+4]) * RBMS_VOLTAGE_UNIT;							//1100 - tot voltage(V)
	        				if(LPUART3_rxBuffer[i+15]>=0x80)
	        					param[1] = (float)(LPUART3_rxBuffer[i+15]*256+LPUART3_rxBuffer[i+16] - 0x10000) * RBMS_CURRENT_UNIT;			//1106 - Current
	        				else
	        					param[1] = (float)(LPUART3_rxBuffer[i+15]*256+LPUART3_rxBuffer[i+16]) * RBMS_CURRENT_UNIT;						//1106 - current
	        				param[2] = (float)(LPUART3_rxBuffer[i+17]*256+LPUART3_rxBuffer[i+18]);												//1107 - SOC%
	        				param[3] = (float)(LPUART3_rxBuffer[i+21]*256+LPUART3_rxBuffer[i+22]);												//1109 - Max Temp(C)
	        				param[4] = (float)(LPUART3_rxBuffer[i+27]*256+LPUART3_rxBuffer[i+28]);												//110c - Lowest Temp(C)
	        				param[5] = (float)(LPUART3_rxBuffer[i+33]*256+LPUART3_rxBuffer[i+34]);												//110f - Cell Max Voltage(mv)
	        				param[6] = (float)(LPUART3_rxBuffer[i+39]*256+LPUART3_rxBuffer[i+40]);												//1112 - Cell Min Voltage(mv)
	        				param[7] = (float)(LPUART3_rxBuffer[i+71]*256+LPUART3_rxBuffer[i+72]);												//1122 - Max charge Power(kw)
	        				param[8] = (float)(LPUART3_rxBuffer[i+73]*256+LPUART3_rxBuffer[i+74]);												//1123 - Max discharge Power(kw)
	        				RBMS[0] = LPUART3_rxBuffer[i+6];																					//1101 - Charge and Discharge status
	        				RBMS[1] = LPUART3_rxBuffer[i+7]*256+LPUART3_rxBuffer[i+8];															//1102 - Self test status
	        				RBMS[2] = LPUART3_rxBuffer[i+9]*256+LPUART3_rxBuffer[i+10];															//1103 - BMU status (0-15)
	        				RBMS[3] = LPUART3_rxBuffer[i+11]*256+LPUART3_rxBuffer[i+12];														//1104 - BMU status (16-31)
	        				RBMS[4] = ((LPUART3_rxBuffer[i+13]*256+LPUART3_rxBuffer[i+14]) & CIRCUIT_BREAKER_STATUS_MASK) >> CIRCUIT_BREAKER_STATUS_SHIFT;										//1105 - Circuit breaker status
	        				RBMS[5] = ((LPUART3_rxBuffer[i+13]*256+LPUART3_rxBuffer[i+14]) & POSITIVE_MAINCONTACTOR_STATUS_MASK) >> POSITIVE_MAINCONTACTOR_STATUS_SHIFT;						//1105 - Positive main contactor status
	        				RBMS[6] = ((LPUART3_rxBuffer[i+13]*256+LPUART3_rxBuffer[i+14]) & AUXILARY_DISCHARGECONTACTOR_STATUS_MASK) >> AUXILARY_DISCHARGECONTACTOR_STATUS_SHIFT;				//1105 - Auxillary discharge contactor status
	        				RBMS[7] = ((LPUART3_rxBuffer[i+13]*256+LPUART3_rxBuffer[i+14]) & NEGATIVE_CONTACTOR_STATUS_MASK) >> NEGATIVE_CONTACTOR_STATUS_SHIFT;								//1105 - Negative contactor status
	        				RBMS[8] = LPUART3_rxBuffer[i+35]*256+LPUART3_rxBuffer[i+36];														//1115 - Alarm events
//	        				param[8] = UInt32_t2Float(&LPUART3_rxBuffer[i+87]);			//Total kW
//	        				param[13] = UInt32_t2Float(&LPUART3_rxBuffer[i+91]);		//Total kVAR
//	        				param[17] = UInt32_t2Float(&LPUART3_rxBuffer[i+95]);		//Total kVA
//	        				param[9] = UInt32_t2Float(&LPUART3_rxBuffer[i+111]);		//Avg pf
//	        				param[10] = UInt32_t2Float(&LPUART3_rxBuffer[i+115]);		//Freq
//	        				param[11] = UInt32_t2Float(&LPUART3_rxBuffer[i+119]);		//Total net kWh(mains)
						}

//        				if((param[0] > 275.0) || (param[1] > 275.0) || (param[2] > 275.0))
//        					acovervoltageflag = 1;
//        				else if((param[0] < 165.0) || (param[1] < 165.0) || (param[2] < 165.0))
//        					acundervoltageflag = 1;
//        				else if(((param[0] <= 275.0) && (param[0] >= 165.0)) && ((param[1] <= 275.0) && (param[1] >= 165.0)) && ((param[2] <= 275.0) && (param[2] >= 165.0)))
//        				{
//        					acovervoltageflag = 0;
//        					acundervoltageflag = 0;
//        				}

					}
					else if(1 == *meter_type)
					{

        				dcmetercommflag = 1;
        				dcmetercommcounter = 0;
        				dcmetercommfailure = 0;
        				startenergycounterflag[0] = 0;
        				energy_calc_on_meterfault[0] = 1;
        				energycounter[0] = 0;
//        				LPUART_WriteBlocking(debuggingLPUART, "DC\n", 3);
        				display("DC\r\n", 4);
//        				display("DC: \r", 5);

        				/*Both Rishabh and Elmeasure make have same addressing for import energy and power.*/
        				param[12] = UInt32_t2Float(&LPUART3_rxBuffer[i+7]) / 1000.0;	//DC Import Energy
        				param[14] = UInt32_t2Float(&LPUART3_rxBuffer[i+3]) / 1000.0;	//DC power
        				if(param[14] > evsedcmaxlimit.EVSEMaxPower && 10 >= fabs(param[14] - evsedcmaxlimit.EVSEMaxPower) / evsedcmaxlimit.EVSEMaxPower)
        					param[14] = evsedcmaxlimit.EVSEMaxPower;
//        				uint8_t temp = (uint8_t)param[14];
//        				displaydecimaldata8bit(&temp, 1);
//        				display("\n", 1);
//						if(DC_meter_make[0] == 1)
//						{
//							DCPower[0] = LPUART3_rxBuffer[i+3];
//							DCPower[1] = LPUART3_rxBuffer[i+4];
//							DCPower[2] = LPUART3_rxBuffer[i+5];
//							DCPower[3] = LPUART3_rxBuffer[i+6];
//							DCImportEnergy[0] = LPUART3_rxBuffer[i+7];
//							DCImportEnergy[1] = LPUART3_rxBuffer[i+8];
//							DCImportEnergy[2] = LPUART3_rxBuffer[i+9];
//							DCImportEnergy[3] = LPUART3_rxBuffer[i+10];
//						}
//						else
//						{
//							DCPower[0] = LPUART3_rxBuffer[i+3];
//							DCPower[1] = LPUART3_rxBuffer[i+4];
//							DCPower[2] = LPUART3_rxBuffer[i+5];
//							DCPower[3] = LPUART3_rxBuffer[i+6];
//							DCImportEnergy[0] = LPUART3_rxBuffer[i+7];
//							DCImportEnergy[1] = LPUART3_rxBuffer[i+8];
//							DCImportEnergy[2] = LPUART3_rxBuffer[i+9];
//							DCImportEnergy[3] = LPUART3_rxBuffer[i+10];
//						}
					}
					else if(2 == *meter_type)
					{

        				dc2metercommflag = 1;
        				dc2metercommcounter = 0;
        				dc2metercommfailure = 0;
        				startenergycounterflag[1] = 0;
        				energy_calc_on_meterfault[1] = 1;
        				energycounter[1] = 0;
//        				LPUART_WriteBlocking(debuggingLPUART, "DC2\n", 3);
        				display("DC2\n\r", 5);

        				param[15] = UInt32_t2Float(&LPUART3_rxBuffer[i+7]) / 1000.0;			//DC Import Energy
        				param[16] = UInt32_t2Float(&LPUART3_rxBuffer[i+3]) / 1000.0;			//DC power
        				if(param[16] > evsedcmaxlimit_1.EVSEMaxPower_1 && 10 >= fabs(param[16] - evsedcmaxlimit_1.EVSEMaxPower_1) / evsedcmaxlimit_1.EVSEMaxPower_1)
        					param[16] = evsedcmaxlimit_1.EVSEMaxPower_1;
//						if(DC_meter_make[1] == 1)
//						{
//							DC2Power[0] = LPUART3_rxBuffer[i+3];
//							DC2Power[1] = LPUART3_rxBuffer[i+4];
//							DC2Power[2] = LPUART3_rxBuffer[i+5];
//							DC2Power[3] = LPUART3_rxBuffer[i+6];
//							DC2ImportEnergy[0] = LPUART3_rxBuffer[i+7];
//							DC2ImportEnergy[1] = LPUART3_rxBuffer[i+8];
//							DC2ImportEnergy[2] = LPUART3_rxBuffer[i+9];
//							DC2ImportEnergy[3] = LPUART3_rxBuffer[i+10];
//						}
//						else
//						{
//							DC2Power[0] = LPUART3_rxBuffer[i+3];
//							DC2Power[1] = LPUART3_rxBuffer[i+4];
//							DC2Power[2] = LPUART3_rxBuffer[i+5];
//							DC2Power[3] = LPUART3_rxBuffer[i+6];
//							DC2ImportEnergy[0] = LPUART3_rxBuffer[i+7];
//							DC2ImportEnergy[1] = LPUART3_rxBuffer[i+8];
//							DC2ImportEnergy[2] = LPUART3_rxBuffer[i+9];
//							DC2ImportEnergy[3] = LPUART3_rxBuffer[i+10];
//						}
					}

					break;
				}
//				}
//				else
//				{
//					if(i>=0 && i<=10)
//					{
//						if(LPUART3_rxBuffer[i] == modbusRequest[0] && LPUART3_rxBuffer[i+1] == modbusRequest[1] && LPUART3_rxBuffer[i+2] == 2 * modbusRequest[5])
//						{
//							if(1 == IMD_message_selection)
//							{
//								if(i<3)
//								{
//									imd_dc_voltage_sensed = (LPUART3_rxBuffer[i+3]*256+LPUART3_rxBuffer[i+4]) * 0.1;
//									total_insulation_resistance = (LPUART3_rxBuffer[i+5]*256+LPUART3_rxBuffer[i+6]);
//									positive_insulation_resistance = (LPUART3_rxBuffer[i+7]*256+LPUART3_rxBuffer[i+8]);
//									negetive_insulation_resistance = (LPUART3_rxBuffer[i+9]*256+LPUART3_rxBuffer[i+10]);
//								}
//								else if(i==3)
//								{
//									imd_dc_voltage_sensed = (LPUART3_rxBuffer[i+3]*256+LPUART3_rxBuffer[i+4]) * 0.1;
//									total_insulation_resistance = (LPUART3_rxBuffer[i+5]*256+LPUART3_rxBuffer[i+6]);
//									positive_insulation_resistance = (LPUART3_rxBuffer[i+7]*256+LPUART3_rxBuffer[i+8]);
//									negetive_insulation_resistance = (LPUART3_rxBuffer[i+9]*256+LPUART3_rxBuffer[i-3]);
//								}
//								else if(i==4)
//								{
//									imd_dc_voltage_sensed = (LPUART3_rxBuffer[i+3]*256+LPUART3_rxBuffer[i+4]) * 0.1;
//									total_insulation_resistance = (LPUART3_rxBuffer[i+5]*256+LPUART3_rxBuffer[i+6]);
//									positive_insulation_resistance = (LPUART3_rxBuffer[i+7]*256+LPUART3_rxBuffer[i+8]);
//									negetive_insulation_resistance = (LPUART3_rxBuffer[i-4]*256+LPUART3_rxBuffer[i-3]);
//								}
//								else if(i==5)
//								{
//									imd_dc_voltage_sensed = (LPUART3_rxBuffer[i+3]*256+LPUART3_rxBuffer[i+4]) * 0.1;
//									total_insulation_resistance = (LPUART3_rxBuffer[i+5]*256+LPUART3_rxBuffer[i+6]);
//									positive_insulation_resistance = (LPUART3_rxBuffer[i+7]*256+LPUART3_rxBuffer[i-5]);
//									negetive_insulation_resistance = (LPUART3_rxBuffer[i-4]*256+LPUART3_rxBuffer[i-3]);
//								}
//								else if(i==6)
//								{
//									imd_dc_voltage_sensed = (LPUART3_rxBuffer[i+3]*256+LPUART3_rxBuffer[i+4]) * 0.1;
//									total_insulation_resistance = (LPUART3_rxBuffer[i+5]*256+LPUART3_rxBuffer[i+6]);
//									positive_insulation_resistance = (LPUART3_rxBuffer[i-6]*256+LPUART3_rxBuffer[i-5]);
//									negetive_insulation_resistance = (LPUART3_rxBuffer[i-4]*256+LPUART3_rxBuffer[i-3]);
//								}
//								else if(i==7)
//								{
//									imd_dc_voltage_sensed = (LPUART3_rxBuffer[i+3]*256+LPUART3_rxBuffer[i+4]) * 0.1;
//									total_insulation_resistance = (LPUART3_rxBuffer[i+5]*256+LPUART3_rxBuffer[i-7]);
//									positive_insulation_resistance = (LPUART3_rxBuffer[i-6]*256+LPUART3_rxBuffer[i-5]);
//									negetive_insulation_resistance = (LPUART3_rxBuffer[i-4]*256+LPUART3_rxBuffer[i-3]);
//								}
//								else if(i==8)
//								{
//									imd_dc_voltage_sensed = (LPUART3_rxBuffer[i+3]*256+LPUART3_rxBuffer[i+4]) * 0.1;
//									total_insulation_resistance = (LPUART3_rxBuffer[i-8]*256+LPUART3_rxBuffer[i-7]);
//									positive_insulation_resistance = (LPUART3_rxBuffer[i-6]*256+LPUART3_rxBuffer[i-5]);
//									negetive_insulation_resistance = (LPUART3_rxBuffer[i-4]*256+LPUART3_rxBuffer[i-3]);
//								}
//								else if(i==9)
//								{
//									imd_dc_voltage_sensed = (LPUART3_rxBuffer[i+3]*256+LPUART3_rxBuffer[i-9]) * 0.1;
//									total_insulation_resistance = (LPUART3_rxBuffer[i-8]*256+LPUART3_rxBuffer[i-7]);
//									positive_insulation_resistance = (LPUART3_rxBuffer[i-6]*256+LPUART3_rxBuffer[i-5]);
//									negetive_insulation_resistance = (LPUART3_rxBuffer[i-4]*256+LPUART3_rxBuffer[i-3]);
//								}
//								else
//								{
//									imd_dc_voltage_sensed = (LPUART3_rxBuffer[i-10]*256+LPUART3_rxBuffer[i-9]) * 0.1;
//									total_insulation_resistance = (LPUART3_rxBuffer[i-8]*256+LPUART3_rxBuffer[i-7]);
//									positive_insulation_resistance = (LPUART3_rxBuffer[i-6]*256+LPUART3_rxBuffer[i-5]);
//									negetive_insulation_resistance = (LPUART3_rxBuffer[i-4]*256+LPUART3_rxBuffer[i-3]);
//								}
//								IMDcomm = 1;
//								display("IMD1\n\r", 6);
//
//							}
//							else if(2 == IMD_message_selection)
//							{
//								if(i<=2)
//								{
//									IO_Status = LPUART3_rxBuffer[i+4];
//								}
//								else if(i==3)
//								{
//									IO_Status = LPUART3_rxBuffer[i-3];
//								}
//								else if(i>3 && i<=6)
//								{
//									IO_Status = LPUART3_rxBuffer[i-3];
//								}
//								IMDcomm = 1;
//								display("IMD2\n\r", 6);
//							}
//							break;
//						}
//						else if(LPUART3_rxBuffer[i] == 0x06 && LPUART3_rxBuffer[i+1] == 0x06 && LPUART3_rxBuffer[i+2] == 0x02)
//						{
//							IMDcomm = 1;
//							display("IMD3\n\r", 6);
//							break;
//						}
//					}
//					else if(i==11)
//					{
//						if(LPUART3_rxBuffer[i] == modbusRequest[0] && LPUART3_rxBuffer[i+1] == modbusRequest[1] && LPUART3_rxBuffer[i-11] == 2 * modbusRequest[5])
//						{
//							if(1 == IMD_message_selection)
//							{
//								imd_dc_voltage_sensed = (LPUART3_rxBuffer[i-10]*256+LPUART3_rxBuffer[i-9]) * 0.1;
//								total_insulation_resistance = (LPUART3_rxBuffer[i-8]*256+LPUART3_rxBuffer[i-7]);
//								positive_insulation_resistance = (LPUART3_rxBuffer[i-6]*256+LPUART3_rxBuffer[i-5]);
//								negetive_insulation_resistance = (LPUART3_rxBuffer[i-4]*256+LPUART3_rxBuffer[i-3]);
//								IMDcomm = 1;
//								display("IMD4\n\r", 6);
//
//							}
//							break;
//						}
////						else if(LPUART3_rxBuffer[i] == modbusRequest[0] && LPUART3_rxBuffer[i+1] == modbusRequest[1] && LPUART3_rxBuffer[i-11] == 2)
////						{
////							display("IMD5\n\r", 6);
////							break;
////						}
//					}
//					else if(i==12)
//					{
//						if(LPUART3_rxBuffer[i] == modbusRequest[0] && LPUART3_rxBuffer[i-12] == modbusRequest[1] && LPUART3_rxBuffer[i-11] == 2 * modbusRequest[5])
//						{
//							if(1 == IMD_message_selection)
//							{
//								imd_dc_voltage_sensed = (LPUART3_rxBuffer[i-10]*256+LPUART3_rxBuffer[i-9]) * 0.1;
//								total_insulation_resistance = (LPUART3_rxBuffer[i-8]*256+LPUART3_rxBuffer[i-7]);
//								positive_insulation_resistance = (LPUART3_rxBuffer[i-6]*256+LPUART3_rxBuffer[i-5]);
//								negetive_insulation_resistance = (LPUART3_rxBuffer[i-4]*256+LPUART3_rxBuffer[i-3]);
//								IMDcomm = 1;
//								display("IMD6\n\r", 6);
//
//							}
//							break;
//						}
////						else if(LPUART3_rxBuffer[i] == modbusRequest[0] && LPUART3_rxBuffer[i-12] == modbusRequest[1] && LPUART3_rxBuffer[i-11] == 2)
////						{
////							display("IMD7\n\r", 6);
////							break;
////						}
//					}
//					else if(i>12)
//					{
//						break;
//					}
//				}
			}
//			if(!IMD_flag)
//			{
			if(i == 20 && 0 == *meter_type)
			{
				if(!acmetercommflag)
				{
					acmetercommcounter++;
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//					display("AC2_Counter\n\r", 13);
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//					displaydecimaldata8bit(&acmetercommcounter, 1);
//					display("\n\r", 2);
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
				}
				else if(acmetercommflag)
					acmetercommcounter = 0;
				if(acmetercommcounter > 10)
				{
					acmetercommfailure = 1;
					acmetercommcounter = 0;
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
					display("AC meter comm Fail\n\r", 20);
				}
				acmetercommflag = 0;
			}
			else if(i == 20 && 1 == *meter_type)
			{
				if(!dcmetercommflag)
				{
					dcmetercommcounter++;
					if(GPIO_PinRead(GPIO2, 19) && chargeinfo.StateMachineState == 6)
						startenergycounterflag[0] = 1;
					if(!GPIO_PinRead(GPIO2, 19) && chargeinfo.StateMachineState > 6 && energy_calc_on_meterfault[0])
					{
						startenergycounterflag[0] = 0;
						energy_calc_on_meterfault[0] = 0;
						param[12] = param[12] + param[14] * (float)(energycounter[0] / (uint32_t)(3600 * 100000));
						finalEnergy = param[12];
					}
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//					display("DC3_Counter\n\r", 13);
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//					displaydecimaldata8bit(&dcmetercommcounter, 1);
//					display("\n\r", 2);
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
				}
				else if(dcmetercommflag)
					dcmetercommcounter = 0;
				if(dcmetercommcounter > 10)
				{
					dcmetercommfailure = 1;
					if(energy_calc_on_meterfault[0])
					{
						startenergycounterflag[0] = 0;
						energy_calc_on_meterfault[0] = 0;
						param[12] = param[12] + param[14] * (float)(energycounter[0] / (uint32_t)(3600 * 100000));
						finalEnergy = param[12];
					}
					dcmetercommcounter = 0;
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
					display("DC meter comm Fail\n\r", 20);
				}
				dcmetercommflag = 0;
			}
			else if(i == 20 && 2 == *meter_type)
			{
				if(!dc2metercommflag)
				{
					dc2metercommcounter++;
					if(GPIO_PinRead(GPIO2, 21) && chargeinfo_1.StateMachineState_1 == 6)
						startenergycounterflag[1] = 1;
					if(!GPIO_PinRead(GPIO2, 21) && chargeinfo_1.StateMachineState_1 > 6 && energy_calc_on_meterfault[1])
					{
						startenergycounterflag[1] = 0;
						energy_calc_on_meterfault[1] = 0;
						param[15] = param[15] + param[16] * (float)(energycounter[1] / (uint32_t)(3600 * 100000));
						finalEnergy2 = param[15];
					}
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//					display("DC4_Counter\n\r", 13);
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//					displaydecimaldata8bit(&dc2metercommcounter, 1);
//					display("\n\r", 2);
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
				}
				else if(dc2metercommflag)
					dc2metercommcounter = 0;
				if(dc2metercommcounter > 10)
				{
					dc2metercommfailure = 1;
					if(energy_calc_on_meterfault[1])
					{
						startenergycounterflag[1] = 0;
						energy_calc_on_meterfault[1] = 0;
						param[15] = param[15] + param[16] * (float)(energycounter[1] / (uint32_t)(3600 * 100000));
						finalEnergy2 = param[15];
					}
					dc2metercommcounter = 0;
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
					display("DC2 meter comm Fail\n\r", 20);
				}
				dc2metercommflag = 0;
			}

			if(0 == *meter_type)
				*meter_type = 1;
			else if(1 == *meter_type)
			{
				if(no_of_guns == 1)
				{
					*meter_type = 0;
//					if(RS485_bases_IMD_enabled == 1)
//						IMD_flag = 1;
//					espcomm = false;
//					metercomm = false;
//					hmicomm = true;
				}
				else if(no_of_guns == 2)
					*meter_type = 2;
			}
			else if(2 == *meter_type)
			{
				*meter_type = 0;
//				if(RS485_bases_IMD_enabled == 1)
//					IMD_flag = 1;
//				espcomm = false;
//				metercomm = false;
//				hmicomm = true;
			}
//			}
//			else
//			{
//				if(IMD_message_selection == 0)
//				{
//					IMD_message_selection = 1;
//				}
//				else if(IMD_message_selection == 1)
//				{
//					IMD_message_selection = 2;
//				}
//				else if(IMD_message_selection == 2)
//				{
//					IMD_message_selection = 0;
//				}
//				if(IO_Status == 0x04 || IO_Status == 0x06 || IO_Status == 0x84 || IO_Status == 0x86)
//				{
//					IMD_message_selection = 1;
//				}
//				IMD_flag = 0;
//			}
			module_plc_communication_flag = 1;
			last_CommSelection = CommSelection;
//			CommSelection = 1;
//			CommSelection = 0;
//			setCommSelection(0,3,1);
			WDOG_Refresh(WDOG1);
			firsttimeenter = 1;
			if(teraterm_control_enabled == 0 && METER_COMM_ENABLED && meter_disable_flag == 1)
				meter = false;
			LPUART_TransferCreateHandle(LPUART3_PERIPHERAL, &LPUART3_handle, meter_callback_function, NULL);
//			reset_receive_buffer_3();
//			SDK_DelayAtLeastUs(100000, CLOCK_GetFreq(kCLOCK_CpuClk));
		}
	}
}

//void ACEnergyMeter(uint32_t timeout, uint32_t delay_between_polls)
//{
//	status_t write_status;
//	if(!modbusRequestFlag)
//	{
////		LPUART_WriteBlocking(LPUART1_PERIPHERAL, "w1\n", 3);
//	    uint8_t modbusRequest[8] = {0x01,0x04,0x00,0x00,0x00,0x40,0xf1,0xfa};
//	    write_status = LPUART_WriteBlocking(LPUART_BASE, modbusRequest, 8);
//	    if(write_status == kStatus_Success)
//	    {
////	    	LPUART_WriteBlocking(LPUART1_PERIPHERAL, "w2\n", 3);
//	    	modbusRequestFlag = true;
//	    }
//	}
//	if(write_status == kStatus_Success)
//	{
//		if(!delay2Completed)
//			Delay(timeout, &delay2Completed);
//	    else
//	    {
//	    	if(!modbusResponseFlag)
//	        {
////		    	LPUART_WriteBlocking(LPUART1_PERIPHERAL, "w3\n", 3);
////	        	ACMeterComm = false;
//	        		status_t read_status = LPUART_ReadBlocking(LPUART_BASE, &receiveBuffer[0], 133);
//	        		if(read_status == kStatus_Success)
//	        		{
////	    		    	LPUART_WriteBlocking(LPUART1_PERIPHERAL, "w4\n", 3);
//	        			if(receiveBuffer[0] == 0x01 && receiveBuffer[1] == 0x04 && receiveBuffer[2] == 0x80)
//	        			{
//	        				acmetercommflag = 1;
//	        				acmetercommfailure = 0;
////	        				LPUART_WriteBlocking(debuggingLPUART, "AC\n", 3);
//	        				display("AC\n\r", 4);
////	        				for(int j=0; j<13; j++)
////	        				{
////	        					for(int i=0; i<10;i++)
////	        						beforepoint[j][i] = 0;
////	        					afterpoint[j] = 0;
////	        				}
////	        				LPUART_WriteBlocking(LPUART1_PERIPHERAL, "\n", 1);
//	        				param[0] = byte2float(&receiveBuffer[3], true);			//V1N
//	        				param[1] = byte2float(&receiveBuffer[7], true);			//V2N
//	        				param[2] = byte2float(&receiveBuffer[11], true);		//V3N
//	        				param[3] = byte2float(&receiveBuffer[15], true);		//Avg VN
//	        				param[4] = byte2float(&receiveBuffer[35], true);		//I1
//	        				param[5] = byte2float(&receiveBuffer[39], true);		//I2
//	        				param[6] = byte2float(&receiveBuffer[43], true);		//I3
//	        				param[7] = byte2float(&receiveBuffer[47], true);		//Avg IN
//	        				param[8] = byte2float(&receiveBuffer[87], true);		//Total kW
//	        				param[13] = byte2float(&receiveBuffer[91], true);		//Total kVAR
//	        				param[9] = byte2float(&receiveBuffer[111], true);		//Avg pf
//	        				param[10] = byte2float(&receiveBuffer[115], true);		//Freq
//	        				param[11] = byte2float(&receiveBuffer[119], true);		//Total net kWh(mains)
////	        				ftoc(&param[0], 15);
////	        				for(int i=0; i<15; i++)
////	        				{
////	        					LPUART_WriteBlocking(LPUART1_PERIPHERAL, &beforepoint[i][0], 10);
////	        					LPUART_WriteBlocking(LPUART1_PERIPHERAL, &afterpoint[i], 1);
////	        					LPUART_WriteBlocking(LPUART1_PERIPHERAL, "\n", 1);
////	        				}
//	        				if((param[0] > 275.0) || (param[1] > 275.0) || (param[2] > 275.0))
//	        					acovervoltageflag = 1;
//	        				else if((param[0] < 165.0) || (param[1] < 165.0) || (param[2] < 165.0))
//	        					acundervoltageflag = 1;
//	        				else if(((param[0] <= 275.0) && (param[0] >= 165.0)) && ((param[1] <= 275.0) && (param[1] >= 165.0)) && ((param[2] <= 275.0) && (param[2] >= 165.0)))
//	        				{
//	        					acovervoltageflag = 0;
//	        					acundervoltageflag = 0;
//	        				}
//	        			}
//	        			else
//	        			{
//	        				if(!acmetercommflag)
//	        					acmetercommcounter++;
//	        				else if(acmetercommflag)
//	        					acmetercommcounter = 0;
//	        				if(acmetercommcounter > 2)
//	        				{
//	        					acmetercommfailure = 1;
//	        					acmetercommcounter = 0;
//	        				}
//	        				acmetercommflag = 0;
//	        			}
//	        		}
//	        		else
//	        		{
//        				if(!acmetercommflag)
//        					acmetercommcounter++;
//        				else if(acmetercommflag)
//        					acmetercommcounter = 0;
//        				if(acmetercommcounter > 2)
//        				{
//        					acmetercommfailure = 1;
//        					acmetercommcounter = 0;
//        				}
//        				acmetercommflag = 0;
//	        		}
//	        		if(!modbusResponseFlag)
//	        		{
//	        			modbusResponseFlag = true;
//	        		}
//	        }
//	        if(!delay3Completed)
//	            Delay(delay_between_polls, &delay3Completed);
//	        else
//	        {
////	        	faultRead();
////				if(gpiointerruptflag == 1)
////				{
////					LPUART_WriteBlocking(LPUART1_PERIPHERAL, "IMD\n", 4);
////					gpiointerruptflag = 0;
////				}
////				else if(gpiointerruptflag == 2)
////				{
////					LPUART_WriteBlocking(LPUART1_PERIPHERAL, "GNDFAULT\n", 9);
////					gpiointerruptflag = 0;
////				}
////				else if(gpiointerruptflag == 3)
////				{
////					LPUART_WriteBlocking(LPUART1_PERIPHERAL, "EMERGENCY\n", 10);
////					gpiointerruptflag = 0;
////				}
////				else if(gpiointerruptflag == 4)
////				{
////					LPUART_WriteBlocking(LPUART1_PERIPHERAL, "DOORSWITCH\n", 11);
////					gpiointerruptflag = 0;
////				}
//	        	meter = false;
//	        	ACMeterComm = 1;
////	        	LPUART_WriteBlocking(LPUART1_PERIPHERAL, "w6\n", 3);
//	            for(uint8_t i=0; i<133; i++)
//	            	receiveBuffer[i] = 0;
//	            modbusFlag = false;
//	            modbusRequestFlag = false;
//	            modbusResponseFlag = false;
//	            delay2Completed = false;
//	            delay3Completed = false;
////	            ACDCMeterflag = 1;
//	            CommSelection = 0;
////    		    BOARD_InitBootPeripherals();
////    		    flexcanenableinterrupts();
//	            asm("nop");
//	            asm("nop");
//	            asm("nop");
//	            asm("nop");
//	        }
//	    }
//	}
//	else
//	{
////		faultRead();
////		if(gpiointerruptflag == 1)
////		{
////			LPUART_WriteBlocking(LPUART1_PERIPHERAL, "IMD\n", 4);
////			gpiointerruptflag = 0;
////		}
////		else if(gpiointerruptflag == 2)
////		{
////			LPUART_WriteBlocking(LPUART1_PERIPHERAL, "GNDFAULT\n", 9);
////			gpiointerruptflag = 0;
////		}
////		else if(gpiointerruptflag == 3)
////		{
////			LPUART_WriteBlocking(LPUART1_PERIPHERAL, "EMERGENCY\n", 10);
////			gpiointerruptflag = 0;
////		}
////		else if(gpiointerruptflag == 4)
////		{
////			LPUART_WriteBlocking(LPUART1_PERIPHERAL, "DOORSWITCH\n", 11);
////			gpiointerruptflag = 0;
////		}
////		LPUART_WriteBlocking(LPUART1_PERIPHERAL, "w7\n", 3);
//		if(!acmetercommflag)
//			acmetercommcounter++;
//		else if(acmetercommflag)
//			acmetercommcounter = 0;
//		if(acmetercommcounter > 2)
//		{
//			acmetercommfailure = 1;
//			acmetercommcounter = 0;
//		}
//		acmetercommflag = 0;
//		meter = false;
//		ACMeterComm = 1;
//		for(uint8_t i=0; i<133; i++)
//			receiveBuffer[i] = 0;
//		modbusFlag = false;
//		modbusRequestFlag = false;
//		modbusResponseFlag = false;
//		delay2Completed = false;
//		delay3Completed = false;
////        ACDCMeterflag = 1;
//        CommSelection = 0;
////	    BOARD_InitBootPeripherals();
////	    flexcanenableinterrupts();
//		asm("nop");
//		asm("nop");
//		asm("nop");
//		asm("nop");
//	}
//}

//void DCEnergyMeter(uint32_t timeout, uint32_t delay_between_polls)
//{
//	status_t write_status;
//	if(!modbusRequestFlag)
//	{
////		LPUART_WriteBlocking(LPUART1_PERIPHERAL, "w8\n", 3);
////	    uint8_t modbusRequest[8] = {0x02,0x04,0x00,0x00,0x00,0x08,0xf1,0xff};
////	    uint8_t modbusRequest[8] = {0x02,0x04,0x00,0x00,0x00,0x26,0x71,0xe3};
////	    uint8_t modbusRequest[8] = {0x02,0x04,0x00,0x06,0x00,0x02,0x91,0xf9};
//	    uint8_t modbusRequest[8] = {0x02,0x04,0x00,0x04,0x00,0x04,0xB0,0x3B};
//	    write_status = LPUART_WriteBlocking(LPUART_BASE, modbusRequest, 8);
//	    if(write_status == kStatus_Success)
//	    {
////	    	LPUART_WriteBlocking(LPUART1_PERIPHERAL, "w9\n", 3);
//	    	modbusRequestFlag = true;
//	    }
//	}
//	if(write_status == kStatus_Success)
//	{
//		if(!delay2Completed)
//			Delay(timeout, &delay2Completed);
//		else
//		{
//			if(!modbusResponseFlag)
//			{
////				LPUART_WriteBlocking(LPUART1_PERIPHERAL, "w10\n", 4);
////				ACMeterComm = true;
////				status_t read_status = LPUART_ReadBlocking(LPUART_BASE, &receiveBuffer[0], 21);
////				status_t read_status = LPUART_ReadBlocking(LPUART_BASE, &receiveBuffer[0], 81);
//        		status_t read_status = LPUART_ReadBlocking(LPUART_BASE, &receiveBuffer[0], 13);
//        		if(read_status == kStatus_Success)
//        		{
////        			dcmetercommflag = 1;
////        			LPUART_WriteBlocking(LPUART1_PERIPHERAL, "w11\n", 4);
//        			if(receiveBuffer[0] == 0x02 && receiveBuffer[1] == 0x04 && receiveBuffer[2] == 0x08)
//					{
//        				dcmetercommflag = 1;
//        				dcmetercommfailure = 0;
////        				LPUART_WriteBlocking(debuggingLPUART, "DC\n", 3);
//        				display("DC\n\r", 4);
////        				for(int j=0; j<15; j++)
////        				{
////        					for(int i=0; i<10;i++)
////        						beforepoint[j][i] = 0;
////        					afterpoint[j] = 0;
////        				}
////        				LPUART_WriteBlocking(LPUART1_PERIPHERAL, "\n", 1);
//
//        				param[12] = byte2float(&receiveBuffer[7], true);	//DC Import Energy
//        				param[14] = byte2float(&receiveBuffer[3], true);	//DC power
////        				param[12] = byte2float(&receiveBuffer[3], true);		//VDC
////        				param[13] = byte2float(&receiveBuffer[7], true);		//IDC
////        				param[14] = byte2float(&receiveBuffer[11], true);	//Power
////        				param[15] = byte2float(&receiveBuffer[15], true);	//Import Energy
////        				param[16] = byte2float(&receiveBuffer[23], true);	//Export Energy
////        				param[17] = byte2float(&receiveBuffer[63], true);	//Max Voltage
////        				param[18] = byte2float(&receiveBuffer[67], true);	//Min Voltage
////        				param[19] = byte2float(&receiveBuffer[71], true);	//Max Current
////        				param[20] = byte2float(&receiveBuffer[75], true);	//Min Current
//
////        				param[0] = byte2float(&receiveBuffer[3], true);		//VDC
////        				param[1] = byte2float(&receiveBuffer[7], true);		//IDC
////        				param[2] = byte2float(&receiveBuffer[11], true);	//Power
////        				param[3] = byte2float(&receiveBuffer[15], true);	//Import Energy
////        				param[4] = 0.00;
////        				param[5] = 0.00;
////        				param[6] = 0.00;
////        				param[7] = 0.00;
////        				param[8] = 0.00;
////        				param[9] = 0.00;
////        				param[10] = 0.00;
////        				param[11] = 0.00;
////        				param[12] = 0.00;
////        				param[13] = 0.00;
////        				ftoc(&param[0], 14);
////        				for(int i=0; i<14; i++)
////        				{
////        					LPUART_WriteBlocking(LPUART1_PERIPHERAL, &beforepoint[i][0], 10);
////        					LPUART_WriteBlocking(LPUART1_PERIPHERAL, &afterpoint[i], 1);
////        					LPUART_WriteBlocking(LPUART1_PERIPHERAL, "\n", 1);
////        				}
//					}
//        			else
//        			{
//        				if(!dcmetercommflag)
//        					dcmetercommcounter++;
//        				else if(dcmetercommflag)
//        					dcmetercommcounter = 0;
//        				if(dcmetercommcounter > 5)
//        				{
//        					dcmetercommfailure = 1;
//        					dcmetercommcounter = 0;
//        				}
//        				dcmetercommflag = 0;
//        			}
//        		}
//        		else
//        		{
//    				if(!dcmetercommflag)
//    					dcmetercommcounter++;
//    				else if(dcmetercommflag)
//    					dcmetercommcounter = 0;
//    				if(dcmetercommcounter > 5)
//    				{
//    					dcmetercommfailure = 1;
//    					dcmetercommcounter = 0;
//    				}
//    				dcmetercommflag = 0;
//        		}
//    			if(!modbusResponseFlag)
//    			{
//    				modbusResponseFlag = true;
//    			}
//			}
//			if(!delay3Completed)
//				Delay(delay_between_polls, &delay3Completed);
//			else
//			{
////				faultRead();
////				if(gpiointerruptflag == 1)
////				{
////					LPUART_WriteBlocking(LPUART1_PERIPHERAL, "IMD\n", 4);
////					gpiointerruptflag = 0;
////				}
////				else if(gpiointerruptflag == 2)
////				{
////					LPUART_WriteBlocking(LPUART1_PERIPHERAL, "GNDFAULT\n", 9);
////					gpiointerruptflag = 0;
////				}
////				else if(gpiointerruptflag == 3)
////				{
////					LPUART_WriteBlocking(LPUART1_PERIPHERAL, "EMERGENCY\n", 10);
////					gpiointerruptflag = 0;
////				}
////				else if(gpiointerruptflag == 4)
////				{
////					LPUART_WriteBlocking(LPUART1_PERIPHERAL, "DOORSWITCH\n", 11);
////					gpiointerruptflag = 0;
////				}
//				meter = false;
//				if(no_of_gun_var2 == 2)
//					ACMeterComm = 2;
//				else if(no_of_gun_var2 == 1)
//					ACMeterComm = 0;
////				LPUART_WriteBlocking(LPUART1_PERIPHERAL, "w13\n", 4);
//				for(uint8_t i=0; i<133; i++)
//					receiveBuffer[i] = 0;
//				modbusFlag = false;
//				modbusRequestFlag = false;
//				modbusResponseFlag = false;
//				delay2Completed = false;
//				delay3Completed = false;
////	            ACDCMeterflag = 1;
//	            CommSelection = 0;
////    		    BOARD_InitBootPeripherals();
////    		    flexcanenableinterrupts();
//				asm("nop");
//				asm("nop");
//				asm("nop");
//				asm("nop");
//			}
//		}
//	}
//	else
//	{
////		faultRead();
////		if(gpiointerruptflag == 1)
////		{
////			LPUART_WriteBlocking(LPUART1_PERIPHERAL, "IMD\n", 4);
////			gpiointerruptflag = 0;
////		}
////		else if(gpiointerruptflag == 2)
////		{
////			LPUART_WriteBlocking(LPUART1_PERIPHERAL, "GNDFAULT\n", 9);
////			gpiointerruptflag = 0;
////		}
////		else if(gpiointerruptflag == 3)
////		{
////			LPUART_WriteBlocking(LPUART1_PERIPHERAL, "EMERGENCY\n", 10);
////			gpiointerruptflag = 0;
////		}
////		else if(gpiointerruptflag == 4)
////		{
////			LPUART_WriteBlocking(LPUART1_PERIPHERAL, "DOORSWITCH\n", 11);
////			gpiointerruptflag = 0;
////		}
////		LPUART_WriteBlocking(LPUART1_PERIPHERAL, "w14\n", 4);
//		if(!dcmetercommflag)
//			dcmetercommcounter++;
//		else if(dcmetercommflag)
//			dcmetercommcounter = 0;
//		if(dcmetercommcounter > 5)
//		{
//			dcmetercommfailure = 1;
//			dcmetercommcounter = 0;
//		}
//		dcmetercommflag = 0;
//		meter = false;
//		if(no_of_gun_var2 == 2)
//			ACMeterComm = 2;
//		else if(no_of_gun_var2 == 1)
//			ACMeterComm = 0;
//		for(uint8_t i=0; i<133; i++)
//			receiveBuffer[i] = 0;
//		modbusFlag = false;
//		modbusRequestFlag = false;
//		modbusResponseFlag = false;
//		delay2Completed = false;
//		delay3Completed = false;
////        ACDCMeterflag = 1;
//        CommSelection = 0;
////	    BOARD_InitBootPeripherals();
////	    flexcanenableinterrupts();
//		asm("nop");
//		asm("nop");
//		asm("nop");
//		asm("nop");
//	}
//}


//void DC2EnergyMeter(uint32_t timeout, uint32_t delay_between_polls)
//{
//	status_t write_status;
//	if(!modbusRequestFlag)
//	{
//	    uint8_t modbusRequest[8] = {0x03,0x04,0x00,0x04,0x00,0x04,0xB1,0xEA};
//	    write_status = LPUART_WriteBlocking(LPUART_BASE, modbusRequest, 8);
//	    if(write_status == kStatus_Success)
//	    	modbusRequestFlag = true;
//	}
//	if(write_status == kStatus_Success)
//	{
//		if(!delay2Completed)
//			Delay(timeout, &delay2Completed);
//		else
//		{
//			if(!modbusResponseFlag)
//			{
//        		status_t read_status = LPUART_ReadBlocking(LPUART_BASE, &receiveBuffer[0], 13);
//        		if(read_status == kStatus_Success)
//        		{
//        			if(receiveBuffer[0] == 0x03 && receiveBuffer[1] == 0x04 && receiveBuffer[2] == 0x08)
//					{
//        				dc2metercommflag = 1;
//        				dc2metercommfailure = 0;
////        				LPUART_WriteBlocking(debuggingLPUART, "DC2\n", 3);
//        				display("DC2\n\r", 5);
//
//        				param[15] = byte2float(&receiveBuffer[7], true);	//DC Import Energy
//        				param[16] = byte2float(&receiveBuffer[3], true);	//DC power
////        				ftoc(&param[0], 14);
////        				for(int i=0; i<14; i++)
////        				{
////        					LPUART_WriteBlocking(LPUART1_PERIPHERAL, &beforepoint[i][0], 10);
////        					LPUART_WriteBlocking(LPUART1_PERIPHERAL, &afterpoint[i], 1);
////        					LPUART_WriteBlocking(LPUART1_PERIPHERAL, "\n", 1);
////        				}
//					}
//        			else
//        			{
//        				if(!dc2metercommflag)
//        					dc2metercommcounter++;
//        				else if(dc2metercommflag)
//        					dc2metercommcounter = 0;
//        				if(dc2metercommcounter > 5)
//        				{
//        					dc2metercommfailure = 1;
//        					dc2metercommcounter = 0;
//        				}
//        				dc2metercommflag = 0;
//        			}
//        		}
//        		else
//        		{
//    				if(!dc2metercommflag)
//    					dc2metercommcounter++;
//    				else if(dc2metercommflag)
//    					dc2metercommcounter = 0;
//    				if(dc2metercommcounter > 5)
//    				{
//    					dc2metercommfailure = 1;
//    					dc2metercommcounter = 0;
//    				}
//    				dc2metercommflag = 0;
//        		}
//    			if(!modbusResponseFlag)
//    				modbusResponseFlag = true;
//			}
//			if(!delay3Completed)
//				Delay(delay_between_polls, &delay3Completed);
//			else
//			{
//				meter = false;
//				ACMeterComm = 0;
//				for(uint8_t i=0; i<133; i++)
//					receiveBuffer[i] = 0;
//				modbusFlag = false;
//				modbusRequestFlag = false;
//				modbusResponseFlag = false;
//				delay2Completed = false;
//				delay3Completed = false;
//	            CommSelection = 0;
////    		    BOARD_InitBootPeripherals();
////    		    flexcanenableinterrupts();
//				asm("nop");
//				asm("nop");
//				asm("nop");
//				asm("nop");
//			}
//		}
//	}
//	else
//	{
//		if(!dc2metercommflag)
//			dc2metercommcounter++;
//		else if(dc2metercommflag)
//			dc2metercommcounter = 0;
//		if(dc2metercommcounter > 5)
//		{
//			dc2metercommfailure = 1;
//			dc2metercommcounter = 0;
//		}
//		dc2metercommflag = 0;
//		meter = false;
//		ACMeterComm = 0;
//		for(uint8_t i=0; i<133; i++)
//			receiveBuffer[i] = 0;
//		modbusFlag = false;
//		modbusRequestFlag = false;
//		modbusResponseFlag = false;
//		delay2Completed = false;
//		delay3Completed = false;
//        CommSelection = 0;
////	    BOARD_InitBootPeripherals();
////	    flexcanenableinterrupts();
//		asm("nop");
//		asm("nop");
//		asm("nop");
//		asm("nop");
//	}
//}

void ftoc(float *param, uint8_t size)
{
	uint32_t tenmultiples[] = {1,10,100,1000,10000,100000,1000000,10000000,100000000,1000000000};

	for(int j=0; j<size; j++)
	{
		if(param[j] >= 0.00 && param[j] < 1.00)
		{
			uint32_t integer = (uint32_t)param[j];
			afterpoint[j] = (uint8_t)((float)(param[j] - integer)*100);
		}
		else if(param[j] >= 1.00 && param[j] < 10.00)
	    {
	        uint32_t integer = (uint32_t)param[j];
	        afterpoint[j] = (uint8_t)((float)(param[j] - integer)*100);
	        for(int i=0;i>=0;i--)
	        {
	            beforepoint[j][9-i] = integer / tenmultiples[i];
	            integer = integer % tenmultiples[i];
	        }
	    }
	    else if(param[j] >= 10.00 && param[j] < 100.00)
	    {
	        uint32_t integer = (uint32_t)param[j];
	        afterpoint[j] = (uint8_t)((float)(param[j] - integer)*100);
	        for(int i=1;i>=0;i--)
	        {
	            beforepoint[j][9-i] = integer / tenmultiples[i];
	            integer = integer % tenmultiples[i];
	        }
	    }
	    else if(param[j] >= 100.00 && param[j] < 1000.00)
	    {
	        uint32_t integer = (uint32_t)param[j];
	        afterpoint[j] = (uint8_t)((float)(param[j] - integer)*100);
	        for(int i=2;i>=0;i--)
	        {
	            beforepoint[j][9-i] = integer / tenmultiples[i];
	            integer = integer % tenmultiples[i];
	        }
	    }
	    else if(param[j] >= 1000.00 && param[j] < 10000.00)
	    {
	        uint32_t integer = (uint32_t)param[j];
	        afterpoint[j] = (uint8_t)((float)(param[j] - integer)*100);
	        for(int i=3;i>=0;i--)
	        {
	            beforepoint[j][9-i] = integer / tenmultiples[i];
	            integer = integer % tenmultiples[i];
	        }
	    }
	    else if(param[j] >= 10000.00 && param[j] < 100000.00)
	    {
	    	uint32_t integer = (uint32_t)param[j];
	        afterpoint[j] = (uint8_t)((float)(param[j] - integer)*100);
	        for(int i=4;i>=0;i--)
	        {
	            beforepoint[j][9-i] = integer / tenmultiples[i];
	            integer = integer % tenmultiples[i];
	        }
	    }
	    else if(param[j] >= 100000.00 && param[j] < 1000000.00)
	    {
	    	uint32_t integer = (uint32_t)param[j];
	        afterpoint[j] = (uint8_t)((float)(param[j] - integer)*100);
	        for(int i=5;i>=0;i--)
	        {
	            beforepoint[j][9-i] = integer / tenmultiples[i];
	            integer = integer % tenmultiples[i];
	        }
	    }
	    else if(param[j] >= 1000000.00 && param[j] < 10000000.00)
	    {
	    	uint32_t integer = (uint32_t)param[j];
	        afterpoint[j] = (uint8_t)((float)(param[j] - integer)*100);
	        for(int i=6;i>=0;i--)
	        {
	            beforepoint[j][9-i] = integer / tenmultiples[i];
	            integer = integer % tenmultiples[i];
	        }
	    }
	    else if(param[j] >= 10000000.00 && param[j] < 100000000.00)
	    {
	    	uint32_t integer = (uint32_t)param[j];
	        afterpoint[j] = (uint8_t)((float)(param[j] - integer)*100);
	        for(int i=7;i>=0;i--)
	        {
	            beforepoint[j][9-i] = integer / tenmultiples[i];
	            integer = integer % tenmultiples[i];
	        }
	    }
	    else if(param[j] >= 100000000.00 && param[j] < 1000000000.00)
	    {
	    	uint32_t integer = (uint32_t)param[j];
	        afterpoint[j] = (uint8_t)((float)(param[j] - integer)*100);
	        for(int i=8;i>=0;i--)
	        {
	            beforepoint[j][9-i] = integer / tenmultiples[i];
	            integer = integer % tenmultiples[i];
	        }
	    }
	    else if(param[j] >= 1000000000.00 && param[j] < 10000000000.00)
	    {
	    	uint32_t integer = (uint32_t)param[j];
	        afterpoint[j] = (uint8_t)((float)(param[j] - integer)*100);
	        for(int i=9;i>=0;i--)
	        {
	            beforepoint[j][9-i] = integer / tenmultiples[i];
	            integer = integer % tenmultiples[i];
	        }
	    }
	}
}

////Formats the received byte array into float values
//float byte2float(uint8_t* data1, bool big_endian) {
//  uint8_t binaryvalue[32];
//  for(int i=0; i<8; i++){
//	  if(big_endian)
//		  binaryvalue[7-i] = (*data1 >> i) & 1;
//	  else
//		  binaryvalue[7-i] = (*(data1+2) >> i) & 1;
//  }
//  for(int i=0; i<8; i++){
//	  if(big_endian)
//		  binaryvalue[15-i] = (*(data1+1) >> i) & 1;
//	  else
//		  binaryvalue[15-i] = (*(data1+3) >> i) & 1;
//  }
//  for(int i=0; i<8; i++){
//	  if(big_endian)
//		  binaryvalue[23-i] = (*(data1+2) >> i) & 1;
//	  else
//		  binaryvalue[23-i] = (*data1 >> i) & 1;
//  }
//  for(int i=0; i<8; i++){
//	  if(big_endian)
//		  binaryvalue[31-i] = (*(data1+3) >> i) & 1;
//	  else
//		  binaryvalue[31-i] = (*(data1+1) >> i) & 1;
//  }
//  uint8_t signedvalue = binaryvalue[0];
//  uint8_t expo[8];
//  for(int i=1; i<9; i++)
//    expo[i-1] = binaryvalue[i];
//  int exponential = 0;
//  for(int i=7; i>=0; i--)
//    exponential = exponential + pow(2,7-i) * expo[i];
//  exponential = exponential - 127;
//  uint8_t mantisa[24];
//  mantisa[0] = 1;
//  for(int i=9; i<32; i++)
//    mantisa[i-8] = binaryvalue[i];
//  float value = 0;
//  for(int i=0; i<24; i++){
//    value = value + pow(2,exponential) * mantisa[i];
//    exponential = exponential - 1;
//  }
//  if(signedvalue == 0)
//    value = value * 1;
//  else if(signedvalue == 1)
//    value = value * (-1);
//  return value;
//}
