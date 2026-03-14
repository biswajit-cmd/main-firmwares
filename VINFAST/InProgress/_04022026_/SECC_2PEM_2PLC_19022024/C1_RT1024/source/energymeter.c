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
	switch(status)
	{
		case kStatus_LPUART_TxIdle:
			tx3BufferFull = false;
			meterTXflag = 1;
			break;
		case kStatus_LPUART_RxIdle:
			rx3BufferEmpty = false;
			meterRXflag = 1;
			break;
	}
//    if (kStatus_LPUART_TxIdle == status)
//    {
//        tx3BufferFull = false;
//        meterTXflag = 1;
//    }
//    if (kStatus_LPUART_RxIdle == status)
//    {
//        rx3BufferEmpty = false;
//        meterRXflag = 1;
//    }
}

void metercommfunc(uint8_t *meter_type)
{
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
			timeout_complete_flag[0] = 0;
			timeout_counter[0] = 0;
			timeout_flag[0] = 1;
		}
		if(timeout_complete_flag[0] == 1)
		{
			poll_flag[2] = 0;
			timeout_complete_flag[0] = 0;
			timeout_counter[0] = 0;
			timeout_flag[0] = 0;
						delay6flag = false;
						delay25Completed = false;
						tx3OnGoing = false;
						tx3BufferFull = true;
						rx3OnGoing = false;
						rx3BufferEmpty = true;
						module_plc_communication_flag = 1;
						last_CommSelection = CommSelection;
						WDOG_Refresh(WDOG1);
//						firsttimeenter = 1;
//						if(teraterm_control_enabled == 0 && METER_COMM_ENABLED && meter_disable_flag == 1)
//							meter = false;
						if(0 == *meter_type)
						{
							*meter_type = 1;

							if(!acmetercommflag)
							{
								acmetercommcounter++;
							}
							else if(acmetercommflag)
								acmetercommcounter = 0;
							if(acmetercommcounter > 10)
							{
								acmetercommfailure = 1;
								acmetercommcounter = 0;
								display("AC meter comm Fail:2\n\r", 22);
							}
							acmetercommflag = 0;
						}
						else if(1 == *meter_type)
						{
							if(no_of_guns == 1)
							{
								*meter_type = 0;
							}
							else if(no_of_guns == 2)
								*meter_type = 2;

							if(!dcmetercommflag)
							{
								dcmetercommcounter++;
//								if(GPIO_PinRead(GPIO2, 19) && chargeinfo.StateMachineState == 6)
//									startenergycounterflag[0] = 1;
//								if(!GPIO_PinRead(GPIO2, 19) && chargeinfo.StateMachineState > 6 && energy_calc_on_meterfault[0])
//								{
//									startenergycounterflag[0] = 0;
//									energy_calc_on_meterfault[0] = 0;
//									param[12] = param[12] + param[14] * (float)(energycounter[0] / (uint32_t)(3600 * 100000));
//									finalEnergy = param[12];
//								}
							}
							else if(dcmetercommflag)
								dcmetercommcounter = 0;
							if(dcmetercommcounter > 10)
							{
								dcmetercommfailure = 1;
//								if(energy_calc_on_meterfault[0])
//								{
//									startenergycounterflag[0] = 0;
//									energy_calc_on_meterfault[0] = 0;
//									param[12] = param[12] + param[14] * (float)(energycounter[0] / (uint32_t)(3600 * 100000));
//									finalEnergy = param[12];
//								}
								dcmetercommcounter = 0;
								display("DC meter comm Fail:2\n\r", 22);
							}
							dcmetercommflag = 0;
						}
						else if(2 == *meter_type)
						{
							*meter_type = 0;

							if(!dc2metercommflag)
							{
								dc2metercommcounter++;
//								if(GPIO_PinRead(GPIO2, 21) && chargeinfo_1.StateMachineState_1 == 6)
//									startenergycounterflag[1] = 1;
//								if(!GPIO_PinRead(GPIO2, 21) && chargeinfo_1.StateMachineState_1 > 6 && energy_calc_on_meterfault[1])
//								{
//									startenergycounterflag[1] = 0;
//									energy_calc_on_meterfault[1] = 0;
//									param[15] = param[15] + param[16] * (float)(energycounter[1] / (uint32_t)(3600 * 100000));
//									finalEnergy2 = param[15];
//								}
							}
							else if(dc2metercommflag)
								dc2metercommcounter = 0;
							if(dc2metercommcounter > 10)
							{
								dc2metercommfailure = 1;
//								if(energy_calc_on_meterfault[1])
//								{
//									startenergycounterflag[1] = 0;
//									energy_calc_on_meterfault[1] = 0;
//									param[15] = param[15] + param[16] * (float)(energycounter[1] / (uint32_t)(3600 * 100000));
//									finalEnergy2 = param[15];
//								}
								dc2metercommcounter = 0;
								display("DC2 meter comm Fail:2\n\r", 22);
							}
							dc2metercommflag = 0;

						}
						LPUART_TransferCreateHandle(LPUART3_PERIPHERAL, &LPUART3_handle, meter_callback_function, NULL);
		}
//		if(!delay25Completed)
//			Delay(500000, &delay25Completed);
//		else
//		{
//			delay6flag = false;
//			delay25Completed = false;
//			tx3OnGoing = false;
//			tx3BufferFull = true;
//			rx3OnGoing = false;
//			rx3BufferEmpty = true;
//			module_plc_communication_flag = 1;
//			last_CommSelection = CommSelection;
//			WDOG_Refresh(WDOG1);
//			firsttimeenter = 1;
//			if(teraterm_control_enabled == 0 && METER_COMM_ENABLED && meter_disable_flag == 1)
//				meter = false;
//			if(0 == *meter_type)
//			{
//				*meter_type = 1;
//
//				if(!acmetercommflag)
//				{
//					acmetercommcounter++;
//				}
//				else if(acmetercommflag)
//					acmetercommcounter = 0;
//				if(acmetercommcounter > 10)
//				{
//					acmetercommfailure = 1;
//					acmetercommcounter = 0;
//					display("AC meter comm Fail:2\n\r", 22);
//				}
//				acmetercommflag = 0;
//			}
//			else if(1 == *meter_type)
//			{
//				if(no_of_guns == 1)
//				{
//					*meter_type = 0;
//				}
//				else if(no_of_guns == 2)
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
//						finalEnergy = param[12];
//					}
//				}
//				else if(dcmetercommflag)
//					dcmetercommcounter = 0;
//				if(dcmetercommcounter > 10)
//				{
//					dcmetercommfailure = 1;
//					if(energy_calc_on_meterfault[0])
//					{
//						startenergycounterflag[0] = 0;
//						energy_calc_on_meterfault[0] = 0;
//						param[12] = param[12] + param[14] * (float)(energycounter[0] / (uint32_t)(3600 * 100000));
//						finalEnergy = param[12];
//					}
//					dcmetercommcounter = 0;
//					display("DC meter comm Fail:2\n\r", 22);
//				}
//				dcmetercommflag = 0;
//			}
//			else if(2 == *meter_type)
//			{
//				*meter_type = 0;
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
//						finalEnergy2 = param[15];
//					}
//				}
//				else if(dc2metercommflag)
//					dc2metercommcounter = 0;
//				if(dc2metercommcounter > 10)
//				{
//					dc2metercommfailure = 1;
//					if(energy_calc_on_meterfault[1])
//					{
//						startenergycounterflag[1] = 0;
//						energy_calc_on_meterfault[1] = 0;
//						param[15] = param[15] + param[16] * (float)(energycounter[1] / (uint32_t)(3600 * 100000));
//						finalEnergy2 = param[15];
//					}
//					dc2metercommcounter = 0;
//					display("DC2 meter comm Fail:2\n\r", 22);
//				}
//				dc2metercommflag = 0;
//
//			}
//			LPUART_TransferCreateHandle(LPUART3_PERIPHERAL, &LPUART3_handle, meter_callback_function, NULL);
//		}
		if(rx3OnGoing && !rx3BufferEmpty)
		{
			poll_flag[2] = 0;
			timeout_complete_flag[0] = 0;
			timeout_counter[0] = 0;
			timeout_flag[0] = 0;
			delay6flag = false;
			delayflag = false;
			delay25Completed = false;
			tx3OnGoing = false;
			tx3BufferFull = true;
			rx3OnGoing = false;
			rx3BufferEmpty = true;

			int i;
			for(i=0; i<20; i++)
			{
				if(LPUART3_rxBuffer[i] == modbusRequest[0] && LPUART3_rxBuffer[i+1] == modbusRequest[1] && LPUART3_rxBuffer[i+2] == 2 * modbusRequest[5])
				{

					if(0 == *meter_type)
					{

        				acmetercommflag = 1;
        				acmetercommcounter = 0;
        				acmetercommfailure = 0;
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
						}

					}
					else if(1 == *meter_type)
					{

        				dcmetercommflag = 1;
        				dcmetercommcounter = 0;
        				dcmetercommfailure = 0;
//        				startenergycounterflag[0] = 0;
//        				energy_calc_on_meterfault[0] = 1;
//        				energycounter[0] = 0;
        				display("DC\r\n", 4);

        				/*Both Rishabh and Elmeasure make have same addressing for import energy and power.*/
        				param[12] = UInt32_t2Float(&LPUART3_rxBuffer[i+7]) / 1000.0;	//DC Import Energy
        				param[14] = UInt32_t2Float(&LPUART3_rxBuffer[i+3]) / 1000.0;	//DC power
        				if(param[14] > evsedcmaxlimit.EVSEMaxPower && 10 >= fabs(param[14] - evsedcmaxlimit.EVSEMaxPower) / evsedcmaxlimit.EVSEMaxPower)
        					param[14] = evsedcmaxlimit.EVSEMaxPower;
					}
					else if(2 == *meter_type)
					{

        				dc2metercommflag = 1;
        				dc2metercommcounter = 0;
        				dc2metercommfailure = 0;
//        				startenergycounterflag[1] = 0;
//        				energy_calc_on_meterfault[1] = 1;
//        				energycounter[1] = 0;
        				display("DC2\n\r", 5);

        				param[15] = UInt32_t2Float(&LPUART3_rxBuffer[i+7]) / 1000.0;			//DC Import Energy
        				param[16] = UInt32_t2Float(&LPUART3_rxBuffer[i+3]) / 1000.0;			//DC power
        				if(param[16] > evsedcmaxlimit_1.EVSEMaxPower_1 && 10 >= fabs(param[16] - evsedcmaxlimit_1.EVSEMaxPower_1) / evsedcmaxlimit_1.EVSEMaxPower_1)
        					param[16] = evsedcmaxlimit_1.EVSEMaxPower_1;
					}

					break;
				}
			}
			if(i == 20 && 0 == *meter_type)
			{
				if(!acmetercommflag)
				{
					acmetercommcounter++;
				}
				else if(acmetercommflag)
					acmetercommcounter = 0;
				if(acmetercommcounter > 10)
				{
					acmetercommfailure = 1;
					acmetercommcounter = 0;
					display("AC meter comm Fail\n\r", 20);
				}
				acmetercommflag = 0;
			}
			else if(i == 20 && 1 == *meter_type)
			{
				if(!dcmetercommflag)
				{
					dcmetercommcounter++;
//					if(GPIO_PinRead(GPIO2, 19) && chargeinfo.StateMachineState == 6)
//						startenergycounterflag[0] = 1;
//					if(!GPIO_PinRead(GPIO2, 19) && chargeinfo.StateMachineState > 6 && energy_calc_on_meterfault[0])
//					{
//						startenergycounterflag[0] = 0;
//						energy_calc_on_meterfault[0] = 0;
//						param[12] = param[12] + param[14] * (float)(energycounter[0] / (uint32_t)(3600 * 100000));
//						finalEnergy = param[12];
//					}
				}
				else if(dcmetercommflag)
					dcmetercommcounter = 0;
				if(dcmetercommcounter > 10)
				{
					dcmetercommfailure = 1;
//					if(energy_calc_on_meterfault[0])
//					{
//						startenergycounterflag[0] = 0;
//						energy_calc_on_meterfault[0] = 0;
//						param[12] = param[12] + param[14] * (float)(energycounter[0] / (uint32_t)(3600 * 100000));
//						finalEnergy = param[12];
//					}
					dcmetercommcounter = 0;
					display("DC meter comm Fail\n\r", 20);
				}
				dcmetercommflag = 0;
			}
			else if(i == 20 && 2 == *meter_type)
			{
				if(!dc2metercommflag)
				{
					dc2metercommcounter++;
//					if(GPIO_PinRead(GPIO2, 21) && chargeinfo_1.StateMachineState_1 == 6)
//						startenergycounterflag[1] = 1;
//					if(!GPIO_PinRead(GPIO2, 21) && chargeinfo_1.StateMachineState_1 > 6 && energy_calc_on_meterfault[1])
//					{
//						startenergycounterflag[1] = 0;
//						energy_calc_on_meterfault[1] = 0;
//						param[15] = param[15] + param[16] * (float)(energycounter[1] / (uint32_t)(3600 * 100000));
//						finalEnergy2 = param[15];
//					}
				}
				else if(dc2metercommflag)
					dc2metercommcounter = 0;
				if(dc2metercommcounter > 10)
				{
					dc2metercommfailure = 1;
//					if(energy_calc_on_meterfault[1])
//					{
//						startenergycounterflag[1] = 0;
//						energy_calc_on_meterfault[1] = 0;
//						param[15] = param[15] + param[16] * (float)(energycounter[1] / (uint32_t)(3600 * 100000));
//						finalEnergy2 = param[15];
//					}
					dc2metercommcounter = 0;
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
				}
				else if(no_of_guns == 2)
					*meter_type = 2;
			}
			else if(2 == *meter_type)
			{
				*meter_type = 0;
			}
			module_plc_communication_flag = 1;
			last_CommSelection = CommSelection;
			WDOG_Refresh(WDOG1);
//			firsttimeenter = 1;
//			if(teraterm_control_enabled == 0 && METER_COMM_ENABLED && meter_disable_flag == 1)
//				meter = false;
			LPUART_TransferCreateHandle(LPUART3_PERIPHERAL, &LPUART3_handle, meter_callback_function, NULL);
		}
	}
}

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
