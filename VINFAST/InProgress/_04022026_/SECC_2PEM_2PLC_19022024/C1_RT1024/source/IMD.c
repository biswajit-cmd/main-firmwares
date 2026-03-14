/*
 * IMD.c
 *
 *  Created on: 12-Jul-2024
 *      Author: Administrator
 */

#include <IMD.h>

uint16_t relay_delayms_configure[2] = {20,20};
uint32_t threshold_resistance[4] = {2000, 2000, 2000, 2000};
bool imdRXflag = false;
bool IMDCommfailure = 1;

volatile bool rx5BufferEmpty            	= true;
volatile bool tx5BufferFull             	= true;
volatile bool tx5OnGoing                 	= false;
volatile bool rx5OnGoing                 	= false;

void IMD_interrupt_callback_function(LPUART_Type *base, lpuart_handle_t *handle, status_t status, void *userData)
{
    if (kStatus_LPUART_TxIdle == status)
    {
        tx5BufferFull = false;
//        imdTXflag = 1;
    }
    if (kStatus_LPUART_RxIdle == status)
    {
        rx5BufferEmpty = false;
        imdRXflag = 1;
    }
}

void IMD_REQUEST_FUNCTION(uint8_t *modbusRequest, uint8_t *IMDrequestlength)
{
	if(IMD_type == IMD_RS485_CHINESE)
	{
		if(IMD_message_selection == 0)
		{
			*(modbusRequest+0) = 0x01; *(modbusRequest+1) = 0x06; *(modbusRequest+2) = 0x01; *(modbusRequest+3) = 0x02;
			*(modbusRequest+4) = 0x00; *(modbusRequest+5) = 0x11; *(modbusRequest+6) = 0xe9; *(modbusRequest+7) = 0xfa;
			*IMDrequestlength = 8;
		}
		else if(IMD_message_selection == 1)
		{
			*(modbusRequest+0) = 0x01; *(modbusRequest+1) = 0x03; *(modbusRequest+2) = 0x00; *(modbusRequest+3) = 0x10;
			*(modbusRequest+4) = 0x00; *(modbusRequest+5) = 0x09; *(modbusRequest+6) = 0x84; *(modbusRequest+7) = 0x09;
			*IMDrequestlength = 8;
		}
		else if(IMD_message_selection == 2)
		{
			*(modbusRequest+0) = 0x01; *(modbusRequest+1) = 0x03; *(modbusRequest+2) = 0x00; *(modbusRequest+3) = 0x1b;
			*(modbusRequest+4) = 0x00; *(modbusRequest+5) = 0x06; *(modbusRequest+6) = 0xB5; *(modbusRequest+7) = 0xcf;
			*IMDrequestlength = 8;
		}
		if(no_of_guns >= DUAL_GUN)
		{
			if(IMD_message_selection == 3)
			{
				*(modbusRequest+0) = 0x02; *(modbusRequest+1) = 0x06; *(modbusRequest+2) = 0x01; *(modbusRequest+3) = 0x02;
				*(modbusRequest+4) = 0x00; *(modbusRequest+5) = 0x11; *(modbusRequest+6) = 0xe9; *(modbusRequest+7) = 0xc9;
				*IMDrequestlength = 8;
			}
			else if(IMD_message_selection == 4)
			{
				*(modbusRequest+0) = 0x02; *(modbusRequest+1) = 0x03; *(modbusRequest+2) = 0x00; *(modbusRequest+3) = 0x10;
				*(modbusRequest+4) = 0x00; *(modbusRequest+5) = 0x09; *(modbusRequest+6) = 0x84; *(modbusRequest+7) = 0x3a;
				*IMDrequestlength = 8;
			}
			else if(IMD_message_selection == 5)
			{
				*(modbusRequest+0) = 0x02; *(modbusRequest+1) = 0x03; *(modbusRequest+2) = 0x00; *(modbusRequest+3) = 0x1b;
				*(modbusRequest+4) = 0x00; *(modbusRequest+5) = 0x06; *(modbusRequest+6) = 0xB5; *(modbusRequest+7) = 0xfc;
				*IMDrequestlength = 8;
			}
		}
		if(no_of_guns >= TRIPLE_GUN)
		{
			if(IMD_message_selection == 6)
			{
				*(modbusRequest+0) = 0x03; *(modbusRequest+1) = 0x06; *(modbusRequest+2) = 0x01; *(modbusRequest+3) = 0x02;
				*(modbusRequest+4) = 0x00; *(modbusRequest+5) = 0x11; *(modbusRequest+6) = 0xe8; *(modbusRequest+7) = 0x18;
				*IMDrequestlength = 8;
			}
			else if(IMD_message_selection == 7)
			{
				*(modbusRequest+0) = 0x03; *(modbusRequest+1) = 0x03; *(modbusRequest+2) = 0x00; *(modbusRequest+3) = 0x10;
				*(modbusRequest+4) = 0x00; *(modbusRequest+5) = 0x09; *(modbusRequest+6) = 0x85; *(modbusRequest+7) = 0xEB;
				*IMDrequestlength = 8;
			}
			else if(IMD_message_selection == 8)
			{
				*(modbusRequest+0) = 0x03; *(modbusRequest+1) = 0x03; *(modbusRequest+2) = 0x00; *(modbusRequest+3) = 0x1b;
				*(modbusRequest+4) = 0x00; *(modbusRequest+5) = 0x06; *(modbusRequest+6) = 0xB4; *(modbusRequest+7) = 0x2D;
				*IMDrequestlength = 8;
			}
		}
		if(no_of_guns >= QUADRUPLE_GUN)
		{
			if(IMD_message_selection == 9)
			{
				*(modbusRequest+0) = 0x04; *(modbusRequest+1) = 0x06; *(modbusRequest+2) = 0x01; *(modbusRequest+3) = 0x02;
				*(modbusRequest+4) = 0x00; *(modbusRequest+5) = 0x11; *(modbusRequest+6) = 0xe9; *(modbusRequest+7) = 0xAF;
				*IMDrequestlength = 8;
			}
			else if(IMD_message_selection == 10)
			{
				*(modbusRequest+0) = 0x04; *(modbusRequest+1) = 0x03; *(modbusRequest+2) = 0x00; *(modbusRequest+3) = 0x10;
				*(modbusRequest+4) = 0x00; *(modbusRequest+5) = 0x09; *(modbusRequest+6) = 0x84; *(modbusRequest+7) = 0x5C;
				*IMDrequestlength = 8;
			}
			else if(IMD_message_selection == 11)
			{
				*(modbusRequest+0) = 0x04; *(modbusRequest+1) = 0x03; *(modbusRequest+2) = 0x00; *(modbusRequest+3) = 0x1b;
				*(modbusRequest+4) = 0x00; *(modbusRequest+5) = 0x06; *(modbusRequest+6) = 0xB5; *(modbusRequest+7) = 0x9A;
				*IMDrequestlength = 8;
			}
		}
	}
	else if(IMD_type == IMD_RS485_BACANCY)
	{
		if(IMD_message_selection == 0)
		{
			*(modbusRequest+0) = 0x01; *(modbusRequest+1) = 0x10; *(modbusRequest+2) = 0x00; *(modbusRequest+3) = 0x00;
			*(modbusRequest+4) = 0x00; *(modbusRequest+5) = 0x05; *(modbusRequest+6) = 0x0a;
			for(uint8_t i = 0; i<2; i++)
			{
				*(modbusRequest + 7 + 4*i) = (uint8_t)(threshold_resistance[i] >> MSW_MSB_SHIFT);
				*(modbusRequest + 8 + 4*i) = (uint8_t)(threshold_resistance[i] >> MSW_LSB_SHIFT);
				*(modbusRequest + 9 + 4*i) = (uint8_t)(threshold_resistance[i] >> LSW_MSB_SHIFT);
				*(modbusRequest + 10 + 4*i) = (uint8_t)(threshold_resistance[i] >> LSW_LSB_SHIFT);
			}
			*(modbusRequest+15) = (uint8_t)(relay_delayms_configure[0] >> LSW_MSB_SHIFT);
			*(modbusRequest+16) = (uint8_t)(relay_delayms_configure[0] >> LSW_LSB_SHIFT);
			calculate_CRC(&(*(modbusRequest+17)), &(*(modbusRequest+0)), 17);
			*IMDrequestlength = 19;
		}
		else if(IMD_message_selection == 1)
		{
			*(modbusRequest+0) = 0x01; *(modbusRequest+1) = 0x03; *(modbusRequest+2) = 0x00; *(modbusRequest+3) = 0x05;
			*(modbusRequest+4) = 0x00; *(modbusRequest+5) = 0x0d; *(modbusRequest+6) = 0x94; *(modbusRequest+7) = 0x0e;
			*IMDrequestlength = 8;
		}
		if(no_of_guns >= TRIPLE_GUN)
		{
			if(IMD_message_selection == 3)
			{
				*(modbusRequest+0) = 0x02; *(modbusRequest+1) = 0x10; *(modbusRequest+2) = 0x00; *(modbusRequest+3) = 0x00;
				*(modbusRequest+4) = 0x00; *(modbusRequest+5) = 0x05; *(modbusRequest+6) = 0x0a;
				for(uint8_t i = 0; i<2; i++)
				{
					*(modbusRequest + 7 + 4*i) = (uint8_t)(threshold_resistance[2*i+2] >> MSW_MSB_SHIFT);
					*(modbusRequest + 8 + 4*i) = (uint8_t)(threshold_resistance[2*i+2] >> MSW_LSB_SHIFT);
					*(modbusRequest + 9 + 4*i) = (uint8_t)(threshold_resistance[2*i+2] >> LSW_MSB_SHIFT);
					*(modbusRequest + 10 + 4*i) = (uint8_t)(threshold_resistance[2*i+2] >> LSW_LSB_SHIFT);
				}
				*(modbusRequest+15) = (uint8_t)(relay_delayms_configure[1] >> LSW_MSB_SHIFT);
				*(modbusRequest+16) = (uint8_t)(relay_delayms_configure[1] >> LSW_LSB_SHIFT);
				calculate_CRC(&(*(modbusRequest+17)), &(*(modbusRequest+0)), 17);
				*IMDrequestlength = 19;
			}
			else if(IMD_message_selection == 4)
			{
				*(modbusRequest+0) = 0x02; *(modbusRequest+1) = 0x03; *(modbusRequest+2) = 0x00; *(modbusRequest+3) = 0x05;
				*(modbusRequest+4) = 0x00; *(modbusRequest+5) = 0x0D; *(modbusRequest+6) = 0x94; *(modbusRequest+7) = 0x3D;
				*IMDrequestlength = 8;
			}
		}
	}
	else if(IMD_type == IMD_RS485_BELECTRIQ)
	{

	}
}

void IMDfunc()
{
	static uint8_t modbusRequest[20] = {0x00};
	static uint8_t IMDrequestlength = 0;
	if(!tx5OnGoing)
	{
		tx5OnGoing = true;
		IMD_REQUEST_FUNCTION(&modbusRequest[0], &IMDrequestlength);
		/* SlaveID = modbusRequest[0] 												=> 1 byte
		 * FunctionCode = modbusRequest[1] 											=> 1 byte
		 * starting register address = modbusRequest[2] * 256 + modbusRequest[3]	=> 2 bytes
		 * quantity of registers = modbusRequest[4] * 256 + modbusRequest[5]		=> 2 bytes
		 * request CRC low byte														=> 1 byte
		 * request CRC high byte													=> 1 byte
		 * Total modbusRequest array size = no. of bytes of SlaveID + no. of bytes of FunctionCode + no. of bytes of starting register address + no. of bytes of quantity of registers + no. of bytes of CRC
		 * = 1 + 1 + 2 + 2 + 1 + 1 = 8 bytes
		 * */
		LPUART5_txTransfer.data = &modbusRequest[0];
	    LPUART5_txTransfer.dataSize = (size_t)IMDrequestlength;
	    status_t write_status = LPUART_TransferSendNonBlocking(LPUART5_PERIPHERAL, &LPUART5_handle, &LPUART5_txTransfer);
	}
	if(tx5OnGoing && !tx5BufferFull)
	{
		if(!rx5OnGoing)
		{
			rx5OnGoing = true;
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
			delayflag = false;
			delay31Completed = false;
			LPUART5_rxTransfer.data = &LPUART5_rxBuffer[0];
			if(IMD_type == IMD_RS485_CHINESE)
			{
				if(IMD_message_selection == 0 || IMD_message_selection == 3 || IMD_message_selection == 6 || IMD_message_selection == 9)
					LPUART5_rxTransfer.dataSize = 8;
				else if(IMD_message_selection>=1)
					LPUART5_rxTransfer.dataSize = 2 * modbusRequest[5] + 5;
			}
			else if(IMD_type == IMD_RS485_BACANCY)
			{
				if(IMD_message_selection == 0 || IMD_message_selection == 3)
					LPUART5_rxTransfer.dataSize = 8;
				else if(IMD_message_selection==1 || IMD_message_selection == 4)
					LPUART5_rxTransfer.dataSize = 2 * modbusRequest[5] + 5;
			}
			else if(IMD_type == IMD_RS485_BELECTRIQ)
			{

			}
			status_t read_status = LPUART_TransferReceiveNonBlocking(LPUART5_PERIPHERAL, &LPUART5_handle, &LPUART5_rxTransfer, NULL);
		}
		if(rx5OnGoing && !rx5BufferEmpty)
		{
			imdRXflag = 0;
			delayflag = false;
			delay34Completed = false;
			tx5OnGoing = false;
			tx5BufferFull = true;
			rx5OnGoing = false;
			rx5BufferEmpty = true;
			module_plc_communication_flag = 1;
			last_CommSelection = CommSelection;
//			firsttimeenter = 1;
//			CommSelection = 1;

			display("IMD_RES: ", 9);
			displaydecimaldata8bit(&LPUART5_rxBuffer[0], LPUART5_rxTransfer.dataSize);
			display("\r\n", 2);

			if(IMD_message_selection == 0 || IMD_message_selection == 3 || IMD_message_selection == 6 || IMD_message_selection == 9)
			{
				for(int i=0; i<10; i++)
				{
					if(i<=2 && LPUART5_rxBuffer[i] == modbusRequest[0] && LPUART5_rxBuffer[i+1] == modbusRequest[1] && LPUART5_rxBuffer[i+3] == modbusRequest[3] && LPUART5_rxBuffer[i+5] == modbusRequest[5])
					{
						IMDcomm = 1;
						IMDCommfailure = 0;
						break;
					}
					else if(i>2 && i<=4 && LPUART5_rxBuffer[i] == modbusRequest[0] && LPUART5_rxBuffer[i+1] == modbusRequest[1] && LPUART5_rxBuffer[i+3] == modbusRequest[3] && LPUART5_rxBuffer[i-3] == modbusRequest[5])
					{
						IMDcomm = 1;
						IMDCommfailure = 0;
						break;
					}
					else if(i>4 && i<=6 && LPUART5_rxBuffer[i] == modbusRequest[0] && LPUART5_rxBuffer[i+1] == modbusRequest[1] && LPUART5_rxBuffer[i-5] == modbusRequest[3] && LPUART5_rxBuffer[i-3] == modbusRequest[5])
					{
						IMDcomm = 1;
						IMDCommfailure = 0;
						break;
					}
					else if(i==7 && LPUART5_rxBuffer[i] == modbusRequest[0] && LPUART5_rxBuffer[i-7] == modbusRequest[1] && LPUART5_rxBuffer[i-5] == modbusRequest[3] && LPUART5_rxBuffer[i-3] == modbusRequest[5])
					{
						IMDcomm = 1;
						IMDCommfailure = 0;
						break;
					}
				}
			}
			else if(IMD_message_selection >= 1 && IMD_message_selection != 3 && IMD_message_selection != 6 && IMD_message_selection != 9)
			{
				for(int i=0; i<10; i++)
				{
					if(LPUART5_rxBuffer[i] == modbusRequest[0] && LPUART5_rxBuffer[i+1] == modbusRequest[1] && LPUART5_rxBuffer[i+2] == 2*modbusRequest[5])
					{
						if(IMD_type == IMD_RS485_CHINESE)
						{
							switch(IMD_message_selection)
							{
								case 1:
									imd_dc_voltage_sensed[0] = (LPUART5_rxBuffer[i+3]*256+LPUART5_rxBuffer[i+4]) * imd_dc_voltage_resolution;
									total_insulation_resistance[0] = (LPUART5_rxBuffer[i+5]*256+LPUART5_rxBuffer[i+6]);
									positive_insulation_resistance[0] = (LPUART5_rxBuffer[i+7]*256+LPUART5_rxBuffer[i+8]);
									negetive_insulation_resistance[0] = (LPUART5_rxBuffer[i+9]*256+LPUART5_rxBuffer[i+10]);
									break;
								case 2:
									IO_Status[0] = LPUART5_rxBuffer[i+4];
									break;
								case 4:
									imd_dc_voltage_sensed[1] = (LPUART5_rxBuffer[i+3]*256+LPUART5_rxBuffer[i+4]) * imd_dc_voltage_resolution;
									total_insulation_resistance[1] = (LPUART5_rxBuffer[i+5]*256+LPUART5_rxBuffer[i+6]);
									positive_insulation_resistance[1] = (LPUART5_rxBuffer[i+7]*256+LPUART5_rxBuffer[i+8]);
									negetive_insulation_resistance[1] = (LPUART5_rxBuffer[i+9]*256+LPUART5_rxBuffer[i+10]);
									break;
								case 5:
									IO_Status[1] = LPUART5_rxBuffer[i+4];
								case 7:
									imd_dc_voltage_sensed[2] = (LPUART5_rxBuffer[i+3]*256+LPUART5_rxBuffer[i+4]) * imd_dc_voltage_resolution;
									total_insulation_resistance[2] = (LPUART5_rxBuffer[i+5]*256+LPUART5_rxBuffer[i+6]);
									positive_insulation_resistance[2] = (LPUART5_rxBuffer[i+7]*256+LPUART5_rxBuffer[i+8]);
									negetive_insulation_resistance[2] = (LPUART5_rxBuffer[i+9]*256+LPUART5_rxBuffer[i+10]);
									break;
								case 8:
									IO_Status[2] = LPUART5_rxBuffer[i+4];
								case 10:
									imd_dc_voltage_sensed[3] = (LPUART5_rxBuffer[i+3]*256+LPUART5_rxBuffer[i+4]) * imd_dc_voltage_resolution;
									total_insulation_resistance[3] = (LPUART5_rxBuffer[i+5]*256+LPUART5_rxBuffer[i+6]);
									positive_insulation_resistance[3] = (LPUART5_rxBuffer[i+7]*256+LPUART5_rxBuffer[i+8]);
									negetive_insulation_resistance[3] = (LPUART5_rxBuffer[i+9]*256+LPUART5_rxBuffer[i+10]);
									break;
								case 11:
									IO_Status[3] = LPUART5_rxBuffer[i+4];
									break;
								default:
									break;
							}
						}
						else if(IMD_type == IMD_RS485_BACANCY)
						{
							if(IMD_message_selection == 1)
							{
								positive_insulation_resistance[0] = LPUART5_rxBuffer[i+3]*16777216+LPUART5_rxBuffer[i+4]*65536+LPUART5_rxBuffer[i+5]*256+LPUART5_rxBuffer[i+6];
								negetive_insulation_resistance[0] = LPUART5_rxBuffer[i+7]*16777216+LPUART5_rxBuffer[i+8]*65536+LPUART5_rxBuffer[i+9]*256+LPUART5_rxBuffer[i+10];
								positive_insulation_resistance[1] = LPUART5_rxBuffer[i+11]*16777216+LPUART5_rxBuffer[i+12]*65536+LPUART5_rxBuffer[i+13]*256+LPUART5_rxBuffer[i+14];
								negetive_insulation_resistance[1] = LPUART5_rxBuffer[i+15]*16777216+LPUART5_rxBuffer[i+16]*65536+LPUART5_rxBuffer[i+17]*256+LPUART5_rxBuffer[i+18];
							}
							else if(IMD_message_selection == 4)
							{
								positive_insulation_resistance[2] = LPUART5_rxBuffer[i+3]*16777216+LPUART5_rxBuffer[i+4]*65536+LPUART5_rxBuffer[i+5]*256+LPUART5_rxBuffer[i+6];
								negetive_insulation_resistance[2] = LPUART5_rxBuffer[i+7]*16777216+LPUART5_rxBuffer[i+8]*65536+LPUART5_rxBuffer[i+9]*256+LPUART5_rxBuffer[i+10];
								positive_insulation_resistance[3] = LPUART5_rxBuffer[i+11]*16777216+LPUART5_rxBuffer[i+12]*65536+LPUART5_rxBuffer[i+13]*256+LPUART5_rxBuffer[i+14];
								negetive_insulation_resistance[3] = LPUART5_rxBuffer[i+15]*16777216+LPUART5_rxBuffer[i+16]*65536+LPUART5_rxBuffer[i+17]*256+LPUART5_rxBuffer[i+18];
							}
						}
						else if(IMD_type == IMD_RS485_BELECTRIQ)
						{

						}
						IMDcomm = 1;
						IMDCommfailure = 0;
						display("IMD0_PIR: ", 10);
						displaydecimaldata32bit(&positive_insulation_resistance[0], 1);
						display("\r\n", 2);
						display("IMD1_PIR: ", 10);
						displaydecimaldata32bit(&positive_insulation_resistance[1], 1);
						display("\r\n", 2);
						display("IMD0_NIR: ", 10);
						displaydecimaldata32bit(&negetive_insulation_resistance[0], 1);
						display("\r\n", 2);
						display("IMD1_NIR: ", 10);
						displaydecimaldata32bit(&negetive_insulation_resistance[1], 1);
						display("\r\n", 2);
						break;
					}
				}
			}
			IMD_message_sequence();
		}
		else if(rx5BufferEmpty)
		{
			delayfunction_IMD(false, &modbusRequest[0]);
		}
	}
	else if(tx5BufferFull)
	{
		delayfunction_IMD(true, &modbusRequest[0]);
	}
}

void delayfunction_IMD(bool transmit, uint8_t *modbusRequest)
{
	if(transmit)
	{
		if(!delay31Completed)
			Delay(100000, &delay31Completed);
		else
		{
			WDOG_Refresh(WDOG1);
			delay31Completed = false;

//			delay6flag = false;
			tx5OnGoing = false;
			tx5BufferFull = true;
			rx5OnGoing = false;
			rx5BufferEmpty = true;
			module_plc_communication_flag = 1;
			last_CommSelection = CommSelection;
//			CommSelection = 1;
//			firsttimeenter = 1;
			for(int i=0; i<20; i++)
				*(modbusRequest+i) = 0;
			IMD_message_sequence();
		}
	}
	else
	{
		if(!imdRXflag)
		{
			if(!delay34Completed)
				Delay(100000, &delay34Completed);
			else
			{
				WDOG_Refresh(WDOG1);
				delay34Completed = false;
				imdRXflag = 0;

//				delay6flag = false;
				tx5OnGoing = false;
				tx5BufferFull = true;
				rx5OnGoing = false;
				rx5BufferEmpty = true;
				module_plc_communication_flag = 1;
				last_CommSelection = CommSelection;
//				CommSelection = 1;
//				firsttimeenter = 1;
				for(int i=0; i<20; i++)
					*(modbusRequest+i) = 0;
				IMD_message_sequence();
			}
		}
	}
}

void IMD_message_sequence()
{
	if(IMD_type == IMD_RS485_CHINESE)
	{
	if(IMD_message_selection == 0)
	{
		IMD_message_selection = 1;					//..................IMD_message_selection = 1 :- DC bus voltage, Insulation resistance total, DC+, DC- GUN1................
	}
	else if(IMD_message_selection == 1)
	{
		IMD_message_selection = 2;					//..................IMD_message_selection = 2 :- Insulation monitoring configuration check	GUN1............................
	}
	else if(IMD_message_selection == 2)
	{
		if(IO_Status[0] == 0x04 || IO_Status[0] == 0x06 || IO_Status[0] == 0x84 || IO_Status[0] == 0x86)
		{
			IMD_message_selection = 1;
		}
		else
		{
			IMD_message_selection = 0;				//..................IMD_message_selection = 0 :- Turn ON Insulation monitoring	GUN1..........................................
		}
		if(no_of_guns >= DUAL_GUN)
		{
			if(IO_Status[1] == 0x04 || IO_Status[1] == 0x06 || IO_Status[1] == 0x84 || IO_Status[1] == 0x86)
			{
				IMD_message_selection = 4;			//..................IMD_message_selection = 4 :- DC bus voltage, Insulation resistance total, DC+, DC- GUN2................
			}
			else
			{
				IMD_message_selection = 3;			//..................IMD_message_selection = 3 :- Turn ON Insulation monitoring	GUN2..........................................
			}
		}
	}
	else if(IMD_message_selection == 3)
	{
		IMD_message_selection = 4;
	}
	else if(IMD_message_selection == 4)
	{
		IMD_message_selection = 5;					//..................IMD_message_selection = 5 :- Insulation monitoring configuration check	GUN2............................
	}
	else if(IMD_message_selection == 5)
	{
		if(IO_Status[0] == 0x04 || IO_Status[0] == 0x06 || IO_Status[0] == 0x84 || IO_Status[0] == 0x86)
		{
			IMD_message_selection = 1;
		}
		else
		{
			IMD_message_selection = 0;
		}
		if(no_of_guns >= TRIPLE_GUN)
		{
			if(IO_Status[2] == 0x04 || IO_Status[2] == 0x06 || IO_Status[2] == 0x84 || IO_Status[2] == 0x86)
			{
				IMD_message_selection = 7;			//..................IMD_message_selection = 7 :- DC bus voltage, Insulation resistance total, DC+, DC- GUN3................
			}
			else
			{
				IMD_message_selection = 6;			//..................IMD_message_selection = 6 :- Turn ON Insulation monitoring	GUN3..........................................
			}
		}
	}
	else if(IMD_message_selection == 6)
	{
		IMD_message_selection = 7;
	}
	else if(IMD_message_selection == 7)
	{
		IMD_message_selection = 8;					//..................IMD_message_selection = 8 :- Insulation monitoring configuration check	GUN3............................
	}
	else if(IMD_message_selection == 8)
	{
		if(IO_Status[0] == 0x04 || IO_Status[0] == 0x06 || IO_Status[0] == 0x84 || IO_Status[0] == 0x86)
		{
			IMD_message_selection = 1;
		}
		else
		{
			IMD_message_selection = 0;
		}
		if(no_of_guns >= QUADRUPLE_GUN)
		{
			if(IO_Status[3] == 0x04 || IO_Status[3] == 0x06 || IO_Status[3] == 0x84 || IO_Status[3] == 0x86)
			{
				IMD_message_selection = 10;			//..................IMD_message_selection = 10 :- DC bus voltage, Insulation resistance total, DC+, DC- GUN4................
			}
			else
			{
				IMD_message_selection = 9;			//..................IMD_message_selection = 9 :- Turn ON Insulation monitoring	GUN4..........................................
			}
		}
	}
	else if(IMD_message_selection == 9)
	{
		IMD_message_selection = 10;
	}
	else if(IMD_message_selection == 10)
	{
		IMD_message_selection = 11;					//..................IMD_message_selection = 11 :- Insulation monitoring configuration check	GUN4............................
	}
	else if(IMD_message_selection == 11)
	{
		if(IO_Status[0] == 0x04 || IO_Status[0] == 0x06 || IO_Status[0] == 0x84 || IO_Status[0] == 0x86)
		{
			IMD_message_selection = 1;
		}
		else
		{
			IMD_message_selection = 0;
		}
	}

	IMD_Comm_Test();

	}
	else if(IMD_type == IMD_RS485_BACANCY)
	{
		if(IMD_message_selection == 0)
		{
			IMD_message_selection = 1;					//..................IMD_message_selection = 1 :- Insulation resistance DC+, DC-	GUN1................
		}
		else if(IMD_message_selection == 1)
		{
			if(no_of_guns >= TRIPLE_GUN)
				IMD_message_selection = 3;					//..................IMD_message_selection = 3 :- Threshold resistance and monitoring delay configure	GUN2............................
			else
				IMD_message_selection = 0;
		}
		else if(IMD_message_selection == 3)
		{
			IMD_message_selection = 4;					//..................IMD_message_selection = 4 :- Insulation resistance DC+, DC-	GUN2................
		}
		else if(IMD_message_selection == 4)
		{
			IMD_message_selection = 0;					//..................IMD_message_selection = 0 :- Threshold resistance and monitoring delay configure	GUN1............................
		}

		IMD_Comm_Test();
	}
	else if(IMD_type == IMD_RS485_BELECTRIQ)
	{

	}
}

void IMD_Comm_Test()
{
	if(!IMDcomm)
	{
		IMDcommcounter++;
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//					display("IMD_Counter\n\r", 13);
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//					displaydecimaldata8bit(&IMDcommcounter, 1);
//					display("\n\r", 2);
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
	}
	else if(IMDcomm)
		IMDcommcounter = 0;
	if(IMDcommcounter > 10)
	{
//					IMDcommfailure = 1;
		IMDcommcounter = 0;
//		RS485_bases_IMD_enabled = 0;
		IMDCommfailure = 1;
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
		display("IMD comm Fail\n\r", 15);
	}
	IMDcomm = 0;
}
