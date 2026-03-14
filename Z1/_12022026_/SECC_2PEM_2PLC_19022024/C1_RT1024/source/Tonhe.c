/*
 * Tonhe.c
 *
 *  Created on: 30-Mar-2024
 *      Author: Administrator
 */

#include "Tonhe.h"
#include "delay.h"
#include "CAN.h"
#include "PLC.h"

bool MODULE_NEXT_MESSAGE_TRANSFER_COMPLETE_FLAG = true;
uint8_t temparray[4] = {0};
uint32_t MODULE_COUNTER_FLAG3[16] = {0}, MODULE_COUNTER_FLAG4[16] = {0}, LAST_MODULE_COUNTER_FLAG4 = 0, MODULE_RECEIVED_COUNTER = 0;
uint8_t MODULE_TRANSMIT_FRAME[250] = {0};
uint16_t MODULE_TRANSMIT_FRAME_COUNTER = 0;
bool MODULE_CAN_TRANSFER_STOP = false;
bool MODULE_CAN_TRANSFER_COMPLETE_FLAG = false;
void TonheCommunication();
void MaxwellCommunication();
void voltage_current_update_func();
void module_start_stop_func();
void broadcastvsptp_func();
void display_func();
void display_func_maxwell();
void CAN_transmit();
void store_received_frame(uint8_t module_address, uint8_t PGN, bool endianess);
void CAN_frame(uint32_t id, uint8_t PGN, uint8_t idx, bool endianess, bool transmitflag, bool store_received_data);
uint32_t construct_messageID(uint8_t priority, uint8_t PGN, uint8_t target_address, uint8_t source_address);
void initialize_receive_buffer();
void initialize_receive_buffer_maxwell();
bool any_charging_module_ON();
float byte2float(uint8_t* data1, uint8_t big_endian);
uint8_t received_module_address = 1;
uint8_t received_PGN = CHARGING_MODULE_STATE;
uint8_t received_reg_val = SET_OUTPUT_VOLTAGE;
uint8_t received_datatype = RESPONSE_FLOATING_POINT_MAXWELL;
uint8_t received_errorcode = READ_RESPONSE_NORMAL_MAXWELL;
uint8_t idx = 0x01;
uint32_t id = 0x0803ffa0;
uint8_t module_current_address = MODULE_BROADCAST_ADDRESS;

uint8_t PGN = MODULE_START_STOP_BROADCAST;
bool messageType = BROADCAST;
uint8_t message_priority = PRIORITY_HIGHEST;

uint16_t reg_val = SET_OUTPUT_VOLTAGE;
bool set_output_voltage_broadcast = true;

//uint8_t PGN = MODULE_ADDRESS_SETTING_SPECIFIC;
//bool last_messageType = PTP;
//bool messageType = PTP;
//uint8_t message_priority = PRIORITY_SECOND_LOWEST;

bool commissueflag = 1;
M_C_1 charging_module_state[MODULE_MAX_ADDRESS];
M_C_2 start_stop_over_undervoltage_conf[MODULE_MAX_ADDRESS];
M_C_3 ac_info[MODULE_MAX_ADDRESS];
M_C_4 extended_fault_info[MODULE_MAX_ADDRESS];
C_M_1 module_start_stop_broadcast;
C_M_2 module_parameter_setting_broadcast;
C_M_4 input_mode_configuration;
C_M_12 address_setting_selection_broadcast;
C_M_23 module_address_setting_specific[MODULE_MAX_ADDRESS];
C_M_24 start_stop_over_undervoltage_Sett[MODULE_MAX_ADDRESS];
MAXWELL_DATA maxwell_parameter[MODULE_MAX_ADDRESS];
MAXWELL_DATA maxwell_parameter_broadcast;
MAXWELL_DATA maxwell_parameter_intragroup_broadcast[4];
uint32_t IEEEFLOAT2WORDCONVERSION(float parameter);
uint8_t group_no = 1, input_group_no = 0;
bool setaltitudeflag = 0;
bool setaddressmodeflag = 0;
bool setoutputovervoltageflag = 0;
bool setovervoltageresetflag = 0;
bool setovervoltageprotectionflag = 0;
bool setshortcircuitresetflag = 0;
bool firsttimechangetoPTP = 0;
bool group_no_set_once_flag = 0;
uint8_t no_of_times_groupno_set = 0;
bool INPUT_MODE_CONFIGURATION_BROADCAST_FLAG = 0;

void can_callback_function(CAN_Type *base, flexcan_handle_t *handle, status_t status, uint32_t result, void *userData)
{
	switch(status)
	{
		case kStatus_FLEXCAN_TxIdle:
			transmit_complete_flag = 1;
			if(moduleType == Maxwell)
				onetimeparametersetmaxwell();
			else if(moduleType == Tonhe)
				onetimeparametersettonhe();
			break;
		case kStatus_FLEXCAN_RxIdle:
			receive_complete_flag = 1;
			if(moduleType == Maxwell || moduleType == Belectriq)
			{
				timeout_counter[21] = 0;
				timeout_complete_flag[20] = 0;
				timeout_flag[15] = 0;
				delay2Completed = 0;
				delay2flag = 0;
				CAN_frame_maxwell(0, 0, 0, BIG_ENDIAN, false, true);
			}
			else if(moduleType == Tonhe)
				CAN_frame(0, 0, 0, LITTLE_ENDIAN, false, true);
			break;
		case kStatus_FLEXCAN_UnHandled:
			break;
		case kStatus_FLEXCAN_ErrorStatus:
			break;
		default:
			break;
	}
}

uint32_t construct_messageID(uint8_t priority, uint8_t PGN, uint8_t target_address, uint8_t source_address)
{
	uint32_t temp_messageID = 0;
	temp_messageID = temp_messageID | (uint32_t)(source_address << SOURCE_ADDRESS_SHIFT) | (uint32_t)(target_address << TARGET_ADDRESS_SHIFT) | (uint32_t)(PGN << PGN_SHIFT) | (uint32_t)(priority << PRIORITY_SHIFT);
	return temp_messageID;
}

void CAN_frame(uint32_t id, uint8_t PGN, uint8_t idx, bool endianess, bool transmitflag, bool store_received_data)
{
	if(transmitflag && !store_received_data)
	{
	switch(PGN)
	{
		case MODULE_START_STOP_BROADCAST:
			if(endianess == BIG_ENDIAN)
			{
				FrameTx.dataByte0 = (uint8_t)((module_start_stop_broadcast.module_processing_message_flag & MODULE_PROCESSING_MESSAGE_MASK) >> 16);
				FrameTx.dataByte1 = (uint8_t)((module_start_stop_broadcast.module_processing_message_flag & MODULE_PROCESSING_MESSAGE_MASK) >> 8);
				FrameTx.dataByte2 = (uint8_t)(module_start_stop_broadcast.module_processing_message_flag & MODULE_PROCESSING_MESSAGE_MASK);
			}
			else if(endianess == LITTLE_ENDIAN)
			{
				FrameTx.dataByte0 = (uint8_t)(module_start_stop_broadcast.module_processing_message_flag & MODULE_PROCESSING_MESSAGE_MASK);
				FrameTx.dataByte1 = (uint8_t)((module_start_stop_broadcast.module_processing_message_flag & MODULE_PROCESSING_MESSAGE_MASK) >> 8);
				FrameTx.dataByte2 = (uint8_t)((module_start_stop_broadcast.module_processing_message_flag & MODULE_PROCESSING_MESSAGE_MASK) >> 16);
			}
			FrameTx.dataByte3 = module_start_stop_broadcast.module_start_stop;
			FrameTx.dataByte4 = (uint8_t)((uint8_t)module_start_stop_broadcast.module_group_number << MODULE_GROUP_NUMBER_SHIFT)\
					| (uint8_t)((uint8_t)module_start_stop_broadcast.module_address_multiple << MODULE_ADDRESS_MULTIPLE_SHIFT);
			FrameTx.dataByte5 = 0U;
			FrameTx.dataByte6 = 0U;
			FrameTx.dataByte7 = 0U;
			break;
		case MODULE_PARAMETER_SETTING_BROADCAST:
			if(endianess == BIG_ENDIAN)
			{
				FrameTx.dataByte0 = (uint8_t)((module_parameter_setting_broadcast.module_processing_message_flag & MODULE_PROCESSING_MESSAGE_MASK) >> 16);
				FrameTx.dataByte1 = (uint8_t)((module_parameter_setting_broadcast.module_processing_message_flag & MODULE_PROCESSING_MESSAGE_MASK) >> 8);
				FrameTx.dataByte2 = (uint8_t)(module_parameter_setting_broadcast.module_processing_message_flag & MODULE_PROCESSING_MESSAGE_MASK);
			}
			else if(endianess == LITTLE_ENDIAN)
			{
				FrameTx.dataByte0 = (uint8_t)(module_parameter_setting_broadcast.module_processing_message_flag & MODULE_PROCESSING_MESSAGE_MASK);
				FrameTx.dataByte1 = (uint8_t)((module_parameter_setting_broadcast.module_processing_message_flag & MODULE_PROCESSING_MESSAGE_MASK) >> 8);
				FrameTx.dataByte2 = (uint8_t)((module_parameter_setting_broadcast.module_processing_message_flag & MODULE_PROCESSING_MESSAGE_MASK) >> 16);
			}
			FrameTx.dataByte3 = (uint8_t)((uint8_t)module_parameter_setting_broadcast.module_group_number << MODULE_GROUP_NUMBER_SHIFT)\
					| (uint8_t)((uint8_t)module_parameter_setting_broadcast.module_address_multiple << MODULE_ADDRESS_MULTIPLE_SHIFT);
//			uint16_t temp = (uint16_t)module_parameter_setting_broadcast.charging_voltage;
//			display("CHARGING-V:", 11);
//			displaydecimaldata16bit(&temp, 1);
			if(endianess == BIG_ENDIAN)
			{
				FrameTx.dataByte4 = (uint8_t)((uint16_t)(module_parameter_setting_broadcast.charging_voltage / VOLTAGE_RESOLUTION) >> 8);
				FrameTx.dataByte5 = (uint8_t)((uint16_t)(module_parameter_setting_broadcast.charging_voltage / VOLTAGE_RESOLUTION));
			}
			else if(endianess == LITTLE_ENDIAN)
			{
				FrameTx.dataByte4 = (uint8_t)((uint16_t)(module_parameter_setting_broadcast.charging_voltage / VOLTAGE_RESOLUTION));
				FrameTx.dataByte5 = (uint8_t)((uint16_t)(module_parameter_setting_broadcast.charging_voltage / VOLTAGE_RESOLUTION) >> 8);
			}
			if(endianess == BIG_ENDIAN)
			{
				FrameTx.dataByte6 = (uint8_t)((uint16_t)(module_parameter_setting_broadcast.charging_current / CURRENT_RESOLUTION) >> 8);
				FrameTx.dataByte7 = (uint8_t)((uint16_t)(module_parameter_setting_broadcast.charging_current / CURRENT_RESOLUTION));
			}
			else if(endianess == LITTLE_ENDIAN)
			{
				FrameTx.dataByte6 = (uint8_t)((uint16_t)(module_parameter_setting_broadcast.charging_current / CURRENT_RESOLUTION));
				FrameTx.dataByte7 = (uint8_t)((uint16_t)(module_parameter_setting_broadcast.charging_current / CURRENT_RESOLUTION) >> 8);
			}
			break;
		case MODULE_TIMING_COMMAND_BROADCAST:
			FrameTx.dataByte0 = 0U;
			FrameTx.dataByte1 = 0U;
			FrameTx.dataByte2 = 0U;
			FrameTx.dataByte3 = 0U;
			FrameTx.dataByte4 = 0U;
			FrameTx.dataByte5 = 0U;
			FrameTx.dataByte6 = 0U;
			FrameTx.dataByte7 = 0U;
			break;
		case INPUT_MODE_CONFIGURATION_BROADCAST:
			FrameTx.dataByte0 = input_mode_configuration.input_mode_config;
			FrameTx.dataByte1 = 0U;
			FrameTx.dataByte2 = 0U;
			FrameTx.dataByte3 = 0U;
			FrameTx.dataByte4 = 0U;
			FrameTx.dataByte5 = 0U;
			FrameTx.dataByte6 = 0U;
			FrameTx.dataByte7 = 0U;
			break;
		case ADDRESS_SETTING_SELECTION_BROADCAST:
			FrameTx.dataByte0 = address_setting_selection_broadcast.address_setting_selection;
			FrameTx.dataByte1 = 0U;
			FrameTx.dataByte2 = 0U;
			FrameTx.dataByte3 = 0U;
			FrameTx.dataByte4 = 0U;
			FrameTx.dataByte5 = 0U;
			FrameTx.dataByte6 = 0U;
			FrameTx.dataByte7 = 0U;
			break;
		case MODULE_ADDRESS_SETTING_SPECIFIC:
			FrameTx.dataByte0 = module_address_setting_specific[module_current_address - 1].new_module_address;
			FrameTx.dataByte1 = 0U;
			FrameTx.dataByte2 = 0U;
			FrameTx.dataByte3 = 0U;
			FrameTx.dataByte4 = 0U;
			FrameTx.dataByte5 = 0U;
			FrameTx.dataByte6 = 0U;
			FrameTx.dataByte7 = 0U;
			break;
		case START_STOP_OVER_UNDERVOLTAGE_SETT:
			FrameTx.dataByte0 = start_stop_over_undervoltage_Sett[module_current_address - 1].module_start_stop;
			FrameTx.dataByte1 = 0U;
			if(endianess == BIG_ENDIAN)
			{
				FrameTx.dataByte2 = (uint8_t)((uint16_t)(start_stop_over_undervoltage_Sett[module_current_address - 1].charging_voltage / VOLTAGE_RESOLUTION) >> 8);
				FrameTx.dataByte3 = (uint8_t)((uint16_t)(start_stop_over_undervoltage_Sett[module_current_address - 1].charging_voltage / VOLTAGE_RESOLUTION));
			}
			else if(endianess == LITTLE_ENDIAN)
			{
				FrameTx.dataByte2 = (uint8_t)((uint16_t)(start_stop_over_undervoltage_Sett[module_current_address - 1].charging_voltage / VOLTAGE_RESOLUTION));
				FrameTx.dataByte3 = (uint8_t)((uint16_t)(start_stop_over_undervoltage_Sett[module_current_address - 1].charging_voltage / VOLTAGE_RESOLUTION) >> 8);
			}
			if(endianess == BIG_ENDIAN)
			{
				FrameTx.dataByte4 = (uint8_t)((uint16_t)(start_stop_over_undervoltage_Sett[module_current_address - 1].charging_current / CURRENT_RESOLUTION) >> 8);
				FrameTx.dataByte5 = (uint8_t)((uint16_t)(start_stop_over_undervoltage_Sett[module_current_address - 1].charging_current / CURRENT_RESOLUTION));
			}
			else if(endianess == LITTLE_ENDIAN)
			{
				FrameTx.dataByte4 = (uint8_t)((uint16_t)(start_stop_over_undervoltage_Sett[module_current_address - 1].charging_current / CURRENT_RESOLUTION));
				FrameTx.dataByte5 = (uint8_t)((uint16_t)(start_stop_over_undervoltage_Sett[module_current_address - 1].charging_current / CURRENT_RESOLUTION) >> 8);
			}
			FrameTx.dataByte6 = 0U;
			FrameTx.dataByte7 = 0U;
			break;
		default:
			break;
	}
	FrameTx.format = kFLEXCAN_FrameFormatExtend;
	FrameTx.id = FLEXCAN_ID_EXT(id);
	FrameTx.length = (uint8_t)DLC;
	FrameTx.type = kFLEXCAN_FrameTypeData;
	CAN1_tx_mb_transfer.mbIdx = idx;
	}
	else if(!transmitflag && !store_received_data)
	{
		FrameRx.dataByte0 = 0x00;
		FrameRx.dataByte1 = 0x00;
		FrameRx.dataByte2 = 0x00;
		FrameRx.dataByte3 = 0x00;
		FrameRx.dataByte4 = 0x00;
		FrameRx.dataByte5 = 0x00;
		FrameRx.dataByte6 = 0x00;
		FrameRx.dataByte7 = 0x00;
		FrameRx.format = (uint8_t)kFLEXCAN_FrameFormatExtend;
		FrameRx.id = FLEXCAN_ID_EXT(id);
		FrameRx.length = (uint8_t)DLC;
		FrameRx.type = (uint8_t)kFLEXCAN_FrameTypeData;
		CAN1_rx_mb_transfer.mbIdx = idx;
		(void)FLEXCAN_TransferReceiveNonBlocking(CAN1_PERIPHERAL, &CAN1_handle, &CAN1_rx_mb_transfer);
		switch(PGN)
		{
			case CHARGING_MODULE_STATE:
				received_PGN = START_STOP_OVER_UNDERVOLTAGE_CONF;
				break;
			case START_STOP_OVER_UNDERVOLTAGE_CONF:
				received_PGN = AC_INFO;
				break;
			case AC_INFO:
				received_PGN = EXTENDED_FAULT_INFO;
				break;
			case EXTENDED_FAULT_INFO:
				received_module_address++;
				received_PGN = CHARGING_MODULE_STATE;
				break;
		}
	}
	else if(store_received_data)
	{
		received_module_address = (uint8_t)(FrameRx.id >> SOURCE_ADDRESS_SHIFT);
		received_PGN = (uint8_t)(FrameRx.id >> PGN_SHIFT);
		store_received_frame(received_module_address, received_PGN, LITTLE_ENDIAN);
	}
}

void store_received_frame(uint8_t module_address, uint8_t PGN, bool endianess)
{
	MODULE_COUNTER_FLAG3[module_address-1] = 0;
	PEMcommflag[module_address-1] = 0;
	switch(PGN)
	{
		case CHARGING_MODULE_STATE:
			charging_module_state[module_address - 1].charging_module_state = FrameRx.dataByte0;
			if(endianess == BIG_ENDIAN)
			{
				charging_module_state[module_address - 1].charging_module_output_voltage = (float)((((uint16_t)FrameRx.dataByte1 << 8) | (uint16_t)FrameRx.dataByte2) * VOLTAGE_RESOLUTION);
				charging_module_state[module_address - 1].charging_module_output_current = (float)((((uint16_t)FrameRx.dataByte3 << 8) | (uint16_t)FrameRx.dataByte4) * CURRENT_RESOLUTION);
				charging_module_state[module_address - 1].fault_alarm = ((uint16_t)FrameRx.dataByte5 << 8) | (uint16_t)FrameRx.dataByte6;
				readoutputvoltage[module_address - 1] = charging_module_state[module_address - 1].charging_module_output_voltage;
				readoutputcurrent[module_address - 1] = charging_module_state[module_address - 1].charging_module_output_current;
			}
			else if(endianess == LITTLE_ENDIAN)
			{
				charging_module_state[module_address - 1].charging_module_output_voltage = (float)((((uint16_t)FrameRx.dataByte2 << 8) | (uint16_t)FrameRx.dataByte1) * VOLTAGE_RESOLUTION);
				charging_module_state[module_address - 1].charging_module_output_current = (float)((((uint16_t)FrameRx.dataByte4 << 8) | (uint16_t)FrameRx.dataByte3) * CURRENT_RESOLUTION);
				charging_module_state[module_address - 1].fault_alarm = ((uint16_t)FrameRx.dataByte6 << 8) | (uint16_t)FrameRx.dataByte5;
				readoutputvoltage[module_address - 1] = charging_module_state[module_address - 1].charging_module_output_voltage;
				readoutputcurrent[module_address - 1] = charging_module_state[module_address - 1].charging_module_output_current;
			}
			charging_module_state[module_address - 1].pfc_fault = FrameRx.dataByte7;
			uint8_t temp_charging_module_state = (((charging_module_state[module_address - 1].charging_module_state & 0b1) ^ 0b1) << 6) | ((charging_module_state[module_address - 1].charging_module_state & 0b10000) << 3);
			readalarmstatus[module_address - 1] = (uint32_t)charging_module_state[module_address - 1].fault_alarm | (uint32_t)((uint32_t)charging_module_state[module_address - 1].pfc_fault << MSW_MSB_SHIFT) | (uint32_t)((uint32_t)temp_charging_module_state << MSW_LSB_SHIFT);
			break;
		case START_STOP_OVER_UNDERVOLTAGE_CONF:
			start_stop_over_undervoltage_conf[module_address - 1].commanmd_receive_confirmation = FrameRx.dataByte0;
			break;
		case AC_INFO:
			if(endianess == BIG_ENDIAN)
			{
				ac_info[module_address - 1].A_phase_voltage = (float)((((uint16_t)FrameRx.dataByte0 << 8) | (uint16_t)FrameRx.dataByte1) * VOLTAGE_RESOLUTION);
				ac_info[module_address - 1].B_phase_voltage = (float)((((uint16_t)FrameRx.dataByte2 << 8) | (uint16_t)FrameRx.dataByte3) * VOLTAGE_RESOLUTION);
				ac_info[module_address - 1].C_phase_voltage = (float)((((uint16_t)FrameRx.dataByte4 << 8) | (uint16_t)FrameRx.dataByte5) * VOLTAGE_RESOLUTION);
				ac_info[module_address - 1].ambient_temperature = ((uint16_t)FrameRx.dataByte6 << 8) | (uint16_t)FrameRx.dataByte7;
			}
			else if(endianess == LITTLE_ENDIAN)
			{
				ac_info[module_address - 1].A_phase_voltage = (float)((((uint16_t)FrameRx.dataByte1 << 8) | (uint16_t)FrameRx.dataByte0) * VOLTAGE_RESOLUTION);
				ac_info[module_address - 1].B_phase_voltage = (float)((((uint16_t)FrameRx.dataByte3 << 8) | (uint16_t)FrameRx.dataByte2) * VOLTAGE_RESOLUTION);
				ac_info[module_address - 1].C_phase_voltage = (float)((((uint16_t)FrameRx.dataByte5 << 8) | (uint16_t)FrameRx.dataByte4) * VOLTAGE_RESOLUTION);
				ac_info[module_address - 1].ambient_temperature = ((uint16_t)FrameRx.dataByte7 << 8) | (uint16_t)FrameRx.dataByte6;
			}
			break;
		case EXTENDED_FAULT_INFO:
			if(endianess == BIG_ENDIAN)
			{
				extended_fault_info[module_address - 1].module_state = ((uint16_t)FrameRx.dataByte0 << 8) | (uint16_t)FrameRx.dataByte1;
				extended_fault_info[module_address - 1].fault_warning = ((uint16_t)FrameRx.dataByte2 << 8) | (uint16_t)FrameRx.dataByte3;
			}
			else if(endianess == LITTLE_ENDIAN)
			{
				extended_fault_info[module_address - 1].module_state = ((uint16_t)FrameRx.dataByte1 << 8) | (uint16_t)FrameRx.dataByte0;
				extended_fault_info[module_address - 1].fault_warning = ((uint16_t)FrameRx.dataByte3 << 8) | (uint16_t)FrameRx.dataByte2;
			}
			break;
		default:
			break;
	}
}

void CAN_transmit()
{
	if(!CAN_transmit_flag)
	{
		(void)FLEXCAN_TransferSendNonBlocking(CAN1_PERIPHERAL, &CAN1_handle, &CAN1_tx_mb_transfer);
		CAN_transmit_flag = 1;
		MODULE_CAN_TRANSFER_COMPLETE_FLAG = false;
//		STORE_CAN_TRANSMIT_FRAME();
		timeout_complete_flag[2] = 0;
		timeout_counter[2] = 0;
		timeout_flag[2] = 1;
	}
	else
	{
		if(transmit_complete_flag)
		{
//			display("MOD1\n\r", 6);
			timeout_complete_flag[2] = 0;
			timeout_counter[2] = 0;
			timeout_flag[2] = 0;
			WDOG_Refresh(WDOG1);
//			MODULE_COUNTER_FLAG4++;
			commissueflag = 0;
			delayCompleted = false;
			delay7flag = false;
			if(moduleType == Tonhe)
			{
				Tonhefunction();
				CAN_transmit_flag = 0;
				transmit_complete_flag = 0;
			}
			else if(moduleType == Maxwell || moduleType == Belectriq)
			{
				delayfunction(false);
			}
		}
		else
		{
			if(timeout_complete_flag[2] == 1)
			{
				if(commissueflag == 0)
				{
					commissueflag = 1;
	//					LPUART_WriteBlocking(LPUART5, "CommIssue!\n", 11);
				}
	//			display("MOD2\n\r", 6);
				timeout_complete_flag[2] = 0;
				timeout_counter[2] = 0;
				timeout_flag[2] = 0;
				WDOG_Refresh(WDOG1);
				for(int i=1; i<=MODULE_MAX_ADDRESS; i++)
					MODULE_COUNTER_FLAG3[i-1]++;
				if(moduleType == Tonhe)
					Tonhefunction();
				else if(moduleType == Maxwell || moduleType == Belectriq)
					Maxwellfunction();
				CAN_transmit_flag = 0;
				transmit_complete_flag = 0;
				delayCompleted = false;
				receive_complete_flag = 0;
			}
//			delayfunction(true);
		}
	}
}

void TonheCommunication()
{
	if(messageType == BROADCAST)
	{
		if(module_current_address != MODULE_BROADCAST_ADDRESS)
		{
			module_current_address = MODULE_BROADCAST_ADDRESS;
			PGN = MODULE_START_STOP_BROADCAST;
		}
		switch(PGN)
		{
			case MODULE_START_STOP_BROADCAST:
				message_priority = PRIORITY_HIGHEST;
				idx = 41;
				break;
			case MODULE_PARAMETER_SETTING_BROADCAST:
				message_priority = PRIORITY_SECOND_HIGHEST;
				idx = 42;
				break;
			case MODULE_TIMING_COMMAND_BROADCAST:
				message_priority = PRIORITY_SECOND_LOWEST;
				idx = 43;
				break;
			case INPUT_MODE_CONFIGURATION_BROADCAST:
				message_priority = PRIORITY_SECOND_LOWEST;
				idx = 44;
				break;
			case ADDRESS_SETTING_SELECTION_BROADCAST:
				message_priority = PRIORITY_LOWEST;
				idx = 45;
				break;
			default:
				break;
		}
	}
	else
	{
		if(module_current_address == MODULE_BROADCAST_ADDRESS)
		{
			module_current_address = 1;
//			PGN = MODULE_ADDRESS_SETTING_SPECIFIC;
			PGN = START_STOP_OVER_UNDERVOLTAGE_SETT;
		}
		switch(PGN)
		{
			case MODULE_ADDRESS_SETTING_SPECIFIC:
				message_priority = PRIORITY_SECOND_LOWEST;
				idx = 46 + (module_current_address - 1) * 2;
				break;
			case START_STOP_OVER_UNDERVOLTAGE_SETT:
				message_priority = PRIORITY_HIGHEST;
				idx = 47 + (module_current_address - 1) * 2;
				break;
			default:
				break;
		}
	}

	id = construct_messageID(message_priority, PGN, module_current_address, CONTROLLER_ADDRESS);
	CAN_frame(id, PGN, idx, LITTLE_ENDIAN, true, false);
	CAN_transmit();
}

void initialize_receive_buffer()
{
	received_module_address = 1;
	received_PGN = CHARGING_MODULE_STATE;
	idx = 1;
	while(received_module_address<=MODULE_MAX_ADDRESS)
    {
    	switch(received_PGN)
    	{
    	case CHARGING_MODULE_STATE:
    		id = construct_messageID(PRIORITY_SECOND_LOWEST, received_PGN, CONTROLLER_ADDRESS, received_module_address);
    		CAN_frame(id, received_PGN, idx, LITTLE_ENDIAN, false, false);
    		idx++;
    		break;
    	case START_STOP_OVER_UNDERVOLTAGE_CONF:
    		id = construct_messageID(PRIORITY_HIGHEST, received_PGN, CONTROLLER_ADDRESS, received_module_address);
    		CAN_frame(id, received_PGN, idx, LITTLE_ENDIAN, false, false);
    		idx++;
    		break;
    	case AC_INFO:
    		id = construct_messageID(PRIORITY_SECOND_LOWEST, received_PGN, CONTROLLER_ADDRESS, received_module_address);
    		CAN_frame(id, received_PGN, idx, LITTLE_ENDIAN, false, false);
    		idx++;
    		break;
    	case EXTENDED_FAULT_INFO:
    		id = construct_messageID(PRIORITY_LOWEST, received_PGN, CONTROLLER_ADDRESS, received_module_address);
    		CAN_frame(id, received_PGN, idx, LITTLE_ENDIAN, false, false);
    		idx++;
    		break;
    	}
    }

    module_start_stop_broadcast.module_processing_message_flag = process;
    module_start_stop_broadcast.module_address_multiple = 0;
    module_start_stop_broadcast.module_group_number = 1;
    module_start_stop_broadcast.module_start_stop = stop;
    module_parameter_setting_broadcast.module_processing_message_flag = process;
    module_parameter_setting_broadcast.module_address_multiple = 0;
    module_parameter_setting_broadcast.module_group_number = 1;
    module_parameter_setting_broadcast.charging_current = 0;
    module_parameter_setting_broadcast.charging_voltage = 200.0;
//    input_mode_configuration.input_mode_config = DC_input_source;
    input_mode_configuration.input_mode_config = AC_input_source;
//    address_setting_selection_broadcast.address_setting_selection = AUTOMATIC;
    address_setting_selection_broadcast.address_setting_selection = MANUAL;
//    for(uint8_t i=PTP_address_module1;i<=MODULE_MAX_ADDRESS;i++)
//    {
//    	module_address_setting_specific[i-1].new_module_address = i-1;
//    	start_stop_over_undervoltage_Sett[i-1].module_start_stop = stop;
//    	start_stop_over_undervoltage_Sett[i-1].charging_current = 0;
//    	start_stop_over_undervoltage_Sett[i-1].charging_voltage = 200.0;
//    }
    messageType = BROADCAST;
}

void flexcanenableinterrupts()
{
	#if (defined(FSL_FEATURE_FLEXCAN_HAS_EXTENDED_FLAG_REGISTER)) && (FSL_FEATURE_FLEXCAN_HAS_EXTENDED_FLAG_REGISTER > 0)
        uint64_t u64mask = 1;
        FLEXCAN_EnableMbInterrupts(CAN1_PERIPHERAL, ((u64mask << 1)|(u64mask << 2)|(u64mask << 3)|(u64mask << 4)|(u64mask << 5)|(u64mask << 6)|(u64mask << 7)|(u64mask << 8)|(u64mask << 9)|(u64mask << 10)|(u64mask << 11)|(u64mask << 12)|(u64mask << 13)|(u64mask << 14)|(u64mask << 15)|(u64mask << 16)|(u64mask << 17)|(u64mask << 18)|(u64mask << 19)|(u64mask << 20)|(u64mask << 21)|(u64mask << 22)|(u64mask << 23)|(u64mask << 24)|(u64mask << 25)|(u64mask << 26)|(u64mask << 27)|(u64mask << 28)|(u64mask << 29)|(u64mask << 30)|(u64mask << 31)|(u64mask << 32)));
	#endif
}

uint32_t construct_messageID_maxwell(uint8_t group, uint8_t ptp, uint8_t protno, uint8_t target_address, uint8_t source_address)
{
	if(target_address != MODULE_BROADCAST_ADDRESS && target_address != INTRAGROUP_BROADCAST_ADDR_MAXWELL && target_address != CONTROLLER_ADDRESS_MAXWELL)
		target_address = target_address - 1;
	uint32_t temp_messageID = 0;
	temp_messageID = temp_messageID | (uint32_t)(group << GROUPNO_SHIFT_MAXWELL) | (uint32_t)(source_address << SOURCE_ADDRESS_SHIFT_MAXWELL) | (uint32_t)(target_address << TARGET_ADDRESS_SHIFT_MAXWELL) | (uint32_t)(ptp << PTP_SHIFT_MAXWELL) | (uint32_t)(protno << PROTONO_SHIFT_MAXWELL);
	return temp_messageID;
}

void store_received_frame_maxwell(uint8_t module_address, uint8_t reg_val, bool endianess, uint8_t datatype)
{
	MODULE_RECEIVED_COUNTER++;
	MODULE_COUNTER_FLAG3[module_address-1] = 0;
	PEMcommflag[module_address-1] = 0;
//	display("\n\rdata_received_belectriq...\n\r", 30);
	switch(reg_val)
	{
		case GET_MODULE_VOLTAGE:
			if(datatype == RESPONSE_FLOATING_POINT_MAXWELL)
			{
				if(endianess == BIG_ENDIAN)
				{
					uint32_t temparray = (uint32_t)(((uint32_t)FrameRx.dataByte4 << MSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte5 << MSW_LSB_SHIFT) | ((uint32_t)FrameRx.dataByte6 << LSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte7 << LSW_LSB_SHIFT));
					maxwell_parameter[module_address - 1].readoutputvoltage = *((float*)&temparray);
					readoutputvoltage[module_address - 1] = maxwell_parameter[module_address - 1].readoutputvoltage;
				}
				else if(endianess == LITTLE_ENDIAN)
				{
					uint32_t temparray = (uint32_t)(((uint32_t)FrameRx.dataByte7 << MSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte6 << MSW_LSB_SHIFT) | ((uint32_t)FrameRx.dataByte5 << LSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte4 << LSW_LSB_SHIFT));
					maxwell_parameter[module_address - 1].readoutputvoltage = *((float*)&temparray);
					readoutputvoltage[module_address - 1] = maxwell_parameter[module_address - 1].readoutputvoltage;
				}
			}
			break;
		case GET_MODULE_CURRENT:
			if(datatype == RESPONSE_FLOATING_POINT_MAXWELL)
			{
				if(endianess == BIG_ENDIAN)
				{
					uint32_t temparray = (uint32_t)(((uint32_t)FrameRx.dataByte4 << MSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte5 << MSW_LSB_SHIFT) | ((uint32_t)FrameRx.dataByte6 << LSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte7 << LSW_LSB_SHIFT));
					maxwell_parameter[module_address - 1].readoutputcurrent = *((float*)&temparray);
					readoutputcurrent[module_address - 1] = maxwell_parameter[module_address - 1].readoutputcurrent;
				}
				else if(endianess == LITTLE_ENDIAN)
				{
					uint32_t temparray = (uint32_t)(((uint32_t)FrameRx.dataByte7 << MSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte6 << MSW_LSB_SHIFT) | ((uint32_t)FrameRx.dataByte5 << LSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte4 << LSW_LSB_SHIFT));
					maxwell_parameter[module_address - 1].readoutputcurrent = *((float*)&temparray);
					readoutputcurrent[module_address - 1] = maxwell_parameter[module_address - 1].readoutputcurrent;
				}
			}
			break;
		case GET_CURRENT_LIMIT_POINT:
			if(datatype == RESPONSE_FLOATING_POINT_MAXWELL)
			{
				if(endianess == BIG_ENDIAN)
				{
					uint32_t temparray = (uint32_t)(((uint32_t)FrameRx.dataByte4 << MSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte5 << MSW_LSB_SHIFT) | ((uint32_t)FrameRx.dataByte6 << LSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte7 << LSW_LSB_SHIFT));
					maxwell_parameter[module_address - 1].readcurrentlimit = *((float*)&temparray);
				}
				else if(endianess == LITTLE_ENDIAN)
				{
					uint32_t temparray = (uint32_t)(((uint32_t)FrameRx.dataByte7 << MSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte6 << MSW_LSB_SHIFT) | ((uint32_t)FrameRx.dataByte5 << LSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte4 << LSW_LSB_SHIFT));
					maxwell_parameter[module_address - 1].readcurrentlimit = *((float*)&temparray);
				}
			}
			break;
		case GET_TEMPERATURE_DC_BOARD:
			if(datatype == RESPONSE_FLOATING_POINT_MAXWELL)
			{
				if(endianess == BIG_ENDIAN)
				{
					uint32_t temparray = (uint32_t)(((uint32_t)FrameRx.dataByte4 << MSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte5 << MSW_LSB_SHIFT) | ((uint32_t)FrameRx.dataByte6 << LSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte7 << LSW_LSB_SHIFT));
					maxwell_parameter[module_address - 1].readtempDCboard = *((float*)&temparray);
				}
				else if(endianess == LITTLE_ENDIAN)
				{
					uint32_t temparray = (uint32_t)(((uint32_t)FrameRx.dataByte7 << MSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte6 << MSW_LSB_SHIFT) | ((uint32_t)FrameRx.dataByte5 << LSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte4 << LSW_LSB_SHIFT));
					maxwell_parameter[module_address - 1].readtempDCboard = *((float*)&temparray);
				}
			}
			break;
		case GET_MODULE_PANEL_TEMPERATURE:
			if(datatype == RESPONSE_FLOATING_POINT_MAXWELL)
			{
				if(endianess == BIG_ENDIAN)
				{
					uint32_t temparray = (uint32_t)(((uint32_t)FrameRx.dataByte4 << MSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte5 << MSW_LSB_SHIFT) | ((uint32_t)FrameRx.dataByte6 << LSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte7 << LSW_LSB_SHIFT));
					maxwell_parameter[module_address - 1].readpaneltemp = *((float*)&temparray);
				}
				else if(endianess == LITTLE_ENDIAN)
				{
					uint32_t temparray = (uint32_t)(((uint32_t)FrameRx.dataByte7 << MSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte6 << MSW_LSB_SHIFT) | ((uint32_t)FrameRx.dataByte5 << LSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte4 << LSW_LSB_SHIFT));
					maxwell_parameter[module_address - 1].readpaneltemp = *((float*)&temparray);
				}
			}
			break;
		case GET_TEMPERATURE_PFC_BOARD:
			if(datatype == RESPONSE_FLOATING_POINT_MAXWELL)
			{
				if(endianess == BIG_ENDIAN)
				{
					uint32_t temparray = (uint32_t)(((uint32_t)FrameRx.dataByte4 << MSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte5 << MSW_LSB_SHIFT) | ((uint32_t)FrameRx.dataByte6 << LSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte7 << LSW_LSB_SHIFT));
					maxwell_parameter[module_address - 1].readPFCboardtemp = *((float*)&temparray);
				}
				else if(endianess == LITTLE_ENDIAN)
				{
					uint32_t temparray = (uint32_t)(((uint32_t)FrameRx.dataByte7 << MSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte6 << MSW_LSB_SHIFT) | ((uint32_t)FrameRx.dataByte5 << LSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte4 << LSW_LSB_SHIFT));
					maxwell_parameter[module_address - 1].readPFCboardtemp = *((float*)&temparray);
				}
			}
			break;
		case GET_RATED_OUTPUT_POWER:
			if(datatype == RESPONSE_FLOATING_POINT_MAXWELL)
			{
				if(endianess == BIG_ENDIAN)
				{
					uint32_t temparray = (uint32_t)(((uint32_t)FrameRx.dataByte4 << MSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte5 << MSW_LSB_SHIFT) | ((uint32_t)FrameRx.dataByte6 << LSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte7 << LSW_LSB_SHIFT));
					maxwell_parameter[module_address - 1].readratedoutputpower = *((float*)&temparray);
				}
				else if(endianess == LITTLE_ENDIAN)
				{
					uint32_t temparray = (uint32_t)(((uint32_t)FrameRx.dataByte7 << MSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte6 << MSW_LSB_SHIFT) | ((uint32_t)FrameRx.dataByte5 << LSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte4 << LSW_LSB_SHIFT));
					maxwell_parameter[module_address - 1].readratedoutputpower = *((float*)&temparray);
				}
			}
			break;
		case GET_RATED_OUTPUT_CURRENT:
			if(datatype == RESPONSE_FLOATING_POINT_MAXWELL)
			{

				if(endianess == BIG_ENDIAN)
				{
					uint32_t temparray = (uint32_t)(((uint32_t)FrameRx.dataByte4 << MSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte5 << MSW_LSB_SHIFT) | ((uint32_t)FrameRx.dataByte6 << LSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte7 << LSW_LSB_SHIFT));
					maxwell_parameter[module_address - 1].readratedoutputcurrent = *((float*)&temparray);
				}
				else if(endianess == LITTLE_ENDIAN)
				{
					uint32_t temparray = (uint32_t)(((uint32_t)FrameRx.dataByte7 << MSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte6 << MSW_LSB_SHIFT) | ((uint32_t)FrameRx.dataByte5 << LSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte4 << LSW_LSB_SHIFT));
					maxwell_parameter[module_address - 1].readratedoutputcurrent = *((float*)&temparray);
				}
			}
			break;
		case GET_ALARM_STATUS:
			if(datatype == RESPONSE_INTEGER_MAXWELL)
			{
				if(endianess == BIG_ENDIAN)
				{
					maxwell_parameter[module_address - 1].readalarmstatus = (uint32_t)(((uint32_t)FrameRx.dataByte4 << MSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte5 << MSW_LSB_SHIFT) | ((uint32_t)FrameRx.dataByte6 << LSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte7 << LSW_LSB_SHIFT));
					readalarmstatus[module_address - 1] = maxwell_parameter[module_address - 1].readalarmstatus;
				}
				else if(endianess == LITTLE_ENDIAN)
				{
					maxwell_parameter[module_address - 1].readalarmstatus = (uint32_t)(((uint32_t)FrameRx.dataByte7 << MSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte6 << MSW_LSB_SHIFT) | ((uint32_t)FrameRx.dataByte5 << LSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte4 << LSW_LSB_SHIFT));
					readalarmstatus[module_address - 1] = maxwell_parameter[module_address - 1].readalarmstatus;
				}
			}
			break;
		case GET_INPUT_POWER:
			if(datatype == RESPONSE_INTEGER_MAXWELL)
			{
				if(endianess == BIG_ENDIAN)
				{
					maxwell_parameter[module_address - 1].readinputpower = (uint32_t)(((uint32_t)FrameRx.dataByte4 << MSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte5 << MSW_LSB_SHIFT) | ((uint32_t)FrameRx.dataByte6 << LSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte7 << LSW_LSB_SHIFT));
				}
				else if(endianess == LITTLE_ENDIAN)
				{
					maxwell_parameter[module_address - 1].readinputpower = (uint32_t)(((uint32_t)FrameRx.dataByte7 << MSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte6 << MSW_LSB_SHIFT) | ((uint32_t)FrameRx.dataByte5 << LSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte4 << LSW_LSB_SHIFT));
				}
			}
			break;
		case GET_ALTITUDE:
			if(datatype == RESPONSE_INTEGER_MAXWELL)
			{
				if(endianess == BIG_ENDIAN)
				{
					maxwell_parameter[module_address - 1].readaltitude = (uint32_t)(((uint32_t)FrameRx.dataByte4 << MSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte5 << MSW_LSB_SHIFT) | ((uint32_t)FrameRx.dataByte6 << LSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte7 << LSW_LSB_SHIFT));
				}
				else if(endianess == LITTLE_ENDIAN)
				{
					maxwell_parameter[module_address - 1].readaltitude = (uint32_t)(((uint32_t)FrameRx.dataByte7 << MSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte6 << MSW_LSB_SHIFT) | ((uint32_t)FrameRx.dataByte5 << LSW_MSB_SHIFT) | ((uint32_t)FrameRx.dataByte4 << LSW_LSB_SHIFT));
				}
			}
			break;
		default:
			break;
	}
	transmit_complete_flag = 0;
	CAN_transmit_flag = 0;
	receive_complete_flag = 0;
	Maxwellfunction();
}

void CAN_frame_maxwell(uint32_t id, uint16_t reg_val, uint8_t idx, bool endianess, bool transmitflag, bool store_received_data)
{
	if(transmitflag && !store_received_data)
	{
		bool communication_type_status = (MODULE_BROADCAST_ADDRESS != (uint8_t)(id >> TARGET_ADDRESS_SHIFT_MAXWELL)) && (PTP == (uint8_t)((uint32_t)(id & PTP_MASK_MAXWELL) >> PTP_SHIFT_MAXWELL));
	switch(reg_val)
	{
		case SET_GROUP_NO:
			if(communication_type_status == PTP)
				FrameTx.dataByte7 = maxwell_parameter[module_current_address - 1].setgroupno & GROUP_NO_MASKING_MAXWELL;
			else
				FrameTx.dataByte7 = maxwell_parameter_broadcast.setgroupno & GROUP_NO_MASKING_MAXWELL;
			FrameTx.dataByte6 = 0;
			FrameTx.dataByte5 = 0;
			FrameTx.dataByte4 = 0;
			if(endianess == BIG_ENDIAN)
			{
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			else if(endianess == LITTLE_ENDIAN)
			{
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			FrameTx.dataByte1 = 0;
			FrameTx.dataByte0 = SET_MAXWELL;
			break;
		case SET_OUTPUT_VOLTAGE:
			if(communication_type_status == BROADCAST)
			{
				uint32_t temp_converted_word = 0;
				if(moduleType == Maxwell)
					temp_converted_word = IEEEFLOAT2WORDCONVERSION(maxwell_parameter_broadcast.setoutputvoltage);
				else
					temp_converted_word = IEEEFLOAT2WORDCONVERSION(maxwell_parameter_intragroup_broadcast[group_no-1].setoutputvoltage);
				if(endianess == BIG_ENDIAN)
				{
					FrameTx.dataByte7 = (uint8_t)(temp_converted_word >> LSW_LSB_SHIFT);
					FrameTx.dataByte6 = (uint8_t)(temp_converted_word >> LSW_MSB_SHIFT);
					FrameTx.dataByte5 = (uint8_t)(temp_converted_word >> MSW_LSB_SHIFT);
					FrameTx.dataByte4 = (uint8_t)(temp_converted_word >> MSW_MSB_SHIFT);
				}
				else if(endianess == LITTLE_ENDIAN)
				{
					FrameTx.dataByte4 = (uint8_t)(temp_converted_word >> LSW_LSB_SHIFT);
					FrameTx.dataByte5 = (uint8_t)(temp_converted_word >> LSW_MSB_SHIFT);
					FrameTx.dataByte6 = (uint8_t)(temp_converted_word >> MSW_LSB_SHIFT);
					FrameTx.dataByte7 = (uint8_t)(temp_converted_word >> MSW_MSB_SHIFT);
				}
			}
			else
			{
				uint32_t temp_converted_word = IEEEFLOAT2WORDCONVERSION(maxwell_parameter[module_current_address - 1].setoutputvoltage);
				if(endianess == BIG_ENDIAN)
				{
					FrameTx.dataByte7 = (uint8_t)(temp_converted_word >> LSW_LSB_SHIFT);
					FrameTx.dataByte6 = (uint8_t)(temp_converted_word >> LSW_MSB_SHIFT);
					FrameTx.dataByte5 = (uint8_t)(temp_converted_word >> MSW_LSB_SHIFT);
					FrameTx.dataByte4 = (uint8_t)(temp_converted_word >> MSW_MSB_SHIFT);
				}
				else if(endianess == LITTLE_ENDIAN)
				{
					FrameTx.dataByte4 = (uint8_t)(temp_converted_word >> LSW_LSB_SHIFT);
					FrameTx.dataByte5 = (uint8_t)(temp_converted_word >> LSW_MSB_SHIFT);
					FrameTx.dataByte6 = (uint8_t)(temp_converted_word >> MSW_LSB_SHIFT);
					FrameTx.dataByte7 = (uint8_t)(temp_converted_word >> MSW_MSB_SHIFT);
				}
			}
			if(endianess == BIG_ENDIAN)
			{
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			else if(endianess == LITTLE_ENDIAN)
			{
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			FrameTx.dataByte1 = 0;
			FrameTx.dataByte0 = SET_MAXWELL;
			break;
		case SET_CURRENT_LIMIT_POINT:
			if(communication_type_status == BROADCAST)
			{
				uint32_t temp_converted_word = 0;
				if(moduleType == Maxwell)
					temp_converted_word = IEEEFLOAT2WORDCONVERSION(maxwell_parameter_broadcast.setcurrentlimit);
				else
					temp_converted_word = IEEEFLOAT2WORDCONVERSION(maxwell_parameter_intragroup_broadcast[group_no-1].setcurrentlimit);
				if(endianess == BIG_ENDIAN)
				{
					FrameTx.dataByte7 = (uint8_t)(temp_converted_word >> LSW_LSB_SHIFT);
					FrameTx.dataByte6 = (uint8_t)(temp_converted_word >> LSW_MSB_SHIFT);
					FrameTx.dataByte5 = (uint8_t)(temp_converted_word >> MSW_LSB_SHIFT);
					FrameTx.dataByte4 = (uint8_t)(temp_converted_word >> MSW_MSB_SHIFT);
				}
				else if(endianess == LITTLE_ENDIAN)
				{
					FrameTx.dataByte4 = (uint8_t)(temp_converted_word >> LSW_LSB_SHIFT);
					FrameTx.dataByte5 = (uint8_t)(temp_converted_word >> LSW_MSB_SHIFT);
					FrameTx.dataByte6 = (uint8_t)(temp_converted_word >> MSW_LSB_SHIFT);
					FrameTx.dataByte7 = (uint8_t)(temp_converted_word >> MSW_MSB_SHIFT);
				}
			}
			else
			{
				uint32_t temp_converted_word = IEEEFLOAT2WORDCONVERSION(maxwell_parameter[module_current_address - 1].setcurrentlimit);
				if(endianess == BIG_ENDIAN)
				{
					FrameTx.dataByte7 = (uint8_t)(temp_converted_word >> LSW_LSB_SHIFT);
					FrameTx.dataByte6 = (uint8_t)(temp_converted_word >> LSW_MSB_SHIFT);
					FrameTx.dataByte5 = (uint8_t)(temp_converted_word >> MSW_LSB_SHIFT);
					FrameTx.dataByte4 = (uint8_t)(temp_converted_word >> MSW_MSB_SHIFT);
				}
				else if(endianess == LITTLE_ENDIAN)
				{
					FrameTx.dataByte4 = (uint8_t)(temp_converted_word >> LSW_LSB_SHIFT);
					FrameTx.dataByte5 = (uint8_t)(temp_converted_word >> LSW_MSB_SHIFT);
					FrameTx.dataByte6 = (uint8_t)(temp_converted_word >> MSW_LSB_SHIFT);
					FrameTx.dataByte7 = (uint8_t)(temp_converted_word >> MSW_MSB_SHIFT);
				}
			}
			if(endianess == BIG_ENDIAN)
			{
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			else if(endianess == LITTLE_ENDIAN)
			{
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			FrameTx.dataByte1 = 0;
			FrameTx.dataByte0 = SET_MAXWELL;
			break;
		case SET_BOOT:
			if(communication_type_status == BROADCAST)
			{
				//				uint32_t temp_converted_word = (uint32_t)((uint32_t)(maxwell_parameter_broadcast.setboot) << MSW_LSB_SHIFT);
				//				uint8_t temp_converted_word = maxwell_parameter_broadcast.setboot;
								if(endianess == BIG_ENDIAN)
								{
				//					FrameTx.dataByte7 = (uint8_t)(temp_converted_word >> LSW_LSB_SHIFT);
				//					FrameTx.dataByte6 = (uint8_t)(temp_converted_word >> LSW_MSB_SHIFT);
				//					FrameTx.dataByte5 = (uint8_t)(temp_converted_word >> MSW_LSB_SHIFT);
				//					FrameTx.dataByte4 = (uint8_t)(temp_converted_word >> MSW_MSB_SHIFT);
									FrameTx.dataByte7 = 0x00;
									FrameTx.dataByte6 = 0x00;
									if(moduleType == Maxwell)
										FrameTx.dataByte5 = maxwell_parameter_broadcast.setboot;
									else
										FrameTx.dataByte5 = maxwell_parameter_intragroup_broadcast[group_no-1].setboot;
									FrameTx.dataByte4 = 0x00;
								}
								else if(endianess == LITTLE_ENDIAN)
								{
				//					FrameTx.dataByte4 = (uint8_t)(temp_converted_word >> LSW_LSB_SHIFT);
				//					FrameTx.dataByte5 = (uint8_t)(temp_converted_word >> LSW_MSB_SHIFT);
				//					FrameTx.dataByte6 = (uint8_t)(temp_converted_word >> MSW_LSB_SHIFT);
				//					FrameTx.dataByte7 = (uint8_t)(temp_converted_word >> MSW_MSB_SHIFT);
									FrameTx.dataByte4 = 0x00;
									FrameTx.dataByte5 = 0x00;
									if(moduleType == Maxwell)
										FrameTx.dataByte5 = maxwell_parameter_broadcast.setboot;
									else
										FrameTx.dataByte5 = maxwell_parameter_intragroup_broadcast[group_no-1].setboot;
									FrameTx.dataByte7 = 0x00;
								}
			}
			else
			{
				//				uint32_t temp_converted_word = (uint32_t)((uint32_t)(maxwell_parameter[module_current_address-1].setboot) << MSW_LSB_SHIFT);
				//				uint32_t temp_converted_word = (uint32_t)(maxwell_parameter[module_current_address-1].setboot);
								if(endianess == BIG_ENDIAN)
								{
				//					FrameTx.dataByte7 = (uint8_t)(temp_converted_word >> LSW_LSB_SHIFT);
				//					FrameTx.dataByte6 = (uint8_t)(temp_converted_word >> LSW_MSB_SHIFT);
				//					FrameTx.dataByte5 = (uint8_t)(temp_converted_word >> MSW_LSB_SHIFT);
				//					FrameTx.dataByte4 = (uint8_t)(temp_converted_word >> MSW_MSB_SHIFT);
									FrameTx.dataByte7 = 0x00;
									FrameTx.dataByte6 = 0x00;
									FrameTx.dataByte5 = bootMaxwell[module_current_address-1];
									FrameTx.dataByte4 = 0x00;
								}
								else if(endianess == LITTLE_ENDIAN)
								{
				//					FrameTx.dataByte4 = (uint8_t)(temp_converted_word >> LSW_LSB_SHIFT);
				//					FrameTx.dataByte5 = (uint8_t)(temp_converted_word >> LSW_MSB_SHIFT);
				//					FrameTx.dataByte6 = (uint8_t)(temp_converted_word >> MSW_LSB_SHIFT);
				//					FrameTx.dataByte7 = (uint8_t)(temp_converted_word >> MSW_MSB_SHIFT);
									FrameTx.dataByte4 = 0x00;
									FrameTx.dataByte5 = 0x00;
									FrameTx.dataByte6 = bootMaxwell[module_current_address-1];
									FrameTx.dataByte7 = 0x00;
								}
			}
			if(endianess == BIG_ENDIAN)
			{
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			else if(endianess == LITTLE_ENDIAN)
			{
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			FrameTx.dataByte1 = 0;
			FrameTx.dataByte0 = SET_MAXWELL;
			break;
		case GET_MODULE_VOLTAGE:
			FrameTx.dataByte7 = 0;
			FrameTx.dataByte6 = 0;
			FrameTx.dataByte5 = 0;
			FrameTx.dataByte4 = 0;
			if(endianess == BIG_ENDIAN)
			{
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			else if(endianess == LITTLE_ENDIAN)
			{
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			FrameTx.dataByte1 = 0;
			FrameTx.dataByte0 = READ_MAXWELL;
			break;
		case GET_MODULE_CURRENT:
			FrameTx.dataByte7 = 0;
			FrameTx.dataByte6 = 0;
			FrameTx.dataByte5 = 0;
			FrameTx.dataByte4 = 0;
			if(endianess == BIG_ENDIAN)
			{
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			else if(endianess == LITTLE_ENDIAN)
			{
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			FrameTx.dataByte1 = 0;
			FrameTx.dataByte0 = READ_MAXWELL;
			break;
		case GET_TEMPERATURE_DC_BOARD:
			FrameTx.dataByte7 = 0;
			FrameTx.dataByte6 = 0;
			FrameTx.dataByte5 = 0;
			FrameTx.dataByte4 = 0;
			if(endianess == BIG_ENDIAN)
			{
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			else if(endianess == LITTLE_ENDIAN)
			{
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			FrameTx.dataByte1 = 0;
			FrameTx.dataByte0 = READ_MAXWELL;
			break;
		case GET_MODULE_PANEL_TEMPERATURE:
			FrameTx.dataByte7 = 0;
			FrameTx.dataByte6 = 0;
			FrameTx.dataByte5 = 0;
			FrameTx.dataByte4 = 0;
			if(endianess == BIG_ENDIAN)
			{
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			else if(endianess == LITTLE_ENDIAN)
			{
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			FrameTx.dataByte1 = 0;
			FrameTx.dataByte0 = READ_MAXWELL;
			break;
		case GET_TEMPERATURE_PFC_BOARD:
			FrameTx.dataByte7 = 0;
			FrameTx.dataByte6 = 0;
			FrameTx.dataByte5 = 0;
			FrameTx.dataByte4 = 0;
			if(endianess == BIG_ENDIAN)
			{
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			else if(endianess == LITTLE_ENDIAN)
			{
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			FrameTx.dataByte1 = 0;
			FrameTx.dataByte0 = READ_MAXWELL;
			break;
		case GET_ALARM_STATUS:
			FrameTx.dataByte7 = 0;
			FrameTx.dataByte6 = 0;
			FrameTx.dataByte5 = 0;
			FrameTx.dataByte4 = 0;
			if(endianess == BIG_ENDIAN)
			{
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			else if(endianess == LITTLE_ENDIAN)
			{
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			FrameTx.dataByte1 = 0;
			FrameTx.dataByte0 = READ_MAXWELL;
			break;
		case GET_INPUT_POWER:
			FrameTx.dataByte7 = 0;
			FrameTx.dataByte6 = 0;
			FrameTx.dataByte5 = 0;
			FrameTx.dataByte4 = 0;
			if(endianess == BIG_ENDIAN)
			{
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			else if(endianess == LITTLE_ENDIAN)
			{
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			FrameTx.dataByte1 = 0;
			FrameTx.dataByte0 = READ_MAXWELL;
			break;
		case GET_CURRENT_LIMIT_POINT:
			FrameTx.dataByte7 = 0;
			FrameTx.dataByte6 = 0;
			FrameTx.dataByte5 = 0;
			FrameTx.dataByte4 = 0;
			if(endianess == BIG_ENDIAN)
			{
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			else if(endianess == LITTLE_ENDIAN)
			{
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			FrameTx.dataByte1 = 0;
			FrameTx.dataByte0 = READ_MAXWELL;
			break;
		case GET_RATED_OUTPUT_POWER:
			FrameTx.dataByte7 = 0;
			FrameTx.dataByte6 = 0;
			FrameTx.dataByte5 = 0;
			FrameTx.dataByte4 = 0;
			if(endianess == BIG_ENDIAN)
			{
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			else if(endianess == LITTLE_ENDIAN)
			{
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			FrameTx.dataByte1 = 0;
			FrameTx.dataByte0 = READ_MAXWELL;
			break;
		case GET_RATED_OUTPUT_CURRENT:
			FrameTx.dataByte7 = 0;
			FrameTx.dataByte6 = 0;
			FrameTx.dataByte5 = 0;
			FrameTx.dataByte4 = 0;
			if(endianess == BIG_ENDIAN)
			{
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			else if(endianess == LITTLE_ENDIAN)
			{
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			FrameTx.dataByte1 = 0;
			FrameTx.dataByte0 = READ_MAXWELL;
			break;
		case SET_ALTITUDE:
			if(communication_type_status == BROADCAST)
			{
				uint32_t temp_converted_word = (uint32_t)(maxwell_parameter_broadcast.setaltitude);
				if(endianess == BIG_ENDIAN)
				{
					FrameTx.dataByte7 = (uint8_t)(temp_converted_word >> LSW_LSB_SHIFT);
					FrameTx.dataByte6 = (uint8_t)(temp_converted_word >> LSW_MSB_SHIFT);
					FrameTx.dataByte5 = (uint8_t)(temp_converted_word >> MSW_LSB_SHIFT);
					FrameTx.dataByte4 = (uint8_t)(temp_converted_word >> MSW_MSB_SHIFT);
				}
				else if(endianess == LITTLE_ENDIAN)
				{
					FrameTx.dataByte4 = (uint8_t)(temp_converted_word >> LSW_LSB_SHIFT);
					FrameTx.dataByte5 = (uint8_t)(temp_converted_word >> LSW_MSB_SHIFT);
					FrameTx.dataByte6 = (uint8_t)(temp_converted_word >> MSW_LSB_SHIFT);
					FrameTx.dataByte7 = (uint8_t)(temp_converted_word >> MSW_MSB_SHIFT);
				}
			}
			else
			{
				uint32_t temp_converted_word = (uint32_t)(maxwell_parameter[module_current_address-1].setaltitude);
				if(endianess == BIG_ENDIAN)
				{
					FrameTx.dataByte7 = (uint8_t)(temp_converted_word >> LSW_LSB_SHIFT);
					FrameTx.dataByte6 = (uint8_t)(temp_converted_word >> LSW_MSB_SHIFT);
					FrameTx.dataByte5 = (uint8_t)(temp_converted_word >> MSW_LSB_SHIFT);
					FrameTx.dataByte4 = (uint8_t)(temp_converted_word >> MSW_MSB_SHIFT);
				}
				else if(endianess == LITTLE_ENDIAN)
				{
					FrameTx.dataByte4 = (uint8_t)(temp_converted_word >> LSW_LSB_SHIFT);
					FrameTx.dataByte5 = (uint8_t)(temp_converted_word >> LSW_MSB_SHIFT);
					FrameTx.dataByte6 = (uint8_t)(temp_converted_word >> MSW_LSB_SHIFT);
					FrameTx.dataByte7 = (uint8_t)(temp_converted_word >> MSW_MSB_SHIFT);
				}
			}
			if(endianess == BIG_ENDIAN)
			{
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			else if(endianess == LITTLE_ENDIAN)
			{
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			FrameTx.dataByte1 = 0;
			FrameTx.dataByte0 = SET_MAXWELL;
			break;
		case SET_ADDRESS_ASSIGNMENT_MODE:
			if(communication_type_status == BROADCAST)
			{
				uint32_t temp_converted_word = (uint32_t)((uint32_t)(maxwell_parameter_broadcast.setaddressassignmentmode) << MSW_LSB_SHIFT);
				if(endianess == BIG_ENDIAN)
				{
					FrameTx.dataByte7 = (uint8_t)(temp_converted_word >> LSW_LSB_SHIFT);
					FrameTx.dataByte6 = (uint8_t)(temp_converted_word >> LSW_MSB_SHIFT);
					FrameTx.dataByte5 = (uint8_t)(temp_converted_word >> MSW_LSB_SHIFT);
					FrameTx.dataByte4 = (uint8_t)(temp_converted_word >> MSW_MSB_SHIFT);
				}
				else if(endianess == LITTLE_ENDIAN)
				{
					FrameTx.dataByte4 = (uint8_t)(temp_converted_word >> LSW_LSB_SHIFT);
					FrameTx.dataByte5 = (uint8_t)(temp_converted_word >> LSW_MSB_SHIFT);
					FrameTx.dataByte6 = (uint8_t)(temp_converted_word >> MSW_LSB_SHIFT);
					FrameTx.dataByte7 = (uint8_t)(temp_converted_word >> MSW_MSB_SHIFT);
				}
			}
			else
			{
				uint32_t temp_converted_word = (uint32_t)((uint32_t)(maxwell_parameter[module_current_address-1].setaddressassignmentmode) << MSW_LSB_SHIFT);
				if(endianess == BIG_ENDIAN)
				{
					FrameTx.dataByte7 = (uint8_t)(temp_converted_word >> LSW_LSB_SHIFT);
					FrameTx.dataByte6 = (uint8_t)(temp_converted_word >> LSW_MSB_SHIFT);
					FrameTx.dataByte5 = (uint8_t)(temp_converted_word >> MSW_LSB_SHIFT);
					FrameTx.dataByte4 = (uint8_t)(temp_converted_word >> MSW_MSB_SHIFT);
				}
				else if(endianess == LITTLE_ENDIAN)
				{
					FrameTx.dataByte4 = (uint8_t)(temp_converted_word >> LSW_LSB_SHIFT);
					FrameTx.dataByte5 = (uint8_t)(temp_converted_word >> LSW_MSB_SHIFT);
					FrameTx.dataByte6 = (uint8_t)(temp_converted_word >> MSW_LSB_SHIFT);
					FrameTx.dataByte7 = (uint8_t)(temp_converted_word >> MSW_MSB_SHIFT);
				}
			}
			if(endianess == BIG_ENDIAN)
			{
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			else if(endianess == LITTLE_ENDIAN)
			{
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			FrameTx.dataByte1 = 0;
			FrameTx.dataByte0 = SET_MAXWELL;
			break;
		case SET_OUTPUT_OVERVOLTAGE:
			if(communication_type_status == BROADCAST)
			{
				uint32_t temp_converted_word = IEEEFLOAT2WORDCONVERSION(maxwell_parameter_broadcast.setovervoltage);
				if(endianess == BIG_ENDIAN)
				{
					FrameTx.dataByte7 = (uint8_t)(temp_converted_word >> LSW_LSB_SHIFT);
					FrameTx.dataByte6 = (uint8_t)(temp_converted_word >> LSW_MSB_SHIFT);
					FrameTx.dataByte5 = (uint8_t)(temp_converted_word >> MSW_LSB_SHIFT);
					FrameTx.dataByte4 = (uint8_t)(temp_converted_word >> MSW_MSB_SHIFT);
				}
				else if(endianess == LITTLE_ENDIAN)
				{
					FrameTx.dataByte4 = (uint8_t)(temp_converted_word >> LSW_LSB_SHIFT);
					FrameTx.dataByte5 = (uint8_t)(temp_converted_word >> LSW_MSB_SHIFT);
					FrameTx.dataByte6 = (uint8_t)(temp_converted_word >> MSW_LSB_SHIFT);
					FrameTx.dataByte7 = (uint8_t)(temp_converted_word >> MSW_MSB_SHIFT);
				}
			}
			else
			{
				uint32_t temp_converted_word = IEEEFLOAT2WORDCONVERSION(maxwell_parameter[module_current_address-1].setovervoltage);
				if(endianess == BIG_ENDIAN)
				{
					FrameTx.dataByte7 = (uint8_t)(temp_converted_word >> LSW_LSB_SHIFT);
					FrameTx.dataByte6 = (uint8_t)(temp_converted_word >> LSW_MSB_SHIFT);
					FrameTx.dataByte5 = (uint8_t)(temp_converted_word >> MSW_LSB_SHIFT);
					FrameTx.dataByte4 = (uint8_t)(temp_converted_word >> MSW_MSB_SHIFT);
				}
				else if(endianess == LITTLE_ENDIAN)
				{
					FrameTx.dataByte4 = (uint8_t)(temp_converted_word >> LSW_LSB_SHIFT);
					FrameTx.dataByte5 = (uint8_t)(temp_converted_word >> LSW_MSB_SHIFT);
					FrameTx.dataByte6 = (uint8_t)(temp_converted_word >> MSW_LSB_SHIFT);
					FrameTx.dataByte7 = (uint8_t)(temp_converted_word >> MSW_MSB_SHIFT);
				}
			}
			if(endianess == BIG_ENDIAN)
			{
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			else if(endianess == LITTLE_ENDIAN)
			{
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			FrameTx.dataByte1 = 0;
			FrameTx.dataByte0 = SET_MAXWELL;
			break;
		case SET_OVERVOLTAGE_RESET:
			if(communication_type_status == BROADCAST)
			{
				uint32_t temp_converted_word = (uint32_t)((uint32_t)(maxwell_parameter_broadcast.setovervoltagereset) << MSW_LSB_SHIFT);
				if(endianess == BIG_ENDIAN)
				{
					FrameTx.dataByte7 = (uint8_t)(temp_converted_word >> LSW_LSB_SHIFT);
					FrameTx.dataByte6 = (uint8_t)(temp_converted_word >> LSW_MSB_SHIFT);
					FrameTx.dataByte5 = (uint8_t)(temp_converted_word >> MSW_LSB_SHIFT);
					FrameTx.dataByte4 = (uint8_t)(temp_converted_word >> MSW_MSB_SHIFT);
				}
				else if(endianess == LITTLE_ENDIAN)
				{
					FrameTx.dataByte4 = (uint8_t)(temp_converted_word >> LSW_LSB_SHIFT);
					FrameTx.dataByte5 = (uint8_t)(temp_converted_word >> LSW_MSB_SHIFT);
					FrameTx.dataByte6 = (uint8_t)(temp_converted_word >> MSW_LSB_SHIFT);
					FrameTx.dataByte7 = (uint8_t)(temp_converted_word >> MSW_MSB_SHIFT);
				}
			}
			else
			{
				uint32_t temp_converted_word = (uint32_t)((uint32_t)(maxwell_parameter[module_current_address-1].setovervoltagereset) << MSW_LSB_SHIFT);
				if(endianess == BIG_ENDIAN)
				{
					FrameTx.dataByte7 = (uint8_t)(temp_converted_word >> LSW_LSB_SHIFT);
					FrameTx.dataByte6 = (uint8_t)(temp_converted_word >> LSW_MSB_SHIFT);
					FrameTx.dataByte5 = (uint8_t)(temp_converted_word >> MSW_LSB_SHIFT);
					FrameTx.dataByte4 = (uint8_t)(temp_converted_word >> MSW_MSB_SHIFT);
				}
				else if(endianess == LITTLE_ENDIAN)
				{
					FrameTx.dataByte4 = (uint8_t)(temp_converted_word >> LSW_LSB_SHIFT);
					FrameTx.dataByte5 = (uint8_t)(temp_converted_word >> LSW_MSB_SHIFT);
					FrameTx.dataByte6 = (uint8_t)(temp_converted_word >> MSW_LSB_SHIFT);
					FrameTx.dataByte7 = (uint8_t)(temp_converted_word >> MSW_MSB_SHIFT);
				}
			}
			if(endianess == BIG_ENDIAN)
			{
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			else if(endianess == LITTLE_ENDIAN)
			{
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			FrameTx.dataByte1 = 0;
			FrameTx.dataByte0 = SET_MAXWELL;
			break;
		case SET_OVERVOLTAGE_PROTECTION:
			if(communication_type_status == BROADCAST)
			{
				uint32_t temp_converted_word = (uint32_t)((uint32_t)(maxwell_parameter_broadcast.setovervoltageprotection) << MSW_LSB_SHIFT);
				if(endianess == BIG_ENDIAN)
				{
					FrameTx.dataByte7 = (uint8_t)(temp_converted_word >> LSW_LSB_SHIFT);
					FrameTx.dataByte6 = (uint8_t)(temp_converted_word >> LSW_MSB_SHIFT);
					FrameTx.dataByte5 = (uint8_t)(temp_converted_word >> MSW_LSB_SHIFT);
					FrameTx.dataByte4 = (uint8_t)(temp_converted_word >> MSW_MSB_SHIFT);
				}
				else if(endianess == LITTLE_ENDIAN)
				{
					FrameTx.dataByte4 = (uint8_t)(temp_converted_word >> LSW_LSB_SHIFT);
					FrameTx.dataByte5 = (uint8_t)(temp_converted_word >> LSW_MSB_SHIFT);
					FrameTx.dataByte6 = (uint8_t)(temp_converted_word >> MSW_LSB_SHIFT);
					FrameTx.dataByte7 = (uint8_t)(temp_converted_word >> MSW_MSB_SHIFT);
				}
			}
			else
			{
				uint32_t temp_converted_word = (uint32_t)((uint32_t)(maxwell_parameter[module_current_address-1].setovervoltageprotection) << MSW_LSB_SHIFT);
				if(endianess == BIG_ENDIAN)
				{
					FrameTx.dataByte7 = (uint8_t)(temp_converted_word >> LSW_LSB_SHIFT);
					FrameTx.dataByte6 = (uint8_t)(temp_converted_word >> LSW_MSB_SHIFT);
					FrameTx.dataByte5 = (uint8_t)(temp_converted_word >> MSW_LSB_SHIFT);
					FrameTx.dataByte4 = (uint8_t)(temp_converted_word >> MSW_MSB_SHIFT);
				}
				else if(endianess == LITTLE_ENDIAN)
				{
					FrameTx.dataByte4 = (uint8_t)(temp_converted_word >> LSW_LSB_SHIFT);
					FrameTx.dataByte5 = (uint8_t)(temp_converted_word >> LSW_MSB_SHIFT);
					FrameTx.dataByte6 = (uint8_t)(temp_converted_word >> MSW_LSB_SHIFT);
					FrameTx.dataByte7 = (uint8_t)(temp_converted_word >> MSW_MSB_SHIFT);
				}
			}
			if(endianess == BIG_ENDIAN)
			{
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			else if(endianess == LITTLE_ENDIAN)
			{
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			FrameTx.dataByte1 = 0;
			FrameTx.dataByte0 = SET_MAXWELL;
			break;
		case SET_SHORT_CIRCUIT_RESET:
			if(communication_type_status == BROADCAST)
			{
				uint32_t temp_converted_word = (uint32_t)((uint32_t)(maxwell_parameter_broadcast.setshortcircuitreset) << MSW_LSB_SHIFT);
				if(endianess == BIG_ENDIAN)
				{
					FrameTx.dataByte7 = (uint8_t)(temp_converted_word >> LSW_LSB_SHIFT);
					FrameTx.dataByte6 = (uint8_t)(temp_converted_word >> LSW_MSB_SHIFT);
					FrameTx.dataByte5 = (uint8_t)(temp_converted_word >> MSW_LSB_SHIFT);
					FrameTx.dataByte4 = (uint8_t)(temp_converted_word >> MSW_MSB_SHIFT);
				}
				else if(endianess == LITTLE_ENDIAN)
				{
					FrameTx.dataByte4 = (uint8_t)(temp_converted_word >> LSW_LSB_SHIFT);
					FrameTx.dataByte5 = (uint8_t)(temp_converted_word >> LSW_MSB_SHIFT);
					FrameTx.dataByte6 = (uint8_t)(temp_converted_word >> MSW_LSB_SHIFT);
					FrameTx.dataByte7 = (uint8_t)(temp_converted_word >> MSW_MSB_SHIFT);
				}
			}
			else
			{
				uint32_t temp_converted_word = (uint32_t)((uint32_t)(maxwell_parameter[module_current_address-1].setshortcircuitreset) << MSW_LSB_SHIFT);
				if(endianess == BIG_ENDIAN)
				{
					FrameTx.dataByte7 = (uint8_t)(temp_converted_word >> LSW_LSB_SHIFT);
					FrameTx.dataByte6 = (uint8_t)(temp_converted_word >> LSW_MSB_SHIFT);
					FrameTx.dataByte5 = (uint8_t)(temp_converted_word >> MSW_LSB_SHIFT);
					FrameTx.dataByte4 = (uint8_t)(temp_converted_word >> MSW_MSB_SHIFT);
				}
				else if(endianess == LITTLE_ENDIAN)
				{
					FrameTx.dataByte4 = (uint8_t)(temp_converted_word >> LSW_LSB_SHIFT);
					FrameTx.dataByte5 = (uint8_t)(temp_converted_word >> LSW_MSB_SHIFT);
					FrameTx.dataByte6 = (uint8_t)(temp_converted_word >> MSW_LSB_SHIFT);
					FrameTx.dataByte7 = (uint8_t)(temp_converted_word >> MSW_MSB_SHIFT);
				}
			}
			if(endianess == BIG_ENDIAN)
			{
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			else if(endianess == LITTLE_ENDIAN)
			{
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			FrameTx.dataByte1 = 0;
			FrameTx.dataByte0 = SET_MAXWELL;
			break;
		case GET_ALTITUDE:
			FrameTx.dataByte7 = 0;
			FrameTx.dataByte6 = 0;
			FrameTx.dataByte5 = 0;
			FrameTx.dataByte4 = 0;
			if(endianess == BIG_ENDIAN)
			{
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			else if(endianess == LITTLE_ENDIAN)
			{
				FrameTx.dataByte2 = (uint8_t)(reg_val >> LSW_LSB_SHIFT);
				FrameTx.dataByte3 = (uint8_t)(reg_val >> LSW_MSB_SHIFT);
			}
			FrameTx.dataByte1 = 0;
			FrameTx.dataByte0 = READ_MAXWELL;
			break;
		default:
			break;
	}
	FrameTx.format = kFLEXCAN_FrameFormatExtend;
	FrameTx.id = FLEXCAN_ID_EXT(id);
	FrameTx.length = (uint8_t)DLC;
	FrameTx.type = kFLEXCAN_FrameTypeData;
	CAN1_tx_mb_transfer.mbIdx = idx;
	}
	else if(!transmitflag && !store_received_data)
	{
		FrameRx.dataByte0 = 0x00;
		FrameRx.dataByte1 = 0x00;
		FrameRx.dataByte2 = 0x00;
		FrameRx.dataByte3 = 0x00;
		FrameRx.dataByte4 = 0x00;
		FrameRx.dataByte5 = 0x00;
		FrameRx.dataByte6 = 0x00;
		FrameRx.dataByte7 = 0x00;
		FrameRx.format = (uint8_t)kFLEXCAN_FrameFormatExtend;
		FrameRx.id = FLEXCAN_ID_EXT(id);
		FrameRx.length = (uint8_t)DLC;
		FrameRx.type = (uint8_t)kFLEXCAN_FrameTypeData;
		CAN1_rx_mb_transfer.mbIdx = idx;
		(void)FLEXCAN_TransferReceiveNonBlocking(CAN1_PERIPHERAL, &CAN1_handle, &CAN1_rx_mb_transfer);
	}
	else if(store_received_data)
	{
		received_module_address = (uint8_t)(FrameRx.id >> SOURCE_ADDRESS_SHIFT_MAXWELL) + 1;
		received_reg_val = (uint16_t)(((uint16_t)FrameRx.dataByte2 << LSW_MSB_SHIFT) | ((uint16_t)FrameRx.dataByte3 << LSW_LSB_SHIFT));
		received_datatype = (uint8_t)(FrameRx.dataByte0);
		received_errorcode = (uint8_t)(FrameRx.dataByte1);
		if(received_errorcode == READ_RESPONSE_NORMAL_MAXWELL)
		{
			store_received_frame_maxwell(received_module_address, received_reg_val, BIG_ENDIAN, received_datatype);
//			STORE_CAN_RECEIVE_FRAME();
		}
		else
		{
			transmit_complete_flag = 0;
			CAN_transmit_flag = 0;
			receive_complete_flag = 0;
			Maxwellfunction();
		}
	}
}

void initialize_receive_buffer_maxwell()
{
	received_module_address = 1;
	received_reg_val = GET_MODULE_VOLTAGE;
	idx = 33;
	while(idx <= 37)
    {
    	id = construct_messageID_maxwell(group_no, PTP, PROTOCOL_NO_MAXWELL, CONTROLLER_ADDRESS_MAXWELL, (received_module_address - 1));
    	CAN_frame_maxwell(id, received_reg_val, idx, BIG_ENDIAN, false, false);
		received_module_address++;
		idx++;
		if(idx == 35)
			group_no++;
		if(idx == 37)
			received_module_address = 2;
    }
	group_no = 1;
    maxwell_parameter_broadcast.setaddressassignmentmode 				= MANUAL;
    maxwell_parameter_broadcast.setaltitude 							= 2500;
    maxwell_parameter_broadcast.setboot 								= SHUTDOWN;
    maxwell_parameter_broadcast.setcurrentlimit 						= 0;	//5A
    maxwell_parameter_broadcast.setgroupno 								= group_no;
    maxwell_parameter_broadcast.setoutputvoltage 						= 200.0;
    maxwell_parameter_broadcast.setovervoltage 							= 1000.0;
    maxwell_parameter_broadcast.setovervoltageprotection 				= ALLOW;
    maxwell_parameter_broadcast.setovervoltagereset 					= RESET;
    maxwell_parameter_broadcast.setshortcircuitreset 					= RESET;

    for(uint8_t i=1;i<=no_of_guns;i++)
    {
    	maxwell_parameter_intragroup_broadcast[i-1].setoutputvoltage 	= 200.0;
    	maxwell_parameter_intragroup_broadcast[i-1].setcurrentlimit 	= 0;	//5A
    	maxwell_parameter_intragroup_broadcast[i-1].setboot 			= SHUTDOWN;
    }

    for(uint8_t i=1;i<=MODULE_MAX_ADDRESS;i++)
    {
    	bootMaxwell[i-1] = SHUTDOWN;
        maxwell_parameter[i-1].setaddressassignmentmode 				= MANUAL;
        maxwell_parameter[i-1].setaltitude 								= 2500;
        maxwell_parameter[i-1].setboot 									= SHUTDOWN;
        maxwell_parameter[i-1].setcurrentlimit 							= 0;	//5A
        maxwell_parameter[i-1].setgroupno 								= group_no;
        maxwell_parameter[i-1].setoutputvoltage 						= 200.0;
        maxwell_parameter[i-1].setovervoltage 							= 1000.0;
        maxwell_parameter[i-1].setovervoltageprotection 				= ALLOW;
        maxwell_parameter[i-1].setovervoltagereset 						= RESET;
        maxwell_parameter[i-1].setshortcircuitreset 					= RESET;
    }

}

void MaxwellCommunication()
{
	/*iter1:- messageType: BROADCAST, module_current_address: MODULE_BROADCAST_ADDRESS, set_output_voltage_broadcast: false, reg_val: SET_OUTPUT_VOLTAGE, group_no_set_once_flag: 0, no_of_times_groupno_set: 0, idx: 35, id: 0x060f8009, group_no: 1, */
	if(moduleType == Maxwell)
	{
	if(messageType == BROADCAST)	//iter1:- true,
	{
		if(module_current_address != MODULE_BROADCAST_ADDRESS)	//iter1:- false,
		{
			module_current_address = MODULE_BROADCAST_ADDRESS;
			if(set_output_voltage_broadcast)
				reg_val = SET_OUTPUT_VOLTAGE;
			else
			{
				if(!group_no_set_once_flag)
					reg_val = SET_GROUP_NO;
				else
				{
					if(!setaltitudeflag)
						reg_val = SET_ALTITUDE;
					else if(!setaddressmodeflag)
						reg_val = SET_ADDRESS_ASSIGNMENT_MODE;
					else if(!setoutputovervoltageflag)
						reg_val = SET_OUTPUT_OVERVOLTAGE;
					else if(!setovervoltageresetflag)
						reg_val = SET_OVERVOLTAGE_RESET;
					else if(!setovervoltageprotectionflag)
						reg_val = SET_OVERVOLTAGE_PROTECTION;
					else if(!setshortcircuitresetflag)
						reg_val = SET_SHORT_CIRCUIT_RESET;
					else
					{
						messageSequencing();
//						MODULE_NEXT_MESSAGE_TRANSFER_COMPLETE_FLAG = false;
					}
				}
			}
		}
		if(idx != 41)	//iter1:- true,
			idx = 41;	//iter1:- idx: 41,
	}
	else	//iter1:- false,
	{
			if(module_current_address == MODULE_BROADCAST_ADDRESS)
			{
				module_current_address = 1;
				if(!set_output_voltage_broadcast)
					reg_val = SET_OUTPUT_VOLTAGE;
				else
					reg_val = SET_CURRENT_LIMIT_POINT;
			}
			if(idx < 42)
				idx = 42;
	}
	}
	else if(moduleType == Belectriq)
	{
		if(messageType == BROADCAST)	//iter1:- true,
		{
			if(module_current_address != INTRAGROUP_BROADCAST_ADDR_MAXWELL)	//iter1:- false,
			{
				module_current_address = INTRAGROUP_BROADCAST_ADDR_MAXWELL;
				reg_val = SET_OUTPUT_VOLTAGE;
				idx = 41;
				group_no = 1;
			}
		}
		else
		{
			if(module_current_address == INTRAGROUP_BROADCAST_ADDR_MAXWELL)
			{
				module_current_address = 1;
				reg_val = GET_MODULE_VOLTAGE;
				idx = 45;
				group_no = 1;
			}
		}
	}

	if(!CAN_transmit_flag)	//iter1:- true,
	{
		if(moduleType == Maxwell)
		{
			if(reg_val == SET_GROUP_NO)	//iter1:- false,
				id = construct_messageID_maxwell(input_group_no, messageType, PROTOCOL_NO_MAXWELL, module_current_address, CONTROLLER_ADDRESS_MAXWELL);
			else	//iter1:- true,
				id = construct_messageID_maxwell(group_no, messageType, PROTOCOL_NO_MAXWELL, module_current_address, CONTROLLER_ADDRESS_MAXWELL);	//id: 0x0607ff81,
		}
		else if(moduleType == Belectriq)
		{
			id = construct_messageID_maxwell(group_no, messageType, PROTOCOL_NO_MAXWELL, module_current_address, CONTROLLER_ADDRESS_MAXWELL);	//id: 0x0607ff81,
		}

//	id = construct_messageID_maxwell(group_no, messageType, PROTOCOL_NO_MAXWELL, module_current_address, CONTROLLER_ADDRESS_MAXWELL);
		/*iter1:- messageType: BROADCAST, module_current_address: MODULE_BROADCAST_ADDRESS, set_output_voltage_broadcast: false, reg_val: SET_OUTPUT_VOLTAGE, group_no_set_once_flag: 0, no_of_times_groupno_set: 0, idx: 41, id: 0x0607ff81, group_no: 1, */
		CAN_frame_maxwell(id, reg_val, idx, BIG_ENDIAN, true, false);
	}
	/*iter1:- messageType: BROADCAST, module_current_address: MODULE_BROADCAST_ADDRESS, set_output_voltage_broadcast: false, reg_val: SET_OUTPUT_VOLTAGE, group_no_set_once_flag: 0, no_of_times_groupno_set: 0, idx: 41, id: 0x0607ff81, group_no: 1, FrameTx.id: 0x0607ff81, CAN1_tx_mb_transfer.mbIdx: 41*/
	CAN_transmit();
}

uint32_t IEEEFLOAT2WORDCONVERSION(float parameter)
{
	uint32_t* converted_word = (uint32_t*)&parameter;
	return *converted_word;
}

void delayfunction(bool transmit)
{
	if(transmit)
	{
		if(!delayCompleted)
			Delay7(1500, &delayCompleted);
		else
		{
			if(commissueflag == 0)
			{
				commissueflag = 1;
//					LPUART_WriteBlocking(LPUART5, "CommIssue!\n", 11);
			}
//			display("MOD2\n\r", 6);
			WDOG_Refresh(WDOG1);
			for(int i=1; i<=MODULE_MAX_ADDRESS; i++)
				MODULE_COUNTER_FLAG3[i-1]++;
			if(moduleType == Tonhe)
				Tonhefunction();
			else if(moduleType == Maxwell || moduleType == Belectriq)
				Maxwellfunction();
			CAN_transmit_flag = 0;
			transmit_complete_flag = 0;
			delayCompleted = false;
			receive_complete_flag = 0;
		}
	}
	else
	{
		if(!receive_complete_flag)
		{
			timeout_flag[15] = 1;
			if(timeout_complete_flag[20] == 1)
			{
				timeout_counter[21] = 0;
				timeout_complete_flag[20] = 0;
				timeout_flag[15] = 0;
				if(commissueflag == 0)
				{
					commissueflag = 1;
				}
				for(int i=1; i<=MODULE_MAX_ADDRESS; i++)
					MODULE_COUNTER_FLAG3[i-1]++;
				if(moduleType == Maxwell || moduleType == Belectriq)
					Maxwellfunction();
				CAN_transmit_flag = 0;
				transmit_complete_flag = 0;
				delay2Completed = false;
				receive_complete_flag = 0;
			}
//		if(!delay2Completed)
//			Delay2(10000, &delay2Completed);
//		else
//		{
//			if(commissueflag == 0)
//			{
//				commissueflag = 1;
////					LPUART_WriteBlocking(LPUART5, "CommIssue!\n", 11);
//			}
//			for(int i=1; i<=MODULE_MAX_ADDRESS; i++)
//				MODULE_COUNTER_FLAG3[i-1]++;
//			if(moduleType == Maxwell || moduleType == Belectriq)
//				Maxwellfunction();
//			CAN_transmit_flag = 0;
//			transmit_complete_flag = 0;
//			delay2Completed = false;
//			receive_complete_flag = 0;
//		}
		}
	}
}

void Tonhefunction()
{
	MODULE_CAN_TRANSFER_COMPLETE_FLAG = true;
	switch(PGN)
	{
		case MODULE_START_STOP_BROADCAST:
			PGN = MODULE_PARAMETER_SETTING_BROADCAST;
//					messageType = BROADCAST;
			break;
		case MODULE_PARAMETER_SETTING_BROADCAST:
			PGN = MODULE_TIMING_COMMAND_BROADCAST;
//					messageType = BROADCAST;
			break;
		case MODULE_TIMING_COMMAND_BROADCAST:
			if(!any_charging_module_ON())
				PGN = INPUT_MODE_CONFIGURATION_BROADCAST;
			else
				PGN = MODULE_START_STOP_BROADCAST;
//					messageType = BROADCAST;
			break;
		case INPUT_MODE_CONFIGURATION_BROADCAST:
			if(!any_charging_module_ON())
				PGN = ADDRESS_SETTING_SELECTION_BROADCAST;
			else
				PGN = MODULE_START_STOP_BROADCAST;
//					messageType = BROADCAST;
			break;
		case ADDRESS_SETTING_SELECTION_BROADCAST:
			PGN = MODULE_START_STOP_BROADCAST;
			delay6Completed = false;
//					messageType = BROADCAST;
			break;
		case MODULE_ADDRESS_SETTING_SPECIFIC:
			PGN = START_STOP_OVER_UNDERVOLTAGE_SETT;
//					messageType = PTP;
			break;
		case START_STOP_OVER_UNDERVOLTAGE_SETT:
			if(module_current_address == MODULE_MAX_ADDRESS)
				module_current_address = 1;
			else if(module_current_address < MODULE_MAX_ADDRESS)
				module_current_address++;
//			PGN = MODULE_ADDRESS_SETTING_SPECIFIC;
//					messageType = PTP;
			break;
		default:
			break;
	}
	checkModuleStatus();
}

bool any_charging_module_ON()
{
	for(int i=0; i<MODULE_MAX_ADDRESS;i++)
	{
		if(charging_module_state[i].charging_module_state == ON)
			return true;
	}
	return false;
}

void Maxwellfunction()
{
	/*iter1:- messageType: BROADCAST, module_current_address: MODULE_BROADCAST_ADDRESS, set_output_voltage_broadcast: false, reg_val: SET_OUTPUT_VOLTAGE, group_no_set_once_flag: 0, no_of_times_groupno_set: 0, idx: 41, id: 0x0607ff81, group_no: 1, FrameTx.id: 0x0607ff81, CAN1_tx_mb_transfer.mbIdx: 41*/
//	if(moduleType == Maxwell)
		MODULE_CAN_TRANSFER_COMPLETE_FLAG = true;
		switch(reg_val)
		{
			case SET_OUTPUT_VOLTAGE:	//iter1:- true,
				if(moduleType == Maxwell)
				{
					if(messageType == PTP)	//iter1:- false,
						reg_val = SET_CURRENT_LIMIT_POINT;
					else	//iter1:- true,
					{
						if(!group_no_set_once_flag)	//iter1:- true,
							reg_val = SET_GROUP_NO;	//iter1:- reg_val: SET_GROUP_NO,
						else	//iter1:- false,
						{
							if(!setaltitudeflag)
								reg_val = SET_ALTITUDE;
							else if(!setaddressmodeflag)
								reg_val = SET_ADDRESS_ASSIGNMENT_MODE;
							else if(!setoutputovervoltageflag)
								reg_val = SET_OUTPUT_OVERVOLTAGE;
							else if(!setovervoltageresetflag)
								reg_val = SET_OVERVOLTAGE_RESET;
							else if(!setovervoltageprotectionflag)
								reg_val = SET_OVERVOLTAGE_PROTECTION;
							else if(!setshortcircuitresetflag)
								reg_val = SET_SHORT_CIRCUIT_RESET;
							else
							{
								messageSequencing();
								MODULE_NEXT_MESSAGE_TRANSFER_COMPLETE_FLAG = false;
							}
						}
					}
				}
				else if(moduleType == Belectriq)
				{
					reg_val = SET_CURRENT_LIMIT_POINT;
				}
				break;
			case SET_CURRENT_LIMIT_POINT:
				if(moduleType == Maxwell)
				{
					if(messageType == PTP)
						reg_val = SET_BOOT;
					else
					{
						if(!group_no_set_once_flag)
							reg_val = SET_GROUP_NO;
						else
						{
							if(!setaltitudeflag)
								reg_val = SET_ALTITUDE;
							else if(!setaddressmodeflag)
								reg_val = SET_ADDRESS_ASSIGNMENT_MODE;
							else if(!setoutputovervoltageflag)
								reg_val = SET_OUTPUT_OVERVOLTAGE;
							else if(!setovervoltageresetflag)
								reg_val = SET_OVERVOLTAGE_RESET;
							else if(!setovervoltageprotectionflag)
								reg_val = SET_OVERVOLTAGE_PROTECTION;
							else if(!setshortcircuitresetflag)
								reg_val = SET_SHORT_CIRCUIT_RESET;
							else
							{
								messageSequencing();
								MODULE_NEXT_MESSAGE_TRANSFER_COMPLETE_FLAG = false;
							}
						}
					}
				}
				else if(moduleType == Belectriq)
				{
					reg_val = SET_BOOT;
				}
				break;
			case SET_BOOT:
				if(moduleType == Maxwell)
				{
					if(messageType == PTP)
					{
						messageSequencing();
						MODULE_NEXT_MESSAGE_TRANSFER_COMPLETE_FLAG = false;
					}
					else
					{
						if(!group_no_set_once_flag)
							reg_val = SET_GROUP_NO;
						else
						{
							if(!setaltitudeflag)
								reg_val = SET_ALTITUDE;
							else if(!setaddressmodeflag)
								reg_val = SET_ADDRESS_ASSIGNMENT_MODE;
							else if(!setoutputovervoltageflag)
								reg_val = SET_OUTPUT_OVERVOLTAGE;
							else if(!setovervoltageresetflag)
								reg_val = SET_OVERVOLTAGE_RESET;
							else if(!setovervoltageprotectionflag)
								reg_val = SET_OVERVOLTAGE_PROTECTION;
							else if(!setshortcircuitresetflag)
								reg_val = SET_SHORT_CIRCUIT_RESET;
							else
							{
								messageSequencing();
								MODULE_NEXT_MESSAGE_TRANSFER_COMPLETE_FLAG = false;
							}
						}
					}
//					reg_val = SET_GROUP_NO;
				}
				else if(moduleType == Belectriq)
				{
					if(group_no < 1)
					{
						idx++;
						group_no++;
						reg_val = SET_OUTPUT_VOLTAGE;
					}
					else
					{
						reg_val = GET_MODULE_VOLTAGE;
						module_current_address = 1;
						idx = 45;
						group_no = 1;
						messageType = PTP;
						MODULE_NEXT_MESSAGE_TRANSFER_COMPLETE_FLAG = false;
					}
				}
				break;
			case SET_GROUP_NO:
				if(!setaltitudeflag)
					reg_val = SET_ALTITUDE;
				else if(!setaddressmodeflag)
					reg_val = SET_ADDRESS_ASSIGNMENT_MODE;
				else if(!setoutputovervoltageflag)
					reg_val = SET_OUTPUT_OVERVOLTAGE;
				else if(!setovervoltageresetflag)
					reg_val = SET_OVERVOLTAGE_RESET;
				else if(!setovervoltageprotectionflag)
					reg_val = SET_OVERVOLTAGE_PROTECTION;
				else if(!setshortcircuitresetflag)
					reg_val = SET_SHORT_CIRCUIT_RESET;
				else
				{
					messageSequencing();
					MODULE_NEXT_MESSAGE_TRANSFER_COMPLETE_FLAG = false;
				}
//				switch(input_group_no)
//				{
//				case 0:
//					input_group_no = 1;
//					break;
//				case 1:
//					input_group_no = 0;
//					break;
//				case 2:
//					input_group_no = 3;
//					break;
//				case 3:
//					input_group_no = 4;
//					break;
//				case 4:
//					input_group_no = 5;
//					break;
//				case 5:
//					input_group_no = 6;
//					break;
//				case 6:
//					input_group_no = 7;
//					break;
//				case 7:
//					input_group_no = 0;
//					break;
//				default:
//					break;
//				}
				break;
			case SET_ALTITUDE:
				if(!setaddressmodeflag)
					reg_val = SET_ADDRESS_ASSIGNMENT_MODE;
				else if(!setoutputovervoltageflag)
					reg_val = SET_OUTPUT_OVERVOLTAGE;
				else if(!setovervoltageresetflag)
					reg_val = SET_OVERVOLTAGE_RESET;
				else if(!setovervoltageprotectionflag)
					reg_val = SET_OVERVOLTAGE_PROTECTION;
				else if(!setshortcircuitresetflag)
					reg_val = SET_SHORT_CIRCUIT_RESET;
				else
				{
					messageSequencing();
					MODULE_NEXT_MESSAGE_TRANSFER_COMPLETE_FLAG = false;
				}
				break;
			case SET_ADDRESS_ASSIGNMENT_MODE:
				if(!setoutputovervoltageflag)
					reg_val = SET_OUTPUT_OVERVOLTAGE;
				else if(!setovervoltageresetflag)
					reg_val = SET_OVERVOLTAGE_RESET;
				else if(!setovervoltageprotectionflag)
					reg_val = SET_OVERVOLTAGE_PROTECTION;
				else if(!setshortcircuitresetflag)
					reg_val = SET_SHORT_CIRCUIT_RESET;
				else
				{
					messageSequencing();
					MODULE_NEXT_MESSAGE_TRANSFER_COMPLETE_FLAG = false;
				}
				break;
			case SET_OUTPUT_OVERVOLTAGE:
				if(!setovervoltageresetflag)
					reg_val = SET_OVERVOLTAGE_RESET;
				else if(!setovervoltageprotectionflag)
					reg_val = SET_OVERVOLTAGE_PROTECTION;
				else if(!setshortcircuitresetflag)
					reg_val = SET_SHORT_CIRCUIT_RESET;
				else
				{
					messageSequencing();
					MODULE_NEXT_MESSAGE_TRANSFER_COMPLETE_FLAG = false;
				}
				break;
			case SET_OVERVOLTAGE_RESET:
				if(!setovervoltageprotectionflag)
					reg_val = SET_OVERVOLTAGE_PROTECTION;
				else if(!setshortcircuitresetflag)
					reg_val = SET_SHORT_CIRCUIT_RESET;
				else
				{
					messageSequencing();
					MODULE_NEXT_MESSAGE_TRANSFER_COMPLETE_FLAG = false;
				}
				break;
			case SET_OVERVOLTAGE_PROTECTION:
				if(!setshortcircuitresetflag)
					reg_val = SET_SHORT_CIRCUIT_RESET;
				else
				{
					messageSequencing();
					MODULE_NEXT_MESSAGE_TRANSFER_COMPLETE_FLAG = false;
				}
				break;
			case SET_SHORT_CIRCUIT_RESET:
				messageSequencing();
				MODULE_NEXT_MESSAGE_TRANSFER_COMPLETE_FLAG = false;
				break;
			default:
				break;
		}
		if(moduleType == Maxwell)
		{
			if(CAN1_tx_mb_transfer.mbIdx >= 42 && messageType == PTP && module_current_address != MODULE_BROADCAST_ADDRESS && MODULE_NEXT_MESSAGE_TRANSFER_COMPLETE_FLAG)	//iter1:- false,
			{
				switch(reg_val)
				{
					case GET_MODULE_VOLTAGE:
						reg_val = GET_MODULE_CURRENT;
						break;
					case GET_MODULE_CURRENT:
						reg_val = GET_CURRENT_LIMIT_POINT;
						break;
					case GET_CURRENT_LIMIT_POINT:
						reg_val = GET_TEMPERATURE_DC_BOARD;
						break;
					case GET_TEMPERATURE_DC_BOARD:
						reg_val = GET_MODULE_PANEL_TEMPERATURE;
						break;
					case GET_MODULE_PANEL_TEMPERATURE:
						reg_val = GET_TEMPERATURE_PFC_BOARD;
						break;
					case GET_TEMPERATURE_PFC_BOARD:
						reg_val = GET_ALARM_STATUS;
						break;
					case GET_ALARM_STATUS:
						reg_val = GET_INPUT_POWER;
						break;
					case GET_INPUT_POWER:
						if(module_current_address < MODULE_MAX_ADDRESS)
						{
							reg_val = GET_MODULE_VOLTAGE;
							module_current_address++;
							idx++;
						}
						else if(module_current_address == MODULE_MAX_ADDRESS)
						{
							module_current_address = MODULE_BROADCAST_ADDRESS;
							idx = 41;
							messageType = BROADCAST;
							if(set_output_voltage_broadcast)
								reg_val = SET_OUTPUT_VOLTAGE;
							else
							{
								if(!group_no_set_once_flag)
									reg_val = SET_GROUP_NO;
								else
								{
									if(!setaltitudeflag)
										reg_val = SET_ALTITUDE;
									else if(!setaddressmodeflag)
										reg_val = SET_ADDRESS_ASSIGNMENT_MODE;
									else if(!setoutputovervoltageflag)
										reg_val = SET_OUTPUT_OVERVOLTAGE;
									else if(!setovervoltageresetflag)
										reg_val = SET_OVERVOLTAGE_RESET;
									else if(!setovervoltageprotectionflag)
										reg_val = SET_OVERVOLTAGE_PROTECTION;
									else if(!setshortcircuitresetflag)
										reg_val = SET_SHORT_CIRCUIT_RESET;
									else
									{
										messageSequencing();
//										MODULE_NEXT_MESSAGE_TRANSFER_COMPLETE_FLAG = false;
									}
								}
							}
//							module_current_address = MODULE_BROADCAST_ADDRESS;
//							idx = 41;
//							messageType = BROADCAST;
						}
						break;
					default:
						break;
				}
			}
		}
		else if(moduleType == Belectriq)
		{
			if(CAN1_tx_mb_transfer.mbIdx >= 45 && messageType == PTP && module_current_address != INTRAGROUP_BROADCAST_ADDR_MAXWELL && MODULE_NEXT_MESSAGE_TRANSFER_COMPLETE_FLAG)	//iter1:- false,
			{
				switch(reg_val)
				{
					case GET_MODULE_VOLTAGE:
						reg_val = GET_MODULE_CURRENT;
						break;
					case GET_MODULE_CURRENT:
						reg_val = GET_CURRENT_LIMIT_POINT;
						break;
					case GET_CURRENT_LIMIT_POINT:
//						if((chargeinfo.StateMachineState < 2 || chargeinfo.StateMachineState > 5)&&(chargeinfo_1.StateMachineState_1 < 2 || chargeinfo_1.StateMachineState_1 > 5))
//							reg_val = GET_TEMPERATURE_DC_BOARD;
//						else
//						{
//							if(module_current_address < MODULE_MAX_ADDRESS)
//							{
//								reg_val = GET_MODULE_VOLTAGE;
//								module_current_address++;
//								idx++;
//								if(module_current_address > group_no*NO_OF_MODULES_PER_GUN)
//									group_no++;
//							}
//							else if(module_current_address == MODULE_MAX_ADDRESS)
//							{
//								module_current_address = INTRAGROUP_BROADCAST_ADDR_MAXWELL;
//								idx = 41;
//								messageType = BROADCAST;
//								group_no = 1;
//								reg_val = SET_OUTPUT_VOLTAGE;
//								MODULE_CAN_TRANSFER_COMPLETE_FLAG = true;
//							}
//						}
							if(module_current_address < 1)
							{
								reg_val = GET_MODULE_VOLTAGE;
								module_current_address++;
								idx++;
								if(module_current_address > group_no*NO_OF_MODULES_PER_GUN)
									group_no++;
							}
							else if(module_current_address == 1)
							{
								module_current_address = INTRAGROUP_BROADCAST_ADDR_MAXWELL;
								idx = 41;
								messageType = BROADCAST;
								group_no = 1;
								reg_val = SET_OUTPUT_VOLTAGE;
	//							MODULE_CAN_TRANSFER_COMPLETE_FLAG = true;
							}
						break;
					case GET_TEMPERATURE_DC_BOARD:
						reg_val = GET_MODULE_PANEL_TEMPERATURE;
						break;
					case GET_MODULE_PANEL_TEMPERATURE:
						reg_val = GET_TEMPERATURE_PFC_BOARD;
						break;
					case GET_TEMPERATURE_PFC_BOARD:
						reg_val = GET_ALARM_STATUS;
						break;
					case GET_ALARM_STATUS:
						reg_val = GET_INPUT_POWER;
						break;
					case GET_INPUT_POWER:
						if(module_current_address < 1)
						{
							reg_val = GET_MODULE_VOLTAGE;
							module_current_address++;
							idx++;
							if(module_current_address > group_no*NO_OF_MODULES_PER_GUN)
								group_no++;
						}
						else if(module_current_address == 1)
						{
							module_current_address = INTRAGROUP_BROADCAST_ADDR_MAXWELL;
							idx = 41;
							messageType = BROADCAST;
							group_no = 1;
							reg_val = SET_OUTPUT_VOLTAGE;
//							MODULE_CAN_TRANSFER_COMPLETE_FLAG = true;
						}
						break;
					default:
						break;
				}
			}
		}
		MODULE_NEXT_MESSAGE_TRANSFER_COMPLETE_FLAG = true;
		checkModuleStatus();
}

void checkModuleStatus()
{
	if(ACCONTACTORFIRSTTIMEON && rectifier_fault_detect_on)
	{
	for(int i=1; i<=MODULE_MAX_ADDRESS; i++)
	{
//		display("MOD_COMM_COUNTER", 16);
//		displaydecimaldata8bit(&i, 1);
//		display(": ", 2);
//		displaydecimaldata32bit(&MODULE_COUNTER_FLAG3[i-1], 1);
//		display("\r\n", 2);
		if(MODULE_COUNTER_FLAG3[i-1] > 20 && moduleType == Tonhe)
		{
			PEMcommflag[i-1] = 1;
//			display("MOD_COMM_COUNTER", 16);
//			displaydecimaldata8bit(&i, 1);
//			display(": ", 2);
//			displaydecimaldata32bit(&MODULE_COUNTER_FLAG3[i-1], 1);
//			display("\r\n", 2);
			MODULE_COUNTER_FLAG3[i-1] = 0;
//			if(bootMaxwell[i-1] == BOOTON)
//				bootMaxwell[i-1] = SHUTDOWN;
//			maxwell_parameter[i-1].setcurrentlimit = (float)(0.033);}
			maxwell_parameter[i-1].readalarmstatus = 0xffffffff;
			maxwell_parameter[i-1].readoutputvoltage = 0.00;
			maxwell_parameter[i-1].readoutputcurrent = 0.00;
			readalarmstatus[i-1] = 0xffffffff;
			readoutputvoltage[i-1] = 0.00;
			readoutputcurrent[i-1] = 0.00;
//			display("MOD_COMM_COUNTER", 16);
//			displaydecimaldata8bit(&i, 1);
//			display(": ", 2);
//			displaydecimaldata32bit(&MODULE_COUNTER_FLAG3[i-1], 1);
//			display("\r\n", 2);
//			display("MOD_COMM_FAULT", 14);
//			displaydecimaldata8bit(&i, 1);
//			display("\r\n", 2);
		}
		else if(MODULE_COUNTER_FLAG3[i-1] > 50 && (moduleType == Belectriq || moduleType == Maxwell))
		{
			PEMcommflag[i-1] = 1;
//			display("MOD_COMM_COUNTER", 16);
//			displaydecimaldata8bit(&i, 1);
//			display(": ", 2);
//			displaydecimaldata32bit(&MODULE_COUNTER_FLAG3[i-1], 1);
//			display("\r\n", 2);
			MODULE_COUNTER_FLAG3[i-1] = 0;
//			if(bootMaxwell[i-1] == BOOTON)
//				bootMaxwell[i-1] = SHUTDOWN;
//			maxwell_parameter[i-1].setcurrentlimit = (float)(0.033);}
			maxwell_parameter[i-1].readalarmstatus = 0xffffffff;
			maxwell_parameter[i-1].readoutputvoltage = 0.00;
			maxwell_parameter[i-1].readoutputcurrent = 0.00;
			readalarmstatus[i-1] = 0xffffffff;
			readoutputvoltage[i-1] = 0.00;
			readoutputcurrent[i-1] = 0.00;
//			display("MOD_COMM_COUNTER", 16);
//			displaydecimaldata8bit(&i, 1);
//			display(": ", 2);
//			displaydecimaldata32bit(&MODULE_COUNTER_FLAG3[i-1], 1);
//			display("\r\n", 2);
//			display("MOD_COMM_FAULT", 14);
//			displaydecimaldata8bit(&i, 1);
//			display("\r\n", 2);
		}
//		display("MOD_COMM_COUNTER2", 17);
//		displaydecimaldata8bit(&i, 1);
//		display(": ", 2);
//		displaydecimaldata32bit(&MODULE_COUNTER_FLAG4[i-1], 1);
//		display("\r\n", 2);
		if(readalarmstatus[i-1] != 0x00400000 && PowerLimitfaultDisable(i-1, 1) && readalarmstatus[i-1] != 0x00000000)
		{
			MODULE_COUNTER_FLAG4[i-1]++;
		}
		else
		{
//			display("MOD_COMM_COUNTER2", 17);
//			displaydecimaldata8bit(&i, 1);
//			display(": ", 2);
//			displaydecimaldata32bit(&MODULE_COUNTER_FLAG4[i-1], 1);
//			display("\r\n", 2);
			MODULE_COUNTER_FLAG4[i-1] = 0;
			moduleFaultflag[i-1] = 0;
		}
		if(MODULE_COUNTER_FLAG4[i-1] > 1000)
		{
			moduleFaultflag[i-1] = 1;
//			display("MOD_COMM_COUNTER2", 17);
//			displaydecimaldata8bit(&i, 1);
//			display(": ", 2);
//			displaydecimaldata32bit(&MODULE_COUNTER_FLAG4[i-1], 1);
//			display("\r\n", 2);
			MODULE_COUNTER_FLAG4[i-1] = 0;
			maxwell_parameter[i-1].readalarmstatus = 0xffffffff;
			maxwell_parameter[i-1].readoutputvoltage = 0.00;
			maxwell_parameter[i-1].readoutputcurrent = 0.00;
			readalarmstatus[i-1] = 0xffffffff;
			readoutputvoltage[i-1] = 0.00;
			readoutputcurrent[i-1] = 0.00;
//			if(bootMaxwell[i-1] == BOOTON)
//				bootMaxwell[i-1] = SHUTDOWN;
//			maxwell_parameter[i-1].setcurrentlimit = (float)(0.033);}
//			display("MOD_COMM_FAULT2", 15);
//			displaydecimaldata8bit(&i, 1);
//			display("\r\n", 2);
		}
	}
	}
	else
	{
		for(int i=1; i<=MODULE_MAX_ADDRESS; i++)
		{
			PEMcommflag[i-1] = 0;
			moduleFaultflag[i-1] = 0;
		}
	}
}

void messageSequencing()
{
	if(messageType == PTP)
	{
		if(module_current_address < MODULE_MAX_ADDRESS)
		{
			if(!set_output_voltage_broadcast)
				reg_val = SET_OUTPUT_VOLTAGE;
			else
				reg_val = SET_CURRENT_LIMIT_POINT;
			module_current_address++;
			idx++;
		}
		else if(module_current_address == MODULE_MAX_ADDRESS)
		{
			reg_val = GET_MODULE_VOLTAGE;
			module_current_address = 1;
			idx = 42;
		}
	}
	else
	{
		if(!set_output_voltage_broadcast)
			reg_val = SET_OUTPUT_VOLTAGE;
		else
			reg_val = SET_CURRENT_LIMIT_POINT;
		messageType = PTP;
	}
}

void onetimeparametersetmaxwell()
{
	switch(reg_val)
	{
	case SET_ALTITUDE:
		setaltitudeflag = 1;
		break;
	case SET_ADDRESS_ASSIGNMENT_MODE:
		setaddressmodeflag = 1;
		break;
	case SET_OUTPUT_OVERVOLTAGE:
		setoutputovervoltageflag = 1;
		break;
	case SET_OVERVOLTAGE_RESET:
		setovervoltageresetflag = 1;
		break;
	case SET_OVERVOLTAGE_PROTECTION:
		setovervoltageprotectionflag = 1;
		break;
	case SET_SHORT_CIRCUIT_RESET:
		setshortcircuitresetflag = 1;
		break;
	case SET_GROUP_NO:
//		GROUPNOSETFLAG = 1;
		no_of_times_groupno_set++;
		if(no_of_times_groupno_set >= 4)
			group_no_set_once_flag = 1;
		break;
	default:
		break;
	}
}

void onetimeparametersettonhe()
{
	switch(PGN)
	{
		case INPUT_MODE_CONFIGURATION_BROADCAST:
			INPUT_MODE_CONFIGURATION_BROADCAST_FLAG = 1;
//			messageType = PTP;
			break;
		case MODULE_PARAMETER_SETTING_BROADCAST:
			if(MULTIPLE_GUN_CHARGING_FLAG && MULTIPLE_CHARGING_GUN_NO == 1)
			{
				MULTIPLE_CHARGING_GUN_NO = 2;
				MULTIPLE_GUN_CHARGING_FLAG = 0;
			}
			else if(MULTIPLE_GUN_CHARGING_FLAG && MULTIPLE_CHARGING_GUN_NO == 2)
			{
				MULTIPLE_CHARGING_GUN_NO = 1;
				MULTIPLE_GUN_CHARGING_FLAG = 0;
			}
			break;
		default:
			break;
	}
}

//Formats the received byte array into float values
float byte2float(uint8_t* data1, uint8_t big_endian) {
  uint8_t binaryvalue[32];
  for(int i=0; i<8; i++){
	  if(big_endian == 0)
		  binaryvalue[7-i] = (*data1 >> i) & 1;
	  else if(big_endian == 1)
		  binaryvalue[7-i] = (*(data1+3) >> i) & 1;
	  else
		  binaryvalue[7-i] = (*(data1+2) >> i) & 1;
  }
  for(int i=0; i<8; i++){
	  if(big_endian == 0)
		  binaryvalue[15-i] = (*(data1+1) >> i) & 1;
	  else if(big_endian == 1)
		  binaryvalue[7-i] = (*(data1+2) >> i) & 1;
	  else
		  binaryvalue[15-i] = (*(data1+3) >> i) & 1;
  }
  for(int i=0; i<8; i++){
	  if(big_endian == 0)
		  binaryvalue[23-i] = (*(data1+2) >> i) & 1;
	  else if(big_endian == 1)
		  binaryvalue[7-i] = (*(data1+1) >> i) & 1;
	  else
		  binaryvalue[23-i] = (*data1 >> i) & 1;
  }
  for(int i=0; i<8; i++){
	  if(big_endian == 0)
		  binaryvalue[31-i] = (*(data1+3) >> i) & 1;
	  else if(big_endian == 1)
		  binaryvalue[7-i] = (*data1 >> i) & 1;
	  else
		  binaryvalue[31-i] = (*(data1+1) >> i) & 1;
  }
  uint8_t signedvalue = binaryvalue[0];
  uint8_t expo[8];
  for(int i=1; i<9; i++)
    expo[i-1] = binaryvalue[i];
  int exponential = 0;
  for(int i=7; i>=0; i--)
    exponential = exponential + pow(2,7-i) * expo[i];
  exponential = exponential - 127;
  uint8_t mantisa[24];
  mantisa[0] = 1;
  for(int i=9; i<32; i++)
    mantisa[i-8] = binaryvalue[i];
  float value = 0;
  for(int i=0; i<24; i++){
    value = value + pow(2,exponential) * mantisa[i];
    exponential = exponential - 1;
  }
  if(signedvalue == 0)
    value = value * 1;
  else if(signedvalue == 1)
    value = value * (-1);
  return value;
}

void STORE_CAN_TRANSMIT_FRAME()
{
	MODULE_TRANSMIT_FRAME[8*MODULE_TRANSMIT_FRAME_COUNTER] = CAN1_tx_mb_transfer.frame->dataByte0;
	MODULE_TRANSMIT_FRAME[8*MODULE_TRANSMIT_FRAME_COUNTER+1] = CAN1_tx_mb_transfer.frame->dataByte1;
	MODULE_TRANSMIT_FRAME[8*MODULE_TRANSMIT_FRAME_COUNTER+2] = CAN1_tx_mb_transfer.frame->dataByte2;
	MODULE_TRANSMIT_FRAME[8*MODULE_TRANSMIT_FRAME_COUNTER+3] = CAN1_tx_mb_transfer.frame->dataByte3;
	MODULE_TRANSMIT_FRAME[8*MODULE_TRANSMIT_FRAME_COUNTER+4] = CAN1_tx_mb_transfer.frame->dataByte4;
	MODULE_TRANSMIT_FRAME[8*MODULE_TRANSMIT_FRAME_COUNTER+5] = CAN1_tx_mb_transfer.frame->dataByte5;
	MODULE_TRANSMIT_FRAME[8*MODULE_TRANSMIT_FRAME_COUNTER+6] = CAN1_tx_mb_transfer.frame->dataByte6;
	MODULE_TRANSMIT_FRAME[8*MODULE_TRANSMIT_FRAME_COUNTER+7] = CAN1_tx_mb_transfer.frame->dataByte7;
	MODULE_TRANSMIT_FRAME_COUNTER++;
}

void STORE_CAN_RECEIVE_FRAME()
{
	MODULE_TRANSMIT_FRAME[8*MODULE_TRANSMIT_FRAME_COUNTER] = FrameRx.dataByte0;
	MODULE_TRANSMIT_FRAME[8*MODULE_TRANSMIT_FRAME_COUNTER+1] = FrameRx.dataByte1;
	MODULE_TRANSMIT_FRAME[8*MODULE_TRANSMIT_FRAME_COUNTER+2] = FrameRx.dataByte2;
	MODULE_TRANSMIT_FRAME[8*MODULE_TRANSMIT_FRAME_COUNTER+3] = FrameRx.dataByte3;
	MODULE_TRANSMIT_FRAME[8*MODULE_TRANSMIT_FRAME_COUNTER+4] = FrameRx.dataByte4;
	MODULE_TRANSMIT_FRAME[8*MODULE_TRANSMIT_FRAME_COUNTER+5] = FrameRx.dataByte5;
	MODULE_TRANSMIT_FRAME[8*MODULE_TRANSMIT_FRAME_COUNTER+6] = FrameRx.dataByte6;
	MODULE_TRANSMIT_FRAME[8*MODULE_TRANSMIT_FRAME_COUNTER+7] = FrameRx.dataByte7;
	MODULE_TRANSMIT_FRAME_COUNTER++;
}
