/*
 * Tonhe.h
 *
 *  Created on: 30-Mar-2024
 *      Author: Administrator
 */

#ifndef TONHE_H_
#define TONHE_H_

#include "peripherals.h"

///*......................MODULE ADDRESS 1-24..........................*/
//enum{
//	module_address_1				=	1,
//	module_address_2,
//	module_address_3,
//	module_address_4,
//	module_address_5,
//	module_address_6,
//	module_address_7,
//	module_address_8,
//	module_address_9,
//	module_address_10,
//	module_address_11,
//	module_address_12,
//	module_address_13,
//	module_address_14,
//	module_address_15,
//	module_address_16,
//	module_address_17,
//	module_address_18,
//	module_address_19,
//	module_address_20,
//	module_address_21,
//	module_address_22,
//	module_address_23,
//	module_address_24,
//};
//
///*......................MODULE ADDRESS MULTIPLE DEPENDING ON MODULE ADDRESS..........................*/
//enum{
//	address_multiple_module_1_to_24,
//	address_multiple_module_25_to_48,
//	address_multiple_module_49_to_72,
//	address_multiple_module_73_to_96,
//	address_multiple_module_97_to_120,
//	address_multiple_module_121_to_144,
//	address_multiple_module_145_to_168,
//	address_multiple_module_169_to_192,
//	address_multiple_module_193_to_216,
//	address_multiple_module_217_to_240,
//};
//
//#define MAX_MODULE_UNDER_GROUP				24
//#define MODULE_ADDRESS(X,Y)					(X * MAX_MODULE_UNDER_GROUP + Y)
//#define PTP_address_module1					MODULE_ADDRESS(address_multiple_module_1_to_24, module_address_1)
//#define PTP_address_module2					MODULE_ADDRESS(address_multiple_module_1_to_24, module_address_2)
//#define PTP_address_module3					MODULE_ADDRESS(address_multiple_module_1_to_24, module_address_3)
//#define PTP_address_module4					MODULE_ADDRESS(address_multiple_module_1_to_24, module_address_4)
//#define PTP_address_module5					MODULE_ADDRESS(address_multiple_module_1_to_24, module_address_5)
//#define PTP_address_module6					MODULE_ADDRESS(address_multiple_module_1_to_24, module_address_6)
//#define PTP_address_module7					MODULE_ADDRESS(address_multiple_module_1_to_24, module_address_7)
//#define PTP_address_module8					MODULE_ADDRESS(address_multiple_module_1_to_24, module_address_8)
#define SECC_VERSION						4
#define SECC_RELEASE						5
#define DATE								250929

#define kw_rating 							30


#if kw_rating == 30
	#define MODULE_MAX_ADDRESS				2
	#define SECC_KW_MAXGUNS					130
#elif kw_rating == 60
	#define MODULE_MAX_ADDRESS				2
	#define SECC_KW_MAXGUNS					260
#elif kw_rating == 120
	#define MODULE_MAX_ADDRESS				4
	#define SECC_KW_MAXGUNS					2120
#elif kw_rating == 240
	#define MODULE_MAX_ADDRESS				8
	#define SECC_KW_MAXGUNS					2240
#endif

/*..................Charging module to master control......................Charging module state...................*/
typedef struct M_C_1{
	uint8_t charging_module_state;
	float charging_module_output_voltage;
	float charging_module_output_current;
	uint16_t fault_alarm;
	uint8_t pfc_fault;
}M_C_1;

extern M_C_1 charging_module_state[MODULE_MAX_ADDRESS];

/*..................Charging module to master control......................Specific module start&stop and over/under voltage setting confirmation...................*/
typedef struct M_C_2{
	uint8_t commanmd_receive_confirmation;
}M_C_2;

extern M_C_2 start_stop_over_undervoltage_conf[MODULE_MAX_ADDRESS];

/*..................Charging module to master control......................AC information upload...................*/
typedef struct M_C_3{
	float A_phase_voltage;
	float B_phase_voltage;
	float C_phase_voltage;
	uint16_t ambient_temperature;
}M_C_3;

extern M_C_3 ac_info[MODULE_MAX_ADDRESS];

/*..................Charging module to master control......................Extended state/fault info upload...................*/
typedef struct M_C_4{
	uint16_t module_state;
	uint16_t fault_warning;
}M_C_4;

extern M_C_4 extended_fault_info[MODULE_MAX_ADDRESS];

/*..................Master control to charging module......................Module start/stop...................*/
typedef struct C_M_1{
	uint32_t module_processing_message_flag;
	uint8_t module_start_stop;
	uint8_t module_group_number					:	4;
	uint8_t module_address_multiple				:	4;
}C_M_1;

extern C_M_1 module_start_stop_broadcast;
#define MODULE_PROCESSING_MESSAGE_MASK  	(0xFFFFFF)
#define MODULE_GROUP_NUMBER_SHIFT			(4U)
#define MODULE_ADDRESS_MULTIPLE_SHIFT		(0U)

/*..................Master control to charging module......................Module parameter setting..................*/
typedef struct C_M_2{
	uint32_t module_processing_message_flag;
	uint8_t module_group_number					:	4;
	uint8_t module_address_multiple				:	4;
	float charging_voltage;
	float charging_current;
}C_M_2;

extern C_M_2 module_parameter_setting_broadcast;

/*..................Master control to charging module......................input mode configuration..................*/
typedef struct C_M_4{
	uint8_t input_mode_config;
}C_M_4;

extern C_M_4 input_mode_configuration;

/*..................Master control to charging module......................address setting selection...................*/
typedef struct C_M_12{
	uint8_t address_setting_selection;
}C_M_12;

extern C_M_12 address_setting_selection_broadcast;

/*..................Master control to charging module......................Module address setting...................*/
typedef struct C_M_23{
	uint8_t new_module_address;
}C_M_23;

extern C_M_23 module_address_setting_specific[MODULE_MAX_ADDRESS];

/*..................Master control to charging module......................specific module start stop...................*/
typedef struct C_M_24{
	uint8_t module_start_stop;
	uint8_t charging_mode;
	float charging_voltage;
	float charging_current;
}C_M_24;

extern C_M_24 start_stop_over_undervoltage_Sett[MODULE_MAX_ADDRESS];

typedef struct MAXWELL_DATA{
	float readoutputvoltage;
	float readoutputcurrent;
	float readcurrentlimit;
	float readtempDCboard;
	float readinputDCvoltage;
	float readPFC0voltage;
	float readPFC1voltage;
	float readpaneltemp;
	float readACphaseAvoltage;
	float readACphaseBvoltage;
	float readACphaseCvoltage;
	float readPFCboardtemp;
	float readratedoutputpower;
	float readratedoutputcurrent;
	uint16_t setaltitude;
	uint8_t setoutputcurrent;
	uint8_t setgroupno;
	bool setaddressassignmentmode;
	float setoutputvoltage;
	float setcurrentlimit;
	float setovervoltage;
	bool setboot;
	bool setovervoltagereset;
	bool setovervoltageprotection;
	uint32_t readalarmstatus;
	uint32_t readdialaddress;
	bool setshortcircuitreset;
	uint32_t readinputpower;
	uint16_t readaltitude;
	uint16_t readserialnolow;
	uint16_t readserialnohigh;
	uint16_t readDCDCversion;
	uint16_t readPFCversion;
}MAXWELL_DATA;

extern MAXWELL_DATA maxwell_parameter[MODULE_MAX_ADDRESS];
extern MAXWELL_DATA maxwell_parameter_broadcast;
extern MAXWELL_DATA maxwell_parameter_intragroup_broadcast[4];
/*......................MODULE FAULT SELECTION MASK TO CHECK STATUS..........................*/
enum {
	module_input_undervoltage,
	module_input_phase_loss,
	module_input_overvoltage,
	module_output_overvoltage,
	module_output_overcurrent,
	module_temperature_high,
	module_fan_fault,
	module_hardware_fault,
	bus_exception,
	SCI_communication_exception,
	discharge_fault,
	PFC_shutdown_due_exception,
	output_undervoltage_warning,
	output_overvoltage_warning,
	power_limit_due_to_high_temperature,
	short_circuit_fault,
};

/*......................MODULE FAULT SELECTION MASK TO CHECK STATUS..........................*/
enum{
	input_overcurrent_fault,
	mains_frequency_fault,
	mains_imbalance_fault,
	DCTz_fault,
	address_conflict,
	bus_bias,
	phase_exception_fault,
	bus_overvoltage_fault,
};

/*......................CHARGING MODULE STATE..........................*/
enum{
	OFF,
	ON,
	FAULT_OFF 								= 0x11,
};

/*......................MODULE START/STOP AND OVER/UNDERVOLTAGE CONFIRMATION STATUS..........................*/
enum{
	command_not_received,
	command_received,
};

/*......................MODULE FAULT AND FEATURE SELECTION MASK TO CHECK STATUS..........................*/
enum{
	current_equalization,
	mute,
	E2_fault_overflow,
	input_source,
	E2_fault_enabled_status,
	hot_plug_enabled_status,
};

/*......................MODULE FAULT SELECTION MASK TO CHECK STATUS..........................*/
enum{
	pre_level_wave_stop,
	hot_plug_fault_status,
	CAN_communication_timeout,
	relay_operation_fault					=	4,
	internal_element_overtemperature		=	6,
	air_inlet_overtemperature,
	input_power_limit,
	power_limit_due_to_overtemperature,
	discharge_changeover_abnormal,
};

/*......................MODULE FAULT INFO..........................*/
enum{
	normal,
	faulty,
};

/*......................MODULE SOURCE INFORMATION..........................*/
enum{
	DC_input_source,
	AC_input_source,
};

/*......................MODULE E2 FAULT ENABLED INFO..........................*/
enum{
	E2_FAULT_ENABLED,
	E2_FAULT_DISABLED,
};

/*......................MODULE HOT PLUG ENABLED INFO..........................*/
enum{
	HOT_PLUG_DISABLED,
	HOT_PLUG_ENABLED,
};

/*......................MODULE STATE - INDIVIDUAL MODULE..........................*/
enum{
	NO,
	YES,
};

/*......................MODULE PROCESSING MESSAGE FLAG STATUS - INDIVIDUAL MODULE..........................*/
enum{
	do_not_process,
	process = 0xFFFFFF,
};



/*......................MODULE START/STOP COMMAND..........................*/
enum{
	start 									= 0xAA,
	stop 									= 0x55,
};


/*................Masking for message ID parts - Tonhe................*/
enum{
	SOURCE_ADDRESS_SHIFT,
	TARGET_ADDRESS_SHIFT						=	8,
	PGN_SHIFT								=	16,
	PRIORITY_SHIFT							=	26,
};

/*................Masking for message ID parts - Tonhe................*/
enum{
	SOURCE_ADDRESS_MASK						= 	0b00000000000000000000000011111111,
	TARGET_ADDRESS_MASK						=	0b00000000000000001111111100000000,
	PGN_MASK								=	0b00000000111111110000000000000000,
	PRIORITY_MASK							=	0b00011100000000000000000000000000,
};

/*................Masking for message ID parts - Maxwell................*/
enum{
	GROUPNO_SHIFT_MAXWELL					=	0,
	SOURCE_ADDRESS_SHIFT_MAXWELL				=	3,
	TARGET_ADDRESS_SHIFT_MAXWELL				=	11,
	PTP_SHIFT_MAXWELL						=	19,
	PROTONO_SHIFT_MAXWELL					=	20,
};

/*................Masking for message ID parts - Maxwell................*/
enum{
	GROUPNO_MASK_MAXWELL					=	0b00000000000000000000000000000111,
	SOURCE_ADDRESS_MASK_MAXWELL				=	0b00000000000000000000011111111000,
	TARGET_ADDRESS_MASK_MAXWELL				=	0b00000000000001111111100000000000,
	PTP_MASK_MAXWELL						=	0b00000000000010000000000000000000,
	PROTONO_MASK_MAXWELL					=	0b00011111111100000000000000000000,
};

/*......................MESSAGE PGN NUMBER..........................*/
enum{
	CHARGING_MODULE_STATE					=	0x01,
	START_STOP_OVER_UNDERVOLTAGE_CONF		= 	0x02,
	AC_INFO									=	0x0B,
	EXTENDED_FAULT_INFO						=	0x91,
	MODULE_START_STOP_BROADCAST				=	0x03,
	MODULE_PARAMETER_SETTING_BROADCAST		=	0x04,
	MODULE_TIMING_COMMAND_BROADCAST			=	0x05,
	INPUT_MODE_CONFIGURATION_BROADCAST		=	0xAA,
	ADDRESS_SETTING_SELECTION_BROADCAST		=	0x90,
	MODULE_ADDRESS_SETTING_SPECIFIC			=	0x09,
	START_STOP_OVER_UNDERVOLTAGE_SETT		=	0x06,
};

/*.................Message Register Number - Maxwell.....................*/
enum{
	GET_MODULE_VOLTAGE						=	0x01,
	GET_MODULE_CURRENT,
	GET_CURRENT_LIMIT_POINT,
	GET_TEMPERATURE_DC_BOARD,
	GET_MODULE_INPUT_DC,
	GET_MODULE_POSITIVE_HALF_BUS_VOLTAGE	=	0x08,
	GET_MODULE_NEGETIVE_HALF_BUS_VOLTAGE	=	0x0A,
	GET_MODULE_PANEL_TEMPERATURE,
	GET_AC_PHASE_A_VOLTAGE,
	GET_AC_PHASE_B_VOLTAGE,
	GET_AC_PHASE_C_VOLTAGE,
	GET_TEMPERATURE_PFC_BOARD				=	0x10,
	GET_RATED_OUTPUT_POWER,
	GET_RATED_OUTPUT_CURRENT,
	SET_ALTITUDE							=	0x17,
	SET_OUTPUT_CURRENT						=	0x1B,
	SET_GROUP_NO							=	0x1E,
	SET_ADDRESS_ASSIGNMENT_MODE,
	SET_OUTPUT_VOLTAGE						=	0x21,
	SET_CURRENT_LIMIT_POINT,
	SET_OUTPUT_OVERVOLTAGE,
	SET_BOOT								=	0x30,
	SET_OVERVOLTAGE_RESET,
	SET_OVERVOLTAGE_PROTECTION				=	0x3E,
	GET_ALARM_STATUS						=	0x40,
	GET_DIAL_ADDRESS						=	0x43,
	SET_SHORT_CIRCUIT_RESET,
	GET_INPUT_POWER							=	0x48,
	GET_ALTITUDE							=	0x4A,
	GET_SERIALNO_LOW						=	0x54,
	GET_SERIALNO_HIGH,
	GET_DCDC_VERSION_NO,
	GET_PFC_VERSION_NO,
};

/*......................MESSAGE PRIORITY NUMBER..........................*/
enum{
	PRIORITY_HIGHEST						=	0x02,
	PRIORITY_SECOND_HIGHEST					=	0x04,
	PRIORITY_SECOND_LOWEST					=	0x06,
	PRIORITY_LOWEST							=	0x07,
};

/*......................DATA FORMAT..........................*/
enum{
	LITTLE_ENDIAN,
	BIG_ENDIAN,
};

enum{
	BROADCAST,
	PTP,
};

enum{
	AUTOMATIC,
	MANUAL,
};

enum{
	SET_MAXWELL								=	0x03,
	READ_MAXWELL  							=	0x10,
};

enum{
	RESPONSE_FLOATING_POINT_MAXWELL			=	0x41,
	RESPONSE_INTEGER_MAXWELL,
};

enum{
	SET_RESPONSE_NORMAL_MAXWELL,
	READ_RESPONSE_NORMAL_MAXWELL			=	0xF0,
};

enum{
	DISABLE,
	RESET,
};

enum{
	ALLOW,
	DISABLED,
};

enum{
	BOOTON,
	SHUTDOWN,
};

enum{
	Tonhe,
	Maxwell,
	Belectriq,
};

#define CONTROLLER_ADDRESS 					0xA0
#define MODULE_BROADCAST_ADDRESS 			0xFF
#define CONTROLLER_ADDRESS_MAXWELL 			0xF0
#define INTRAGROUP_BROADCAST_ADDR_MAXWELL	0xFE
#define PROTOCOL_NO_MAXWELL					0x60
#define VOLTAGE_RESOLUTION					0.1		//	V/bit
#define CURRENT_RESOLUTION					0.01	//	A/bit
#define GROUP_NO_MASKING_MAXWELL			0b00000111
#define LSW_MSB_SHIFT						8
#define LSW_LSB_SHIFT						0
#define MSW_MSB_SHIFT						24
#define MSW_LSB_SHIFT						16

#define moduleType 							Belectriq

#define CLEAR(X,Y)							((uint32_t)(X) & (uint32_t)(~((uint32_t)(1 << Y))))			//Clear a particular bit of a register.
#define SET(X,Y)							((uint32_t)(X) | (uint32_t)(1 << Y))						//Set a particular bit of a register.
#define CHECK(X,Y)							(((uint32_t)(X) & ((uint32_t)(1 << Y)))	>>	Y)				//Check a particular bit for set or clear status.
#define DLC (8)
extern bool messageType, last_messageType;
extern bool set_output_voltage_broadcast;
extern uint8_t module_current_address;
extern uint8_t PGN;
extern uint8_t message_priority;
extern uint32_t id;
extern uint8_t idx;
extern uint8_t received_module_address;
extern uint8_t received_PGN;
extern uint8_t group_no;
extern void TonheCommunication();
extern void MaxwellCommunication();
extern void voltage_current_update_func();
extern void module_start_stop_func();
extern void display_func();
extern void display_func_maxwell();
extern void broadcastvsptp_func();
extern void CAN_transmit();
extern void store_received_frame(uint8_t module_address, uint8_t PGN, bool endianess);
extern void CAN_frame(uint32_t id, uint8_t PGN, uint8_t idx, bool endianess, bool transmitflag, bool store_received_data);
extern uint32_t construct_messageID(uint8_t priority, uint8_t PGN, uint8_t target_address, uint8_t source_address);
extern void initialize_receive_buffer();
extern void initialize_receive_buffer_maxwell();
extern uint32_t MODULE_COUNTER_FLAG3[16], MODULE_COUNTER_FLAG4[16], LAST_MODULE_COUNTER_FLAG4, MODULE_RECEIVED_COUNTER;
extern uint8_t MODULE_TRANSMIT_FRAME[250];
extern uint16_t MODULE_TRANSMIT_FRAME_COUNTER;
extern uint32_t bootMaxwell[8];
extern bool INPUT_MODE_CONFIGURATION_BROADCAST_FLAG;
#endif /* TONHE_H_ */
