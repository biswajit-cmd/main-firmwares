/*
 * PLC.h
 *
 *  Created on: 13-Jul-2023
 *      Author: Administrator
 */

#ifndef PLC_H_
#define PLC_H_

#include "peripherals.h"
#include "Tonhe.h"
#include "stdint.h"
#include "fsl_flexcan.h"
/*..................Parameters to be send from SECC to CME0.................*/
typedef struct EVSEACChargeControl
{
	uint16_t EVSECurrentLimit;
}EVSEACChargeControl;

typedef struct HardwareConfig
{
	uint8_t ConfigGPIO2;
	uint8_t ConfigGPIO3;
	uint8_t ConfigGPIO4;
	uint8_t ConfigGPIO5;
	uint8_t ConfigGPIO6;
	uint8_t ConfigGPIO7;
}HardwareConfig;

typedef struct EVSEDateTime
{
	uint64_t EVSEDateTimeNow;
}EVSEDateTime;

typedef struct EVSEID
{
	uint64_t evseid;
}EVSEID;

typedef struct EVSEPlugStatus
{
	uint8_t EVSEControlPilotDutyCycle;
	uint8_t EVSEControlPilotState;
	uint8_t EVSEProximityPinState;
}EVSEPlugStatus;

typedef struct EVSEDCStatus
{
	int16_t EVSEPresentCurrent;
	uint16_t EVSEPresentVoltage;
	uint8_t EVSEIsolationStatus;
	uint8_t EVSEFreeService;
	uint8_t EVSEVoltageLimitAchieved;
	uint8_t EVSEStatusCode;
	uint8_t EVSECurrentLimitAchieved;
	uint8_t EVSEPowerLimitAchieved;
	uint8_t EVSEProcessingCA;
	uint8_t EVSEProcessingCPD;
	uint8_t EVSEProcessingCC;
}EVSEDCStatus;

typedef struct EVSEDCRegulationLimits
{
	int16_t EVSEMinCurrent;
	uint16_t EVSEMinVoltage;
	uint8_t EVSEPeakCurrentRipple;
	uint8_t EVSECurrentRegulationTolerance;
}EVSEDCRegulationLimits;

typedef struct EVSEDCMaxLimit
{
	uint16_t EVSEMaxCurrent;
	uint16_t EVSEMaxVoltage;
	uint32_t EVSEMaxPower;
	uint32_t EVSEEnergyToBeDelivered;
}EVSEDCMaxLimit;

/*..................Parameters to be send from SECC to CME1.................*/
typedef struct EVSEACChargeControl_1
{
	uint16_t EVSECurrentLimit_1;
}EVSEACChargeControl_1;

typedef struct HardwareConfig_1
{
	uint8_t ConfigGPIO2_1;
	uint8_t ConfigGPIO3_1;
	uint8_t ConfigGPIO4_1;
	uint8_t ConfigGPIO5_1;
	uint8_t ConfigGPIO6_1;
	uint8_t ConfigGPIO7_1;
}HardwareConfig_1;

typedef struct EVSEDateTime_1
{
	uint64_t EVSEDateTimeNow_1;
}EVSEDateTime_1;

typedef struct EVSEID_1
{
	uint64_t evseid_1;
}EVSEID_1;

typedef struct EVSEPlugStatus_1
{
	uint8_t EVSEControlPilotDutyCycle_1;
	uint8_t EVSEControlPilotState_1;
	uint8_t EVSEProximityPinState_1;
}EVSEPlugStatus_1;

typedef struct EVSEDCStatus_1
{
	int16_t EVSEPresentCurrent_1;
	uint16_t EVSEPresentVoltage_1;
	uint8_t EVSEIsolationStatus_1;
	uint8_t EVSEFreeService_1;
	uint8_t EVSEVoltageLimitAchieved_1;
	uint8_t EVSEStatusCode_1;
	uint8_t EVSECurrentLimitAchieved_1;
	uint8_t EVSEPowerLimitAchieved_1;
	uint8_t EVSEProcessingCA_1;
	uint8_t EVSEProcessingCPD_1;
	uint8_t EVSEProcessingCC_1;
}EVSEDCStatus_1;

typedef struct EVSEDCRegulationLimits_1
{
	int16_t EVSEMinCurrent_1;
	uint16_t EVSEMinVoltage_1;
	uint8_t EVSEPeakCurrentRipple_1;
	uint8_t EVSECurrentRegulationTolerance_1;
}EVSEDCRegulationLimits_1;

typedef struct EVSEDCMaxLimit_1
{
	uint16_t EVSEMaxCurrent_1;
	uint16_t EVSEMaxVoltage_1;
	uint32_t EVSEMaxPower_1;
	uint32_t EVSEEnergyToBeDelivered_1;
}EVSEDCMaxLimit_1;

/*..................Parameters to be send from SECC to CME2.................*/
typedef struct EVSEACChargeControl_2
{
	uint16_t EVSECurrentLimit_2;
}EVSEACChargeControl_2;

typedef struct HardwareConfig_2
{
	uint8_t ConfigGPIO2_2;
	uint8_t ConfigGPIO3_2;
	uint8_t ConfigGPIO4_2;
	uint8_t ConfigGPIO5_2;
	uint8_t ConfigGPIO6_2;
	uint8_t ConfigGPIO7_2;
}HardwareConfig_2;

typedef struct EVSEDateTime_2
{
	uint64_t EVSEDateTimeNow_2;
}EVSEDateTime_2;

typedef struct EVSEID_2
{
	uint64_t evseid_2;
}EVSEID_2;

typedef struct EVSEPlugStatus_2
{
	uint8_t EVSEControlPilotDutyCycle_2;
	uint8_t EVSEControlPilotState_2;
	uint8_t EVSEProximityPinState_2;
}EVSEPlugStatus_2;

typedef struct EVSEDCStatus_2
{
	float EVSEPresentCurrent_2;
	uint16_t EVSEPresentVoltage_2;
	uint8_t EVSEIsolationStatus_2;
	uint8_t EVSEFreeService_2;
	uint8_t EVSEVoltageLimitAchieved_2;
	uint8_t EVSEStatusCode_2;
	uint8_t EVSECurrentLimitAchieved_2;
	uint8_t EVSEPowerLimitAchieved_2;
	uint8_t EVSEProcessingCA_2;
	uint8_t EVSEProcessingCPD_2;
	uint8_t EVSEProcessingCC_2;
}EVSEDCStatus_2;

typedef struct EVSEDCRegulationLimits_2
{
	int16_t EVSEMinCurrent_2;
	uint16_t EVSEMinVoltage_2;
	uint8_t EVSEPeakCurrentRipple_2;
	uint8_t EVSECurrentRegulationTolerance_2;
}EVSEDCRegulationLimits_2;

typedef struct EVSEDCMaxLimit_2
{
	uint16_t EVSEMaxCurrent_2;
	uint16_t EVSEMaxVoltage_2;
	uint32_t EVSEMaxPower_2;
	uint32_t EVSEEnergyToBeDelivered_2;
}EVSEDCMaxLimit_2;

/*..................Parameters to be send from SECC to CME3.................*/
typedef struct EVSEACChargeControl_3
{
	uint16_t EVSECurrentLimit_3;
}EVSEACChargeControl_3;

typedef struct HardwareConfig_3
{
	uint8_t ConfigGPIO2_3;
	uint8_t ConfigGPIO3_3;
	uint8_t ConfigGPIO4_3;
	uint8_t ConfigGPIO5_3;
	uint8_t ConfigGPIO6_3;
	uint8_t ConfigGPIO7_3;
}HardwareConfig_3;

typedef struct EVSEDateTime_3
{
	uint64_t EVSEDateTimeNow_3;
}EVSEDateTime_3;

typedef struct EVSEID_3
{
	uint64_t evseid_3;
}EVSEID_3;

typedef struct EVSEPlugStatus_3
{
	uint8_t EVSEControlPilotDutyCycle_3;
	uint8_t EVSEControlPilotState_3;
	uint8_t EVSEProximityPinState_3;
}EVSEPlugStatus_3;

typedef struct EVSEDCStatus_3
{
	float EVSEPresentCurrent_3;
	uint16_t EVSEPresentVoltage_3;
	uint8_t EVSEIsolationStatus_3;
	uint8_t EVSEFreeService_3;
	uint8_t EVSEVoltageLimitAchieved_3;
	uint8_t EVSEStatusCode_3;
	uint8_t EVSECurrentLimitAchieved_3;
	uint8_t EVSEPowerLimitAchieved_3;
	uint8_t EVSEProcessingCA_3;
	uint8_t EVSEProcessingCPD_3;
	uint8_t EVSEProcessingCC_3;
}EVSEDCStatus_3;

typedef struct EVSEDCRegulationLimits_3
{
	int16_t EVSEMinCurrent_3;
	uint16_t EVSEMinVoltage_3;
	uint8_t EVSEPeakCurrentRipple_3;
	uint8_t EVSECurrentRegulationTolerance_3;
}EVSEDCRegulationLimits_3;

typedef struct EVSEDCMaxLimit_3
{
	uint16_t EVSEMaxCurrent_3;
	uint16_t EVSEMaxVoltage_3;
	uint32_t EVSEMaxPower_3;
	uint32_t EVSEEnergyToBeDelivered_3;
}EVSEDCMaxLimit_3;

/*.......................Parameter to be send from CME0 to SECC.........................*/
typedef struct SLACInfo
{
	uint8_t SLACLinkStatus;
	uint8_t QcaSlacConfig;
	uint8_t QcaSwEnum;
	uint8_t MeasuredAttenuation;
	uint8_t QcaSwVersionMajor;
	uint8_t QcaSwVersionMinor;
	uint8_t QcaSwVersionPatch;
}SLACInfo;

typedef struct HardwareStatus
{
	uint16_t GPIO2ADCValue;
	uint8_t GPIO2Status;
	uint8_t GPIO3Status;
	uint16_t GPIO7ADCValue;
	uint8_t GPIO4Status;
	uint8_t GPIO5Status;
	uint8_t GPIO6Status;
	uint8_t GPIO7Status;
}HardwareStatus;

typedef struct EVMacAddress
{
	uint64_t evmacaddress;
}EVMacAddress;

typedef struct EVDCEnergyLimits
{
	uint32_t EVEnergyCapacity;
	uint32_t EVEnergyRequest;
}EVDCEnergyLimits;

typedef struct BootConfig
{
	uint8_t BootloaderVersion;
}BootConfig;

typedef struct ErrorCodes
{
	uint8_t Category0;
	uint8_t Severity0;
	uint8_t Interface0;
	uint8_t ErrorCode0;
	uint8_t Category1;
	uint8_t Severity1;
	uint8_t Interface1;
	uint8_t ErrorCode1;
	uint8_t Category2;
	uint8_t Severity2;
	uint8_t Interface2;
	uint8_t ErrorCode2;
	uint8_t Category3;
	uint8_t Severity3;
	uint8_t Interface3;
	uint8_t ErrorCode3;
}ErrorCodes;

typedef struct ChargeInfo
{
	uint8_t ControlPilotDutyCycle;
	uint8_t StateMachineState;
	uint8_t ProximityPinState;
	uint8_t ActualChargeProtocol;
	uint8_t ControlPilotState;
	uint8_t AliveCounter;
	uint8_t TCPStatus;
	uint8_t DiodePresence;
}ChargeInfo;

typedef struct EVStatusDisplay
{
	uint8_t EVSoC;
	uint8_t EVChargingComplete;
	uint8_t EVBulkChargingComplete;
	uint8_t EVErrorCode;
	uint8_t EVCabinConditioning;
	uint8_t EVRESSConditioning;
	uint32_t EVTimeToBulkSoC;
	uint8_t EVReady;
	uint32_t EVTimeToFullSoC;
}EVStatusDisplay;

typedef struct EVDCChargeTargets
{
	int16_t EVTargetCurrent;
	uint16_t EVTargetVoltage;
	uint16_t EVPreChargeVoltage;
}EVDCChargeTargets;

typedef struct EVDCMaxLimits
{
	uint16_t EVMaxCurrent;
	uint32_t EVMaxPower;
	uint16_t EVMaxVoltage;
	uint8_t EVFullSoC;
	uint8_t EVBulkSoC;
}EVDCMaxLimits;

typedef struct SoftwareInfo
{
	uint8_t SoftwareVersionMajor;
	uint8_t SoftwareVersionMinor;
	uint8_t SoftwareVersionPatch;
	uint8_t SoftwareVersionConfig;
	uint32_t SoftwareVersionHash;
}SoftwareInfo;

/*.......................Parameter to be send from CME1 to SECC.........................*/
typedef struct SLACInfo_1
{
	uint8_t SLACLinkStatus_1;
	uint8_t QcaSlacConfig_1;
	uint8_t QcaSwEnum_1;
	uint8_t MeasuredAttenuation_1;
	uint8_t QcaSwVersionMajor_1;
	uint8_t QcaSwVersionMinor_1;
	uint8_t QcaSwVersionPatch_1;
}SLACInfo_1;

typedef struct HardwareStatus_1
{
	uint16_t GPIO2ADCValue_1;
	uint8_t GPIO2Status_1;
	uint8_t GPIO3Status_1;
	uint16_t GPIO7ADCValue_1;
	uint8_t GPIO4Status_1;
	uint8_t GPIO5Status_1;
	uint8_t GPIO6Status_1;
	uint8_t GPIO7Status_1;
}HardwareStatus_1;

typedef struct EVMacAddress_1
{
	uint64_t evmacaddress_1;
}EVMacAddress_1;

typedef struct EVDCEnergyLimits_1
{
	uint16_t EVEnergyCapacity_1;
	uint16_t EVEnergyRequest_1;
}EVDCEnergyLimits_1;

typedef struct BootConfig_1
{
	uint8_t BootloaderVersion_1;
}BootConfig_1;

typedef struct ErrorCodes_1
{
	uint8_t Category0_1;
	uint8_t Severity0_1;
	uint8_t Interface0_1;
	uint8_t ErrorCode0_1;
	uint8_t Category1_1;
	uint8_t Severity1_1;
	uint8_t Interface1_1;
	uint8_t ErrorCode1_1;
	uint8_t Category2_1;
	uint8_t Severity2_1;
	uint8_t Interface2_1;
	uint8_t ErrorCode2_1;
	int8_t Category3_1;
	uint8_t Severity3_1;
	uint8_t Interface3_1;
	uint8_t ErrorCode3_1;
}ErrorCodes_1;

typedef struct ChargeInfo_1
{
	uint8_t ControlPilotDutyCycle_1;
	uint8_t StateMachineState_1;
	uint8_t ProximityPinState_1;
	uint8_t ActualChargeProtocol_1;
	uint8_t ControlPilotState_1;
	uint8_t AliveCounter_1;
	uint8_t TCPStatus_1;
	uint8_t DiodePresence_1;
}ChargeInfo_1;

typedef struct EVStatusDisplay_1
{
	uint8_t EVSoC_1;
	uint8_t EVChargingComplete_1;
	uint8_t EVBulkChargingComplete_1;
	uint8_t EVErrorCode_1;
	uint8_t EVCabinConditioning_1;
	uint8_t EVRESSConditioning_1;
	uint32_t EVTimeToBulkSoC_1;
	uint8_t EVReady_1;
	uint32_t EVTimeToFullSoC_1;
}EVStatusDisplay_1;

typedef struct EVDCChargeTargets_1
{
	int16_t EVTargetCurrent_1;
	uint16_t EVTargetVoltage_1;
	uint16_t EVPreChargeVoltage_1;
}EVDCChargeTargets_1;

typedef struct EVDCMaxLimits_1
{
	uint16_t EVMaxCurrent_1;
	uint32_t EVMaxPower_1;
	uint16_t EVMaxVoltage_1;
	uint8_t EVFullSoC_1;
	uint8_t EVBulkSoC_1;
}EVDCMaxLimits_1;

typedef struct SoftwareInfo_1
{
	uint8_t SoftwareVersionMajor_1;
	uint8_t SoftwareVersionMinor_1;
	uint8_t SoftwareVersionPatch_1;
	uint8_t SoftwareVersionConfig_1;
	uint32_t SoftwareVersionHash_1;
}SoftwareInfo_1;

/*.......................Parameter to be send from CME2 to SECC.........................*/
typedef struct SLACInfo_2
{
	uint8_t SLACLinkStatus_2;
	uint8_t QcaSlacConfig_2;
	uint8_t QcaSwEnum_2;
	uint8_t MeasuredAttenuation_2;
	uint8_t QcaSwVersionMajor_2;
	uint8_t QcaSwVersionMinor_2;
	uint8_t QcaSwVersionPatch_2;
}SLACInfo_2;

typedef struct HardwareStatus_2
{
	uint16_t GPIO2ADCValue_2;
	uint8_t GPIO2Status_2;
	uint8_t GPIO3Status_2;
	uint16_t GPIO7ADCValue_2;
	uint8_t GPIO4Status_2;
	uint8_t GPIO5Status_2;
	uint8_t GPIO6Status_2;
	uint8_t GPIO7Status_2;
}HardwareStatus_2;

typedef struct EVMacAddress_2
{
	uint64_t evmacaddress_2;
}EVMacAddress_2;

typedef struct EVDCEnergyLimits_2
{
	uint16_t EVEnergyCapacity_2;
	uint16_t EVEnergyRequest_2;
}EVDCEnergyLimits_2;

typedef struct BootConfig_2
{
	uint8_t BootloaderVersion_2;
}BootConfig_2;

typedef struct ErrorCodes_2
{
	uint8_t Category0_2;
	uint8_t Severity0_2;
	uint8_t Interface0_2;
	uint8_t ErrorCode0_2;
	uint8_t Category1_2;
	uint8_t Severity1_2;
	uint8_t Interface1_2;
	uint8_t ErrorCode1_2;
	uint8_t Category2_2;
	uint8_t Severity2_2;
	uint8_t Interface2_2;
	uint8_t ErrorCode2_2;
	int8_t Category3_2;
	uint8_t Severity3_2;
	uint8_t Interface3_2;
	uint8_t ErrorCode3_2;
}ErrorCodes_2;

typedef struct ChargeInfo_2
{
	uint8_t ControlPilotDutyCycle_2;
	uint8_t StateMachineState_2;
	uint8_t ProximityPinState_2;
	uint8_t ActualChargeProtocol_2;
	uint8_t ControlPilotState_2;
	uint8_t AliveCounter_2;
	uint8_t TCPStatus_2;
	uint8_t DiodePresence_2;
}ChargeInfo_2;

typedef struct EVStatusDisplay_2
{
	uint8_t EVSoC_2;
	uint8_t EVChargingComplete_2;
	uint8_t EVBulkChargingComplete_2;
	uint8_t EVErrorCode_2;
	uint8_t EVCabinConditioning_2;
	uint8_t EVRESSConditioning_2;
	uint32_t EVTimeToBulkSoC_2;
	uint8_t EVReady_2;
	uint32_t EVTimeToFullSoC_2;
}EVStatusDisplay_2;

typedef struct EVDCChargeTargets_2
{
	int16_t EVTargetCurrent_2;
	uint16_t EVTargetVoltage_2;
	uint16_t EVPreChargeVoltage_2;
}EVDCChargeTargets_2;

typedef struct EVDCMaxLimits_2
{
	uint16_t EVMaxCurrent_2;
	uint32_t EVMaxPower_2;
	uint16_t EVMaxVoltage_2;
	uint8_t EVFullSoC_2;
	uint8_t EVBulkSoC_2;
}EVDCMaxLimits_2;

typedef struct SoftwareInfo_2
{
	uint8_t SoftwareVersionMajor_2;
	uint8_t SoftwareVersionMinor_2;
	uint8_t SoftwareVersionPatch_2;
	uint8_t SoftwareVersionConfig_2;
	uint32_t SoftwareVersionHash_2;
}SoftwareInfo_2;

/*.......................Parameter to be send from CME3 to SECC.........................*/
typedef struct SLACInfo_3
{
	uint8_t SLACLinkStatus_3;
	uint8_t QcaSlacConfig_3;
	uint8_t QcaSwEnum_3;
	uint8_t MeasuredAttenuation_3;
	uint8_t QcaSwVersionMajor_3;
	uint8_t QcaSwVersionMinor_3;
	uint8_t QcaSwVersionPatch_3;
}SLACInfo_3;

typedef struct HardwareStatus_3
{
	uint16_t GPIO2ADCValue_3;
	uint8_t GPIO2Status_3;
	uint8_t GPIO3Status_3;
	uint16_t GPIO7ADCValue_3;
	uint8_t GPIO4Status_3;
	uint8_t GPIO5Status_3;
	uint8_t GPIO6Status_3;
	uint8_t GPIO7Status_3;
}HardwareStatus_3;

typedef struct EVMacAddress_3
{
	uint64_t evmacaddress_3;
}EVMacAddress_3;

typedef struct EVDCEnergyLimits_3
{
	uint16_t EVEnergyCapacity_3;
	uint16_t EVEnergyRequest_3;
}EVDCEnergyLimits_3;

typedef struct BootConfig_3
{
	uint8_t BootloaderVersion_3;
}BootConfig_3;

typedef struct ErrorCodes_3
{
	uint8_t Category0_3;
	uint8_t Severity0_3;
	uint8_t Interface0_3;
	uint8_t ErrorCode0_3;
	uint8_t Category1_3;
	uint8_t Severity1_3;
	uint8_t Interface1_3;
	uint8_t ErrorCode1_3;
	uint8_t Category2_3;
	uint8_t Severity2_3;
	uint8_t Interface2_3;
	uint8_t ErrorCode2_3;
	int8_t Category3_3;
	uint8_t Severity3_3;
	uint8_t Interface3_3;
	uint8_t ErrorCode3_3;
}ErrorCodes_3;

typedef struct ChargeInfo_3
{
	uint8_t ControlPilotDutyCycle_3;
	uint8_t StateMachineState_3;
	uint8_t ProximityPinState_3;
	uint8_t ActualChargeProtocol_3;
	uint8_t ControlPilotState_3;
	uint8_t AliveCounter_3;
	uint8_t TCPStatus_3;
	uint8_t DiodePresence_3;
}ChargeInfo_3;

typedef struct EVStatusDisplay_3
{
	uint8_t EVSoC_3;
	uint8_t EVChargingComplete_3;
	uint8_t EVBulkChargingComplete_3;
	uint8_t EVErrorCode_3;
	uint8_t EVCabinConditioning_3;
	uint8_t EVRESSConditioning_3;
	uint32_t EVTimeToBulkSoC_3;
	uint8_t EVReady_3;
	uint32_t EVTimeToFullSoC_3;
}EVStatusDisplay_3;

typedef struct EVDCChargeTargets_3
{
	int16_t EVTargetCurrent_3;
	uint16_t EVTargetVoltage_3;
	uint16_t EVPreChargeVoltage_3;
}EVDCChargeTargets_3;

typedef struct EVDCMaxLimits_3
{
	uint16_t EVMaxCurrent_3;
	uint32_t EVMaxPower_3;
	uint16_t EVMaxVoltage_3;
	uint8_t EVFullSoC_3;
	uint8_t EVBulkSoC_3;
}EVDCMaxLimits_3;

typedef struct SoftwareInfo_3
{
	uint8_t SoftwareVersionMajor_3;
	uint8_t SoftwareVersionMinor_3;
	uint8_t SoftwareVersionPatch_3;
	uint8_t SoftwareVersionConfig_3;
	uint32_t SoftwareVersionHash_3;
}SoftwareInfo_3;

enum{
	SLACLinkStatusShift,
	QCASLACConfigShift					=	2,
	QCASWEnumShift						=	4,
};

enum{
	SLACLinkStatusMask					=	0b00000011,
	QCASLACConfigMask					=	0b00001100,
	QCASWEnumMask						=	0b11110000,
};

enum{
	InterfaceShift						=	7,
	SeverityShift						=	5,
	CategoryShift						=	0,
};

enum{
	InterfaceMask						=	0b10000000,
	SeverityMask						=	0b01100000,
	CategoryMask						=	0b00011111,
};

enum{
	DiodePresenseShift					=	6,
	TCPStatusShift						=   4,
	AliveCounterShift					=	0,
};

enum{
	ControlPilotStateShift				=	4,
	ActualChargeProtocolShift			=	0,
};

enum{
	ProximityPinStateShift				=	4,
	StateMachineStateShift				=	0,
};

enum{
	ControlPilotDutyCycleShift			=	0,
};

enum{
	DiodePresenseMask					=	0b11000000,
	TCPStatusMask						=   0b00110000,
	AliveCounterMask					=	0b00001111,
};

enum{
	ControlPilotStateMask				=	0b11110000,
	ActualChargeProtocolMask			=	0b00001111,
};

enum{
	ProximityPinStateMask				=	0b11110000,
	StateMachineStateMask				=	0b00001111,
};

enum{
	ControlPilotDutyCycleMask			=	0b01111111,
};

enum{
	EVTimeToFullSOCShift				=	0,
};

enum{
	EVReadyShift						=	6,
};

enum{
	EVCabinConditioningShift			=	0,
	EVRESSConditioningShift				=	2,
	EVTimeToBulkSOCShift				=	4,
};

enum{
	EVChargingCompleteShift				=	0,
	EVBulkChargingCompleteShift			=	2,
	EVErrorCodeShift 					=	4,
};

enum{
	EVTimeToFullSOCMask					=	0b000000111111111111111111,
};

enum{
	EVReadyMask							=	0b11000000,
};

enum{
	EVCabinConditioningMask				=	0b00000011,
	EVRESSConditioningMask				=	0b00001100,
	EVTimeToBulkSOCMask					=	0b001111111111111111110000,
};

enum{
	EVChargingCompleteMask				=	0b00000011,
	EVBulkChargingCompleteMask			=	0b00001100,
	EVErrorCodeMask 					=	0b11110000,
};

enum{
	EVSEIsolationStatusShift			=	0,
	EVSEFreeServiceShift				=	3,
	EVSEVoltageLimitAchievedShift		=	4,
};

enum{
	EVSEStatusCodeShift					=	0,
	EVSECurrentLimitAchievedShift		=	4,
	EVSEPowerLimitAchievedShift			=	6,
};

enum{
	EVSEProcessingCAShift				=	0,
	EVSEProcessingCPDShift				=	2,
	EVSEProcessingCCShift				=	4,
};

enum{
	EVSEIsolationStatusMask				=	0b00000111,
	EVSEFreeServiceMask					=	0b00001000,
	EVSEVoltageLimitAchievedMask		=	0b00110000,
};

enum{
	EVSEStatusCodeMask					=	0b00001111,
	EVSECurrentLimitAchievedMask		=	0b00110000,
	EVSEPowerLimitAchievedMask			=	0b11000000,
};

enum{
	EVSEProcessingCAMask				=	0b00000011,
	EVSEProcessingCPDMask				=	0b00001100,
	EVSEProcessingCCMask				=	0b00110000,
};

enum{
	CHARGEINFO							=	0x100,
	SOFTWAREINFO						=	0x101,
	ERRORCODES							=	0x102,
	HARDWARESTATUS						=	0x103,
	SLACINFO							=	0x104,
	EVDCMAXLIMITS						=	0x200,
	EVDCCHARGETARGETS					=	0x201,
	EVSTATUSDISPLAY						=	0x202,
	EVDCENERGYLIMITS					=	0x203,
	EVMACADDRESS						=	0x204,
	EVSEDCMAXLIMITS						=	0x300,
	EVSEDCREGULATIONLIMITS				=	0x301,
	EVSEDCSTATUS						=	0x302,
	EVSEPLUGSTATUS						=	0x303,
	EVSE_ID								=	0x304,
	EVSEDATETIME						=	0x305,
	HARDWARECONFIG						=	0x306,
	EVSEACCHARGECONTROL					=	0x307,
	BOOTCONFIG							=	0x90000,
	CHARGEINFO_1						=	0x1100,
	SOFTWAREINFO_1						=	0x1101,
	ERRORCODES_1						=	0x1102,
	HARDWARESTATUS_1					=	0x1103,
	SLACINFO_1							=	0x1104,
	EVDCMAXLIMITS_1						=	0x1200,
	EVDCCHARGETARGETS_1					=	0x1201,
	EVSTATUSDISPLAY_1					=	0x1202,
	EVDCENERGYLIMITS_1					=	0x1203,
	EVMACADDRESS_1						=	0x1204,
	EVSEDCMAXLIMITS_1					=	0x1300,
	EVSEDCREGULATIONLIMITS_1			=	0x1301,
	EVSEDCSTATUS_1						=	0x1302,
	EVSEPLUGSTATUS_1					=	0x1303,
	EVSE_ID_1							=	0x1304,
	EVSEDATETIME_1						=	0x1305,
	HARDWARECONFIG_1					=	0x1306,
	EVSEACCHARGECONTROL_1				=	0x1307,
	BOOTCONFIG_1						=	0x91000,
	CHARGEINFO_2						=	0x2100,
	SOFTWAREINFO_2						=	0x2101,
	ERRORCODES_2						=	0x2102,
	HARDWARESTATUS_2					=	0x2103,
	SLACINFO_2							=	0x2104,
	EVDCMAXLIMITS_2						=	0x2200,
	EVDCCHARGETARGETS_2					=	0x2201,
	EVSTATUSDISPLAY_2					=	0x2202,
	EVDCENERGYLIMITS_2					=	0x2203,
	EVMACADDRESS_2						=	0x2204,
	EVSEDCMAXLIMITS_2					=	0x2300,
	EVSEDCREGULATIONLIMITS_2			=	0x2301,
	EVSEDCSTATUS_2						=	0x2302,
	EVSEPLUGSTATUS_2					=	0x2303,
	EVSE_ID_2							=	0x2304,
	EVSEDATETIME_2						=	0x2305,
	HARDWARECONFIG_2					=	0x2306,
	EVSEACCHARGECONTROL_2				=	0x2307,
	BOOTCONFIG_2						=	0x92000,
	CHARGEINFO_3						=	0x3100,
	SOFTWAREINFO_3						=	0x3101,
	ERRORCODES_3						=	0x3102,
	HARDWARESTATUS_3					=	0x3103,
	SLACINFO_3							=	0x3104,
	EVDCMAXLIMITS_3						=	0x3200,
	EVDCCHARGETARGETS_3					=	0x3201,
	EVSTATUSDISPLAY_3					=	0x3202,
	EVDCENERGYLIMITS_3					=	0x3203,
	EVMACADDRESS_3						=	0x3204,
	EVSEDCMAXLIMITS_3					=	0x3300,
	EVSEDCREGULATIONLIMITS_3			=	0x3301,
	EVSEDCSTATUS_3						=	0x3302,
	EVSEPLUGSTATUS_3					=	0x3303,
	EVSE_ID_3							=	0x3304,
	EVSEDATETIME_3						=	0x3305,
	HARDWARECONFIG_3					=	0x3306,
	EVSEACCHARGECONTROL_3				=	0x3307,
	BOOTCONFIG_3						=	0x93000,
};

#define MSDW_LSW_LSB_SHIFT				32
#define MSDW_LSW_MSB_SHIFT				40
#define MSDW_MSW_LSB_SHIFT				48
#define MSDW_MSW_MSB_SHIFT				56

#define SLACInfo_MeasuredAttenuation_factor						0.5
#define EVDCEnergyLimits_EVEnergyRequest_factor					100
#define EVDCEnergyLimits_EVEnergyCapacity_factor 				100
#define evstatusdisplay_EVSoC_factor							0.5
#define evdcchargetargets_evtargetcurrent_factor				0.1
#define evdcchargetargets_evtargetcurrent_offset				3250
#define evdcchargetargets_evtargetvoltage_factor				0.1
#define evdcchargetargets_evprechargevoltage_factor				0.1
#define evdcmaxlimits_evmaxcurrent_factor						0.1
#define evdcmaxlimits_evmaxpower_factor							100
#define evdcmaxlimits_evmaxvoltage_factor						0.1
#define evdcmaxlimits_evfullsoc_factor							0.5
#define evdcmaxlimits_evbulksoc_factor							0.5
#define evsedcstatus_evsepresentcurrent_factor					0.1
#define evsedcstatus_evsepresentcurrent_offset					3250
#define evsedcstatus_evsepresentvoltage_factor					0.1
#define evsedcregulationlimits_evsemincurrent_offset			3250
#define evsedcregulationlimits_evsemincurrent_factor			0.1
#define evsedcregulationlimits_evseminvoltage_factor			0.1
#define evsedcregulationlimits_evsepeakcurrentripple_factor		0.2
#define evsedcmaxlimits_evsemaxcurrent_factor					0.1
#define evsedcmaxlimits_evsemaxvoltage_factor					0.1
#define evsedcmaxlimits_evsemaxpower_factor						100
#define evsedcmaxlimits_evseenergytobedelivered_factor			100
#define RECEIVE_IDNO_MAX										40

//#define MAX_VOLTAGE 1000
//#define MAX_CURRENT 100		//400V-80A-32kW
//#define MAX_CURRENT2 200	//400V-100A-36kW
//#define MAX_CURRENT3 200
//#define MAX_POWER2 60000
//#define MAX_POWER3 60000
//#define MAX_POWER 30000
//#define MAX_VOLTAGE 1000
//#define MAX_CURRENT 35
//#define MAX_CURRENT2 50
//#define MAX_CURRENT3 50
//#define MAX_POWER2 20000
//#define MAX_POWER3 20000
//#define MAX_POWER 24000
//#define MAX_VOLTAGE 1000
//#define MAX_CURRENT 35
//#define MAX_CURRENT2 70
//#define MAX_CURRENT3 70
//#define MAX_POWER2 28000
//#define MAX_POWER3 28000
//#define MAX_POWER 14000

/*..................Parameters to be send from SECC to CME0.................*/
extern EVSEACChargeControl evseacchargecontrol;
extern HardwareConfig hardwareconfig;
extern EVSEDateTime evsedatetime;
extern EVSEID evse_id;
extern EVSEPlugStatus evseplugstatus;
extern EVSEDCStatus evsedcstatus;
extern EVSEDCRegulationLimits evsedcregulationlimits;
extern EVSEDCMaxLimit evsedcmaxlimit;

/*..................Parameters to be send from SECC to CME1.................*/
extern EVSEACChargeControl_1 evseacchargecontrol_1;
extern HardwareConfig_1 hardwareconfig_1;
extern EVSEDateTime_1 evsedatetime_1;
extern EVSEID_1 evse_id_1;
extern EVSEPlugStatus_1 evseplugstatus_1;
extern EVSEDCStatus_1 evsedcstatus_1;
extern EVSEDCRegulationLimits_1 evsedcregulationlimits_1;
extern EVSEDCMaxLimit_1 evsedcmaxlimit_1;

/*..................Parameters to be send from SECC to CME2.................*/
extern EVSEACChargeControl_2 evseacchargecontrol_2;
extern HardwareConfig_2 hardwareconfig_2;
extern EVSEDateTime_2 evsedatetime_2;
extern EVSEID_2 evse_id_2;
extern EVSEPlugStatus_2 evseplugstatus_2;
extern EVSEDCStatus_2 evsedcstatus_2;
extern EVSEDCRegulationLimits_2 evsedcregulationlimits_2;
extern EVSEDCMaxLimit_2 evsedcmaxlimit_2;

/*..................Parameters to be send from SECC to CME3.................*/
extern EVSEACChargeControl_3 evseacchargecontrol_3;
extern HardwareConfig_3 hardwareconfig_3;
extern EVSEDateTime_3 evsedatetime_3;
extern EVSEID_3 evse_id_3;
extern EVSEPlugStatus_3 evseplugstatus_3;
extern EVSEDCStatus_3 evsedcstatus_3;
extern EVSEDCRegulationLimits_3 evsedcregulationlimits_3;
extern EVSEDCMaxLimit_3 evsedcmaxlimit_3;

/*.......................Parameter to be send from CME0 to SECC.........................*/
extern SLACInfo slacinfo;
extern HardwareStatus hardwarestatus;
extern EVMacAddress evmacaddress_0;
extern EVDCEnergyLimits evdcenergylimits;
extern BootConfig bootconfig;
extern ErrorCodes errorcodes;
extern ChargeInfo chargeinfo;
extern EVStatusDisplay evstatusdisplay;
extern EVDCChargeTargets evdcchargetargets;
extern EVDCMaxLimits evdcmaxlimits;
extern SoftwareInfo softwareinfo;

/*.......................Parameter to be send from CME1 to SECC.........................*/
extern SLACInfo_1 slacinfo_1;
extern HardwareStatus_1 hardwarestatus_1;
extern EVMacAddress_1 evmacaddress_1;
extern EVDCEnergyLimits_1 evdcenergylimits_1;
extern BootConfig_1 bootconfig_1;
extern ErrorCodes_1 errorcodes_1;
extern ChargeInfo_1 chargeinfo_1;
extern EVStatusDisplay_1 evstatusdisplay_1;
extern EVDCChargeTargets_1 evdcchargetargets_1;
extern EVDCMaxLimits_1 evdcmaxlimits_1;
extern SoftwareInfo_1 softwareinfo_1;

/*.......................Parameter to be send from CME2 to SECC.........................*/
extern SLACInfo_2 slacinfo_2;
extern HardwareStatus_2 hardwarestatus_2;
extern EVMacAddress_2 evmacaddress_2;
extern EVDCEnergyLimits_2 evdcenergylimits_2;
extern BootConfig_2 bootconfig_2;
extern ErrorCodes_2 errorcodes_2;
extern ChargeInfo_2 chargeinfo_2;
extern EVStatusDisplay_2 evstatusdisplay_2;
extern EVDCChargeTargets_2 evdcchargetargets_2;
extern EVDCMaxLimits_2 evdcmaxlimits_2;
extern SoftwareInfo_2 softwareinfo_2;

/*.......................Parameter to be send from CME3 to SECC.........................*/
extern SLACInfo_3 slacinfo_3;
extern HardwareStatus_3 hardwarestatus_3;
extern EVMacAddress_3 evmacaddress_3;
extern EVDCEnergyLimits_3 evdcenergylimits_3;
extern BootConfig_3 bootconfig_3;
extern ErrorCodes_3 errorcodes_3;
extern ChargeInfo_3 chargeinfo_3;
extern EVStatusDisplay_3 evstatusdisplay_3;
extern EVDCChargeTargets_3 evdcchargetargets_3;
extern EVDCMaxLimits_3 evdcmaxlimits_3;
extern SoftwareInfo_3 softwareinfo_3;

extern flexcan_handle_t flexcanHandle_plc;
extern flexcan_mb_transfer_t txXfer_plc, rxXfer_plc;
extern flexcan_frame_t frame_plc;

extern bool delay10Completed;
extern bool delay11Completed;
extern bool delay12Completed;
extern bool delay13Completed;

extern volatile bool txComplete_plc;
extern volatile bool rxComplete_plc;
extern volatile bool wakenUp_plc;
extern bool txCompleteFlag_plc;
extern uint8_t plctransmitselectionflag;
extern bool interruptenableflag;
extern bool TXinterruptenableflag;
extern bool RXinterruptenableflag;
extern bool errorvar;
extern bool plctimeoutflag;
extern bool targetparameterreceived;
extern bool readoutputcurrentflag;
extern uint8_t txCompleteCounterPLC;
extern void transmitFunc_plc();
extern void frameSet(uint8_t *byte);
extern void plc_write();
extern void resetFrame();
extern void printFrame();
extern void plc_read();
extern void EVSEInitialize(bool);
extern void DisablePLCInterrupts();
extern void flexcanhandleinitialization();
extern void flexcanenableinterrupts();
extern void flexcandisableTXinterrupts();
extern void flexcanenableTXinterrupts();
extern void flexcanenableRXinterrupts();
extern void flexcandisableRXinterrupts();
extern void flexcandisableinterrupts();
extern void chargingState();
extern uint8_t plc_status[13], plc2_status[13], plc_failure, plc2_failure, plc3_failure, plc4_failure;
extern bool plc1_vehicle_error, plc2_vehicle_error;
extern uint8_t initialSOC, initialSOC2, charginginitialSOC, charginginitialSOC2, StartSOC, StartSOC2, EndSOC, EndSOC2, finalSOC, finalSOC2;
extern float initialEnergy, initialEnergy2, finalEnergy, finalEnergy2, SessionEnergyConsumption, SessionEnergyConsumption2;
//extern uint8_t gun_no, no_of_gun, no_of_gun_var2;
extern uint8_t gunstatus2_display_finished_timeout;
extern uint8_t gunstatus_display_finished_timeout;
extern bool pluggedIN, pluggedIN2;
extern uint32_t PLC_COUNTER_FLAG, PLC_COUNTER_FLAG2, PLC_COUNTER_FLAG3, PLC_COUNTER_FLAG4, LAST_PLC_COUNTER_FLAG4, LAST_PLC_COUNTER_FLAG2;
extern uint16_t COUNTER, TRANSMIT_COUNTER;
extern uint32_t PLC_ID_array[150], PLC_TRANSMIT_ID_array[250];
extern void PLC_RECEIVED_PARAMETER_RESET();
extern void PLCCommunication();
extern uint8_t previousAliveCounter[4];
extern uint32_t gunfailcounter[4];
extern uint8_t chargingState_counter;
extern uint8_t LASTCPSTATE, LASTCPSTATE2;
extern uint64_t autocharge_macid, qrcode_macid[4];
extern bool qrcode_macid_received_flag[4];
extern bool dual_gun_simultaneous_charging_flag[4];
extern float chargingscalingfactor2, chargingscalingfactor;
extern int16_t lasttargetcurrent[4];
extern uint8_t plc_state[4];
extern uint64_t evmac[4];
extern bool charging_flag[4];
extern uint8_t counter_evdisconnect[4];
#endif /* PLC_H_ */
