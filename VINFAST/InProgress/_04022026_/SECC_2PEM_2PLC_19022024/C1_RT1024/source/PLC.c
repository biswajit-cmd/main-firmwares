/*
 * PLC.c
 *
 *  Created on: 13-Jul-2023
 *      Author: Administrator
 */

#include "PLC.h"
#include "CAN.h"
#include "delay.h"
#include "modbus.h"
#include "math.h"
#include "HMI.h"
#include "OCPP.h"
#include "RFID.h"
#include "IMD.h"
#include "datalogging.h"

#define FLEXCAN_BASE CAN2_PERIPHERAL

uint8_t previousAliveCounter[4] = {0};
uint32_t gunfailcounter[4] = {0};
void PLCCommunication();
void PLC_RECEIVED_PARAMETER_RESET();
uint32_t PLC_ID_array[150] = {0}, PLC_TRANSMIT_ID_array[250] = {0};
uint16_t COUNTER = 0, TRANSMIT_COUNTER;
uint32_t PLC_COUNTER_FLAG = 0, PLC_COUNTER_FLAG2 = 0, PLC_COUNTER_FLAG3 = 0, PLC_COUNTER_FLAG4 = 0, LAST_PLC_COUNTER_FLAG4 = 0, LAST_PLC_COUNTER_FLAG2 = 0;
bool PLC_NEXT_MESSAGE_TRANSFER_COMPLETE_FLAG = true;
uint8_t commissueflag_plc = 1;
uint32_t ID = EVSEDATETIME, receive_ID;
uint8_t IDno = 41, receive_IDno;
uint8_t modulechangeover_var2 = 0;
uint8_t C3C6TURNONDELAY = 0;
uint8_t gunstatus2_display_finished_timeout=0;
uint8_t gunstatus_display_finished_timeout=0;
bool charging_flag[4] = {0};
uint8_t counter_gunstatus_0[4] = {0};

/*..................Parameters to be send from SECC to CME0.................*/
EVSEACChargeControl evseacchargecontrol;
HardwareConfig hardwareconfig;
EVSEDateTime evsedatetime;
EVSEID evse_id;
EVSEPlugStatus evseplugstatus;
EVSEDCStatus evsedcstatus;
EVSEDCRegulationLimits evsedcregulationlimits;
EVSEDCMaxLimit evsedcmaxlimit;

/*..................Parameters to be send from SECC to CME1.................*/
EVSEACChargeControl_1 evseacchargecontrol_1;
HardwareConfig_1 hardwareconfig_1;
EVSEDateTime_1 evsedatetime_1;
EVSEID_1 evse_id_1;
EVSEPlugStatus_1 evseplugstatus_1;
EVSEDCStatus_1 evsedcstatus_1;
EVSEDCRegulationLimits_1 evsedcregulationlimits_1;
EVSEDCMaxLimit_1 evsedcmaxlimit_1;

/*..................Parameters to be send from SECC to CME2.................*/
EVSEACChargeControl_2 evseacchargecontrol_2;
HardwareConfig_2 hardwareconfig_2;
EVSEDateTime_2 evsedatetime_2;
EVSEID_2 evse_id_2;
EVSEPlugStatus_2 evseplugstatus_2;
EVSEDCStatus_2 evsedcstatus_2;
EVSEDCRegulationLimits_2 evsedcregulationlimits_2;
EVSEDCMaxLimit_2 evsedcmaxlimit_2;

/*..................Parameters to be send from SECC to CME3.................*/
EVSEACChargeControl_3 evseacchargecontrol_3;
HardwareConfig_3 hardwareconfig_3;
EVSEDateTime_3 evsedatetime_3;
EVSEID_3 evse_id_3;
EVSEPlugStatus_3 evseplugstatus_3;
EVSEDCStatus_3 evsedcstatus_3;
EVSEDCRegulationLimits_3 evsedcregulationlimits_3;
EVSEDCMaxLimit_3 evsedcmaxlimit_3;

/*.......................Parameter to be send from CME0 to SECC.........................*/
SLACInfo slacinfo;
HardwareStatus hardwarestatus;
EVMacAddress evmacaddress_0;
EVDCEnergyLimits evdcenergylimits;
BootConfig bootconfig;
ErrorCodes errorcodes;
ChargeInfo chargeinfo;
EVStatusDisplay evstatusdisplay;
EVDCChargeTargets evdcchargetargets;
EVDCMaxLimits evdcmaxlimits;
SoftwareInfo softwareinfo;

/*.......................Parameter to be send from CME1 to SECC.........................*/
SLACInfo_1 slacinfo_1;
HardwareStatus_1 hardwarestatus_1;
EVMacAddress_1 evmacaddress_1;
EVDCEnergyLimits_1 evdcenergylimits_1;
BootConfig_1 bootconfig_1;
ErrorCodes_1 errorcodes_1;
ChargeInfo_1 chargeinfo_1;
EVStatusDisplay_1 evstatusdisplay_1;
EVDCChargeTargets_1 evdcchargetargets_1;
EVDCMaxLimits_1 evdcmaxlimits_1;
SoftwareInfo_1 softwareinfo_1;

/*.......................Parameter to be send from CME2 to SECC.........................*/
SLACInfo_2 slacinfo_2;
HardwareStatus_2 hardwarestatus_2;
EVMacAddress_2 evmacaddress_2;
EVDCEnergyLimits_2 evdcenergylimits_2;
BootConfig_2 bootconfig_2;
ErrorCodes_2 errorcodes_2;
ChargeInfo_2 chargeinfo_2;
EVStatusDisplay_2 evstatusdisplay_2;
EVDCChargeTargets_2 evdcchargetargets_2;
EVDCMaxLimits_2 evdcmaxlimits_2;
SoftwareInfo_2 softwareinfo_2;

/*.......................Parameter to be send from CME3 to SECC.........................*/
SLACInfo_3 slacinfo_3;
HardwareStatus_3 hardwarestatus_3;
EVMacAddress_3 evmacaddress_3;
EVDCEnergyLimits_3 evdcenergylimits_3;
BootConfig_3 bootconfig_3;
ErrorCodes_3 errorcodes_3;
ChargeInfo_3 chargeinfo_3;
EVStatusDisplay_3 evstatusdisplay_3;
EVDCChargeTargets_3 evdcchargetargets_3;
EVDCMaxLimits_3 evdcmaxlimits_3;
SoftwareInfo_3 softwareinfo_3;

flexcan_handle_t flexcanHandle_plc;
flexcan_mb_transfer_t txXfer_plc, rxXfer_plc;
flexcan_frame_t frame_plc;
bool delay10Completed = false;
bool delay11Completed = false;
bool delay12Completed = false;
bool delay13Completed = false;

volatile bool txComplete_plc = false;
bool errorvar_plc = 0;
volatile bool rxComplete_plc = 0;
volatile bool wakenUp_plc = false;
bool txCompleteFlag_plc = true;
uint8_t plctransmitselectionflag = 0;
bool interruptenableflag = false;
bool TXinterruptenableflag = false;
bool RXinterruptenableflag = false;
bool plctimeoutflag = false;
bool targetparameterreceived = false;
uint8_t plcid[96] = {0};
uint8_t pos = 0;
bool readoutputcurrentflag = false;
uint8_t errorcounter_plc = 0, errorcounter_plc2=0;
bool pluggedIN=0, pluggedIN2=0, plcaliveflag=1;
uint8_t pluggedINCounter = 0, pluggedIN2Counter = 0;
uint8_t plcdeadcounter=0;
uint8_t otheroperation_counter = 0;
uint8_t LASTCPSTATE = 15, LASTCPSTATE2 = 15;
uint64_t autocharge_macid = 0, qrcode_macid[4] = {0};
bool qrcode_macid_received_flag[4] = {0};
bool dual_gun_simultaneous_charging_flag[4] = {0};
uint8_t plc_state[4] = {1,1,1,1};
bool MULTIPLE_GUN_CHARGING_FLAG = 0;
uint8_t MULTIPLE_CHARGING_GUN_NO = 1;
float chargingscalingfactor2 = 1.0, chargingscalingfactor = 1.0;
uint8_t lastEVSEStatusCode = 14, lastEVSEStatusCode2 = 14;
int16_t lasttargetcurrent[4] = {65535, 65535, 65535, 65535};
uint64_t evmac[4] = {0};
uint8_t laststatuscode[4] = {0};
uint8_t last_gunstatus_display[4]={0};
bool plc_flag[4] = {1,1,1,1};
uint8_t evdisconnect_reset_flag[4] = {0};
uint8_t counter_evdisconnect[4] = {0};
uint8_t counter_statuscode_reset[4] = {0};
uint8_t counter_EVSEProcessingCA[4] = {0};
uint8_t counter_EVSEProcessingCPD[4] = {0};
uint8_t counter_EVSEProcessingCC[4] = {0};
float EV_INITIAL_PRECHARGE_V[4] = {200.0,200.0,200.0,200.0};

void transmitFunc_plc();
void frameSet(uint8_t *byte);
void plc_write();
void resetFrame();
void printFrame();
void resetBuffer();
void printBuffer();
void plc_read();
void EVSEInitialize(bool);
void DisablePLCInterrupts();
void chargingState();

void flexcanenableinterrupts();
void flexcandisableTXinterrupts();
void flexcanenableTXinterrupts();
void flexcanenableRXinterrupts();
void flexcandisableRXinterrupts();
void flexcandisableinterrupts();

/* CAN2 transfer callback function (ISR).
 * Whenever any CAN frame transfer is completed interrupt is generated and ISR is called.
 * */

void PLC_CALLBACK_FUNCTION(CAN_Type *base, flexcan_handle_t *handle, status_t status, uint32_t result, void *userData)
{
	switch(status)
	{
		case kStatus_FLEXCAN_TxIdle:
			if(plc_flag[0] && !plc_failure && ID == EVSEDCSTATUS/* && (evsedcstatus.EVSEStatusCode == 0x02 || evsedcstatus.EVSEStatusCode == 0x05)/* && (plc_status[7] == 0 || plc_status[8] == 0 || plc_status[9] == 0 || plc_status[10] == 0 || plc_status[11] == 0 || plc_status[12] == 0)*/)
			{
				if(evsedcstatus.EVSEStatusCode == 0x02 || evsedcstatus.EVSEStatusCode == 0x05)
				{
					if(counter_statuscode_reset[0] >= 2)
					{
						evsedcstatus.EVSEStatusCode = 0x00;
						counter_statuscode_reset[0] = 0;
					}
					else
					{
						counter_statuscode_reset[0]++;
					}
				}
				else if(evsedcstatus.EVSEStatusCode == 0x00)
				{
					if(counter_statuscode_reset[0] >= 2)
					{
						evsedcstatus.EVSEStatusCode = 0x0c;
						counter_statuscode_reset[0] = 0;
					}
					else
					{
						counter_statuscode_reset[0]++;
					}
				}
			}
			if(plc_flag[1] && !plc2_failure && ID == EVSEDCSTATUS_1/* && (evsedcstatus_1.EVSEStatusCode_1 == 0x02 || evsedcstatus_1.EVSEStatusCode_1 == 0x05)/* && (plc_status[7] == 0 || plc_status[8] == 0 || plc_status[9] == 0 || plc_status[10] == 0 || plc_status[11] == 0 || plc_status[12] == 0)*/)
			{
				if(evsedcstatus_1.EVSEStatusCode_1 == 0x02 || evsedcstatus_1.EVSEStatusCode_1 == 0x05)
				{
					if(counter_statuscode_reset[1] >= 2)
					{
						evsedcstatus_1.EVSEStatusCode_1 = 0x00;
						counter_statuscode_reset[1] = 0;
					}
					else
					{
						counter_statuscode_reset[1]++;
					}
				}
				else if(evsedcstatus_1.EVSEStatusCode_1 == 0x00)
				{
					if(counter_statuscode_reset[1] >= 2)
					{
						evsedcstatus_1.EVSEStatusCode_1 = 0x0c;
						counter_statuscode_reset[1] = 0;
					}
					else
					{
						counter_statuscode_reset[1]++;
					}
				}
			}
			if(plc_flag[0] && !plc_failure && ID == EVSEDCSTATUS && auto_charge_flag)
			{
				if(chargeinfo.StateMachineState == 0x02 && evsedcstatus.EVSEProcessingCA == 1)
				{
					if(counter_EVSEProcessingCA[0] >= 2)
					{
						evsedcstatus.EVSEProcessingCA = 2;
						counter_EVSEProcessingCA[0] = 0;
					}
					else
					{
						counter_EVSEProcessingCA[0]++;
					}
				}
				else if(chargeinfo.StateMachineState == 0x03 && evsedcstatus.EVSEProcessingCPD == 1)
				{
					if(evsedcstatus.EVSEProcessingCA == 1)
					{
						evsedcstatus.EVSEProcessingCA = 2;
						counter_EVSEProcessingCA[0] = 0;
					}
					if(counter_EVSEProcessingCPD[0] >= 2)
					{
						evsedcstatus.EVSEProcessingCPD = 2;
						counter_EVSEProcessingCPD[0] = 0;
					}
					else
					{
						counter_EVSEProcessingCPD[0]++;
					}
				}
				else if(chargeinfo.StateMachineState >= 0x04 && evsedcstatus.EVSEProcessingCC == 1)
				{
					if(evsedcstatus.EVSEProcessingCA == 1)
					{
						evsedcstatus.EVSEProcessingCA = 2;
						counter_EVSEProcessingCA[0] = 0;
					}
					if(evsedcstatus.EVSEProcessingCPD == 1)
					{
						evsedcstatus.EVSEProcessingCPD = 2;
						counter_EVSEProcessingCPD[0] = 0;
					}
					if(counter_EVSEProcessingCC[0] >= 2)
					{
						evsedcstatus.EVSEProcessingCC = 2;
						counter_EVSEProcessingCC[0] = 0;
					}
					else
					{
						counter_EVSEProcessingCC[0]++;
					}
				}
				else if(chargeinfo.StateMachineState == 0x05)
				{
					if(evsedcstatus.EVSEProcessingCA == 0)
					{
						evsedcstatus.EVSEProcessingCA = 1;
						counter_EVSEProcessingCA[0] = 0;
					}
					else if(evsedcstatus.EVSEProcessingCA == 1)
					{
						evsedcstatus.EVSEProcessingCA = 2;
						counter_EVSEProcessingCA[0] = 0;
					}
					if(evsedcstatus.EVSEProcessingCPD == 0)
					{
						evsedcstatus.EVSEProcessingCPD = 1;
						counter_EVSEProcessingCPD[0] = 0;
					}
					else if(evsedcstatus.EVSEProcessingCPD == 1)
					{
						evsedcstatus.EVSEProcessingCPD = 2;
						counter_EVSEProcessingCPD[0] = 0;
					}
					if(evsedcstatus.EVSEProcessingCC == 0)
					{
						evsedcstatus.EVSEProcessingCC = 1;
						counter_EVSEProcessingCC[0] = 0;
					}
					else if(evsedcstatus.EVSEProcessingCC == 1)
					{
						evsedcstatus.EVSEProcessingCC = 2;
						counter_EVSEProcessingCC[0] = 0;
					}
				}
			}
			if(plc_flag[1] && !plc2_failure && ID == EVSEDCSTATUS_1 && auto_charge_flag)
			{
				if(chargeinfo_1.StateMachineState_1 == 0x02 && evsedcstatus_1.EVSEProcessingCA_1 == 1)
				{
					if(counter_EVSEProcessingCA[1] >= 2)
					{
						evsedcstatus_1.EVSEProcessingCA_1 = 2;
						counter_EVSEProcessingCA[1] = 0;
					}
					else
					{
						counter_EVSEProcessingCA[1]++;
					}
				}
				else if(chargeinfo_1.StateMachineState_1 == 0x03 && evsedcstatus_1.EVSEProcessingCPD_1 == 1)
				{
					if(evsedcstatus_1.EVSEProcessingCA_1 == 1)
					{
						evsedcstatus_1.EVSEProcessingCA_1 = 2;
						counter_EVSEProcessingCA[1] = 0;
					}
					if(counter_EVSEProcessingCPD[1] >= 2)
					{
						evsedcstatus_1.EVSEProcessingCPD_1 = 2;
						counter_EVSEProcessingCPD[1] = 0;
					}
					else
					{
						counter_EVSEProcessingCPD[1]++;
					}
				}
				else if(chargeinfo_1.StateMachineState_1 >= 0x04 && evsedcstatus_1.EVSEProcessingCC_1 == 1)
				{
					if(evsedcstatus_1.EVSEProcessingCA_1 == 1)
					{
						evsedcstatus_1.EVSEProcessingCA_1 = 2;
						counter_EVSEProcessingCA[1] = 0;
					}
					if(evsedcstatus_1.EVSEProcessingCPD_1 == 1)
					{
						evsedcstatus_1.EVSEProcessingCPD_1 = 2;
						counter_EVSEProcessingCPD[1] = 0;
					}
					if(counter_EVSEProcessingCC[1] >= 2)
					{
						evsedcstatus_1.EVSEProcessingCC_1 = 2;
						counter_EVSEProcessingCC[1] = 0;
					}
					else
					{
						counter_EVSEProcessingCC[1]++;
					}
				}
				else if(chargeinfo_1.StateMachineState_1 == 0x05)
				{
					if(evsedcstatus_1.EVSEProcessingCA_1 == 0)
					{
						evsedcstatus_1.EVSEProcessingCA_1 = 1;
						counter_EVSEProcessingCA[1] = 0;
					}
					else if(evsedcstatus_1.EVSEProcessingCA_1 == 1)
					{
						evsedcstatus_1.EVSEProcessingCA_1 = 2;
						counter_EVSEProcessingCA[1] = 0;
					}
					if(evsedcstatus_1.EVSEProcessingCPD_1 == 0)
					{
						evsedcstatus_1.EVSEProcessingCPD_1 = 1;
						counter_EVSEProcessingCPD[1] = 0;
					}
					else if(evsedcstatus_1.EVSEProcessingCPD_1 == 1)
					{
						evsedcstatus_1.EVSEProcessingCPD_1 = 2;
						counter_EVSEProcessingCPD[1] = 0;
					}
					if(evsedcstatus_1.EVSEProcessingCC_1 == 0)
					{
						evsedcstatus_1.EVSEProcessingCC_1 = 1;
						counter_EVSEProcessingCC[1] = 0;
					}
					else if(evsedcstatus_1.EVSEProcessingCC_1 == 1)
					{
						evsedcstatus_1.EVSEProcessingCC_1 = 2;
						counter_EVSEProcessingCC[1] = 0;
					}
				}
			}
			txComplete_plc = true;
			break;
		case kStatus_FLEXCAN_RxIdle:
			plc_frame_function(0, 0, false, true);
//			plc_flag[0] = 1;
//			plc_flag[1] = 1;
			break;
		case kStatus_FLEXCAN_UnHandled:
			break;
		case kStatus_FLEXCAN_ErrorStatus:
			break;
		default:
			break;
	}
}

//static FLEXCAN_CALLBACK(flexcan_callback_plc)
//{
////	LPUART_WriteBlocking(LPUART1_PERIPHERAL, &status, 4);
////	LPUART_WriteBlocking(LPUART1_PERIPHERAL, "\n", 1);
////	CAN1_INTERRUPT_STATUS = status;
//    switch (status)
//    {
//        case kStatus_FLEXCAN_RxIdle:
//        	if(pos<6)
//        	{
//        		if (result>0 && result<=40)
//        		{
//        			plcid[12*pos] = (frame_plc.id >> 24) & 0xff;
//        			plcid[12*pos+1] = (frame_plc.id >> 16) & 0xff;
//        			plcid[12*pos+2] = (frame_plc.id >> 8) & 0xff;
//        			plcid[12*pos+3] = (frame_plc.id >> 0) & 0xff;
//        			plcid[12*pos+4] = frame_plc.dataByte0;
//        			plcid[12*pos+5] = frame_plc.dataByte1;
//        			plcid[12*pos+6] = frame_plc.dataByte2;
//        			plcid[12*pos+7] = frame_plc.dataByte3;
//        			plcid[12*pos+8] = frame_plc.dataByte4;
//        			plcid[12*pos+9] = frame_plc.dataByte5;
//        			plcid[12*pos+10] = frame_plc.dataByte6;
//        			plcid[12*pos+11] = frame_plc.dataByte7;
//        			rxComplete_plc = 1;
//        			if(result>0 && result<=10)
//        			{
//        				plc_status[0] = 0;
//        				plc_failure = 0;
//        			}
//        			if(result>10 && result<=20)
//        			{
//            			plc2_status[0] = 0;
//            			plc2_failure = 0;
//        			}
//
//        			pos++;
//        		}
//        	}
//            break;
//
//        case kStatus_FLEXCAN_TxIdle:
//        	if (result>=41 && result<=60)
//        		txComplete_plc = true;
////        	LPUART_WriteBlocking(LPUART1_PERIPHERAL, "PLCTX\n", 6);
//            break;
//
//        case kStatus_FLEXCAN_ErrorStatus:
//             errorvar_plc = 1;
////             LPUART_WriteBlocking(LPUART1_PERIPHERAL, "PLCERR\n", 7);
//             break;
//
//        case kStatus_FLEXCAN_WakeUp:
//            wakenUp_plc = true;
////            LPUART_WriteBlocking(LPUART1_PERIPHERAL, "PLCWAKE\n", 8);
//            break;
//
//        default:
//        	display("\n\rotherplcfault\n\r", 17);
//            break;
//    }
//}
//
//void flexcanenableinterrupts()
//{
//	#if (defined(FSL_FEATURE_FLEXCAN_HAS_EXTENDED_FLAG_REGISTER)) && (FSL_FEATURE_FLEXCAN_HAS_EXTENDED_FLAG_REGISTER > 0)
//        uint64_t u64mask = 1;
//        FLEXCAN_EnableMbInterrupts(FLEXCAN_BASE, ((u64mask << 1)|(u64mask << 2)|(u64mask << 3)|(u64mask << 4)|(u64mask << 5)|(u64mask << 6)|(u64mask << 7)|(u64mask << 8)|(u64mask << 9)|(u64mask << 10)|(u64mask << 11)|(u64mask << 12)|(u64mask << 13)|(u64mask << 14)|(u64mask << 15)|(u64mask << 16)|(u64mask << 17)|(u64mask << 18)|(u64mask << 19)|(u64mask << 20)|(u64mask << 21)|(u64mask << 22)|(u64mask << 23)|(u64mask << 24)|(u64mask << 25)|(u64mask << 26)|(u64mask << 27)|(u64mask << 28)|(u64mask << 29)|(u64mask << 30)|(u64mask << 31)|(u64mask << 32)|(u64mask << 33)|(u64mask << 34)|(u64mask << 35)|(u64mask << 36)|(u64mask << 37)|(u64mask << 38)|(u64mask << 39)|(u64mask << 40)|(u64mask << 41)|(u64mask << 42)|(u64mask << 43)|(u64mask << 44)|(u64mask << 45)|(u64mask << 46)|(u64mask << 47)|(u64mask << 48)|(u64mask << 49)|(u64mask << 50)|(u64mask << 51)|(u64mask << 52)|(u64mask << 53)|(u64mask << 54)|(u64mask << 55)|(u64mask << 56)|(u64mask << 57)|(u64mask << 58)|(u64mask << 59)|(u64mask << 60)));
//	#endif
//    interruptenableflag = true;
//    TXinterruptenableflag = true;
//    RXinterruptenableflag = true;
//}
//
//void flexcandisableTXinterrupts()
//{
//	#if (defined(FSL_FEATURE_FLEXCAN_HAS_EXTENDED_FLAG_REGISTER)) && (FSL_FEATURE_FLEXCAN_HAS_EXTENDED_FLAG_REGISTER > 0)
//        uint64_t u64mask = 1;
//        FLEXCAN_DisableMbInterrupts(FLEXCAN_BASE, ((u64mask << 41)|(u64mask << 42)|(u64mask << 43)|(u64mask << 44)|(u64mask << 45)|(u64mask << 46)|(u64mask << 47)|(u64mask << 48)|(u64mask << 49)|(u64mask << 50)|(u64mask << 51)|(u64mask << 52)|(u64mask << 53)|(u64mask << 54)|(u64mask << 55)|(u64mask << 56)|(u64mask << 57)|(u64mask << 58)|(u64mask << 59)|(u64mask << 60)));
//	#endif
//    TXinterruptenableflag = false;
//}
//
//void flexcanenableTXinterrupts()
//{
//	#if (defined(FSL_FEATURE_FLEXCAN_HAS_EXTENDED_FLAG_REGISTER)) && (FSL_FEATURE_FLEXCAN_HAS_EXTENDED_FLAG_REGISTER > 0)
//        uint64_t u64mask = 1;
//        FLEXCAN_EnableMbInterrupts(FLEXCAN_BASE, ((u64mask << 41)|(u64mask << 42)|(u64mask << 43)|(u64mask << 44)|(u64mask << 45)|(u64mask << 46)|(u64mask << 47)|(u64mask << 48)|(u64mask << 49)|(u64mask << 50)|(u64mask << 51)|(u64mask << 52)|(u64mask << 53)|(u64mask << 54)|(u64mask << 55)|(u64mask << 56)|(u64mask << 57)|(u64mask << 58)|(u64mask << 59)|(u64mask << 60)));
//	#endif
//    TXinterruptenableflag = true;
//}
//
//void flexcanenableRXinterrupts()
//{
//	#if (defined(FSL_FEATURE_FLEXCAN_HAS_EXTENDED_FLAG_REGISTER)) && (FSL_FEATURE_FLEXCAN_HAS_EXTENDED_FLAG_REGISTER > 0)
//        uint64_t u64mask = 1;
//        FLEXCAN_EnableMbInterrupts(FLEXCAN_BASE, ((u64mask << 1)|(u64mask << 2)|(u64mask << 3)|(u64mask << 4)|(u64mask << 5)|(u64mask << 6)|(u64mask << 7)|(u64mask << 8)|(u64mask << 9)|(u64mask << 10)|(u64mask << 11)|(u64mask << 12)|(u64mask << 13)|(u64mask << 14)|(u64mask << 15)|(u64mask << 16)|(u64mask << 17)|(u64mask << 18)|(u64mask << 19)|(u64mask << 20)|(u64mask << 21)|(u64mask << 22)|(u64mask << 23)|(u64mask << 24)|(u64mask << 25)|(u64mask << 26)|(u64mask << 27)|(u64mask << 28)|(u64mask << 29)|(u64mask << 30)|(u64mask << 31)|(u64mask << 32)|(u64mask << 33)|(u64mask << 34)|(u64mask << 35)|(u64mask << 36)|(u64mask << 37)|(u64mask << 38)|(u64mask << 39)|(u64mask << 40)));
//	#endif
//    RXinterruptenableflag = true;
//}
//
//void flexcandisableRXinterrupts()
//{
//	#if (defined(FSL_FEATURE_FLEXCAN_HAS_EXTENDED_FLAG_REGISTER)) && (FSL_FEATURE_FLEXCAN_HAS_EXTENDED_FLAG_REGISTER > 0)
//    	uint64_t u64mask = 1;
//    	FLEXCAN_DisableMbInterrupts(FLEXCAN_BASE, ((u64mask << 1)|(u64mask << 2)|(u64mask << 3)|(u64mask << 4)|(u64mask << 5)|(u64mask << 6)|(u64mask << 7)|(u64mask << 8)|(u64mask << 9)|(u64mask << 10)|(u64mask << 11)|(u64mask << 12)|(u64mask << 13)|(u64mask << 14)|(u64mask << 15)|(u64mask << 16)|(u64mask << 17)|(u64mask << 18)|(u64mask << 19)|(u64mask << 20)|(u64mask << 21)|(u64mask << 22)|(u64mask << 23)|(u64mask << 24)|(u64mask << 25)|(u64mask << 26)|(u64mask << 27)|(u64mask << 28)|(u64mask << 29)|(u64mask << 30)|(u64mask << 31)|(u64mask << 32)|(u64mask << 33)|(u64mask << 34)|(u64mask << 35)|(u64mask << 36)|(u64mask << 37)|(u64mask << 38)|(u64mask << 39)|(u64mask << 40)));
//	#endif
//    RXinterruptenableflag = false;
//}
//
//void flexcandisableinterrupts()
//{
//	#if (defined(FSL_FEATURE_FLEXCAN_HAS_EXTENDED_FLAG_REGISTER)) && (FSL_FEATURE_FLEXCAN_HAS_EXTENDED_FLAG_REGISTER > 0)
//    	uint64_t u64mask = 1;
//    	FLEXCAN_DisableMbInterrupts(FLEXCAN_BASE, ((u64mask << 1)|(u64mask << 2)|(u64mask << 3)|(u64mask << 4)|(u64mask << 5)|(u64mask << 6)|(u64mask << 7)|(u64mask << 8)|(u64mask << 9)|(u64mask << 10)|(u64mask << 11)|(u64mask << 12)|(u64mask << 13)|(u64mask << 14)|(u64mask << 15)|(u64mask << 16)|(u64mask << 17)|(u64mask << 18)|(u64mask << 19)|(u64mask << 20)|(u64mask << 21)|(u64mask << 22)|(u64mask << 23)|(u64mask << 24)|(u64mask << 25)|(u64mask << 26)|(u64mask << 27)|(u64mask << 28)|(u64mask << 29)|(u64mask << 30)|(u64mask << 31)|(u64mask << 32)|(u64mask << 33)|(u64mask << 34)|(u64mask << 35)|(u64mask << 36)|(u64mask << 37)|(u64mask << 38)|(u64mask << 39)|(u64mask << 40)|(u64mask << 41)|(u64mask << 42)|(u64mask << 43)|(u64mask << 44)|(u64mask << 45)|(u64mask << 46)|(u64mask << 47)|(u64mask << 48)|(u64mask << 49)|(u64mask << 50)|(u64mask << 51)|(u64mask << 52)|(u64mask << 53)|(u64mask << 54)|(u64mask << 55)|(u64mask << 56)|(u64mask << 57)|(u64mask << 58)|(u64mask << 59)|(u64mask << 60)));
//	#endif
//    interruptenableflag = false;
//    TXinterruptenableflag = false;
//    RXinterruptenableflag = false;
//}
//
//void flexcanhandleinitialization()
//{
//	FLEXCAN_TransferCreateHandle(FLEXCAN_BASE, &flexcanHandle_plc, flexcan_callback_plc, NULL);
//}

/* Once the frame is received successfully and interrupt is generated "plc_read" function is called.
 * It stores the CAN data received into the parameter variables.
 * */

void plc_read(uint32_t plcmessageid)
{
	PLC_COUNTER_FLAG2++;
	PLC_ID_array[COUNTER] = plcmessageid;
	COUNTER++;
					    			switch(plcmessageid)
					    			{
					    				/*..........................SLACInfo........................*/
					    				case SLACINFO:
					    					slacinfo.SLACLinkStatus = (Frame2Rx.dataByte0 & SLACLinkStatusMask) >> SLACLinkStatusShift;
					    					slacinfo.QcaSlacConfig = (Frame2Rx.dataByte0 & QCASLACConfigMask) >> QCASLACConfigShift;
					    					slacinfo.QcaSwEnum = (Frame2Rx.dataByte0 & QCASWEnumMask) >> QCASWEnumShift;
					    					slacinfo.MeasuredAttenuation = Frame2Rx.dataByte1 * SLACInfo_MeasuredAttenuation_factor;
					    					slacinfo.QcaSwVersionMajor = Frame2Rx.dataByte2;
					    					slacinfo.QcaSwVersionMinor = Frame2Rx.dataByte3;
					    					slacinfo.QcaSwVersionPatch = Frame2Rx.dataByte4;
					    					break;
						    			/*........................EVMacAddress.........................*/
					    				case EVMACADDRESS:
					    					evmacaddress_0.evmacaddress = (uint64_t)Frame2Rx.dataByte0 | (((uint64_t)Frame2Rx.dataByte1) << LSW_MSB_SHIFT) | (((uint64_t)Frame2Rx.dataByte2) << MSW_LSB_SHIFT) | (((uint64_t)Frame2Rx.dataByte3) << MSW_MSB_SHIFT) | (((uint64_t)Frame2Rx.dataByte4) << MSDW_LSW_LSB_SHIFT) | (((uint64_t)Frame2Rx.dataByte5) << MSDW_LSW_MSB_SHIFT);
					    					break;
						    			/*........................EVDCEnergyLimits.........................*/
					    				case EVDCENERGYLIMITS:
					    					evdcenergylimits.EVEnergyCapacity = (uint32_t)((uint32_t)(Frame2Rx.dataByte0 + Frame2Rx.dataByte1*256) * EVDCEnergyLimits_EVEnergyRequest_factor);
					    					evdcenergylimits.EVEnergyRequest = (uint32_t)((uint32_t)(Frame2Rx.dataByte2 + Frame2Rx.dataByte3*256) * EVDCEnergyLimits_EVEnergyCapacity_factor);
					    					break;
					    				/*........................BootConfig.........................*/
					    				case BOOTCONFIG:
					    					bootconfig.BootloaderVersion = Frame2Rx.dataByte0;
					    					break;
					    				/*........................ErrorCodes.........................*/
					    				case ERRORCODES:
					    					errorcodes.Category0 = (Frame2Rx.dataByte0 & CategoryMask) >> CategoryShift;
					    					errorcodes.Severity0 = (Frame2Rx.dataByte0 & SeverityMask) >> SeverityShift;
					    					errorcodes.Interface0 = (Frame2Rx.dataByte0 & InterfaceMask) >> InterfaceShift;
					    					errorcodes.ErrorCode0 = Frame2Rx.dataByte1;
					    					errorcodes.Category1 = (Frame2Rx.dataByte2 & CategoryMask) >> CategoryShift;
					    					errorcodes.Severity1 = (Frame2Rx.dataByte2 & SeverityMask) >> SeverityShift;
					    					errorcodes.Interface1 = (Frame2Rx.dataByte2 & InterfaceMask) >> InterfaceShift;
					    					errorcodes.ErrorCode1 = Frame2Rx.dataByte3;
					    					errorcodes.Category2 = (Frame2Rx.dataByte4 & CategoryMask) >> CategoryShift;
					    					errorcodes.Severity2 = (Frame2Rx.dataByte4 & SeverityMask) >> SeverityShift;
					    					errorcodes.Interface2 = (Frame2Rx.dataByte4 & InterfaceMask) >> InterfaceShift;
					    					errorcodes.ErrorCode2 = Frame2Rx.dataByte5;
					    					errorcodes.Category3 = (Frame2Rx.dataByte6 & CategoryMask) >> CategoryShift;
					    					errorcodes.Severity3 = (Frame2Rx.dataByte6 & SeverityMask) >> SeverityShift;
					    					errorcodes.Interface3 = (Frame2Rx.dataByte6 & InterfaceMask) >> InterfaceShift;
					    					errorcodes.ErrorCode3 = Frame2Rx.dataByte7;
					    					break;
					    				/*........................ChargeInfo.........................*/
					    				case CHARGEINFO:
					    					chargeinfo.ControlPilotDutyCycle = (Frame2Rx.dataByte0 & ControlPilotDutyCycleMask) >> ControlPilotDutyCycleShift;
					    					chargeinfo.StateMachineState = (Frame2Rx.dataByte1 & StateMachineStateMask) >> StateMachineStateShift;
					    					chargeinfo.ProximityPinState = (Frame2Rx.dataByte1 & ProximityPinStateMask) >> ProximityPinStateShift;
					    					chargeinfo.ActualChargeProtocol = (Frame2Rx.dataByte2 & ActualChargeProtocolMask) >> ActualChargeProtocolShift;
					    					chargeinfo.ControlPilotState = (Frame2Rx.dataByte2 & ControlPilotStateMask) >> ControlPilotStateShift;
					    					chargeinfo.AliveCounter = (Frame2Rx.dataByte3 & AliveCounterMask) >> AliveCounterShift;
					    					chargeinfo.TCPStatus = (Frame2Rx.dataByte3 & TCPStatusMask) >> TCPStatusShift;
					    					chargeinfo.DiodePresence = (Frame2Rx.dataByte3 & DiodePresenseMask) >> DiodePresenseShift;
					    					if(0 == handlefaultoperation_1)
					    					{
//					    					if(1 == GPIO_PinRead(GPIO2, 27))
//					    						GPIO_PinWrite(GPIO2, 27, 0);
					    					}
					    					if(chargeinfo.StateMachineState == 1)
					    					{
//					    						delay40Completed = false;
//					    						delay17flag = false;
					    						EV_INITIAL_PRECHARGE_V[0] = 200;
					    						delay22flag = false;
					    						delay45Completed = false;
					    						if((auto_charge_flag && (txn_status == 6 || txn_status == 12)) || plug_n_play)
					    						{
					    						if(evsedcstatus.EVSEProcessingCA == 3)
					    							evsedcstatus.EVSEProcessingCA = 0x01;
					    						if(evsedcstatus.EVSEProcessingCC == 3)
					    							evsedcstatus.EVSEProcessingCC = 0x01;
					    						if(evsedcstatus.EVSEProcessingCPD == 3)
					    							evsedcstatus.EVSEProcessingCPD = 0x01;
					    						}
//					    						if(charginginitiateflag == 0x01)
//					    						{
//					    							gunstatus_display_finished_timeout=10;
//					    							charginginitiateflag = 0x00;
//					    							plcresetongunconnectionflag[0] = false;
//					    							unplug_delay_display[0] = 0;
//					    						}
//					    						if(!charginginitiateflag && plcresetongunconnectionflag[0])
//					    						{
					    							unplug_delay_display[0] = 1;
					    							if(!ENERGY_EFFICIENT_FLAG)
					    							{
					    								if(ACCONTACTORFIRSTTIMEON)
					    									pluggedIN = 1;
					    								else
					    									pluggedIN = 0;
					    							}
					    							else
					    							{
					    								pluggedIN = 1;
					    							}
					    							if(auto_charge_flag)
					    								pluggedIN = pluggedIN && commissioning_var[0];
//					    						}
//				    							if(1 == GPIO_PinRead(GPIO2, 20U))
//				    							{
//				    								GPIO_PinWrite(GPIO2, 20U, 0U);
//				    								display("\n\rF50",5);
//				    							}
				    							if(gun_command != 1)
				    								rfid_auth_flag_onetime_update = 0;
				    							if(evsedcstatus.EVSEStatusCode == 0x01)
				    							{
				    								evdisconnect_reset_flag[0] = 1;
				    								if(gunstatus == 0 && (gun_command == 1 || gun_command == 2/* || (auto_charge_flag && gun_command != 3)*/))
				    									gunstatus = 1;
				    							}
				    							else if(evsedcstatus.EVSEStatusCode != 0x01 || (evsedcstatus.EVSEStatusCode != 0x01 && plug_n_play))
				    							{
//				    								gunstatus = 0;
				    								counter_evdisconnect[0] = 0;
				    								evdisconnect_reset_flag[0] = 0;
				    								if(counter_gunstatus_0[0] >= 5)
				    								{
				    									if(gunstatus != 0)
				    									{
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
//				    										autocharge_macid = 0;
				    										if(!dual_gun_simultaneous_charging_flag[1])
				    										{
				    											autocharge_authorize_mac_flag = 0;
				    											autocharge_macid = 0;
				    										}
				    									}
			    										evsedcstatus.EVSEProcessingCA = 0x03;
			    										evsedcstatus.EVSEProcessingCC = 0x03;
			    										evsedcstatus.EVSEProcessingCPD = 0x03;
				    									}
//				    									if(gunstatus == 5)
				    									if((gunstatus == 1 || gunstatus == 2) && gun_command != 0 && gun_command != 3)
				    									{
				    										gunstatus = 3;
				    										plc1_vehicle_error = 1;
				    									}
				    									else if(gun_command == 0 || gun_command == 3)
				    										gunstatus = 0;
				    									counter_gunstatus_0[0] = 0;

//				    									qrcode_macid_reset(1);

				    								}
				    								else
				    								{
				    									counter_gunstatus_0[0]++;
				    								}
				    							}
				    							if(laststatuscode[0] != evsedcstatus.EVSEStatusCode && evsedcstatus.EVSEStatusCode == 0x01)
				    							{
				    								StartSOC = 0;
				    								EndSOC = 0;
				    								SessionEnergyConsumption = 0;
				    								session_end_reason[0] = 30;
				    								initialEnergy = param[12];
				    								if(gunstatus == 0 && (gun_command == 1 || gun_command == 2/* || (auto_charge_flag && gun_command != 3)*/))
				    									gunstatus = 1;
				    								stop_time[0].year = 0;
				    								stop_time[0].month = 0;
				    								stop_time[0].day = 0;
				    								stop_time[0].hour = 0;
				    								stop_time[0].minute = 0;
				    								stop_time[0].second = 0;
				    								SNVS_HP_RTC_GetDatetime(SNVS_PERIPHERAL, &date_time);
				    								start_time[0].year = date_time.year;
				    								start_time[0].month = date_time.month;
				    								start_time[0].day = date_time.day;
				    								start_time[0].hour = date_time.hour;
				    								start_time[0].minute = date_time.minute;
				    								start_time[0].second = date_time.second;
				    							}
				    							laststatuscode[0] = evsedcstatus.EVSEStatusCode;
					    					}
					    					else if(chargeinfo.StateMachineState > 6 && chargeinfo.StateMachineState<=10)
					    					{
					    						EV_INITIAL_PRECHARGE_V[0] = 200;
					    						overcurrent[0] = 0;
					    						undervoltage[0] = 0;
					    						if(unlock_connector_flag[0] == 1)
					    							gunstatus_display_finished_timeout = PLC_RESET_COUNTER;
					    						if(/*evdisconnect_reset_flag[0] == 0*/ txn_status == 0x08)
					    							gunstatus_display = 6;
					    						if(evsedcstatus.EVSEStatusCode == 1)
					    							evsedcstatus.EVSEStatusCode = 2;
					    						if(1 == GPIO_PinRead(GPIO2, 19U))
					    						{
					    							GPIO_PinWrite(GPIO2, 19U, 0U);
					    							display("\n\rF12",5);
					    						}
				    							if(evsedcstatus.EVSEStatusCode != 0x01 || (evsedcstatus.EVSEStatusCode != 0x01 && plug_n_play))
				    							{
//				    								gunstatus = 0;
				    								counter_evdisconnect[0] = 0;
				    								evdisconnect_reset_flag[0] = 0;
				    								if(counter_gunstatus_0[0] >= 5)
				    								{
				    									if(gunstatus != 0)
				    									{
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
//				    										autocharge_macid = 0;
				    										if(!dual_gun_simultaneous_charging_flag[1])
				    										{
				    											autocharge_authorize_mac_flag = 0;
				    											autocharge_macid = 0;
				    										}
				    									}
							    						evsedcstatus.EVSEProcessingCA = 3;
							    						evsedcstatus.EVSEProcessingCC = 3;
							    						evsedcstatus.EVSEProcessingCPD = 3;
				    									}
//				    									if(gunstatus == 5)
				    									if((gunstatus == 1 || gunstatus == 2) && gun_command != 0 && gun_command != 3)
				    									{
				    										gunstatus = 3;
				    										plc1_vehicle_error = 1;
				    									}
				    									else if(gun_command == 0 || gun_command == 3)
				    										gunstatus = 0;
				    									counter_gunstatus_0[0] = 0;
				    								}
				    								else
				    								{
				    									counter_gunstatus_0[0]++;
				    								}
				    							}
					    					}
					    					else if(chargeinfo.StateMachineState == 0x0c || chargeinfo.StateMachineState == 0x00)
					    					{
					    						EV_INITIAL_PRECHARGE_V[0] = 200;
					    						if(unlock_connector_flag[0] == 1)
					    							gunstatus_display_finished_timeout = PLC_RESET_COUNTER;
					    						if(chargeinfo.StateMachineState == 0x0c/* && (gunstatus_display == 5 || evdisconnect_reset_flag[0] == 0)*/)
					    						{
					    							if(txn_status == 0x08)
					    								gunstatus_display = 6;
						    						if(evsedcstatus.EVSEStatusCode == 1)
						    							evsedcstatus.EVSEStatusCode = 2;
						    						overcurrent[0] = 0;
						    						undervoltage[0] = 0;
					    						}

					    						if(evsedcstatus.EVSEStatusCode != 0x01 || (evsedcstatus.EVSEStatusCode != 0x01 && plug_n_play))
					    						{
					    							//	gunstatus = 0;
					    							counter_evdisconnect[0] = 0;
					    							evdisconnect_reset_flag[0] = 0;
					    							if(counter_gunstatus_0[0] >= 5)
					    							{
					    								if(gunstatus != 0)
					    								{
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
	//				    										autocharge_macid = 0;
					    										if(!dual_gun_simultaneous_charging_flag[1])
					    										{
					    											autocharge_authorize_mac_flag = 0;
					    											autocharge_macid = 0;
					    										}
					    									}
					    									evsedcstatus.EVSEProcessingCA = 3;
					    									evsedcstatus.EVSEProcessingCC = 3;
					    									evsedcstatus.EVSEProcessingCPD = 3;
					    								}
					    								//	if(gunstatus == 5)
					    								if((gunstatus == 1 || gunstatus == 2) && gun_command != 0 && gun_command != 3)
					    								{
					    									gunstatus = 3;
					    									plc1_vehicle_error = 1;
					    								}
					    								else if(gun_command == 0 || gun_command == 3)
					    									gunstatus = 0;
					    								counter_gunstatus_0[0] = 0;
					    							}
					    							else
					    							{
					    								counter_gunstatus_0[0]++;
					    							}
					    						}

					    						if(1 == GPIO_PinRead(GPIO2, 19U) && teraterm_control_enabled == 0)
					    						{
					    							GPIO_PinWrite(GPIO2, 19U, 0U);
					    							display("\n\rF13",5);
					    						}
					    					}
					    					else if(chargeinfo.StateMachineState>=2 && chargeinfo.StateMachineState<=5)
					    					{
					    						if(gunstatus != 3 && unlock_connector_flag[0] == 0)
					    							evdisconnect_reset_flag[0] = 1;

//					    						CONTROL_PERIPHERAL_COMM_ON_VEHICLE_STATE();
					    						setMaxVIP(1);
					    						isolation_precharge_state_handle(1);
//					    						if((moduleType == Maxwell || moduleType == Belectriq) && chargeinfo.StateMachineState>=4)
//					    						{
//					    							if(1 == GPIO_PinRead(GPIO2, 20U))
//					    								GPIO_PinWrite(GPIO2, 20U, 0U);
//					    							if(0 == GPIO_PinRead(GPIO2, 19U))
//					    								GPIO_PinWrite(GPIO2, 19U, 1U);
//					    						}
//					    						else if(moduleType == Tonhe)
//					    						{
					    							if(1 == GPIO_PinRead(GPIO2, 20U))
					    							{
					    								GPIO_PinWrite(GPIO2, 20U, 0U);
					    								display("\n\rF14",5);
					    							}
//					    							if(0 == GPIO_PinRead(GPIO2, 19U) && (gun_command == 1 || gun_command == 2))
//					    								GPIO_PinWrite(GPIO2, 19U, 1U);
//					    						}
					    					}
					    					if(chargeinfo.StateMachineState > 6 && chargeinfo.StateMachineState<10)
					    					{
					    						plc_state[0] = 0;
//					    						counter_evdisconnect[0] = 0;
					    					}
					    					break;
					    				/*........................EVStatusDisplay.........................*/
					    				case EVSTATUSDISPLAY:
					    					evstatusdisplay.EVSoC = Frame2Rx.dataByte0 * evstatusdisplay_EVSoC_factor;
					    					evstatusdisplay.EVChargingComplete = (Frame2Rx.dataByte1 & EVChargingCompleteMask) >> EVChargingCompleteShift;
					    					evstatusdisplay.EVBulkChargingComplete = (Frame2Rx.dataByte1 & EVBulkChargingCompleteMask) >> EVBulkChargingCompleteShift;
					    					evstatusdisplay.EVErrorCode = (Frame2Rx.dataByte1 & EVErrorCodeMask) >> EVErrorCodeShift;
					    					evstatusdisplay.EVCabinConditioning = (Frame2Rx.dataByte2 & EVCabinConditioningMask) >> EVCabinConditioningShift;
					    					evstatusdisplay.EVRESSConditioning = (Frame2Rx.dataByte2 & EVRESSConditioningMask) >> EVRESSConditioningShift;
					    					evstatusdisplay.EVTimeToBulkSoC = (((uint32_t)Frame2Rx.dataByte2 | ((uint32_t)Frame2Rx.dataByte3 << LSW_MSB_SHIFT) | ((uint32_t)Frame2Rx.dataByte4 << MSW_LSB_SHIFT)) & EVTimeToBulkSOCMask) >> EVTimeToBulkSOCShift;
					    					evstatusdisplay.EVReady = (Frame2Rx.dataByte4 & EVReadyMask) >> EVReadyShift;
					    					evstatusdisplay.EVTimeToFullSoC = (((uint32_t)Frame2Rx.dataByte5 | ((uint32_t)Frame2Rx.dataByte6 << LSW_MSB_SHIFT) | ((uint32_t)Frame2Rx.dataByte7 << MSW_LSB_SHIFT)) & EVTimeToFullSOCMask) >> EVTimeToFullSOCShift;
					    					break;
					    				/*........................EVDCChargeTargets.........................*/
					    				case EVDCCHARGETARGETS:
					    					evdcchargetargets.EVTargetCurrent = (Frame2Rx.dataByte0 + Frame2Rx.dataByte1*256) * evdcchargetargets_evtargetcurrent_factor - evdcchargetargets_evtargetcurrent_offset;
					    					evdcchargetargets.EVTargetVoltage = (Frame2Rx.dataByte2 + Frame2Rx.dataByte3*256) * evdcchargetargets_evtargetvoltage_factor;
					    					evdcchargetargets.EVPreChargeVoltage = (Frame2Rx.dataByte4 + Frame2Rx.dataByte5*256) * evdcchargetargets_evprechargevoltage_factor;
					    					break;
					    				/*........................EVDCMaxLimits.........................*/
					    				case EVDCMAXLIMITS:
					    					evdcmaxlimits.EVMaxCurrent = (Frame2Rx.dataByte0 + Frame2Rx.dataByte1*256) * evdcmaxlimits_evmaxcurrent_factor;
					    					evdcmaxlimits.EVMaxPower = (Frame2Rx.dataByte2 + Frame2Rx.dataByte3*256) * evdcmaxlimits_evmaxpower_factor;
					    					evdcmaxlimits.EVMaxVoltage = (Frame2Rx.dataByte4 + Frame2Rx.dataByte5*256) * evdcmaxlimits_evmaxvoltage_factor;
					    					evdcmaxlimits.EVFullSoC = Frame2Rx.dataByte6 * evdcmaxlimits_evfullsoc_factor;
					    					evdcmaxlimits.EVBulkSoC = Frame2Rx.dataByte7 * evdcmaxlimits_evbulksoc_factor;
					    					break;
					    				/*........................SoftwareInfo.........................*/
					    				case SOFTWAREINFO:
					    					softwareinfo.SoftwareVersionMajor = Frame2Rx.dataByte0;
					    					softwareinfo.SoftwareVersionMinor = Frame2Rx.dataByte1;
					    					softwareinfo.SoftwareVersionPatch = Frame2Rx.dataByte2;
					    					softwareinfo.SoftwareVersionConfig = Frame2Rx.dataByte3;
					    					softwareinfo.SoftwareVersionHash = (uint32_t)Frame2Rx.dataByte4 | (((uint32_t)Frame2Rx.dataByte5) << LSW_MSB_SHIFT) | (((uint32_t)Frame2Rx.dataByte6) << MSW_LSB_SHIFT) | (((uint32_t)Frame2Rx.dataByte7) << MSW_MSB_SHIFT);
					    					break;
					    				/*........................SLACInfo_1.........................*/
					    				case SLACINFO_1:
					    					slacinfo_1.SLACLinkStatus_1 = (Frame2Rx.dataByte0 & SLACLinkStatusMask) >> SLACLinkStatusShift;
					    					slacinfo_1.QcaSlacConfig_1 = (Frame2Rx.dataByte0 & QCASLACConfigMask) >> QCASLACConfigShift;
					    					slacinfo_1.QcaSwEnum_1 = (Frame2Rx.dataByte0 & QCASWEnumMask) >> QCASWEnumShift;
					    					slacinfo_1.MeasuredAttenuation_1 = Frame2Rx.dataByte1 * SLACInfo_MeasuredAttenuation_factor;
					    					slacinfo_1.QcaSwVersionMajor_1 = Frame2Rx.dataByte2;
					    					slacinfo_1.QcaSwVersionMinor_1 = Frame2Rx.dataByte3;
					    					slacinfo_1.QcaSwVersionPatch_1 = Frame2Rx.dataByte4;
					    					break;
						    			/*........................EVMacAddress_1.........................*/
					    				case EVMACADDRESS_1:
					    					evmacaddress_1.evmacaddress_1 = (uint64_t)Frame2Rx.dataByte0 | (((uint64_t)Frame2Rx.dataByte1) << LSW_MSB_SHIFT) | (((uint64_t)Frame2Rx.dataByte2) << MSW_LSB_SHIFT) | (((uint64_t)Frame2Rx.dataByte3) << MSW_MSB_SHIFT) | (((uint64_t)Frame2Rx.dataByte4) << MSDW_LSW_LSB_SHIFT) | (((uint64_t)Frame2Rx.dataByte5) << MSDW_LSW_MSB_SHIFT);
					    					break;
					    				/*........................EVDCEnergyLimits_1.........................*/
					    				case EVDCENERGYLIMITS_1:
					    					evdcenergylimits_1.EVEnergyCapacity_1 = (uint32_t)((uint32_t)(Frame2Rx.dataByte0 + Frame2Rx.dataByte1*256) * EVDCEnergyLimits_EVEnergyRequest_factor);
					    					evdcenergylimits_1.EVEnergyRequest_1 = (uint32_t)((uint32_t)(Frame2Rx.dataByte2 + Frame2Rx.dataByte3*256) * EVDCEnergyLimits_EVEnergyCapacity_factor);
					    					break;
					    				/*........................BootConfig_1.........................*/
					    				case BOOTCONFIG_1:
					    					bootconfig_1.BootloaderVersion_1 = Frame2Rx.dataByte0;
					    					break;
					    				/*........................ErrorCodes_1.........................*/
					    				case ERRORCODES_1:
					    					errorcodes_1.Category0_1 = (Frame2Rx.dataByte0 & CategoryMask) >> CategoryShift;
					    					errorcodes_1.Severity0_1 = (Frame2Rx.dataByte0 & SeverityMask) >> SeverityShift;
					    					errorcodes_1.Interface0_1 = (Frame2Rx.dataByte0 & InterfaceMask) >> InterfaceShift;
					    					errorcodes_1.ErrorCode0_1 = Frame2Rx.dataByte1;
					    					errorcodes_1.Category1_1 = (Frame2Rx.dataByte2 & CategoryMask) >> CategoryShift;
					    					errorcodes_1.Severity1_1 = (Frame2Rx.dataByte2 & SeverityMask) >> SeverityShift;
					    					errorcodes_1.Interface1_1 = (Frame2Rx.dataByte2 & InterfaceMask) >> InterfaceShift;
					    					errorcodes_1.ErrorCode1_1 = Frame2Rx.dataByte3;
					    					errorcodes_1.Category2_1 = (Frame2Rx.dataByte4 & CategoryMask) >> CategoryShift;
					    					errorcodes_1.Severity2_1 = (Frame2Rx.dataByte4 & SeverityMask) >> SeverityShift;
					    					errorcodes_1.Interface2_1 = (Frame2Rx.dataByte4 & InterfaceMask) >> InterfaceShift;
					    					errorcodes_1.ErrorCode2_1 = Frame2Rx.dataByte5;
					    					errorcodes_1.Category3_1 = (Frame2Rx.dataByte6 & CategoryMask) >> CategoryShift;
					    					errorcodes_1.Severity3_1 = (Frame2Rx.dataByte6 & SeverityMask) >> SeverityShift;
					    					errorcodes_1.Interface3_1 = (Frame2Rx.dataByte6 & InterfaceMask) >> InterfaceShift;
					    					errorcodes_1.ErrorCode3_1 = Frame2Rx.dataByte7;
					    					break;
					    				/*........................ChargeInfo_1.........................*/
					    				case CHARGEINFO_1:
					    					chargeinfo_1.ControlPilotDutyCycle_1 = (Frame2Rx.dataByte0 & ControlPilotDutyCycleMask) >> ControlPilotDutyCycleShift;
					    					chargeinfo_1.StateMachineState_1 = (Frame2Rx.dataByte1 & StateMachineStateMask) >> StateMachineStateShift;
					    					chargeinfo_1.ProximityPinState_1 = (Frame2Rx.dataByte1 & ProximityPinStateMask) >> ProximityPinStateShift;
					    					chargeinfo_1.ActualChargeProtocol_1 = (Frame2Rx.dataByte2 & ActualChargeProtocolMask) >> ActualChargeProtocolShift;
					    					chargeinfo_1.ControlPilotState_1 = (Frame2Rx.dataByte2 & ControlPilotStateMask) >> ControlPilotStateShift;
					    					chargeinfo_1.AliveCounter_1 = (Frame2Rx.dataByte3 & AliveCounterMask) >> AliveCounterShift;
					    					chargeinfo_1.TCPStatus_1 = (Frame2Rx.dataByte3 & TCPStatusMask) >> TCPStatusShift;
					    					chargeinfo_1.DiodePresence_1 = (Frame2Rx.dataByte3 & DiodePresenseMask) >> DiodePresenseShift;
					    					if(0 == handlefaultoperation_2)
					    					{
//					    					if(1 == GPIO_PinRead(GPIO2, 28))
//					    						GPIO_PinWrite(GPIO2, 28, 0);
					    					}
					    					if(chargeinfo_1.StateMachineState_1 == 0x01)
					    					{
//					    						delay41Completed = false;
//					    						delay18flag = false;
					    						delay23flag = false;
					    						delay46Completed = false;
					    						EV_INITIAL_PRECHARGE_V[1] = 200;
					    						if((auto_charge_flag && (txn_status2 == 6 || txn_status2 == 12)) || plug_n_play2)
					    						{
					    						if(evsedcstatus_1.EVSEProcessingCA_1 == 3)
					    							evsedcstatus_1.EVSEProcessingCA_1 = 0x01;
					    						if(evsedcstatus_1.EVSEProcessingCC_1 == 3)
					    							evsedcstatus_1.EVSEProcessingCC_1 = 0x01;
					    						if(evsedcstatus_1.EVSEProcessingCPD_1 == 3)
					    							evsedcstatus_1.EVSEProcessingCPD_1 = 0x01;
					    						}
//					    						if(charginginitiateflag2 == 0x01)
//					    						{
//					    							gunstatus2_display_finished_timeout=10;
//					    							charginginitiateflag2 = 0x00;
//					    							plcresetongunconnectionflag[1] = false;
//					    							unplug_delay_display[1] = 0;
//					    						}
//					    						if(!charginginitiateflag2 && plcresetongunconnectionflag[1])
//					    						{
					    							unplug_delay_display[1] = 1;
					    							if(!ENERGY_EFFICIENT_FLAG)
					    							{
					    								if(ACCONTACTORFIRSTTIMEON)
					    									pluggedIN2 = 1;
					    								else
					    									pluggedIN2 = 0;
					    							}
					    							else
					    							{
					    								pluggedIN2 = 1;
					    							}
					    							if(auto_charge_flag)
					    								pluggedIN2 = pluggedIN2 && commissioning_var[1];
//					    						}
//				    							if(1 == GPIO_PinRead(GPIO2, 20U))
//				    							{
//				    								GPIO_PinWrite(GPIO2, 20U, 0U);
//				    								display("\n\rF51",5);
//				    							}
				    							if(gun_command2 != 1)
				    								rfid_auth_flag_onetime_update2 = 0;
				    							if(evsedcstatus_1.EVSEStatusCode_1 == 0x01)
				    							{
				    								evdisconnect_reset_flag[1] = 1;
				    								if(gunstatus2 == 0 && (gun_command2 == 1 || gun_command2 == 2/* || (auto_charge_flag && gun_command2 != 3)*/))
				    									gunstatus2 = 1;
				    							}
				    							else if(evsedcstatus_1.EVSEStatusCode_1 != 0x01 || (evsedcstatus_1.EVSEStatusCode_1 != 0x01 && plug_n_play2))
				    							{
//				    								gunstatus2 = 0;
				    								counter_evdisconnect[1] = 0;
				    								evdisconnect_reset_flag[1] = 0;
					    							if(counter_gunstatus_0[1] >= 5)
					    							{
//					    								gunstatus2 = 0;
					    								if(gunstatus2 != 0)
					    								{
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
				    									}
			    										evsedcstatus_1.EVSEProcessingCA_1 = 0x03;
			    										evsedcstatus_1.EVSEProcessingCC_1 = 0x03;
			    										evsedcstatus_1.EVSEProcessingCPD_1 = 0x03;
					    								}
//					    								if(gunstatus2 == 5)
					    								if((gunstatus2 == 1 || gunstatus2 == 2) && gun_command2 != 0 && gun_command2 != 3)
					    								{
					    									gunstatus2 = 3;
					    									plc2_vehicle_error = 1;
					    								}
					    								else if(gun_command2 == 0 || gun_command2 == 3)
					    									gunstatus2 = 0;
					    								counter_gunstatus_0[1] = 0;

//					    								qrcode_macid_reset(2);

					    							}
					    							else
					    							{
					    								counter_gunstatus_0[1]++;
					    							}
				    							}
				    							if(laststatuscode[1] != evsedcstatus_1.EVSEStatusCode_1 && evsedcstatus_1.EVSEStatusCode_1 == 0x01)
				    							{
				    								StartSOC2 = 0;
				    								EndSOC2 = 0;
				    								SessionEnergyConsumption2 = 0;
				    								session_end_reason[1] = 30;
				    								initialEnergy2 = param[15];
				    								if(gunstatus2 == 0 && (gun_command2 == 1 || gun_command2 == 2/* || (auto_charge_flag && gun_command2 != 3)*/))
				    									gunstatus2 = 1;
				    								stop_time[1].year = 0;
				    								stop_time[1].month = 0;
				    								stop_time[1].day = 0;
				    								stop_time[1].hour = 0;
				    								stop_time[1].minute = 0;
				    								stop_time[1].second = 0;
				    								SNVS_HP_RTC_GetDatetime(SNVS_PERIPHERAL, &date_time);
				    								start_time[1].year = date_time.year;
				    								start_time[1].month = date_time.month;
				    								start_time[1].day = date_time.day;
				    								start_time[1].hour = date_time.hour;
				    								start_time[1].minute = date_time.minute;
				    								start_time[1].second = date_time.second;
				    							}
				    							laststatuscode[1] = evsedcstatus_1.EVSEStatusCode_1;
					    					}
					    					else if(chargeinfo_1.StateMachineState_1 > 6 && chargeinfo_1.StateMachineState_1<=10)
					    					{
					    						EV_INITIAL_PRECHARGE_V[1] = 200;
					    						overcurrent[1] = 0;
					    						undervoltage[1] = 0;
					    						if(unlock_connector_flag[1] == 1)
					    							gunstatus2_display_finished_timeout = PLC_RESET_COUNTER;
					    						if(/*evdisconnect_reset_flag[1] == 0*/txn_status2 == 0x08)
					    							gunstatus2_display = 6;
					    						if(evsedcstatus_1.EVSEStatusCode_1 == 1)
					    							evsedcstatus_1.EVSEStatusCode_1 = 2;
					    						if(1 == GPIO_PinRead(GPIO2, 21U))
					    							GPIO_PinWrite(GPIO2, 21U, 0U);
				    							if(evsedcstatus_1.EVSEStatusCode_1 != 0x01 || (evsedcstatus_1.EVSEStatusCode_1 != 0x01 && plug_n_play2))
				    							{
//				    								gunstatus2 = 0;
				    								counter_evdisconnect[1] = 0;
				    								evdisconnect_reset_flag[1] = 0;
					    							if(counter_gunstatus_0[1] >= 5)
					    							{
//					    								gunstatus2 = 0;
					    								if(gunstatus2 != 0)
					    								{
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
				    									}
			    										evsedcstatus_1.EVSEProcessingCA_1 = 0x03;
			    										evsedcstatus_1.EVSEProcessingCC_1 = 0x03;
			    										evsedcstatus_1.EVSEProcessingCPD_1 = 0x03;
					    								}
//					    								if(gunstatus2 == 5)
					    								if((gunstatus2 == 1 || gunstatus2 == 2) && gun_command2 != 0 && gun_command2 != 3)
					    								{
					    									gunstatus2 = 3;
					    									plc2_vehicle_error = 1;
					    								}
					    								else if(gun_command2 == 0 || gun_command2 == 3)
					    									gunstatus2 = 0;
					    								counter_gunstatus_0[1] = 0;

//					    								qrcode_macid_reset(2);

					    							}
					    							else
					    							{
					    								counter_gunstatus_0[1]++;
					    							}
				    							}
					    					}
					    					else if(chargeinfo_1.StateMachineState_1 == 0x0c || chargeinfo_1.StateMachineState_1 == 0x00)
					    					{
					    						EV_INITIAL_PRECHARGE_V[1] = 200;
					    						if(unlock_connector_flag[1] == 1)
					    							gunstatus2_display_finished_timeout = PLC_RESET_COUNTER;
					    						if(chargeinfo_1.StateMachineState_1 == 0x0c/* && (gunstatus2_display == 5 || evdisconnect_reset_flag[1] == 0)*/)
					    						{
					    							if(txn_status2 == 0x08)
					    								gunstatus2_display = 6;
						    						if(evsedcstatus_1.EVSEStatusCode_1 == 1)
						    							evsedcstatus_1.EVSEStatusCode_1 = 2;
						    						overcurrent[1] = 0;
						    						undervoltage[1] = 0;
					    						}
				    							if(evsedcstatus_1.EVSEStatusCode_1 != 0x01 || (evsedcstatus_1.EVSEStatusCode_1 != 0x01 && plug_n_play2))
				    							{
//				    								gunstatus2 = 0;
				    								counter_evdisconnect[1] = 0;
				    								evdisconnect_reset_flag[1] = 0;
					    							if(counter_gunstatus_0[1] >= 5)
					    							{
//					    								gunstatus2 = 0;
					    								if(gunstatus2 != 0)
					    								{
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
				    									}
			    										evsedcstatus_1.EVSEProcessingCA_1 = 0x03;
			    										evsedcstatus_1.EVSEProcessingCC_1 = 0x03;
			    										evsedcstatus_1.EVSEProcessingCPD_1 = 0x03;
					    								}
//					    								if(gunstatus2 == 5)
					    								if((gunstatus2 == 1 || gunstatus2 == 2) && gun_command2 != 0 && gun_command2 != 3)
					    								{
					    									gunstatus2 = 3;
					    									plc2_vehicle_error = 1;
					    								}
					    								else if(gun_command2 == 0 || gun_command2 == 3)
					    									gunstatus2 = 0;
					    								counter_gunstatus_0[1] = 0;

//					    								qrcode_macid_reset(2);

					    							}
					    							else
					    							{
					    								counter_gunstatus_0[1]++;
					    							}
				    							}
					    						if(1 == GPIO_PinRead(GPIO2, 21U) && teraterm_control_enabled == 0)
					    							GPIO_PinWrite(GPIO2, 21U, 0U);
					    					}
					    					else if(chargeinfo_1.StateMachineState_1>=2 && chargeinfo_1.StateMachineState_1<=5)
					    					{
					    						if(gunstatus2 != 3 && unlock_connector_flag[1] == 0)
					    							evdisconnect_reset_flag[1] = 1;
//					    						CONTROL_PERIPHERAL_COMM_ON_VEHICLE_STATE();
					    						setMaxVIP(2);
					    						isolation_precharge_state_handle(2);
//					    						if((moduleType == Maxwell || moduleType == Belectriq) && chargeinfo_1.StateMachineState_1>=4)
//					    						{
//					    							if(1 == GPIO_PinRead(GPIO2, 20U))
//					    								GPIO_PinWrite(GPIO2, 20U, 0U);
//					    							if(0 == GPIO_PinRead(GPIO2, 21U))
//					    								GPIO_PinWrite(GPIO2, 21U, 1U);
//					    						}
//					    						else if(moduleType == Tonhe)
//					    						{
					    							if(1 == GPIO_PinRead(GPIO2, 20U))
					    							{
					    								GPIO_PinWrite(GPIO2, 20U, 0U);
					    								display("\n\rF15",5);
					    							}
//					    							if(0 == GPIO_PinRead(GPIO2, 21U) && (gun_command2 == 1 || gun_command2 == 2))
//					    								GPIO_PinWrite(GPIO2, 21U, 1U);
//					    						}
					    					}
					    					if(chargeinfo_1.StateMachineState_1 > 6 && chargeinfo_1.StateMachineState_1<10)
					    						plc_state[1] = 0;
					    					break;
					    				/*........................EVStatusDisplay_1.........................*/
					    				case EVSTATUSDISPLAY_1:
					    					evstatusdisplay_1.EVSoC_1 = Frame2Rx.dataByte0 * evstatusdisplay_EVSoC_factor;
					    					evstatusdisplay_1.EVChargingComplete_1 = (Frame2Rx.dataByte1 & EVChargingCompleteMask) >> EVChargingCompleteShift;
					    					evstatusdisplay_1.EVBulkChargingComplete_1 = (Frame2Rx.dataByte1 & EVBulkChargingCompleteMask) >> EVBulkChargingCompleteShift;
					    					evstatusdisplay_1.EVErrorCode_1 = (Frame2Rx.dataByte1 & EVErrorCodeMask) >> EVErrorCodeShift;
					    					evstatusdisplay_1.EVCabinConditioning_1 = (Frame2Rx.dataByte2 & EVCabinConditioningMask) >> EVCabinConditioningShift;
					    					evstatusdisplay_1.EVRESSConditioning_1 = (Frame2Rx.dataByte2 & EVRESSConditioningMask) >> EVRESSConditioningShift;
					    					evstatusdisplay_1.EVTimeToBulkSoC_1 = (((uint32_t)Frame2Rx.dataByte2 | ((uint32_t)Frame2Rx.dataByte3 << LSW_MSB_SHIFT) | ((uint32_t)Frame2Rx.dataByte4 << MSW_LSB_SHIFT)) & EVTimeToBulkSOCMask) >> EVTimeToBulkSOCShift;
					    					evstatusdisplay_1.EVReady_1 = (Frame2Rx.dataByte4 & EVReadyMask) >> EVReadyShift;
					    					evstatusdisplay_1.EVTimeToFullSoC_1 = (((uint32_t)Frame2Rx.dataByte5 | ((uint32_t)Frame2Rx.dataByte6 << LSW_MSB_SHIFT) | ((uint32_t)Frame2Rx.dataByte7 << MSW_LSB_SHIFT)) & EVTimeToFullSOCMask) >> EVTimeToFullSOCShift;
					    					break;
					    				/*........................EVDCChargeTargets_1.........................*/
					    				case EVDCCHARGETARGETS_1:
					    					evdcchargetargets_1.EVTargetCurrent_1 = (Frame2Rx.dataByte0 + Frame2Rx.dataByte1*256) * evdcchargetargets_evtargetcurrent_factor - evdcchargetargets_evtargetcurrent_offset;
					    					evdcchargetargets_1.EVTargetVoltage_1 = (Frame2Rx.dataByte2 + Frame2Rx.dataByte3*256) * evdcchargetargets_evtargetvoltage_factor;
					    					evdcchargetargets_1.EVPreChargeVoltage_1 = (Frame2Rx.dataByte4 + Frame2Rx.dataByte5*256) * evdcchargetargets_evprechargevoltage_factor;
					    					break;
					    				/*........................EVDCMaxLimits_1.........................*/
					    				case EVDCMAXLIMITS_1:
					    					evdcmaxlimits_1.EVMaxCurrent_1 = (Frame2Rx.dataByte0 + Frame2Rx.dataByte1*256) * evdcmaxlimits_evmaxcurrent_factor;
					    					evdcmaxlimits_1.EVMaxPower_1 = (Frame2Rx.dataByte2 + Frame2Rx.dataByte3*256) * evdcmaxlimits_evmaxpower_factor;
					    					evdcmaxlimits_1.EVMaxVoltage_1 = (Frame2Rx.dataByte4 + Frame2Rx.dataByte5*256) * evdcmaxlimits_evmaxvoltage_factor;
					    					evdcmaxlimits_1.EVFullSoC_1 = Frame2Rx.dataByte6 * evdcmaxlimits_evfullsoc_factor;
					    					evdcmaxlimits_1.EVBulkSoC_1 = Frame2Rx.dataByte7 * evdcmaxlimits_evbulksoc_factor;
					    					break;
					    				/*........................SoftwareInfo_1.........................*/
					    				case SOFTWAREINFO_1:
					    					softwareinfo_1.SoftwareVersionMajor_1 = Frame2Rx.dataByte0;
					    					softwareinfo_1.SoftwareVersionMinor_1 = Frame2Rx.dataByte1;
					    					softwareinfo_1.SoftwareVersionPatch_1 = Frame2Rx.dataByte2;
					    					softwareinfo_1.SoftwareVersionConfig_1 = Frame2Rx.dataByte3;
					    					softwareinfo_1.SoftwareVersionHash_1 = (uint32_t)Frame2Rx.dataByte4 | (((uint32_t)Frame2Rx.dataByte5) << LSW_MSB_SHIFT) | (((uint32_t)Frame2Rx.dataByte6) << MSW_LSB_SHIFT) | (((uint32_t)Frame2Rx.dataByte7) << MSW_MSB_SHIFT);
					    					break;
						    			/*..........................SLACInfo_2........................*/
					    				case SLACINFO_2:
					    					slacinfo_2.SLACLinkStatus_2 = (Frame2Rx.dataByte0 & SLACLinkStatusMask) >> SLACLinkStatusShift;
					    					slacinfo_2.QcaSlacConfig_2 = (Frame2Rx.dataByte0 & QCASLACConfigMask) >> QCASLACConfigShift;
					    					slacinfo_2.QcaSwEnum_2 = (Frame2Rx.dataByte0 & QCASWEnumMask) >> QCASWEnumShift;
					    					slacinfo_2.MeasuredAttenuation_2 = Frame2Rx.dataByte1 * SLACInfo_MeasuredAttenuation_factor;
					    					slacinfo_2.QcaSwVersionMajor_2 = Frame2Rx.dataByte2;
					    					slacinfo_2.QcaSwVersionMinor_2 = Frame2Rx.dataByte3;
					    					slacinfo_2.QcaSwVersionPatch_2 = Frame2Rx.dataByte4;
						    				break;
							    		/*........................EVMacAddress_2.........................*/
					    				case EVMACADDRESS_2:
					    					evmacaddress_2.evmacaddress_2 = (uint64_t)Frame2Rx.dataByte0 | (((uint64_t)Frame2Rx.dataByte1) << LSW_MSB_SHIFT) | (((uint64_t)Frame2Rx.dataByte2) << MSW_LSB_SHIFT) | (((uint64_t)Frame2Rx.dataByte3) << MSW_MSB_SHIFT) | (((uint64_t)Frame2Rx.dataByte4) << MSDW_LSW_LSB_SHIFT) | (((uint64_t)Frame2Rx.dataByte5) << MSDW_LSW_MSB_SHIFT);
						    				break;
						    			/*........................EVDCEnergyLimits_2.........................*/
						    			case EVDCENERGYLIMITS_2:
					    					evdcenergylimits_2.EVEnergyCapacity_2 = (uint32_t)((uint32_t)(Frame2Rx.dataByte0 + Frame2Rx.dataByte1*256) * EVDCEnergyLimits_EVEnergyRequest_factor);
					    					evdcenergylimits_2.EVEnergyRequest_2 = (uint32_t)((uint32_t)(Frame2Rx.dataByte2 + Frame2Rx.dataByte3*256) * EVDCEnergyLimits_EVEnergyCapacity_factor);
						    				break;
						    			/*........................BootConfig_2.........................*/
						    			case BOOTCONFIG_2:
						    				bootconfig_2.BootloaderVersion_2 = Frame2Rx.dataByte0;
						    				break;
						    			/*........................ErrorCodes_2.........................*/
						    			case ERRORCODES_2:
					    					errorcodes_2.Category0_2 = (Frame2Rx.dataByte0 & CategoryMask) >> CategoryShift;
					    					errorcodes_2.Severity0_2 = (Frame2Rx.dataByte0 & SeverityMask) >> SeverityShift;
					    					errorcodes_2.Interface0_2 = (Frame2Rx.dataByte0 & InterfaceMask) >> InterfaceShift;
					    					errorcodes_2.ErrorCode0_2 = Frame2Rx.dataByte1;
					    					errorcodes_2.Category1_2 = (Frame2Rx.dataByte2 & CategoryMask) >> CategoryShift;
					    					errorcodes_2.Severity1_2 = (Frame2Rx.dataByte2 & SeverityMask) >> SeverityShift;
					    					errorcodes_2.Interface1_2 = (Frame2Rx.dataByte2 & InterfaceMask) >> InterfaceShift;
					    					errorcodes_2.ErrorCode1_2 = Frame2Rx.dataByte3;
					    					errorcodes_2.Category2_2 = (Frame2Rx.dataByte4 & CategoryMask) >> CategoryShift;
					    					errorcodes_2.Severity2_2 = (Frame2Rx.dataByte4 & SeverityMask) >> SeverityShift;
					    					errorcodes_2.Interface2_2 = (Frame2Rx.dataByte4 & InterfaceMask) >> InterfaceShift;
					    					errorcodes_2.ErrorCode2_2 = Frame2Rx.dataByte5;
					    					errorcodes_2.Category3_2 = (Frame2Rx.dataByte6 & CategoryMask) >> CategoryShift;
					    					errorcodes_2.Severity3_2 = (Frame2Rx.dataByte6 & SeverityMask) >> SeverityShift;
					    					errorcodes_2.Interface3_2 = (Frame2Rx.dataByte6 & InterfaceMask) >> InterfaceShift;
					    					errorcodes_2.ErrorCode3_2 = Frame2Rx.dataByte7;
						    				break;
						    			/*........................ChargeInfo_2.........................*/
						    			case CHARGEINFO_2:
					    					chargeinfo_2.ControlPilotDutyCycle_2 = (Frame2Rx.dataByte0 & ControlPilotDutyCycleMask) >> ControlPilotDutyCycleShift;
					    					chargeinfo_2.StateMachineState_2 = (Frame2Rx.dataByte1 & StateMachineStateMask) >> StateMachineStateShift;
					    					chargeinfo_2.ProximityPinState_2 = (Frame2Rx.dataByte1 & ProximityPinStateMask) >> ProximityPinStateShift;
					    					chargeinfo_2.ActualChargeProtocol_2 = (Frame2Rx.dataByte2 & ActualChargeProtocolMask) >> ActualChargeProtocolShift;
					    					chargeinfo_2.ControlPilotState_2 = (Frame2Rx.dataByte2 & ControlPilotStateMask) >> ControlPilotStateShift;
					    					chargeinfo_2.AliveCounter_2 = (Frame2Rx.dataByte3 & AliveCounterMask) >> AliveCounterShift;
					    					chargeinfo_2.TCPStatus_2 = (Frame2Rx.dataByte3 & TCPStatusMask) >> TCPStatusShift;
					    					chargeinfo_2.DiodePresence_2 = (Frame2Rx.dataByte3 & DiodePresenseMask) >> DiodePresenseShift;
						    				break;
						    			/*........................EVStatusDisplay_2.........................*/
						    			case EVSTATUSDISPLAY_2:
					    					evstatusdisplay_2.EVSoC_2 = Frame2Rx.dataByte0 * evstatusdisplay_EVSoC_factor;
					    					evstatusdisplay_2.EVChargingComplete_2 = (Frame2Rx.dataByte1 & EVChargingCompleteMask) >> EVChargingCompleteShift;
					    					evstatusdisplay_2.EVBulkChargingComplete_2 = (Frame2Rx.dataByte1 & EVBulkChargingCompleteMask) >> EVBulkChargingCompleteShift;
					    					evstatusdisplay_2.EVErrorCode_2 = (Frame2Rx.dataByte1 & EVErrorCodeMask) >> EVErrorCodeShift;
					    					evstatusdisplay_2.EVCabinConditioning_2 = (Frame2Rx.dataByte2 & EVCabinConditioningMask) >> EVCabinConditioningShift;
					    					evstatusdisplay_2.EVRESSConditioning_2 = (Frame2Rx.dataByte2 & EVRESSConditioningMask) >> EVRESSConditioningShift;
					    					evstatusdisplay_2.EVTimeToBulkSoC_2 = (((uint32_t)Frame2Rx.dataByte2 | ((uint32_t)Frame2Rx.dataByte3 << LSW_MSB_SHIFT) | ((uint32_t)Frame2Rx.dataByte4 << MSW_LSB_SHIFT)) & EVTimeToBulkSOCMask) >> EVTimeToBulkSOCShift;
					    					evstatusdisplay_2.EVReady_2 = (Frame2Rx.dataByte4 & EVReadyMask) >> EVReadyShift;
					    					evstatusdisplay_2.EVTimeToFullSoC_2 = (((uint32_t)Frame2Rx.dataByte5 | ((uint32_t)Frame2Rx.dataByte6 << LSW_MSB_SHIFT) | ((uint32_t)Frame2Rx.dataByte7 << MSW_LSB_SHIFT)) & EVTimeToFullSOCMask) >> EVTimeToFullSOCShift;
						    				break;
						    			/*........................EVDCChargeTargets_2.........................*/
						    			case EVDCCHARGETARGETS_2:
					    					evdcchargetargets_2.EVTargetCurrent_2 = (Frame2Rx.dataByte0 + Frame2Rx.dataByte1*256) * evdcchargetargets_evtargetcurrent_factor - evdcchargetargets_evtargetcurrent_offset;
					    					evdcchargetargets_2.EVTargetVoltage_2 = (Frame2Rx.dataByte2 + Frame2Rx.dataByte3*256) * evdcchargetargets_evtargetvoltage_factor;
					    					evdcchargetargets_2.EVPreChargeVoltage_2 = (Frame2Rx.dataByte4 + Frame2Rx.dataByte5*256) * evdcchargetargets_evprechargevoltage_factor;
						    				break;
						    			/*........................EVDCMaxLimits_2.........................*/
						    			case EVDCMAXLIMITS_2:
					    					evdcmaxlimits_2.EVMaxCurrent_2 = (Frame2Rx.dataByte0 + Frame2Rx.dataByte1*256) * evdcmaxlimits_evmaxcurrent_factor;
					    					evdcmaxlimits_2.EVMaxPower_2 = (Frame2Rx.dataByte2 + Frame2Rx.dataByte3*256) * evdcmaxlimits_evmaxpower_factor;
					    					evdcmaxlimits_2.EVMaxVoltage_2 = (Frame2Rx.dataByte4 + Frame2Rx.dataByte5*256) * evdcmaxlimits_evmaxvoltage_factor;
					    					evdcmaxlimits_2.EVFullSoC_2 = Frame2Rx.dataByte6 * evdcmaxlimits_evfullsoc_factor;
					    					evdcmaxlimits_2.EVBulkSoC_2 = Frame2Rx.dataByte7 * evdcmaxlimits_evbulksoc_factor;
						    				break;
						    			/*........................SoftwareInfo_2.........................*/
						    			case SOFTWAREINFO_2:
						    				softwareinfo_2.SoftwareVersionMajor_2 = Frame2Rx.dataByte0;
						    				softwareinfo_2.SoftwareVersionMinor_2 = Frame2Rx.dataByte1;
						    				softwareinfo_2.SoftwareVersionPatch_2 = Frame2Rx.dataByte2;
						    				softwareinfo_2.SoftwareVersionConfig_2 = Frame2Rx.dataByte3;
						    				softwareinfo_2.SoftwareVersionHash_2 = (uint32_t)Frame2Rx.dataByte4 | (((uint32_t)Frame2Rx.dataByte5) << LSW_MSB_SHIFT) | (((uint32_t)Frame2Rx.dataByte6) << MSW_LSB_SHIFT) | (((uint32_t)Frame2Rx.dataByte7) << MSW_MSB_SHIFT);
						    				break;
						    			/*........................SLACInfo_3.........................*/
						    			case SLACINFO_3:
					    					slacinfo_3.SLACLinkStatus_3 = (Frame2Rx.dataByte0 & SLACLinkStatusMask) >> SLACLinkStatusShift;
					    					slacinfo_3.QcaSlacConfig_3 = (Frame2Rx.dataByte0 & QCASLACConfigMask) >> QCASLACConfigShift;
					    					slacinfo_3.QcaSwEnum_3 = (Frame2Rx.dataByte0 & QCASWEnumMask) >> QCASWEnumShift;
					    					slacinfo_3.MeasuredAttenuation_3 = Frame2Rx.dataByte1 * SLACInfo_MeasuredAttenuation_factor;
					    					slacinfo_3.QcaSwVersionMajor_3 = Frame2Rx.dataByte2;
					    					slacinfo_3.QcaSwVersionMinor_3 = Frame2Rx.dataByte3;
					    					slacinfo_3.QcaSwVersionPatch_3 = Frame2Rx.dataByte4;
						    				break;
							    		/*........................EVMacAddress_3.........................*/
						    			case EVMACADDRESS_3:
					    					evmacaddress_3.evmacaddress_3 = (uint64_t)Frame2Rx.dataByte0 | (((uint64_t)Frame2Rx.dataByte1) << LSW_MSB_SHIFT) | (((uint64_t)Frame2Rx.dataByte2) << MSW_LSB_SHIFT) | (((uint64_t)Frame2Rx.dataByte3) << MSW_MSB_SHIFT) | (((uint64_t)Frame2Rx.dataByte4) << MSDW_LSW_LSB_SHIFT) | (((uint64_t)Frame2Rx.dataByte5) << MSDW_LSW_MSB_SHIFT);
						    				break;
						    			/*........................EVDCEnergyLimits_3.........................*/
						    			case EVDCENERGYLIMITS_3:
					    					evdcenergylimits_3.EVEnergyCapacity_3 = (uint32_t)((uint32_t)(Frame2Rx.dataByte0 + Frame2Rx.dataByte1*256) * EVDCEnergyLimits_EVEnergyRequest_factor);
					    					evdcenergylimits_3.EVEnergyRequest_3 = (uint32_t)((uint32_t)(Frame2Rx.dataByte2 + Frame2Rx.dataByte3*256) * EVDCEnergyLimits_EVEnergyCapacity_factor);
						    				break;
						    			/*........................BootConfig_3.........................*/
						    			case BOOTCONFIG_3:
						    				bootconfig_3.BootloaderVersion_3 = Frame2Rx.dataByte0;
						    				break;
						    			/*........................ErrorCodes_3.........................*/
						    			case ERRORCODES_3:
					    					errorcodes_3.Category0_3 = (Frame2Rx.dataByte0 & CategoryMask) >> CategoryShift;
					    					errorcodes_3.Severity0_3 = (Frame2Rx.dataByte0 & SeverityMask) >> SeverityShift;
					    					errorcodes_3.Interface0_3 = (Frame2Rx.dataByte0 & InterfaceMask) >> InterfaceShift;
					    					errorcodes_3.ErrorCode0_3 = Frame2Rx.dataByte1;
					    					errorcodes_3.Category1_3 = (Frame2Rx.dataByte2 & CategoryMask) >> CategoryShift;
					    					errorcodes_3.Severity1_3 = (Frame2Rx.dataByte2 & SeverityMask) >> SeverityShift;
					    					errorcodes_3.Interface1_3 = (Frame2Rx.dataByte2 & InterfaceMask) >> InterfaceShift;
					    					errorcodes_3.ErrorCode1_3 = Frame2Rx.dataByte3;
					    					errorcodes_3.Category2_3 = (Frame2Rx.dataByte4 & CategoryMask) >> CategoryShift;
					    					errorcodes_3.Severity2_3 = (Frame2Rx.dataByte4 & SeverityMask) >> SeverityShift;
					    					errorcodes_3.Interface2_3 = (Frame2Rx.dataByte4 & InterfaceMask) >> InterfaceShift;
					    					errorcodes_3.ErrorCode2_3 = Frame2Rx.dataByte5;
					    					errorcodes_3.Category3_3 = (Frame2Rx.dataByte6 & CategoryMask) >> CategoryShift;
					    					errorcodes_3.Severity3_3 = (Frame2Rx.dataByte6 & SeverityMask) >> SeverityShift;
					    					errorcodes_3.Interface3_3 = (Frame2Rx.dataByte6 & InterfaceMask) >> InterfaceShift;
					    					errorcodes_3.ErrorCode3_3 = Frame2Rx.dataByte7;
						    				break;
						    			/*........................ChargeInfo_3.........................*/
						    			case CHARGEINFO_3:
					    					chargeinfo_3.ControlPilotDutyCycle_3 = (Frame2Rx.dataByte0 & ControlPilotDutyCycleMask) >> ControlPilotDutyCycleShift;
					    					chargeinfo_3.StateMachineState_3 = (Frame2Rx.dataByte1 & StateMachineStateMask) >> StateMachineStateShift;
					    					chargeinfo_3.ProximityPinState_3 = (Frame2Rx.dataByte1 & ProximityPinStateMask) >> ProximityPinStateShift;
					    					chargeinfo_3.ActualChargeProtocol_3 = (Frame2Rx.dataByte2 & ActualChargeProtocolMask) >> ActualChargeProtocolShift;
					    					chargeinfo_3.ControlPilotState_3 = (Frame2Rx.dataByte2 & ControlPilotStateMask) >> ControlPilotStateShift;
					    					chargeinfo_3.AliveCounter_3 = (Frame2Rx.dataByte3 & AliveCounterMask) >> AliveCounterShift;
					    					chargeinfo_3.TCPStatus_3 = (Frame2Rx.dataByte3 & TCPStatusMask) >> TCPStatusShift;
					    					chargeinfo_3.DiodePresence_3 = (Frame2Rx.dataByte3 & DiodePresenseMask) >> DiodePresenseShift;
						    				break;
							    		/*........................EVStatusDisplay_3.........................*/
						    			case EVSTATUSDISPLAY_3:
					    					evstatusdisplay_3.EVSoC_3 = Frame2Rx.dataByte0 * evstatusdisplay_EVSoC_factor;
					    					evstatusdisplay_3.EVChargingComplete_3 = (Frame2Rx.dataByte1 & EVChargingCompleteMask) >> EVChargingCompleteShift;
					    					evstatusdisplay_3.EVBulkChargingComplete_3 = (Frame2Rx.dataByte1 & EVBulkChargingCompleteMask) >> EVBulkChargingCompleteShift;
					    					evstatusdisplay_3.EVErrorCode_3 = (Frame2Rx.dataByte1 & EVErrorCodeMask) >> EVErrorCodeShift;
					    					evstatusdisplay_3.EVCabinConditioning_3 = (Frame2Rx.dataByte2 & EVCabinConditioningMask) >> EVCabinConditioningShift;
					    					evstatusdisplay_3.EVRESSConditioning_3 = (Frame2Rx.dataByte2 & EVRESSConditioningMask) >> EVRESSConditioningShift;
					    					evstatusdisplay_3.EVTimeToBulkSoC_3 = (((uint32_t)Frame2Rx.dataByte2 | ((uint32_t)Frame2Rx.dataByte3 << LSW_MSB_SHIFT) | ((uint32_t)Frame2Rx.dataByte4 << MSW_LSB_SHIFT)) & EVTimeToBulkSOCMask) >> EVTimeToBulkSOCShift;
					    					evstatusdisplay_3.EVReady_3 = (Frame2Rx.dataByte4 & EVReadyMask) >> EVReadyShift;
					    					evstatusdisplay_3.EVTimeToFullSoC_3 = (((uint32_t)Frame2Rx.dataByte5 | ((uint32_t)Frame2Rx.dataByte6 << LSW_MSB_SHIFT) | ((uint32_t)Frame2Rx.dataByte7 << MSW_LSB_SHIFT)) & EVTimeToFullSOCMask) >> EVTimeToFullSOCShift;
						    				break;
						    			/*........................EVDCChargeTargets_3.........................*/
						    			case EVDCCHARGETARGETS_3:
					    					evdcchargetargets_3.EVTargetCurrent_3 = (Frame2Rx.dataByte0 + Frame2Rx.dataByte1*256) * evdcchargetargets_evtargetcurrent_factor - evdcchargetargets_evtargetcurrent_offset;
					    					evdcchargetargets_3.EVTargetVoltage_3 = (Frame2Rx.dataByte2 + Frame2Rx.dataByte3*256) * evdcchargetargets_evtargetvoltage_factor;
					    					evdcchargetargets_3.EVPreChargeVoltage_3 = (Frame2Rx.dataByte4 + Frame2Rx.dataByte5*256) * evdcchargetargets_evprechargevoltage_factor;
						    				break;
						    			/*........................EVDCMaxLimits_3.........................*/
						    			case EVDCMAXLIMITS_3:
					    					evdcmaxlimits_3.EVMaxCurrent_3 = (Frame2Rx.dataByte0 + Frame2Rx.dataByte1*256) * evdcmaxlimits_evmaxcurrent_factor;
					    					evdcmaxlimits_3.EVMaxPower_3 = (Frame2Rx.dataByte2 + Frame2Rx.dataByte3*256) * evdcmaxlimits_evmaxpower_factor;
					    					evdcmaxlimits_3.EVMaxVoltage_3 = (Frame2Rx.dataByte4 + Frame2Rx.dataByte5*256) * evdcmaxlimits_evmaxvoltage_factor;
					    					evdcmaxlimits_3.EVFullSoC_3 = Frame2Rx.dataByte6 * evdcmaxlimits_evfullsoc_factor;
					    					evdcmaxlimits_3.EVBulkSoC_3 = Frame2Rx.dataByte7 * evdcmaxlimits_evbulksoc_factor;
						    				break;
						    			/*........................SoftwareInfo_3.........................*/
						    			case SOFTWAREINFO_3:
						    				softwareinfo_3.SoftwareVersionMajor_3 = Frame2Rx.dataByte0;
						    				softwareinfo_3.SoftwareVersionMinor_3 = Frame2Rx.dataByte1;
						    				softwareinfo_3.SoftwareVersionPatch_3 = Frame2Rx.dataByte2;
						    				softwareinfo_3.SoftwareVersionConfig_3 = Frame2Rx.dataByte3;
						    				softwareinfo_3.SoftwareVersionHash_3 = (uint32_t)Frame2Rx.dataByte4 | (((uint32_t)Frame2Rx.dataByte5) << LSW_MSB_SHIFT) | (((uint32_t)Frame2Rx.dataByte6) << MSW_LSB_SHIFT) | (((uint32_t)Frame2Rx.dataByte7) << MSW_MSB_SHIFT);
						    				break;
					    			}
}

//void resetBuffer()
//{
//	for(int i=0; i<72; i++)
//		plcid[i] = 0;
//}
//
//void resetFrame()
//{
//	Frame2Rx.dataByte0 = 0x00;
//	Frame2Rx.dataByte1 = 0x00;
//	Frame2Rx.dataByte2 = 0x00;
//	Frame2Rx.dataByte3 = 0x00;
//	Frame2Rx.dataByte4 = 0x00;
//	Frame2Rx.dataByte5 = 0x00;
//	Frame2Rx.dataByte6 = 0x00;
//	Frame2Rx.dataByte7 = 0x00;
//}

/* This function is called every 100ms.
 * This function transmits the CAN frame to the PLC.
 * It transmits output voltage, current, EVSE max voltage, current and power available etc.
 * */

void PLCCommunication()
{
	if(!delay3Completed)
	{
		Delay8(100000, &delay3Completed);
	}
	else
	{
//		delay3Completed = false;
		if(MODULE_CAN_TRANSFER_COMPLETE_FLAG)
		{
//			if(moduleType == Tonhe || ((chargeinfo.StateMachineState < 2 || chargeinfo.StateMachineState > 5) && (chargeinfo_1.StateMachineState_1 < 2 || chargeinfo_1.StateMachineState_1 > 5)))
//			{
				if(otheroperation_counter < 4)
				{
					if(!MODULE_CAN_TRANSFER_STOP)
					{
						MODULE_CAN_TRANSFER_STOP = true;
						PLC_COUNTER_FLAG++;
						otheroperation_counter++;
						display("PLC1\n\r", 6);
						WDOG_Refresh(WDOG1);
//						RFID_SENSING();
					}
					plc_write();
				}
				else
				{
					if(teraterm_control_enabled == 0)
					{
//						if(!tx4OnGoing)
//						{
//						if(chargeinfo.StateMachineState < 2 || chargeinfo.StateMachineState > 5)
//						{
							RFID();
							if(!ENERGY_EFFICIENT_FLAG)
								GUN_DETECT();
//						}
						chargingState();
						MULTIPLE_GUN_CHARGING_FLAG = 1;
//						}
//    	   				if(HMICommflag)
//    	   					hmifunc();							/*.........HMI Communication Routine.........*/
//    	   				else
//    	   					otheroperation_counter = 0;
					}
//					else
//					{
						otheroperation_counter = 0;
//					}
				}
//			}
//			else if((chargeinfo.StateMachineState >= 2 && chargeinfo.StateMachineState <= 5) || (chargeinfo_1.StateMachineState_1 >= 2 && chargeinfo_1.StateMachineState_1 <= 5))
//			{
//				if(otheroperation_counter < 1)
//				{
//					if(!MODULE_CAN_TRANSFER_STOP)
//					{
//						MODULE_CAN_TRANSFER_STOP = true;
//						PLC_COUNTER_FLAG++;
//						otheroperation_counter++;
//						display("PLC1\n\r", 6);
//						WDOG_Refresh(WDOG1);
//	//					RFID_SENSING();
//					}
//					plc_write();
//				}
//				else
//				{
//					if(teraterm_control_enabled == 0)
//					{
//	//					if(!tx4OnGoing)
//	//					{
//						if(chargeinfo.StateMachineState < 2 || chargeinfo.StateMachineState > 5)
//						{
//							RFID();
//							GUN_DETECT();
//						}
//						chargingState();
//	//					}
//	//    	   			if(HMICommflag)
//	//    	   				hmifunc();							/*.........HMI Communication Routine.........*/
//	//    	   			else
//	//    	   				otheroperation_counter = 0;
//					}
//	//				else
//	//				{
//						otheroperation_counter = 0;
//	//				}
//				}
//			}
		}
	}
}

void plc_write()
{
//	plc_frame_function(ID, IDno, true, false);
	transmitFunc_plc();
//	GUN_DETECT();
//	chargingState();
}

//void frameSet(uint8_t *byte)
//{
//	frame_plc.dataByte0 = *(byte+0);
//	frame_plc.dataByte1 = *(byte+1);
//	frame_plc.dataByte2 = *(byte+2);
//	frame_plc.dataByte3 = *(byte+3);
//	frame_plc.dataByte4 = *(byte+4);
//	frame_plc.dataByte5 = *(byte+5);
//	frame_plc.dataByte6 = *(byte+6);
//	frame_plc.dataByte7 = *(byte+7);
//}
//
//void receiveFunc_plc(uint32_t ID, uint8_t IDno)
//{
//	resetFrame();
//	Frame2Rx.format = (uint8_t)kFLEXCAN_FrameFormatExtend;
//	Frame2Rx.id = FLEXCAN_ID_EXT(ID);
//	Frame2Rx.length = (uint8_t)DLC;
//	Frame2Rx.type = (uint8_t)kFLEXCAN_FrameTypeData;
//	CAN2_rx_mb_transfer.mbIdx = IDno;
//	(void)FLEXCAN_TransferReceiveNonBlocking(FLEXCAN_BASE, &CAN2_handle, &CAN2_rx_mb_transfer);
//}

/* Stores the data to be transmitted to the PLC in the CAN frame format.
 * Initializes all the receive buffers. Enables all the receive buffer transfer interrupts.
 * Calls the "plc_read" function every time a frame is received and interrupt is generated.
 * */

void plc_frame_function(uint32_t ID, uint8_t IDno, bool plc_transmit_flag, bool plc_storedata)
{
	if(plc_transmit_flag && !plc_storedata)
	{
	switch(ID)
	{
		case EVSEDATETIME:
			Frame2Tx.dataByte0 = evsedatetime.EVSEDateTimeNow;
			Frame2Tx.dataByte1 = evsedatetime.EVSEDateTimeNow >> LSW_MSB_SHIFT;
			Frame2Tx.dataByte2 = evsedatetime.EVSEDateTimeNow >> MSW_LSB_SHIFT;
			Frame2Tx.dataByte3 = evsedatetime.EVSEDateTimeNow >> MSW_MSB_SHIFT;
			Frame2Tx.dataByte4 = evsedatetime.EVSEDateTimeNow >> MSDW_LSW_LSB_SHIFT;
			Frame2Tx.dataByte5 = evsedatetime.EVSEDateTimeNow >> MSDW_LSW_MSB_SHIFT;
			Frame2Tx.dataByte6 = evsedatetime.EVSEDateTimeNow >> MSDW_MSW_LSB_SHIFT;
			Frame2Tx.dataByte7 = evsedatetime.EVSEDateTimeNow >> MSDW_MSW_MSB_SHIFT;
			break;
		case EVSE_ID:
			Frame2Tx.dataByte0 = evse_id.evseid;
			Frame2Tx.dataByte1 = evse_id.evseid >> LSW_MSB_SHIFT;
			Frame2Tx.dataByte2 = evse_id.evseid >> MSW_LSB_SHIFT;
			Frame2Tx.dataByte3 = evse_id.evseid >> MSW_MSB_SHIFT;
			Frame2Tx.dataByte4 = evse_id.evseid >> MSDW_LSW_LSB_SHIFT;
			Frame2Tx.dataByte5 = evse_id.evseid >> MSDW_LSW_MSB_SHIFT;
			Frame2Tx.dataByte6 = evse_id.evseid >> MSDW_MSW_LSB_SHIFT;
			Frame2Tx.dataByte7 = evse_id.evseid >> MSDW_MSW_MSB_SHIFT;
			break;
		case EVSEDCSTATUS:
			Frame2Tx.dataByte0 = (evsedcstatus.EVSEPresentCurrent + evsedcstatus_evsepresentcurrent_offset) / evsedcstatus_evsepresentcurrent_factor;
			Frame2Tx.dataByte1 = (uint16_t)((evsedcstatus.EVSEPresentCurrent + evsedcstatus_evsepresentcurrent_offset) / evsedcstatus_evsepresentcurrent_factor) >> LSW_MSB_SHIFT;
			Frame2Tx.dataByte2 = (evsedcstatus.EVSEPresentVoltage) / evsedcstatus_evsepresentvoltage_factor;
			Frame2Tx.dataByte3 = (uint16_t)((evsedcstatus.EVSEPresentVoltage) / evsedcstatus_evsepresentvoltage_factor) >> LSW_MSB_SHIFT;
			Frame2Tx.dataByte4 = ((evsedcstatus.EVSEIsolationStatus << EVSEIsolationStatusShift) & EVSEIsolationStatusMask) | ((evsedcstatus.EVSEFreeService << EVSEFreeServiceShift) & EVSEFreeServiceMask) | ((evsedcstatus.EVSEVoltageLimitAchieved << EVSEVoltageLimitAchievedShift) & EVSEVoltageLimitAchievedMask);
			Frame2Tx.dataByte5 = ((evsedcstatus.EVSEStatusCode << EVSEStatusCodeShift) & EVSEStatusCodeMask) | ((evsedcstatus.EVSECurrentLimitAchieved << EVSECurrentLimitAchievedShift) & EVSECurrentLimitAchievedMask) | ((evsedcstatus.EVSEPowerLimitAchieved << EVSEPowerLimitAchievedShift) & EVSEPowerLimitAchievedMask);
			if(evsedcstatus.EVSEStatusCode == 1 && chargeinfo.StateMachineState>=1 && chargeinfo.StateMachineState < 6)
				lastEVSEStatusCode = 1;
			else if(chargeinfo.StateMachineState >= 6 || chargeinfo.StateMachineState==0)
				lastEVSEStatusCode = 14;
			if(lastEVSEStatusCode == 1 && evsedcstatus.EVSEStatusCode != 1)
				Frame2Tx.dataByte5 = ((1 << EVSEStatusCodeShift) & EVSEStatusCodeMask) | ((evsedcstatus.EVSECurrentLimitAchieved << EVSECurrentLimitAchievedShift) & EVSECurrentLimitAchievedMask) | ((evsedcstatus.EVSEPowerLimitAchieved << EVSEPowerLimitAchievedShift) & EVSEPowerLimitAchievedMask);
			Frame2Tx.dataByte6 = ((evsedcstatus.EVSEProcessingCA << EVSEProcessingCAShift) & EVSEProcessingCAMask) | ((evsedcstatus.EVSEProcessingCPD << EVSEProcessingCPDShift) & EVSEProcessingCPDMask) | ((evsedcstatus.EVSEProcessingCC << EVSEProcessingCCShift) & EVSEProcessingCCMask);
			Frame2Tx.dataByte7 = 0x00;
			break;
		case EVSEDCREGULATIONLIMITS:
			Frame2Tx.dataByte0 = (evsedcregulationlimits.EVSEMinCurrent + evsedcregulationlimits_evsemincurrent_offset) / evsedcregulationlimits_evsemincurrent_factor;
			Frame2Tx.dataByte1 = (uint16_t)((evsedcregulationlimits.EVSEMinCurrent + evsedcregulationlimits_evsemincurrent_offset) / evsedcregulationlimits_evsemincurrent_factor) >> LSW_MSB_SHIFT;
			Frame2Tx.dataByte2 = (evsedcregulationlimits.EVSEMinVoltage) / evsedcregulationlimits_evseminvoltage_factor;
			Frame2Tx.dataByte3 = (uint16_t)((evsedcregulationlimits.EVSEMinVoltage) / evsedcregulationlimits_evseminvoltage_factor) >> LSW_MSB_SHIFT;
			Frame2Tx.dataByte4 = evsedcregulationlimits.EVSEPeakCurrentRipple / evsedcregulationlimits_evsepeakcurrentripple_factor;
			Frame2Tx.dataByte5 = evsedcregulationlimits.EVSECurrentRegulationTolerance / evsedcregulationlimits_evsepeakcurrentripple_factor;
			Frame2Tx.dataByte6 = 0x00;
			Frame2Tx.dataByte7 = 0x00;
			break;
		case EVSEDCMAXLIMITS:
			Frame2Tx.dataByte0 = (evsedcmaxlimit.EVSEMaxCurrent) / evsedcmaxlimits_evsemaxcurrent_factor;
			Frame2Tx.dataByte1 = (uint16_t)((evsedcmaxlimit.EVSEMaxCurrent) / evsedcmaxlimits_evsemaxcurrent_factor) >> LSW_MSB_SHIFT;
			Frame2Tx.dataByte2 = (evsedcmaxlimit.EVSEMaxVoltage) / evsedcmaxlimits_evsemaxvoltage_factor;
			Frame2Tx.dataByte3 = (uint16_t)((evsedcmaxlimit.EVSEMaxVoltage) / evsedcmaxlimits_evsemaxvoltage_factor) >> LSW_MSB_SHIFT;
			Frame2Tx.dataByte4 = (evsedcmaxlimit.EVSEMaxPower) / evsedcmaxlimits_evsemaxpower_factor;
			Frame2Tx.dataByte5 = (uint16_t)((evsedcmaxlimit.EVSEMaxPower) / evsedcmaxlimits_evsemaxpower_factor) >> LSW_MSB_SHIFT;
			Frame2Tx.dataByte6 = (evsedcmaxlimit.EVSEEnergyToBeDelivered) / evsedcmaxlimits_evseenergytobedelivered_factor;
			Frame2Tx.dataByte7 = (uint16_t)((evsedcmaxlimit.EVSEEnergyToBeDelivered) / evsedcmaxlimits_evseenergytobedelivered_factor) >> LSW_MSB_SHIFT;
			break;
		case EVSEDATETIME_1:
			Frame2Tx.dataByte0 = evsedatetime_1.EVSEDateTimeNow_1;
			Frame2Tx.dataByte1 = evsedatetime_1.EVSEDateTimeNow_1 >> LSW_MSB_SHIFT;
			Frame2Tx.dataByte2 = evsedatetime_1.EVSEDateTimeNow_1 >> MSW_LSB_SHIFT;
			Frame2Tx.dataByte3 = evsedatetime_1.EVSEDateTimeNow_1 >> MSW_MSB_SHIFT;
			Frame2Tx.dataByte4 = evsedatetime_1.EVSEDateTimeNow_1 >> MSDW_LSW_LSB_SHIFT;
			Frame2Tx.dataByte5 = evsedatetime_1.EVSEDateTimeNow_1 >> MSDW_LSW_MSB_SHIFT;
			Frame2Tx.dataByte6 = evsedatetime_1.EVSEDateTimeNow_1 >> MSDW_MSW_LSB_SHIFT;
			Frame2Tx.dataByte7 = evsedatetime_1.EVSEDateTimeNow_1 >> MSDW_MSW_MSB_SHIFT;
			break;
		case EVSE_ID_1:
			Frame2Tx.dataByte0 = evse_id_1.evseid_1;
			Frame2Tx.dataByte1 = evse_id_1.evseid_1 >> LSW_MSB_SHIFT;
			Frame2Tx.dataByte2 = evse_id_1.evseid_1 >> MSW_LSB_SHIFT;
			Frame2Tx.dataByte3 = evse_id_1.evseid_1 >> MSW_MSB_SHIFT;
			Frame2Tx.dataByte4 = evse_id_1.evseid_1 >> MSDW_LSW_LSB_SHIFT;
			Frame2Tx.dataByte5 = evse_id_1.evseid_1 >> MSDW_LSW_MSB_SHIFT;
			Frame2Tx.dataByte6 = evse_id_1.evseid_1 >> MSDW_MSW_LSB_SHIFT;
			Frame2Tx.dataByte7 = evse_id_1.evseid_1 >> MSDW_MSW_MSB_SHIFT;
			break;
		case EVSEDCSTATUS_1:
			Frame2Tx.dataByte0 = (evsedcstatus_1.EVSEPresentCurrent_1 + evsedcstatus_evsepresentcurrent_offset) / evsedcstatus_evsepresentcurrent_factor;
			Frame2Tx.dataByte1 = (uint16_t)((evsedcstatus_1.EVSEPresentCurrent_1 + evsedcstatus_evsepresentcurrent_offset) / evsedcstatus_evsepresentcurrent_factor) >> LSW_MSB_SHIFT;
			Frame2Tx.dataByte2 = (evsedcstatus_1.EVSEPresentVoltage_1) / evsedcstatus_evsepresentvoltage_factor;
			Frame2Tx.dataByte3 = (uint16_t)((evsedcstatus_1.EVSEPresentVoltage_1) / evsedcstatus_evsepresentvoltage_factor) >> LSW_MSB_SHIFT;
			Frame2Tx.dataByte4 = ((evsedcstatus_1.EVSEIsolationStatus_1 << EVSEIsolationStatusShift) & EVSEIsolationStatusMask) | ((evsedcstatus_1.EVSEFreeService_1 << EVSEFreeServiceShift) & EVSEFreeServiceMask) | ((evsedcstatus_1.EVSEVoltageLimitAchieved_1 << EVSEVoltageLimitAchievedShift) & EVSEVoltageLimitAchievedMask);
			Frame2Tx.dataByte5 = ((evsedcstatus_1.EVSEStatusCode_1 << EVSEStatusCodeShift) & EVSEStatusCodeMask) | ((evsedcstatus_1.EVSECurrentLimitAchieved_1 << EVSECurrentLimitAchievedShift) & EVSECurrentLimitAchievedMask) | ((evsedcstatus_1.EVSEPowerLimitAchieved_1 << EVSEPowerLimitAchievedShift) & EVSEPowerLimitAchievedMask);
			if(evsedcstatus_1.EVSEStatusCode_1 == 1 && chargeinfo_1.StateMachineState_1 >= 1 && chargeinfo_1.StateMachineState_1 < 6)
				lastEVSEStatusCode2 = 1;
			else if(chargeinfo_1.StateMachineState_1 >= 6 || chargeinfo_1.StateMachineState_1 == 0)
				lastEVSEStatusCode2 = 14;
			if(lastEVSEStatusCode2 == 1 && evsedcstatus_1.EVSEStatusCode_1 != 1)
				Frame2Tx.dataByte5 = ((1 << EVSEStatusCodeShift) & EVSEStatusCodeMask) | ((evsedcstatus_1.EVSECurrentLimitAchieved_1 << EVSECurrentLimitAchievedShift) & EVSECurrentLimitAchievedMask) | ((evsedcstatus_1.EVSEPowerLimitAchieved_1 << EVSEPowerLimitAchievedShift) & EVSEPowerLimitAchievedMask);
			Frame2Tx.dataByte6 = ((evsedcstatus_1.EVSEProcessingCA_1 << EVSEProcessingCAShift) & EVSEProcessingCAMask) | ((evsedcstatus_1.EVSEProcessingCPD_1 << EVSEProcessingCPDShift) & EVSEProcessingCPDMask) | ((evsedcstatus_1.EVSEProcessingCC_1 << EVSEProcessingCCShift) & EVSEProcessingCCMask);
			Frame2Tx.dataByte7 = 0x00;
			break;
		case EVSEDCREGULATIONLIMITS_1:
			Frame2Tx.dataByte0 = (evsedcregulationlimits_1.EVSEMinCurrent_1 + evsedcregulationlimits_evsemincurrent_offset) / evsedcregulationlimits_evsemincurrent_factor;
			Frame2Tx.dataByte1 = (uint16_t)((evsedcregulationlimits_1.EVSEMinCurrent_1 + evsedcregulationlimits_evsemincurrent_offset) / evsedcregulationlimits_evsemincurrent_factor) >> LSW_MSB_SHIFT;
			Frame2Tx.dataByte2 = (evsedcregulationlimits_1.EVSEMinVoltage_1) / evsedcregulationlimits_evseminvoltage_factor;
			Frame2Tx.dataByte3 = (uint16_t)((evsedcregulationlimits_1.EVSEMinVoltage_1) / evsedcregulationlimits_evseminvoltage_factor) >> LSW_MSB_SHIFT;
			Frame2Tx.dataByte4 = evsedcregulationlimits_1.EVSEPeakCurrentRipple_1 / evsedcregulationlimits_evsepeakcurrentripple_factor;
			Frame2Tx.dataByte5 = evsedcregulationlimits_1.EVSECurrentRegulationTolerance_1 / evsedcregulationlimits_evsepeakcurrentripple_factor;
			Frame2Tx.dataByte6 = 0x00;
			Frame2Tx.dataByte7 = 0x00;
			break;
		case EVSEDCMAXLIMITS_1:
			Frame2Tx.dataByte0 = (evsedcmaxlimit_1.EVSEMaxCurrent_1) / evsedcmaxlimits_evsemaxcurrent_factor;
			Frame2Tx.dataByte1 = (uint16_t)((evsedcmaxlimit_1.EVSEMaxCurrent_1) / evsedcmaxlimits_evsemaxcurrent_factor) >> LSW_MSB_SHIFT;
			Frame2Tx.dataByte2 = (evsedcmaxlimit_1.EVSEMaxVoltage_1) / evsedcmaxlimits_evsemaxvoltage_factor;
			Frame2Tx.dataByte3 = (uint16_t)((evsedcmaxlimit_1.EVSEMaxVoltage_1) / evsedcmaxlimits_evsemaxvoltage_factor) >> LSW_MSB_SHIFT;
			Frame2Tx.dataByte4 = (evsedcmaxlimit_1.EVSEMaxPower_1) / evsedcmaxlimits_evsemaxpower_factor;
			Frame2Tx.dataByte5 = (uint16_t)((evsedcmaxlimit_1.EVSEMaxPower_1) / evsedcmaxlimits_evsemaxpower_factor) >> LSW_MSB_SHIFT;
			Frame2Tx.dataByte6 = (evsedcmaxlimit_1.EVSEEnergyToBeDelivered_1) / evsedcmaxlimits_evseenergytobedelivered_factor;
			Frame2Tx.dataByte7 = (uint16_t)((evsedcmaxlimit_1.EVSEEnergyToBeDelivered_1) / evsedcmaxlimits_evseenergytobedelivered_factor) >> LSW_MSB_SHIFT;
			break;
		case EVSEDATETIME_2:
			Frame2Tx.dataByte0 = evsedatetime_2.EVSEDateTimeNow_2;
			Frame2Tx.dataByte1 = evsedatetime_2.EVSEDateTimeNow_2 >> LSW_MSB_SHIFT;
			Frame2Tx.dataByte2 = evsedatetime_2.EVSEDateTimeNow_2 >> MSW_LSB_SHIFT;
			Frame2Tx.dataByte3 = evsedatetime_2.EVSEDateTimeNow_2 >> MSW_MSB_SHIFT;
			Frame2Tx.dataByte4 = evsedatetime_2.EVSEDateTimeNow_2 >> MSDW_LSW_LSB_SHIFT;
			Frame2Tx.dataByte5 = evsedatetime_2.EVSEDateTimeNow_2 >> MSDW_LSW_MSB_SHIFT;
			Frame2Tx.dataByte6 = evsedatetime_2.EVSEDateTimeNow_2 >> MSDW_MSW_LSB_SHIFT;
			Frame2Tx.dataByte7 = evsedatetime_2.EVSEDateTimeNow_2 >> MSDW_MSW_MSB_SHIFT;
			break;
		case EVSE_ID_2:
			Frame2Tx.dataByte0 = evse_id_2.evseid_2;
			Frame2Tx.dataByte1 = evse_id_2.evseid_2 >> LSW_MSB_SHIFT;
			Frame2Tx.dataByte2 = evse_id_2.evseid_2 >> MSW_LSB_SHIFT;
			Frame2Tx.dataByte3 = evse_id_2.evseid_2 >> MSW_MSB_SHIFT;
			Frame2Tx.dataByte4 = evse_id_2.evseid_2 >> MSDW_LSW_LSB_SHIFT;
			Frame2Tx.dataByte5 = evse_id_2.evseid_2 >> MSDW_LSW_MSB_SHIFT;
			Frame2Tx.dataByte6 = evse_id_2.evseid_2 >> MSDW_MSW_LSB_SHIFT;
			Frame2Tx.dataByte7 = evse_id_2.evseid_2 >> MSDW_MSW_MSB_SHIFT;
			break;
		case EVSEDCSTATUS_2:
			Frame2Tx.dataByte0 = (evsedcstatus_2.EVSEPresentCurrent_2 + evsedcstatus_evsepresentcurrent_offset) / evsedcstatus_evsepresentcurrent_factor;
			Frame2Tx.dataByte1 = (uint16_t)((evsedcstatus_2.EVSEPresentCurrent_2 + evsedcstatus_evsepresentcurrent_offset) / evsedcstatus_evsepresentcurrent_factor) >> LSW_MSB_SHIFT;
			Frame2Tx.dataByte2 = (evsedcstatus_2.EVSEPresentVoltage_2) / evsedcstatus_evsepresentvoltage_factor;
			Frame2Tx.dataByte3 = (uint16_t)((evsedcstatus_2.EVSEPresentVoltage_2) / evsedcstatus_evsepresentvoltage_factor) >> LSW_MSB_SHIFT;
			Frame2Tx.dataByte4 = ((evsedcstatus_2.EVSEIsolationStatus_2 << EVSEIsolationStatusShift) & EVSEIsolationStatusMask) | ((evsedcstatus_2.EVSEFreeService_2 << EVSEFreeServiceShift) & EVSEFreeServiceMask) | ((evsedcstatus_2.EVSEVoltageLimitAchieved_2 << EVSEVoltageLimitAchievedShift) & EVSEVoltageLimitAchievedMask);
			Frame2Tx.dataByte5 = ((evsedcstatus_2.EVSEStatusCode_2 << EVSEStatusCodeShift) & EVSEStatusCodeMask) | ((evsedcstatus_2.EVSECurrentLimitAchieved_2 << EVSECurrentLimitAchievedShift) & EVSECurrentLimitAchievedMask) | ((evsedcstatus_2.EVSEPowerLimitAchieved_2 << EVSEPowerLimitAchievedShift) & EVSEPowerLimitAchievedMask);
			Frame2Tx.dataByte6 = ((evsedcstatus_2.EVSEProcessingCA_2 << EVSEProcessingCAShift) & EVSEProcessingCAMask) | ((evsedcstatus_2.EVSEProcessingCPD_2 << EVSEProcessingCPDShift) & EVSEProcessingCPDMask) | ((evsedcstatus_2.EVSEProcessingCC_2 << EVSEProcessingCCShift) & EVSEProcessingCCMask);
			Frame2Tx.dataByte7 = 0x00;
			break;
		case EVSEDCREGULATIONLIMITS_2:
			Frame2Tx.dataByte0 = (evsedcregulationlimits_2.EVSEMinCurrent_2 + evsedcregulationlimits_evsemincurrent_offset) / evsedcregulationlimits_evsemincurrent_factor;
			Frame2Tx.dataByte1 = (uint16_t)((evsedcregulationlimits_2.EVSEMinCurrent_2 + evsedcregulationlimits_evsemincurrent_offset) / evsedcregulationlimits_evsemincurrent_factor) >> LSW_MSB_SHIFT;
			Frame2Tx.dataByte2 = (evsedcregulationlimits_2.EVSEMinVoltage_2) / evsedcregulationlimits_evseminvoltage_factor;
			Frame2Tx.dataByte3 = (uint16_t)((evsedcregulationlimits_2.EVSEMinVoltage_2) / evsedcregulationlimits_evseminvoltage_factor) >> LSW_MSB_SHIFT;
			Frame2Tx.dataByte4 = evsedcregulationlimits_2.EVSEPeakCurrentRipple_2 / evsedcregulationlimits_evsepeakcurrentripple_factor;
			Frame2Tx.dataByte5 = evsedcregulationlimits_2.EVSECurrentRegulationTolerance_2 / evsedcregulationlimits_evsepeakcurrentripple_factor;
			Frame2Tx.dataByte6 = 0x00;
			Frame2Tx.dataByte7 = 0x00;
			break;
		case EVSEDCMAXLIMITS_2:
			Frame2Tx.dataByte0 = (evsedcmaxlimit_2.EVSEMaxCurrent_2) / evsedcmaxlimits_evsemaxcurrent_factor;
			Frame2Tx.dataByte1 = (uint16_t)((evsedcmaxlimit_2.EVSEMaxCurrent_2) / evsedcmaxlimits_evsemaxcurrent_factor) >> LSW_MSB_SHIFT;
			Frame2Tx.dataByte2 = (evsedcmaxlimit_2.EVSEMaxVoltage_2) / evsedcmaxlimits_evsemaxvoltage_factor;
			Frame2Tx.dataByte3 = (uint16_t)((evsedcmaxlimit_2.EVSEMaxVoltage_2) / evsedcmaxlimits_evsemaxvoltage_factor) >> LSW_MSB_SHIFT;
			Frame2Tx.dataByte4 = (evsedcmaxlimit_2.EVSEMaxPower_2) / evsedcmaxlimits_evsemaxpower_factor;
			Frame2Tx.dataByte5 = (uint16_t)((evsedcmaxlimit_2.EVSEMaxPower_2) / evsedcmaxlimits_evsemaxpower_factor) >> LSW_MSB_SHIFT;
			Frame2Tx.dataByte6 = (evsedcmaxlimit_2.EVSEEnergyToBeDelivered_2) / evsedcmaxlimits_evseenergytobedelivered_factor;
			Frame2Tx.dataByte7 = (uint16_t)((evsedcmaxlimit_2.EVSEEnergyToBeDelivered_2) / evsedcmaxlimits_evseenergytobedelivered_factor) >> LSW_MSB_SHIFT;
			break;
		case EVSEDATETIME_3:
			Frame2Tx.dataByte0 = evsedatetime_3.EVSEDateTimeNow_3;
			Frame2Tx.dataByte1 = evsedatetime_3.EVSEDateTimeNow_3 >> LSW_MSB_SHIFT;
			Frame2Tx.dataByte2 = evsedatetime_3.EVSEDateTimeNow_3 >> MSW_LSB_SHIFT;
			Frame2Tx.dataByte3 = evsedatetime_3.EVSEDateTimeNow_3 >> MSW_MSB_SHIFT;
			Frame2Tx.dataByte4 = evsedatetime_3.EVSEDateTimeNow_3 >> MSDW_LSW_LSB_SHIFT;
			Frame2Tx.dataByte5 = evsedatetime_3.EVSEDateTimeNow_3 >> MSDW_LSW_MSB_SHIFT;
			Frame2Tx.dataByte6 = evsedatetime_3.EVSEDateTimeNow_3 >> MSDW_MSW_LSB_SHIFT;
			Frame2Tx.dataByte7 = evsedatetime_3.EVSEDateTimeNow_3 >> MSDW_MSW_MSB_SHIFT;
			break;
		case EVSE_ID_3:
			Frame2Tx.dataByte0 = evse_id_3.evseid_3;
			Frame2Tx.dataByte1 = evse_id_3.evseid_3 >> LSW_MSB_SHIFT;
			Frame2Tx.dataByte2 = evse_id_3.evseid_3 >> MSW_LSB_SHIFT;
			Frame2Tx.dataByte3 = evse_id_3.evseid_3 >> MSW_MSB_SHIFT;
			Frame2Tx.dataByte4 = evse_id_3.evseid_3 >> MSDW_LSW_LSB_SHIFT;
			Frame2Tx.dataByte5 = evse_id_3.evseid_3 >> MSDW_LSW_MSB_SHIFT;
			Frame2Tx.dataByte6 = evse_id_3.evseid_3 >> MSDW_MSW_LSB_SHIFT;
			Frame2Tx.dataByte7 = evse_id_3.evseid_3 >> MSDW_MSW_MSB_SHIFT;
			break;
		case EVSEDCSTATUS_3:
			Frame2Tx.dataByte0 = (evsedcstatus_3.EVSEPresentCurrent_3 + evsedcstatus_evsepresentcurrent_offset) / evsedcstatus_evsepresentcurrent_factor;
			Frame2Tx.dataByte1 = (uint16_t)((evsedcstatus_3.EVSEPresentCurrent_3 + evsedcstatus_evsepresentcurrent_offset) / evsedcstatus_evsepresentcurrent_factor) >> LSW_MSB_SHIFT;
			Frame2Tx.dataByte2 = (evsedcstatus_3.EVSEPresentVoltage_3) / evsedcstatus_evsepresentvoltage_factor;
			Frame2Tx.dataByte3 = (uint16_t)((evsedcstatus_3.EVSEPresentVoltage_3) / evsedcstatus_evsepresentvoltage_factor) >> LSW_MSB_SHIFT;
			Frame2Tx.dataByte4 = ((evsedcstatus_3.EVSEIsolationStatus_3 << EVSEIsolationStatusShift) & EVSEIsolationStatusMask) | ((evsedcstatus_3.EVSEFreeService_3 << EVSEFreeServiceShift) & EVSEFreeServiceMask) | ((evsedcstatus_3.EVSEVoltageLimitAchieved_3 << EVSEVoltageLimitAchievedShift) & EVSEVoltageLimitAchievedMask);
			Frame2Tx.dataByte5 = ((evsedcstatus_3.EVSEStatusCode_3 << EVSEStatusCodeShift) & EVSEStatusCodeMask) | ((evsedcstatus_3.EVSECurrentLimitAchieved_3 << EVSECurrentLimitAchievedShift) & EVSECurrentLimitAchievedMask) | ((evsedcstatus_3.EVSEPowerLimitAchieved_3 << EVSEPowerLimitAchievedShift) & EVSEPowerLimitAchievedMask);
			Frame2Tx.dataByte6 = ((evsedcstatus_3.EVSEProcessingCA_3 << EVSEProcessingCAShift) & EVSEProcessingCAMask) | ((evsedcstatus_3.EVSEProcessingCPD_3 << EVSEProcessingCPDShift) & EVSEProcessingCPDMask) | ((evsedcstatus_3.EVSEProcessingCC_3 << EVSEProcessingCCShift) & EVSEProcessingCCMask);
			Frame2Tx.dataByte7 = 0x00;
			break;
		case EVSEDCREGULATIONLIMITS_3:
			Frame2Tx.dataByte0 = (evsedcregulationlimits_3.EVSEMinCurrent_3 + evsedcregulationlimits_evsemincurrent_offset) / evsedcregulationlimits_evsemincurrent_factor;
			Frame2Tx.dataByte1 = (uint16_t)((evsedcregulationlimits_3.EVSEMinCurrent_3 + evsedcregulationlimits_evsemincurrent_offset) / evsedcregulationlimits_evsemincurrent_factor) >> LSW_MSB_SHIFT;
			Frame2Tx.dataByte2 = (evsedcregulationlimits_3.EVSEMinVoltage_3) / evsedcregulationlimits_evseminvoltage_factor;
			Frame2Tx.dataByte3 = (uint16_t)((evsedcregulationlimits_3.EVSEMinVoltage_3) / evsedcregulationlimits_evseminvoltage_factor) >> LSW_MSB_SHIFT;
			Frame2Tx.dataByte4 = evsedcregulationlimits_3.EVSEPeakCurrentRipple_3 / evsedcregulationlimits_evsepeakcurrentripple_factor;
			Frame2Tx.dataByte5 = evsedcregulationlimits_3.EVSECurrentRegulationTolerance_3 / evsedcregulationlimits_evsepeakcurrentripple_factor;
			Frame2Tx.dataByte6 = 0x00;
			Frame2Tx.dataByte7 = 0x00;
			break;
		case EVSEDCMAXLIMITS_3:
			Frame2Tx.dataByte0 = (evsedcmaxlimit_3.EVSEMaxCurrent_3) / evsedcmaxlimits_evsemaxcurrent_factor;
			Frame2Tx.dataByte1 = (uint16_t)((evsedcmaxlimit_3.EVSEMaxCurrent_3) / evsedcmaxlimits_evsemaxcurrent_factor) >> LSW_MSB_SHIFT;
			Frame2Tx.dataByte2 = (evsedcmaxlimit_3.EVSEMaxVoltage_3) / evsedcmaxlimits_evsemaxvoltage_factor;
			Frame2Tx.dataByte3 = (uint16_t)((evsedcmaxlimit_3.EVSEMaxVoltage_3) / evsedcmaxlimits_evsemaxvoltage_factor) >> LSW_MSB_SHIFT;
			Frame2Tx.dataByte4 = (evsedcmaxlimit_3.EVSEMaxPower_3) / evsedcmaxlimits_evsemaxpower_factor;
			Frame2Tx.dataByte5 = (uint16_t)((evsedcmaxlimit_3.EVSEMaxPower_3) / evsedcmaxlimits_evsemaxpower_factor) >> LSW_MSB_SHIFT;
			Frame2Tx.dataByte6 = (evsedcmaxlimit_3.EVSEEnergyToBeDelivered_3) / evsedcmaxlimits_evseenergytobedelivered_factor;
			Frame2Tx.dataByte7 = (uint16_t)((evsedcmaxlimit_3.EVSEEnergyToBeDelivered_3) / evsedcmaxlimits_evseenergytobedelivered_factor) >> LSW_MSB_SHIFT;
			break;
	}
	Frame2Tx.format = kFLEXCAN_FrameFormatExtend;
	Frame2Tx.id = FLEXCAN_ID_EXT(ID);
	Frame2Tx.length = (uint8_t)DLC;
	Frame2Tx.type = kFLEXCAN_FrameTypeData;
	CAN2_tx_mb_transfer.mbIdx = IDno;
	}
	else if(!plc_transmit_flag && !plc_storedata)
	{
//		resetFrame();
		Frame2Rx.dataByte0 = 0x00;
		Frame2Rx.dataByte1 = 0x00;
		Frame2Rx.dataByte2 = 0x00;
		Frame2Rx.dataByte3 = 0x00;
		Frame2Rx.dataByte4 = 0x00;
		Frame2Rx.dataByte5 = 0x00;
		Frame2Rx.dataByte6 = 0x00;
		Frame2Rx.dataByte7 = 0x00;
		Frame2Rx.format = (uint8_t)kFLEXCAN_FrameFormatExtend;
		Frame2Rx.id = FLEXCAN_ID_EXT(ID);
		Frame2Rx.length = (uint8_t)DLC;
		Frame2Rx.type = (uint8_t)kFLEXCAN_FrameTypeData;
		CAN2_rx_mb_transfer.mbIdx = IDno;
		(void)FLEXCAN_TransferReceiveNonBlocking(FLEXCAN_BASE, &CAN2_handle, &CAN2_rx_mb_transfer);
	}
	else if(plc_storedata)
	{
		receive_ID = (uint32_t)Frame2Rx.id;
		if((receive_ID >= 0x200 && receive_ID <= 0x204) || (receive_ID >= 0x100 && receive_ID <= 0x104) || receive_ID == 0x90000)
			plc_flag[0] = 1;
		else if((receive_ID >= 0x1200 && receive_ID <= 0x1204) || (receive_ID >= 0x1100 && receive_ID <= 0x1104) || receive_ID == 0x91000)
			plc_flag[1] = 1;
		plc_read(receive_ID);
	}
}


/* CAN transmit function to transmit the frame.
 * Called after "plc_frame_function".
 * */



void transmitFunc_plc()
{
	if(txCompleteFlag_plc)
	{
		plc_frame_function(ID, IDno, true, false);
		(void)FLEXCAN_TransferSendNonBlocking(FLEXCAN_BASE, &CAN2_handle, &CAN2_tx_mb_transfer);
		txCompleteFlag_plc = false;
		timeout_complete_flag[1] = 0;
		timeout_counter[1] = 0;
		timeout_flag[1] = 1;
	}
	else
	{
	/* Wait until Tx MB to empty. */
	if (txComplete_plc)
	{
		//		poll_flag[4] = 0;
				timeout_complete_flag[1] = 0;
				timeout_counter[1] = 0;
				timeout_flag[1] = 0;
//			display_counter[16]++;
//			if(display_counter[16]>15)
//			{
//				display_counter[16]=0;
//				displaydecimaldata32bit(&ID, 1);
//				displaydecimaldata8bit(&gun_no, 1);
//				display("PLCtransmit\n\r", 13);
//			}
			PLC_TRANSMIT_ID_array[TRANSMIT_COUNTER] = CAN2_tx_mb_transfer.frame->id;
			TRANSMIT_COUNTER++;
			commissueflag_plc = 0;
			txCompleteFlag_plc = true;
			txComplete_plc = false;
//			delay11Completed = false;
			delay16Completed = false;
//			errorcounter_plc = 0;
//			errorcounter_plc2 = 0;
			delayflag = false;
//			plcdeadcounter=0;
//			resetFrame();
//			display("PLC2\n\r", 6);
			WDOG_Refresh(WDOG1);
			PLC_COUNTER_FLAG4++;
			PLC_transmit_message_func();
	}
	else
	{
		if(timeout_complete_flag[1] == 1)
		{
			if(commissueflag_plc == 0)
			{
				commissueflag_plc = 1;
//					LPUART_WriteBlocking(LPUART5, "CommIssue!\n", 11);
			}
//			display("PLC3\n\r", 6);
//			poll_flag[4] = 0;
			timeout_complete_flag[1] = 0;
			timeout_counter[1] = 0;
			timeout_flag[1] = 0;
			WDOG_Refresh(WDOG1);
//			PLC_COUNTER_FLAG3++;
			PLC_transmit_message_func();
			txCompleteFlag_plc = true;
			txComplete_plc = false;
			delay16Completed = false;
		}
//		delayfunction_plc(true);
//		if(errorvar_plc)
//		{
//			errorvar_plc = 0;
//		}
	}
	}
}


/* Initializes the EVSE parameters to be send to the PLC.
 * */

void DisablePLCInterrupts()
{
    for(uint8_t i=1; i<=RECEIVE_IDNO_MAX; i++)
    {
    	receive_IDno = i;
    	receive_ID = FLEXCAN_BASE->MB[receive_IDno].ID;
        CAN2_handle.mbState[receive_IDno] = (uint8_t)kFLEXCAN_StateIdle;
        FLEXCAN_DisableMbInterrupts(FLEXCAN_BASE, 1 << receive_IDno);
    }
}

void EVSEInitialize(bool firsttime)
{

    for(uint8_t i=1; i<=RECEIVE_IDNO_MAX; i++)
    {
    	receive_IDno = i;
    	receive_ID = FLEXCAN_BASE->MB[receive_IDno].ID;
    	plc_frame_function(receive_ID, receive_IDno, false, false);
    }

    if(firsttime)
    {
//	evmacaddress_0.evmacaddress = 47650673345893;
//	evstatusdisplay.EVSoC = 85;
//	evdcchargetargets.EVTargetCurrent = 47;
//	evdcchargetargets.EVTargetVoltage = 380;

	evsedcmaxlimit.EVSEEnergyToBeDelivered = 30000;
//	evsedcmaxlimit.EVSEMaxVoltage = 1000;
//	evsedcmaxlimit.EVSEMaxCurrent = 100;
//	evsedcmaxlimit.EVSEMaxPower = 30000;
	evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
	evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
	evsedcmaxlimit.EVSEMaxPower = MAX_POWER;

	evsedcregulationlimits.EVSECurrentRegulationTolerance = 4;
	evsedcregulationlimits.EVSEMinCurrent = 0;
	evsedcregulationlimits.EVSEMinVoltage = 200;
	evsedcregulationlimits.EVSEPeakCurrentRipple = 2;

	evsedatetime.EVSEDateTimeNow = 1688993258;

	evse_id.evseid = 0x01;

	evsedcstatus.EVSECurrentLimitAchieved = 0x00;
	evsedcstatus.EVSEVoltageLimitAchieved = 0x00;
	evsedcstatus.EVSEPowerLimitAchieved = 0x00;
	evsedcstatus.EVSEFreeService = 0x01;
//	if(auto_charge_flag)
//	{
	evsedcstatus.EVSEProcessingCA = 0x03;
	evsedcstatus.EVSEProcessingCC = 0x03;
	evsedcstatus.EVSEProcessingCPD = 0x03;
//	}
//	else
//	{
//		evsedcstatus.EVSEProcessingCA = 0x0;
//		evsedcstatus.EVSEProcessingCC = 0x0;
//		evsedcstatus.EVSEProcessingCPD = 0x0;
//	}
	evsedcstatus.EVSEIsolationStatus = 0x02;
	evsedcstatus.EVSEPresentCurrent = 0x00;
	evsedcstatus.EVSEPresentVoltage = 0x00;
	evsedcstatus.EVSEStatusCode = 0x00;

	evseplugstatus.EVSEControlPilotDutyCycle = 0x00;
	evseplugstatus.EVSEControlPilotState = 0x00;
	evseplugstatus.EVSEProximityPinState = 0x0f;

	chargeinfo.StateMachineState = 0x00;

	evsedcmaxlimit_1.EVSEEnergyToBeDelivered_1 = 30000;
//	evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
//	evsedcmaxlimit_1.EVSEMaxCurrent_1 = 100;
//	evsedcmaxlimit_1.EVSEMaxPower_1 = 30000;
	evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
	evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
	evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;

	evsedcregulationlimits_1.EVSECurrentRegulationTolerance_1 = 4;
	evsedcregulationlimits_1.EVSEMinCurrent_1 = 0;
	evsedcregulationlimits_1.EVSEMinVoltage_1 = 200;
	evsedcregulationlimits_1.EVSEPeakCurrentRipple_1 = 2;

	evsedatetime_1.EVSEDateTimeNow_1 = 1688993258;

	evse_id_1.evseid_1 = 0x01;

	evsedcstatus_1.EVSECurrentLimitAchieved_1 = 0x00;
	evsedcstatus_1.EVSEVoltageLimitAchieved_1 = 0x00;
	evsedcstatus_1.EVSEPowerLimitAchieved_1 = 0x00;
	evsedcstatus_1.EVSEFreeService_1 = 0x01;
//	if(auto_charge_flag)
//	{
	evsedcstatus_1.EVSEProcessingCA_1 = 0x03;
	evsedcstatus_1.EVSEProcessingCC_1 = 0x03;
	evsedcstatus_1.EVSEProcessingCPD_1 = 0x03;
//	}
//	else
//	{
//		evsedcstatus_1.EVSEProcessingCA_1 = 0x00;
//		evsedcstatus_1.EVSEProcessingCC_1 = 0x00;
//		evsedcstatus_1.EVSEProcessingCPD_1 = 0x00;
//	}
	evsedcstatus_1.EVSEIsolationStatus_1 = 0x02;
	evsedcstatus_1.EVSEPresentCurrent_1 = 0x00;
	evsedcstatus_1.EVSEPresentVoltage_1 = 0x00;
	evsedcstatus_1.EVSEStatusCode_1 = 0x00;

	evseplugstatus_1.EVSEControlPilotDutyCycle_1 = 0x00;
	evseplugstatus_1.EVSEControlPilotState_1 = 0x00;
	evseplugstatus_1.EVSEProximityPinState_1 = 0x0f;

	chargeinfo_1.StateMachineState_1 = 0x00;

	evsedcmaxlimit_2.EVSEEnergyToBeDelivered_2 = 30000;
	evsedcmaxlimit_2.EVSEMaxVoltage_2 = 1000;
	evsedcmaxlimit_2.EVSEMaxCurrent_2 = 100;
	evsedcmaxlimit_2.EVSEMaxPower_2 = 30000;

	evsedcregulationlimits_2.EVSECurrentRegulationTolerance_2 = 4;
	evsedcregulationlimits_2.EVSEMinCurrent_2 = 0;
	evsedcregulationlimits_2.EVSEMinVoltage_2 = 200;
	evsedcregulationlimits_2.EVSEPeakCurrentRipple_2 = 2;

	evsedatetime_2.EVSEDateTimeNow_2 = 1688993258;

	evse_id_2.evseid_2 = 0x01;

	evsedcstatus_2.EVSECurrentLimitAchieved_2 = 0x00;
	evsedcstatus_2.EVSEVoltageLimitAchieved_2 = 0x00;
	evsedcstatus_2.EVSEPowerLimitAchieved_2 = 0x00;
	evsedcstatus_2.EVSEFreeService_2 = 0x01;
	evsedcstatus_2.EVSEProcessingCA_2 = 0x00;
	evsedcstatus_2.EVSEProcessingCC_2 = 0x00;
	evsedcstatus_2.EVSEProcessingCPD_2 = 0x00;
	evsedcstatus_2.EVSEIsolationStatus_2 = 0x02;
	evsedcstatus_2.EVSEPresentCurrent_2 = 0x00;
	evsedcstatus_2.EVSEPresentVoltage_2 = 0x00;
	evsedcstatus_2.EVSEStatusCode_2 = 0x0c;

	evseplugstatus_2.EVSEControlPilotDutyCycle_2 = 0x00;
	evseplugstatus_2.EVSEControlPilotState_2 = 0x00;
	evseplugstatus_2.EVSEProximityPinState_2 = 0x0f;

	chargeinfo_2.StateMachineState_2 = 0x00;

	evsedcmaxlimit_3.EVSEEnergyToBeDelivered_3 = 30000;
	evsedcmaxlimit_3.EVSEMaxVoltage_3 = 1000;
	evsedcmaxlimit_3.EVSEMaxCurrent_3 = 100;
	evsedcmaxlimit_3.EVSEMaxPower_3 = 30000;

	evsedcregulationlimits_3.EVSECurrentRegulationTolerance_3 = 4;
	evsedcregulationlimits_3.EVSEMinCurrent_3 = 0;
	evsedcregulationlimits_3.EVSEMinVoltage_3 = 200;
	evsedcregulationlimits_3.EVSEPeakCurrentRipple_3 = 2;

	evsedatetime_3.EVSEDateTimeNow_3 = 1688993258;

	evse_id_3.evseid_3 = 0x01;

	evsedcstatus_3.EVSECurrentLimitAchieved_3 = 0x00;
	evsedcstatus_3.EVSEVoltageLimitAchieved_3 = 0x00;
	evsedcstatus_3.EVSEPowerLimitAchieved_3 = 0x00;
	evsedcstatus_3.EVSEFreeService_3 = 0x01;
	evsedcstatus_3.EVSEProcessingCA_3 = 0x00;
	evsedcstatus_3.EVSEProcessingCC_3 = 0x00;
	evsedcstatus_3.EVSEProcessingCPD_3 = 0x00;
	evsedcstatus_3.EVSEIsolationStatus_3 = 0x02;
	evsedcstatus_3.EVSEPresentCurrent_3 = 0x00;
	evsedcstatus_3.EVSEPresentVoltage_3 = 0x00;
	evsedcstatus_3.EVSEStatusCode_3 = 0x0c;

	evseplugstatus_3.EVSEControlPilotDutyCycle_3 = 0x00;
	evseplugstatus_3.EVSEControlPilotState_3 = 0x00;
	evseplugstatus_3.EVSEProximityPinState_3 = 0x0f;

	chargeinfo_3.StateMachineState_3 = 0x00;

	param[0] = 220.0;
	param[1] = 220.0;
	param[2] = 220.0;

	for(int i=0; i<50; i++)
	{
		for(int j=0; j<200; j++)
		{
			transaction_buffer[i][j] = 32;
			fault_buffer[i][j] = 32;
		}
	}
    }
}

void isolation_precharge_state_handle(uint8_t connector)
{
	if(1 == connector)
	{
		if(moduleType == Maxwell)
		{
			bootMaxwell[0] = BOOTON;
			if(chargeinfo.StateMachineState >= 0x02 && chargeinfo.StateMachineState <= 0x04)
			{
				maxwell_parameter[0].setcurrentlimit = (float)((float)(0) / (30.0 * countactivemodule));
				maxwell_parameter[0].setoutputvoltage = (float)(300);
			}
			else if(chargeinfo.StateMachineState == 0x05 && evdcmaxlimits.EVMaxVoltage < 1000 && evdcchargetargets.EVPreChargeVoltage <= evdcmaxlimits.EVMaxVoltage)
			{
				maxwell_parameter[0].setcurrentlimit = (float)((float)(evdcchargetargets.EVTargetCurrent) / (30.0 * countactivemodule));
				maxwell_parameter[0].setoutputvoltage = (float)(evdcchargetargets.EVPreChargeVoltage);
			}
			set_output_voltage_broadcast = false;
		}
		else if(moduleType == Belectriq)
		{
			maxwell_parameter_intragroup_broadcast[0].setboot = BOOTON;
			if(chargeinfo.StateMachineState >= 0x02 && chargeinfo.StateMachineState <= 0x04)
			{
				maxwell_parameter_intragroup_broadcast[0].setcurrentlimit = (float)((float)(0) / (30.0 * countactivemodule));
				maxwell_parameter_intragroup_broadcast[0].setoutputvoltage = (float)(300);
			}
			else if(chargeinfo.StateMachineState == 0x05 && evdcmaxlimits.EVMaxVoltage < 1000 && evdcchargetargets.EVPreChargeVoltage <= evdcmaxlimits.EVMaxVoltage)
			{
				maxwell_parameter_intragroup_broadcast[0].setcurrentlimit = (float)((float)(evdcchargetargets.EVTargetCurrent) / (30.0 * countactivemodule));
				maxwell_parameter_intragroup_broadcast[0].setoutputvoltage = (float)(evdcchargetargets.EVPreChargeVoltage);
			}
		}
		else
		{
			if(gunstatus != 3)
			{
			module_start_stop_broadcast.module_processing_message_flag = 0x0;
			for(uint8_t i=1; i<1+NO_OF_MODULES_PER_GUN*1; i++)
				module_start_stop_broadcast.module_processing_message_flag |= 0x01<<(i-1);
			module_start_stop_broadcast.module_start_stop = start;
			if(chargeinfo.StateMachineState >= 0x02 && chargeinfo.StateMachineState <= 0x04)
			{
				module_parameter_setting_broadcast.module_processing_message_flag = 0x0;
				for(uint8_t i=1; i<1+NO_OF_MODULES_PER_GUN*1; i++)
					module_parameter_setting_broadcast.module_processing_message_flag |= 0x01<<(i-1);
				module_parameter_setting_broadcast.charging_current = (float)((float)(0) / (countactivemodule));
				module_parameter_setting_broadcast.charging_voltage = (float)(300);
			}
			else if(chargeinfo.StateMachineState == 0x05/* && evdcmaxlimits.EVMaxVoltage < 1000 && evdcchargetargets.EVPreChargeVoltage <= evdcmaxlimits.EVMaxVoltage*/ && evdcchargetargets.EVPreChargeVoltage <= 1000)
			{
				module_parameter_setting_broadcast.module_processing_message_flag = 0x0;
				for(uint8_t i=1; i<1+NO_OF_MODULES_PER_GUN*1; i++)
					module_parameter_setting_broadcast.module_processing_message_flag |= 0x01<<(i-1);
				module_parameter_setting_broadcast.charging_current = (float)((float)(2) / (countactivemodule));
				module_parameter_setting_broadcast.charging_voltage = EV_INITIAL_PRECHARGE_V[0];
				if(EV_INITIAL_PRECHARGE_V[0] <= evdcchargetargets.EVPreChargeVoltage)
					EV_INITIAL_PRECHARGE_V[0]+=5.0;
			}
			}
			else
			{
				module_start_stop_broadcast.module_processing_message_flag = 0x0;
				for(uint8_t i=1; i<1+NO_OF_MODULES_PER_GUN*1; i++)
					module_start_stop_broadcast.module_processing_message_flag |= 0x01<<(i-1);
				module_start_stop_broadcast.module_start_stop = stop;
				if(chargeinfo.StateMachineState >= 0x02 && chargeinfo.StateMachineState <= 0x05)
				{
					module_parameter_setting_broadcast.module_processing_message_flag = 0x0;
					for(uint8_t i=1; i<1+NO_OF_MODULES_PER_GUN*1; i++)
						module_parameter_setting_broadcast.module_processing_message_flag |= 0x01<<(i-1);
					module_parameter_setting_broadcast.charging_current = (float)((float)(0) / (countactivemodule));
					module_parameter_setting_broadcast.charging_voltage = (float)(0);
				}
			}
		}
		float max = 0.0;
		for(uint8_t i=1; i<1+NO_OF_MODULES_PER_GUN*1; i++)
		{
			if(readoutputvoltage[i-1] >= max)
				max = readoutputvoltage[i-1];
		}
		evsedcstatus.EVSEPresentVoltage = (uint16_t)(max);
		if(chargeinfo.StateMachineState == 0x05/* && evdcmaxlimits.EVMaxVoltage < 1000 && evdcchargetargets.EVPreChargeVoltage <= evdcmaxlimits.EVMaxVoltage*/ && evdcchargetargets.EVPreChargeVoltage <= 1000)
			evsedcstatus.EVSEPresentVoltage = evdcchargetargets.EVPreChargeVoltage;
		if((fabs(evsedcstatus.EVSEPresentVoltage - 200.0) >= 100) && chargeinfo.StateMachineState == 0x05/* && evdcmaxlimits.EVMaxVoltage < 1000 && evdcchargetargets.EVPreChargeVoltage <= evdcmaxlimits.EVMaxVoltage*/ && evdcchargetargets.EVPreChargeVoltage <= 1000)
		{
			if(/*evsedcstatus.EVSEProcessingCA == 1 || */evsedcstatus.EVSEProcessingCA == 2)
			{
				evsedcstatus.EVSEProcessingCA = 0;
				counter_EVSEProcessingCA[0] = 0;
			}
			if(/*evsedcstatus.EVSEProcessingCPD == 1 || */evsedcstatus.EVSEProcessingCPD == 2)
			{
				evsedcstatus.EVSEProcessingCPD = 0;
				counter_EVSEProcessingCPD[0] = 0;
			}
			if(/*evsedcstatus.EVSEProcessingCC == 1 || */evsedcstatus.EVSEProcessingCC == 2)
			{
				evsedcstatus.EVSEProcessingCC = 0;
				counter_EVSEProcessingCC[0] = 0;
			}
		}
		if(chargeinfo.StateMachineState >= 0x02 && chargeinfo.StateMachineState <= 0x04)
			evsedcstatus.EVSEPresentCurrent = 0;
		else if(chargeinfo.StateMachineState == 0x05)
			evsedcstatus.EVSEPresentCurrent = evdcchargetargets.EVTargetCurrent;
		threshold_resistance[0] = evsedcstatus.EVSEPresentVoltage * 100;
		if(no_of_modules_alive[0]>0)
			countactivemodule = no_of_modules_alive[0];
//		evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//		evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT3;
//		evsedcmaxlimit.EVSEMaxPower = MAX_POWER3;

		if((chargeinfo_1.StateMachineState_1 <= 0x01 || chargeinfo_1.StateMachineState_1 >= 0x07) && !dcmetercommfailure && !plc_failure && !plc1_vehicle_error && !handlefaultoperation_1)
		{
			if(no_of_modules_alive[1]>0)
				countactivemodule2 = no_of_modules_alive[1];
		}
		else if((chargeinfo_1.StateMachineState_1 >= 0x02 && chargeinfo_1.StateMachineState_1 <= 0x06) && !dcmetercommfailure && !plc_failure && !plc1_vehicle_error && !handlefaultoperation_1)
		{
			//Turn OFF relay C3 and C6 if already turned ON
			if(1 == GPIO_PinRead(GPIO2, 20U))
			{
				GPIO_PinWrite(GPIO2, 20U, 0U);
				display("\n\rF16",5);
			}
//			if(no_of_modules_alive[1] > 0)
//			{
//			evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//			evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT3;
//			evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER3;

//			modulechangeover_var2++;
//			if(modulechangeover_var2>RAMP_TIME_MODULE_CHANGEOVER)
//			{
//				if(no_of_modules_alive[0] > 0 && countactivemodule>no_of_modules_alive[0] && countactivemodule<=MODULE_MAX_ADDRESS)
//					countactivemodule-=0.5;
//				if(no_of_modules_alive[1] > 0 && countactivemodule2>no_of_modules_alive[1] && countactivemodule2<=MODULE_MAX_ADDRESS)
//					countactivemodule2-=0.5;
//				modulechangeover_var2 = 0;
//			}
			if(no_of_modules_alive[0] > 0 && countactivemodule>no_of_modules_alive[0] && countactivemodule<=MODULE_MAX_ADDRESS)
				countactivemodule = no_of_modules_alive[0];
			if(no_of_modules_alive[1] > 0 && countactivemodule2>no_of_modules_alive[1] && countactivemodule2<=MODULE_MAX_ADDRESS)
				countactivemodule2 = no_of_modules_alive[1];
			if(countactivemodule < no_of_modules_alive[0])
				countactivemodule = no_of_modules_alive[0];
			if(countactivemodule2 < no_of_modules_alive[1])
				countactivemodule2 = no_of_modules_alive[1];
//			}
//			if(((readalarmstatus[0] != 0x00400000 && PowerLimitfaultDisable(0, 1) && readalarmstatus[0] != 0x00000000 && moduleFaultflag[0]) || PEMcommflag[0]) || ((readalarmstatus[1] != 0x00400000 && PowerLimitfaultDisable(1, 1) && readalarmstatus[1] != 0x00000000 && moduleFaultflag[1]) || PEMcommflag[1]))
//			{
			if(!CheckGunWiseModuleWorking(1) && rectifier_fault_detect_on)
			{
				if(evsedcstatus.EVSEStatusCode == 0x01)
					evsedcstatus.EVSEStatusCode = 0x02;
				display("\n\r1: stop other cond 1 ...\n\r", 28);
			}
		}
		else
		{
			if(no_of_modules_alive[0]>0)
				countactivemodule = no_of_modules_alive[0];
			if(evsedcstatus.EVSEStatusCode == 0x01)
				evsedcstatus.EVSEStatusCode = 0x02;
			display("\n\r1: stop other cond 2 ...\n\r", 28);
		}
	}
	else if(2 == connector)
	{
		if(moduleType == Maxwell)
		{
			bootMaxwell[1] = BOOTON;
			if(chargeinfo_1.StateMachineState_1 >= 2 && chargeinfo_1.StateMachineState_1<=4)
			{
				maxwell_parameter[1].setcurrentlimit = (float)((float)(0) / (30.0 * countactivemodule2));
				maxwell_parameter[1].setoutputvoltage = (float)(300);
			}
			else if(chargeinfo_1.StateMachineState_1==5 && evdcmaxlimits_1.EVMaxVoltage_1 < 1000 && evdcchargetargets_1.EVPreChargeVoltage_1 <= evdcmaxlimits_1.EVMaxVoltage_1)
			{
				maxwell_parameter[1].setcurrentlimit = (float)((float)(evdcchargetargets_1.EVTargetCurrent_1) / (30.0 * countactivemodule2));
				maxwell_parameter[1].setoutputvoltage = (float)(evdcchargetargets_1.EVPreChargeVoltage_1);
			}
			set_output_voltage_broadcast = false;
		}
		else if(moduleType == Belectriq)
		{
			maxwell_parameter_intragroup_broadcast[1].setboot = BOOTON;
			if(chargeinfo_1.StateMachineState_1 >= 2 && chargeinfo_1.StateMachineState_1<=4)
			{
				maxwell_parameter_intragroup_broadcast[1].setcurrentlimit = (float)((float)(0) / (30.0 * countactivemodule2));
				maxwell_parameter_intragroup_broadcast[1].setoutputvoltage = (float)(300);
			}
			else if(chargeinfo_1.StateMachineState_1==5 && evdcmaxlimits_1.EVMaxVoltage_1 < 1000 && evdcchargetargets_1.EVPreChargeVoltage_1 <= evdcmaxlimits_1.EVMaxVoltage_1)
			{
				maxwell_parameter_intragroup_broadcast[1].setcurrentlimit = (float)((float)(evdcchargetargets_1.EVTargetCurrent_1) / (30.0 * countactivemodule2));
				maxwell_parameter_intragroup_broadcast[1].setoutputvoltage = (float)(evdcchargetargets_1.EVPreChargeVoltage_1);
			}
		}
		else
		{
			if(gunstatus2 != 3)
			{
			module_start_stop_broadcast.module_processing_message_flag = 0x0;
			for(uint8_t i=1+NO_OF_MODULES_PER_GUN*1; i<1+NO_OF_MODULES_PER_GUN*2; i++)
				module_start_stop_broadcast.module_processing_message_flag |= 0x01<<(i-1);
			module_start_stop_broadcast.module_start_stop = start;
			if(chargeinfo_1.StateMachineState_1 >= 2 && chargeinfo_1.StateMachineState_1<=4)
			{
				module_parameter_setting_broadcast.module_processing_message_flag = 0x0;
				for(uint8_t i=1+NO_OF_MODULES_PER_GUN*1; i<1+NO_OF_MODULES_PER_GUN*2; i++)
					module_parameter_setting_broadcast.module_processing_message_flag |= 0x01<<(i-1);
				module_parameter_setting_broadcast.charging_current = (float)((float)(0) / (countactivemodule2));
				module_parameter_setting_broadcast.charging_voltage = (float)(300);
			}
			else if(chargeinfo_1.StateMachineState_1 == 0x05/* && evdcmaxlimits.EVMaxVoltage < 1000 && evdcchargetargets.EVPreChargeVoltage <= evdcmaxlimits.EVMaxVoltage*/ && evdcchargetargets_1.EVPreChargeVoltage_1 <= 1000)
			{
				module_parameter_setting_broadcast.module_processing_message_flag = 0x0;
				for(uint8_t i=1+NO_OF_MODULES_PER_GUN*1; i<1+NO_OF_MODULES_PER_GUN*2; i++)
					module_parameter_setting_broadcast.module_processing_message_flag |= 0x01<<(i-1);
				module_parameter_setting_broadcast.charging_current = (float)((float)(2) / (countactivemodule2));
				module_parameter_setting_broadcast.charging_voltage = EV_INITIAL_PRECHARGE_V[1];
				if(EV_INITIAL_PRECHARGE_V[1] <= evdcchargetargets_1.EVPreChargeVoltage_1)
					EV_INITIAL_PRECHARGE_V[1]+=5.0;
			}
			}
			else
			{
				module_start_stop_broadcast.module_processing_message_flag = 0x0;
				for(uint8_t i=1+NO_OF_MODULES_PER_GUN*1; i<1+NO_OF_MODULES_PER_GUN*2; i++)
					module_start_stop_broadcast.module_processing_message_flag |= 0x01<<(i-1);
				module_start_stop_broadcast.module_start_stop = stop;
				if(chargeinfo_1.StateMachineState_1 >= 2 && chargeinfo_1.StateMachineState_1<=5)
				{
					module_parameter_setting_broadcast.module_processing_message_flag = 0x0;
					for(uint8_t i=1+NO_OF_MODULES_PER_GUN*1; i<1+NO_OF_MODULES_PER_GUN*2; i++)
						module_parameter_setting_broadcast.module_processing_message_flag |= 0x01<<(i-1);
					module_parameter_setting_broadcast.charging_current = (float)((float)(0) / (countactivemodule2));
					module_parameter_setting_broadcast.charging_voltage = (float)(0);
				}
			}
		}
		float max = 0.0;
		for(uint8_t i=1+NO_OF_MODULES_PER_GUN*1; i<1+NO_OF_MODULES_PER_GUN*2; i++)
		{
			if(readoutputvoltage[i-1] >= max)
				max = readoutputvoltage[i-1];
		}
		evsedcstatus_1.EVSEPresentVoltage_1 = (uint16_t)(max);
		if(chargeinfo_1.StateMachineState_1 == 0x05/* && evdcmaxlimits.EVMaxVoltage < 1000 && evdcchargetargets.EVPreChargeVoltage <= evdcmaxlimits.EVMaxVoltage*/ && evdcchargetargets_1.EVPreChargeVoltage_1 <= 1000)
			evsedcstatus_1.EVSEPresentVoltage_1 = evdcchargetargets_1.EVPreChargeVoltage_1;
		if((fabs(evsedcstatus_1.EVSEPresentVoltage_1 - 200.0) >= 100) && chargeinfo_1.StateMachineState_1 == 0x05/* && evdcmaxlimits.EVMaxVoltage < 1000 && evdcchargetargets.EVPreChargeVoltage <= evdcmaxlimits.EVMaxVoltage*/ && evdcchargetargets_1.EVPreChargeVoltage_1 <= 1000)
		{
			if(/*evsedcstatus_1.EVSEProcessingCA_1 == 1 || */evsedcstatus_1.EVSEProcessingCA_1 == 2)
			{
				evsedcstatus_1.EVSEProcessingCA_1 = 0;
				counter_EVSEProcessingCA[1] = 0;
			}
			if(/*evsedcstatus_1.EVSEProcessingCPD_1 == 1 || */evsedcstatus_1.EVSEProcessingCPD_1 == 2)
			{
				evsedcstatus_1.EVSEProcessingCPD_1= 0;
				counter_EVSEProcessingCPD[1] = 0;
			}
			if(/*evsedcstatus_1.EVSEProcessingCC_1 == 1 || */evsedcstatus_1.EVSEProcessingCC_1 == 2)
			{
				evsedcstatus_1.EVSEProcessingCC_1 = 0;
				counter_EVSEProcessingCC[1] = 0;
			}
		}
		if(chargeinfo_1.StateMachineState_1 >= 0x02 && chargeinfo_1.StateMachineState_1 <= 0x04)
			evsedcstatus_1.EVSEPresentCurrent_1 = 0;
		else if(chargeinfo_1.StateMachineState_1 == 0x05)
			evsedcstatus_1.EVSEPresentCurrent_1 = evdcchargetargets_1.EVTargetCurrent_1;
		threshold_resistance[1] = evsedcstatus_1.EVSEPresentVoltage_1 * 100;
//		evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//		evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT3;
//		evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER3;
		if(no_of_modules_alive[1]>0)
			countactivemodule2 = no_of_modules_alive[1];

		if((chargeinfo.StateMachineState <= 0x01 || chargeinfo.StateMachineState >= 0x07) && !dc2metercommfailure && !plc2_failure && !plc2_vehicle_error && !handlefaultoperation_2)
		{
			if(no_of_modules_alive[0]>0)
				countactivemodule = no_of_modules_alive[0];
		}
		else if((chargeinfo.StateMachineState >= 0x02 && chargeinfo.StateMachineState <= 0x06) && !dc2metercommfailure && !plc2_failure && !plc2_vehicle_error && !handlefaultoperation_2)
		{
			//Turn OFF relay C3 and C6 if already turned ON
			if(1 == GPIO_PinRead(GPIO2, 20U))
			{
				GPIO_PinWrite(GPIO2, 20U, 0U);
				display("\n\rF17",5);
			}
//			if(no_of_modules_alive[0]>0)
//			{
//			evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//			evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT3;
//			evsedcmaxlimit.EVSEMaxPower = MAX_POWER3;

//			modulechangeover_var2++;
//			if(modulechangeover_var2>RAMP_TIME_MODULE_CHANGEOVER)
//			{
//				if(no_of_modules_alive[0] > 0 && countactivemodule>no_of_modules_alive[0] && countactivemodule<=MODULE_MAX_ADDRESS)
//					countactivemodule-=0.5;
//				if(no_of_modules_alive[1] > 0 && countactivemodule2>no_of_modules_alive[1] && countactivemodule2<=MODULE_MAX_ADDRESS)
//					countactivemodule2-=0.5;
//				modulechangeover_var2 = 0;
//			}
			if(no_of_modules_alive[0] > 0 && countactivemodule>no_of_modules_alive[0] && countactivemodule<=MODULE_MAX_ADDRESS)
				countactivemodule = no_of_modules_alive[0];
			if(no_of_modules_alive[1] > 0 && countactivemodule2>no_of_modules_alive[1] && countactivemodule2<=MODULE_MAX_ADDRESS)
				countactivemodule2 = no_of_modules_alive[1];
			if(countactivemodule < no_of_modules_alive[0])
				countactivemodule = no_of_modules_alive[0];
			if(countactivemodule2 < no_of_modules_alive[1])
				countactivemodule2 = no_of_modules_alive[1];
//			}
//			if(((readalarmstatus[0] != 0x00400000 && PowerLimitfaultDisable(0, 1) && readalarmstatus[0] != 0x00000000 && moduleFaultflag[0]) || PEMcommflag[0]) || ((readalarmstatus[1] != 0x00400000 && PowerLimitfaultDisable(1, 1) && readalarmstatus[1] != 0x00000000 && moduleFaultflag[1]) || PEMcommflag[1]))
//			{
			if(!CheckGunWiseModuleWorking(2) && rectifier_fault_detect_on)
			{
				if(evsedcstatus_1.EVSEStatusCode_1 == 0x01)
					evsedcstatus_1.EVSEStatusCode_1 = 0x02;
				display("\n\r2: stop other cond 1 ...\n\r", 28);
			}
		}
		else
		{
			if(no_of_modules_alive[1]>0)
				countactivemodule2 = no_of_modules_alive[1];
			if(evsedcstatus_1.EVSEStatusCode_1 == 0x01)
				evsedcstatus_1.EVSEStatusCode_1 = 0x02;
			display("\n\r2: stop other cond 2 ...\n\r", 28);
		}
	}
}

void setMaxVIP(uint8_t connector)
{
	if(1 == connector)
	{
//		set_MAX_ratings();

//		evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//		evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT3;
//		evsedcmaxlimit.EVSEMaxPower = MAX_POWER3;
		if(chargeinfo_1.StateMachineState_1 == 0x06)
		{
//			if(!demandAbove25[1])
//			{
//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT3;
//				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER3;
//			}
//			else
//			{
//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT3;
//				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER3;
//			}
//			if(chargeinfo.StateMachineState>=2 && chargeinfo.StateMachineState<=6)
//			{
//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//			}
//			else
//			{
//				if(/*(readalarmstatus[0] == 0x00000000 || PowerLimitfaultDisable(0, 0)) && !PEMcommflag[0] && (readalarmstatus[1] == 0x00000000 || PowerLimitfaultDisable(1, 0)) && !PEMcommflag[1] && */(!(chargeinfo.StateMachineState>=2 && chargeinfo.StateMachineState<=6)) && demandAbove25[1] && (countactivemodule2 == 2 * NO_OF_MODULES_PER_GUN))
//				{
//					evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//					evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT3;
//					evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER3;
//				}
//				else
//				{
//					evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//					evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//					evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//				}
//			}
//			if(((readalarmstatus[0] == 0x00000000 || PowerLimitfaultDisable(0, 0)) && !PEMcommflag[0] && ((readalarmstatus[1] != 0x00400000 && PowerLimitfaultDisable(1, 1) && readalarmstatus[1] != 0x00000000) || PEMcommflag[1])) || ((readalarmstatus[1] == 0x00000000 || PowerLimitfaultDisable(1, 0)) && !PEMcommflag[1] && ((readalarmstatus[0] != 0x00400000 && PowerLimitfaultDisable(0, 1) && readalarmstatus[0] != 0x00000000) || PEMcommflag[0])))
//			{
			if(!CheckGunWiseModuleWorking(1) && rectifier_fault_detect_on)
			{
				if(chargeinfo.StateMachineState <= 0x01 && evsedcstatus.EVSEStatusCode != 0x01)
				{
					evsedcstatus.EVSEStatusCode = 0x00;
					if(gunstatus_display != 19)
					{
						gunstatus_display = 23;							//Unavailable
						if(session_end_reason[0] == 30)
							session_end_reason[0] = 23;
					}
//					if(0 == GPIO_PinRead(GPIO2, 27))
//						GPIO_PinWrite(GPIO2, 27, 1);
				}
				else
				{
					evsedcstatus.EVSEStatusCode = 0x02;
					display("\n\rstop other cond 3 ...\n\r", 25);
				}
			}
		}
	}
	else if(2 == connector)
	{
//		set_MAX_ratings();
//		evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//		evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT3;
//		evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER3;
		if(chargeinfo.StateMachineState == 0x06)
		{
//			if(!demandAbove25[0])
//			{
//				evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//				evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT3;
//				evsedcmaxlimit.EVSEMaxPower = MAX_POWER3;
//			}
//			else
//			{
//				evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//				evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT3;
//				evsedcmaxlimit.EVSEMaxPower = MAX_POWER3;
//			}
//			if(chargeinfo_1.StateMachineState_1>=2 && chargeinfo_1.StateMachineState_1<=6)
//			{
//				evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//				evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//				evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//			}
//			else
//			{
//				if(/*(readalarmstatus[0] == 0x00000000 || PowerLimitfaultDisable(0, 0)) && !PEMcommflag[0] && (readalarmstatus[1] == 0x00000000 || PowerLimitfaultDisable(1, 0)) && !PEMcommflag[1] && */(!(chargeinfo_1.StateMachineState_1>=2 && chargeinfo_1.StateMachineState_1<=6)) && demandAbove25[0] && (countactivemodule == 2 * NO_OF_MODULES_PER_GUN))
//				{
//					evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//					evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT3;
//					evsedcmaxlimit.EVSEMaxPower = MAX_POWER3;
//				}
//				else
//				{
//					evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//					evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//					evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//				}
//			}
//			if(((readalarmstatus[0] == 0x00000000 || PowerLimitfaultDisable(0, 0)) && !PEMcommflag[0] && ((readalarmstatus[1] != 0x00400000 && PowerLimitfaultDisable(1, 1) && readalarmstatus[1] != 0x00000000) || PEMcommflag[1])) || ((readalarmstatus[1] == 0x00000000 || PowerLimitfaultDisable(1, 0)) && !PEMcommflag[1] && ((readalarmstatus[0] != 0x00400000 && PowerLimitfaultDisable(0, 1) && readalarmstatus[0] != 0x00000000) || PEMcommflag[0])))
//			{
			if(!CheckGunWiseModuleWorking(2) && rectifier_fault_detect_on)
			{
				if(chargeinfo_1.StateMachineState_1 <= 0x01 && evsedcstatus_1.EVSEStatusCode_1 != 0x01)
				{
					evsedcstatus_1.EVSEStatusCode_1 = 0x00;
					if(gunstatus2_display != 19)
					{
						gunstatus2_display = 23;							//Unavialable
						if(session_end_reason[1] == 30)
							session_end_reason[1] = 23;
					}
//					if(0 == GPIO_PinRead(GPIO2, 28))
//						GPIO_PinWrite(GPIO2, 28, 1);
				}
				else
					evsedcstatus_1.EVSEStatusCode_1 = 0x02;
			}
		}
	}
}

void chargingState()
{
	if((chargeinfo.StateMachineState <= 0x01 || chargeinfo.StateMachineState >= 0x07) && (chargeinfo_1.StateMachineState_1 <= 0x01 || chargeinfo_1.StateMachineState_1 >= 0x07))
	{
//		boot[0] = 0x00010000;
//		boot[1] = 0x00010000;
		if(moduleType == Tonhe)
		{
//			module_start_stop_broadcast.module_start_stop = stop;
			module_start_stop_broadcast.module_processing_message_flag = 0x0;
			for(uint8_t i=1; i<1+MODULE_MAX_ADDRESS; i++)
				module_start_stop_broadcast.module_processing_message_flag |= 0x01<<(i-1);
			module_start_stop_broadcast.module_start_stop = stop;
//			for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//				start_stop_over_undervoltage_Sett[j-1].module_start_stop = stop;
//			if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
//				messageType = PTP;
		}
		else
		{
//			maxwell_parameter_broadcast.setboot = SHUTDOWN;
			if(moduleType == Maxwell)
			{
			for(int j=1; j<=MODULE_MAX_ADDRESS; j++)
				bootMaxwell[j-1] = SHUTDOWN;
			}
			else
			{
				for(int j=1; j<=no_of_guns; j++)
					maxwell_parameter_intragroup_broadcast[j-1].setboot = SHUTDOWN;
			}
		}
	}
	if(chargeinfo.StateMachineState == 0x00)
	{
//		if((evsedcstatus.EVSEStatusCode == 0x02 || evsedcstatus.EVSEStatusCode == 0x05)/* && (plc_status[7] == 0 || plc_status[8] == 0 || plc_status[9] == 0 || plc_status[10] == 0 || plc_status[11] == 0 || plc_status[12] == 0)*/)
//			evsedcstatus.EVSEStatusCode = 0x00;
		plc_state[0] = 1;
		chargingscalingfactor = 1.0;
		plc_status[1] = 1;plc_status[2] = 1;plc_status[3] = 1;plc_status[4] = 1;
		plc_status[5] = 1;plc_status[6] = 1;plc_status[7] = 1;plc_status[8] = 1;
		plc_status[9] = 1;plc_status[10] = 1;plc_status[11] = 1;plc_status[12] = 1;
		overcurrent[0] = 0;
		undervoltage[0] = 0;
//		rfid_auth_flag_onetime_update = 0;
		if(evdisconnect_reset_flag[0] == 0 && unlock_connector_flag[0] == 0)
			gunstatus_display_finished_timeout=0;
//		chargingMode = 0;
		finalEnergy = param[12];
		SessionEnergyConsumption = finalEnergy - initialEnergy;
//		initialEnergy = param[12];
		StartSOC = initialSOC;
		EndSOC = finalSOC;
		charginginitialSOC = 0;
		RFID_REMOTE_STOP_FLAG[0] = 0;
		if(sudden_drop_flag[0])
			sudden_drop_flag[0] = false;
//		EV_INITIAL_PRECHARGE_V[0] = 200;
//		if(auto_charge_flag && autocharge_gun_command == 3)
//		{
//			autocharge_gun_command = 0;
//			delay37Completed = false;
//			delay14flag = false;
//			autocharge_macid = 0;
//			autocharge_authorize_mac_flag = 0;
//		}
//		if(auto_charge_flag && reset_autocharge_gun_command_flag == 1 && autocharge_gun_command == 2)
//		{
//			autocharge_gun_command = 0;
//			autocharge_macid = 0;
//			reset_autocharge_gun_command_flag = 0;
//		}
//		if(chargeinfo_1.StateMachineState_1 == 0x00)
//		{
//			if(1 == GPIO_PinRead(GPIO2, 22U))
//				GPIO_PinWrite(GPIO2, 22U, 0U);
//			PEMComm = 0;
//		}
		//Turn off C1 & C4 if already ON
		if(1 == GPIO_PinRead(GPIO2, 19U))
		{
			GPIO_PinWrite(GPIO2, 19U, 0U);
			display("\n\rF18",5);
		}
//		if((chargeinfo_1.StateMachineState_1 == 0x05 || chargeinfo_1.StateMachineState_1 == 0x06) && !dc2metercommfailure && !plc2_failure && !plc2_vehicle_error)
//		{
////			if((readalarmstatus[0] != 0x00400000 && readalarmstatus[0] != 0x00000000) || PEMcommflag[0] || (readalarmstatus[1] != 0x00400000 && readalarmstatus[1] != 0x00000000) || PEMcommflag[1])
////				countactivemodule2=1;
////			else
////				countactivemodule2=2;
////			countactivemodule=1;
////			gunstatus = 0;
//			if((readalarmstatus[0] == 0x00400000 || readalarmstatus[0] == 0x00000000) && !PEMcommflag[0] && (readalarmstatus[1] == 0x00400000 || readalarmstatus[1] == 0x00000000) && !PEMcommflag[1])
//			{
//				C3C6TURNONDELAY++;
//				if(C3C6TURNONDELAY>5)
//				{
//					//Turn ON C3 and C6 if already OFF
//					if(0 == GPIO_PinRead(GPIO2, 20U))
//						GPIO_PinWrite(GPIO2, 20U, 1U);
//					C3C6TURNONDELAY = 0;
//				}
//			}
//		}
//		if(evsedcstatus.EVSEStatusCode != 0x01 && (gun_command == 0 || gun_command == 3 || plug_n_play))
//		{
////			gunstatus = 0;
//			counter_evdisconnect[0] = 0;
//			evdisconnect_reset_flag[0] = 0;
//			if(counter_gunstatus_0[0] >= 5)
//			{
//				if(gunstatus != 0)
//				{
//				SNVS_HP_RTC_GetDatetime(SNVS_PERIPHERAL, &date_time);
//				stop_time[0].year = date_time.year;
//				stop_time[0].month = date_time.month;
//				stop_time[0].day = date_time.day;
//				stop_time[0].hour = date_time.hour;
//				stop_time[0].minute = date_time.minute;
//				stop_time[0].second = date_time.second;
//				if(auto_charge_flag)
//				{
//					autocharge_gun_command = 3;
////					autocharge_macid = 0;
//					if(!dual_gun_simultaneous_charging_flag[1])
//					{
//						autocharge_authorize_mac_flag = 0;
//						autocharge_macid = 0;
//					}
//					evsedcstatus.EVSEProcessingCA = 0x03;
//					evsedcstatus.EVSEProcessingCC = 0x03;
//					evsedcstatus.EVSEProcessingCPD = 0x03;
//				}
//				}
////				if(gunstatus == 5)
//					gunstatus = 0;
//				counter_gunstatus_0[0] = 0;
//
////				qrcode_macid_reset(1);
//
//			}
//			else
//			{
//				counter_gunstatus_0[0]++;
//			}
//		}
//		plc1_vehicle_error = 0;
//		evsedcstatus.EVSEStatusCode = 0x01;
//				if(evsedcstatus.EVSEStatusCode == 0x02 || evsedcstatus.EVSEStatusCode == 0x05 || evsedcstatus.EVSEStatusCode == 0x00)
//					evsedcstatus.EVSEStatusCode = 0x00;
//				else
//					evsedcstatus.EVSEStatusCode = 0x0C;
		if(evsedcstatus.EVSEStatusCode == 0x01)
		{
			if(((gunstatus>0 && gunstatus != 3) || (auto_charge_flag && gunstatus != 3)) && ((gun_command>0 && gun_command != 3) || (auto_charge_flag && gun_command != 3)) && (!GPIO_PinRead(GPIO2, 1)))
			{
				if(counter_evdisconnect[0] >= MAX_RETRY_CYCLES)
				{
					display("\n\rV-ERROR5\n\r", 12);
					plc1_vehicle_error = 1;
					if(plc1_vehicle_error)
						gunstatus = 3;
				evsedcstatus.EVSEStatusCode = 0x2;
				counter_evdisconnect[0] = 0;
				evdisconnect_reset_flag[0] = 0;
				session_end_reason[0] = 26;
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

//				qrcode_macid_reset(1);

				}
				else
				{
				if(evdisconnect_reset_flag[0] == 1)
				{
//					counter_evdisconnect[0]++;
					if(gunstatus_display_finished_timeout != PLC_RESET_COUNTER)
					{
						gunstatus_display_finished_timeout = PLC_RESET_COUNTER;
						display("EVDIS: ", 7);
						displaydecimaldata8bit(&counter_evdisconnect[0], 1);
						display("\n\r", 2);
						counter_evdisconnect[0]++;
					}
				}
				}
			}
//			if(gun_command == 0)
//			{
//				evsedcstatus.EVSEStatusCode = 0x0;
//				counter_evdisconnect[0] = 0;
//				evdisconnect_reset_flag[0] = 0;
//			}
		}
//				if(evsedcstatus.EVSEStatusCode == 0x02 || evsedcstatus.EVSEStatusCode == 0x05)
//					evsedcstatus.EVSEStatusCode = 0x00;
				if(no_of_modules_alive[0]>0)
					countactivemodule = no_of_modules_alive[0];
//		plc1_vehicle_error = 0;
		setMaxVIP(1);
		evsedcstatus.EVSEPresentCurrent = 0x00;
		evsedcstatus.EVSEPresentVoltage = 0x00;
		if(/*(pluggedINCounter>=50 && evdisconnect_reset_flag[0] != 0) || */(chargeinfo.ControlPilotState == 0/* || chargeinfo.ControlPilotState == 14 || chargeinfo.ControlPilotState == 15*/) && pluggedINCounter>=4)
		{
//			pluggedIN = 0;
//			if(!plc1_vehicle_error || (chargeinfo.ControlPilotState != 14 && chargeinfo.ControlPilotState != 15))
//				pluggedIN = 0;
			pluggedINCounter = 0;
			charging_flag[0] = 0;
			rfid_auth_flag_onetime_update = 0;
			unplug_delay_display[0] = 1;
			if(evsedcstatus.EVSEStatusCode == 0x01)
			{
				if(((gunstatus>0 && gunstatus != 3) || (auto_charge_flag && gunstatus != 3)) && ((gun_command>0 && gun_command != 3) || (auto_charge_flag && gun_command != 3)) && (!GPIO_PinRead(GPIO2, 1)))
				{
					display("\n\rV-ERROR6\n\r", 12);
					plc1_vehicle_error = 1;
					if(plc1_vehicle_error)
						gunstatus = 3;
				evsedcstatus.EVSEStatusCode = 0x2;
				counter_evdisconnect[0] = 0;
				evdisconnect_reset_flag[0] = 0;
				session_end_reason[0] = 26;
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

//				qrcode_macid_reset(1);

				}
			}
			else
			{
				if((gunstatus>0 && gunstatus != 3) && (!GPIO_PinRead(GPIO2, 1)))
				{
					display("\n\rV-ERROR6\n\r", 12);
					plc1_vehicle_error = 1;
					if(plc1_vehicle_error)
						gunstatus = 3;
				counter_evdisconnect[0] = 0;
				evdisconnect_reset_flag[0] = 0;
				session_end_reason[0] = 26;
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

//				qrcode_macid_reset(1);

				}
			}
//			if((!plc1_vehicle_error && chargeinfo.ControlPilotState != 14 && chargeinfo.ControlPilotState != 15) || plug_n_play)
//			{
				pluggedIN = 0;
				if(auto_charge_flag)
					pluggedIN = pluggedIN && commissioning_var[0];
//			}
		}
//		else if((pluggedINCounter>=10 && evdisconnect_reset_flag[0] == 0) || (chargeinfo.ControlPilotState == 0 && pluggedINCounter>=2))
//		{
//			pluggedIN = 0;
//			pluggedINCounter = 0;
//			charging_flag[0] = 0;
//			rfid_auth_flag_onetime_update = 0;
//			unplug_delay_display[0] = 1;
//			if(evsedcstatus.EVSEStatusCode == 0x01)
//			{
//				if(gunstatus != 3 && gun_command != 3)
//				{
//					display("\n\rV-ERROR6\n\r", 12);
//				gunstatus = 3;
//				plc1_vehicle_error = 1;
//				evsedcstatus.EVSEStatusCode = 0x5;
//				counter_evdisconnect[0] = 0;
//				evdisconnect_reset_flag[0] = 0;
//				session_end_reason[0] = 26;
//				SNVS_HP_RTC_GetDatetime(SNVS_PERIPHERAL, &date_time);
//				stop_time[0].year = date_time.year;
//				stop_time[0].month = date_time.month;
//				stop_time[0].day = date_time.day;
//				stop_time[0].hour = date_time.hour;
//				stop_time[0].minute = date_time.minute;
//				stop_time[0].second = date_time.second;
//				}
//			}
//		}
		else if(chargeinfo.ControlPilotState == 1 || chargeinfo.ControlPilotState == 2 || chargeinfo.ControlPilotState == 3)
		{
			display("\n\rCP: ", 6);
			displaydecimaldata8bit(&pluggedINCounter, 1);
			display("\n\r", 2);
			pluggedINCounter = 0;
		}
//		else if(chargeinfo.ControlPilotState == 0 && pluggedINCounter>=2)
//		{
//
//		}
//		else if(pluggedINCounter>=5)
//		{
//			unplug_delay_display[0] = 1;
//			pluggedINCounter++;
//		}
		else
		{
//			if(pluggedIN)
//				pluggedINCounter = 0;
//			else
				pluggedINCounter++;
		}
//		LPUART_WriteBlocking(LPUART1_PERIPHERAL, "\nNS\n", 4);
//		evsedcstatus.EVSEProcessingCA = 0x03;
//		evsedcstatus.EVSEProcessingCC = 0x03;
//		evsedcstatus.EVSEProcessingCPD = 0x03;
		display("DISCONNECTED\n\r", 14);
	}
	else if(chargeinfo.StateMachineState == 0x01)	//Init - plugged in
	{
//		if((evsedcstatus.EVSEStatusCode == 0x02 || evsedcstatus.EVSEStatusCode == 0x05)/* && (plc_status[7] == 0 || plc_status[8] == 0 || plc_status[9] == 0 || plc_status[10] == 0 || plc_status[11] == 0 || plc_status[12] == 0)*/)
//			evsedcstatus.EVSEStatusCode = 0x00;
		plc_state[0] = 1;
		chargingscalingfactor = 1.0;
		plc_status[1] = 0;plc_status[2] = 1;plc_status[3] = 1;plc_status[4] = 1;
		plc_status[5] = 1;plc_status[6] = 1;plc_status[7] = 1;plc_status[8] = 1;
		plc_status[9] = 1;plc_status[10] = 1;plc_status[11] = 1;plc_status[12] = 1;
//		delay40Completed = false;
//		delay17flag = false;
//		startenergycounterflag[0] = 0;
//		energy_calc_on_meterfault[0] = 1;
//		energycounter[0] = 0;
		overcurrent[0] = 0;
		undervoltage[0] = 0;
//		EV_INITIAL_PRECHARGE_V[0] = 200;
//		if(auto_charge_flag && (txn_status == 6 || txn_status == 12))
//		{
//		if(evsedcstatus.EVSEProcessingCA == 3)
//			evsedcstatus.EVSEProcessingCA = 0x01;
//		if(evsedcstatus.EVSEProcessingCC == 3)
//			evsedcstatus.EVSEProcessingCC = 0x01;
//		if(evsedcstatus.EVSEProcessingCPD == 3)
//			evsedcstatus.EVSEProcessingCPD = 0x01;
//		}
//		if(evsedcstatus.EVSEStatusCode != 0x01 && (gun_command == 0 || gun_command == 3 || plug_n_play))
//		{
////			rfid_auth_flag_onetime_update = 0;
//			charging_flag[0] = 0;
//			SessionEnergyConsumption = finalEnergy - initialEnergy;
////		initialEnergy = param[12];
//			StartSOC = initialSOC;
//			EndSOC = finalSOC;
//			charginginitialSOC = 0;
////			gunstatus = 0;
//			counter_evdisconnect[0] = 0;
//			evdisconnect_reset_flag[0] = 0;
//			if(counter_gunstatus_0[0] >= 5)
//			{
//				if(gunstatus != 0)
//				{
//				SNVS_HP_RTC_GetDatetime(SNVS_PERIPHERAL, &date_time);
//				stop_time[0].year = date_time.year;
//				stop_time[0].month = date_time.month;
//				stop_time[0].day = date_time.day;
//				stop_time[0].hour = date_time.hour;
//				stop_time[0].minute = date_time.minute;
//				stop_time[0].second = date_time.second;
//				if(auto_charge_flag)
//				{
//					autocharge_gun_command = 3;
////					autocharge_macid = 0;
//					if(!dual_gun_simultaneous_charging_flag[1])
//					{
//						autocharge_authorize_mac_flag = 0;
//						autocharge_macid = 0;
//					}
//					evsedcstatus.EVSEProcessingCA = 0x03;
//					evsedcstatus.EVSEProcessingCC = 0x03;
//					evsedcstatus.EVSEProcessingCPD = 0x03;
//				}
//				}
////				if(gunstatus == 5)
//					gunstatus = 0;
//				counter_gunstatus_0[0] = 0;
//
////				qrcode_macid_reset(1);
//
//			}
//			else
//			{
//				counter_gunstatus_0[0]++;
//			}
////			plc1_vehicle_error = 0;
//		}
//		if(evsedcstatus.EVSEStatusCode == 0x01 && gun_command == 0)
//		{
//			evsedcstatus.EVSEStatusCode = 0x0;
//			counter_evdisconnect[0] = 0;
//			evdisconnect_reset_flag[0] = 0;
////			session_end_reason[0] = 26;
//		}
		delay22flag = false;
		delay45Completed = false;
//		if(charginginitiateflag == 0x01)
//		{
//			gunstatus_display_finished_timeout=10;
//			charginginitiateflag = 0x00;
//			plcresetongunconnectionflag[0] = false;
//			unplug_delay_display[0] = 0;
//		}
//		if(!charginginitiateflag && plcresetongunconnectionflag[0])
//		{
			unplug_delay_display[0] = 1;
			if(!ENERGY_EFFICIENT_FLAG)
			{
				if(ACCONTACTORFIRSTTIMEON)
					pluggedIN = 1;
				else
					pluggedIN = 0;
			}
			else
			{
				pluggedIN = 1;
			}
			if(auto_charge_flag)
				pluggedIN = pluggedIN && commissioning_var[0];
//		}
		if(sudden_drop_flag[0])
			sudden_drop_flag[0] = false;
//		if(0 == GPIO_PinRead(GPIO2, 22U))
//			GPIO_PinWrite(GPIO2, 22U, 1U);
//		PEMComm = 1;
//		gunstatus = 0;
//		if(evsedcstatus.EVSEStatusCode == 0x02 || evsedcstatus.EVSEStatusCode == 0x05)
//			evsedcstatus.EVSEStatusCode = 0x00;
		if(no_of_modules_alive[0]>0)
			countactivemodule = no_of_modules_alive[0];
//		plc1_vehicle_error = 0;
//		gunstatus_display_finished_timeout=0;
		RFID_REMOTE_STOP_FLAG[0] = 0;

//		qrcode_macid[0] = evmacaddress_0.evmacaddress;
//		if(0 != qrcode_macid[0])
//			qrcode_macid_received_flag[0] = 1;

		if(auto_charge_flag && autocharge_gun_command == 1)
		{
			autocharge_macid = evmacaddress_0.evmacaddress;
			if(autocharge_macid != 0)
			{
				display("\n\rMAC_REC\n\r", 11);
				autocharge_authorize_mac_flag = 1;
				autocharge_gun_command = 2;
				dual_gun_simultaneous_charging_flag[0] = 1;
			}
		}
//		if(evsedcstatus.EVSEStatusCode == 0x02 || evsedcstatus.EVSEStatusCode == 0x05)
//			evsedcstatus.EVSEStatusCode = 0x00;
		setMaxVIP(1);

		if(txn_status == 4 || txn_status == 6 || txn_status == 12)
		{
		if(moduleType == Tonhe)
		{
//			module_start_stop_broadcast.module_start_stop = stop;
			module_start_stop_broadcast.module_processing_message_flag = 0x0;
			for(uint8_t i=1; i<1+NO_OF_MODULES_PER_GUN*1; i++)
				module_start_stop_broadcast.module_processing_message_flag |= 0x01<<(i-1);
			module_start_stop_broadcast.module_start_stop = stop;
//			for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//				start_stop_over_undervoltage_Sett[j-1].module_start_stop = stop;
//			if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
//				messageType = PTP;
		}
		else
		{
//			maxwell_parameter_broadcast.setboot = SHUTDOWN;
			if(moduleType == Maxwell)
			{
//			for(int j=1; j<=MODULE_MAX_ADDRESS; j++)
				bootMaxwell[0] = SHUTDOWN;
			}
			else
			{
//				for(int j=1; j<=no_of_guns; j++)
					maxwell_parameter_intragroup_broadcast[0].setboot = SHUTDOWN;
			}
		}
		}
//		if(chargeinfo_1.StateMachineState_1 != 0x06 && chargeinfo_1.StateMachineState_1 != 0x05 && !dcmetercommfailure && !plc_failure && !plc1_vehicle_error)
//		{
//			if(readalarmstatus[0] == 0x00400000 && !PEMcommflag[0] && readalarmstatus[1] == 0x00400000 && !PEMcommflag[1])
//			{
////				LPUART_WriteBlocking(debuggingLPUART, "NR31\n", 4);
////				evsedcmaxlimit.EVSEMaxVoltage = 1000;
////				evsedcmaxlimit.EVSEMaxCurrent = 100;
////				evsedcmaxlimit.EVSEMaxPower = 30000;
//				evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//				evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//				evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//			}
//			if((readalarmstatus[0] == 0x00400000 && !PEMcommflag[0] && ((readalarmstatus[1] != 0x00400000 && PowerLimitfaultDisable(1, 1) && readalarmstatus[1] != 0x00000000) || PEMcommflag[1])) || (readalarmstatus[1] == 0x00400000 && !PEMcommflag[1] && ((readalarmstatus[0] != 0x00400000 && PowerLimitfaultDisable(0, 1) && readalarmstatus[0] != 0x00000000) || PEMcommflag[0])))
//			{
////				LPUART_WriteBlocking(debuggingLPUART, "NR32\n", 4);
////				evsedcmaxlimit.EVSEMaxVoltage = 1000;
////				evsedcmaxlimit.EVSEMaxCurrent = 100;
////				evsedcmaxlimit.EVSEMaxPower = 30000;
//				evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//				evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//				evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//			}
//		}
//		else if((chargeinfo_1.StateMachineState_1 == 0x06 || chargeinfo_1.StateMachineState_1 == 0x05) && !dcmetercommfailure && !plc_failure && !plc1_vehicle_error)
//		{
//			if((readalarmstatus[0] == 0x00000000 || PowerLimitfaultDisable(0, 0)) && !PEMcommflag[0] && (readalarmstatus[1] == 0x00000000 || PowerLimitfaultDisable(1, 0)) && !PEMcommflag[1])
//			{
////				LPUART_WriteBlocking(debuggingLPUART, "NR33\n", 4);
////				evsedcmaxlimit.EVSEMaxVoltage = 1000;
////				evsedcmaxlimit.EVSEMaxCurrent = 100;
////				evsedcmaxlimit.EVSEMaxPower = 30000;
////				evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
////				evsedcmaxlimit_1.EVSEMaxCurrent_1 = 200;
////				evsedcmaxlimit_1.EVSEMaxPower_1 = 60000;
//				evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//				evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//				evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT3;
//				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER3;
//			}
//			else
//			{
//				//				evsedcmaxlimit.EVSEMaxVoltage = 1000;
//				//				evsedcmaxlimit.EVSEMaxCurrent = 100;
//				//				evsedcmaxlimit.EVSEMaxPower = 30000;
//				//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
//				//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = 100;
//				//				evsedcmaxlimit_1.EVSEMaxPower_1 = 30000;
//				evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//				evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//				evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//			}
//			if(((readalarmstatus[0] == 0x00000000 || PowerLimitfaultDisable(0, 0)) && !PEMcommflag[0] && ((readalarmstatus[1] != 0x00400000 && PowerLimitfaultDisable(1, 1) && readalarmstatus[1] != 0x00000000) || PEMcommflag[1])) || ((readalarmstatus[1] == 0x00000000 || PowerLimitfaultDisable(1, 0)) && !PEMcommflag[1] && ((readalarmstatus[0] != 0x00400000 && PowerLimitfaultDisable(0, 1) && readalarmstatus[0] != 0x00000000) || PEMcommflag[0])))
//			{
////				LPUART_WriteBlocking(debuggingLPUART, "NR34\n", 4);
//				evsedcstatus.EVSEStatusCode = 0x00;
////				gunstatus_display = 13;									//Unavailable
//								gunstatus_display = 23;							//Unavailable
//			}
//		}
		evsedcstatus.EVSEPresentCurrent = 0x00;
		evsedcstatus.EVSEPresentVoltage = 0x00;
		pluggedINCounter = 0;
//		if(ACCONTACTORFIRSTTIMEON)
//			pluggedIN = 1;
//		else
//			pluggedIN = 0;
//		LPUART_WriteBlocking(LPUART1_PERIPHERAL, "\nINIT\n", 6);
		display("CONNECTED\n\r", 11);
	}
	else if(chargeinfo.StateMachineState == 0x02)
	{
		plc_status[1] = 0;plc_status[2] = 0;plc_status[3] = 1;plc_status[4] = 1;
		plc_status[5] = 1;plc_status[6] = 1;plc_status[7] = 1;plc_status[8] = 1;
		plc_status[9] = 1;plc_status[10] = 1;plc_status[11] = 1;plc_status[12] = 1;
		if(gunstatus == 0 && (gun_command == 1 || gun_command == 2/* || (auto_charge_flag && gun_command != 3)*/))
			gunstatus = 1;
		if(no_of_modules_alive[0]>0)
			countactivemodule = no_of_modules_alive[0];
//		plc1_vehicle_error = 0;
		showGUNsummaryonceflag[0] = 0;

//		qrcode_macid[0] = evmacaddress_0.evmacaddress;
//		if(0 != qrcode_macid[0])
//			qrcode_macid_received_flag[0] = 1;

		if(auto_charge_flag && autocharge_gun_command == 1)
		{
			autocharge_macid = evmacaddress_0.evmacaddress;
			if(autocharge_macid != 0)
			{
				display("\n\rMAC_REC\n\r", 11);
				autocharge_authorize_mac_flag = 1;
				autocharge_gun_command = 2;
				dual_gun_simultaneous_charging_flag[0] = 1;
			}
		}
		setMaxVIP(1);
//		if(moduleType ==  Tonhe)
//		{
		if(1 == GPIO_PinRead(GPIO2, 20U))
		{
			GPIO_PinWrite(GPIO2, 20U, 0U);
			display("\n\rF19",5);
		}
//		if(0 == GPIO_PinRead(GPIO2, 19U) && (gun_command == 1 || gun_command == 2))
//			GPIO_PinWrite(GPIO2, 19U, 1U);
//		}
		isolation_precharge_state_handle(1);
//		if(chargeinfo_1.StateMachineState_1 != 0x06 && chargeinfo_1.StateMachineState_1 != 0x05 && !dcmetercommfailure && !plc_failure && !plc1_vehicle_error)
//		{
//			if(readalarmstatus[0] == 0x00400000 && !PEMcommflag[0] && readalarmstatus[1] == 0x00400000 && !PEMcommflag[1])
//			{
////				evsedcmaxlimit.EVSEMaxVoltage = 1000;
////				evsedcmaxlimit.EVSEMaxCurrent = 100;
////				evsedcmaxlimit.EVSEMaxPower = 30000;
//				evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//				evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//				evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//			}
//			if((readalarmstatus[0] == 0x00400000 && !PEMcommflag[0] && ((readalarmstatus[1] != 0x00400000 && PowerLimitfaultDisable(1, 1) && readalarmstatus[1] != 0x00000000) || PEMcommflag[1])) || (readalarmstatus[1] == 0x00400000 && !PEMcommflag[1] && ((readalarmstatus[0] != 0x00400000 && PowerLimitfaultDisable(0, 1) && readalarmstatus[0] != 0x00000000) || PEMcommflag[0])))
//			{
////				evsedcmaxlimit.EVSEMaxVoltage = 1000;
////				evsedcmaxlimit.EVSEMaxCurrent = 100;
////				evsedcmaxlimit.EVSEMaxPower = 30000;
//				evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//				evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//				evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//			}
//		}
//		else if(chargeinfo_1.StateMachineState_1 == 0x06 && chargeinfo_1.StateMachineState_1 == 0x05 && !dcmetercommfailure && !plc_failure && !plc1_vehicle_error)
//		{
//			if((readalarmstatus[0] == 0x00000000 || PowerLimitfaultDisable(0, 0)) && !PEMcommflag[0] && (readalarmstatus[1] == 0x00000000 || PowerLimitfaultDisable(1, 0)) && !PEMcommflag[1])
//			{
////				evsedcmaxlimit.EVSEMaxVoltage = 1000;
////				evsedcmaxlimit.EVSEMaxCurrent = 100;
////				evsedcmaxlimit.EVSEMaxPower = 30000;
////				evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
////				evsedcmaxlimit_1.EVSEMaxCurrent_1 = 200;
////				evsedcmaxlimit_1.EVSEMaxPower_1 = 60000;
//				evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//				evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//				evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT3;
//				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER3;
//			}
//			else
//			{
//				//				evsedcmaxlimit.EVSEMaxVoltage = 1000;
//				//				evsedcmaxlimit.EVSEMaxCurrent = 100;
//				//				evsedcmaxlimit.EVSEMaxPower = 30000;
//				//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
//				//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = 100;
//				//				evsedcmaxlimit_1.EVSEMaxPower_1 = 30000;
//				evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//				evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//				evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//			}
//			if(((readalarmstatus[0] == 0x00000000 || PowerLimitfaultDisable(0, 0)) && !PEMcommflag[0] && ((readalarmstatus[1] != 0x00400000 && PowerLimitfaultDisable(1, 1) && readalarmstatus[1] != 0x00000000) || PEMcommflag[1])) || ((readalarmstatus[1] == 0x00000000 || PowerLimitfaultDisable(1, 0)) && !PEMcommflag[1] && ((readalarmstatus[0] != 0x00400000 && PowerLimitfaultDisable(0, 1) && readalarmstatus[0] != 0x00000000) || PEMcommflag[0])))
//			{
//				evsedcstatus.EVSEStatusCode = 0x02;
////				evsedcstatus.EVSEStatusCode = 0x00;
//////				gunstatus_display = 13;							//Unavailable
////								gunstatus_display = 23;							//Unavailable
//			}
//		}
//		evsedcstatus.EVSEPresentCurrent = 0x00;
//		evsedcstatus.EVSEPresentVoltage = 0x00;
//		LPUART_WriteBlocking(LPUART1_PERIPHERAL, "s3\n", 3);
		display("AUTHENTICATED\n\r", 15);
	}
	else if(chargeinfo.StateMachineState == 0x03)
	{
		plc_status[1] = 0;plc_status[2] = 0;plc_status[3] = 0;plc_status[4] = 1;
		plc_status[5] = 1;plc_status[6] = 1;plc_status[7] = 1;plc_status[8] = 1;
		plc_status[9] = 1;plc_status[10] = 1;plc_status[11] = 1;plc_status[12] = 1;
		if(gunstatus == 0 && (gun_command == 1 || gun_command == 2/* || (auto_charge_flag && gun_command != 3)*/))
			gunstatus = 1;
		if(no_of_modules_alive[0]>0)
			countactivemodule = no_of_modules_alive[0];
//		plc1_vehicle_error = 0;
		showGUNsummaryonceflag[0] = 0;

//		qrcode_macid[0] = evmacaddress_0.evmacaddress;
//		if(0 != qrcode_macid[0])
//			qrcode_macid_received_flag[0] = 1;

		if(auto_charge_flag && autocharge_gun_command == 1)
		{
			autocharge_macid = evmacaddress_0.evmacaddress;
			if(autocharge_macid != 0)
			{
				display("\n\rMAC_REC\n\r", 11);
				autocharge_authorize_mac_flag = 1;
				autocharge_gun_command = 2;
				dual_gun_simultaneous_charging_flag[0] = 1;
			}
		}
		setMaxVIP(1);
		isolation_precharge_state_handle(1);
//		if(chargeinfo_1.StateMachineState_1 != 0x06 && chargeinfo_1.StateMachineState_1 != 0x05 && !dcmetercommfailure && !plc_failure && !plc1_vehicle_error)
//		{
//			if(readalarmstatus[0] == 0x00400000 && !PEMcommflag[0] && readalarmstatus[1] == 0x00400000 && !PEMcommflag[1])
//			{
////				evsedcmaxlimit.EVSEMaxVoltage = 1000;
////				evsedcmaxlimit.EVSEMaxCurrent = 100;
////				evsedcmaxlimit.EVSEMaxPower = 30000;
//				evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//				evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//				evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//			}
//			if((readalarmstatus[0] == 0x00400000 && !PEMcommflag[0] && ((readalarmstatus[1] != 0x00400000 && PowerLimitfaultDisable(1, 1) && readalarmstatus[1] != 0x00000000) || PEMcommflag[1])) || (readalarmstatus[1] == 0x00400000 && !PEMcommflag[1] && ((readalarmstatus[0] != 0x00400000 && PowerLimitfaultDisable(0, 1) && readalarmstatus[0] != 0x00000000) || PEMcommflag[0])))
//			{
////				evsedcmaxlimit.EVSEMaxVoltage = 1000;
////				evsedcmaxlimit.EVSEMaxCurrent = 100;
////				evsedcmaxlimit.EVSEMaxPower = 30000;
//				evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//				evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//				evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//			}
//		}
//		else if(chargeinfo_1.StateMachineState_1 == 0x06 && chargeinfo_1.StateMachineState_1 == 0x05 && !dcmetercommfailure && !plc_failure && !plc1_vehicle_error)
//		{
//			if((readalarmstatus[0] == 0x00000000 || PowerLimitfaultDisable(0, 0)) && !PEMcommflag[0] && (readalarmstatus[1] == 0x00000000 || PowerLimitfaultDisable(1, 0)) && !PEMcommflag[1])
//			{
////				evsedcmaxlimit.EVSEMaxVoltage = 1000;
////				evsedcmaxlimit.EVSEMaxCurrent = 100;
////				evsedcmaxlimit.EVSEMaxPower = 30000;
////				evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
////				evsedcmaxlimit_1.EVSEMaxCurrent_1 = 200;
////				evsedcmaxlimit_1.EVSEMaxPower_1 = 60000;
//				evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//				evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//				evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT3;
//				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER3;
//			}
//			else
//			{
//				//				evsedcmaxlimit.EVSEMaxVoltage = 1000;
//				//				evsedcmaxlimit.EVSEMaxCurrent = 100;
//				//				evsedcmaxlimit.EVSEMaxPower = 30000;
//				//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
//				//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = 100;
//				//				evsedcmaxlimit_1.EVSEMaxPower_1 = 30000;
//				evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//				evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//				evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//			}
//			if(((readalarmstatus[0] == 0x00000000 || PowerLimitfaultDisable(0, 0)) && !PEMcommflag[0] && ((readalarmstatus[1] != 0x00400000 && PowerLimitfaultDisable(1, 1) && readalarmstatus[1] != 0x00000000) || PEMcommflag[1])) || ((readalarmstatus[1] == 0x00000000 || PowerLimitfaultDisable(1, 0)) && !PEMcommflag[1] && ((readalarmstatus[0] != 0x00400000 && PowerLimitfaultDisable(0, 1) && readalarmstatus[0] != 0x00000000) || PEMcommflag[0])))
//			{
//				evsedcstatus.EVSEStatusCode = 0x02;
////				evsedcstatus.EVSEStatusCode = 0x00;
//////				gunstatus_display = 13;							//Unavailable
////								gunstatus_display = 23;							//Unavailable
//			}
//		}
//		evsedcstatus.EVSEPresentCurrent = 0x00;
//		evsedcstatus.EVSEPresentVoltage = 0x00;
//		LPUART_WriteBlocking(LPUART1_PERIPHERAL, "s4\n", 3);
		display("PARAMETER\n\r", 11);
	}
	else if(chargeinfo.StateMachineState == 0x04)
	{
		plc_status[1] = 0;plc_status[2] = 0;plc_status[3] = 0;plc_status[4] = 0;
		plc_status[5] = 1;plc_status[6] = 1;plc_status[7] = 1;plc_status[8] = 1;
		plc_status[9] = 1;plc_status[10] = 1;plc_status[11] = 1;plc_status[12] = 1;
		if(gunstatus == 0 && (gun_command == 1 || gun_command == 2/* || (auto_charge_flag && gun_command != 3)*/))
			gunstatus = 1;
		if(no_of_modules_alive[0]>0)
			countactivemodule = no_of_modules_alive[0];
//		plc1_vehicle_error = 0;
		showGUNsummaryonceflag[0] = 0;

//		qrcode_macid[0] = evmacaddress_0.evmacaddress;
//		if(0 != qrcode_macid[0])
//			qrcode_macid_received_flag[0] = 1;

		if(auto_charge_flag && autocharge_gun_command == 1)
		{
			autocharge_macid = evmacaddress_0.evmacaddress;
			if(autocharge_macid != 0)
			{
				display("\n\rMAC_REC\n\r", 11);
				autocharge_authorize_mac_flag = 1;
				autocharge_gun_command = 2;
				dual_gun_simultaneous_charging_flag[0] = 1;
			}
		}
		setMaxVIP(1);
		isolation_precharge_state_handle(1);
//		if(chargeinfo_1.StateMachineState_1 != 0x06 && chargeinfo_1.StateMachineState_1 != 0x05 && !dcmetercommfailure && !plc_failure && !plc1_vehicle_error)
//		{
//			if(readalarmstatus[0] == 0x00400000 && !PEMcommflag[0] && readalarmstatus[1] == 0x00400000 && !PEMcommflag[1])
//			{
////				evsedcmaxlimit.EVSEMaxVoltage = 1000;
////				evsedcmaxlimit.EVSEMaxCurrent = 100;
////				evsedcmaxlimit.EVSEMaxPower = 30000;
//				evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//				evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//				evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//			}
//			if((readalarmstatus[0] == 0x00400000 && !PEMcommflag[0] && ((readalarmstatus[1] != 0x00400000 && PowerLimitfaultDisable(1, 1) && readalarmstatus[1] != 0x00000000) || PEMcommflag[1])) || (readalarmstatus[1] == 0x00400000 && !PEMcommflag[1] && ((readalarmstatus[0] != 0x00400000 && PowerLimitfaultDisable(0, 1) && readalarmstatus[0] != 0x00000000) || PEMcommflag[0])))
//			{
////				evsedcmaxlimit.EVSEMaxVoltage = 1000;
////				evsedcmaxlimit.EVSEMaxCurrent = 100;
////				evsedcmaxlimit.EVSEMaxPower = 30000;
//				evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//				evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//				evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//			}
//		}
//		else if(chargeinfo_1.StateMachineState_1 == 0x06 && chargeinfo_1.StateMachineState_1 == 0x05 && !dcmetercommfailure && !plc_failure && !plc1_vehicle_error)
//		{
//			if((readalarmstatus[0] == 0x00000000 || PowerLimitfaultDisable(0, 0)) && !PEMcommflag[0] && (readalarmstatus[1] == 0x00000000 || PowerLimitfaultDisable(1, 0)) && !PEMcommflag[1])
//			{
////				evsedcmaxlimit.EVSEMaxVoltage = 1000;
////				evsedcmaxlimit.EVSEMaxCurrent = 100;
////				evsedcmaxlimit.EVSEMaxPower = 30000;
////				evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
////				evsedcmaxlimit_1.EVSEMaxCurrent_1 = 200;
////				evsedcmaxlimit_1.EVSEMaxPower_1 = 60000;
//				evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//				evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//				evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT3;
//				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER3;
//			}
//			else
//			{
//				//				evsedcmaxlimit.EVSEMaxVoltage = 1000;
//				//				evsedcmaxlimit.EVSEMaxCurrent = 100;
//				//				evsedcmaxlimit.EVSEMaxPower = 30000;
//				//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
//				//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = 100;
//				//				evsedcmaxlimit_1.EVSEMaxPower_1 = 30000;
//				evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//				evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//				evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//			}
//			if(((readalarmstatus[0] == 0x00000000 || PowerLimitfaultDisable(0, 0)) && !PEMcommflag[0] && ((readalarmstatus[1] != 0x00400000 && PowerLimitfaultDisable(1, 1) && readalarmstatus[1] != 0x00000000) || PEMcommflag[1])) || ((readalarmstatus[1] == 0x00000000 || PowerLimitfaultDisable(1, 0)) && !PEMcommflag[1] && ((readalarmstatus[0] != 0x00400000 && PowerLimitfaultDisable(0, 1) && readalarmstatus[0] != 0x00000000) || PEMcommflag[0])))
//			{
//				evsedcstatus.EVSEStatusCode = 0x02;
////				evsedcstatus.EVSEStatusCode = 0x00;
//////				gunstatus_display = 13;							//Unavailable
////								gunstatus_display = 23;							//Unavailable
//			}
//		}
//		evsedcstatus.EVSEPresentCurrent = 0x00;
//		evsedcstatus.EVSEPresentVoltage = 0x00;
//		LPUART_WriteBlocking(LPUART1_PERIPHERAL, "s5\n", 3);
		display("ISOLATION\n\r", 11);
	}
	else if(chargeinfo.StateMachineState == 0x05)
	{
		plc_status[1] = 0;plc_status[2] = 0;plc_status[3] = 0;plc_status[4] = 0;
		plc_status[5] = 0;plc_status[6] = 1;plc_status[7] = 1;plc_status[8] = 1;
		plc_status[9] = 1;plc_status[10] = 1;plc_status[11] = 1;plc_status[12] = 1;
		if(gunstatus == 0 && (gun_command == 1 || gun_command == 2/* || (auto_charge_flag && gun_command != 3)*/))
			gunstatus = 1;
//		gunstatus = 1;
		TIME_COUNTER_GUN1 = 0;
		SEC_COUNTER_GUN1 = 0;
		mins = 0;
		hrs = 0;
		showGUNsummaryonceflag[0] = 0;

//		qrcode_macid[0] = evmacaddress_0.evmacaddress;
//		if(0 != qrcode_macid[0])
//			qrcode_macid_received_flag[0] = 1;

		if(auto_charge_flag && autocharge_gun_command == 1)
		{
			autocharge_macid = evmacaddress_0.evmacaddress;
			if(autocharge_macid != 0)
			{
				display("\n\rMAC_REC\n\r", 11);
				autocharge_authorize_mac_flag = 1;
				autocharge_gun_command = 2;
				dual_gun_simultaneous_charging_flag[0] = 1;
			}
		}
		setMaxVIP(1);
		isolation_precharge_state_handle(1);
//		LPUART_WriteBlocking(LPUART1_PERIPHERAL, "s6\n", 3);
//				LPUART_WriteBlocking(LPUART1_PERIPHERAL, &chargeinfo_1.StateMachineState_1, 1);
//				LPUART_WriteBlocking(LPUART1_PERIPHERAL, &dc2metercommfailure, 1);
//				LPUART_WriteBlocking(LPUART1_PERIPHERAL, &plc2_failure, 1);
//				LPUART_WriteBlocking(LPUART1_PERIPHERAL, &plc2_vehicle_error, 1);
//				LPUART_WriteBlocking(LPUART1_PERIPHERAL, &handlefaultoperation_1, 1);
//		if(chargeinfo_1.StateMachineState_1 != 0x06 && chargeinfo_1.StateMachineState_1 != 0x05 && !dcmetercommfailure && !plc_failure && !plc1_vehicle_error && !handlefaultoperation_1)
//		{
////			LPUART_WriteBlocking(LPUART1_PERIPHERAL, &chargeinfo_1.StateMachineState_1, 1);
////					LPUART_WriteBlocking(LPUART1_PERIPHERAL, &dc2metercommfailure, 1);
////					LPUART_WriteBlocking(LPUART1_PERIPHERAL, &plc2_failure, 1);
////					LPUART_WriteBlocking(LPUART1_PERIPHERAL, &plc2_vehicle_error, 1);
////					LPUART_WriteBlocking(LPUART1_PERIPHERAL, &handlefaultoperation_1, 1);
//
//			countactivemodule2=1;
//			//if C2 and C5 ON turn them OFF
//			if(1 == GPIO_PinRead(GPIO2, 21U))
//			{
//				GPIO_PinWrite(GPIO2, 21U, 0U);
//			}
//			//set both module voltage to that of GUN1 target voltage
////			LPUART_WriteBlocking(LPUART1_PERIPHERAL, &readalarmstatus[0], 4);
////			LPUART_WriteBlocking(LPUART1_PERIPHERAL, &readalarmstatus[1], 4);
////			LPUART_WriteBlocking(LPUART1_PERIPHERAL, &boot[0], 4);
////			LPUART_WriteBlocking(LPUART1_PERIPHERAL, &PEMcommflag[0], 1);
////			LPUART_WriteBlocking(LPUART1_PERIPHERAL, &PEMcommflag[1], 1);
//			if(readalarmstatus[0] == 0x00400000 && !PEMcommflag[0] && readalarmstatus[1] == 0x00400000 && !PEMcommflag[1])
//			{
//////				if(5.0 >= fabs(readoutputvoltage[0] - readoutputvoltage[1]))
//////				{
////					//Turn ON relay C3 and C6 if already OFF
////					if(0 == GPIO_PinRead(GPIO2, 20U))
////					{
////						GPIO_PinWrite(GPIO2, 20U, 1U);
////					}
//////				}
//////				evsedcmaxlimit.EVSEMaxVoltage = 1000;
//////				evsedcmaxlimit.EVSEMaxCurrent = 200;
//////				evsedcmaxlimit.EVSEMaxPower = 60000;
////				evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
////				evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
////				evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//////				boot[0] = 0x00000000;
//////				boot[1] = 0x00000000;
////				countactivemodule = 2;
////				if(moduleType == Tonhe)
////				{
////					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
////						start_stop_over_undervoltage_Sett[j-1].module_start_stop = start;
////					messageType = PTP;
//////					module_start_stop_broadcast.module_start_stop = start;
//////					messageType = BROADCAST;
////				}
////				else
////				{
////					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//////						maxwell_parameter[j-1].setboot = BOOTON;
////						bootMaxwell[j-1] = BOOTON;
////				}
//				evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//				evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//				evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//				countactivemodule = 1;
//				if(moduleType == Tonhe)
//				{
//					start_stop_over_undervoltage_Sett[0].module_start_stop = start;
//					if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
//						messageType = PTP;
//				}
//				else
//				{
//					bootMaxwell[0] = BOOTON;
//				}
//			}
//			else if(readalarmstatus[0] == 0x00400000 && !PEMcommflag[0] && ((readalarmstatus[1] != 0x00400000 && PowerLimitfaultDisable(1, 1) && readalarmstatus[1] != 0x00000000) || PEMcommflag[1]))
//			{
////				evsedcmaxlimit.EVSEMaxVoltage = 1000;
////				evsedcmaxlimit.EVSEMaxCurrent = 100;
////				evsedcmaxlimit.EVSEMaxPower = 30000;
//				evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//				evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//				evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
////				boot[0] = 0x00000000;
//				countactivemodule = 1;
//				if(moduleType == Tonhe)
//				{
////					module_start_stop_broadcast.module_start_stop = start;
////					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//						start_stop_over_undervoltage_Sett[0].module_start_stop = start;
//						if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
//							messageType = PTP;
//				}
//				else
//				{
////					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
////						maxwell_parameter[0].setboot = BOOTON;
//						bootMaxwell[0] = BOOTON;
//				}
//			}
//			else if(readalarmstatus[1] == 0x00400000 && !PEMcommflag[1] && ((readalarmstatus[0] != 0x00400000 && PowerLimitfaultDisable(0, 1) && readalarmstatus[0] != 0x00000000) || PEMcommflag[0]))
//			{
//				//Turn ON relay C3 and C6 if already turned OFF
//				if(0 == GPIO_PinRead(GPIO2, 20U))
//					GPIO_PinWrite(GPIO2, 20U, 1U);
////				evsedcmaxlimit.EVSEMaxVoltage = 1000;
////				evsedcmaxlimit.EVSEMaxCurrent = 100;
////				evsedcmaxlimit.EVSEMaxPower = 30000;
//				evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//				evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//				evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
////				boot[1] = 0x00000000;
//				countactivemodule=1;
//				if(moduleType == Tonhe)
//				{
////					module_start_stop_broadcast.module_start_stop = start;
////					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//						start_stop_over_undervoltage_Sett[1].module_start_stop = start;
//						if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
//							messageType = PTP;
//				}
//				else
//				{
////					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
////						maxwell_parameter[1].setboot = BOOTON;
//						bootMaxwell[1] = BOOTON;
//				}
//			}
////			setoutputcurrent[0] = (float)((float)(evdcchargetargets.EVTargetCurrent) / (30.0 * countactivemodule));
////			setoutputcurrent[1] = (float)((float)(evdcchargetargets.EVTargetCurrent) / (30.0 * countactivemodule));
////			setoutputvoltage = (float)(evdcchargetargets.EVPreChargeVoltage);
//			if(moduleType == Maxwell)
//			{
////				maxwell_parameter_broadcast.setcurrentlimit = (float)((float)(evdcchargetargets.EVTargetCurrent) / (30.0 * countactivemodule));
//				for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//					maxwell_parameter[j-1].setcurrentlimit = (float)((float)(evdcchargetargets.EVTargetCurrent) / (30.0 * countactivemodule));
//				maxwell_parameter_broadcast.setoutputvoltage = (float)(evdcchargetargets.EVPreChargeVoltage);
//				set_output_voltage_broadcast = true;
//			}
//			else
//			{
////				module_parameter_setting_broadcast.charging_current = (float)((float)(evdcchargetargets.EVTargetCurrent) / (countactivemodule));
//				for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//				{
//					start_stop_over_undervoltage_Sett[j-1].charging_voltage = (float)(evdcchargetargets.EVPreChargeVoltage);
//					start_stop_over_undervoltage_Sett[j-1].charging_current = (float)((float)(evdcchargetargets.EVTargetCurrent) / (countactivemodule));
//				}
////				module_parameter_setting_broadcast.charging_voltage = (float)(evdcchargetargets.EVPreChargeVoltage);
////				module_parameter_setting_broadcast.charging_current = (float)((float)(evdcchargetargets.EVTargetCurrent) / (countactivemodule));
//				if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
//					messageType = PTP;
//			}
//			float max = 0.0;
//			for(uint8_t i=0; i<2; i++)
//			{
//				if(readoutputvoltage[i]>=max)
//					max = readoutputvoltage[i];
//			}
//			evsedcstatus.EVSEPresentVoltage = (uint16_t)(max);
//			evsedcstatus.EVSEPresentCurrent = evdcchargetargets.EVTargetCurrent;
//			threshold_resistance[0] = evsedcstatus.EVSEPresentVoltage * 100;
//		}
//		else if((chargeinfo_1.StateMachineState_1 == 0x05 || chargeinfo_1.StateMachineState_1 == 0x06) && !dcmetercommfailure && !plc_failure && !plc1_vehicle_error && !handlefaultoperation_1)
//		{
//			//Turn OFF relay C3 and C6 if already turned ON
//			if(1 == GPIO_PinRead(GPIO2, 20U))
//				GPIO_PinWrite(GPIO2, 20U, 0U);
////			evsedcmaxlimit.EVSEMaxVoltage = 1000;
////			evsedcmaxlimit.EVSEMaxCurrent = 100;
////			evsedcmaxlimit.EVSEMaxPower = 30000;
////			evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
////			evsedcmaxlimit_1.EVSEMaxCurrent_1 = 100;
////			evsedcmaxlimit_1.EVSEMaxPower_1 = 30000;
//			evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//			evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//			evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//			evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//			evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//			evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//			modulechangeover_var2++;
//			if(modulechangeover_var2>5)
//			{
//				if(countactivemodule>1.05 && countactivemodule<=2)
//					countactivemodule-=0.05;
//				if(countactivemodule2>1.05 && countactivemodule2<=2)
//					countactivemodule2-=0.05;
//				modulechangeover_var2 = 0;
//			}
//			if(((readalarmstatus[0] != 0x00400000 && PowerLimitfaultDisable(0, 1) && readalarmstatus[0] != 0x00000000) || PEMcommflag[0]) || ((readalarmstatus[1] != 0x00400000 && PowerLimitfaultDisable(1, 1) && readalarmstatus[1] != 0x00000000) || PEMcommflag[1]))
//			{
//				evsedcstatus.EVSEStatusCode = 0x02;
//			}
//			else
//			{
////				setoutputcurrent[0] = (float)((float)(evdcchargetargets.EVTargetCurrent) / (30.0 * countactivemodule));
////				setoutputvoltage1 = (float)(evdcchargetargets.EVPreChargeVoltage);
//				if(moduleType == Maxwell)
//				{
//					bootMaxwell[0] = BOOTON;
//					maxwell_parameter[0].setcurrentlimit = (float)((float)(evdcchargetargets.EVTargetCurrent) / (30.0 * countactivemodule));
//					maxwell_parameter[0].setoutputvoltage = (float)(evdcchargetargets.EVPreChargeVoltage);
//					set_output_voltage_broadcast = false;
//				}
//				else
//				{
//					start_stop_over_undervoltage_Sett[0].module_start_stop = start;
//					start_stop_over_undervoltage_Sett[0].charging_current = (float)((float)(evdcchargetargets.EVTargetCurrent) / (countactivemodule));
//					start_stop_over_undervoltage_Sett[0].charging_voltage = (float)(evdcchargetargets.EVPreChargeVoltage);
//					if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
//						messageType = PTP;
//				}
//				evsedcstatus.EVSEPresentVoltage = (uint16_t)(readoutputvoltage[0]);
//				evsedcstatus.EVSEPresentCurrent = evdcchargetargets.EVTargetCurrent;
//				threshold_resistance[0] = evsedcstatus.EVSEPresentVoltage * 100;
//			}
//		}
//		else
//		{
//			countactivemodule = 1;
//			evsedcstatus.EVSEStatusCode = 0x02;
//		}
//		LPUART_WriteBlocking(LPUART1_PERIPHERAL, "\nPCHRG\n", 7);
		display("PRECHARGE\n\r", 11);
	}
	else if(chargeinfo.StateMachineState == 0x06)
	{
		plc_status[1] = 0;plc_status[2] = 0;plc_status[3] = 0;plc_status[4] = 0;
		plc_status[5] = 0;plc_status[6] = 0;plc_status[7] = 1;plc_status[8] = 1;
		plc_status[9] = 1;plc_status[10] = 1;plc_status[11] = 1;plc_status[12] = 1;
		counter_evdisconnect[0] = MAX_RETRY_CYCLES;
		evdisconnect_reset_flag[0] = 0;
//		gunstatus = 2;
//		gunstatus_display = 1;
//		gunstatus_display = 5;					//Charging
//		rfid_auth_flag_onetime_update = 0;
		showGUNsummaryonceflag[0] = 0;
//		charging_flag[0] = 1;
		if(gunstatus_display == 19 && last_gunstatus_display[0] != gunstatus_display)
		{
			SessionEnergyConsumption = finalEnergy - initialEnergy;
			StartSOC = initialSOC;
			EndSOC = finalSOC;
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
//				autocharge_macid = 0;
				if(!dual_gun_simultaneous_charging_flag[1])
				{
					autocharge_authorize_mac_flag = 0;
					autocharge_macid = 0;
				}
				evsedcstatus.EVSEProcessingCA = 0x03;
				evsedcstatus.EVSEProcessingCC = 0x03;
				evsedcstatus.EVSEProcessingCPD = 0x03;
			}

//			qrcode_macid_reset(1);

		}
		last_gunstatus_display[0] = gunstatus_display;
//		if(auto_charge_flag && autocharge_gun_command == 2)
//		{
//			autocharge_gun_command = 0;
//		}
//		gunselection = 1;
//		LPUART_WriteBlocking(debuggingLPUART, "\n", 1);
//		LPUART_WriteBlocking(debuggingLPUART, &countactivemodule, 1);
//		LPUART_WriteBlocking(debuggingLPUART, "\n", 1);
//		LPUART_WriteBlocking(debuggingLPUART, &evsedcstatus.EVSEStatusCode, 1);
//		LPUART_WriteBlocking(debuggingLPUART, "\n", 1);
//		LPUART_WriteBlocking(debuggingLPUART, &PEMcommflag[1], 1);
//		LPUART_WriteBlocking(debuggingLPUART, "\n", 1);
//		LPUART_WriteBlocking(debuggingLPUART, &PEMcommflag[0], 1);
//		LPUART_WriteBlocking(debuggingLPUART, "\n", 1);

		if(evdcchargetargets.EVTargetCurrent > (MAX_CURRENT + 10)/* || evdcchargetargets.EVTargetVoltage <= UNDERVOLTAGE_VAL*/)
		{
			if(evdcchargetargets.EVTargetCurrent > (MAX_CURRENT + 10))
			{
				overcurrent[0] = 1;
				overcurrent_hmidisplay[0] = 1;
			}
//			if(evdcchargetargets.EVTargetVoltage <= UNDERVOLTAGE_VAL)
//			{
//				undervoltage[0] = 1;
//				undervoltage_hmidisplay[0] = 1;
//			}
			evsedcstatus.EVSEStatusCode = 0x02;
			if(1 == GPIO_PinRead(GPIO2, 19U))
			{
				display("\n\rF22",5);
				GPIO_PinWrite(GPIO2, 19U, 0U);
			}
		}

//		if(evstatusdisplay.EVSoC >= 70 && evstatusdisplay.EVSoC <= 90 && evdcchargetargets.EVTargetCurrent > 100 && chargingscalingfactor >= 0.6)
//			chargingscalingfactor = 0.6;
//		else if(evstatusdisplay.EVSoC >= 70 && evstatusdisplay.EVSoC <= 90 && evdcchargetargets.EVTargetCurrent > 90 && chargingscalingfactor >= 0.7)
//			chargingscalingfactor = 0.7;
//		else if(evstatusdisplay.EVSoC >= 70 && evstatusdisplay.EVSoC <= 90 && evdcchargetargets.EVTargetCurrent > 80 && chargingscalingfactor >= 0.8)
//			chargingscalingfactor = 0.8;
//		else if(evstatusdisplay.EVSoC >= 70 && evstatusdisplay.EVSoC <= 90 && evdcchargetargets.EVTargetCurrent > 70 && chargingscalingfactor >= 0.9)
//			chargingscalingfactor = 0.9;
//		else
//			chargingscalingfactor = 1.0;

		if((chargeinfo_1.StateMachineState_1 <= 0x01/* || evsedcstatus_1.EVSEStatusCode_1 != 1 */|| chargeinfo_1.StateMachineState_1 >= 0x07/* || txn_status2 == 8 || gunstatus2_display == 26 || gunstatus2_display == 6*/) && !dcmetercommfailure && !plc_failure && !plc1_vehicle_error && !handlefaultoperation_1)
		{
//			gunstatus = 2;
//			if(5.0 >= fabs(readoutputvoltage[0] - readoutputvoltage[1]))
//			{
//				//Turn ON relay C3 and C6 if already OFF
//				if(0 == GPIO_PinRead(GPIO2, 20U))
//				{
//					GPIO_PinWrite(GPIO2, 20U, 1U);
//				}
//			}
			if(0 == GPIO_PinRead(GPIO2, 19U) && gun_command != 0x03)
				GPIO_PinWrite(GPIO2, 19U, 1U);
			if(gunstatus == 1)
			{
				gunstatus = 2;
				rfid_auth_flag_onetime_update = 0;
				gunstatus_display = 5;
//				StartSOC = 0;
//				EndSOC = 0;
//				SessionEnergyConsumption = 0;
//				session_end_reason[0] = 30;
				initialSOC = evstatusdisplay.EVSoC;
				charginginitialSOC = initialSOC;
//				initialEnergy = param[12];
				evmac[0] = evmacaddress_0.evmacaddress;
//				stop_time[0].year = 0;
//				stop_time[0].month = 0;
//				stop_time[0].day = 0;
//				stop_time[0].hour = 0;
//				stop_time[0].minute = 0;
//				stop_time[0].second = 0;
//				SNVS_HP_RTC_GetDatetime(SNVS_PERIPHERAL, &date_time);
//				start_time[0].year = date_time.year;
//				start_time[0].month = date_time.month;
//				start_time[0].day = date_time.day;
//				start_time[0].hour = date_time.hour;
//				start_time[0].minute = date_time.minute;
//				start_time[0].second = date_time.second;
			    type_of_data = TRANSACTION; connector = 1; start_stop = START; reason = NO_REASON; TRID = transaction_id[0]; meterval = 0; cost = 0; soc = charginginitialSOC;
			    vehiclemac[0] = (uint8_t)(evmacaddress_0.evmacaddress>>MSDW_LSW_MSB_SHIFT);
			    vehiclemac[1] = (uint8_t)(evmacaddress_0.evmacaddress>>MSDW_LSW_LSB_SHIFT);
			    vehiclemac[2] = (uint8_t)(evmacaddress_0.evmacaddress>>MSW_MSB_SHIFT);
			    vehiclemac[3] = (uint8_t)(evmacaddress_0.evmacaddress>>MSW_LSB_SHIFT);
			    vehiclemac[4] = (uint8_t)(evmacaddress_0.evmacaddress>>LSW_MSB_SHIFT);
			    vehiclemac[5] = (uint8_t)(evmacaddress_0.evmacaddress>>LSW_LSB_SHIFT);
//			    if(SDCARD_enable_flag)
			    	DATA_LOG();
			}

			if(demandAbove25[0])
			{

//				evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//				evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT3;
//				evsedcmaxlimit.EVSEMaxPower = MAX_POWER3;
//				countactivemodule = 2 * NO_OF_MODULES_PER_GUN;
//				if(no_of_modules_alive[0]>0)
//					countactivemodule = no_of_modules_alive[0]+no_of_modules_alive[1];
//				if((readalarmstatus[0] == 0x00000000 || PowerLimitfaultDisable(0, 0)) && readalarmstatus[1] == 0x00400000 && !PEMcommflag[0] && !PEMcommflag[1])
//				{
					if(moduleType == Tonhe)
					{
	//					module_start_stop_broadcast.module_start_stop = start;
	//					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
						module_start_stop_broadcast.module_processing_message_flag = 0x0;
						for(uint8_t i=1+NO_OF_MODULES_PER_GUN*1; i<1+NO_OF_MODULES_PER_GUN*2; i++)
							module_start_stop_broadcast.module_processing_message_flag |= 0x01<<(i-1);
						module_start_stop_broadcast.module_start_stop = start;
//							start_stop_over_undervoltage_Sett[1].module_start_stop = start;
//							if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
//								messageType = PTP;
					}
					else
					{
	//					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
	//						maxwell_parameter[1].setboot = BOOTON;
						if(moduleType == Maxwell)
							bootMaxwell[1] = BOOTON;
						else
							maxwell_parameter_intragroup_broadcast[1].setboot = BOOTON;
					}
//				}
//				else if((readalarmstatus[1] == 0x00000000 || PowerLimitfaultDisable(1, 0)) && readalarmstatus[0] == 0x00400000 && !PEMcommflag[0] && !PEMcommflag[1])
//				{
//					if(moduleType == Tonhe)
//					{
//	//					module_start_stop_broadcast.module_start_stop = start;
//	//					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//						module_start_stop_broadcast.module_processing_message_flag = 0x000001;
//						module_start_stop_broadcast.module_start_stop = start;
////							start_stop_over_undervoltage_Sett[0].module_start_stop = start;
////							if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
////								messageType = PTP;
//					}
//					else
//					{
//	//					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//	//						maxwell_parameter[1].setboot = BOOTON;
//							bootMaxwell[0] = BOOTON;
//					}
//				}
				float max = 0.0;
				for(uint8_t i = 1+NO_OF_MODULES_PER_GUN*1; i<1+NO_OF_MODULES_PER_GUN*2; i++)
				{
					if(readoutputvoltage[i-1] >= max)
						max = readoutputvoltage[i-1];
				}
				if(fabs(max - evdcchargetargets.EVTargetVoltage) < 10.0)
				{
					if(0 == GPIO_PinRead(GPIO2, 20U))
					{
						GPIO_PinWrite(GPIO2, 20U, 1U);
					}
					if(no_of_modules_alive[0]>0)
						countactivemodule = no_of_modules_alive[0]+no_of_modules_alive[1];
				}
			}
			else
			{
				if(1 == GPIO_PinRead(GPIO2, 20U))
				{
					GPIO_PinWrite(GPIO2, 20U, 0U);
					display("\n\rF20",5);
				}
//				if(no_of_modules_alive[0]>0)
//				{
//					evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//					evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT3;
//					evsedcmaxlimit.EVSEMaxPower = MAX_POWER3;
//				if((readalarmstatus[0] == 0x00000000 || PowerLimitfaultDisable(0, 0)) && (readalarmstatus[1] == 0x00000000 || PowerLimitfaultDisable(1, 0)) && !PEMcommflag[0] && !PEMcommflag[1])
//				{
//					modulechangeover_var2++;
//					if(modulechangeover_var2>RAMP_TIME_MODULE_CHANGEOVER)
//					{
//						if(no_of_modules_alive[0] > 0 && countactivemodule>no_of_modules_alive[0] && countactivemodule<=MODULE_MAX_ADDRESS)
//							countactivemodule-=0.5;
//						if(no_of_modules_alive[1] > 0 && countactivemodule2>no_of_modules_alive[1] && countactivemodule2<=MODULE_MAX_ADDRESS)
//							countactivemodule2-=0.5;
//						modulechangeover_var2 = 0;
//					}
					if(no_of_modules_alive[0] > 0 && countactivemodule>no_of_modules_alive[0] && countactivemodule<=MODULE_MAX_ADDRESS)
						countactivemodule = no_of_modules_alive[0];
					if(no_of_modules_alive[1] > 0 && countactivemodule2>no_of_modules_alive[1] && countactivemodule2<=MODULE_MAX_ADDRESS)
						countactivemodule2 = no_of_modules_alive[1];
					if(countactivemodule < no_of_modules_alive[0])
						countactivemodule = no_of_modules_alive[0];
					if(countactivemodule2 < no_of_modules_alive[1])
						countactivemodule2 = no_of_modules_alive[1];
//				}
					if(moduleType == Tonhe)
					{
	//					module_start_stop_broadcast.module_start_stop = start;
	//					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
						module_start_stop_broadcast.module_processing_message_flag = 0x0;
						for(uint8_t i=1+NO_OF_MODULES_PER_GUN*1; i<1+NO_OF_MODULES_PER_GUN*2; i++)
							module_start_stop_broadcast.module_processing_message_flag |= 0x01<<(i-1);
						module_start_stop_broadcast.module_start_stop = stop;
//							start_stop_over_undervoltage_Sett[1].module_start_stop = stop;
//							if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
//								messageType = PTP;
					}
					else
					{
	//					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
	//						maxwell_parameter[1].setboot = BOOTON;
						if(moduleType == Maxwell)
							bootMaxwell[1] = SHUTDOWN;
						else
							maxwell_parameter_intragroup_broadcast[1].setboot = SHUTDOWN;
					}
//				}
			}

			//set both module voltage to that of GUN1 target voltage
//			setoutputcurrent[0] = (float)((float)(evdcchargetargets.EVTargetCurrent) / (30.0 * countactivemodule));
//			setoutputcurrent[1] = (float)((float)(evdcchargetargets.EVTargetCurrent) / (30.0 * countactivemodule));
//			setoutputvoltage = (float)(evdcchargetargets.EVTargetVoltage);
			if(moduleType == Maxwell)
			{
//				maxwell_parameter_broadcast.setcurrentlimit = (float)((float)(evdcchargetargets.EVTargetCurrent) / (30.0 * countactivemodule));
				for(int j=1; j<=MODULE_MAX_ADDRESS; j++)
					maxwell_parameter[j-1].setcurrentlimit = (float)((float)(evdcchargetargets.EVTargetCurrent) * chargingscalingfactor / (30.0 * countactivemodule));
				if(evdcchargetargets.EVTargetVoltage <= evdcmaxlimits.EVMaxVoltage)
					maxwell_parameter_broadcast.setoutputvoltage = (float)(evdcchargetargets.EVTargetVoltage);
				set_output_voltage_broadcast = true;
			}
			else if(moduleType == Belectriq)
			{
//				maxwell_parameter_broadcast.setcurrentlimit = (float)((float)(evdcchargetargets.EVTargetCurrent) / (30.0 * countactivemodule));
				for(int j=1; j<=no_of_guns; j++)
				{
					maxwell_parameter_intragroup_broadcast[j-1].setcurrentlimit = (float)((float)(evdcchargetargets.EVTargetCurrent) * chargingscalingfactor / (30.0 * countactivemodule));
					if(evdcchargetargets.EVTargetVoltage <= evdcmaxlimits.EVMaxVoltage)
						maxwell_parameter_intragroup_broadcast[j-1].setoutputvoltage = (float)(evdcchargetargets.EVTargetVoltage);
				}
			}
			else
			{
				module_parameter_setting_broadcast.module_processing_message_flag = 0x0;
				for(uint8_t i=1; i<1+MODULE_MAX_ADDRESS; i++)
					module_parameter_setting_broadcast.module_processing_message_flag |= 0x01<<(i-1);
				module_parameter_setting_broadcast.charging_current = (float)((float)(evdcchargetargets.EVTargetCurrent) * chargingscalingfactor / (countactivemodule));
				if(evdcchargetargets.EVTargetVoltage <= evdcmaxlimits.EVMaxVoltage)
					module_parameter_setting_broadcast.charging_voltage = (float)(evdcchargetargets.EVTargetVoltage);
//				module_parameter_setting_broadcast.charging_current = (float)((float)(evdcchargetargets.EVTargetCurrent) / (countactivemodule));
//				for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//				{
//					start_stop_over_undervoltage_Sett[j-1].charging_voltage = (float)(evdcchargetargets.EVTargetVoltage);
//					start_stop_over_undervoltage_Sett[j-1].charging_current = (float)((float)(evdcchargetargets.EVTargetCurrent) / (countactivemodule));
//				}
//				module_parameter_setting_broadcast.charging_voltage = (float)(evdcchargetargets.EVTargetVoltage);
//				module_parameter_setting_broadcast.charging_current = (float)((float)(evdcchargetargets.EVTargetCurrent) / (countactivemodule));
//				if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
//					messageType = PTP;
//				module_parameter_setting_broadcast.charging_voltage = (float)(evdcchargetargets.EVTargetVoltage);
			}
			evsedcstatus.EVSEPresentCurrent = 0;
			float max = 0.0;
			for(uint8_t i = 1; i<1+MODULE_MAX_ADDRESS; i++)
			{
				evsedcstatus.EVSEPresentCurrent += (int16_t)(readoutputcurrent[i-1]);
				if(readoutputvoltage[i-1]>=max)
					max = readoutputvoltage[i-1];
			}
			evsedcstatus.EVSEPresentVoltage = (uint16_t)(max);
//			evsedcstatus.EVSEPresentCurrent = evdcchargetargets.EVTargetCurrent;
//			evsedcstatus.EVSEPresentVoltage = evdcchargetargets.EVTargetVoltage;
			threshold_resistance[0] = evsedcstatus.EVSEPresentVoltage * 100;
		}
		else if((chargeinfo_1.StateMachineState_1 > 0x01/* && evsedcstatus_1.EVSEStatusCode_1 == 1 */&& chargeinfo_1.StateMachineState_1 <= 0x06/* && txn_status2 != 8 && gunstatus2_display != 26 && gunstatus2_display != 6*/) && !dcmetercommfailure && !plc_failure && !plc1_vehicle_error && !handlefaultoperation_1)
		{
//			gunstatus = 1;
			//Turn OFF relay C3 and C6 if already ON
			if(1 == GPIO_PinRead(GPIO2, 20U))
			{
				GPIO_PinWrite(GPIO2, 20U, 0U);
				display("\n\rF21",5);
			}
			if(0 == GPIO_PinRead(GPIO2, 19U) && gun_command != 0x03)
				GPIO_PinWrite(GPIO2, 19U, 1U);
			if(gunstatus == 1)
			{
				gunstatus = 2;
				rfid_auth_flag_onetime_update = 0;
				gunstatus_display = 5;
//				StartSOC = 0;
//				EndSOC = 0;
//				SessionEnergyConsumption = 0;
//				session_end_reason[0] = 30;
				initialSOC = evstatusdisplay.EVSoC;
				charginginitialSOC = initialSOC;
//				initialEnergy = param[12];
				evmac[0] = evmacaddress_0.evmacaddress;
//				stop_time[0].year = 0;
//				stop_time[0].month = 0;
//				stop_time[0].day = 0;
//				stop_time[0].hour = 0;
//				stop_time[0].minute = 0;
//				stop_time[0].second = 0;
//				SNVS_HP_RTC_GetDatetime(SNVS_PERIPHERAL, &date_time);
//				start_time[0].year = date_time.year;
//				start_time[0].month = date_time.month;
//				start_time[0].day = date_time.day;
//				start_time[0].hour = date_time.hour;
//				start_time[0].minute = date_time.minute;
//				start_time[0].second = date_time.second;
			    type_of_data = TRANSACTION; connector = 1; start_stop = START; reason = NO_REASON; TRID = transaction_id[0]; meterval = 0; cost = 0; soc = charginginitialSOC;
			    vehiclemac[0] = (uint8_t)(evmacaddress_0.evmacaddress>>MSDW_LSW_MSB_SHIFT);
			    vehiclemac[1] = (uint8_t)(evmacaddress_0.evmacaddress>>MSDW_LSW_LSB_SHIFT);
			    vehiclemac[2] = (uint8_t)(evmacaddress_0.evmacaddress>>MSW_MSB_SHIFT);
			    vehiclemac[3] = (uint8_t)(evmacaddress_0.evmacaddress>>MSW_LSB_SHIFT);
			    vehiclemac[4] = (uint8_t)(evmacaddress_0.evmacaddress>>LSW_MSB_SHIFT);
			    vehiclemac[5] = (uint8_t)(evmacaddress_0.evmacaddress>>LSW_LSB_SHIFT);
//			    if(SDCARD_enable_flag)
			    	DATA_LOG();
			}
//			modulechangeover_var2++;
//			if(modulechangeover_var2>RAMP_TIME_MODULE_CHANGEOVER)
//			{
//				if(no_of_modules_alive[0] > 0 && countactivemodule>no_of_modules_alive[0] && countactivemodule<=MODULE_MAX_ADDRESS)
//					countactivemodule-=0.5;
//				if(no_of_modules_alive[1] > 0 && countactivemodule2>no_of_modules_alive[1] && countactivemodule2<=MODULE_MAX_ADDRESS)
//					countactivemodule2-=0.5;
//				modulechangeover_var2 = 0;
//			}
			if(no_of_modules_alive[0] > 0 && countactivemodule>no_of_modules_alive[0] && countactivemodule<=MODULE_MAX_ADDRESS)
				countactivemodule = no_of_modules_alive[0];
			if(no_of_modules_alive[1] > 0 && countactivemodule2>no_of_modules_alive[1] && countactivemodule2<=MODULE_MAX_ADDRESS)
				countactivemodule2 = no_of_modules_alive[1];
			if(countactivemodule < no_of_modules_alive[0])
				countactivemodule = no_of_modules_alive[0];
			if(countactivemodule2 < no_of_modules_alive[1])
				countactivemodule2 = no_of_modules_alive[1];
//			countactivemodule2 = 1;
//			setoutputcurrent[0] = (float)((float)(evdcchargetargets.EVTargetCurrent) / (30.0 * countactivemodule));
//			setoutputvoltage1 = (float)(evdcchargetargets.EVTargetVoltage);
			if(moduleType == Maxwell)
			{
				maxwell_parameter[0].setcurrentlimit = (float)((float)(evdcchargetargets.EVTargetCurrent) * chargingscalingfactor / (30.0 * countactivemodule));
				maxwell_parameter[0].setoutputvoltage = (float)(evdcchargetargets.EVTargetVoltage);
				set_output_voltage_broadcast = false;
			}
			else if(moduleType == Belectriq)
			{
				maxwell_parameter_intragroup_broadcast[0].setcurrentlimit = (float)((float)(evdcchargetargets.EVTargetCurrent) * chargingscalingfactor / (30.0 * countactivemodule));
				if(evdcchargetargets.EVTargetVoltage <= evdcmaxlimits.EVMaxVoltage)
					maxwell_parameter_intragroup_broadcast[0].setoutputvoltage = (float)(evdcchargetargets.EVTargetVoltage);
			}
			else
			{
				if(MULTIPLE_CHARGING_GUN_NO == 1 && !(chargeinfo_1.StateMachineState_1 >= 0x02 && chargeinfo_1.StateMachineState_1 <= 0x05))
				{
				module_parameter_setting_broadcast.module_processing_message_flag = 0x0;
				for(uint8_t i=1; i<1+NO_OF_MODULES_PER_GUN*1; i++)
					module_parameter_setting_broadcast.module_processing_message_flag |= 0x01<<(i-1);
				module_parameter_setting_broadcast.charging_current = (float)((float)(evdcchargetargets.EVTargetCurrent) * chargingscalingfactor / (countactivemodule));
				if(evdcchargetargets.EVTargetVoltage <= evdcmaxlimits.EVMaxVoltage)
					module_parameter_setting_broadcast.charging_voltage = (float)(evdcchargetargets.EVTargetVoltage);
				}
//				start_stop_over_undervoltage_Sett[0].charging_current = (float)((float)(evdcchargetargets.EVTargetCurrent) / (countactivemodule));
//				start_stop_over_undervoltage_Sett[0].charging_voltage = (float)(evdcchargetargets.EVTargetVoltage);
//				if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
//					messageType = PTP;
			}
			evsedcstatus.EVSEPresentCurrent = 0;
			float max = 0.0;
			for(uint8_t i=1; i<1+NO_OF_MODULES_PER_GUN*1; i++)
			{
				evsedcstatus.EVSEPresentCurrent += (int16_t)(readoutputcurrent[i-1]);
				if(readoutputvoltage[i-1]>=max)
					max = readoutputvoltage[i-1];
			}
			evsedcstatus.EVSEPresentVoltage = (uint16_t)(max);
//			evsedcstatus.EVSEPresentCurrent = evdcchargetargets.EVTargetCurrent;
//			evsedcstatus.EVSEPresentVoltage = evdcchargetargets.EVTargetVoltage;
			threshold_resistance[0] = evsedcstatus.EVSEPresentVoltage * 100;
		}
		else
		{
//			LPUART_WriteBlocking(debuggingLPUART, "\n", 1);
//			LPUART_WriteBlocking(debuggingLPUART, &dcmetercommfailure, 1);
//			LPUART_WriteBlocking(debuggingLPUART, "\n", 1);
//			LPUART_WriteBlocking(debuggingLPUART, &plc_failure, 1);
//			LPUART_WriteBlocking(debuggingLPUART, "\n", 1);
//			LPUART_WriteBlocking(debuggingLPUART, &plc1_vehicle_error, 1);
//			LPUART_WriteBlocking(debuggingLPUART, "\n", 1);
//			LPUART_WriteBlocking(debuggingLPUART, "F1", 2);
//			LPUART_WriteBlocking(debuggingLPUART, "\n", 1);
			if(no_of_modules_alive[0]>0)
				countactivemodule = no_of_modules_alive[0];
			if(evsedcstatus.EVSEStatusCode == 0x01)
				evsedcstatus.EVSEStatusCode = 0x02;
			display("\n\rstop other cond 4 ...\n\r", 25);
//			gunstatus = 0;
		}
		finalSOC = evstatusdisplay.EVSoC;
		finalEnergy = param[12];
//		LPUART_WriteBlocking(LPUART1_PERIPHERAL, "\nCHRG\n", 6);
		display("CHARGING\n\r", 10);
	}
	else if(chargeinfo.StateMachineState == 0x07)
	{
		plc_status[1] = 0;plc_status[2] = 0;plc_status[3] = 0;plc_status[4] = 0;
		plc_status[5] = 0;plc_status[6] = 0;plc_status[8] = 1;
		plc_status[9] = 1;plc_status[10] = 1;plc_status[11] = 1;plc_status[12] = 1;
		chargingscalingfactor = 1.0;
		if(sudden_drop_flag[0])
			sudden_drop_flag[0] = false;
		demandAbove25[0]=0;
		evsedcstatus.EVSEPresentCurrent = 0;
		evsedcstatus.EVSEPresentVoltage = 0;
		if(no_of_modules_alive[0]>0)
			countactivemodule = no_of_modules_alive[0];
		if(1 == GPIO_PinRead(GPIO2, 19U))
		{
			display("\n\rF22",5);
			GPIO_PinWrite(GPIO2, 19U, 0U);
		}
		if(chargeinfo_1.StateMachineState_1 <= 0x01 || chargeinfo_1.StateMachineState_1 >= 0x07)
		{
			//Turn OFF C2, C3, C5, C6 if already ON
			if(1 == GPIO_PinRead(GPIO2, 20U))
			{
				GPIO_PinWrite(GPIO2, 20U, 0U);
				display("\n\rF23",5);
			}
			if(no_of_modules_alive[1]>0)
				countactivemodule2 = no_of_modules_alive[1];
			if(moduleType == Tonhe)
			{
				module_parameter_setting_broadcast.module_processing_message_flag = 0x0;
				module_start_stop_broadcast.module_processing_message_flag = 0x0;
				for(uint8_t i=1; i<1+MODULE_MAX_ADDRESS; i++)
				{
					module_parameter_setting_broadcast.module_processing_message_flag |= 0x01<<(i-1);
					module_start_stop_broadcast.module_processing_message_flag |= 0x01<<(i-1);
				}
				module_parameter_setting_broadcast.charging_current = (float)(0.033);
				module_start_stop_broadcast.module_start_stop = stop;
			}
			else
			{
				if(moduleType == Maxwell)
				{
					for(int j=1; j<=MODULE_MAX_ADDRESS; j++)
					{
						bootMaxwell[j-1] = SHUTDOWN;
						maxwell_parameter[j-1].setcurrentlimit = (float)(0.033);
					}
				}
				else
				{
					for(int j=1; j<=no_of_guns; j++)
					{
						maxwell_parameter_intragroup_broadcast[j-1].setboot = SHUTDOWN;
						maxwell_parameter_intragroup_broadcast[j-1].setcurrentlimit = (float)(0.033);
					}
				}
			}
		}
		if(evdisconnect_reset_flag[0] == 0)
		{
//			EV_INITIAL_PRECHARGE_V[0] = 200;
			counter_evdisconnect[0] = 0;
//		if(dcmetercommcounter && !dcmetercommfailure && energy_calc_on_meterfault[0])
//		{
//			startenergycounterflag[0] = 0;
//			energy_calc_on_meterfault[0] = 0;
//			param[12] = param[12] + param[14] * (float)(energycounter[0] / (uint32_t)(3600 * 100000));
//			finalEnergy = param[12];
//		}
		SessionEnergyConsumption = finalEnergy - initialEnergy;
		StartSOC = initialSOC;
		EndSOC = finalSOC;
		charginginitialSOC = 0;
		if(evsedcstatus.EVSEStatusCode == 0x01)
			evsedcstatus.EVSEStatusCode = 0x02;
		if(((gunstatus>0 && gunstatus != 3) || (auto_charge_flag && gunstatus != 3)) && ((gun_command>0 && gun_command != 3) || (auto_charge_flag && gun_command != 3)) && (!GPIO_PinRead(GPIO2, 1U)))
		{
			display("\n\rV-ERROR3\n\r", 12);
			plc1_vehicle_error = 1;
			if(plc1_vehicle_error)
				gunstatus = 3;
			if(session_end_reason[0] == 30)
				session_end_reason[0] = 26;
		    type_of_data = TRANSACTION; connector = 1; start_stop = STOP; reason = VEHICLE1ERROR; TRID = transaction_id[0]; meterval = SessionEnergyConsumption*1000; cost = 0; soc = finalSOC;
		    vehiclemac[0] = (uint8_t)(evmacaddress_0.evmacaddress>>MSDW_LSW_MSB_SHIFT);
		    vehiclemac[1] = (uint8_t)(evmacaddress_0.evmacaddress>>MSDW_LSW_LSB_SHIFT);
		    vehiclemac[2] = (uint8_t)(evmacaddress_0.evmacaddress>>MSW_MSB_SHIFT);
		    vehiclemac[3] = (uint8_t)(evmacaddress_0.evmacaddress>>MSW_LSB_SHIFT);
		    vehiclemac[4] = (uint8_t)(evmacaddress_0.evmacaddress>>LSW_MSB_SHIFT);
		    vehiclemac[5] = (uint8_t)(evmacaddress_0.evmacaddress>>LSW_LSB_SHIFT);
//		    if(SDCARD_enable_flag)
		    	DATA_LOG();
		}
		if(plc_status[7] == 1 && !plc1_vehicle_error)
		{
			plc_status[7] = 0;
		    type_of_data = TRANSACTION; connector = 1; start_stop = STOP; TRID = transaction_id[0]; meterval = SessionEnergyConsumption*1000; cost = 0; soc = finalSOC;
		    vehiclemac[0] = (uint8_t)(evmacaddress_0.evmacaddress>>MSDW_LSW_MSB_SHIFT);
		    vehiclemac[1] = (uint8_t)(evmacaddress_0.evmacaddress>>MSDW_LSW_LSB_SHIFT);
		    vehiclemac[2] = (uint8_t)(evmacaddress_0.evmacaddress>>MSW_MSB_SHIFT);
		    vehiclemac[3] = (uint8_t)(evmacaddress_0.evmacaddress>>MSW_LSB_SHIFT);
		    vehiclemac[4] = (uint8_t)(evmacaddress_0.evmacaddress>>LSW_MSB_SHIFT);
		    vehiclemac[5] = (uint8_t)(evmacaddress_0.evmacaddress>>LSW_LSB_SHIFT);
//		    if(SDCARD_enable_flag)
		    	DATA_LOG();
		}

		if(chargingMode == 1)
			chargingMode = 0;
		else if(chargingMode == 2)
			chargingMode = 0;

		if(gunstatus_display_finished_timeout != PLC_RESET_COUNTER)
			gunstatus_display_finished_timeout++;

		if(auto_charge_flag)
		{
			autocharge_gun_command = 3;
//			autocharge_macid = 0;
			if(!dual_gun_simultaneous_charging_flag[1])
			{
				autocharge_authorize_mac_flag = 0;
				autocharge_macid = 0;
			}
		}

//		qrcode_macid_reset(1);

		SNVS_HP_RTC_GetDatetime(SNVS_PERIPHERAL, &date_time);
		stop_time[0].year = date_time.year;
		stop_time[0].month = date_time.month;
		stop_time[0].day = date_time.day;
		stop_time[0].hour = date_time.hour;
		stop_time[0].minute = date_time.minute;
		stop_time[0].second = date_time.second;
		}
		display("WELDING\n\r", 9);
	}
	else if(chargeinfo.StateMachineState == 0x08)
	{
		plc_status[1] = 0;plc_status[2] = 0;plc_status[3] = 0;plc_status[4] = 0;
		plc_status[5] = 0;plc_status[6] = 0;plc_status[7] = 0;
		plc_status[9] = 1;plc_status[10] = 1;plc_status[11] = 1;plc_status[12] = 1;
		chargingscalingfactor = 1.0;
		if(sudden_drop_flag[0])
			sudden_drop_flag[0] = false;
		demandAbove25[0]=0;
		evsedcstatus.EVSEPresentCurrent = 0;
		evsedcstatus.EVSEPresentVoltage = 0;
		if(no_of_modules_alive[0]>0)
			countactivemodule = no_of_modules_alive[0];
		if(1 == GPIO_PinRead(GPIO2, 19U))
		{
			display("\n\rF24",5);
			GPIO_PinWrite(GPIO2, 19U, 0U);
		}
		if(chargeinfo_1.StateMachineState_1 <= 0x01 || chargeinfo_1.StateMachineState_1 >= 0x07)
		{
			//Turn OFF C2, C3, C5, C6 if already ON
			if(1 == GPIO_PinRead(GPIO2, 20U))
			{
				GPIO_PinWrite(GPIO2, 20U, 0U);
				display("\n\rF25",5);
			}
			if(no_of_modules_alive[1]>0)
				countactivemodule2 = no_of_modules_alive[1];
			if(moduleType == Tonhe)
			{
				module_parameter_setting_broadcast.module_processing_message_flag = 0x0;
				module_start_stop_broadcast.module_processing_message_flag = 0x0;
				for(uint8_t i=1; i<1+MODULE_MAX_ADDRESS; i++)
				{
					module_parameter_setting_broadcast.module_processing_message_flag |= 0x01<<(i-1);
					module_start_stop_broadcast.module_processing_message_flag |= 0x01<<(i-1);
				}
				module_parameter_setting_broadcast.charging_current = (float)(0.033);
				module_start_stop_broadcast.module_start_stop = stop;
			}
			else
			{
				if(moduleType == Maxwell)
				{
				for(int j=1; j<=MODULE_MAX_ADDRESS; j++)
				{
					bootMaxwell[j-1] = SHUTDOWN;
					maxwell_parameter[j-1].setcurrentlimit = (float)(0.033);
				}
				}
				else
				{
					for(int j=1; j<=no_of_guns; j++)
					{
						maxwell_parameter_intragroup_broadcast[j-1].setboot = SHUTDOWN;
						maxwell_parameter_intragroup_broadcast[j-1].setcurrentlimit = (float)(0.033);
					}
				}
			}
		}
		if(evdisconnect_reset_flag[0] == 0)
		{
//			EV_INITIAL_PRECHARGE_V[0] = 200;
			counter_evdisconnect[0] = 0;
//		if(dcmetercommcounter && !dcmetercommfailure && energy_calc_on_meterfault[0])
//		{
//			startenergycounterflag[0] = 0;
//			energy_calc_on_meterfault[0] = 0;
//			param[12] = param[12] + param[14] * (float)(energycounter[0] / (uint32_t)(3600 * 100000));
//			finalEnergy = param[12];
//		}
		SessionEnergyConsumption = finalEnergy - initialEnergy;
		StartSOC = initialSOC;
		EndSOC = finalSOC;
		charginginitialSOC = 0;
		if(evsedcstatus.EVSEStatusCode == 0x01)
			evsedcstatus.EVSEStatusCode = 0x02;
		if(((gunstatus>0 && gunstatus != 3) || (auto_charge_flag && gunstatus != 3)) && ((gun_command>0 && gun_command != 3) || (auto_charge_flag && gun_command != 3)) && (!GPIO_PinRead(GPIO2, 1U)))
		{
			display("\n\rV-ERROR3\n\r", 12);
			plc1_vehicle_error = 1;
			if(plc1_vehicle_error)
				gunstatus = 3;
			if(session_end_reason[0] == 30)
				session_end_reason[0] = 26;
		    type_of_data = TRANSACTION; connector = 1; start_stop = STOP; reason = VEHICLE1ERROR; TRID = transaction_id[0]; meterval = SessionEnergyConsumption*1000; cost = 0; soc = finalSOC;
		    vehiclemac[0] = (uint8_t)(evmacaddress_0.evmacaddress>>MSDW_LSW_MSB_SHIFT);
		    vehiclemac[1] = (uint8_t)(evmacaddress_0.evmacaddress>>MSDW_LSW_LSB_SHIFT);
		    vehiclemac[2] = (uint8_t)(evmacaddress_0.evmacaddress>>MSW_MSB_SHIFT);
		    vehiclemac[3] = (uint8_t)(evmacaddress_0.evmacaddress>>MSW_LSB_SHIFT);
		    vehiclemac[4] = (uint8_t)(evmacaddress_0.evmacaddress>>LSW_MSB_SHIFT);
		    vehiclemac[5] = (uint8_t)(evmacaddress_0.evmacaddress>>LSW_LSB_SHIFT);
//		    if(SDCARD_enable_flag)
		    	DATA_LOG();
		}
		if(plc_status[8] == 1 && !plc1_vehicle_error)
		{
			plc_status[8] = 0;
		    type_of_data = TRANSACTION; connector = 1; start_stop = STOP; TRID = transaction_id[0]; meterval = SessionEnergyConsumption*1000; cost = 0; soc = finalSOC;
		    vehiclemac[0] = (uint8_t)(evmacaddress_0.evmacaddress>>MSDW_LSW_MSB_SHIFT);
		    vehiclemac[1] = (uint8_t)(evmacaddress_0.evmacaddress>>MSDW_LSW_LSB_SHIFT);
		    vehiclemac[2] = (uint8_t)(evmacaddress_0.evmacaddress>>MSW_MSB_SHIFT);
		    vehiclemac[3] = (uint8_t)(evmacaddress_0.evmacaddress>>MSW_LSB_SHIFT);
		    vehiclemac[4] = (uint8_t)(evmacaddress_0.evmacaddress>>LSW_MSB_SHIFT);
		    vehiclemac[5] = (uint8_t)(evmacaddress_0.evmacaddress>>LSW_LSB_SHIFT);
//		    if(SDCARD_enable_flag)
		    	DATA_LOG();
		}

		if(chargingMode == 1)
			chargingMode = 0;
		else if(chargingMode == 2)
			chargingMode = 0;

		if(gunstatus_display_finished_timeout != PLC_RESET_COUNTER)
			gunstatus_display_finished_timeout++;

		if(auto_charge_flag)
		{
			autocharge_gun_command = 3;
//			autocharge_macid = 0;
			if(!dual_gun_simultaneous_charging_flag[1])
			{
				autocharge_authorize_mac_flag = 0;
				autocharge_macid = 0;
			}
		}

//		qrcode_macid_reset(1);

		SNVS_HP_RTC_GetDatetime(SNVS_PERIPHERAL, &date_time);
		stop_time[0].year = date_time.year;
		stop_time[0].month = date_time.month;
		stop_time[0].day = date_time.day;
		stop_time[0].hour = date_time.hour;
		stop_time[0].minute = date_time.minute;
		stop_time[0].second = date_time.second;
		}
		display("STOPCHARGE\n\r", 12);
	}
	else if(chargeinfo.StateMachineState == 0x09)
	{
		plc_status[1] = 0;plc_status[2] = 0;plc_status[3] = 0;plc_status[4] = 0;
		plc_status[5] = 0;plc_status[6] = 0;plc_status[7] = 0;plc_status[8] = 0;
		plc_status[10] = 1;plc_status[11] = 1;plc_status[12] = 1;
		chargingscalingfactor = 1.0;
		if(sudden_drop_flag[0])
			sudden_drop_flag[0] = false;
		demandAbove25[0]=0;
		evsedcstatus.EVSEPresentCurrent = 0;
		evsedcstatus.EVSEPresentVoltage = 0;
		if(no_of_modules_alive[0]>0)
			countactivemodule = no_of_modules_alive[0];
		if(1 == GPIO_PinRead(GPIO2, 19U))
		{
			display("\n\rF26",5);
			GPIO_PinWrite(GPIO2, 19U, 0U);
		}
		if(chargeinfo_1.StateMachineState_1 <= 0x01 || chargeinfo_1.StateMachineState_1 >= 0x07)
		{
			//Turn OFF C2, C3, C5, C6 if already ON
			if(1 == GPIO_PinRead(GPIO2, 20U))
			{
				GPIO_PinWrite(GPIO2, 20U, 0U);
				display("\n\rF27",5);
			}
			if(no_of_modules_alive[1]>0)
				countactivemodule2 = no_of_modules_alive[1];
			if(moduleType == Tonhe)
			{
				module_parameter_setting_broadcast.module_processing_message_flag = 0x0;
				module_start_stop_broadcast.module_processing_message_flag = 0x0;
				for(uint8_t i=1; i<1+MODULE_MAX_ADDRESS; i++)
				{
					module_parameter_setting_broadcast.module_processing_message_flag |= 0x01<<(i-1);
					module_start_stop_broadcast.module_processing_message_flag |= 0x01<<(i-1);
				}
				module_parameter_setting_broadcast.charging_current = (float)(0.033);
				module_start_stop_broadcast.module_start_stop = stop;
			}
			else
			{
				if(moduleType == Maxwell)
				{
				for(int j=1; j<=MODULE_MAX_ADDRESS; j++)
				{
					bootMaxwell[j-1] = SHUTDOWN;
					maxwell_parameter[j-1].setcurrentlimit = (float)(0.033);
				}
				}
				else
				{
					for(int j=1; j<=no_of_guns; j++)
					{
						maxwell_parameter_intragroup_broadcast[j-1].setboot = SHUTDOWN;
						maxwell_parameter_intragroup_broadcast[j-1].setcurrentlimit = (float)(0.033);
					}
				}
			}
		}
		if(evdisconnect_reset_flag[0] == 0)
		{
//			EV_INITIAL_PRECHARGE_V[0] = 200;
			counter_evdisconnect[0] = 0;
//		if(dcmetercommcounter && !dcmetercommfailure && energy_calc_on_meterfault[0])
//		{
//			startenergycounterflag[0] = 0;
//			energy_calc_on_meterfault[0] = 0;
//			param[12] = param[12] + param[14] * (float)(energycounter[0] / (uint32_t)(3600 * 100000));
//			finalEnergy = param[12];
//		}
		SessionEnergyConsumption = finalEnergy - initialEnergy;
		StartSOC = initialSOC;
		EndSOC = finalSOC;
		charginginitialSOC = 0;
		if(evsedcstatus.EVSEStatusCode == 0x01)
			evsedcstatus.EVSEStatusCode = 0x02;
		if(((gunstatus>0 && gunstatus != 3) || (auto_charge_flag && gunstatus != 3)) && ((gun_command>0 && gun_command != 3) || (auto_charge_flag && gun_command != 3)) && (!GPIO_PinRead(GPIO2, 1U)))
		{
			display("\n\rV-ERROR3\n\r", 12);
			plc1_vehicle_error = 1;
			if(plc1_vehicle_error)
				gunstatus = 3;
			if(session_end_reason[0] == 30)
				session_end_reason[0] = 26;
		    type_of_data = TRANSACTION; connector = 1; start_stop = STOP; reason = VEHICLE1ERROR; TRID = transaction_id[0]; meterval = SessionEnergyConsumption*1000; cost = 0; soc = finalSOC;
		    vehiclemac[0] = (uint8_t)(evmacaddress_0.evmacaddress>>MSDW_LSW_MSB_SHIFT);
		    vehiclemac[1] = (uint8_t)(evmacaddress_0.evmacaddress>>MSDW_LSW_LSB_SHIFT);
		    vehiclemac[2] = (uint8_t)(evmacaddress_0.evmacaddress>>MSW_MSB_SHIFT);
		    vehiclemac[3] = (uint8_t)(evmacaddress_0.evmacaddress>>MSW_LSB_SHIFT);
		    vehiclemac[4] = (uint8_t)(evmacaddress_0.evmacaddress>>LSW_MSB_SHIFT);
		    vehiclemac[5] = (uint8_t)(evmacaddress_0.evmacaddress>>LSW_LSB_SHIFT);
//		    if(SDCARD_enable_flag)
		    	DATA_LOG();
		}
		if(plc_status[9] == 1 && !plc1_vehicle_error)
		{
			plc_status[9] = 0;
		    type_of_data = TRANSACTION; connector = 1; start_stop = STOP; TRID = transaction_id[0]; meterval = SessionEnergyConsumption*1000; cost = 0; soc = finalSOC;
		    vehiclemac[0] = (uint8_t)(evmacaddress_0.evmacaddress>>MSDW_LSW_MSB_SHIFT);
		    vehiclemac[1] = (uint8_t)(evmacaddress_0.evmacaddress>>MSDW_LSW_LSB_SHIFT);
		    vehiclemac[2] = (uint8_t)(evmacaddress_0.evmacaddress>>MSW_MSB_SHIFT);
		    vehiclemac[3] = (uint8_t)(evmacaddress_0.evmacaddress>>MSW_LSB_SHIFT);
		    vehiclemac[4] = (uint8_t)(evmacaddress_0.evmacaddress>>LSW_MSB_SHIFT);
		    vehiclemac[5] = (uint8_t)(evmacaddress_0.evmacaddress>>LSW_LSB_SHIFT);
//		    if(SDCARD_enable_flag)
		    	DATA_LOG();
		}

		if(chargingMode == 1)
			chargingMode = 0;
		else if(chargingMode == 2)
			chargingMode = 0;

		if(gunstatus_display_finished_timeout != PLC_RESET_COUNTER)
			gunstatus_display_finished_timeout++;

		if(auto_charge_flag)
		{
			autocharge_gun_command = 3;
//			autocharge_macid = 0;
			if(!dual_gun_simultaneous_charging_flag[1])
			{
				autocharge_authorize_mac_flag = 0;
				autocharge_macid = 0;
			}
		}

//		qrcode_macid_reset(1);

		SNVS_HP_RTC_GetDatetime(SNVS_PERIPHERAL, &date_time);
		stop_time[0].year = date_time.year;
		stop_time[0].month = date_time.month;
		stop_time[0].day = date_time.day;
		stop_time[0].hour = date_time.hour;
		stop_time[0].minute = date_time.minute;
		stop_time[0].second = date_time.second;
		}
		display("SESSIONSTOP\n\r", 13);
	}
	else if(chargeinfo.StateMachineState == 0x0a)
	{
		display("\n\rplc state : ", 14);
		displaydecimaldata8bit(&plc_state[0], 1);
		display("\n\r", 2);
		plc_status[1] = 0;plc_status[2] = 0;plc_status[3] = 0;plc_status[4] = 0;
		plc_status[5] = 0;plc_status[6] = 0;plc_status[7] = 0;plc_status[8] = 0;
		plc_status[9] = 0;plc_status[10] = 0;plc_status[11] = 1;plc_status[12] = 1;
		chargingscalingfactor = 1.0;
		demandAbove25[0]=0;
		if(sudden_drop_flag[0])
			sudden_drop_flag[0] = false;
		evsedcstatus.EVSEPresentCurrent = 0;
		evsedcstatus.EVSEPresentVoltage = 0;
		if(no_of_modules_alive[0]>0)
			countactivemodule = no_of_modules_alive[0];
		if(1 == GPIO_PinRead(GPIO2, 19U))
		{
			display("\n\rF28",5);
			GPIO_PinWrite(GPIO2, 19U, 0U);
		}
		if(chargeinfo_1.StateMachineState_1 <= 0x01 || chargeinfo_1.StateMachineState_1 >= 0x07)
		{
			//Turn OFF C2, C3, C5, C6 if already ON
			if(1 == GPIO_PinRead(GPIO2, 20U))
			{
				GPIO_PinWrite(GPIO2, 20U, 0U);
				display("\n\rF29",5);
			}
			if(no_of_modules_alive[1]>0)
				countactivemodule2 = no_of_modules_alive[1];
			if(moduleType == Tonhe)
			{
				module_parameter_setting_broadcast.module_processing_message_flag = 0x0;
				module_start_stop_broadcast.module_processing_message_flag = 0x0;
				for(uint8_t i=1; i<1+MODULE_MAX_ADDRESS; i++)
				{
					module_parameter_setting_broadcast.module_processing_message_flag |= 0x01<<(i-1);
					module_start_stop_broadcast.module_processing_message_flag |= 0x01<<(i-1);
				}
				module_parameter_setting_broadcast.charging_current = (float)(0.033);
				module_start_stop_broadcast.module_start_stop = stop;
			}
			else
			{
				if(moduleType == Maxwell)
				{
				for(int j=1; j<=MODULE_MAX_ADDRESS; j++)
				{
					bootMaxwell[j-1] = SHUTDOWN;
					maxwell_parameter[j-1].setcurrentlimit = (float)(0.033);
				}
				}
				else
				{
					for(int j=1; j<=no_of_guns; j++)
					{
						maxwell_parameter_intragroup_broadcast[j-1].setboot = SHUTDOWN;
						maxwell_parameter_intragroup_broadcast[j-1].setcurrentlimit = (float)(0.033);
					}
				}
			}
		}
		bool temp_powerloss = !GPIO_PinRead(GPIO2, 1);
		display_data_temporary(&temp_powerloss);
		if(evdisconnect_reset_flag[0] == 0)
		{
//			EV_INITIAL_PRECHARGE_V[0] = 200;
//		pluggedIN = 0;
//		if(dcmetercommcounter && !dcmetercommfailure && energy_calc_on_meterfault[0])
//		{
//			startenergycounterflag[0] = 0;
//			energy_calc_on_meterfault[0] = 0;
//			param[12] = param[12] + param[14] * (float)(energycounter[0] / (uint32_t)(3600 * 100000));
//			finalEnergy = param[12];
//		}
		SessionEnergyConsumption = finalEnergy - initialEnergy;
		StartSOC = initialSOC;
		EndSOC = finalSOC;
		charginginitialSOC = 0;
		if(evsedcstatus.EVSEStatusCode == 0x01)
			evsedcstatus.EVSEStatusCode = 0x02;
		counter_evdisconnect[0] = 0;
		if(((gunstatus>0 && gunstatus != 3) || (auto_charge_flag && gunstatus != 3)) && ((gun_command>0 && gun_command != 3) || (auto_charge_flag && gun_command != 3)) && temp_powerloss)
		{
			display("\n\rV-ERROR1\n\r", 12);
			plc1_vehicle_error = 1;
			if(plc1_vehicle_error)
				gunstatus = 3;
			if(session_end_reason[0] == 30)
				session_end_reason[0] = 26;
		    type_of_data = TRANSACTION; connector = 1; start_stop = STOP; TRID = transaction_id[0]; meterval = SessionEnergyConsumption*1000; cost = 0; soc = finalSOC;
		    vehiclemac[0] = (uint8_t)(evmacaddress_0.evmacaddress>>MSDW_LSW_MSB_SHIFT);
		    vehiclemac[1] = (uint8_t)(evmacaddress_0.evmacaddress>>MSDW_LSW_LSB_SHIFT);
		    vehiclemac[2] = (uint8_t)(evmacaddress_0.evmacaddress>>MSW_MSB_SHIFT);
		    vehiclemac[3] = (uint8_t)(evmacaddress_0.evmacaddress>>MSW_LSB_SHIFT);
		    vehiclemac[4] = (uint8_t)(evmacaddress_0.evmacaddress>>LSW_MSB_SHIFT);
		    vehiclemac[5] = (uint8_t)(evmacaddress_0.evmacaddress>>LSW_LSB_SHIFT);
//		    if(SDCARD_enable_flag)
		    	DATA_LOG();
		}

		if(chargingMode == 1)
			chargingMode = 0;
		else if(chargingMode == 2)
			chargingMode = 0;

		if(gunstatus_display_finished_timeout != PLC_RESET_COUNTER)
			gunstatus_display_finished_timeout++;

		if(auto_charge_flag)
		{
			autocharge_gun_command = 3;
//			autocharge_macid = 0;
			if(!dual_gun_simultaneous_charging_flag[1])
			{
				autocharge_authorize_mac_flag = 0;
				autocharge_macid = 0;
			}
		}

//		qrcode_macid_reset(1);

		SNVS_HP_RTC_GetDatetime(SNVS_PERIPHERAL, &date_time);
		stop_time[0].year = date_time.year;
		stop_time[0].month = date_time.month;
		stop_time[0].day = date_time.day;
		stop_time[0].hour = date_time.hour;
		stop_time[0].minute = date_time.minute;
		stop_time[0].second = date_time.second;
		}
		else
		{
			if(((gunstatus>0 && gunstatus != 3) || (auto_charge_flag && gunstatus != 3)) && ((gun_command>0 && gun_command != 3) || (auto_charge_flag && gun_command != 3)) && (!GPIO_PinRead(GPIO2, 1)))
			{
				if(counter_evdisconnect[0] >= MAX_RETRY_CYCLES)
				{
					display("\n\rV-ERROR2\n\r", 12);
					plc1_vehicle_error = 1;
					if(plc1_vehicle_error)
						gunstatus = 3;
				if(session_end_reason[0] == 30)
					session_end_reason[0] = 26;
				counter_evdisconnect[0] = 0;
				evdisconnect_reset_flag[0] = 0;
				evsedcstatus.EVSEStatusCode = 0x2;
			    type_of_data = TRANSACTION; connector = 1; start_stop = STOP; TRID = transaction_id[0]; meterval = SessionEnergyConsumption*1000; cost = 0; soc = finalSOC;
			    vehiclemac[0] = (uint8_t)(evmacaddress_0.evmacaddress>>MSDW_LSW_MSB_SHIFT);
			    vehiclemac[1] = (uint8_t)(evmacaddress_0.evmacaddress>>MSDW_LSW_LSB_SHIFT);
			    vehiclemac[2] = (uint8_t)(evmacaddress_0.evmacaddress>>MSW_MSB_SHIFT);
			    vehiclemac[3] = (uint8_t)(evmacaddress_0.evmacaddress>>MSW_LSB_SHIFT);
			    vehiclemac[4] = (uint8_t)(evmacaddress_0.evmacaddress>>LSW_MSB_SHIFT);
			    vehiclemac[5] = (uint8_t)(evmacaddress_0.evmacaddress>>LSW_LSB_SHIFT);
			    DATA_LOG();
				if(chargingMode == 1)
					chargingMode = 0;
				else if(chargingMode == 2)
					chargingMode = 0;

				if(gunstatus_display_finished_timeout != PLC_RESET_COUNTER)
					gunstatus_display_finished_timeout++;

				if(auto_charge_flag)
				{
					autocharge_gun_command = 3;
//					autocharge_macid = 0;
					if(!dual_gun_simultaneous_charging_flag[1])
					{
						autocharge_authorize_mac_flag = 0;
						autocharge_macid = 0;
					}
				}

//				qrcode_macid_reset(1);

				}
				else
				{
				if(evdisconnect_reset_flag[0] == 1)
				{
//					counter_evdisconnect[0]++;
					if(gunstatus_display_finished_timeout != PLC_RESET_COUNTER)
					{
						gunstatus_display_finished_timeout = PLC_RESET_COUNTER;
						display("EVDIS: ", 7);
						displaydecimaldata8bit(&counter_evdisconnect[0], 1);
						display("\n\r", 2);
						counter_evdisconnect[0]++;
					}
				}
				}
			}
		}
		display("SHUTOFF\n\r", 9);
	}
	else if(chargeinfo.StateMachineState == 0x0b)
	{
		plc_status[1] = 0;plc_status[2] = 0;plc_status[3] = 0;plc_status[4] = 0;
		plc_status[5] = 0;plc_status[6] = 0;plc_status[7] = 0;plc_status[8] = 0;
		plc_status[9] = 0;plc_status[10] = 0;plc_status[11] = 0;plc_status[12] = 1;
		display("PAUSED\n\r", 8);
	}
	else if(chargeinfo.StateMachineState == 0x0c)
	{
		display("\n\rplc state : ", 14);
		displaydecimaldata8bit(&plc_state[0], 1);
		display("\n\r", 2);
		chargingscalingfactor = 1.0;
		demandAbove25[0]=0;
		if(sudden_drop_flag[0])
			sudden_drop_flag[0] = false;
		plc_status[1] = 0;plc_status[2] = 0;plc_status[3] = 0;plc_status[4] = 0;
		plc_status[5] = 0;plc_status[6] = 0;plc_status[7] = 0;plc_status[8] = 0;
		plc_status[9] = 0;plc_status[10] = 0;plc_status[11] = 0;plc_status[12] = 0;
		evsedcstatus.EVSEPresentCurrent = 0;
		evsedcstatus.EVSEPresentVoltage = 0;
		if(no_of_modules_alive[0]>0)
			countactivemodule = no_of_modules_alive[0];
		if(1 == GPIO_PinRead(GPIO2, 19U))
		{
			display("\n\rF30",5);
			GPIO_PinWrite(GPIO2, 19U, 0U);
		}
		if(chargeinfo_1.StateMachineState_1 <= 0x01 || chargeinfo_1.StateMachineState_1 >= 0x07)
		{
			//Turn OFF C2, C3, C5, C6 if already ON
			if(1 == GPIO_PinRead(GPIO2, 20U))
			{
				GPIO_PinWrite(GPIO2, 20U, 0U);
				display("\n\rF31",5);
			}
			if(no_of_modules_alive[1]>0)
				countactivemodule2 = no_of_modules_alive[1];
			if(moduleType == Tonhe)
			{
				module_parameter_setting_broadcast.module_processing_message_flag = 0x0;
				module_start_stop_broadcast.module_processing_message_flag = 0x0;
				for(uint8_t i=1; i<1+MODULE_MAX_ADDRESS; i++)
				{
					module_parameter_setting_broadcast.module_processing_message_flag |= 0x01<<(i-1);
					module_start_stop_broadcast.module_processing_message_flag |= 0x01<<(i-1);
				}
				module_parameter_setting_broadcast.charging_current = (float)(0.033);
				module_start_stop_broadcast.module_start_stop = stop;
			}
			else
			{
				if(moduleType == Maxwell)
				{
				for(int j=1; j<=MODULE_MAX_ADDRESS; j++)
				{
					bootMaxwell[j-1] = SHUTDOWN;
					maxwell_parameter[j-1].setcurrentlimit = (float)(0.033);
				}
				}
				else
				{
					for(int j=1; j<=no_of_guns; j++)
					{
						maxwell_parameter_intragroup_broadcast[j-1].setboot = SHUTDOWN;
						maxwell_parameter_intragroup_broadcast[j-1].setcurrentlimit = (float)(0.033);
					}
				}
			}
		}
		bool temp_powerloss = !GPIO_PinRead(GPIO2, 1);
		display_data_temporary(&temp_powerloss);
		if(evdisconnect_reset_flag[0] == 0)
		{
//			EV_INITIAL_PRECHARGE_V[0] = 200;
//		pluggedIN = 0;
//		if(dcmetercommcounter && !dcmetercommfailure && energy_calc_on_meterfault[0])
//		{
//			startenergycounterflag[0] = 0;
//			energy_calc_on_meterfault[0] = 0;
//			param[12] = param[12] + param[14] * (float)(energycounter[0] / (uint32_t)(3600 * 100000));
//			finalEnergy = param[12];
//		}
		SessionEnergyConsumption = finalEnergy - initialEnergy;
		StartSOC = initialSOC;
		EndSOC = finalSOC;
		charginginitialSOC = 0;
		if(evsedcstatus.EVSEStatusCode == 0x01)
			evsedcstatus.EVSEStatusCode = 0x02;
		counter_evdisconnect[0] = 0;
		if(((gunstatus>0 && gunstatus != 3) || (auto_charge_flag && gunstatus != 3)) && ((gun_command>0 && gun_command != 3) || (auto_charge_flag && gun_command != 3)) && temp_powerloss)
		{
			display("\n\rV-ERROR3\n\r", 12);
			plc1_vehicle_error = 1;
			if(plc1_vehicle_error)
				gunstatus = 3;
			if(session_end_reason[0] == 30)
				session_end_reason[0] = 26;
		    type_of_data = TRANSACTION; connector = 1; start_stop = STOP; reason = VEHICLE1ERROR; TRID = transaction_id[0]; meterval = SessionEnergyConsumption*1000; cost = 0; soc = finalSOC;
		    vehiclemac[0] = (uint8_t)(evmacaddress_0.evmacaddress>>MSDW_LSW_MSB_SHIFT);
		    vehiclemac[1] = (uint8_t)(evmacaddress_0.evmacaddress>>MSDW_LSW_LSB_SHIFT);
		    vehiclemac[2] = (uint8_t)(evmacaddress_0.evmacaddress>>MSW_MSB_SHIFT);
		    vehiclemac[3] = (uint8_t)(evmacaddress_0.evmacaddress>>MSW_LSB_SHIFT);
		    vehiclemac[4] = (uint8_t)(evmacaddress_0.evmacaddress>>LSW_MSB_SHIFT);
		    vehiclemac[5] = (uint8_t)(evmacaddress_0.evmacaddress>>LSW_LSB_SHIFT);
//		    if(SDCARD_enable_flag)
		    	DATA_LOG();
		}

		if(chargingMode == 1)
			chargingMode = 0;
		else if(chargingMode == 2)
			chargingMode = 0;

		if(gunstatus_display_finished_timeout != PLC_RESET_COUNTER)
			gunstatus_display_finished_timeout++;

		if(auto_charge_flag)
		{
			autocharge_gun_command = 3;
//			autocharge_macid = 0;
			if(!dual_gun_simultaneous_charging_flag[1])
			{
				autocharge_authorize_mac_flag = 0;
				autocharge_macid = 0;
			}
		}

//		qrcode_macid_reset(1);

		SNVS_HP_RTC_GetDatetime(SNVS_PERIPHERAL, &date_time);
		stop_time[0].year = date_time.year;
		stop_time[0].month = date_time.month;
		stop_time[0].day = date_time.day;
		stop_time[0].hour = date_time.hour;
		stop_time[0].minute = date_time.minute;
		stop_time[0].second = date_time.second;
		}
		else
		{
			if(((gunstatus>0 && gunstatus != 3) || (auto_charge_flag && gunstatus != 3)) && ((gun_command>0 && gun_command != 3) || (auto_charge_flag && gun_command != 3)) && (!GPIO_PinRead(GPIO2, 1)))
			{
				if(counter_evdisconnect[0] >= MAX_RETRY_CYCLES)
				{
					display("\n\rV-ERROR4\n\r", 12);
					plc1_vehicle_error = 1;
					if(plc1_vehicle_error)
						gunstatus = 3;
				if(session_end_reason[0] == 30)
					session_end_reason[0] = 26;
				counter_evdisconnect[0] = 0;
				evdisconnect_reset_flag[0] = 0;
				evsedcstatus.EVSEStatusCode = 0x2;
			    type_of_data = TRANSACTION; connector = 1; start_stop = STOP; TRID = transaction_id[0]; meterval = SessionEnergyConsumption*1000; cost = 0; soc = finalSOC;
			    vehiclemac[0] = (uint8_t)(evmacaddress_0.evmacaddress>>MSDW_LSW_MSB_SHIFT);
			    vehiclemac[1] = (uint8_t)(evmacaddress_0.evmacaddress>>MSDW_LSW_LSB_SHIFT);
			    vehiclemac[2] = (uint8_t)(evmacaddress_0.evmacaddress>>MSW_MSB_SHIFT);
			    vehiclemac[3] = (uint8_t)(evmacaddress_0.evmacaddress>>MSW_LSB_SHIFT);
			    vehiclemac[4] = (uint8_t)(evmacaddress_0.evmacaddress>>LSW_MSB_SHIFT);
			    vehiclemac[5] = (uint8_t)(evmacaddress_0.evmacaddress>>LSW_LSB_SHIFT);
			    DATA_LOG();

			    if(chargingMode == 1)
					chargingMode = 0;
				else if(chargingMode == 2)
					chargingMode = 0;

				if(gunstatus_display_finished_timeout != PLC_RESET_COUNTER)
					gunstatus_display_finished_timeout++;

				if(auto_charge_flag)
				{
					autocharge_gun_command = 3;
//					autocharge_macid = 0;
					if(!dual_gun_simultaneous_charging_flag[1])
					{
						autocharge_authorize_mac_flag = 0;
						autocharge_macid = 0;
					}
				}

//				qrcode_macid_reset(1);

				}
				else
				{
				if(evdisconnect_reset_flag[0] == 1)
				{
//					counter_evdisconnect[0]++;
					if(gunstatus_display_finished_timeout != PLC_RESET_COUNTER)
					{
						gunstatus_display_finished_timeout = PLC_RESET_COUNTER;
						display("EVDIS: ", 7);
						displaydecimaldata8bit(&counter_evdisconnect[0], 1);
						display("\n\r", 2);
						counter_evdisconnect[0]++;
					}
				}
				}
			}
		}
		display("ERROR\n\r", 7);
	}


	if(chargeinfo_1.StateMachineState_1 == 0x00)
	{
//		if((evsedcstatus_1.EVSEStatusCode_1 == 0x02 || evsedcstatus_1.EVSEStatusCode_1 == 0x05)/* && (plc2_status[7] == 0 || plc2_status[8] == 0 || plc2_status[9] == 0 || plc2_status[10] == 0 || plc2_status[11] == 0 || plc2_status[12] == 0)*/)
//			evsedcstatus_1.EVSEStatusCode_1 = 0x00;
		plc_state[1] = 1;
		chargingscalingfactor2 = 1.0;
		plc2_status[1] = 1;plc2_status[2] = 1;plc2_status[3] = 1;plc2_status[4] = 1;
		plc2_status[5] = 1;plc2_status[6] = 1;plc2_status[7] = 1;plc2_status[8] = 1;
		plc2_status[9] = 1;plc2_status[10] = 1;plc2_status[11] = 1;plc2_status[12] = 1;
//		startenergycounterflag[1] = 0;
//		energy_calc_on_meterfault[1] = 1;
//		energycounter[1] = 0;
		overcurrent[1] = 0;
		undervoltage[1] = 0;
//		rfid_auth_flag_onetime_update2 = 0;
		if(evdisconnect_reset_flag[1] == 0 && unlock_connector_flag[1] == 0)
			gunstatus2_display_finished_timeout=0;
//		chargingMode2 = 0;
//		initialEnergy2 = param[15];
		finalEnergy2 = param[15];
		SessionEnergyConsumption2 = finalEnergy2 - initialEnergy2;
//		initialEnergy = param[12];
		StartSOC2 = initialSOC2;
		EndSOC2 = finalSOC2;
		charginginitialSOC2 = 0;
		RFID_REMOTE_STOP_FLAG[1] = 0;
		if(sudden_drop_flag[1])
			sudden_drop_flag[1] = false;
//		EV_INITIAL_PRECHARGE_V[1] = 200;

//		if(auto_charge_flag && autocharge_gun_command2 == 3)
//		{
//			autocharge_gun_command2 = 0;
//			delay38Completed = false;
//			delay15flag = false;
//			autocharge_macid = 0;
//			autocharge_authorize_mac_flag = 0;
//		}
//		if(auto_charge_flag && reset_autocharge_gun_command2_flag == 1 && autocharge_gun_command2 == 2)
//		{
//			autocharge_gun_command2 = 0;
//			autocharge_macid = 0;
//			reset_autocharge_gun_command2_flag = 0;
//		}
//		if(chargeinfo.StateMachineState == 0x00)
//		{
//			if(1 == GPIO_PinRead(GPIO2, 22U))
//				GPIO_PinWrite(GPIO2, 22U, 0U);
//			PEMComm = 0;
//		}
		//Turn off C2 & C5 if already ON
		if(1 == GPIO_PinRead(GPIO2, 21U))
			GPIO_PinWrite(GPIO2, 21U, 0U);
//		if((chargeinfo.StateMachineState == 0x05 || chargeinfo.StateMachineState == 0x06) && !dcmetercommfailure && !plc_failure && !plc1_vehicle_error)
//		{
////			if((readalarmstatus[0] != 0x00400000 && readalarmstatus[0] != 0x00000000) || PEMcommflag[0] || (readalarmstatus[1] != 0x00400000 && readalarmstatus[1] != 0x00000000) || PEMcommflag[1])
////				countactivemodule=1;
////			else
////				countactivemodule=2;
////			countactivemodule2=1;
////			gunstatus2 = 0;
//			if((readalarmstatus[0] == 0x00400000 || readalarmstatus[0] == 0x00000000) && !PEMcommflag[0] && (readalarmstatus[1] == 0x00400000 || readalarmstatus[1] == 0x00000000) && !PEMcommflag[1])
//			{
//				C3C6TURNONDELAY++;
//				if(C3C6TURNONDELAY>5)
//				{
//					//Turn ON C3 and C6 if already OFF
//					if(0 == GPIO_PinRead(GPIO2, 20U))
//						GPIO_PinWrite(GPIO2, 20U, 1U);
//					C3C6TURNONDELAY = 0;
//				}
//			}
//		}
//		if(evsedcstatus_1.EVSEStatusCode_1 != 0x01 && (gun_command2 == 0 || gun_command2 == 3 || plug_n_play2))
//		{
////			gunstatus = 0;
//			counter_evdisconnect[1] = 0;
//			evdisconnect_reset_flag[1] = 0;
//			if(counter_gunstatus_0[1] >= 5)
//			{
////				gunstatus2 = 0;
//				if(gunstatus2 != 0)
//				{
//				SNVS_HP_RTC_GetDatetime(SNVS_PERIPHERAL, &date_time);
//				stop_time[1].year = date_time.year;
//				stop_time[1].month = date_time.month;
//				stop_time[1].day = date_time.day;
//				stop_time[1].hour = date_time.hour;
//				stop_time[1].minute = date_time.minute;
//				stop_time[1].second = date_time.second;
//				if(auto_charge_flag)
//				{
//					autocharge_gun_command2 = 3;
////					autocharge_macid = 0;
//					if(!dual_gun_simultaneous_charging_flag[0])
//					{
//						autocharge_authorize_mac_flag = 0;
//						autocharge_macid = 0;
//					}
//					evsedcstatus_1.EVSEProcessingCA_1 = 0x03;
//					evsedcstatus_1.EVSEProcessingCC_1 = 0x03;
//					evsedcstatus_1.EVSEProcessingCPD_1 = 0x03;
//				}
//				}
////				if(gunstatus2 == 5)
//					gunstatus2 = 0;
//				counter_gunstatus_0[1] = 0;
//
////				qrcode_macid_reset(2);
//
//			}
//			else
//			{
//				counter_gunstatus_0[1]++;
//			}
//		}
//		plc2_vehicle_error = 0;
//		evsedcstatus_1.EVSEStatusCode_1 = 0x01;
//				if(evsedcstatus_1.EVSEStatusCode_1 == 0x02 || evsedcstatus_1.EVSEStatusCode_1 == 0x05 || evsedcstatus_1.EVSEStatusCode_1 == 0x00)
//					evsedcstatus_1.EVSEStatusCode_1 = 0x00;
//				else
//					evsedcstatus_1.EVSEStatusCode_1 = 0x0C;
		if(evsedcstatus_1.EVSEStatusCode_1 == 0x01)
		{
			if(((gunstatus2>0 && gunstatus2 != 3) || (auto_charge_flag && gunstatus2 != 3)) && ((gun_command2>0 && gun_command2 != 3) || (auto_charge_flag && gun_command2 != 3)) && (!GPIO_PinRead(GPIO2, 1)))
			{
				if(counter_evdisconnect[1] >= MAX_RETRY_CYCLES)
				{
					display("\n\rV-ERROR7\n\r", 12);
					plc2_vehicle_error = 1;
					if(plc2_vehicle_error)
						gunstatus2 = 3;
				evsedcstatus_1.EVSEStatusCode_1 = 0x2;
				counter_evdisconnect[1] = 0;
				evdisconnect_reset_flag[1] = 0;
				session_end_reason[1] = 26;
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
//					autocharge_macid = 0;
					if(!dual_gun_simultaneous_charging_flag[0])
					{
						autocharge_authorize_mac_flag = 0;
						autocharge_macid = 0;
					}
					evsedcstatus_1.EVSEProcessingCA_1 = 0x03;
					evsedcstatus_1.EVSEProcessingCC_1 = 0x03;
					evsedcstatus_1.EVSEProcessingCPD_1 = 0x03;
				}

//				qrcode_macid_reset(2);

				}
				else
				{
				if(evdisconnect_reset_flag[1] == 1)
				{
//					counter_evdisconnect[0]++;
					if(gunstatus2_display_finished_timeout != PLC_RESET_COUNTER)
					{
						gunstatus2_display_finished_timeout = PLC_RESET_COUNTER;
						display("EVDIS2: ", 7);
						displaydecimaldata8bit(&counter_evdisconnect[1], 1);
						display("\n\r", 2);
						counter_evdisconnect[1]++;
					}
				}
				}
			}
		}
//		if(evsedcstatus_1.EVSEStatusCode_1 == 0x02 || evsedcstatus_1.EVSEStatusCode_1 == 0x05)
//			evsedcstatus_1.EVSEStatusCode_1 = 0x00;
		if(no_of_modules_alive[1]>0)
			countactivemodule2 = no_of_modules_alive[1];
//		plc2_vehicle_error = 0;
		setMaxVIP(2);
//		if(chargeinfo.StateMachineState != 0x06 && chargeinfo.StateMachineState != 0x05 && !dc2metercommfailure && !plc2_failure && !plc2_vehicle_error)
//		{
//			if(readalarmstatus[0] == 0x00400000 && !PEMcommflag[0] && readalarmstatus[1] == 0x00400000 && !PEMcommflag[1])
//			{
////				LPUART_WriteBlocking(debuggingLPUART, "NR21\n", 4);
////				evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
////				evsedcmaxlimit_1.EVSEMaxCurrent_1 = 100;
////				evsedcmaxlimit_1.EVSEMaxPower_1 = 30000;
//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//			}
//			if((readalarmstatus[0] == 0x00400000 && !PEMcommflag[0] && ((readalarmstatus[1] != 0x00400000 && PowerLimitfaultDisable(1, 1) && readalarmstatus[1] != 0x00000000) || PEMcommflag[1])) || (readalarmstatus[1] == 0x00400000 && !PEMcommflag[1] && ((readalarmstatus[0] != 0x00400000 && PowerLimitfaultDisable(0, 1) && readalarmstatus[0] != 0x00000000) || PEMcommflag[0])))
//			{
////				LPUART_WriteBlocking(debuggingLPUART, "NR22\n", 4);
////				evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
////				evsedcmaxlimit_1.EVSEMaxCurrent_1 = 100;
////				evsedcmaxlimit_1.EVSEMaxPower_1 = 30000;
//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//			}
//		}
//		else if((chargeinfo.StateMachineState == 0x06 || chargeinfo.StateMachineState == 0x05) && !dc2metercommfailure && !plc2_failure && !plc2_vehicle_error)
//		{
//			if((readalarmstatus[0] == 0x00000000 || PowerLimitfaultDisable(0, 0)) && !PEMcommflag[0] && (readalarmstatus[1] == 0x00000000 || PowerLimitfaultDisable(1, 0)) && !PEMcommflag[1])
//			{
////				LPUART_WriteBlocking(debuggingLPUART, "NR23\n", 4);
////				evsedcmaxlimit.EVSEMaxVoltage = 1000;
////				evsedcmaxlimit.EVSEMaxCurrent = 200;
////				evsedcmaxlimit.EVSEMaxPower = 60000;
////				evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
////				evsedcmaxlimit_1.EVSEMaxCurrent_1 = 100;
////				evsedcmaxlimit_1.EVSEMaxPower_1 = 30000;
//				evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//				evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT3;
//				evsedcmaxlimit.EVSEMaxPower = MAX_POWER3;
//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//			}
//			else
//			{
//				//				evsedcmaxlimit.EVSEMaxVoltage = 1000;
//				//				evsedcmaxlimit.EVSEMaxCurrent = 100;
//				//				evsedcmaxlimit.EVSEMaxPower = 30000;
//				//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
//				//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = 100;
//				//				evsedcmaxlimit_1.EVSEMaxPower_1 = 30000;
//				evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//				evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//				evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//			}
//			if(((readalarmstatus[0] == 0x00000000 || PowerLimitfaultDisable(0, 0)) && !PEMcommflag[0] && ((readalarmstatus[1] != 0x00400000 && PowerLimitfaultDisable(1, 1) && readalarmstatus[1] != 0x00000000) || PEMcommflag[1])) || ((readalarmstatus[1] == 0x00000000 || PowerLimitfaultDisable(1, 0)) && !PEMcommflag[1] && ((readalarmstatus[0] != 0x00400000 && PowerLimitfaultDisable(0, 1) && readalarmstatus[0] != 0x00000000) || PEMcommflag[0])))
//			{
////				LPUART_WriteBlocking(debuggingLPUART, "NR24\n", 4);
//				evsedcstatus_1.EVSEStatusCode_1 = 0x00;
////				gunstatus2_display = 13;							//Unavialable
//				gunstatus2_display = 23;							//Unavialable
//			}
//		}
		evsedcstatus_1.EVSEPresentCurrent_1 = 0x00;
		evsedcstatus_1.EVSEPresentVoltage_1 = 0x00;
//		pluggedIN2 = 0;
		if(/*pluggedIN2Counter>=50 && evdisconnect_reset_flag[1] != 0 || */(chargeinfo_1.ControlPilotState_1 == 0/* || chargeinfo_1.ControlPilotState_1 == 14 || chargeinfo_1.ControlPilotState_1 == 15*/) && pluggedIN2Counter>=4)
		{
//			pluggedIN2 = 0;
//			if(!plc2_vehicle_error || (chargeinfo_1.ControlPilotState_1 != 14 && chargeinfo_1.ControlPilotState_1 != 15))
//				pluggedIN2 = 0;
			pluggedIN2Counter = 0;
			charging_flag[1] = 0;
			rfid_auth_flag_onetime_update2 = 0;
			unplug_delay_display[1] = 1;
			if(evsedcstatus_1.EVSEStatusCode_1 == 0x01)
			{
				if(((gunstatus2>0 && gunstatus2 != 3) || (auto_charge_flag && gunstatus2 != 3)) && ((gun_command2>0 && gun_command2 != 3) || (auto_charge_flag && gun_command2 != 3)) && (!GPIO_PinRead(GPIO2, 1)))
				{
					display("\n\rV-ERROR8\n\r", 12);
					plc2_vehicle_error = 1;
					if(plc2_vehicle_error)
						gunstatus2 = 3;
				evsedcstatus_1.EVSEStatusCode_1 = 0x2;
				counter_evdisconnect[1] = 0;
				evdisconnect_reset_flag[1] = 0;
				session_end_reason[1] = 26;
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
//					autocharge_macid = 0;
					if(!dual_gun_simultaneous_charging_flag[0])
					{
						autocharge_authorize_mac_flag = 0;
						autocharge_macid = 0;
					}
					evsedcstatus_1.EVSEProcessingCA_1 = 0x03;
					evsedcstatus_1.EVSEProcessingCC_1 = 0x03;
					evsedcstatus_1.EVSEProcessingCPD_1 = 0x03;
				}

//				qrcode_macid_reset(2);

				}
			}
			else
			{
				if((gunstatus2>0 && gunstatus2 != 3) && (!GPIO_PinRead(GPIO2, 1)))
				{
					display("\n\rV-ERROR8\n\r", 12);
					plc2_vehicle_error = 1;
					if(plc2_vehicle_error)
						gunstatus2 = 3;
				counter_evdisconnect[1] = 0;
				evdisconnect_reset_flag[1] = 0;
				session_end_reason[1] = 26;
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
//					autocharge_macid = 0;
					if(!dual_gun_simultaneous_charging_flag[0])
					{
						autocharge_authorize_mac_flag = 0;
						autocharge_macid = 0;
					}
					evsedcstatus_1.EVSEProcessingCA_1 = 0x03;
					evsedcstatus_1.EVSEProcessingCC_1 = 0x03;
					evsedcstatus_1.EVSEProcessingCPD_1 = 0x03;
				}

//				qrcode_macid_reset(2);

				}
			}
//			if((!plc2_vehicle_error && chargeinfo_1.ControlPilotState_1 != 14 && chargeinfo_1.ControlPilotState_1 != 15) || plug_n_play2)
//			{
				pluggedIN2 = 0;
				if(auto_charge_flag)
					pluggedIN2 = pluggedIN2 && commissioning_var[1];
//			}
		}
//		else if(pluggedIN2Counter>=10 && evdisconnect_reset_flag[1] == 0)
//		{
//			pluggedIN2 = 0;
//			pluggedIN2Counter = 0;
//			charging_flag[1] = 0;
//			rfid_auth_flag_onetime_update2 = 0;
//			unplug_delay_display[1] = 1;
//			if(evsedcstatus_1.EVSEStatusCode_1 == 0x01)
//			{
//				if(gunstatus2 != 3 && gun_command2 != 3)
//				{
//					display("\n\rV-ERROR8\n\r", 12);
//				gunstatus2 = 3;
//				plc2_vehicle_error = 1;
//				evsedcstatus_1.EVSEStatusCode_1 = 0x5;
//				counter_evdisconnect[1] = 0;
//				evdisconnect_reset_flag[1] = 0;
//				session_end_reason[1] = 26;
//				SNVS_HP_RTC_GetDatetime(SNVS_PERIPHERAL, &date_time);
//				stop_time[1].year = date_time.year;
//				stop_time[1].month = date_time.month;
//				stop_time[1].day = date_time.day;
//				stop_time[1].hour = date_time.hour;
//				stop_time[1].minute = date_time.minute;
//				stop_time[1].second = date_time.second;
//				}
//			}
//		}
		else if(chargeinfo_1.ControlPilotState_1 == 1 || chargeinfo_1.ControlPilotState_1 == 2 || chargeinfo_1.ControlPilotState_1 == 3)
		{
			display("\n\rCP2: ", 7);
			displaydecimaldata8bit(&pluggedIN2Counter, 1);
			display("\n\r", 2);
			pluggedIN2Counter = 0;
		}
//		else if(pluggedIN2Counter>=5)
//		{
//			unplug_delay_display[1] = 1;
//			pluggedIN2Counter++;
//		}
		else
		{
//			if(pluggedIN2)
//				pluggedIN2Counter = 0;
//			else
				pluggedIN2Counter++;
		}
//		SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
		display("DISCONNECTED:2\n\r", 16);
//		LPUART_WriteBlocking(LPUART1_PERIPHERAL, "\nNS\n", 4);
	}
	else if(chargeinfo_1.StateMachineState_1 == 0x01)	//Init - plugged in
	{
//		if((evsedcstatus_1.EVSEStatusCode_1 == 0x02 || evsedcstatus_1.EVSEStatusCode_1 == 0x05)/* && (plc2_status[7] == 0 || plc2_status[8] == 0 || plc2_status[9] == 0 || plc2_status[10] == 0 || plc2_status[11] == 0 || plc2_status[12] == 0)*/)
//			evsedcstatus_1.EVSEStatusCode_1 = 0x00;
		plc_state[1] = 1;
		chargingscalingfactor2 = 1.0;
		plc2_status[1] = 0;plc2_status[2] = 1;plc2_status[3] = 1;plc2_status[4] = 1;
		plc2_status[5] = 1;plc2_status[6] = 1;plc2_status[7] = 1;plc2_status[8] = 1;
		plc2_status[9] = 1;plc2_status[10] = 1;plc2_status[11] = 1;plc2_status[12] = 1;
		delay23flag = false;
		delay46Completed = false;
		overcurrent[1] = 0;
		undervoltage[1] = 0;
//		EV_INITIAL_PRECHARGE_V[1] = 200;
//		if(auto_charge_flag && (txn_status2 == 6 || txn_status2 == 12))
//		{
//		if(evsedcstatus_1.EVSEProcessingCA_1 == 3)
//			evsedcstatus_1.EVSEProcessingCA_1 = 0x01;
//		if(evsedcstatus_1.EVSEProcessingCC_1 == 3)
//			evsedcstatus_1.EVSEProcessingCC_1 = 0x01;
//		if(evsedcstatus_1.EVSEProcessingCPD_1 == 3)
//			evsedcstatus_1.EVSEProcessingCPD_1 = 0x01;
//		}
//		if(charginginitiateflag2 == 0x01)
//		{
//			gunstatus2_display_finished_timeout=10;
//			charginginitiateflag2 = 0x00;
//			plcresetongunconnectionflag[1] = false;
//			unplug_delay_display[1] = 0;
//		}
//		if(!charginginitiateflag2 && plcresetongunconnectionflag[1])
//		{
			unplug_delay_display[1] = 1;
			if(!ENERGY_EFFICIENT_FLAG)
			{
				if(ACCONTACTORFIRSTTIMEON)
					pluggedIN2 = 1;
				else
					pluggedIN2 = 0;
			}
			else
			{
				pluggedIN2 = 1;
			}
			if(auto_charge_flag)
				pluggedIN2 = pluggedIN2 && commissioning_var[1];
//		}
		if(sudden_drop_flag[1])
			sudden_drop_flag[1] = false;
//		delay41Completed = false;
//		delay18flag = false;
//		if(0 == GPIO_PinRead(GPIO2, 22U))
//			GPIO_PinWrite(GPIO2, 22U, 1U);
//		PEMComm = 1;
//		startenergycounterflag[1] = 0;
//		energy_calc_on_meterfault[1] = 1;
//		energycounter[1] = 0;
//		if(evsedcstatus_1.EVSEStatusCode_1 != 0x01 && (gun_command2 == 0 || gun_command2 == 3 || plug_n_play2))
//		{
////			rfid_auth_flag_onetime_update2 = 0;
//			charging_flag[1] = 0;
//			SessionEnergyConsumption2 = finalEnergy2 - initialEnergy2;
////		initialEnergy = param[12];
//			StartSOC2 = initialSOC2;
//			EndSOC2 = finalSOC2;
//			charginginitialSOC2 = 0;
////			gunstatus2 = 0;
//			counter_evdisconnect[1] = 0;
//			evdisconnect_reset_flag[1] = 0;
//			if(counter_gunstatus_0[1] >= 5)
//			{
////				gunstatus2 = 0;
//				if(gunstatus2 != 0)
//				{
//				SNVS_HP_RTC_GetDatetime(SNVS_PERIPHERAL, &date_time);
//				stop_time[1].year = date_time.year;
//				stop_time[1].month = date_time.month;
//				stop_time[1].day = date_time.day;
//				stop_time[1].hour = date_time.hour;
//				stop_time[1].minute = date_time.minute;
//				stop_time[1].second = date_time.second;
//				if(auto_charge_flag)
//				{
//					autocharge_gun_command2 = 3;
////					autocharge_macid = 0;
//					if(!dual_gun_simultaneous_charging_flag[0])
//					{
//						autocharge_authorize_mac_flag = 0;
//						autocharge_macid = 0;
//					}
//					evsedcstatus_1.EVSEProcessingCA_1 = 0x03;
//					evsedcstatus_1.EVSEProcessingCC_1 = 0x03;
//					evsedcstatus_1.EVSEProcessingCPD_1 = 0x03;
//				}
//				}
////				if(gunstatus2 == 5)
//					gunstatus2 = 0;
//				counter_gunstatus_0[1] = 0;
//
////				qrcode_macid_reset(2);
//
//			}
//			else
//			{
//				counter_gunstatus_0[1]++;
//			}
////			plc2_vehicle_error = 0;
//		}
//		if(evsedcstatus_1.EVSEStatusCode_1 == 0x01 && gun_command2 == 0)
//		{
//			evsedcstatus_1.EVSEStatusCode_1 = 0x0;
////			session_end_reason[1] = 26;
//		}
//		gunstatus2 = 0;
		if(no_of_modules_alive[1]>0)
			countactivemodule2 = no_of_modules_alive[1];
//		plc2_vehicle_error = 0;
//		gunstatus2_display_finished_timeout=0;
		RFID_REMOTE_STOP_FLAG[1] = 0;

//		qrcode_macid[1] = evmacaddress_1.evmacaddress_1;
//		if(0 != qrcode_macid[1])
//			qrcode_macid_received_flag[1] = 1;

		if(auto_charge_flag && autocharge_gun_command2 == 1)
		{
			autocharge_macid = evmacaddress_1.evmacaddress_1;
			if(autocharge_macid != 0)
			{
				display("\n\rMAC2_REC\n\r", 12);
				autocharge_authorize_mac_flag = 1;
				autocharge_gun_command2 = 2;
				dual_gun_simultaneous_charging_flag[1] = 1;
			}
		}
		setMaxVIP(2);

		if(txn_status2 == 4 || txn_status2 == 6 || txn_status2 == 12)
		{
		if(moduleType == Tonhe)
		{
//					module_start_stop_broadcast.module_start_stop = start;
//					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
			module_start_stop_broadcast.module_processing_message_flag = 0x0;
			for(uint8_t i=1+NO_OF_MODULES_PER_GUN*1; i<1+NO_OF_MODULES_PER_GUN*2; i++)
				module_start_stop_broadcast.module_processing_message_flag |= 0x01<<(i-1);
			module_start_stop_broadcast.module_start_stop = stop;
//							start_stop_over_undervoltage_Sett[1].module_start_stop = stop;
//							if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
//								messageType = PTP;
		}
		else
		{
//					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//						maxwell_parameter[1].setboot = BOOTON;
			if(moduleType == Maxwell)
				bootMaxwell[1] = SHUTDOWN;
			else
				maxwell_parameter_intragroup_broadcast[1].setboot = SHUTDOWN;
		}
		}
//		if(evsedcstatus_1.EVSEStatusCode_1 == 0x02 || evsedcstatus_1.EVSEStatusCode_1 == 0x05)
//			evsedcstatus_1.EVSEStatusCode_1 = 0x00;
//		if(chargeinfo.StateMachineState != 0x06 && chargeinfo.StateMachineState != 0x05 && !dc2metercommfailure && !plc2_failure && !plc2_vehicle_error)
//		{
//			if(readalarmstatus[0] == 0x00400000 && !PEMcommflag[0] && readalarmstatus[1] == 0x00400000 && !PEMcommflag[1])
//			{
////				LPUART_WriteBlocking(debuggingLPUART, "NR41\n", 4);
////				evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
////				evsedcmaxlimit_1.EVSEMaxCurrent_1 = 100;
////				evsedcmaxlimit_1.EVSEMaxPower_1 = 30000;
//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//			}
//			if((readalarmstatus[0] == 0x00400000 && !PEMcommflag[0] && ((readalarmstatus[1] != 0x00400000 && PowerLimitfaultDisable(1, 1) && readalarmstatus[1] != 0x00000000) || PEMcommflag[1])) || (readalarmstatus[1] == 0x00400000 && !PEMcommflag[1] && ((readalarmstatus[0] != 0x00400000 && PowerLimitfaultDisable(0, 1) && readalarmstatus[0] != 0x00000000) || PEMcommflag[0])))
//			{
////				LPUART_WriteBlocking(debuggingLPUART, "NR42\n", 4);
////				evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
////				evsedcmaxlimit_1.EVSEMaxCurrent_1 = 100;
////				evsedcmaxlimit_1.EVSEMaxPower_1 = 30000;
//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//			}
//		}
//		else if((chargeinfo.StateMachineState == 0x06 || chargeinfo.StateMachineState == 0x05) && !dc2metercommfailure && !plc2_failure && !plc2_vehicle_error)
//		{
//			if((readalarmstatus[0] == 0x00000000 || PowerLimitfaultDisable(0, 0)) && !PEMcommflag[0] && (readalarmstatus[1] == 0x00000000 || PowerLimitfaultDisable(1, 0)) && !PEMcommflag[1])
//			{
////				LPUART_WriteBlocking(debuggingLPUART, "NR43\n", 4);
////				evsedcmaxlimit.EVSEMaxVoltage = 1000;
////				evsedcmaxlimit.EVSEMaxCurrent = 200;
////				evsedcmaxlimit.EVSEMaxPower = 60000;
////				evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
////				evsedcmaxlimit_1.EVSEMaxCurrent_1 = 100;
////				evsedcmaxlimit_1.EVSEMaxPower_1 = 30000;
//				evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//				evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT3;
//				evsedcmaxlimit.EVSEMaxPower = MAX_POWER3;
//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//			}
//			else
//			{
//				//				evsedcmaxlimit.EVSEMaxVoltage = 1000;
//				//				evsedcmaxlimit.EVSEMaxCurrent = 100;
//				//				evsedcmaxlimit.EVSEMaxPower = 30000;
//				//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
//				//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = 100;
//				//				evsedcmaxlimit_1.EVSEMaxPower_1 = 30000;
//				evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//				evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//				evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//			}
//			if(((readalarmstatus[0] == 0x00000000 || PowerLimitfaultDisable(0, 0)) && !PEMcommflag[0] && ((readalarmstatus[1] != 0x00400000 && PowerLimitfaultDisable(1, 1) && readalarmstatus[1] != 0x00000000) || PEMcommflag[1])) || ((readalarmstatus[1] == 0x00000000 || PowerLimitfaultDisable(1, 0)) && !PEMcommflag[1] && ((readalarmstatus[0] != 0x00400000 && PowerLimitfaultDisable(0, 1) && readalarmstatus[0] != 0x00000000) || PEMcommflag[0])))
//			{
////				LPUART_WriteBlocking(debuggingLPUART, "NR44\n", 4);
//				evsedcstatus_1.EVSEStatusCode_1 = 0x00;
////				gunstatus2_display = 13;									//Unavialable
//				gunstatus2_display = 23;							//Unavialable
//			}
//		}
//		if(evsedcstatus_1.EVSEStatusCode_1 == 0x02 || evsedcstatus_1.EVSEStatusCode_1 == 0x05)
//			evsedcstatus_1.EVSEStatusCode_1 = 0x00;
		evsedcstatus_1.EVSEPresentCurrent_1 = 0x00;
		evsedcstatus_1.EVSEPresentVoltage_1 = 0x00;
//		if(ACCONTACTORFIRSTTIMEON)
//			pluggedIN2 = 1;
//		else
//			pluggedIN2 = 0;
		pluggedIN2Counter = 0;
//		LPUART_WriteBlocking(LPUART1_PERIPHERAL, "\nINIT\n", 6);
//		SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
		display("CONNECTED:2\n\r", 13);
	}
	else if(chargeinfo_1.StateMachineState_1 == 0x02)
	{
		plc2_status[1] = 0;plc2_status[2] = 0;plc2_status[3] = 1;plc2_status[4] = 1;
		plc2_status[5] = 1;plc2_status[6] = 1;plc2_status[7] = 1;plc2_status[8] = 1;
		plc2_status[9] = 1;plc2_status[10] = 1;plc2_status[11] = 1;plc2_status[12] = 1;
		if(gunstatus2 == 0 && (gun_command2 == 1 || gun_command2 == 2/* || (auto_charge_flag && gun_command2 != 3)*/))
			gunstatus2 = 1;
		if(no_of_modules_alive[1]>0)
			countactivemodule2 = no_of_modules_alive[1];
//		plc2_vehicle_error = 0;
		showGUNsummaryonceflag[1] = 0;

//		qrcode_macid[1] = evmacaddress_1.evmacaddress_1;
//		if(0 != qrcode_macid[1])
//			qrcode_macid_received_flag[1] = 1;

		if(auto_charge_flag && autocharge_gun_command2 == 1)
		{
			autocharge_macid = evmacaddress_1.evmacaddress_1;
			if(autocharge_macid != 0)
			{
				display("\n\rMAC2_REC\n\r", 12);
				autocharge_authorize_mac_flag = 1;
				autocharge_gun_command2 = 2;
				dual_gun_simultaneous_charging_flag[1] = 1;
			}
		}
		setMaxVIP(2);
//		if(moduleType == Tonhe)
//		{
		if(1 == GPIO_PinRead(GPIO2, 20U))
		{
			GPIO_PinWrite(GPIO2, 20U, 0U);
			display("\n\rF32",5);
		}
//		if(0 == GPIO_PinRead(GPIO2, 21U) && (gun_command2 == 1 || gun_command2 == 2))
//			GPIO_PinWrite(GPIO2, 21U, 1U);
//		}
		isolation_precharge_state_handle(2);
//		if(chargeinfo.StateMachineState != 0x06 && chargeinfo.StateMachineState != 0x05 && !dc2metercommfailure && !plc2_failure && !plc2_vehicle_error)
//		{
//			if(readalarmstatus[0] == 0x00400000 && !PEMcommflag[0] && readalarmstatus[1] == 0x00400000 && !PEMcommflag[1])
//			{
////				evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
////				evsedcmaxlimit_1.EVSEMaxCurrent_1 = 100;
////				evsedcmaxlimit_1.EVSEMaxPower_1 = 30000;
//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//			}
//			if((readalarmstatus[0] == 0x00400000 && !PEMcommflag[0] && ((readalarmstatus[1] != 0x00400000 && PowerLimitfaultDisable(1, 1) && readalarmstatus[1] != 0x00000000) || PEMcommflag[1])) || (readalarmstatus[1] == 0x00400000 && !PEMcommflag[1] && ((readalarmstatus[0] != 0x00400000 && PowerLimitfaultDisable(0, 1) && readalarmstatus[0] != 0x00000000) || PEMcommflag[0])))
//			{
////				evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
////				evsedcmaxlimit_1.EVSEMaxCurrent_1 = 100;
////				evsedcmaxlimit_1.EVSEMaxPower_1 = 30000;
//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//			}
//		}
//		else if(chargeinfo.StateMachineState == 0x06 && chargeinfo.StateMachineState == 0x05 && !dc2metercommfailure && !plc2_failure && !plc2_vehicle_error)
//		{
//			if((readalarmstatus[0] == 0x00000000 || PowerLimitfaultDisable(0, 0)) && !PEMcommflag[0] && (readalarmstatus[1] == 0x00000000 || PowerLimitfaultDisable(1, 0)) && !PEMcommflag[1])
//			{
////				evsedcmaxlimit.EVSEMaxVoltage = 1000;
////				evsedcmaxlimit.EVSEMaxCurrent = 200;
////				evsedcmaxlimit.EVSEMaxPower = 60000;
////				evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
////				evsedcmaxlimit_1.EVSEMaxCurrent_1 = 100;
////				evsedcmaxlimit_1.EVSEMaxPower_1 = 30000;
//				evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//				evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT3;
//				evsedcmaxlimit.EVSEMaxPower = MAX_POWER3;
//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//			}
//			else
//			{
//				//				evsedcmaxlimit.EVSEMaxVoltage = 1000;
//				//				evsedcmaxlimit.EVSEMaxCurrent = 100;
//				//				evsedcmaxlimit.EVSEMaxPower = 30000;
//				//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
//				//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = 100;
//				//				evsedcmaxlimit_1.EVSEMaxPower_1 = 30000;
//				evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//				evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//				evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//			}
//			if(((readalarmstatus[0] == 0x00000000 || PowerLimitfaultDisable(0, 0)) && !PEMcommflag[0] && ((readalarmstatus[1] != 0x00400000 && PowerLimitfaultDisable(1, 1) && readalarmstatus[1] != 0x00000000) || PEMcommflag[1])) || ((readalarmstatus[1] == 0x00000000 || PowerLimitfaultDisable(1, 0)) && !PEMcommflag[1] && ((readalarmstatus[0] != 0x00400000 && PowerLimitfaultDisable(0, 1) && readalarmstatus[0] != 0x00000000) || PEMcommflag[0])))
//			{
//				evsedcstatus_1.EVSEStatusCode_1 = 0x02;
////				evsedcstatus_1.EVSEStatusCode_1 = 0x00;
//////				gunstatus2_display = 13;							//Unavialable
////				gunstatus2_display = 23;							//Unavialable
//			}
//		}
//		evsedcstatus_1.EVSEPresentCurrent_1 = 0x00;
//		evsedcstatus_1.EVSEPresentVoltage_1 = 0x00;
//		LPUART_WriteBlocking(LPUART1_PERIPHERAL, "s3\n", 3);
//		SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
		display("AUTHENTICATED:2\n\r", 17);
	}
	else if(chargeinfo_1.StateMachineState_1 == 0x03)
	{
		plc2_status[1] = 0;plc2_status[2] = 0;plc2_status[3] = 0;plc2_status[4] = 1;
		plc2_status[5] = 1;plc2_status[6] = 1;plc2_status[7] = 1;plc2_status[8] = 1;
		plc2_status[9] = 1;plc2_status[10] = 1;plc2_status[11] = 1;plc2_status[12] = 1;
		if(gunstatus2 == 0 && (gun_command2 == 1 || gun_command2 == 2/* || (auto_charge_flag && gun_command2 != 3)*/))
			gunstatus2 = 1;
		if(no_of_modules_alive[1]>0)
			countactivemodule2 = no_of_modules_alive[1];
//		plc2_vehicle_error = 0;
		showGUNsummaryonceflag[1] = 0;

//		qrcode_macid[1] = evmacaddress_1.evmacaddress_1;
//		if(0 != qrcode_macid[1])
//			qrcode_macid_received_flag[1] = 1;

		if(auto_charge_flag && autocharge_gun_command2 == 1)
		{
			autocharge_macid = evmacaddress_1.evmacaddress_1;
			if(autocharge_macid != 0)
			{
				display("\n\rMAC2_REC\n\r", 12);
				autocharge_authorize_mac_flag = 1;
				autocharge_gun_command2 = 2;
				dual_gun_simultaneous_charging_flag[1] = 1;
			}
		}
		setMaxVIP(2);
		isolation_precharge_state_handle(2);
//		if(chargeinfo.StateMachineState != 0x06 && chargeinfo.StateMachineState != 0x05 && !dc2metercommfailure && !plc2_failure && !plc2_vehicle_error)
//		{
//			if(readalarmstatus[0] == 0x00400000 && !PEMcommflag[0] && readalarmstatus[1] == 0x00400000 && !PEMcommflag[1])
//			{
////				evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
////				evsedcmaxlimit_1.EVSEMaxCurrent_1 = 100;
////				evsedcmaxlimit_1.EVSEMaxPower_1 = 30000;
//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//			}
//			if((readalarmstatus[0] == 0x00400000 && !PEMcommflag[0] && ((readalarmstatus[1] != 0x00400000 && PowerLimitfaultDisable(1, 1) && readalarmstatus[1] != 0x00000000) || PEMcommflag[1])) || (readalarmstatus[1] == 0x00400000 && !PEMcommflag[1] && ((readalarmstatus[0] != 0x00400000 && PowerLimitfaultDisable(0, 1) && readalarmstatus[0] != 0x00000000) || !PEMcommflag[0])))
//			{
////				evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
////				evsedcmaxlimit_1.EVSEMaxCurrent_1 = 100;
////				evsedcmaxlimit_1.EVSEMaxPower_1 = 30000;
//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//			}
//		}
//		else if(chargeinfo.StateMachineState == 0x06 && chargeinfo.StateMachineState == 0x05 && !dc2metercommfailure && !plc2_failure && !plc2_vehicle_error)
//		{
//			if((readalarmstatus[0] == 0x00000000 || PowerLimitfaultDisable(0, 0)) && !PEMcommflag[0] && (readalarmstatus[1] == 0x00000000 || PowerLimitfaultDisable(1, 0)) && !PEMcommflag[1])
//			{
////				evsedcmaxlimit.EVSEMaxVoltage = 1000;
////				evsedcmaxlimit.EVSEMaxCurrent = 200;
////				evsedcmaxlimit.EVSEMaxPower = 60000;
////				evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
////				evsedcmaxlimit_1.EVSEMaxCurrent_1 = 100;
////				evsedcmaxlimit_1.EVSEMaxPower_1 = 30000;
//				evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//				evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT3;
//				evsedcmaxlimit.EVSEMaxPower = MAX_POWER3;
//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//			}
//			else
//			{
//				//				evsedcmaxlimit.EVSEMaxVoltage = 1000;
//				//				evsedcmaxlimit.EVSEMaxCurrent = 100;
//				//				evsedcmaxlimit.EVSEMaxPower = 30000;
//				//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
//				//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = 100;
//				//				evsedcmaxlimit_1.EVSEMaxPower_1 = 30000;
//				evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//				evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//				evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//			}
//			if(((readalarmstatus[0] == 0x00000000 || PowerLimitfaultDisable(0, 0)) && !PEMcommflag[0] && ((readalarmstatus[1] != 0x00400000 && PowerLimitfaultDisable(1, 1) && readalarmstatus[1] != 0x00000000) || PEMcommflag[1])) || ((readalarmstatus[1] == 0x00000000 || PowerLimitfaultDisable(1, 0)) && !PEMcommflag[1] && ((readalarmstatus[0] != 0x00400000 && readalarmstatus[0] != 0x00000000 && PowerLimitfaultDisable(0, 1)) || PEMcommflag[0])))
//			{
//				evsedcstatus_1.EVSEStatusCode_1 = 0x02;
////				evsedcstatus_1.EVSEStatusCode_1 = 0x00;
//////				gunstatus2_display = 13;							//Unavialable
////				gunstatus2_display = 23;							//Unavialable
//			}
//		}
//		evsedcstatus_1.EVSEPresentCurrent_1 = 0x00;
//		evsedcstatus_1.EVSEPresentVoltage_1 = 0x00;
//		LPUART_WriteBlocking(LPUART1_PERIPHERAL, "s4\n", 3);
//		SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
		display("PARAMETER:2\n\r", 13);
	}
	else if(chargeinfo_1.StateMachineState_1 == 0x04)
	{
		plc2_status[1] = 0;plc2_status[2] = 0;plc2_status[3] = 0;plc2_status[4] = 0;
		plc2_status[5] = 1;plc2_status[6] = 1;plc2_status[7] = 1;plc2_status[8] = 1;
		plc2_status[9] = 1;plc2_status[10] = 1;plc2_status[11] = 1;plc2_status[12] = 1;
		if(gunstatus2 == 0 && (gun_command2 == 1 || gun_command2 == 2/* || (auto_charge_flag && gun_command2 != 3)*/))
			gunstatus2 = 1;
		if(no_of_modules_alive[1]>0)
			countactivemodule2 = no_of_modules_alive[1];
//		plc2_vehicle_error = 0;
		showGUNsummaryonceflag[1] = 0;

//		qrcode_macid[1] = evmacaddress_1.evmacaddress_1;
//		if(0 != qrcode_macid[1])
//			qrcode_macid_received_flag[1] = 1;

		if(auto_charge_flag && autocharge_gun_command2 == 1)
		{
			autocharge_macid = evmacaddress_1.evmacaddress_1;
			if(autocharge_macid != 0)
			{
				display("\n\rMAC2_REC\n\r", 12);
				autocharge_authorize_mac_flag = 1;
				autocharge_gun_command2 = 2;
				dual_gun_simultaneous_charging_flag[1] = 1;
			}
		}
		setMaxVIP(2);
		isolation_precharge_state_handle(2);
//		if(chargeinfo.StateMachineState != 0x06 && chargeinfo.StateMachineState != 0x05 && !dc2metercommfailure && !plc2_failure && !plc2_vehicle_error)
//		{
//			if(readalarmstatus[0] == 0x00400000 && !PEMcommflag[0] && readalarmstatus[1] == 0x00400000 && !PEMcommflag[1])
//			{
////				evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
////				evsedcmaxlimit_1.EVSEMaxCurrent_1 = 100;
////				evsedcmaxlimit_1.EVSEMaxPower_1 = 30000;
//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//			}
//			if((readalarmstatus[0] == 0x00400000 && !PEMcommflag[0] && ((readalarmstatus[1] != 0x00400000 && PowerLimitfaultDisable(1, 1) && readalarmstatus[1] != 0x00000000) || PEMcommflag[1])) || (readalarmstatus[1] == 0x00400000 && !PEMcommflag[1] && ((readalarmstatus[0] != 0x00400000 && PowerLimitfaultDisable(0, 1) && readalarmstatus[0] != 0x00000000) || PEMcommflag[0])))
//			{
////				evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
////				evsedcmaxlimit_1.EVSEMaxCurrent_1 = 100;
////				evsedcmaxlimit_1.EVSEMaxPower_1 = 30000;
//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//			}
//		}
//		else if(chargeinfo.StateMachineState == 0x06 && chargeinfo.StateMachineState == 0x05 && !dc2metercommfailure && !plc2_failure && !plc2_vehicle_error)
//		{
//			if((readalarmstatus[0] == 0x00000000 || PowerLimitfaultDisable(0, 0)) && !PEMcommflag[0] && (readalarmstatus[1] == 0x00000000 || PowerLimitfaultDisable(1, 0)) && !PEMcommflag[1])
//			{
////				evsedcmaxlimit.EVSEMaxVoltage = 1000;
////				evsedcmaxlimit.EVSEMaxCurrent = 200;
////				evsedcmaxlimit.EVSEMaxPower = 60000;
////				evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
////				evsedcmaxlimit_1.EVSEMaxCurrent_1 = 100;
////				evsedcmaxlimit_1.EVSEMaxPower_1 = 30000;
//				evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//				evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT3;
//				evsedcmaxlimit.EVSEMaxPower = MAX_POWER3;
//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//			}
//			else
//			{
//				//				evsedcmaxlimit.EVSEMaxVoltage = 1000;
//				//				evsedcmaxlimit.EVSEMaxCurrent = 100;
//				//				evsedcmaxlimit.EVSEMaxPower = 30000;
//				//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
//				//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = 100;
//				//				evsedcmaxlimit_1.EVSEMaxPower_1 = 30000;
//				evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//				evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//				evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//			}
//			if(((readalarmstatus[0] == 0x00000000 || PowerLimitfaultDisable(0, 0)) && !PEMcommflag[0] && ((readalarmstatus[1] != 0x00400000 && PowerLimitfaultDisable(1, 1) && readalarmstatus[1] != 0x00000000) || PEMcommflag[1])) || ((readalarmstatus[1] == 0x00000000 || PowerLimitfaultDisable(1, 0)) && !PEMcommflag[1] && ((readalarmstatus[0] != 0x00400000 && PowerLimitfaultDisable(0, 1) && readalarmstatus[0] != 0x00000000) || PEMcommflag[0])))
//			{
//				evsedcstatus_1.EVSEStatusCode_1 = 0x02;
////				evsedcstatus_1.EVSEStatusCode_1 = 0x00;
//////				gunstatus2_display = 13;							//Unavialable
////				gunstatus2_display = 23;							//Unavialable
//			}
//		}
//		evsedcstatus_1.EVSEPresentCurrent_1 = 0x00;
//		evsedcstatus_1.EVSEPresentVoltage_1 = 0x00;
//		LPUART_WriteBlocking(LPUART1_PERIPHERAL, "s5\n", 3);
//		SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
		display("ISOLATION:2\n\r", 13);
	}
	else if(chargeinfo_1.StateMachineState_1 == 0x05)
	{
		plc2_status[1] = 0;plc2_status[2] = 0;plc2_status[3] = 0;plc2_status[4] = 0;
		plc2_status[5] = 0;plc2_status[6] = 1;plc2_status[7] = 1;plc2_status[8] = 1;
		plc2_status[9] = 1;plc2_status[10] = 1;plc2_status[11] = 1;plc2_status[12] = 1;
		if(gunstatus2 == 0 && (gun_command2 == 1 || gun_command2 == 2/* || (auto_charge_flag && gun_command2 != 3)*/))
			gunstatus2 = 1;
//		gunstatus2 = 1;
		TIME_COUNTER_GUN2 = 0;
		SEC_COUNTER_GUN2 = 0;
		mins2 = 0;
		hrs2 = 0;
		showGUNsummaryonceflag[1] = 0;

//		qrcode_macid[1] = evmacaddress_1.evmacaddress_1;
//		if(0 != qrcode_macid[1])
//			qrcode_macid_received_flag[1] = 1;

		if(auto_charge_flag && autocharge_gun_command2 == 1)
		{
			autocharge_macid = evmacaddress_1.evmacaddress_1;
			if(autocharge_macid != 0)
			{
				display("\n\rMAC2_REC\n\r", 12);
				autocharge_authorize_mac_flag = 1;
				autocharge_gun_command2 = 2;
				dual_gun_simultaneous_charging_flag[1] = 1;
			}
		}
		setMaxVIP(2);
		isolation_precharge_state_handle(2);
//		LPUART_WriteBlocking(LPUART1_PERIPHERAL, "s6\n", 3);
//				LPUART_WriteBlocking(LPUART1_PERIPHERAL, &chargeinfo_1.StateMachineState_1, 1);
//				LPUART_WriteBlocking(LPUART1_PERIPHERAL, &dc2metercommfailure, 1);
//				LPUART_WriteBlocking(LPUART1_PERIPHERAL, &plc2_failure, 1);
//				LPUART_WriteBlocking(LPUART1_PERIPHERAL, &plc2_vehicle_error, 1);
//				LPUART_WriteBlocking(LPUART1_PERIPHERAL, &handlefaultoperation_1, 1);
//		if(chargeinfo.StateMachineState != 0x06 && chargeinfo.StateMachineState != 0x05 && !dc2metercommfailure && !plc2_failure && !plc2_vehicle_error && !handlefaultoperation_2)
//		{
////			LPUART_WriteBlocking(LPUART1_PERIPHERAL, &chargeinfo_1.StateMachineState_1, 1);
////					LPUART_WriteBlocking(LPUART1_PERIPHERAL, &dc2metercommfailure, 1);
////					LPUART_WriteBlocking(LPUART1_PERIPHERAL, &plc2_failure, 1);
////					LPUART_WriteBlocking(LPUART1_PERIPHERAL, &plc2_vehicle_error, 1);
////					LPUART_WriteBlocking(LPUART1_PERIPHERAL, &handlefaultoperation_1, 1);
//
//			countactivemodule=1;
//			//if C1 and C4 ON turn them OFF
//			if(1 == GPIO_PinRead(GPIO2, 19U))
//			{
//				GPIO_PinWrite(GPIO2, 19U, 0U);
//			}
//
//			//set both module voltage to that of GUN1 target voltage
//			if(readalarmstatus[0] == 0x00400000 && !PEMcommflag[0] && readalarmstatus[1] == 0x00400000 && !PEMcommflag[1])
//			{
//////				if(5.0 >= fabs(readoutputvoltage[0] - readoutputvoltage[1]))
//////				{
////					//Turn ON relay C3 and C6 if already OFF
////					if(0 == GPIO_PinRead(GPIO2, 20U))
////					{
////						GPIO_PinWrite(GPIO2, 20U, 1U);
////					}
//////				}
//////				evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
//////				evsedcmaxlimit_1.EVSEMaxCurrent_1 = 200;
//////				evsedcmaxlimit_1.EVSEMaxPower_1 = 60000;
////				evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
////				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
////				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//////				boot[0] = 0x00000000;
//////				boot[1] = 0x00000000;
////				countactivemodule2 = 2;
////				if(moduleType == Tonhe)
////				{
////					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
////						start_stop_over_undervoltage_Sett[j-1].module_start_stop = start;
////					messageType = PTP;
//////					module_start_stop_broadcast.module_start_stop = start;
//////					messageType = BROADCAST;
////				}
////				else
////				{
////					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//////						maxwell_parameter[j-1].setboot = BOOTON;
////						bootMaxwell[j-1] = BOOTON;
////				}
//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//				countactivemodule2 = 1;
//				if(moduleType == Tonhe)
//				{
//					start_stop_over_undervoltage_Sett[1].module_start_stop = start;
//					if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
//						messageType = PTP;
//				}
//				else
//				{
//					bootMaxwell[1] = BOOTON;
//				}
//			}
//			else if(readalarmstatus[0] == 0x00400000 && !PEMcommflag[0] && ((readalarmstatus[1] != 0x00400000 && PowerLimitfaultDisable(1, 1) && readalarmstatus[1] != 0x00000000) || PEMcommflag[1]))
//			{
//				//Turn ON relay C3 and C6 if already turned OFF
//				if(0 == GPIO_PinRead(GPIO2, 20U))
//					GPIO_PinWrite(GPIO2, 20U, 1U);
////				evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
////				evsedcmaxlimit_1.EVSEMaxCurrent_1 = 100;
////				evsedcmaxlimit_1.EVSEMaxPower_1 = 30000;
//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
////				boot[0] = 0x00000000;
//				countactivemodule2 = 1;
//				if(moduleType == Tonhe)
//				{
////					module_start_stop_broadcast.module_start_stop = start;
////					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//						start_stop_over_undervoltage_Sett[0].module_start_stop = start;
//						if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
//							messageType = PTP;
//				}
//				else
//				{
////					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
////						maxwell_parameter[0].setboot = BOOTON;
//						bootMaxwell[0] = BOOTON;
//				}
//			}
//			else if(readalarmstatus[1] == 0x00400000 && !PEMcommflag[1] && ((readalarmstatus[0] != 0x00400000 && PowerLimitfaultDisable(0, 1) && readalarmstatus[0] != 0x00000000) || PEMcommflag[0]))
//			{
////				evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
////				evsedcmaxlimit_1.EVSEMaxCurrent_1 = 100;
////				evsedcmaxlimit_1.EVSEMaxPower_1 = 30000;
//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
////				boot[1] = 0x00000000;
//				countactivemodule2=1;
//				if(moduleType == Tonhe)
//				{
////					module_start_stop_broadcast.module_start_stop = start;
////					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//						start_stop_over_undervoltage_Sett[1].module_start_stop = start;
//						if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
//							messageType = PTP;
//				}
//				else
//				{
////					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
////						maxwell_parameter[1].setboot = BOOTON;
//						bootMaxwell[1] = BOOTON;
//				}
//			}
////			LPUART_WriteBlocking(LPUART1_PERIPHERAL, &readalarmstatus[0], 4);
////					LPUART_WriteBlocking(LPUART1_PERIPHERAL, &boot[0], 4);
////					LPUART_WriteBlocking(LPUART1_PERIPHERAL, &PEMcommflag, 1);
////			setoutputcurrent[0] = (float)((float)(evdcchargetargets_1.EVTargetCurrent_1) / (30.0 * countactivemodule2));
////			setoutputcurrent[1] = (float)((float)(evdcchargetargets_1.EVTargetCurrent_1) / (30.0 * countactivemodule2));
////			setoutputvoltage = (float)(evdcchargetargets_1.EVPreChargeVoltage_1);
//			if(moduleType == Maxwell)
//			{
////				maxwell_parameter_broadcast.setcurrentlimit = (float)((float)(evdcchargetargets.EVTargetCurrent) / (30.0 * countactivemodule));
//				for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//					maxwell_parameter[j-1].setcurrentlimit = (float)((float)(evdcchargetargets_1.EVTargetCurrent_1) / (30.0 * countactivemodule2));
//				maxwell_parameter_broadcast.setoutputvoltage = (float)(evdcchargetargets_1.EVPreChargeVoltage_1);
//				set_output_voltage_broadcast = true;
//			}
//			else
//			{
////				module_parameter_setting_broadcast.charging_current = (float)((float)(evdcchargetargets.EVTargetCurrent) / (countactivemodule));
//				for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//				{
//					start_stop_over_undervoltage_Sett[j-1].charging_voltage = (float)(evdcchargetargets_1.EVPreChargeVoltage_1);
//					start_stop_over_undervoltage_Sett[j-1].charging_current = (float)((float)(evdcchargetargets_1.EVTargetCurrent_1) / (countactivemodule2));
//				}
////				module_parameter_setting_broadcast.charging_voltage = (float)(evdcchargetargets_1.EVPreChargeVoltage_1);
////				module_parameter_setting_broadcast.charging_current = (float)((float)(evdcchargetargets_1.EVTargetCurrent_1) / (countactivemodule2));
//				if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
//					messageType = PTP;
//			}
//			float max = 0.0;
//			for(uint8_t i=0; i<2; i++)
//			{
//				if(readoutputvoltage[i]>=max)
//					max = readoutputvoltage[i];
//			}
//			evsedcstatus_1.EVSEPresentVoltage_1 = (uint16_t)(max);
//			threshold_resistance[1] = evsedcstatus_1.EVSEPresentVoltage_1 * 100;
//		}
//		else if((chargeinfo.StateMachineState == 0x05 || chargeinfo.StateMachineState == 0x06) && !dc2metercommfailure && !plc2_failure && !plc2_vehicle_error && !handlefaultoperation_2)
//		{
//			//Turn OFF relay C3 and C6 if already turned ON
//			if(1 == GPIO_PinRead(GPIO2, 20U))
//				GPIO_PinWrite(GPIO2, 20U, 0U);
////			evsedcmaxlimit.EVSEMaxVoltage = 1000;
////			evsedcmaxlimit.EVSEMaxCurrent = 100;
////			evsedcmaxlimit.EVSEMaxPower = 30000;
////			evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
////			evsedcmaxlimit_1.EVSEMaxCurrent_1 = 100;
////			evsedcmaxlimit_1.EVSEMaxPower_1 = 30000;
//			evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//			evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//			evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//			evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//			evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//			evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//			modulechangeover_var2++;
//			if(modulechangeover_var2>5)
//			{
//				if(countactivemodule>1.05 && countactivemodule<=2)
//					countactivemodule-=0.05;
//				if(countactivemodule2>1.05 && countactivemodule2<=2)
//					countactivemodule2-=0.05;
//				modulechangeover_var2 = 0;
//			}
////			countactivemodule = 1;
////			countactivemodule2 = 1;
//			if(((readalarmstatus[0] != 0x00400000 && PowerLimitfaultDisable(0, 1) && readalarmstatus[0] != 0x00000000) || PEMcommflag[0]) || ((readalarmstatus[1] != 0x00400000 && PowerLimitfaultDisable(1, 1) && readalarmstatus[1] != 0x00000000) || PEMcommflag[1]))
//			{
//				evsedcstatus_1.EVSEStatusCode_1 = 0x02;
//			}
//			else
//			{
////				setoutputcurrent[1] = (float)((float)(evdcchargetargets_1.EVTargetCurrent_1) / (30.0 * countactivemodule2));
////				setoutputvoltage2 = (float)(evdcchargetargets_1.EVPreChargeVoltage_1);
//				if(moduleType == Maxwell)
//				{
//					bootMaxwell[1] = BOOTON;
//					maxwell_parameter[1].setcurrentlimit = (float)((float)(evdcchargetargets_1.EVTargetCurrent_1) / (30.0 * countactivemodule2));
//					maxwell_parameter[1].setoutputvoltage = (float)(evdcchargetargets_1.EVPreChargeVoltage_1);
//					set_output_voltage_broadcast = false;
//				}
//				else
//				{
//					start_stop_over_undervoltage_Sett[1].module_start_stop = start;
//					start_stop_over_undervoltage_Sett[1].charging_current = (float)((float)(evdcchargetargets_1.EVTargetCurrent_1) / (countactivemodule2));
//					start_stop_over_undervoltage_Sett[1].charging_voltage = (float)(evdcchargetargets_1.EVPreChargeVoltage_1);
//					if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
//						messageType = PTP;
//				}
//				evsedcstatus_1.EVSEPresentVoltage_1 = (uint16_t)(readoutputvoltage[1]);
//				threshold_resistance[1] = evsedcstatus_1.EVSEPresentVoltage_1 * 100;
//			}
//		}
//		else
//		{
//			countactivemodule2 = 1;
//			evsedcstatus_1.EVSEStatusCode_1 = 0x02;
//		}
//		LPUART_WriteBlocking(LPUART1_PERIPHERAL, "\nPCHRG\n", 7);
//		SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
		display("PRECHARGE:2\n\r", 13);
	}
	else if(chargeinfo_1.StateMachineState_1 == 0x06)
	{
		plc2_status[1] = 0;plc2_status[2] = 0;plc2_status[3] = 0;plc2_status[4] = 0;
		plc2_status[5] = 0;plc2_status[6] = 0;plc2_status[7] = 1;plc2_status[8] = 1;
		plc2_status[9] = 1;plc2_status[10] = 1;plc2_status[11] = 1;plc2_status[12] = 1;
		counter_evdisconnect[1] = MAX_RETRY_CYCLES;
		evdisconnect_reset_flag[1] = 0;
//		gunstatus2 = 2;
//		gunstatus2_display = 1;
//		gunstatus2_display = 5;						//Charging
		showGUNsummaryonceflag[1] = 0;
//		charging_flag[1] = 1;
		if(gunstatus2_display == 19 && last_gunstatus_display[1] != gunstatus2_display)
		{
			SessionEnergyConsumption2 = finalEnergy2 - initialEnergy2;
			StartSOC2 = initialSOC2;
			EndSOC2 = finalSOC2;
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
//				autocharge_macid = 0;
				if(!dual_gun_simultaneous_charging_flag[0])
				{
					autocharge_authorize_mac_flag = 0;
					autocharge_macid = 0;
				}
				evsedcstatus_1.EVSEProcessingCA_1 = 0x03;
				evsedcstatus_1.EVSEProcessingCC_1 = 0x03;
				evsedcstatus_1.EVSEProcessingCPD_1 = 0x03;
			}

//			qrcode_macid_reset(2);

		}
		last_gunstatus_display[1] = gunstatus2_display;

		if(evdcchargetargets_1.EVTargetCurrent_1 > (MAX_CURRENT + 10)/* || evdcchargetargets_1.EVTargetVoltage_1 <= UNDERVOLTAGE_VAL*/)
		{
			if(evdcchargetargets_1.EVTargetCurrent_1 > (MAX_CURRENT + 10))
			{
				overcurrent[1] = 1;
				overcurrent_hmidisplay[1] = 1;
			}
//			if(evdcchargetargets_1.EVTargetVoltage_1 <= UNDERVOLTAGE_VAL)
//			{
//				undervoltage[1] = 1;
//				undervoltage_hmidisplay[1]= 1;
//			}
			evsedcstatus_1.EVSEStatusCode_1 = 0x02;
			if(1 == GPIO_PinRead(GPIO2, 21U))
			{
				display("\n\rF22",5);
				GPIO_PinWrite(GPIO2, 21U, 0U);
			}
		}

//		if(evstatusdisplay_1.EVSoC_1 >= 70 && evstatusdisplay_1.EVSoC_1 <= 90 && evdcchargetargets_1.EVTargetCurrent_1 > 100 && chargingscalingfactor2 >= 0.6)
//			chargingscalingfactor2 = 0.6;
//		else if(evstatusdisplay_1.EVSoC_1 >= 70 && evstatusdisplay_1.EVSoC_1 <= 90 && evdcchargetargets_1.EVTargetCurrent_1 > 90 && chargingscalingfactor2 >= 0.7)
//			chargingscalingfactor2 = 0.7;
//		else if(evstatusdisplay_1.EVSoC_1 >= 70 && evstatusdisplay_1.EVSoC_1 <= 90 && evdcchargetargets_1.EVTargetCurrent_1 > 80 && chargingscalingfactor2 >= 0.8)
//			chargingscalingfactor2 = 0.8;
//		else if(evstatusdisplay_1.EVSoC_1 >= 70 && evstatusdisplay_1.EVSoC_1 <= 90 && evdcchargetargets_1.EVTargetCurrent_1 > 70 && chargingscalingfactor2 >= 0.9)
//			chargingscalingfactor2 = 0.9;
//		else
//			chargingscalingfactor2 = 1.0;

		if((chargeinfo.StateMachineState <= 0x01/* || evsedcstatus.EVSEStatusCode != 1 */|| chargeinfo.StateMachineState >= 0x07/* || txn_status == 8 || gunstatus_display == 26 || gunstatus_display == 6*/) && !dc2metercommfailure && !plc2_failure && !plc2_vehicle_error && !handlefaultoperation_2)
		{
//			gunstatus2 = 1;
//			if(5.0 >= fabs(readoutputvoltage[0] - readoutputvoltage[1]))
//			{
//				//Turn ON relay C3 and C6 if already OFF
//				if(0 == GPIO_PinRead(GPIO2, 20U))
//				{
//					GPIO_PinWrite(GPIO2, 20U, 1U);
//				}
//			}
			if(0 == GPIO_PinRead(GPIO2, 21U) && gun_command2 != 0x03)
			{
				GPIO_PinWrite(GPIO2, 21U, 1U);
			}
			if(gunstatus2 == 1)
			{
				rfid_auth_flag_onetime_update2 = 0;
				gunstatus2 = 2;
				gunstatus2_display = 5;
//				StartSOC2 = 0;
//				EndSOC2 = 0;
//				SessionEnergyConsumption2 = 0;
//				session_end_reason[1] = 30;
				initialSOC2 = evstatusdisplay_1.EVSoC_1;
				charginginitialSOC2 = initialSOC2;
//				initialEnergy2 = param[15];
				evmac[1] = evmacaddress_1.evmacaddress_1;
//				stop_time[1].year = 0;
//				stop_time[1].month = 0;
//				stop_time[1].day = 0;
//				stop_time[1].hour = 0;
//				stop_time[1].minute = 0;
//				stop_time[1].second = 0;
//				SNVS_HP_RTC_GetDatetime(SNVS_PERIPHERAL, &date_time);
//				start_time[1].year = date_time.year;
//				start_time[1].month = date_time.month;
//				start_time[1].day = date_time.day;
//				start_time[1].hour = date_time.hour;
//				start_time[1].minute = date_time.minute;
//				start_time[1].second = date_time.second;
			    type_of_data = TRANSACTION; connector = 2; start_stop = START; reason = NO_REASON; TRID = transaction_id[1]; meterval = 0; cost = 0; soc = charginginitialSOC2;
			    vehiclemac[0] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSDW_LSW_MSB_SHIFT);
			    vehiclemac[1] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSDW_LSW_LSB_SHIFT);
			    vehiclemac[2] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSW_MSB_SHIFT);
			    vehiclemac[3] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSW_LSB_SHIFT);
			    vehiclemac[4] = (uint8_t)(evmacaddress_1.evmacaddress_1>>LSW_MSB_SHIFT);
			    vehiclemac[5] = (uint8_t)(evmacaddress_1.evmacaddress_1>>LSW_LSB_SHIFT);
//			    if(SDCARD_enable_flag)
			    	DATA_LOG();
			}

			if(demandAbove25[1])
			{

//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT3;
//				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER3;
//				if(no_of_modules_alive[1]>0)
//					countactivemodule2 = no_of_modules_alive[0] + no_of_modules_alive[1];
//				if((readalarmstatus[0] == 0x00000000 || PowerLimitfaultDisable(0, 0)) && readalarmstatus[1] == 0x00400000 && !PEMcommflag[0] && !PEMcommflag[1])
//				{
//					if(moduleType == Tonhe)
//					{
//	//					module_start_stop_broadcast.module_start_stop = start;
//	//					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//						module_start_stop_broadcast.module_processing_message_flag = 0x000002;
//						module_start_stop_broadcast.module_start_stop = start;
////							start_stop_over_undervoltage_Sett[1].module_start_stop = start;
////							if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
////								messageType = PTP;
//					}
//					else
//					{
//	//					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//	//						maxwell_parameter[1].setboot = BOOTON;
//							bootMaxwell[1] = BOOTON;
//					}
//				}
//				else if((readalarmstatus[1] == 0x00000000 || PowerLimitfaultDisable(1, 0)) && readalarmstatus[0] == 0x00400000 && !PEMcommflag[0] && !PEMcommflag[1])
//				{
					if(moduleType == Tonhe)
					{
	//					module_start_stop_broadcast.module_start_stop = start;
	//					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
						module_start_stop_broadcast.module_processing_message_flag = 0x0;
						for(uint8_t i=1; i<1+NO_OF_MODULES_PER_GUN*1; i++)
							module_start_stop_broadcast.module_processing_message_flag |= 0x01<<(i-1);
						module_start_stop_broadcast.module_start_stop = start;
//							start_stop_over_undervoltage_Sett[0].module_start_stop = start;
//							if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
//								messageType = PTP;
					}
					else
					{
	//					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
	//						maxwell_parameter[1].setboot = BOOTON;
						if(moduleType == Maxwell)
							bootMaxwell[0] = BOOTON;
						else
							maxwell_parameter_intragroup_broadcast[0].setboot = BOOTON;
					}
//				}
				float max = 0.0;
				for(uint8_t i = 1; i<1+NO_OF_MODULES_PER_GUN*1; i++)
				{
					if(readoutputvoltage[i-1] >= max)
						max = readoutputvoltage[i-1];
				}
				if(fabs(max - evdcchargetargets_1.EVTargetVoltage_1) < 10.0)
				{
					if(0 == GPIO_PinRead(GPIO2, 20U))
					{
						GPIO_PinWrite(GPIO2, 20U, 1U);
					}
					if(no_of_modules_alive[1]>0)
						countactivemodule2 = no_of_modules_alive[0] + no_of_modules_alive[1];
				}
			}
			else
			{
				if(1 == GPIO_PinRead(GPIO2, 20U))
				{
					GPIO_PinWrite(GPIO2, 20U, 0U);
					display("\n\rF33",5);
				}
//				if(no_of_modules_alive[1]>0)
//				{
//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT3;
//				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER3;
//				if((readalarmstatus[0] == 0x00000000 || PowerLimitfaultDisable(0, 0)) && (readalarmstatus[1] == 0x00000000 || PowerLimitfaultDisable(1, 0)) && !PEMcommflag[0] && !PEMcommflag[1])
//				{
//					modulechangeover_var2++;
//					if(modulechangeover_var2>RAMP_TIME_MODULE_CHANGEOVER)
//					{
//						if(no_of_modules_alive[0]>0 && countactivemodule>no_of_modules_alive[0] && countactivemodule<=MODULE_MAX_ADDRESS)
//							countactivemodule-=0.5;
//						if(no_of_modules_alive[1]>0 && countactivemodule2>no_of_modules_alive[1] && countactivemodule2<=MODULE_MAX_ADDRESS)
//							countactivemodule2-=0.5;
//						modulechangeover_var2 = 0;
//					}
					if(no_of_modules_alive[0]>0 && countactivemodule>no_of_modules_alive[0] && countactivemodule<=MODULE_MAX_ADDRESS)
						countactivemodule = no_of_modules_alive[0];
					if(no_of_modules_alive[1]>0 && countactivemodule2>no_of_modules_alive[1] && countactivemodule2<=MODULE_MAX_ADDRESS)
						countactivemodule2 = no_of_modules_alive[1];
					if(countactivemodule < no_of_modules_alive[0])
						countactivemodule = no_of_modules_alive[0];
					if(countactivemodule2 < no_of_modules_alive[1])
						countactivemodule2 = no_of_modules_alive[1];
//				}
					if(moduleType == Tonhe)
					{
	//					module_start_stop_broadcast.module_start_stop = start;
	//					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
						module_start_stop_broadcast.module_processing_message_flag = 0x0;
						for(uint8_t i=1; i<1+NO_OF_MODULES_PER_GUN*1; i++)
							module_start_stop_broadcast.module_processing_message_flag |= 0x01<<(i-1);
						module_start_stop_broadcast.module_start_stop = stop;
//							start_stop_over_undervoltage_Sett[0].module_start_stop = stop;
//							if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
//								messageType = PTP;
					}
					else
					{
	//					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
	//						maxwell_parameter[1].setboot = BOOTON;
						if(moduleType == Maxwell)
							bootMaxwell[0] = SHUTDOWN;
						else
							maxwell_parameter_intragroup_broadcast[0].setboot = SHUTDOWN;
					}
//				}
			}

			//set both module voltage to that of GUN1 target voltage
//			setoutputcurrent[0] = (float)((float)(evdcchargetargets_1.EVTargetCurrent_1) / (30.0 * countactivemodule2));
//			setoutputcurrent[1] = (float)((float)(evdcchargetargets_1.EVTargetCurrent_1) / (30.0 * countactivemodule2));
//			setoutputvoltage = (float)(evdcchargetargets_1.EVTargetVoltage_1);
			if(moduleType == Maxwell)
			{
//				maxwell_parameter_broadcast.setcurrentlimit = (float)((float)(evdcchargetargets_1.EVTargetCurrent_1) / (30.0 * countactivemodule2));
				for(int j=1; j<=MODULE_MAX_ADDRESS; j++)
					maxwell_parameter[j-1].setcurrentlimit = (float)((float)(evdcchargetargets_1.EVTargetCurrent_1) * chargingscalingfactor2 / (30.0 * countactivemodule2));
				if(evdcchargetargets_1.EVTargetVoltage_1 <= evdcmaxlimits_1.EVMaxVoltage_1)
					maxwell_parameter_broadcast.setoutputvoltage = (float)(evdcchargetargets_1.EVTargetVoltage_1);
				set_output_voltage_broadcast = true;
			}
			else if(moduleType == Belectriq)
			{
//				maxwell_parameter_broadcast.setcurrentlimit = (float)((float)(evdcchargetargets_1.EVTargetCurrent_1) / (30.0 * countactivemodule2));
				for(int j=1; j<=no_of_guns; j++)
				{
					maxwell_parameter_intragroup_broadcast[j-1].setcurrentlimit = (float)((float)(evdcchargetargets_1.EVTargetCurrent_1) * chargingscalingfactor2 / (30.0 * countactivemodule2));
					if(evdcchargetargets_1.EVTargetVoltage_1 <= evdcmaxlimits_1.EVMaxVoltage_1)
						maxwell_parameter_intragroup_broadcast[j-1].setoutputvoltage = (float)(evdcchargetargets_1.EVTargetVoltage_1);
				}
			}
			else
			{
				module_parameter_setting_broadcast.module_processing_message_flag = 0x0;
				for(uint8_t i=1; i<1+MODULE_MAX_ADDRESS; i++)
					module_parameter_setting_broadcast.module_processing_message_flag |= 0x01<<(i-1);
				module_parameter_setting_broadcast.charging_current = (float)((float)(evdcchargetargets_1.EVTargetCurrent_1) * chargingscalingfactor2 / (countactivemodule2));
				if(evdcchargetargets_1.EVTargetVoltage_1 <= evdcmaxlimits_1.EVMaxVoltage_1)
					module_parameter_setting_broadcast.charging_voltage = (float)(evdcchargetargets_1.EVTargetVoltage_1);
//				module_parameter_setting_broadcast.charging_current = (float)((float)(evdcchargetargets_1.EVTargetCurrent_1) / (countactivemodule2));
//				for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//				{
//					start_stop_over_undervoltage_Sett[j-1].charging_voltage = (float)(evdcchargetargets_1.EVTargetVoltage_1);
//					start_stop_over_undervoltage_Sett[j-1].charging_current = (float)((float)(evdcchargetargets_1.EVTargetCurrent_1) / (countactivemodule2));
//				}
//				module_parameter_setting_broadcast.charging_voltage = (float)(evdcchargetargets_1.EVTargetVoltage_1);
//				module_parameter_setting_broadcast.charging_current = (float)((float)(evdcchargetargets_1.EVTargetCurrent_1) / (countactivemodule2));
//				if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
//					messageType = PTP;
//				module_parameter_setting_broadcast.charging_voltage = (float)(evdcchargetargets_1.EVTargetVoltage_1);
			}
			evsedcstatus_1.EVSEPresentCurrent_1 = 0;
			float max = 0.0;
			for(uint8_t i = 1; i<1 + MODULE_MAX_ADDRESS; i++)
			{
				evsedcstatus_1.EVSEPresentCurrent_1 += (int16_t)(readoutputcurrent[i-1]);
				if(readoutputvoltage[i-1]>=max)
					max = readoutputvoltage[i-1];
			}
			evsedcstatus_1.EVSEPresentVoltage_1 = (uint16_t)(max);
			threshold_resistance[1] = evsedcstatus_1.EVSEPresentVoltage_1 * 100;
		}
		else if((chargeinfo.StateMachineState > 0x01/* && evsedcstatus.EVSEStatusCode == 1 */&& chargeinfo.StateMachineState <= 0x06/* && txn_status != 8 && gunstatus_display != 26 && gunstatus_display != 6*/) && !dc2metercommfailure && !plc2_failure && !plc2_vehicle_error && !handlefaultoperation_2)
		{
//			gunstatus2 = 1;
			//Turn OFF relay C3 and C6 if already ON
			if(1 == GPIO_PinRead(GPIO2, 20U))
			{
				GPIO_PinWrite(GPIO2, 20U, 0U);
				display("\n\rF34",5);
			}
			if(0 == GPIO_PinRead(GPIO2, 21U) && gun_command2 != 0x03)
			{
				GPIO_PinWrite(GPIO2, 21U, 1U);
			}
			if(gunstatus2 == 1)
			{
				gunstatus2 = 2;
				rfid_auth_flag_onetime_update2 = 0;
				gunstatus2_display = 5;
//				StartSOC2 = 0;
//				EndSOC2 = 0;
//				SessionEnergyConsumption2 = 0;
//				session_end_reason[1] = 30;
				initialSOC2 = evstatusdisplay_1.EVSoC_1;
				charginginitialSOC2 = initialSOC2;
//				initialEnergy2 = param[15];
				evmac[1] = evmacaddress_1.evmacaddress_1;
//				stop_time[1].year = 0;
//				stop_time[1].month = 0;
//				stop_time[1].day = 0;
//				stop_time[1].hour = 0;
//				stop_time[1].minute = 0;
//				stop_time[1].second = 0;
//				SNVS_HP_RTC_GetDatetime(SNVS_PERIPHERAL, &date_time);
//				start_time[1].year = date_time.year;
//				start_time[1].month = date_time.month;
//				start_time[1].day = date_time.day;
//				start_time[1].hour = date_time.hour;
//				start_time[1].minute = date_time.minute;
//				start_time[1].second = date_time.second;
			    type_of_data = TRANSACTION; connector = 2; start_stop = START; reason = NO_REASON; TRID = transaction_id[1]; meterval = 0; cost = 0; soc = charginginitialSOC2;
			    vehiclemac[0] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSDW_LSW_MSB_SHIFT);
			    vehiclemac[1] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSDW_LSW_LSB_SHIFT);
			    vehiclemac[2] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSW_MSB_SHIFT);
			    vehiclemac[3] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSW_LSB_SHIFT);
			    vehiclemac[4] = (uint8_t)(evmacaddress_1.evmacaddress_1>>LSW_MSB_SHIFT);
			    vehiclemac[5] = (uint8_t)(evmacaddress_1.evmacaddress_1>>LSW_LSB_SHIFT);
//			    if(SDCARD_enable_flag)
			    	DATA_LOG();
			}
//			modulechangeover_var2++;
//			if(modulechangeover_var2>RAMP_TIME_MODULE_CHANGEOVER)
//			{
//				if(no_of_modules_alive[0] > 0 && countactivemodule>no_of_modules_alive[0] && countactivemodule<=MODULE_MAX_ADDRESS)
//					countactivemodule-=0.5;
//				if(no_of_modules_alive[1] > 0 && countactivemodule2>no_of_modules_alive[1] && countactivemodule2<=MODULE_MAX_ADDRESS)
//					countactivemodule2-=0.5;
//				modulechangeover_var2 = 0;
//			}
			if(no_of_modules_alive[0]>0 && countactivemodule>no_of_modules_alive[0] && countactivemodule<=MODULE_MAX_ADDRESS)
				countactivemodule = no_of_modules_alive[0];
			if(no_of_modules_alive[1]>0 && countactivemodule2>no_of_modules_alive[1] && countactivemodule2<=MODULE_MAX_ADDRESS)
				countactivemodule2 = no_of_modules_alive[1];
			if(countactivemodule < no_of_modules_alive[0])
				countactivemodule = no_of_modules_alive[0];
			if(countactivemodule2 < no_of_modules_alive[1])
				countactivemodule2 = no_of_modules_alive[1];
//			countactivemodule = 1;
//			setoutputcurrent[1] = (float)((float)(evdcchargetargets_1.EVTargetCurrent_1) / (30.0 * countactivemodule2));
//			setoutputvoltage2 = (float)(evdcchargetargets_1.EVTargetVoltage_1);
			if(moduleType == Maxwell)
			{
				maxwell_parameter[1].setcurrentlimit = (float)((float)(evdcchargetargets_1.EVTargetCurrent_1) * chargingscalingfactor2 / (30.0 * countactivemodule2));
				maxwell_parameter[1].setoutputvoltage = (float)(evdcchargetargets_1.EVTargetVoltage_1);
				set_output_voltage_broadcast = false;
			}
			else if(moduleType == Belectriq)
			{
				maxwell_parameter_intragroup_broadcast[1].setcurrentlimit = (float)((float)(evdcchargetargets_1.EVTargetCurrent_1) * chargingscalingfactor2 / (30.0 * countactivemodule2));
				if(evdcchargetargets_1.EVTargetVoltage_1 <= evdcmaxlimits_1.EVMaxVoltage_1)
					maxwell_parameter_intragroup_broadcast[1].setoutputvoltage = (float)(evdcchargetargets_1.EVTargetVoltage_1);
			}
			else
			{
				if(MULTIPLE_CHARGING_GUN_NO == 2 && !(chargeinfo.StateMachineState >= 0x02 && chargeinfo.StateMachineState <= 0x05))
				{
				module_parameter_setting_broadcast.module_processing_message_flag = 0x0;
				for(uint8_t i=1+NO_OF_MODULES_PER_GUN*1; i<1+NO_OF_MODULES_PER_GUN*2; i++)
					module_parameter_setting_broadcast.module_processing_message_flag |= 0x01<<(i-1);
				module_parameter_setting_broadcast.charging_current = (float)((float)(evdcchargetargets_1.EVTargetCurrent_1) * chargingscalingfactor2 / (countactivemodule2));
				if(evdcchargetargets_1.EVTargetVoltage_1 <= evdcmaxlimits_1.EVMaxVoltage_1)
					module_parameter_setting_broadcast.charging_voltage = (float)(evdcchargetargets_1.EVTargetVoltage_1);
				}
//				start_stop_over_undervoltage_Sett[1].charging_current = (float)((float)(evdcchargetargets_1.EVTargetCurrent_1) / (countactivemodule2));
//				start_stop_over_undervoltage_Sett[1].charging_voltage = (float)(evdcchargetargets_1.EVTargetVoltage_1);
//				if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
//					messageType = PTP;
			}
			evsedcstatus_1.EVSEPresentCurrent_1 = 0;
			float max = 0.0;
			for(uint8_t i=1+NO_OF_MODULES_PER_GUN*1; i<1+NO_OF_MODULES_PER_GUN*2; i++)
			{
				evsedcstatus_1.EVSEPresentCurrent_1 += (int16_t)(readoutputcurrent[i-1]);
				if(readoutputvoltage[i-1]>=max)
					max = readoutputvoltage[i-1];
			}
			evsedcstatus_1.EVSEPresentVoltage_1 = (uint16_t)(max);
			threshold_resistance[1] = evsedcstatus_1.EVSEPresentVoltage_1 * 100;
		}
		else
		{
			if(no_of_modules_alive[1]>0)
				countactivemodule2 = no_of_modules_alive[1];
			if(evsedcstatus_1.EVSEStatusCode_1 == 0x01)
				evsedcstatus_1.EVSEStatusCode_1 = 0x02;
			display("\n\rstop other cond 10 ...\n\r", 26);
//			evsedcstatus_1.EVSEStatusCode_1 = 0x02;
//			gunstatus2 = 0;
		}
		finalSOC2 = evstatusdisplay_1.EVSoC_1;
		finalEnergy2 = param[15];
//		LPUART_WriteBlocking(LPUART1_PERIPHERAL, "\nCHRG\n", 6);
//		SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
		display("CHARGE:2\n\r", 10);
	}
	else if(chargeinfo_1.StateMachineState_1 == 0x07)
	{
		plc2_status[1] = 0;plc2_status[2] = 0;plc2_status[3] = 0;plc2_status[4] = 0;
		plc2_status[5] = 0;plc2_status[6] = 0;plc2_status[8] = 1;
		plc2_status[9] = 1;plc2_status[10] = 1;plc2_status[11] = 1;plc2_status[12] = 1;
		chargingscalingfactor2 = 1.0;
		if(sudden_drop_flag[1])
			sudden_drop_flag[1] = false;
		demandAbove25[1]=0;
		evsedcstatus_1.EVSEPresentCurrent_1 = 0x00;
		evsedcstatus_1.EVSEPresentVoltage_1 = 0x00;
		if(no_of_modules_alive[1]>0)
			countactivemodule2 = no_of_modules_alive[1];
		if(1 == GPIO_PinRead(GPIO2, 21U))
			GPIO_PinWrite(GPIO2, 21U, 0U);
		if(chargeinfo.StateMachineState <= 0x01 || chargeinfo.StateMachineState >= 0x07)
		{
			//Turn OFF C1, C3, C4, C6 if already ON
			if(1 == GPIO_PinRead(GPIO2, 20U))
			{
				GPIO_PinWrite(GPIO2, 20U, 0U);
				display("\n\rF35",5);
			}
			if(no_of_modules_alive[0]>0)
				countactivemodule = no_of_modules_alive[0];
			if(moduleType == Tonhe)
			{
				module_parameter_setting_broadcast.module_processing_message_flag = 0x0;
				module_start_stop_broadcast.module_processing_message_flag = 0x0;
				for(uint8_t i=1; i<1+MODULE_MAX_ADDRESS; i++)
				{
					module_parameter_setting_broadcast.module_processing_message_flag |= 0x01<<(i-1);
					module_start_stop_broadcast.module_processing_message_flag |= 0x01<<(i-1);
				}
				module_parameter_setting_broadcast.charging_current = (float)(0.033);
				module_start_stop_broadcast.module_start_stop = stop;
			}
			else
			{
				if(moduleType == Maxwell)
				{
				for(int j=1; j<=MODULE_MAX_ADDRESS; j++)
				{
					bootMaxwell[j-1] = SHUTDOWN;
					maxwell_parameter[j-1].setcurrentlimit = (float)(0.033);
				}
				}
				else
				{
					for(int j=1; j<=no_of_guns; j++)
					{
						maxwell_parameter_intragroup_broadcast[j-1].setboot = SHUTDOWN;
						maxwell_parameter_intragroup_broadcast[j-1].setcurrentlimit = (float)(0.033);
					}
				}
			}
		}
		if(evdisconnect_reset_flag[1] == 0)
		{
//			EV_INITIAL_PRECHARGE_V[1] = 200;
			counter_evdisconnect[1] = 0;
//		if(dc2metercommcounter && !dc2metercommfailure && energy_calc_on_meterfault[1])
//		{
//			startenergycounterflag[1] = 0;
//			energy_calc_on_meterfault[1] = 0;
//			param[15] = param[15] + param[16] * (float)(energycounter[1] / (uint32_t)(3600 * 100000));
//			finalEnergy2 = param[15];
//		}
		SessionEnergyConsumption2 = finalEnergy2 - initialEnergy2;
		StartSOC2 = initialSOC2;
		EndSOC2 = finalSOC2;
		charginginitialSOC2 = 0;
		if(evsedcstatus_1.EVSEStatusCode_1 == 0x01)
			evsedcstatus_1.EVSEStatusCode_1 = 0x02;
		if(((gunstatus2>0 && gunstatus2 != 3) || (auto_charge_flag && gunstatus2 != 3)) && ((gun_command2>0 && gun_command2 != 3) || (auto_charge_flag && gun_command2 != 3)) && (!GPIO_PinRead(GPIO2, 1)))
		{
			plc2_vehicle_error = 1;
			if(plc2_vehicle_error)
				gunstatus2 = 3;
			if(session_end_reason[1] == 30)
				session_end_reason[1] = 26;
		    type_of_data = TRANSACTION; connector = 2; start_stop = STOP; reason = VEHICLE2ERROR; TRID = transaction_id[1]; meterval = SessionEnergyConsumption2*1000; cost = 0; soc = finalSOC2;
		    vehiclemac[0] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSDW_LSW_MSB_SHIFT);
		    vehiclemac[1] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSDW_LSW_LSB_SHIFT);
		    vehiclemac[2] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSW_MSB_SHIFT);
		    vehiclemac[3] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSW_LSB_SHIFT);
		    vehiclemac[4] = (uint8_t)(evmacaddress_1.evmacaddress_1>>LSW_MSB_SHIFT);
		    vehiclemac[5] = (uint8_t)(evmacaddress_1.evmacaddress_1>>LSW_LSB_SHIFT);
//		    if(SDCARD_enable_flag)
		    	DATA_LOG();
		}
		if(plc2_status[7] == 1 && !plc2_vehicle_error)
		{
			plc2_status[7] = 0;
//			gunstatus2_display = 6;						//Finished
		    type_of_data = TRANSACTION; connector = 2; start_stop = STOP; TRID = transaction_id[1]; meterval = SessionEnergyConsumption2*1000; cost = 0; soc = finalSOC2;
		    vehiclemac[0] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSDW_LSW_MSB_SHIFT);
		    vehiclemac[1] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSDW_LSW_LSB_SHIFT);
		    vehiclemac[2] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSW_MSB_SHIFT);
		    vehiclemac[3] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSW_LSB_SHIFT);
		    vehiclemac[4] = (uint8_t)(evmacaddress_1.evmacaddress_1>>LSW_MSB_SHIFT);
		    vehiclemac[5] = (uint8_t)(evmacaddress_1.evmacaddress_1>>LSW_LSB_SHIFT);
//		    if(SDCARD_enable_flag)
		    	DATA_LOG();
		}

		if(chargingMode2 == 1)
			chargingMode2 = 0;
		else if(chargingMode2 == 2)
			chargingMode2 = 0;

		if(gunstatus2_display_finished_timeout != PLC_RESET_COUNTER)
			gunstatus2_display_finished_timeout++;

		if(auto_charge_flag)
		{
			autocharge_gun_command2 = 3;
//			autocharge_macid = 0;
			if(!dual_gun_simultaneous_charging_flag[0])
			{
				autocharge_authorize_mac_flag = 0;
				autocharge_macid = 0;
			}
		}

//		qrcode_macid_reset(2);


		SNVS_HP_RTC_GetDatetime(SNVS_PERIPHERAL, &date_time);
		stop_time[1].year = date_time.year;
		stop_time[1].month = date_time.month;
		stop_time[1].day = date_time.day;
		stop_time[1].hour = date_time.hour;
		stop_time[1].minute = date_time.minute;
		stop_time[1].second = date_time.second;
		}
		display("WELDING:2\n\r", 11);
	}
	else if(chargeinfo_1.StateMachineState_1 == 0x08)
	{
		plc2_status[1] = 0;plc2_status[2] = 0;plc2_status[3] = 0;plc2_status[4] = 0;
		plc2_status[5] = 0;plc2_status[6] = 0;plc2_status[7] = 0;
		plc2_status[9] = 1;plc2_status[10] = 1;plc2_status[11] = 1;plc2_status[12] = 1;
		chargingscalingfactor2 = 1.0;
		if(sudden_drop_flag[1])
			sudden_drop_flag[1] = false;
		demandAbove25[1]=0;
		evsedcstatus_1.EVSEPresentCurrent_1 = 0x00;
		evsedcstatus_1.EVSEPresentVoltage_1 = 0x00;
		if(no_of_modules_alive[1]>0)
			countactivemodule2 = no_of_modules_alive[1];
		if(1 == GPIO_PinRead(GPIO2, 21U))
			GPIO_PinWrite(GPIO2, 21U, 0U);
		if(chargeinfo.StateMachineState <= 0x01 || chargeinfo.StateMachineState >= 0x07)
		{
			//Turn OFF C1, C3, C4, C6 if already ON
			if(1 == GPIO_PinRead(GPIO2, 20U))
			{
				GPIO_PinWrite(GPIO2, 20U, 0U);
				display("\n\rF36",5);
			}
			if(no_of_modules_alive[0]>0)
				countactivemodule = no_of_modules_alive[0];
			if(moduleType == Tonhe)
			{
				module_parameter_setting_broadcast.module_processing_message_flag = 0x0;
				module_start_stop_broadcast.module_processing_message_flag = 0x0;
				for(uint8_t i=1; i<1+MODULE_MAX_ADDRESS; i++)
				{
					module_parameter_setting_broadcast.module_processing_message_flag |= 0x01<<(i-1);
					module_start_stop_broadcast.module_processing_message_flag |= 0x01<<(i-1);
				}
				module_parameter_setting_broadcast.charging_current = (float)(0.033);
				module_start_stop_broadcast.module_start_stop = stop;
			}
			else
			{
				if(moduleType == Maxwell)
				{
				for(int j=1; j<=MODULE_MAX_ADDRESS; j++)
				{
					bootMaxwell[j-1] = SHUTDOWN;
					maxwell_parameter[j-1].setcurrentlimit = (float)(0.033);
				}
				}
				else
				{
					for(int j=1; j<=no_of_guns; j++)
					{
						maxwell_parameter_intragroup_broadcast[j-1].setboot = SHUTDOWN;
						maxwell_parameter_intragroup_broadcast[j-1].setcurrentlimit = (float)(0.033);
					}
				}
			}
		}
		if(evdisconnect_reset_flag[1] == 0)
		{
//			EV_INITIAL_PRECHARGE_V[1] = 200;
			counter_evdisconnect[1] = 0;
//		if(dc2metercommcounter && !dc2metercommfailure && energy_calc_on_meterfault[1])
//		{
//			startenergycounterflag[1] = 0;
//			energy_calc_on_meterfault[1] = 0;
//			param[15] = param[15] + param[16] * (float)(energycounter[1] / (uint32_t)(3600 * 100000));
//			finalEnergy2 = param[15];
//		}
		SessionEnergyConsumption2 = finalEnergy2 - initialEnergy2;
		StartSOC2 = initialSOC2;
		EndSOC2 = finalSOC2;
		charginginitialSOC2 = 0;
		if(evsedcstatus_1.EVSEStatusCode_1 == 0x01)
			evsedcstatus_1.EVSEStatusCode_1 = 0x02;
		if(((gunstatus2>0 && gunstatus2 != 3) || (auto_charge_flag && gunstatus2 != 3)) && ((gun_command2>0 && gun_command2 != 3) || (auto_charge_flag && gun_command2 != 3)) && (!GPIO_PinRead(GPIO2, 1)))
		{
			plc2_vehicle_error = 1;
			if(plc2_vehicle_error)
				gunstatus2 = 3;
			if(session_end_reason[1] == 30)
				session_end_reason[1] = 26;
		    type_of_data = TRANSACTION; connector = 2; start_stop = STOP; reason = VEHICLE2ERROR; TRID = transaction_id[1]; meterval = SessionEnergyConsumption2*1000; cost = 0; soc = finalSOC2;
		    vehiclemac[0] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSDW_LSW_MSB_SHIFT);
		    vehiclemac[1] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSDW_LSW_LSB_SHIFT);
		    vehiclemac[2] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSW_MSB_SHIFT);
		    vehiclemac[3] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSW_LSB_SHIFT);
		    vehiclemac[4] = (uint8_t)(evmacaddress_1.evmacaddress_1>>LSW_MSB_SHIFT);
		    vehiclemac[5] = (uint8_t)(evmacaddress_1.evmacaddress_1>>LSW_LSB_SHIFT);
//		    if(SDCARD_enable_flag)
		    	DATA_LOG();
		}
		if(plc2_status[8] == 1 && !plc2_vehicle_error)
		{
			plc2_status[8] = 0;
//			gunstatus2_display = 6;						//Finished
		    type_of_data = TRANSACTION; connector = 2; start_stop = STOP; TRID = transaction_id[1]; meterval = SessionEnergyConsumption2*1000; cost = 0; soc = finalSOC2;
		    vehiclemac[0] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSDW_LSW_MSB_SHIFT);
		    vehiclemac[1] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSDW_LSW_LSB_SHIFT);
		    vehiclemac[2] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSW_MSB_SHIFT);
		    vehiclemac[3] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSW_LSB_SHIFT);
		    vehiclemac[4] = (uint8_t)(evmacaddress_1.evmacaddress_1>>LSW_MSB_SHIFT);
		    vehiclemac[5] = (uint8_t)(evmacaddress_1.evmacaddress_1>>LSW_LSB_SHIFT);
//		    if(SDCARD_enable_flag)
		    	DATA_LOG();
		}

		if(chargingMode2 == 1)
			chargingMode2 = 0;
		else if(chargingMode2 == 2)
			chargingMode2 = 0;

		if(gunstatus2_display_finished_timeout != PLC_RESET_COUNTER)
			gunstatus2_display_finished_timeout++;

		if(auto_charge_flag)
		{
			autocharge_gun_command2 = 3;
//			autocharge_macid = 0;
			if(!dual_gun_simultaneous_charging_flag[0])
			{
				autocharge_authorize_mac_flag = 0;
				autocharge_macid = 0;
			}
		}

//		qrcode_macid_reset(2);

		SNVS_HP_RTC_GetDatetime(SNVS_PERIPHERAL, &date_time);
		stop_time[1].year = date_time.year;
		stop_time[1].month = date_time.month;
		stop_time[1].day = date_time.day;
		stop_time[1].hour = date_time.hour;
		stop_time[1].minute = date_time.minute;
		stop_time[1].second = date_time.second;
		}
		display("STOPCHARGE:2\n\r", 14);
	}
	else if(chargeinfo_1.StateMachineState_1 == 0x09)
	{
		plc2_status[1] = 0;plc2_status[2] = 0;plc2_status[3] = 0;plc2_status[4] = 0;
		plc2_status[5] = 0;plc2_status[6] = 0;plc2_status[7] = 0;plc2_status[8] = 0;
		plc2_status[10] = 1;plc2_status[11] = 1;plc2_status[12] = 1;
		chargingscalingfactor2 = 1.0;
		if(sudden_drop_flag[1])
			sudden_drop_flag[1] = false;
		demandAbove25[1]=0;
		evsedcstatus_1.EVSEPresentCurrent_1 = 0x00;
		evsedcstatus_1.EVSEPresentVoltage_1 = 0x00;
		if(no_of_modules_alive[1]>0)
			countactivemodule2 = no_of_modules_alive[1];
		if(1 == GPIO_PinRead(GPIO2, 21U))
			GPIO_PinWrite(GPIO2, 21U, 0U);
		if(chargeinfo.StateMachineState <= 0x01 || chargeinfo.StateMachineState >= 0x07)
		{
			//Turn OFF C1, C3, C4, C6 if already ON
			if(1 == GPIO_PinRead(GPIO2, 20U))
			{
				GPIO_PinWrite(GPIO2, 20U, 0U);
				display("\n\rF37",5);
			}
			if(no_of_modules_alive[0]>0)
				countactivemodule = no_of_modules_alive[0];
			if(moduleType == Tonhe)
			{
				module_parameter_setting_broadcast.module_processing_message_flag = 0x0;
				module_start_stop_broadcast.module_processing_message_flag = 0x0;
				for(uint8_t i=1; i<1+MODULE_MAX_ADDRESS; i++)
				{
					module_parameter_setting_broadcast.module_processing_message_flag |= 0x01<<(i-1);
					module_start_stop_broadcast.module_processing_message_flag |= 0x01<<(i-1);
				}
				module_parameter_setting_broadcast.charging_current = (float)(0.033);
				module_start_stop_broadcast.module_start_stop = stop;
			}
			else
			{
				if(moduleType == Maxwell)
				{
				for(int j=1; j<=MODULE_MAX_ADDRESS; j++)
				{
					bootMaxwell[j-1] = SHUTDOWN;
					maxwell_parameter[j-1].setcurrentlimit = (float)(0.033);
				}
				}
				else
				{
					for(int j=1; j<=no_of_guns; j++)
					{
						maxwell_parameter_intragroup_broadcast[j-1].setboot = SHUTDOWN;
						maxwell_parameter_intragroup_broadcast[j-1].setcurrentlimit = (float)(0.033);
					}
				}
			}
		}
		if(evdisconnect_reset_flag[1] == 0)
		{
//			EV_INITIAL_PRECHARGE_V[1] = 200;
			counter_evdisconnect[1] = 0;
//		if(dc2metercommcounter && !dc2metercommfailure && energy_calc_on_meterfault[1])
//		{
//			startenergycounterflag[1] = 0;
//			energy_calc_on_meterfault[1] = 0;
//			param[15] = param[15] + param[16] * (float)(energycounter[1] / (uint32_t)(3600 * 100000));
//			finalEnergy2 = param[15];
//		}
		SessionEnergyConsumption2 = finalEnergy2 - initialEnergy2;
		StartSOC2 = initialSOC2;
		EndSOC2 = finalSOC2;
		charginginitialSOC2 = 0;
		if(evsedcstatus_1.EVSEStatusCode_1 == 0x01)
			evsedcstatus_1.EVSEStatusCode_1 = 0x02;
		if(((gunstatus2>0 && gunstatus2 != 3) || (auto_charge_flag && gunstatus2 != 3)) && ((gun_command2>0 && gun_command2 != 3) || (auto_charge_flag && gun_command2 != 3)) && (!GPIO_PinRead(GPIO2, 1)))
		{
			plc2_vehicle_error = 1;
			if(plc2_vehicle_error)
				gunstatus2 = 3;
			if(session_end_reason[1] == 30)
				session_end_reason[1] = 26;
		    type_of_data = TRANSACTION; connector = 2; start_stop = STOP; reason = VEHICLE2ERROR; TRID = transaction_id[1]; meterval = SessionEnergyConsumption2*1000; cost = 0; soc = finalSOC2;
		    vehiclemac[0] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSDW_LSW_MSB_SHIFT);
		    vehiclemac[1] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSDW_LSW_LSB_SHIFT);
		    vehiclemac[2] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSW_MSB_SHIFT);
		    vehiclemac[3] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSW_LSB_SHIFT);
		    vehiclemac[4] = (uint8_t)(evmacaddress_1.evmacaddress_1>>LSW_MSB_SHIFT);
		    vehiclemac[5] = (uint8_t)(evmacaddress_1.evmacaddress_1>>LSW_LSB_SHIFT);
//		    if(SDCARD_enable_flag)
		    	DATA_LOG();
		}
		if(plc2_status[9] == 1 && !plc2_vehicle_error)
		{
			plc2_status[9] = 0;
//			gunstatus2_display = 6;						//Finished
		    type_of_data = TRANSACTION; connector = 2; start_stop = STOP; TRID = transaction_id[1]; meterval = SessionEnergyConsumption2*1000; cost = 0; soc = finalSOC2;
		    vehiclemac[0] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSDW_LSW_MSB_SHIFT);
		    vehiclemac[1] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSDW_LSW_LSB_SHIFT);
		    vehiclemac[2] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSW_MSB_SHIFT);
		    vehiclemac[3] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSW_LSB_SHIFT);
		    vehiclemac[4] = (uint8_t)(evmacaddress_1.evmacaddress_1>>LSW_MSB_SHIFT);
		    vehiclemac[5] = (uint8_t)(evmacaddress_1.evmacaddress_1>>LSW_LSB_SHIFT);
//		    if(SDCARD_enable_flag)
		    	DATA_LOG();
		}

		if(chargingMode2 == 1)
			chargingMode2 = 0;
		else if(chargingMode2 == 2)
			chargingMode2 = 0;

		if(gunstatus2_display_finished_timeout != PLC_RESET_COUNTER)
			gunstatus2_display_finished_timeout++;

		if(auto_charge_flag)
		{
			autocharge_gun_command2 = 3;
//			autocharge_macid = 0;
			if(!dual_gun_simultaneous_charging_flag[0])
			{
				autocharge_authorize_mac_flag = 0;
				autocharge_macid = 0;
			}
		}

//		qrcode_macid_reset(2);

		SNVS_HP_RTC_GetDatetime(SNVS_PERIPHERAL, &date_time);
		stop_time[1].year = date_time.year;
		stop_time[1].month = date_time.month;
		stop_time[1].day = date_time.day;
		stop_time[1].hour = date_time.hour;
		stop_time[1].minute = date_time.minute;
		stop_time[1].second = date_time.second;
		}
		display("SESSIONSTOP:2\n\r", 15);
	}
	else if(chargeinfo_1.StateMachineState_1 == 0x0a)
	{
		display("\n\rplc state 2 : ", 14);
		displaydecimaldata8bit(&plc_state[1], 1);
		display("\n\r", 2);
		plc2_status[1] = 0;plc2_status[2] = 0;plc2_status[3] = 0;plc2_status[4] = 0;
		plc2_status[5] = 0;plc2_status[6] = 0;plc2_status[7] = 0;plc2_status[8] = 0;
		plc2_status[9] = 0;plc2_status[10] = 0;plc2_status[11] = 1;plc2_status[12] = 1;
		chargingscalingfactor2 = 1.0;
		demandAbove25[1]=0;
		if(sudden_drop_flag[1])
			sudden_drop_flag[1] = false;
		evsedcstatus_1.EVSEPresentCurrent_1 = 0x00;
		evsedcstatus_1.EVSEPresentVoltage_1 = 0x00;
		if(no_of_modules_alive[1]>0)
			countactivemodule2 = no_of_modules_alive[1];
		if(1 == GPIO_PinRead(GPIO2, 21U))
			GPIO_PinWrite(GPIO2, 21U, 0U);
		if(chargeinfo.StateMachineState <= 0x01 || chargeinfo.StateMachineState >= 0x07)
		{
			//Turn OFF C1, C3, C4, C6 if already ON
			if(1 == GPIO_PinRead(GPIO2, 20U))
			{
				GPIO_PinWrite(GPIO2, 20U, 0U);
				display("\n\rF38",5);
			}
			if(no_of_modules_alive[0]>0)
				countactivemodule = no_of_modules_alive[0];
			if(moduleType == Tonhe)
			{
				module_parameter_setting_broadcast.module_processing_message_flag = 0x0;
				module_start_stop_broadcast.module_processing_message_flag = 0x0;
				for(uint8_t i=1; i<1+MODULE_MAX_ADDRESS; i++)
				{
					module_parameter_setting_broadcast.module_processing_message_flag |= 0x01<<(i-1);
					module_start_stop_broadcast.module_processing_message_flag |= 0x01<<(i-1);
				}
				module_parameter_setting_broadcast.charging_current = (float)(0.033);
				module_start_stop_broadcast.module_start_stop = stop;
			}
			else
			{
				if(moduleType == Maxwell)
				{
				for(int j=1; j<=MODULE_MAX_ADDRESS; j++)
				{
					bootMaxwell[j-1] = SHUTDOWN;
					maxwell_parameter[j-1].setcurrentlimit = (float)(0.033);
				}
				}
				else
				{
					for(int j=1; j<=no_of_guns; j++)
					{
						maxwell_parameter_intragroup_broadcast[j-1].setboot = SHUTDOWN;
						maxwell_parameter_intragroup_broadcast[j-1].setcurrentlimit = (float)(0.033);
					}
				}
			}
		}
		if(evdisconnect_reset_flag[1] == 0)
		{
//			EV_INITIAL_PRECHARGE_V[1] = 200;
//			pluggedIN2 = 0;
//		if(dc2metercommcounter && !dc2metercommfailure && energy_calc_on_meterfault[1])
//		{
//			startenergycounterflag[1] = 0;
//			energy_calc_on_meterfault[1] = 0;
//			param[15] = param[15] + param[16] * (float)(energycounter[1] / (uint32_t)(3600 * 100000));
//			finalEnergy2 = param[15];
//		}
		SessionEnergyConsumption2 = finalEnergy2 - initialEnergy2;
		StartSOC2 = initialSOC2;
		EndSOC2 = finalSOC2;
		charginginitialSOC2 = 0;
		if(evsedcstatus_1.EVSEStatusCode_1 == 0x01)
			evsedcstatus_1.EVSEStatusCode_1 = 0x02;
		counter_evdisconnect[1] = 0;
		if(((gunstatus2>0 && gunstatus2 != 3) || (auto_charge_flag && gunstatus2 != 3)) && ((gun_command2>0 && gun_command2 != 3) || (auto_charge_flag && gun_command2 != 3)) && (!GPIO_PinRead(GPIO2, 1)))
		{
			plc2_vehicle_error = 1;
			if(plc2_vehicle_error)
				gunstatus2 = 3;
			if(session_end_reason[1] == 30)
				session_end_reason[1] = 26;
		    type_of_data = TRANSACTION; connector = 2; start_stop = STOP; TRID = transaction_id[1]; meterval = SessionEnergyConsumption2*1000; cost = 0; soc = finalSOC2;
		    vehiclemac[0] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSDW_LSW_MSB_SHIFT);
		    vehiclemac[1] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSDW_LSW_LSB_SHIFT);
		    vehiclemac[2] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSW_MSB_SHIFT);
		    vehiclemac[3] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSW_LSB_SHIFT);
		    vehiclemac[4] = (uint8_t)(evmacaddress_1.evmacaddress_1>>LSW_MSB_SHIFT);
		    vehiclemac[5] = (uint8_t)(evmacaddress_1.evmacaddress_1>>LSW_LSB_SHIFT);
//		    if(SDCARD_enable_flag)
		    	DATA_LOG();
		}

		if(chargingMode2 == 1)
			chargingMode2 = 0;
		else if(chargingMode2 == 2)
			chargingMode2 = 0;

		if(gunstatus2_display_finished_timeout != PLC_RESET_COUNTER)
			gunstatus2_display_finished_timeout++;

		if(auto_charge_flag)
		{
			autocharge_gun_command2 = 3;
//			autocharge_macid = 0;
			if(!dual_gun_simultaneous_charging_flag[0])
			{
				autocharge_authorize_mac_flag = 0;
				autocharge_macid = 0;
			}
		}

//		qrcode_macid_reset(2);

		SNVS_HP_RTC_GetDatetime(SNVS_PERIPHERAL, &date_time);
		stop_time[1].year = date_time.year;
		stop_time[1].month = date_time.month;
		stop_time[1].day = date_time.day;
		stop_time[1].hour = date_time.hour;
		stop_time[1].minute = date_time.minute;
		stop_time[1].second = date_time.second;
		}
		else
		{
			if(((gunstatus2>0 && gunstatus2 != 3) || (auto_charge_flag && gunstatus2 != 3)) && ((gun_command2>0 && gun_command2 != 3) || (auto_charge_flag && gun_command2 != 3)) && (!GPIO_PinRead(GPIO2, 1)))
			{
				if(counter_evdisconnect[1] >= MAX_RETRY_CYCLES)
				{
					display("\n\rV-ERROR9\n\r", 12);
					plc2_vehicle_error = 1;
					if(plc2_vehicle_error)
						gunstatus2 = 3;
				if(session_end_reason[1] == 30)
					session_end_reason[1] = 26;
				counter_evdisconnect[1] = 0;
				evdisconnect_reset_flag[1] = 0;
				evsedcstatus_1.EVSEStatusCode_1 = 0x2;
			    type_of_data = TRANSACTION; connector = 2; start_stop = STOP; TRID = transaction_id[1]; meterval = SessionEnergyConsumption2*1000; cost = 0; soc = finalSOC2;
			    vehiclemac[0] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSDW_LSW_MSB_SHIFT);
			    vehiclemac[1] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSDW_LSW_LSB_SHIFT);
			    vehiclemac[2] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSW_MSB_SHIFT);
			    vehiclemac[3] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSW_LSB_SHIFT);
			    vehiclemac[4] = (uint8_t)(evmacaddress_1.evmacaddress_1>>LSW_MSB_SHIFT);
			    vehiclemac[5] = (uint8_t)(evmacaddress_1.evmacaddress_1>>LSW_LSB_SHIFT);
			    DATA_LOG();

				if(chargingMode2 == 1)
					chargingMode2 = 0;
				else if(chargingMode2 == 2)
					chargingMode2 = 0;

				if(gunstatus2_display_finished_timeout != PLC_RESET_COUNTER)
					gunstatus2_display_finished_timeout++;

				if(auto_charge_flag)
				{
					autocharge_gun_command2 = 3;
//					autocharge_macid = 0;
					if(!dual_gun_simultaneous_charging_flag[0])
					{
						autocharge_authorize_mac_flag = 0;
						autocharge_macid = 0;
					}
				}

//				qrcode_macid_reset(2);

				}
				else
				{
				if(evdisconnect_reset_flag[1] == 1)
				{
//					counter_evdisconnect[0]++;
					if(gunstatus2_display_finished_timeout != PLC_RESET_COUNTER)
					{
						gunstatus2_display_finished_timeout = PLC_RESET_COUNTER;
						display("EVDIS2: ", 8);
						displaydecimaldata8bit(&counter_evdisconnect[1], 1);
						display("\n\r", 2);
						counter_evdisconnect[1]++;
					}
				}
				}
			}
		}
		display("SHUTOFF:2\n\r", 11);
	}
	else if(chargeinfo_1.StateMachineState_1 == 0x0b)
	{
		plc2_status[1] = 0;plc2_status[2] = 0;plc2_status[3] = 0;plc2_status[4] = 0;
		plc2_status[5] = 0;plc2_status[6] = 0;plc2_status[7] = 0;plc2_status[8] = 0;
		plc2_status[9] = 0;plc2_status[10] = 0;plc2_status[11] = 0;plc2_status[12] = 1;
		display("PAUSE:2\n\r", 9);
//		chargingscalingfactor2 = 1.0;
//		if(sudden_drop_flag[1])
//			sudden_drop_flag[1] = false;
//		if(evdisconnect_reset_flag[1] == 0)
//			counter_evdisconnect[1] = 0;
//		demandAbove25[1]=0;
	}
	else if(chargeinfo_1.StateMachineState_1 == 0x0c)
	{
		display("\n\rplc state 2 : ", 14);
		displaydecimaldata8bit(&plc_state[1], 1);
		display("\n\r", 2);
		chargingscalingfactor2 = 1.0;
		if(sudden_drop_flag[1])
			sudden_drop_flag[1] = false;
		demandAbove25[1]=0;
		plc2_status[1] = 0;plc2_status[2] = 0;plc2_status[3] = 0;plc2_status[4] = 0;
		plc2_status[5] = 0;plc2_status[6] = 0;plc2_status[7] = 0;plc2_status[8] = 0;
		plc2_status[9] = 0;plc2_status[10] = 0;plc2_status[11] = 0;plc2_status[12] = 0;
		evsedcstatus_1.EVSEPresentCurrent_1 = 0x00;
		evsedcstatus_1.EVSEPresentVoltage_1 = 0x00;
		if(no_of_modules_alive[1]>0)
			countactivemodule2 = no_of_modules_alive[1];
		if(1 == GPIO_PinRead(GPIO2, 21U))
			GPIO_PinWrite(GPIO2, 21U, 0U);
		if(chargeinfo.StateMachineState <= 0x01 || chargeinfo.StateMachineState >= 0x07)
		{
			//Turn OFF C1, C3, C4, C6 if already ON
			if(1 == GPIO_PinRead(GPIO2, 20U))
			{
				GPIO_PinWrite(GPIO2, 20U, 0U);
				display("\n\rF39",5);
			}
			if(no_of_modules_alive[0]>0)
				countactivemodule = no_of_modules_alive[0];
			if(moduleType == Tonhe)
			{
				module_parameter_setting_broadcast.module_processing_message_flag = 0x0;
				module_start_stop_broadcast.module_processing_message_flag = 0x0;
				for(uint8_t i=1; i<1+MODULE_MAX_ADDRESS; i++)
				{
					module_parameter_setting_broadcast.module_processing_message_flag |= 0x01<<(i-1);
					module_start_stop_broadcast.module_processing_message_flag |= 0x01<<(i-1);
				}
				module_parameter_setting_broadcast.charging_current = (float)(0.033);
				module_start_stop_broadcast.module_start_stop = stop;
			}
			else
			{
				if(moduleType == Maxwell)
				{
				for(int j=1; j<=MODULE_MAX_ADDRESS; j++)
				{
					bootMaxwell[j-1] = SHUTDOWN;
					maxwell_parameter[j-1].setcurrentlimit = (float)(0.033);
				}
				}
				else
				{
					for(int j=1; j<=no_of_guns; j++)
					{
						maxwell_parameter_intragroup_broadcast[j-1].setboot = SHUTDOWN;
						maxwell_parameter_intragroup_broadcast[j-1].setcurrentlimit = (float)(0.033);
					}
				}
			}
		}
		if(evdisconnect_reset_flag[1] == 0)
		{
//			EV_INITIAL_PRECHARGE_V[1] = 200;
//		pluggedIN2 = 0;
//		if(dc2metercommcounter && !dc2metercommfailure && energy_calc_on_meterfault[1])
//		{
//			startenergycounterflag[1] = 0;
//			energy_calc_on_meterfault[1] = 0;
//			param[15] = param[15] + param[16] * (float)(energycounter[1] / (uint32_t)(3600 * 100000));
//			finalEnergy2 = param[15];
//		}
		SessionEnergyConsumption2 = finalEnergy2 - initialEnergy2;
		StartSOC2 = initialSOC2;
		EndSOC2 = finalSOC2;
		charginginitialSOC2 = 0;
		if(evsedcstatus_1.EVSEStatusCode_1 == 0x01)
			evsedcstatus_1.EVSEStatusCode_1 = 0x02;
		counter_evdisconnect[1] = 0;
		if(((gunstatus2>0 && gunstatus2 != 3) || (auto_charge_flag && gunstatus2 != 3)) && ((gun_command2>0 && gun_command2 != 3) || (auto_charge_flag && gun_command2 != 3)) && (!GPIO_PinRead(GPIO2, 1)))
		{
			plc2_vehicle_error = 1;
			if(plc2_vehicle_error)
				gunstatus2 = 3;
			if(session_end_reason[1] == 30)
				session_end_reason[1] = 26;
		    type_of_data = TRANSACTION; connector = 2; start_stop = STOP; reason = VEHICLE2ERROR; TRID = transaction_id[1]; meterval = SessionEnergyConsumption2*1000; cost = 0; soc = finalSOC2;
		    vehiclemac[0] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSDW_LSW_MSB_SHIFT);
		    vehiclemac[1] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSDW_LSW_LSB_SHIFT);
		    vehiclemac[2] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSW_MSB_SHIFT);
		    vehiclemac[3] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSW_LSB_SHIFT);
		    vehiclemac[4] = (uint8_t)(evmacaddress_1.evmacaddress_1>>LSW_MSB_SHIFT);
		    vehiclemac[5] = (uint8_t)(evmacaddress_1.evmacaddress_1>>LSW_LSB_SHIFT);
//		    if(SDCARD_enable_flag)
		    	DATA_LOG();
		}

		if(chargingMode2 == 1)
			chargingMode2 = 0;
		else if(chargingMode2 == 2)
			chargingMode2 = 0;

		if(gunstatus2_display_finished_timeout != PLC_RESET_COUNTER)
			gunstatus2_display_finished_timeout++;

		if(auto_charge_flag)
		{
			autocharge_gun_command2 = 3;
//			autocharge_macid = 0;
			if(!dual_gun_simultaneous_charging_flag[0])
			{
				autocharge_authorize_mac_flag = 0;
				autocharge_macid = 0;
			}
		}

//		qrcode_macid_reset(2);

		SNVS_HP_RTC_GetDatetime(SNVS_PERIPHERAL, &date_time);
		stop_time[1].year = date_time.year;
		stop_time[1].month = date_time.month;
		stop_time[1].day = date_time.day;
		stop_time[1].hour = date_time.hour;
		stop_time[1].minute = date_time.minute;
		stop_time[1].second = date_time.second;
		}
		else
		{
			if(((gunstatus2>0 && gunstatus2 != 3) || (auto_charge_flag && gunstatus2 != 3)) && ((gun_command2>0 && gun_command2 != 3) || (auto_charge_flag && gun_command2 != 3)) && (!GPIO_PinRead(GPIO2, 1)))
			{
				if(counter_evdisconnect[1] >= MAX_RETRY_CYCLES)
				{
					display("\n\rV-ERROR10\n\r", 13);
					plc2_vehicle_error = 1;
					if(plc2_vehicle_error)
						gunstatus2 = 3;
				if(session_end_reason[1] == 30)
					session_end_reason[1] = 26;
				counter_evdisconnect[1] = 0;
				evdisconnect_reset_flag[1] = 0;
				evsedcstatus_1.EVSEStatusCode_1 = 0x2;
			    type_of_data = TRANSACTION; connector = 2; start_stop = STOP; TRID = transaction_id[1]; meterval = SessionEnergyConsumption2*1000; cost = 0; soc = finalSOC2;
			    vehiclemac[0] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSDW_LSW_MSB_SHIFT);
			    vehiclemac[1] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSDW_LSW_LSB_SHIFT);
			    vehiclemac[2] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSW_MSB_SHIFT);
			    vehiclemac[3] = (uint8_t)(evmacaddress_1.evmacaddress_1>>MSW_LSB_SHIFT);
			    vehiclemac[4] = (uint8_t)(evmacaddress_1.evmacaddress_1>>LSW_MSB_SHIFT);
			    vehiclemac[5] = (uint8_t)(evmacaddress_1.evmacaddress_1>>LSW_LSB_SHIFT);
			    DATA_LOG();

			    if(chargingMode2 == 1)
					chargingMode2 = 0;
				else if(chargingMode2 == 2)
					chargingMode2 = 0;

				if(gunstatus2_display_finished_timeout != PLC_RESET_COUNTER)
					gunstatus2_display_finished_timeout++;

				if(auto_charge_flag)
				{
					autocharge_gun_command2 = 3;
//					autocharge_macid = 0;
					if(!dual_gun_simultaneous_charging_flag[0])
					{
						autocharge_authorize_mac_flag = 0;
						autocharge_macid = 0;
					}
				}

//				qrcode_macid_reset(2);

				}
				else
				{
				if(evdisconnect_reset_flag[1] == 1)
				{
//					counter_evdisconnect[0]++;
					if(gunstatus2_display_finished_timeout != PLC_RESET_COUNTER)
					{
						gunstatus2_display_finished_timeout = PLC_RESET_COUNTER;
						display("EVDIS2: ", 7);
						displaydecimaldata8bit(&counter_evdisconnect[1], 1);
						display("\n\r", 2);
						counter_evdisconnect[1]++;
					}
				}
				}
			}
		}
		display("ERROR:2\n\r", 9);
	}
}

/* Updates the CAN message to be transmitted to the PLC according to no of guns.
 * Called when transmit is successful or transmit timeout.
 * */

void PLC_transmit_message_func()
{
	if(no_of_guns >= SINGLE_GUN && PLC_NEXT_MESSAGE_TRANSFER_COMPLETE_FLAG)
	{
		switch(ID)
		{
		case EVSEDATETIME:
			ID = EVSE_ID;
			IDno = 42;
			break;
		case EVSE_ID:
			ID = EVSEDCSTATUS;
			IDno = 43;
			break;
		case EVSEDCSTATUS:
//			if(chargeinfo.StateMachineState < 2 || chargeinfo.StateMachineState > 5)
//			{
				ID = EVSEDCREGULATIONLIMITS;
				IDno = 44;
//			}
//			else
//			{
//				ID = EVSEDCMAXLIMITS;
//				IDno = 45;
//			}
			break;
		case EVSEDCREGULATIONLIMITS:
			ID = EVSEDCMAXLIMITS;
			IDno = 45;
			break;
		case EVSEDCMAXLIMITS:
//			if(chargeinfo.StateMachineState < 2 || chargeinfo.StateMachineState > 5)
//			{
				if(no_of_guns != SINGLE_GUN)
				{
					ID = EVSEDATETIME_1;
					IDno = 46;
					PLC_NEXT_MESSAGE_TRANSFER_COMPLETE_FLAG = false;
				}
				else
				{
					ID = EVSEDATETIME;
					IDno = 41;
					delay3Completed = false;
					MODULE_CAN_TRANSFER_STOP = false;
					module_plc_communication_flag = 0;
//					if(moduleType == Tonhe)
//						RFID_SENSING();
				}
//			}
//			else
//			{
//				ID = EVSEDCSTATUS;
//				IDno = 43;
//				delay3Completed = false;
//				MODULE_CAN_TRANSFER_STOP = false;
//				module_plc_communication_flag = 0;
//				RFID_SENSING();
//			}
			break;
		}
	}
	if(no_of_guns >= DUAL_GUN && PLC_NEXT_MESSAGE_TRANSFER_COMPLETE_FLAG)
	{
		switch(ID)
		{
		case EVSEDATETIME_1:
			ID = EVSE_ID_1;
			IDno = 47;
			break;
		case EVSE_ID_1:
			ID = EVSEDCSTATUS_1;
			IDno = 48;
			break;
		case EVSEDCSTATUS_1:
//			if(chargeinfo_1.StateMachineState_1 < 2 || chargeinfo_1.StateMachineState_1 > 5)
//			{
				ID = EVSEDCREGULATIONLIMITS_1;
				IDno = 49;
//			}
//			else
//			{
//				ID = EVSEDCMAXLIMITS_1;
//				IDno = 50;
//			}
			break;
		case EVSEDCREGULATIONLIMITS_1:
			ID = EVSEDCMAXLIMITS_1;
			IDno = 50;
			break;
		case EVSEDCMAXLIMITS_1:
//			if(chargeinfo_1.StateMachineState_1 < 2 || chargeinfo_1.StateMachineState_1 > 5)
//			{
				if(no_of_guns != DUAL_GUN)
				{
					ID = EVSEDATETIME_2;
					IDno = 51;
					PLC_NEXT_MESSAGE_TRANSFER_COMPLETE_FLAG = false;
				}
				else
				{
					ID = EVSEDATETIME;
					IDno = 41;
					poll_flag[4] = 0;
					EVSEInitialize(0);
					onetimeflag = 1;
					poll_time[0] = 1;
					delay3Completed = false;
					MODULE_CAN_TRANSFER_STOP = false;
					module_plc_communication_flag = 0;
//					if(moduleType == Tonhe)
//						RFID_SENSING();
				}
//			}
//			else
//			{
//				ID = EVSEDCSTATUS_1;
//				IDno = 48;
//				delay3Completed = false;
//				MODULE_CAN_TRANSFER_STOP = false;
//				module_plc_communication_flag = 0;
//				RFID_SENSING();
//			}
			break;
		}
	}
	if(no_of_guns >= TRIPLE_GUN && PLC_NEXT_MESSAGE_TRANSFER_COMPLETE_FLAG)
	{
		switch(ID)
		{
		case EVSEDATETIME_2:
			ID = EVSE_ID_2;
			IDno = 52;
			break;
		case EVSE_ID_2:
			ID = EVSEDCSTATUS_2;
			IDno = 53;
			break;
		case EVSEDCSTATUS_2:
			ID = EVSEDCREGULATIONLIMITS_2;
			IDno = 54;
			break;
		case EVSEDCREGULATIONLIMITS_2:
			ID = EVSEDCMAXLIMITS_2;
			IDno = 55;
			break;
		case EVSEDCMAXLIMITS_2:
			if(no_of_guns != TRIPLE_GUN){
				ID = EVSEDATETIME_3;
				IDno = 56;
				PLC_NEXT_MESSAGE_TRANSFER_COMPLETE_FLAG = false;
			}
			else
			{
				ID = EVSEDATETIME;
				IDno = 41;
				delay3Completed = false;
				MODULE_CAN_TRANSFER_STOP = false;
				module_plc_communication_flag = 0;
//				if(moduleType == Tonhe)
//					RFID_SENSING();
			}
			break;
		}
	}
	if(no_of_guns >= QUADRUPLE_GUN && PLC_NEXT_MESSAGE_TRANSFER_COMPLETE_FLAG)
	{
		switch(ID)
		{
		case EVSEDATETIME_3:
			ID = EVSE_ID_3;
			IDno = 57;
			break;
		case EVSE_ID_3:
			ID = EVSEDCSTATUS_3;
			IDno = 58;
			break;
		case EVSEDCSTATUS_3:
			ID = EVSEDCREGULATIONLIMITS_3;
			IDno = 59;
			break;
		case EVSEDCREGULATIONLIMITS_3:
			ID = EVSEDCMAXLIMITS_3;
			IDno = 60;
			break;
		case EVSEDCMAXLIMITS_3:
			ID = EVSEDATETIME;
			IDno = 41;
			delay3Completed = false;
			MODULE_CAN_TRANSFER_STOP = false;
			module_plc_communication_flag = 0;
//			if(moduleType == Tonhe)
//				RFID_SENSING();
			break;
		}
	}
	PLC_NEXT_MESSAGE_TRANSFER_COMPLETE_FLAG = true;
	checkPLCStatus();
}

void checkPLCStatus()
{
	if(!waiting_time_check_plc_comm[0] && 0 != GPIO_PinRead(GPIO2, 24U) && no_powerloss_flag == 0)
	{
	if(previousAliveCounter[0] == chargeinfo.AliveCounter)
	{
		gunfailcounter[0]++;
	}
	else
	{
		gunfailcounter[0] = 0;
		plc_failure = 0;
	}
	if(gunfailcounter[0] > 100)
	{
		gunfailcounter[0] = 0;
		plc_failure = 1;
		plc_flag[0] = 0;
//		PLC_RECEIVED_PARAMETER_RESET();
	}
	previousAliveCounter[0] = chargeinfo.AliveCounter;
	}
	if(!waiting_time_check_plc_comm[1] && 0 != GPIO_PinRead(GPIO2, 26U) && no_powerloss_flag == 0)
	{
	if(previousAliveCounter[1] == chargeinfo_1.AliveCounter_1)
	{
		gunfailcounter[1]++;
	}
	else
	{
		gunfailcounter[1] = 0;
		plc2_failure = 0;
	}
	if(gunfailcounter[1] > 100)
	{
		gunfailcounter[1] = 0;
		plc2_failure = 1;
		plc_flag[1] = 0;
	}
	previousAliveCounter[1] = chargeinfo_1.AliveCounter_1;
	}
	if(!waiting_time_check_plc_comm[2])
	{
	if(previousAliveCounter[2] == chargeinfo_2.AliveCounter_2)
	{
		gunfailcounter[2]++;
	}
	else
	{
		gunfailcounter[2] = 0;
	}
	if(gunfailcounter[2] > 100)
	{
		gunfailcounter[2] = 0;
		plc3_failure = 1;
	}
	previousAliveCounter[2] = chargeinfo_2.AliveCounter_2;
	}
	if(!waiting_time_check_plc_comm[3])
	{
	if(previousAliveCounter[3] == chargeinfo_3.AliveCounter_3)
	{
		gunfailcounter[3]++;
	}
	else
	{
		gunfailcounter[3] = 0;
	}
	if(gunfailcounter[3] > 100)
	{
		gunfailcounter[3] = 0;
		plc4_failure = 1;
	}
	previousAliveCounter[3] = chargeinfo_3.AliveCounter_3;
	}
}

/* Checks the timeout for transmit message.
 * */

void delayfunction_plc(bool transmit)
{
	if(transmit)
	{
		if(!delay16Completed)
			Delay7(1500, &delay16Completed);
		else
		{
			if(commissueflag_plc == 0)
			{
				commissueflag_plc = 1;
//					LPUART_WriteBlocking(LPUART5, "CommIssue!\n", 11);
			}
//			display("PLC3\n\r", 6);
			WDOG_Refresh(WDOG1);
			PLC_COUNTER_FLAG3++;
			PLC_transmit_message_func();
			txCompleteFlag_plc = true;
			txComplete_plc = false;
			delay16Completed = false;
		}
	}
}

void PLC_RECEIVED_PARAMETER_RESET()
{
	slacinfo.QcaSwVersionPatch = 0;
	slacinfo_1.QcaSwVersionPatch_1 = 0;
	slacinfo_2.QcaSwVersionPatch_2 = 0;
	slacinfo_3.QcaSwVersionPatch_3 = 0;
	slacinfo.QcaSwVersionMinor = 0;
	slacinfo_1.QcaSwVersionMinor_1 = 0;
	slacinfo_2.QcaSwVersionMinor_2 = 0;
	slacinfo_3.QcaSwVersionMinor_3 = 0;
	slacinfo.QcaSwVersionMajor = 0;
	slacinfo_1.QcaSwVersionMajor_1 = 0;
	slacinfo_2.QcaSwVersionMajor_2 = 0;
	slacinfo_3.QcaSwVersionMajor_3 = 0;
	slacinfo.MeasuredAttenuation = 255;
	slacinfo_1.MeasuredAttenuation_1 = 255;
	slacinfo_2.MeasuredAttenuation_2 = 255;
	slacinfo_3.MeasuredAttenuation_3 = 255;
	slacinfo.QcaSlacConfig = 3;
	slacinfo_1.QcaSlacConfig_1 = 3;
	slacinfo_2.QcaSlacConfig_2 = 3;
	slacinfo_3.QcaSlacConfig_3 = 3;
	slacinfo.QcaSwEnum = 15;
	slacinfo_1.QcaSwEnum_1 = 15;
	slacinfo_2.QcaSwEnum_2 = 15;
	slacinfo_3.QcaSwEnum_3 = 15;
	slacinfo.SLACLinkStatus = 3;
	slacinfo_1.SLACLinkStatus_1 = 3;
	slacinfo_2.SLACLinkStatus_2 = 3;
	slacinfo_3.SLACLinkStatus_3 = 3;
	hardwarestatus.GPIO7Status = 2;
	hardwarestatus_1.GPIO7Status_1 = 2;
	hardwarestatus_2.GPIO7Status_2 = 2;
	hardwarestatus_3.GPIO7Status_3 = 2;
	hardwarestatus.GPIO6Status = 2;
	hardwarestatus_1.GPIO6Status_1 = 2;
	hardwarestatus_2.GPIO6Status_2 = 2;
	hardwarestatus_3.GPIO6Status_3 = 2;
	hardwarestatus.GPIO5Status = 2;
	hardwarestatus_1.GPIO5Status_1 = 2;
	hardwarestatus_2.GPIO5Status_2 = 2;
	hardwarestatus.GPIO4Status = 2;
	hardwarestatus_1.GPIO4Status_1 = 2;
	hardwarestatus_2.GPIO4Status_2 = 2;
	hardwarestatus_3.GPIO4Status_3 = 2;
	hardwarestatus.GPIO7ADCValue = 4095;
	hardwarestatus_1.GPIO7ADCValue_1 = 4095;
	hardwarestatus_2.GPIO7ADCValue_2 = 4095;
	hardwarestatus_3.GPIO7ADCValue_3 = 4095;
	hardwarestatus.GPIO3Status = 2;
	hardwarestatus_1.GPIO3Status_1 = 2;
	hardwarestatus_2.GPIO3Status_2 = 2;
	hardwarestatus_3.GPIO3Status_3 = 2;
	hardwarestatus.GPIO2Status = 2;
	hardwarestatus_1.GPIO2Status_1 = 2;
	hardwarestatus_2.GPIO2Status_2 = 2;
	hardwarestatus_3.GPIO2Status_3 = 2;
	hardwarestatus.GPIO2ADCValue = 4095;
	hardwarestatus_1.GPIO2ADCValue_1 = 4095;
	hardwarestatus_2.GPIO2ADCValue_2 = 4095;
	hardwarestatus_3.GPIO2ADCValue_3 = 4095;
//	evmacaddress_0.evmacaddress = 0;
//	evmacaddress_1.evmacaddress_1 = 0;
//	evmacaddress_2.evmacaddress_2 = 0;
//	evmacaddress_3.evmacaddress_3 = 0;
	evdcenergylimits.EVEnergyRequest = 65535;
	evdcenergylimits.EVEnergyCapacity = 65535;
	bootconfig.BootloaderVersion = 255;
	errorcodes.Category0 = 2;
	errorcodes_1.Category0_1 = 2;
	errorcodes_2.Category0_2 = 2;
	errorcodes_3.Category0_3 = 2;
	errorcodes.ErrorCode0 = 1;
	errorcodes_1.ErrorCode0_1 = 1;
	errorcodes_2.ErrorCode0_2 = 1;
	errorcodes_3.ErrorCode0_3 = 1;
	errorcodes.Interface0 = 1;
	errorcodes_1.Interface0_1 = 1;
	errorcodes_2.Interface0_2 = 1;
	errorcodes_3.Interface0_3 = 1;
	errorcodes.Severity0 = 0;
	errorcodes_1.Severity0_1 = 0;
	errorcodes_2.Severity0_2 = 0;
	errorcodes_3.Severity0_3 = 0;
	errorcodes.Category1 = 2;
	errorcodes_1.Category1_1 = 2;
	errorcodes_2.Category1_2 = 2;
	errorcodes_3.Category1_3 = 2;
	errorcodes.ErrorCode1 = 1;
	errorcodes_1.ErrorCode1_1 = 1;
	errorcodes_2.ErrorCode1_2 = 1;
	errorcodes_3.ErrorCode1_3 = 1;
	errorcodes.Interface1 = 1;
	errorcodes_1.Interface1_1 = 1;
	errorcodes_2.Interface1_2 = 1;
	errorcodes_3.Interface1_3 = 1;
	errorcodes.Severity1 = 0;
	errorcodes_1.Severity1_1 = 0;
	errorcodes_2.Severity1_2 = 0;
	errorcodes_3.Severity1_3 = 0;
	errorcodes.Category2 = 2;
	errorcodes_1.Category2_1 = 2;
	errorcodes_2.Category2_2 = 2;
	errorcodes_3.Category2_3 = 2;
	errorcodes.ErrorCode2 = 1;
	errorcodes_1.ErrorCode2_1 = 1;
	errorcodes_2.ErrorCode2_2 = 1;
	errorcodes_3.ErrorCode2_3 = 1;
	errorcodes.Interface2 = 1;
	errorcodes_1.Interface2_1 = 1;
	errorcodes_2.Interface2_2 = 1;
	errorcodes_3.Interface2_3 = 1;
	errorcodes.Severity2 = 0;
	errorcodes_1.Severity2_1 = 0;
	errorcodes_2.Severity2_2 = 0;
	errorcodes_3.Severity2_3 = 0;
	errorcodes.Category3 = 2;
	errorcodes_1.Category3_1 = 2;
	errorcodes_2.Category3_2 = 2;
	errorcodes_3.Category3_3 = 2;
	errorcodes.ErrorCode3 = 1;
	errorcodes_1.ErrorCode3_1 = 1;
	errorcodes_2.ErrorCode3_2 = 1;
	errorcodes_3.ErrorCode3_3 = 1;
	errorcodes.Interface3 = 1;
	errorcodes_1.Interface3_1 = 1;
	errorcodes_2.Interface3_2 = 1;
	errorcodes_3.Interface3_3 = 1;
	errorcodes.Severity3 = 0;
	errorcodes_1.Severity3_1 = 0;
	errorcodes_2.Severity3_2 = 0;
	errorcodes_3.Severity3_3 = 0;
	chargeinfo.ActualChargeProtocol = 15;
	chargeinfo_1.ActualChargeProtocol_1 = 15;
	chargeinfo_2.ActualChargeProtocol_2 = 15;
	chargeinfo_3.ActualChargeProtocol_3 = 15;
	chargeinfo.AliveCounter = 15;
	chargeinfo_1.AliveCounter_1 = 15;
	chargeinfo_2.AliveCounter_2 = 15;
	chargeinfo_3.AliveCounter_3 = 15;
	chargeinfo.ControlPilotDutyCycle = 127;
	chargeinfo_1.ControlPilotDutyCycle_1 = 127;
	chargeinfo_2.ControlPilotDutyCycle_2 = 127;
	chargeinfo_3.ControlPilotDutyCycle_3 = 127;
	chargeinfo.ControlPilotState = 15;
	chargeinfo_1.ControlPilotState_1 = 15;
	chargeinfo_2.ControlPilotState_2 = 15;
	chargeinfo_3.ControlPilotState_3 = 15;
	chargeinfo.DiodePresence = 3;
	chargeinfo_1.DiodePresence_1 = 3;
	chargeinfo_2.DiodePresence_2 = 3;
	chargeinfo_3.DiodePresence_3 = 3;
	chargeinfo.ProximityPinState = 15;
	chargeinfo_1.ProximityPinState_1 = 15;
	chargeinfo_2.ProximityPinState_2 = 15;
	chargeinfo_3.ProximityPinState_3 = 15;
	chargeinfo.StateMachineState = 15;
	chargeinfo_1.StateMachineState_1 = 15;
	chargeinfo_2.StateMachineState_2 = 15;
	chargeinfo_3.StateMachineState_3 = 15;
	chargeinfo.TCPStatus = 3;
	chargeinfo_1.TCPStatus_1 = 3;
	chargeinfo_2.TCPStatus_2 = 3;
	chargeinfo_3.TCPStatus_3 = 3;
	evstatusdisplay.EVBulkChargingComplete = 3;
	evstatusdisplay_1.EVBulkChargingComplete_1 = 3;
	evstatusdisplay_2.EVBulkChargingComplete_2 = 3;
	evstatusdisplay_3.EVBulkChargingComplete_3 = 3;
	evstatusdisplay.EVCabinConditioning = 3;
	evstatusdisplay_1.EVCabinConditioning_1 = 3;
	evstatusdisplay_2.EVCabinConditioning_2 = 3;
	evstatusdisplay_3.EVCabinConditioning_3 = 3;
	evstatusdisplay.EVChargingComplete = 3;
	evstatusdisplay_1.EVChargingComplete_1 = 3;
	evstatusdisplay_2.EVChargingComplete_2 = 3;
	evstatusdisplay_3.EVChargingComplete_3 = 3;
	evstatusdisplay.EVErrorCode = 15;
	evstatusdisplay_1.EVErrorCode_1 = 15;
	evstatusdisplay_2.EVErrorCode_2 = 15;
	evstatusdisplay_3.EVErrorCode_3 = 15;
	evstatusdisplay.EVRESSConditioning = 3;
	evstatusdisplay_1.EVRESSConditioning_1 = 3;
	evstatusdisplay_2.EVRESSConditioning_2 = 3;
	evstatusdisplay_3.EVRESSConditioning_3 = 3;
	evstatusdisplay.EVReady = 3;
	evstatusdisplay_1.EVReady_1 = 3;
	evstatusdisplay_2.EVReady_2 = 3;
	evstatusdisplay_3.EVReady_3 = 3;
	evstatusdisplay.EVSoC = 255;
	evstatusdisplay_1.EVSoC_1 = 255;
	evstatusdisplay_2.EVSoC_2 = 255;
	evstatusdisplay_3.EVSoC_3 = 255;
	evstatusdisplay.EVTimeToBulkSoC = 262143;
	evstatusdisplay_1.EVTimeToBulkSoC_1 = 262143;
	evstatusdisplay_2.EVTimeToBulkSoC_2 = 262143;
	evstatusdisplay_3.EVTimeToBulkSoC_3 = 262143;
	evstatusdisplay.EVTimeToFullSoC = 262143;
	evstatusdisplay_1.EVTimeToFullSoC_1 = 262143;
	evstatusdisplay_2.EVTimeToFullSoC_2 = 262143;
	evstatusdisplay_3.EVTimeToFullSoC_3 = 262143;
	evdcchargetargets.EVPreChargeVoltage = 1000;
	evdcchargetargets_1.EVPreChargeVoltage_1 = 1000;
	evdcchargetargets_2.EVPreChargeVoltage_2 = 1000;
	evdcchargetargets_3.EVPreChargeVoltage_3 = 1000;
	evdcchargetargets.EVTargetCurrent = 65535;
	evdcchargetargets_1.EVTargetCurrent_1 = 65535;
	evdcchargetargets_2.EVTargetCurrent_2 = 65535;
	evdcchargetargets_3.EVTargetCurrent_3 = 65535;
	evdcchargetargets.EVTargetVoltage = 1000;
	evdcchargetargets_1.EVTargetVoltage_1 = 1000;
	evdcchargetargets_2.EVTargetVoltage_2 = 1000;
	evdcchargetargets_3.EVTargetVoltage_3 = 1000;
	evdcmaxlimits.EVBulkSoC = 255;
	evdcmaxlimits_1.EVBulkSoC_1 = 255;
	evdcmaxlimits_2.EVBulkSoC_2 = 255;
	evdcmaxlimits_3.EVBulkSoC_3 = 255;
	evdcmaxlimits.EVFullSoC = 255;
	evdcmaxlimits_1.EVFullSoC_1 = 255;
	evdcmaxlimits_2.EVFullSoC_2 = 255;
	evdcmaxlimits_3.EVFullSoC_3 = 255;
	evdcmaxlimits.EVMaxCurrent = 65535;
	evdcmaxlimits_1.EVMaxCurrent_1 = 65535;
	evdcmaxlimits_2.EVMaxCurrent_2 = 65535;
	evdcmaxlimits_3.EVMaxCurrent_3 = 65535;
	evdcmaxlimits.EVMaxPower = 65535;
	evdcmaxlimits_1.EVMaxPower_1 = 65535;
	evdcmaxlimits_2.EVMaxPower_2 = 65535;
	evdcmaxlimits_3.EVMaxPower_3 = 65535;
//	evdcmaxlimits.EVMaxVoltage = 65535;
//	evdcmaxlimits_1.EVMaxVoltage_1 = 65535;
//	evdcmaxlimits_2.EVMaxVoltage_2 = 65535;
//	evdcmaxlimits_3.EVMaxVoltage_3 = 65535;
	softwareinfo.SoftwareVersionHash = 0;
	softwareinfo_1.SoftwareVersionHash_1 = 0;
	softwareinfo_2.SoftwareVersionHash_2 = 0;
	softwareinfo_3.SoftwareVersionHash_3 = 0;
	softwareinfo.SoftwareVersionConfig = 0;
	softwareinfo_1.SoftwareVersionConfig_1 = 0;
	softwareinfo_2.SoftwareVersionConfig_2 = 0;
	softwareinfo_3.SoftwareVersionConfig_3 = 0;
	softwareinfo.SoftwareVersionMinor = 0;
	softwareinfo_1.SoftwareVersionMinor_1 = 0;
	softwareinfo_2.SoftwareVersionMinor_2 = 0;
	softwareinfo_3.SoftwareVersionMinor_3 = 0;
	softwareinfo.SoftwareVersionMajor = 0;
	softwareinfo_1.SoftwareVersionMajor_1 = 0;
	softwareinfo_2.SoftwareVersionMajor_2 = 0;
	softwareinfo_3.SoftwareVersionMajor_3 = 0;
	softwareinfo.SoftwareVersionPatch = 0;
	softwareinfo_1.SoftwareVersionPatch_1 = 0;
	softwareinfo_2.SoftwareVersionPatch_2 = 0;
	softwareinfo_3.SoftwareVersionPatch_3 = 0;
}

void display_data_temporary(bool* temp_powerloss)
{
	display("gunstatus: ", 10);
	displaydecimaldata8bit(&gunstatus, 1);
	display("guncommand: ", 12);
	displaydecimaldata8bit(&gun_command, 1);
	display("powerloss: ", 11);
	displaydecimaldata8bit(temp_powerloss, 1);
	display("evdis reset: ", 13);
	displaydecimaldata8bit(&evdisconnect_reset_flag, 1);
}

