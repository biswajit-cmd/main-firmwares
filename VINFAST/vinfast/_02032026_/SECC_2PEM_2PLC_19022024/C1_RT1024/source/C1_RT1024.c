/*
 * Copyright 2016-2023 NXP
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted provided that the following conditions are met:
 *
 * o Redistributions of source code must retain the above copyright notice, this list
 *   of conditions and the following disclaimer.
 *
 * o Redistributions in binary form must reproduce the above copyright notice, this
 *   list of conditions and the following disclaimer in the documentation and/or
 *   other materials provided with the distribution.
 *
 * o Neither the name of NXP Semiconductor, Inc. nor the names of its
 *   contributors may be used to endorse or promote products derived from this
 *   software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR
 * ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON
 * ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
 * SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

/**
 * @file    C1_RT1024.c
 * @brief   Application entry point.
 */
#include <stdio.h>
#include "board.h"
#include "peripherals.h"
#include "pin_mux.h"
#include "clock_config.h"
#include "MIMXRT1024.h"
#include "fsl_debug_console.h"
#include "CAN.h"
#include "FLOAT2BYTE.h"
#include "delay.h"
#include "modbus.h"
#include "RFID.h"
#include "PLC.h"
#include "HMI.h"
#include "ADC.h"
#include "OCPP.h"
#include "virtual_com.h"
#include "IMD.h"
#include "datalogging.h"
#include "ioexpander.h"
/* TODO: insert other include files here. */

/* TODO: insert other definitions and declarations here. */

/*******************************************************************************
 * CAN Variables and Function prototypes
 ******************************************************************************/
bool module_plc_communication_flag = 1;
flexcan_handle_t flexcanHandle;
volatile bool txComplete = false;
volatile bool rxComplete = false;
volatile bool wakenUp    = false;
flexcan_mb_transfer_t txXfer, rxXfer;
flexcan_frame_t frame;
uint8_t rxCompleteCounter = 0;
uint8_t txCompleteCounter = 0;
uint8_t txCompleteCounterPLC = 0;
bool rxCompleteFlag = true;
bool txCompleteFlag = true;
bool selectionflag = true;
bool errorvar = 0, unhandled_interrupt = 0;
uint32_t statuscounter = 0, previousStatusCounter = 0;
uint32_t samestatuscounterfreq = 0;
float countactivemodule = 1 * NO_OF_MODULES_PER_GUN, countactivemodule2=1 * NO_OF_MODULES_PER_GUN;
/*******************************************************************************
 * Power Electronic Module Variables and Function prototypes
 ******************************************************************************/
//uint32_t ID[9][2] = {{0x06080781,0x060f8001},{0x06080f81,0x060f8009},{0x06081781,0x060f8011},{0x06081f81,0x060f8019},{0x06082781,0x060f8021},{0x06082f81,0x060f8029},{0x06083781,0x060f8031},{0x06083f81,0x060f8039}, {0x0607f781,0x00000000}};
//uint8_t IDno[9][2] = {{8,0},{9,1},{10,2},{11,3},{12,4},{13,5},{14,6},{15,7},{16,17}};
//uint8_t messageselectionflag = 0;
bool bootmessagetransmitted = 0, bootmessagetransmitted2=0;
bool RectifierComm = true;
uint8_t parameterstore[8];
bool delay7Completed = false;
bool delay8Completed = false;
bool delay9Completed = false;
bool delay14Completed = false;
bool delay15Completed = false;
bool delay16Completed = false;
bool delay22Completed = false;
bool delay23Completed = false;

uint32_t previousvalue[5] = {0xffffffff};
bool changeoutputvoltage = false;
uint32_t boot[8] = {0x00010000, 0x00010000, 0x00010000, 0x00010000, 0x00010000, 0x00010000, 0x00010000, 0x00010000},  bootMaxwell[8] = {1,1,1,1,1,1,1,1};
uint32_t lastbootvalue[8] = {0x00010000, 0x00010000, 0x00010000, 0x00010000, 0x00010000, 0x00010000, 0x00010000, 0x00010000};
float setoutputvoltage = 200.0, setoutputvoltage1 = 200.0, setoutputvoltage2 = 200.0;
float setoutputcurrent[8] = {0.033, 0.033, 0.033, 0.033, 0.033, 0.033, 0.033, 0.033};
float setoutputcurrent2 = 1.0;
float readoutputvoltage[8] = {0.0};
float readoutputcurrent[8] = {0.0};
uint32_t readalarmstatus[8] ={0xffffffff, 0xffffffff, 0xffffffff, 0xffffffff, 0xffffffff, 0xffffffff, 0xffffffff, 0xffffffff};
/*******************************************************************************
 * Delay variables and function prototypes
 ******************************************************************************/
uint32_t counter = 0;
uint32_t counter2 = 0;
uint32_t counter3 = 0;
uint32_t counter4 = 0;
uint32_t counter5 = 0;
uint32_t counter6 = 0;
uint32_t counter7 = 0;
uint32_t counter8 = 0;
uint32_t counter9 = 0;
uint32_t counter10 = 0;
uint32_t counter11 = 0;
uint32_t counter12 = 0;
uint32_t counter13 = 0;
uint32_t counter14 = 0;
uint32_t counter15 = 0;
uint32_t counter16 = 0;
uint32_t counter17 = 0;
uint32_t counter18 = 0;
uint32_t counter19 = 0;
uint32_t counter20 = 0;
uint32_t counter21 = 0;
uint32_t counter22 = 0;
uint32_t counter23 = 0;
uint32_t counter24 = 0;
uint32_t counter25 = 0;
uint32_t counter26 = 0;
uint32_t counter27 = 0;
uint32_t counter28 = 0;
uint32_t energycounter[4] = {0};
bool startenergycounterflag[4] = {0};
bool energy_calc_on_meterfault[4] = {1};
void fastLoop();
void Delay(uint32_t, bool *);
void Delay2(uint32_t, bool *);
void Delay3(uint32_t, bool *);
void Delay4(uint32_t, bool *);
void Delay5(uint32_t, bool *);
void Delay6(uint32_t, bool *);
void Delay7(uint32_t, bool *);
void Delay8(uint32_t, bool *);
void Delay11(uint32_t, bool *);
bool delayflag = false;
bool delay2flag = false;
bool delay3flag = false;
bool delay4flag = false;
bool delay5flag = false;
bool delay6flag = false;
bool delay7flag = false;
bool delay8flag = false;
bool delay9flag = false;
bool delay10flag = false;
bool delay11flag = false;
bool delay12flag = false;
bool delay13flag = false;
bool delay14flag = false;
bool delay15flag = false;
bool delay16flag = false;
bool delay17flag = false;
bool delay18flag = false;
bool delay19flag = false;
bool delay20flag = false;
bool delay21flag = false;
bool delay22flag = false;
bool delay23flag = false;
bool delay24flag = false;
bool delay25flag = false;
bool delay26flag = false;
bool delay27flag = false;
bool delay28flag = false;
bool delay1Completed = false;
uint32_t delaycounter = 0;
uint32_t delaycounter2 = 0;
uint32_t delaycounter3 = 0;
uint32_t whilecounter = 0;
uint8_t whilecounterarray[4] = {0};
uint8_t gpiointerruptflag = 0;
uint32_t pinstatus[50] = {0};
/*******************************************************************************
 * EnergyMeter variables and function prototypes
 ******************************************************************************/
uint32_t FLOAT2HEX(float);
uint8_t receiveBuffer[200]={0};
void ACEnergyMeter(uint32_t, uint32_t);
void DCEnergyMeter(uint32_t, uint32_t);
float byte2float(uint8_t*, bool);
void ftoc(float*, uint8_t);
bool delay2Completed = false;
bool delay3Completed = false;
bool delay4Completed = false;
bool delay5Completed = false;
bool delay6Completed = false;
bool modbusFlag = false;
bool modbusRequestFlag = false;
bool modbusResponseFlag = false;
bool f1 = false;
bool f2 = false;
float param[50] = {0};
uint16_t RBMS[20] = {0};
uint8_t afterpoint[20];
uint8_t beforepoint[20][10] = {0};
uint8_t CommSelection = 1;
uint8_t last_CommSelection = 0;
//uint8_t CommSelection = 7;
bool meter = true, METER_COMM_ENABLED = 1, meter_disable_flag = 0;
uint8_t ACMeterComm = 0;
#define t_out_DC 1000
#define t_polls_DC 1000
#define t_out_AC 50000
#define t_polls_AC 1000
uint8_t readCounter = 0;
bool acovervoltageflag = 0;
bool acundervoltageflag = 0;

/*******************************************************************************
 * RFID variables and Prototypes
 ******************************************************************************/
uint8_t read_value[64] = {0};
uint8_t writeTxData[18] = {0U};
Uid uid;
bool _7byteflag = false;
lpspi_transfer_t masterXfer;
uint8_t PCD_ReadRegister(pcd_register reg);
void PCD_ReadRegisterMultiple(pcd_register reg, uint8_t count, uint8_t values[], uint8_t rxAlign);
void PCD_WriteRegister(pcd_register reg, uint8_t value);
void PCD_WriteRegisterMultiple(pcd_register reg, uint8_t count, uint8_t values[]);
void PCD_Init();
void PCD_Reset();
void PCD_AntennaOn();
bool PICC_IsNewCardPresent();
statuscode PICC_RequestA(uint8_t *bufferATQA, uint8_t *bufferSize);
statuscode PICC_REQA_or_WUPA(uint8_t command, uint8_t *bufferATQA, uint8_t *bufferSize);
void PCD_ClearRegisterBitMask(uint8_t address, uint8_t mask);
statuscode PCD_TransceiveData(uint8_t *sendData, uint8_t sendLen, uint8_t *backData, uint8_t *backLen, uint8_t *validBits, uint8_t rxAlign, bool checkCRC, bool *tempcounter);
statuscode PCD_CommunicateWithPICC(uint8_t command, uint8_t waitIRq, uint8_t *sendData, uint8_t sendLen, uint8_t *backData, uint8_t *backLen, uint8_t *validBits, uint8_t rxAlign, bool checkCRC, bool *tempcounter);
statuscode PCD_CalculateCRC(uint8_t *data, uint8_t length,	uint8_t *result);
statuscode PICC_Select(Uid *uid, uint8_t validBits);
bool PICC_ReadCardSerial();
uint8_t read_address(uint8_t address);
void ReadRegister();
bool rfid = true, RFID_COMM_ENABLED = 1;																																																			//RFID communication enable flag.
bool HMICommflag = true, HMI_COMM_ENABLED = 1;																																																	//HMI communication enable flag.
bool OCPPFlag = true, OCPP_COMM_ENABLED = 1;																																																		//ESP communication enable flag.
bool temperatureFlag = true, TEMP_COMM_ENABLED = 1;																																																//Temperature enable flag
//bool RFIDoneTimeInitialization = true;
void faultRead();																																																			//Fault check function.
//void initialfaultcheck();
//uint8_t faultflag = 2;
bool acmetercommflag = 0;																																																	//AC meter communication status.
bool dcmetercommflag = 0;																																																	//GUN1 DC meter communication status.
bool dc2metercommflag = 0;																																																	//GUN2 DC meter communication status.
bool acmetercommfailure = 0;																																																//AC meter communication failure.
bool dcmetercommfailure = 0;																																																//GUN1 DC meter communication failure status.
bool dc2metercommfailure = 0;																																																//GUN2 DC meter communication failure status.
bool PEMcommflag[8] = {false, false, false, false, false, false, false, false}, moduleFaultflag[8] = {false, false, false, false, false, false, false, false}, PEMcommfailure = false, PEMCommRecoveredFlag = false, ACCONTACTORFIRSTTIMEON = 0;																																						//Module communication status flag for 8 modules.
//bool firstfaultcheckflag = false, firstfaultcheckflag2 = false;
bool firsttimefault = false, firsttimefault2 = false; 																																										//faulty condition check for GUN1 & GUN2
uint8_t RFID_ID[]={0xCB, 0x3B, 0x91, 0x28};																																													//Offline charging RFID.
uint8_t rfid_auth_flag = 0;																																																	//RFID authentication status send to HMI.
uint8_t plc_status[13] = {0x01,0x01,0x01,0x01,0x01,0x01,0x01,0x01,0x01,0x01,0x01,0x01,0x01}, plc2_status[13] = {0x01,0x01,0x01,0x01,0x01,0x01,0x01,0x01,0x01,0x01,0x01,0x01,0x01}, plc_failure = 0, plc2_failure = 0, plc3_failure = 0, plc4_failure = 0;		//PLC current state flag for GUN1 and GUN2. PLC failure check for GUN1 and GUN2.
bool plc1_vehicle_error = 0x00, plc2_vehicle_error = 0x00;																																									//Vehicle side plc error for GUN1 and GUN2.
uint8_t initialSOC = 0, initialSOC2 = 0, StartSOC = 0, StartSOC2, EndSOC = 0 , EndSOC2=0, charginginitialSOC=0, charginginitialSOC2=0, finalSOC=0, finalSOC2=0;																																													//Initial SOC GUN1 and GUN2.
float initialEnergy = 0, initialEnergy2 = 0, finalEnergy = 0, finalEnergy2 = 0, SessionEnergyConsumption = 0, SessionEnergyConsumption2 = 0;																																												//Initial GUN1 and GUN2 DC energy.
uint8_t ocpp_comm_status = 1;																																																//ESP communication failure status.
//uint8_t currentmoduleno = 0;
//bool onetimeupdate[8] = {true};
//bool onetimeupdate2[8] = {true};
//bool onetimeupdate3 = true;
//bool onetimeupdate4 = true;
//bool PEMflag = 0;
//bool OCPPflag = 1;
//bool ACDCMeterflag = 0;
//bool PLCflag = 0;
//bool HMIflag = 0;
uint8_t gunstatus = 0, gunstatus2 = 0, last_gunstatus[4] = {0};																																														//GUN1 and GUN2 charging status.
//uint8_t error_codes = 0;
//uint8_t gunstatus_returned = 0;
//uint8_t ethernet_status = 1, wifi_status = 1, gsm_status = 1, cms_status = 1;
WIFI_STATUS wifi_status = wifi_disconnected; ETHERNET_STATUS ethernet_status = ethernet_disconnected; CMS_STATUS cms_status = cms_disconnected; GSM_STATUS gsm_status = gsm_disconnected;								//Network and CMS connectivity status.
//uint8_t rfid_tapped = 0;
void ResetUID();																																																			//Reset RFID function.
//uint8_t gun_no = 1, no_of_gun = 2;																																															//Current GUN communicating with. Total no. of GUNs in the system.
bool handlefaultoperation_1 = 0, handlefaultoperation_2 = 0;																																								//Handle fault in plc routine(0) or fault routine(1).
uint8_t module1failurecounter = 0, module2failurecounter = 0;																																								//Module1 communication counter to check the communication stability and failure. Module2 communication counter to check communication stability and failure.
//int32_t CAN1_INTERRUPT_STATUS = 0;
bool PLCCommFlag = 1;																																																		//PLC Communication enable flag.
bool hmimessageselection = 0;																																																//Flag for HMI multiple modbus message communication on single page.
uint8_t gunselection = 1, lastgunselection = 1;																																																	//Select GUN for charging initiation and stop charging.
bool logs_display_selection = 0, last_logs_display_selection = 0;
uint8_t modulechangeover = 0, modulechangeover2 = 0;																																																//counter to control the speed to change the current when no. of modules go from multiple to single on a GUN.
uint8_t meterhmicounter = 0;																																																//counter to control the frequency of meter and hmi access.
bool PEMComm = 1;																																																			//Module communication enable flag.
//uint8_t PEMCommCounter=0;
uint8_t read_temperature_flag = 0;																																															//selection of adc to read temperature on GUN1 and GUN2.
uint32_t ADCVal[4] = {0,0,0,0};																																																//ADC value of the four temperature ADC's.
float Rtherm[4] = {1097.3, 1097.3, 1097.3, 1097.3};																																											//Thermal resistance of the PT1000.
float gun1temp[2] = {25.0, 25.0};																																															//Temperature of GUN1+ and GUN1-.
float gun2temp[2] = {25.0, 25.0};																																															//Temperature of GUN2+ and GUN2-.
bool overtemp[2] = {0,0};																																																	//Overtemperature flag to show high temperature fault on GUN1 and GUN2.
uint8_t COUNTER_OVERTEMP[2] = {0};
//uint8_t no_of_gun_var2 = 1;																																																	//Total no. of GUNs for energy meter communication.
uint8_t gun_command = 0, gun_command2 = 0, gunstatus_display, gunstatus2_display, rfid_status = 0,  last_rfid_status = 0, txn_status = 0, last_txn_status[4] = {0}, rfid_status2 = 0, txn_status2 = 0;																											//Command from ESP32 to start charging and stop charging on GUN1 and GUN2. GUN1 and GUN2 status display on HMI. RFID authorization status send by CMS to charger. Transaction authorization status send by CMS to charger.
bool rfid_auth_flag_onetime_update2 = 0, rfid_auth_flag_onetime_update = 0;																																					//One time update RFID status to successful, send to HMI for GUN1 and GUN2.
uint32_t uarttimeout = 1000000;																																																//UART timeout configure for read operation.
uint64_t rfid_gun_map[2] = {0x00, 0x00};																																													//Store the last RFID used to start transaction to associate RFID with the particular transaction on GUN1 and GUN2.
uint64_t temp_rfid = 0x00;																																																	//Keeps the RFID tapped currently for start transaction and stores in the rfid_gun_map[] array. Used for RFID association with the GUN on which start charging command given.
bool delay24Completed = 0;
bool delay25Completed = 0;
bool delay26Completed = 0;
bool delay27Completed = 0;
bool delay28Completed = 0;
bool delay29Completed = 0;
bool delay30Completed = 0;
bool delay31Completed = 0;
bool delay32Completed = 0;
bool delay33Completed = 0;
bool delay34Completed = 0;
bool delay35Completed = 0;
bool delay36Completed = 0;
bool delay37Completed = 0;
bool delay38Completed = 0;
bool delay39Completed = 0;
bool delay40Completed = 0;
bool delay41Completed = 0;
bool delay42Completed = 0;
bool delay43Completed = 0;
bool delay44Completed = 0;
bool delay45Completed = 0;
bool delay46Completed = 0;
bool delay47Completed = 0;
bool delay48Completed = 0;
bool delay49Completed = 0;
bool delay50Completed = 0;
bool delay51Completed = 0;
bool delay52Completed = 0;
uint8_t meter_type = 0; 			// 0 - AC, 1 - GUN1 DC, 2 - GUN2 DC
//uint8_t AC_meter_make = 2; 			// 0 - Selec, 1 - Elmeasure, 2 - Setrans BMS
//uint8_t DC_meter_make[4] = {1,1,0,0};	// 0 - Rishabh, 1 - Elmeasure
bool teraterm_control_enabled = 0;
bool overcurrent[4] = {0};
bool undervoltage[4] = {0};
bool undervoltage_hmidisplay[4] = {0};
bool overcurrent_hmidisplay[4] = {0};
uint8_t chargingMode = 0, chargingMode2 = 0, lastchargingmode[4] = {0}, rateresetcounter=0;
bool allowratereset = 0, settingsetflag = 0;
float total_quantity[4] = {0};
uint16_t amount_gun[4] = {0}, unit_gun[4] = {0}, rate=20;
bool setvalue_unit_charging[4]={0}, lastsetvalue_unit_charging[4]={0}, setvalue_amount_charging[4]={0}, lastsetvalue_amount_charging[4]={0}, setvalue_ratesetflag=0, lastsetvalue_ratesetflag=0;
uint8_t displayflag_gun[4] = {0};
uint32_t errorplc[4] = {0,0,0,0};
uint32_t lasterrorplc[4] = {0,0,0,0};
bool meterTXflag = 0, meterRXflag = 0;
uint8_t display_counter[30] = {0};
bool showfaultfirsttime[30] = {1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1};
uint8_t lastCPState[4] = {0};
bool lastPEMcommfailurestatus = true;
bool showGUNsummaryflag[4] = {0}, showGUNsummaryonceflag[4] = {0};
uint8_t savecurrentroutine = 6;
void changeroutine();
void setCommSelection(uint8_t normal_comm_sequence, uint8_t updated_communication_sequence, uint8_t save_current_routine);
bool firsttimeenter = 1;
void RFID();
void RFID_SENSING();
void RFID_RESET_CONDITION_CHECK();
void communication_routine_change();
uint8_t QRCodeArray[4][QRCODE_MAX_LENGTH] = {{0},{0},{0},{0}};
uint8_t QRCodeArraylength[4] = {0};
bool demandAbove25[8] = {0,0,0,0,0,0,0,0};
bool RFID_REMOTE_STOP_FLAG[4] = {0};
uint8_t counterESPComm = 0;
uint32_t transaction_id[4] = {0};
uint32_t DATE_TIME_TIMER = 0;
//bool plug_n_play = 0, plug_n_play2 = 0;
bool PowerLimitfaultDisable(int GUN_NO, bool logical_and);
//bool auto_charge_flag = 1;
uint8_t autocharge_gun_command = 0, autocharge_gun_command2 = 0;
bool reset_autocharge_gun_command_flag = 0, reset_autocharge_gun_command2_flag = 0;
bool autocharge_authorize_mac_flag = 0;
bool MAC_authorize_flagset[4] = {0};
char transaction_buffer[50][200], fault_buffer[50][200];
bool transaction_display_flag = 0, fault_display_flag = 0;
uint8_t COUNTER_QRCODEDISPLAY = 0;
//bool SDCARD_enable_flag = 0;
uint64_t rfidTagIDs[] = {0x076DE51C, 0x1B0FB489, 0x0742291C, 0xF4AB3B04, 0xCB6FCE2F, 0x94D63804, 0x916EA489, 0xB8A66B33, 0x748AE103, 0xB1B05A1D};
bool CheckGunWiseModuleWorking(uint8_t gun_no);
uint8_t lastEVErrorCode = 0;
uint8_t no_of_modules_alive[4] = {0};
bool charginginitiateflag = 0, charginginitiateflag2 = 0;
bool sudden_drop_flag[4] = {0};
uint8_t counter_overcurrent_trip[4] = {0};
bool waiting_time_check_plc_comm[4] = {0};
bool plcresetongunconnectionflag[4] = {1,1,1,1};
bool unplug_delay_display[4] = {1,1,1,1};
snvs_hp_rtc_datetime_t date_time, start_time[4], stop_time[4];
bool rectifier_fault_detect_on = 0;
uint8_t session_end_reason[4] = {50,50,50,50};
bool no_powerloss_flag = 0;
bool charging_initiated_flag[4] = {0};
bool autocharge_acknowledgement = 0;
//void qrcode_macid_reset(uint8_t);
bool emergency_status[2] = {0};
bool powerloss_status[2] = {0};
bool groundfault_status[2] = {0};
bool isolation1_status[2] = {0};
bool isolation2_status[2] = {0};
uint8_t powerloss_data_from_esp32[4] = {1};
bool commissioning_var[4] = {0};
bool commissioning_flag = 1;

void SD_Card_Test(void);
void READ_WRITE();
uint8_t SDCARD_TX_RX_TIMEOUT_COUNTER = 0, SDCARD_TX_RX_TIMEOUT_COUNTER2 = 0, SDCARD_TX_RX_TIMEOUT_COUNTER3 = 0;
bool SDCARD_TX_RX_TIMEOUT_FLAG = 0, SDCARD_TX_RX_TIMEOUT_FLAG2 = 0, SDCARD_TX_RX_TIMEOUT_FLAG3 = 0;
char RW_Buffer[200];
FATFS FatFs;
FIL Fil;
FATFS *FS_Ptr;
UINT RWC, WWC; // Read/Write Word Counter
DWORD FreeClusters;
uint32_t TotalSize, FreeSpace;
bool FileOpenFailed = 1;
bool datalogflag[24] = {0};
/*
 * @brief   Application entry point.
 */
int main(void) {

    /* Init board hardware. */
    BOARD_ConfigMPU();
    BOARD_InitBootPins();
    BOARD_InitBootClocks();
    BOARD_InitBootPeripherals();
#ifndef BOARD_INIT_DEBUG_CONSOLE_PERIPHERAL
    /* Init FSL debug console. */
    BOARD_InitDebugConsole();
#endif

//    lpspi_transfer_function(&lpspi_master_transfer, WRITE, &transmitdata[0], 13, 30);
//    LPSPI_MasterInit(LPSPI2_PERIPHERAL, &LPSPI2_config, LPSPI2_CLOCK_FREQ);
//    display("WELCOME V", 9);
//    displaydecimaldata8bit(SECC_VERSION, 1);
//    display(".", 1);
//    displaydecimaldata8bit(SECC_RELEASE, 1);
//    display("_", 1);
//    displaydecimaldata16bit(SECC_KW_MAXGUNS, 1);
//    display("T_", 2);
//    displaydecimaldata32bit(DATE, 1);
//    display("\n\r", 2);

    SDK_DelayAtLeastUs(100000, CLOCK_GetFreq(kCLOCK_CpuClk));

    APPInit();

    if(moduleType == Tonhe)
    	initialize_receive_buffer();
    else
    	initialize_receive_buffer_maxwell();
    EVSEInitialize();

    SDK_DelayAtLeastUs(1000000, CLOCK_GetFreq(kCLOCK_CpuClk));

    display("WELCOME V4.5_130T_251008\n\r", 26);
//    displaydecimaldata8bit(&SECC_VERSION, 1);
//    display(".", 1);
//    displaydecimaldata8bit(&SECC_RELEASE, 1);
//    display("_", 1);
//    displaydecimaldata16bit(&SECC_KW_MAXGUNS, 1);
//    display("T_", 2);
//    displaydecimaldata32bit(&DATE, 1);
    for(int i=0; i<5; i++)
    	lpspi_transfer_function(&lpspi_master_transfer, WRITE, &transmitdata[0], 13, 30);
    SDK_DelayAtLeastUs(100000, CLOCK_GetFreq(kCLOCK_CpuClk));

//    MX_FATFS_Init();
//    SD_Card_Test();
//    DATA_LOGGING();
    /* Enter an infinite loop, just incrementing a counter. */
    while(1)
    {
    	if(!delay5Completed)
    		Delay(1000, &delay5Completed);
    	else
    	{
    	   	if(previousStatusCounter != statuscounter)
    	   	{
    	   		previousStatusCounter = statuscounter;
    	   		samestatuscounterfreq = 0;
    	  	}
    		else
    	  	{
    	   		samestatuscounterfreq++;
        		if(samestatuscounterfreq > 10000000)
        		{
        			samestatuscounterfreq = 0;
        	    	messageselectionflag = 0;
        		}
        	}
    	   	charging_duration_print();
    	   	overcurrent_trip_vehicle_side_manage();
//    	   	RFIDResetTimeout();
    	   	waiting_for_plc_comm();
    	   	EVSEProcessingFinish();
    	   	system_reboot();
    	   	evdisconnect_reset();
//    	   	set_autocharge_from_esp32();
//    	   	set_MAX_ratings();
    	   	store_hardware_faults();
    	   	ready_gun_for_next_txn();
    	   	power_delivery_capacity();
//    	   	smartchargingfunction();
    	   	temperaturederating();
    	   	reservation_counter_generate();
    	   	commissioning_time();
    	   	power_sharing_on_both_gun_connected();
    	   	if(ENERGY_EFFICIENT_FLAG)
    	   		ACCONTACTOROPERATE();
//    		AMT_QTY_BASED_STOP_CHARGE_CONTROL();
//    	   	CONTROL_PERIPHERAL_COMM_ON_VEHICLE_STATE();
//    	   	oneminutetimeoutondisconnect();
        	/* ....-> Metering(AC-DC) -> RFID -> CAN(Module&PLC) -> HMI  -> RFID -> CAN(Module&PLC) -> ESP32  -> RFID -> CAN(Module&PLC) -> Temperature  -> RFID -> CAN(Module&PLC) -> Metering AC/DC....*/
    	   	if(!module_plc_communication_flag)
    	   	{
    	   		if(CommSelection == 0)					/*...........................Energy Metering...........................*/
    	   		{
    	   			if(firsttimeenter)
    	   			{
    	   				firsttimeenter = 0;
    	   				display("METER2\n\r", 8);
    	   			}
    	   			/*...........................Metering(AC-DC)...........................*/
    	   			if(meter)
    	   				metercommfunc(&meter_type);
    	   			else
    	   			{
    	   				WDOG_Refresh(WDOG1);
    	   				firsttimeenter = 1;
    	   				module_plc_communication_flag = 1;
    	   				last_CommSelection = CommSelection;
//    	   				CommSelection = 1;
//    	    			faultRead();	/*.........Fault Check........*/
    	   			}
    	   			/*...........................Metering(AC-DC)...........................*/
    	   		}
    	   		else if(CommSelection == 1)					/*...........................IMD...........................*/
    	   		{
    	   			if(firsttimeenter)
    	   			{
    	   				firsttimeenter = 0;
    	   				display("IMD\n\r", 5);
    	   			}
    	   			/*...........................IMD...........................*/
    	   			if(IMD_flag)
    	   				IMDfunc();
    	   			else
    	   			{
    	   				WDOG_Refresh(WDOG1);
    	   				firsttimeenter = 1;
    	   				module_plc_communication_flag = 1;
    	   				last_CommSelection = CommSelection;
//    	   				CommSelection = 1;
//    	    			faultRead();	/*.........Fault Check........*/
    	   			}
    	   			/*...........................IMD...........................*/
    	   		}
    	   		else if(CommSelection == 2)	/*...........................HMI...........................*/
    	   		{
    	   			if(firsttimeenter)
    	   			{
    	   				firsttimeenter = 0;
    	   				display("HMI2\n\r", 6);
    	   			}
    	   			/*...........................HMI...........................*/
    	   			if(HMICommflag)
    	   				hmifunc();							/*.........HMI Communication Routine.........*/
    	   			else
    	   			{
    	   				WDOG_Refresh(WDOG1);
    	   				firsttimeenter = 1;
    	   				module_plc_communication_flag = 1;
    	   				last_CommSelection = CommSelection;
//    	   				CommSelection = 1;
//    	    			faultRead();	/*.........Fault Check........*/
    	   			}
    	   			/*...........................HMI...........................*/
    	   		}
    	   		else if(CommSelection == 3)	/*...........................ESP32...........................*/
    	   		{
    	   			if(firsttimeenter)
    	   			{
    	   				firsttimeenter = 0;
    	   				display("OCPP2\n\r", 7);
    	   			}
    	   			if(counterESPComm <= MAX_COUNTER_ESPCOMM)
    	   				counterESPComm++;
    	   			/*...........................ESP32...........................*/
    	   			if(OCPPFlag && counterESPComm > MAX_COUNTER_ESPCOMM)
    	   				OCPP_COMM();		/*.........ESP32 Communication Routine.........*/
    	   			else
    	   			{
    	   				WDOG_Refresh(WDOG1);
    	   				firsttimeenter = 1;
    	   				module_plc_communication_flag = 1;
    	   				last_CommSelection = CommSelection;
//    	   				CommSelection = 1;
//    	    			faultRead();	/*.........Fault Check........*/
    	   			}
    	   			/*...........................ESP32...........................*/
    	   		}
    	   		else if(CommSelection == 4)	/*...........................Temperature...........................*/
    	   		{
    	   			if(firsttimeenter)
    	   			{
    	   				firsttimeenter = 0;
    	   				display("TEMP2\n\r", 7);
    	   			}
    	   			if(temperatureFlag)
    	   			{
    	   				read_temperature();
    	   				temperatureflagchangefunction();
    	   			}
    	   			WDOG_Refresh(WDOG1);
    	   			firsttimeenter = 1;
	   				module_plc_communication_flag = 1;
	   				last_CommSelection = CommSelection;
//	   				CommSelection = 1;
//	   				temperatureflagchangefunction();
    	   		}
    	   		else if(CommSelection == 5)	/*...........................USB Teraterm routine...........................*/
    	   		{
    	   			if(firsttimeenter)
    	   			{
    	   				firsttimeenter = 0;
    	   				display("APP2\n\r", 6);
    	   			}
    	   			APPTask();
    	   			inputOperations();
    	   			if(!delay30Completed)
    	   			{
    	   				Delay5(2000000, &delay30Completed);
    	   			}
    	   			else
    	   			{
    	   				delay30Completed = 0;
    	   				WDOG_Refresh(WDOG1);
    	   			}
    	   		}
//    	   		else if(CommSelection == 6)
//    	   		{
//    	   			if(firsttimeenter)
//    	   			{
//    	   				firsttimeenter = 0;
//    	   				display("DATALOG\n\r", 9);
//    	   			}
//    	   			if(datalogflag)
//    	   			{
//    	   				DATA_LOG();
//    	   			}
//    	   			WDOG_Refresh(WDOG1);
//    	   			firsttimeenter = 1;
//	   				module_plc_communication_flag = 1;
//	   				last_CommSelection = CommSelection;
//    	   		}
    	   	}
    	   	else
    	   	{
//    	   		if(CommSelection == 1)
//    	   			RFID();
    	   		communication_routine_change();
//    	   		temperatureflagchangefunction();
//    	   		if(moduleType == Maxwell || moduleType == Belectriq)
    	   			CONTROL_PERIPHERAL_COMM_ON_VEHICLE_STATE();
//    	   			oneminutetimeoutondisconnect();
    	    		AMT_QTY_BASED_STOP_CHARGE_CONTROL();
    	    		rectifier_fault_detection_waittime();
//    	   			charging_duration_print();
    	   		if(ACCONTACTORFIRSTTIMEON)
    	   		{
    	   			CheckModuleWorking(1, &no_of_modules_alive[0]);
    	   			CheckModuleWorking(2, &no_of_modules_alive[1]);
    	   		}

    	   		if(lastEVErrorCode != evstatusdisplay.EVErrorCode)
    	   		{
    	   			display("\n\rEVErrorCode: ", 15);
    	   			displaydecimaldata8bit(&evstatusdisplay.EVErrorCode, 1);
    	   			display("\n\r", 2);
    	   			lastEVErrorCode = evstatusdisplay.EVErrorCode;
    	   		}

    	    	if(!MODULE_CAN_TRANSFER_STOP)
    	    	{
    	    		if(moduleType == Tonhe)
    	    		{
    	    			TonheCommunication();
    	    			display_func();
    	    		}
    	    		else if(moduleType == Maxwell || moduleType == Belectriq)
    	    		{
    	    			/*iter1:- messageType: BROADCAST, module_current_address: MODULE_BROADCAST_ADDRESS, set_output_voltage_broadcast: false, reg_val: SET_OUTPUT_VOLTAGE, group_no_set_once_flag: 0, no_of_times_groupno_set: 0, idx: 35, id: 0x060f8009, group_no: 1,*/
    	    			MaxwellCommunication();
//    	    			if((chargeinfo.StateMachineState < 0x02 || chargeinfo.StateMachineState > 0x05) && (chargeinfo_1.StateMachineState_1 < 0x02 || chargeinfo_1.StateMachineState_1 > 0x05))
    	    				display_func_maxwell();
    	    		}
    	    	}
    	    	PLCCommunication();
	   			APPTask();
	   			inputOperations();
    	   	}
    	}
    }
    return 0 ;
}

void Delay(uint32_t us, bool *delayCompleted)
{
	static uint32_t count = 0;
	static uint32_t timeDelay = 0;
	if(!delayflag)
	{
		count = counter;
		timeDelay = counter + us / 10;
		if(timeDelay < count)
		{
			counter = 0;
			count = 0;
			timeDelay = us / 10;
		}
		delayflag = true;
	}
	if(counter >= timeDelay)
	{
		*delayCompleted = true;
		delayflag = false;
	}
}

void Delay2(uint32_t us, bool *delayCompleted)
{
	static uint32_t count2 = 0;
	static uint32_t timeDelay2 = 0;
	if(!delay2flag)
	{
		count2 = counter2;
		timeDelay2 = counter2 + us / 10;
		if(timeDelay2 < count2)
		{
			counter2 = 0;
			count2 = 0;
			timeDelay2 = us / 10;
		}
		delay2flag = true;
	}
	if(counter2 >= timeDelay2)
	{
		*delayCompleted = true;
		delay2flag = false;
	}
}

void Delay3(uint32_t us, bool *delayCompleted)
{
	static uint32_t count3 = 0;
	static uint32_t timeDelay3 = 0;
	if(!delay3flag)
	{
		count3 = counter3;
		timeDelay3 = counter3 + us / 10;
		if(timeDelay3 < count3)
		{
			counter3 = 0;
			count3 = 0;
			timeDelay3 = us / 10;
		}
		delay3flag = true;
	}
	if(counter3 >= timeDelay3)
	{
		*delayCompleted = true;
		delay3flag = false;
	}
}

void Delay4(uint32_t us, bool *delayCompleted)
{
	static uint32_t count4 = 0;
	static uint32_t timeDelay4 = 0;
	if(!delay4flag)
	{
		count4 = counter4;
		timeDelay4 = counter4 + us / 10;
		if(timeDelay4 < count4)
		{
			counter4 = 0;
			count4 = 0;
			timeDelay4 = us / 10;
		}
		delay4flag = true;
	}
	if(counter4 >= timeDelay4)
	{
		*delayCompleted = true;
		delay4flag = false;
	}
}

void Delay5(uint32_t us, bool *delayCompleted)
{
	static uint32_t count5 = 0;
	static uint32_t timeDelay5 = 0;
	if(!delay5flag)
	{
		count5 = counter5;
		timeDelay5 = counter5 + us / 10;
		if(timeDelay5 < count5)
		{
			counter5 = 0;
			count5 = 0;
			timeDelay5 = us / 10;
		}
		delay5flag = true;
	}
	if(counter5 >= timeDelay5)
	{
		*delayCompleted = true;
		delay5flag = false;
	}
}

void Delay6(uint32_t us, bool *delayCompleted)
{
	static uint32_t count6 = 0;
	static uint32_t timeDelay6 = 0;
	if(!delay6flag)
	{
		count6 = counter6;
		timeDelay6 = counter6 + us / 10;
		if(timeDelay6 < count6)
		{
			counter6 = 0;
			count6 = 0;
			timeDelay6 = us / 10;
		}
		delay6flag = true;
	}
	if(counter6 >= timeDelay6)
	{
		*delayCompleted = true;
		delay6flag = false;
	}
}

void Delay7(uint32_t us, bool *delayCompleted)
{
	static uint32_t count7 = 0;
	static uint32_t timeDelay7 = 0;
	if(!delay7flag)
	{
		count7 = counter7;
		timeDelay7 = counter7 + us / 10;
		if(timeDelay7 < count7)
		{
			counter7 = 0;
			count7 = 0;
			timeDelay7 = us / 10;
		}
		delay7flag = true;
	}
	if(counter7 >= timeDelay7)
	{
		*delayCompleted = true;
		delay7flag = false;
	}
}

void Delay8(uint32_t us, bool *delayCompleted)
{
	static uint32_t count8 = 0;
	static uint32_t timeDelay8 = 0;
	if(!delay8flag)
	{
		count8 = counter8;
		timeDelay8 = counter8 + us / 10;
		if(timeDelay8 < count8)
		{
			counter8 = 0;
			count8 = 0;
			timeDelay8 = us / 10;
		}
		delay8flag = true;
	}
	if(counter8 >= timeDelay8)
	{
		*delayCompleted = true;
		delay8flag = false;
	}
}

void Delay9(uint32_t us, bool *delayCompleted)
{
	static uint32_t count9 = 0;
	static uint32_t timeDelay9 = 0;
	if(!delay9flag)
	{
		count9 = counter9;
		timeDelay9 = counter9 + us / 10;
		if(timeDelay9 < count9)
		{
			counter9 = 0;
			count9 = 0;
			timeDelay9 = us / 10;
		}
		delay9flag = true;
	}
	if(counter9 >= timeDelay9)
	{
		*delayCompleted = true;
		delay9flag = false;
	}
}

void Delay10(uint32_t us, bool *delayCompleted)
{
	static uint32_t count10 = 0;
	static uint32_t timeDelay10 = 0;
	if(!delay10flag)
	{
		count10 = counter10;
		timeDelay10 = counter10 + us / 10;
		if(timeDelay10 < count10)
		{
			counter10 = 0;
			count10 = 0;
			timeDelay10 = us / 10;
		}
		delay10flag = true;
	}
	if(counter10 >= timeDelay10)
	{
		*delayCompleted = true;
		delay10flag = false;
	}
}

void Delay11(uint32_t us, bool *delayCompleted)
{
	static uint32_t count11 = 0;
	static uint32_t timeDelay11 = 0;
	if(!delay11flag)
	{
		count11 = counter11;
		timeDelay11 = counter11 + us / 10;
		if(timeDelay11 < count11)
		{
			counter11 = 0;
			count11 = 0;
			timeDelay11 = us / 10;
		}
		delay11flag = true;
	}
	if(counter11 >= timeDelay11)
	{
		*delayCompleted = true;
		delay11flag = false;
	}
}

void Delay28(uint64_t us, bool *delayCompleted)
{
	static uint64_t count28 = 0;
	static uint64_t timeDelay28 = 0;
	if(!delay28flag)
	{
		count28 = counter28;
		timeDelay28 = counter28 + us / 10;
		if(timeDelay28 < count28)
		{
			counter28 = 0;
			count28 = 0;
			timeDelay28 = us / 10;
		}
		delay28flag = true;
	}
	if(counter28 >= timeDelay28)
	{
		*delayCompleted = true;
		delay28flag = false;
	}
}

void Delay27(uint32_t us, bool *delayCompleted)
{
	static uint32_t count27 = 0;
	static uint32_t timeDelay27 = 0;
	if(!delay27flag)
	{
		count27 = counter27;
		timeDelay27 = counter27 + us / 10;
		if(timeDelay27 < count27)
		{
			counter27 = 0;
			count27 = 0;
			timeDelay27 = us / 10;
		}
		delay27flag = true;
	}
	if(counter27 >= timeDelay27)
	{
		*delayCompleted = true;
		delay27flag = false;
	}
}

void Delay26(uint32_t us, bool *delayCompleted)
{
	static uint32_t count26 = 0;
	static uint32_t timeDelay26 = 0;
	if(!delay26flag)
	{
		count26 = counter26;
		timeDelay26 = counter26 + us / 10;
		if(timeDelay26 < count26)
		{
			counter26 = 0;
			count26 = 0;
			timeDelay26 = us / 10;
		}
		delay26flag = true;
	}
	if(counter26 >= timeDelay26)
	{
		*delayCompleted = true;
		delay26flag = false;
	}
}

void Delay25(uint32_t us, bool *delayCompleted)
{
	static uint32_t count25 = 0;
	static uint32_t timeDelay25 = 0;
	if(!delay25flag)
	{
		count25 = counter25;
		timeDelay25 = counter25 + us / 10;
		if(timeDelay25 < count25)
		{
			counter25 = 0;
			count25 = 0;
			timeDelay25 = us / 10;
		}
		delay25flag = true;
	}
	if(counter25 >= timeDelay25)
	{
		*delayCompleted = true;
		delay25flag = false;
	}
}

void Delay24(uint32_t us, bool *delayCompleted)
{
	static uint32_t count24 = 0;
	static uint32_t timeDelay24 = 0;
	if(!delay24flag)
	{
		count24 = counter24;
		timeDelay24 = counter24 + us / 10;
		if(timeDelay24 < count24)
		{
			counter24 = 0;
			count24 = 0;
			timeDelay24 = us / 10;
		}
		delay24flag = true;
	}
	if(counter24 >= timeDelay24)
	{
		*delayCompleted = true;
		delay24flag = false;
	}
}

void Delay23(uint32_t us, bool *delayCompleted)
{
	static uint32_t count23 = 0;
	static uint32_t timeDelay23 = 0;
	if(!delay23flag)
	{
		count23 = counter23;
		timeDelay23 = counter23 + us / 10;
		if(timeDelay23 < count23)
		{
			counter23 = 0;
			count23 = 0;
			timeDelay23 = us / 10;
		}
		delay23flag = true;
	}
	if(counter23 >= timeDelay23)
	{
		*delayCompleted = true;
		delay23flag = false;
	}
}

void Delay22(uint32_t us, bool *delayCompleted)
{
	static uint32_t count22 = 0;
	static uint32_t timeDelay22 = 0;
	if(!delay22flag)
	{
		count22 = counter22;
		timeDelay22 = counter22 + us / 10;
		if(timeDelay22 < count22)
		{
			counter22 = 0;
			count22 = 0;
			timeDelay22 = us / 10;
		}
		delay22flag = true;
	}
	if(counter22 >= timeDelay22)
	{
		*delayCompleted = true;
		delay22flag = false;
	}
}

void Delay21(uint32_t us, bool *delayCompleted)
{
	static uint32_t count21 = 0;
	static uint32_t timeDelay21 = 0;
	if(!delay21flag)
	{
		count21 = counter21;
		timeDelay21 = counter21 + us / 10;
		if(timeDelay21 < count21)
		{
			counter21 = 0;
			count21 = 0;
			timeDelay21 = us / 10;
		}
		delay21flag = true;
	}
	if(counter21 >= timeDelay21)
	{
		*delayCompleted = true;
		delay21flag = false;
	}
}

void Delay20(uint32_t us, bool *delayCompleted)
{
	static uint32_t count20 = 0;
	static uint32_t timeDelay20 = 0;
	if(!delay20flag)
	{
		count20 = counter20;
		timeDelay20 = counter20 + us / 10;
		if(timeDelay20 < count20)
		{
			counter20 = 0;
			count20 = 0;
			timeDelay20 = us / 10;
		}
		delay20flag = true;
	}
	if(counter20 >= timeDelay20)
	{
		*delayCompleted = true;
		delay20flag = false;
	}
}

void Delay19(uint32_t us, bool *delayCompleted)
{
	static uint32_t count19 = 0;
	static uint32_t timeDelay19 = 0;
	if(!delay19flag)
	{
		count19 = counter19;
		timeDelay19 = counter19 + us / 10;
		if(timeDelay19 < count19)
		{
			counter19 = 0;
			count19 = 0;
			timeDelay19 = us / 10;
		}
		delay19flag = true;
	}
	if(counter19 >= timeDelay19)
	{
		*delayCompleted = true;
		delay19flag = false;
	}
}

void Delay18(uint32_t us, bool *delayCompleted)
{
	static uint32_t count18 = 0;
	static uint32_t timeDelay18 = 0;
	if(!delay18flag)
	{
		count18 = counter18;
		timeDelay18 = counter18 + us / 10;
		if(timeDelay18 < count18)
		{
			counter18 = 0;
			count18 = 0;
			timeDelay18 = us / 10;
		}
		delay18flag = true;
	}
	if(counter18 >= timeDelay18)
	{
		*delayCompleted = true;
		delay18flag = false;
	}
}

void Delay17(uint32_t us, bool *delayCompleted)
{
	static uint32_t count17 = 0;
	static uint32_t timeDelay17 = 0;
	if(!delay17flag)
	{
		count17 = counter17;
		timeDelay17 = counter17 + us / 10;
		if(timeDelay17 < count17)
		{
			counter17 = 0;
			count17 = 0;
			timeDelay17 = us / 10;
		}
		delay17flag = true;
	}
	if(counter17 >= timeDelay17)
	{
		*delayCompleted = true;
		delay17flag = false;
	}
}

void Delay16(uint32_t us, bool *delayCompleted)
{
	static uint32_t count16 = 0;
	static uint32_t timeDelay16 = 0;
	if(!delay16flag)
	{
		count16 = counter16;
		timeDelay16 = counter16 + us / 10;
		if(timeDelay16 < count16)
		{
			counter16 = 0;
			count16 = 0;
			timeDelay16 = us / 10;
		}
		delay16flag = true;
	}
	if(counter16 >= timeDelay16)
	{
		*delayCompleted = true;
		delay16flag = false;
	}
}

void Delay15(uint32_t us, bool *delayCompleted)
{
	static uint32_t count15 = 0;
	static uint32_t timeDelay15 = 0;
	if(!delay15flag)
	{
		count15 = counter15;
		timeDelay15 = counter15 + us / 10;
		if(timeDelay15 < count15)
		{
			counter15 = 0;
			count15 = 0;
			timeDelay15 = us / 10;
		}
		delay15flag = true;
	}
	if(counter15 >= timeDelay15)
	{
		*delayCompleted = true;
		delay15flag = false;
	}
}

void Delay14(uint32_t us, bool *delayCompleted)
{
	static uint32_t count14 = 0;
	static uint32_t timeDelay14 = 0;
	if(!delay14flag)
	{
		count14 = counter14;
		timeDelay14 = counter14 + us / 10;
		if(timeDelay14 < count14)
		{
			counter14 = 0;
			count14 = 0;
			timeDelay14 = us / 10;
		}
		delay14flag = true;
	}
	if(counter14 >= timeDelay14)
	{
		*delayCompleted = true;
		delay14flag = false;
	}
}

void Delay13(uint32_t us, bool *delayCompleted)
{
	static uint32_t count13 = 0;
	static uint32_t timeDelay13 = 0;
	if(!delay13flag)
	{
		count13 = counter13;
		timeDelay13 = counter13 + us / 10;
		if(timeDelay13 < count13)
		{
			counter13 = 0;
			count13 = 0;
			timeDelay13 = us / 10;
		}
		delay13flag = true;
	}
	if(counter13 >= timeDelay13)
	{
		*delayCompleted = true;
		delay13flag = false;
	}
}

void Delay12(uint32_t us, bool *delayCompleted)
{
	static uint32_t count12 = 0;
	static uint32_t timeDelay12 = 0;
	if(!delay12flag)
	{
		count12 = counter12;
		timeDelay12 = counter12 + us / 10;
		if(timeDelay12 < count12)
		{
			counter12 = 0;
			count12 = 0;
			timeDelay12 = us / 10;
		}
		delay12flag = true;
	}
	if(counter12 >= timeDelay12)
	{
		*delayCompleted = true;
		delay12flag = false;
	}
}

void fastLoop(){
	counter++;
	counter2++;
	counter3++;
	counter4++;
	counter5++;
	counter6++;
	counter7++;
	counter8++;
	counter9++;
	counter10++;
	counter11++;
	counter12++;
	counter13++;
	counter14++;
	counter15++;
	counter16++;
	counter17++;
	counter18++;
	counter19++;
	counter20++;
	counter21++;
	counter22++;
	counter23++;
	counter24++;
	counter25++;
	counter26++;
	counter27++;
	counter28++;
	DATE_TIME_TIMER++;
	if(chargeinfo.StateMachineState == 0x06)
		TIME_COUNTER_GUN1++;
	if(chargeinfo_1.StateMachineState_1 == 0x06)
		TIME_COUNTER_GUN2++;
	if(startenergycounterflag[0])
		energycounter[0]++;
	if(startenergycounterflag[1])
		energycounter[1]++;
	if(SDCARD_TX_RX_TIMEOUT_FLAG)
	{
		SDCARD_TX_RX_TIMEOUT_COUNTER++;
		if(SDCARD_TX_RX_TIMEOUT_COUNTER>=100)
		{
			if(Timer1)
				Timer1--;
			SDCARD_TX_RX_TIMEOUT_COUNTER = 0;
		}
	}
	if(SDCARD_TX_RX_TIMEOUT_FLAG2)
	{
		SDCARD_TX_RX_TIMEOUT_COUNTER2++;
		if(SDCARD_TX_RX_TIMEOUT_COUNTER2>=100)
		{
			if(Timer2)
				Timer2--;
			SDCARD_TX_RX_TIMEOUT_COUNTER2 = 0;
		}
	}
}

/* PIT_IRQn interrupt handler */
void PIT_IRQHANDLER(void) {
  /*  Place your code here */
  /* Add for ARM errata 838869, affects Cortex-M4, Cortex-M4F
     Store immediate overlapping exception return operation might vector to incorrect interrupt. */
	/* Disable interrupts from channel 0. */
	  PIT_DisableInterrupts(PIT_PERIPHERAL, PIT_CHANNEL_0, kPIT_TimerInterruptEnable);
	  /* Disable interrupt PIT_IRQN request in the NVIC */
	  DisableIRQ(PIT_IRQN);
	  PIT_ClearStatusFlags(PIT_PERIPHERAL, PIT_CHANNEL_0, kPIT_TimerFlag);

	  fastLoop();

  #if defined __CORTEX_M && (__CORTEX_M == 4U)
    __DSB();
  #endif
    /* Enable interrupts from channel 0. */
      PIT_EnableInterrupts(PIT_PERIPHERAL, PIT_CHANNEL_0, kPIT_TimerInterruptEnable);
      /* Enable interrupt PIT_IRQN request in the NVIC */
      EnableIRQ(PIT_IRQN);
}

void faultRead()
{
		if(/*(GPIO_PinRead(GPIO2, 4U) && GPIO_PinRead(GPIO2, 3U)) || */GPIO_PinRead(GPIO2, 2U) || groundfault_status[0] || GPIO_PinRead(GPIO2, 1U) || GPIO_PinRead(GPIO2, 27U) || powerloss_status[0] || GPIO_PinRead(GPIO2, 0U) || emergency_status[0] || acovervoltageflag || acundervoltageflag || acmetercommfailure || (!CheckGunWiseModuleWorking(1) && !CheckGunWiseModuleWorking(2) && rectifier_fault_detect_on) /*((readalarmstatus[0] != 0x00400000) && PowerLimitfaultDisable(0, 1) && (readalarmstatus[0] != 0x00000000) && moduleFaultflag[0] == 1 && (readalarmstatus[1] != 0x00400000) && PowerLimitfaultDisable(1, 1) && (readalarmstatus[1] != 0x00000000) && moduleFaultflag[1] == 1)*/ || (overcurrent[0] && overcurrent[1])/* || (PEMcommflag[0] && PEMcommflag[1]) || ((dcmetercommfailure || plc_failure || plc1_vehicle_error) && (dc2metercommfailure || plc2_failure || plc2_vehicle_error))*/)
		{
//			if(0 == GPIO_PinRead(GPIO2, 27))
//				GPIO_PinWrite(GPIO2, 27, 1);
//			if(0 == GPIO_PinRead(GPIO2, 28))
//				GPIO_PinWrite(GPIO2, 28, 1);
			//Both GUN1 & GUN2 not ready for charging....
			if(firsttimefault || firsttimefault2)
			{
				//Turn OFF C1 and C4 if already ON
				//Turn OFF C2 and C5 if already ON
				//Turn OFF C3 and C6 if already ON
				if(1 == GPIO_PinRead(GPIO2, 19U))
				{
					GPIO_PinWrite(GPIO2, 19U, 0U);
					display("\n\rF1",4);
				}
				if(1 == GPIO_PinRead(GPIO2, 21U))
					GPIO_PinWrite(GPIO2, 21U, 0U);
				if(1 == GPIO_PinRead(GPIO2, 20U))
				{
					GPIO_PinWrite(GPIO2, 20U, 0U);
					display("\n\rF2",4);
				}
//				CommSelection = 0;
//				messageselectionflag = 1;
				firsttimefault = false;
				firsttimefault2 = false;
//				showfaultfirsttime[1] = 1;showfaultfirsttime[3] = 1;showfaultfirsttime[5] = 1;showfaultfirsttime[7] = 1;showfaultfirsttime[9] = 1;showfaultfirsttime[11] = 1;
//				showfaultfirsttime[2] = 1;showfaultfirsttime[4] = 1;showfaultfirsttime[6] = 1;showfaultfirsttime[8] = 1;showfaultfirsttime[10] = 1;showfaultfirsttime[12] = 1;
//				SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//				display("BOTH GUN FAULT\n\r", 16);

			}
//			rfid_gun_map[0] = 0x00;
//			rfid_gun_map[1] = 0x00;
//			LPUART_WriteBlocking(debuggingLPUART, "Err", 3);
//			LPUART_WriteBlocking(debuggingLPUART, "\n", 1);
			showfaultfirsttime[1] = 1;showfaultfirsttime[3] = 1;showfaultfirsttime[5] = 1;showfaultfirsttime[7] = 1;showfaultfirsttime[9] = 1;showfaultfirsttime[11] = 1;
			showfaultfirsttime[2] = 1;showfaultfirsttime[4] = 1;showfaultfirsttime[6] = 1;showfaultfirsttime[8] = 1;showfaultfirsttime[10] = 1;showfaultfirsttime[12] = 1;
			if(showfaultfirsttime[0])
			{
				showfaultfirsttime[0] = 0;
//				SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
				display("BOTH GUN FAULT\n\r", 16);
				display("PEMCOMMFLAG[0]: ", 16);
				displaydecimaldata8bit(&PEMcommflag[0], 1);
				display("\n\rreadalarmstatus[0]: ", 22);
				displaydecimaldata32bit(&readalarmstatus[0], 1);
				display("\n\rmodulefaultflag[0]: ", 22);
				displaydecimaldata8bit(&moduleFaultflag[0], 1);
//				SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
			}

			if((((gunstatus != 0 && gunstatus < 3) || ((gun_command == 1 || gun_command == 2) && (txn_status == 0 || txn_status == 5 || txn_status == 6 || txn_status == 7) && !plug_n_play) || (plug_n_play && evsedcstatus.EVSEStatusCode == 1))/* && !auto_charge_flag*/)/*||(auto_charge_flag && gunstatus == 2)*/)
			{
				if(gunstatus == 1)
					gunstatus_display_finished_timeout = PLC_RESET_COUNTER;
				gunstatus = 3;
				counter_evdisconnect[0] = 0;
				evdisconnect_reset_flag[0] = 0;
			}
			if((((gunstatus2 != 0 && gunstatus2 < 3) || ((gun_command2 == 1 || gun_command2 == 2) && (txn_status2 == 0 || txn_status2 == 5 || txn_status2 == 6 || txn_status2 == 7) && !plug_n_play2) || (plug_n_play2 && evsedcstatus_1.EVSEStatusCode_1 == 1))/* && !auto_charge_flag*/)/*||(auto_charge_flag && gunstatus2 == 2)*/)
			{
				if(gunstatus2 == 1)
					gunstatus2_display_finished_timeout = PLC_RESET_COUNTER;
				gunstatus2 = 3;
				counter_evdisconnect[1] = 0;
				evdisconnect_reset_flag[1] = 0;
			}
			handlefaultoperation_1 = 1;
			handlefaultoperation_2 = 1;
			if(no_of_modules_alive[0]>0)
				countactivemodule = no_of_modules_alive[0];
			if(no_of_modules_alive[1]>0)
				countactivemodule2 = no_of_modules_alive[1];
//			if(evsedcstatus.EVSEStatusCode != 0)
//				evsedcstatus.EVSEStatusCode = 0x05;
//			if(evsedcstatus_1.EVSEStatusCode_1 != 0)
//				evsedcstatus_1.EVSEStatusCode_1 = 0x05;
			if(evsedcstatus.EVSEStatusCode == 0x01)
				evsedcstatus.EVSEStatusCode = 0x02;
//			else if(evsedcstatus.EVSEStatusCode == 0x0C)
//				evsedcstatus.EVSEStatusCode = 0x00;
			if(evsedcstatus_1.EVSEStatusCode_1 == 0x01)
				evsedcstatus_1.EVSEStatusCode_1 = 0x02;
//			else if(evsedcstatus_1.EVSEStatusCode_1 == 0x0C)
//				evsedcstatus_1.EVSEStatusCode_1 = 0x00;
//			setoutputcurrent[0] = (float)(0.033);
//			boot[0] = 0x00010000;
//			setoutputcurrent[1] = (float)(0.033);
//			boot[1] = 0x00010000;
			if(moduleType == Tonhe)
			{
				module_parameter_setting_broadcast.module_processing_message_flag = 0x0;
				module_start_stop_broadcast.module_processing_message_flag = 0x0;
				for(uint8_t i=1; i<MODULE_MAX_ADDRESS+1; i++)
				{
					module_parameter_setting_broadcast.module_processing_message_flag |= 0x01<<(i-1);
					module_start_stop_broadcast.module_processing_message_flag |= 0x01<<(i-1);
				}
				module_parameter_setting_broadcast.charging_current = (float)(0.033);
				module_start_stop_broadcast.module_start_stop = stop;
//				for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//				{
//					start_stop_over_undervoltage_Sett[j-1].charging_current = (float)(0.033);
//					start_stop_over_undervoltage_Sett[j-1].module_start_stop = stop;
//				}
//				if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
//					messageType = PTP;
			}
			else
			{
//				maxwell_parameter_broadcast.setboot = SHUTDOWN;
//				maxwell_parameter_broadcast.setcurrentlimit = (float)(0.033);
				if(moduleType == Maxwell)
				{
				for(int j=1; j<=MODULE_MAX_ADDRESS; j++)
				{
//					maxwell_parameter[j-1].setboot = SHUTDOWN;
					bootMaxwell[j-1] = SHUTDOWN;
					maxwell_parameter[j-1].setcurrentlimit = (float)(0.033);
				}
				}
				else
				{
					for(int j=1; j<=no_of_guns; j++)
					{
	//					maxwell_parameter[j-1].setboot = SHUTDOWN;
						maxwell_parameter_intragroup_broadcast[j-1].setboot = SHUTDOWN;
						maxwell_parameter_intragroup_broadcast[j-1].setcurrentlimit = (float)(0.033);
					}
				}
			}
		}
		else
		{
			showfaultfirsttime[0] = 1;
			if(!dcmetercommfailure && !plc_failure && !plc1_vehicle_error && (CheckGunWiseModuleWorking(1) || !rectifier_fault_detect_on) && txn_status != 13 && !overcurrent[0] && !undervoltage[0])
			{
				firsttimefault = true;
				handlefaultoperation_1 = 0;
				if(evsedcstatus.EVSEIsolationStatus == 0x02)
					evsedcstatus.EVSEIsolationStatus = 0x01;
//				if(evsedcstatus.EVSEStatusCode != 0x01)
//					evsedcstatus.EVSEStatusCode = 0x0C;
				if(evsedcstatus.EVSEStatusCode == 0x00)
					evsedcstatus.EVSEStatusCode = 0x0C;
//				if(pluggedIN && txn_status == 6)
//					gunstatus_display = 1;
//				else if(txn_status == 4)
//				{
//					gunstatus_display = 0;
////					if(1 == GPIO_PinRead(GPIO2, 27))
////						GPIO_PinWrite(GPIO2, 27, 0);
//				}
//				evsedcstatus.EVSEStatusCode = 0x01;
				showfaultfirsttime[2] = 1;
				showfaultfirsttime[3] = 1;
				showfaultfirsttime[4] = 1;
				if(showfaultfirsttime[1])
				{
					showfaultfirsttime[1] = 0;
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
					display("GUN1 NO FAULT\n\r", 15);
				}
				if(!datalogflag[22])
				{
					type_of_data = FAULT; connector = 0; start_stop = STOP; reason = NO_FAULT; TRID = 0; meterval = 0; cost = 0; soc = 0;
//				    if(SDCARD_enable_flag)
				    	DATA_LOG();
					datalogflag[0] = 0; datalogflag[1] = 0; /*datalogflag[2] = 0; datalogflag[3] = 0; */datalogflag[4] = 0;
					/*datalogflag[5] = 0; */datalogflag[6] = 0; datalogflag[7] = 0; datalogflag[8] = 0; datalogflag[9] = 0;
					/*datalogflag[10] = 0; */datalogflag[11] = 0; /*datalogflag[12] = 0; */datalogflag[13] = 0; datalogflag[14] = 0;
					/*datalogflag[15] = 0; */datalogflag[16] = 0; /*datalogflag[17] = 0; */datalogflag[18] = 0; datalogflag[19] = 0;
					datalogflag[20] = 0; /*datalogflag[21] = 0; */datalogflag[22] = 1; /*datalogflag[23] = 0;*/
				}
			}
			else
			{
				showfaultfirsttime[1] = 1;
//				rfid_gun_map[0] = 0x00;
				//Gun1 not ready for charging......
//				LPUART_WriteBlocking(debuggingLPUART, &dcmetercommfailure, 1);
//				LPUART_WriteBlocking(debuggingLPUART, "\n", 1);
//				LPUART_WriteBlocking(debuggingLPUART, &plc_failure, 1);
//				LPUART_WriteBlocking(debuggingLPUART, "\n", 1);
//				LPUART_WriteBlocking(debuggingLPUART, &plc1_vehicle_error, 1);
//				LPUART_WriteBlocking(debuggingLPUART, "\n", 1);
//				LPUART_WriteBlocking(debuggingLPUART, "Err4", 4);
//				LPUART_WriteBlocking(debuggingLPUART, "\n", 1);
				if(dcmetercommfailure)
				{
					if(!GPIO_PinRead(GPIO2, 19) && chargeinfo.StateMachineState > 6 && energy_calc_on_meterfault[0])
					{
						startenergycounterflag[0] = 0;
						energy_calc_on_meterfault[0] = 0;
						param[12] = param[12] + param[14] * (float)(energycounter[0] / (uint32_t)(3600 * 100000));
						finalEnergy = param[12];
					}
					if(showfaultfirsttime[2])
					{
						showfaultfirsttime[2] = 0;
//										SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
										display("GUN1 METER FAULT\n\r", 18);
						//				SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
					}
					if(session_end_reason[0] == 30)
						session_end_reason[0] = 7;
				}
				if(plc_failure)
				{
					if(showfaultfirsttime[3])
					{
						showfaultfirsttime[3] = 0;
//										SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
										display("GUN1 PLC FAULT\n\r", 16);
						//				SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
					}
					if(session_end_reason[0] == 30)
						session_end_reason[0] = 9;
				}
				if(plc1_vehicle_error)
				{
					if(showfaultfirsttime[4])
					{
						showfaultfirsttime[4] = 0;
//										SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
										display("GUN1 VEHICLE ERROR\n\r", 20);
						//				SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
					}
					if(session_end_reason[0] == 30)
						session_end_reason[0] = 26;
				}
				if(!CheckGunWiseModuleWorking(1) && rectifier_fault_detect_on)
				{
					if(session_end_reason[0] == 30)
						session_end_reason[0] = 10;
				}
				if(overcurrent[0])
				{
					if(session_end_reason[0] == 30)
						session_end_reason[0] = 22;
				}
				if(undervoltage[0])
				{
					if(session_end_reason[0] == 30)
						session_end_reason[0] = 20;
				}

				firsttimefault = false;
				if((((gunstatus != 0 && gunstatus < 3) || ((gun_command == 1 || gun_command == 2) && (txn_status == 0 || txn_status == 5 || txn_status == 6 || txn_status == 7) && !plug_n_play) || (plug_n_play && evsedcstatus.EVSEStatusCode == 1))/* && !auto_charge_flag*/)/*||(auto_charge_flag && gunstatus == 2)*/)
				{
					if(gunstatus == 1)
						gunstatus_display_finished_timeout = PLC_RESET_COUNTER;
					gunstatus = 3;
					counter_evdisconnect[0] = 0;
					evdisconnect_reset_flag[0] = 0;
				}
				if(no_of_modules_alive[0]>0)
					countactivemodule = no_of_modules_alive[0];
//				if(evsedcstatus.EVSEStatusCode != 0)
//					evsedcstatus.EVSEStatusCode = 0x05;
//				if(0 == GPIO_PinRead(GPIO2, 27))
//					GPIO_PinWrite(GPIO2, 27, 1);
				if(evsedcstatus.EVSEStatusCode == 0x01)
					evsedcstatus.EVSEStatusCode = 0x02;
//				else if(evsedcstatus.EVSEStatusCode == 0x0C)
//					evsedcstatus.EVSEStatusCode = 0x00;
			}

			if(!dc2metercommfailure && !plc2_failure && !plc2_vehicle_error && (CheckGunWiseModuleWorking(2) || !rectifier_fault_detect_on) && txn_status2 != 13 && !overcurrent[1] && !undervoltage[1])
			{
				firsttimefault2 = true;
				handlefaultoperation_2 = 0;
				if(evsedcstatus_1.EVSEIsolationStatus_1 == 0x02)
					evsedcstatus_1.EVSEIsolationStatus_1 = 0x01;
//				if(evsedcstatus_1.EVSEStatusCode_1 != 0x01)
//					evsedcstatus_1.EVSEStatusCode_1 = 0x0C;
				if(evsedcstatus_1.EVSEStatusCode_1 == 0x00)
					evsedcstatus_1.EVSEStatusCode_1 = 0x0C;
//				if(pluggedIN2 && txn_status2 == 6)
//					gunstatus2_display = 1;
//				else if(txn_status2 == 4)
//				{
//					gunstatus2_display = 0;
////					if(1 == GPIO_PinRead(GPIO2, 28))
////						GPIO_PinWrite(GPIO2, 28, 0);
//				}
//				evsedcstatus_1.EVSEStatusCode_1 = 0x01;
				showfaultfirsttime[5] = 1;
				showfaultfirsttime[6] = 1;
				showfaultfirsttime[7] = 1;

				if(showfaultfirsttime[8])
				{
					showfaultfirsttime[8] = 0;
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
					display("GUN2 NO FAULT\n\r", 15);
				}
				if(!datalogflag[23])
				{
					type_of_data = FAULT; connector = 0; start_stop = STOP; reason = NO_FAULT2; TRID = 0; meterval = 0; cost = 0; soc = 0;
//					if(SDCARD_enable_flag)
						DATA_LOG();
					/*datalogflag[0] = 0; datalogflag[1] = 0; */datalogflag[2] = 0; datalogflag[3] = 0; /*datalogflag[4] = 0;*/
					datalogflag[5] = 0; datalogflag[6] = 0; datalogflag[7] = 0; datalogflag[8] = 0; /*datalogflag[9] = 0;*/
					datalogflag[10] = 0; /*datalogflag[11] = 0; */datalogflag[12] = 0; datalogflag[13] = 0; /*datalogflag[14] = 0;*/
					datalogflag[15] = 0; /*datalogflag[16] = 0; */datalogflag[17] = 0; datalogflag[18] = 0; datalogflag[19] = 0;
					/*datalogflag[20] = 0; */datalogflag[21] = 0; /*datalogflag[22] = 0; */datalogflag[23] = 1;
				}
			}
			else
			{
				showfaultfirsttime[8] = 1;
				//Gun2 not ready for charging......
//				rfid_gun_map[1] = 0x00;
//				LPUART_WriteBlocking(debuggingLPUART, "Err5", 4);
//				LPUART_WriteBlocking(debuggingLPUART, "\n", 1);
				if(dc2metercommfailure)
				{
					if(!GPIO_PinRead(GPIO2, 21) && chargeinfo_1.StateMachineState_1 > 6 && energy_calc_on_meterfault[1])
					{
						startenergycounterflag[1] = 0;
						energy_calc_on_meterfault[1] = 0;
						param[15] = param[15] + param[16] * (float)(energycounter[1] / (uint32_t)(3600 * 100000));
						finalEnergy2 = param[15];
					}
					if(showfaultfirsttime[5])
					{
						showfaultfirsttime[5] = 0;
//										SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
										display("GUN2 METER FAULT\n\r", 18);
						//				SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
					}
					if(session_end_reason[1] == 30)
						session_end_reason[1] = 7;
				}
				if(plc2_failure)
				{
					if(showfaultfirsttime[6])
					{
						showfaultfirsttime[6] = 0;
//										SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
										display("GUN2 PLC FAULT\n\r", 16);
						//				SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
					}
					if(session_end_reason[1] == 30)
						session_end_reason[1] = 9;
				}
				if(plc2_vehicle_error)
				{
					if(showfaultfirsttime[7])
					{
						showfaultfirsttime[7] = 0;
//										SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
										display("GUN2 VEHICLE ERROR\n\r", 20);
						//				SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
					}
					if(session_end_reason[1] == 30)
						session_end_reason[1] = 26;
				}
				if(!CheckGunWiseModuleWorking(2) && rectifier_fault_detect_on)
				{
					if(session_end_reason[1] == 30)
						session_end_reason[1] = 10;
				}
				if(overcurrent[1])
				{
					if(session_end_reason[0] == 30)
						session_end_reason[0] = 22;
				}
				if(undervoltage[1])
				{
					if(session_end_reason[0] == 30)
						session_end_reason[0] = 20;
				}

				firsttimefault2 = false;
				if((((gunstatus2 != 0 && gunstatus2 < 3) || ((gun_command2 == 1 || gun_command2 == 2) && (txn_status2 == 0 || txn_status2 == 5 || txn_status2 == 6 || txn_status2 == 7) && !plug_n_play2) || (plug_n_play2 && evsedcstatus_1.EVSEStatusCode_1 == 1))/* && !auto_charge_flag*/)/*||(auto_charge_flag && gunstatus2 == 2)*/)
				{
					if(gunstatus2 == 1)
						gunstatus2_display_finished_timeout = PLC_RESET_COUNTER;
					gunstatus2 = 3;
					counter_evdisconnect[1] = 0;
					evdisconnect_reset_flag[1] = 0;
				}
				if(no_of_modules_alive[1]>0)
					countactivemodule2 = no_of_modules_alive[1];
//				if(evsedcstatus_1.EVSEStatusCode_1 != 0)
//					evsedcstatus_1.EVSEStatusCode_1 = 0x05;
//				if(0 == GPIO_PinRead(GPIO2, 28))
//					GPIO_PinWrite(GPIO2, 28, 1);
				if(evsedcstatus_1.EVSEStatusCode_1 == 0x01)
					evsedcstatus_1.EVSEStatusCode_1 = 0x02;
//				else if(evsedcstatus_1.EVSEStatusCode_1 == 0x0C)
//					evsedcstatus_1.EVSEStatusCode_1 = 0x00;
			}

//			if(((readalarmstatus[0] != 0x00400000 && PowerLimitfaultDisable(0, 1) && readalarmstatus[0] != 0x00000000) && (moduleFaultflag[0] == 1)) || PEMcommflag[0])
//			{
////				evsedcmaxlimit.EVSEMaxVoltage = 1000;
////				evsedcmaxlimit.EVSEMaxCurrent = 100;
////				evsedcmaxlimit.EVSEMaxPower = 30000;
////				evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
////				evsedcmaxlimit_1.EVSEMaxCurrent_1 = 100;
////				evsedcmaxlimit_1.EVSEMaxPower_1 = 30000;
//				evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//				evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//				evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//				modulechangeover++;
//				if(modulechangeover>5)
//				{
//					if(countactivemodule>1.05 && countactivemodule<=2)
//						countactivemodule-=0.05;
//					if(countactivemodule2>1.05 && countactivemodule2<=2)
//						countactivemodule2-=0.05;
////					if(countactivemodule==1.0)
////					{
////						evsedcmaxlimit.EVSEMaxVoltage = 1000;
////						evsedcmaxlimit.EVSEMaxCurrent = 100;
////						evsedcmaxlimit.EVSEMaxPower = 30000;
////					}
////					if(countactivemodule2==1.0)
////					{
////										evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
////										evsedcmaxlimit_1.EVSEMaxCurrent_1 = 100;
////										evsedcmaxlimit_1.EVSEMaxPower_1 = 30000;
////					}
////					countactivemodule2=1;
//					modulechangeover = 0;
//				}
////				setoutputcurrent[0] = (float)(0.033);
////				boot[0] = 0x00010000;
//				if(moduleType == Tonhe)
//				{
//					module_start_stop_broadcast.module_processing_message_flag = 0x000001;
//					module_start_stop_broadcast.module_start_stop = stop;
////					module_parameter_setting_broadcast.charging_current = (float)(0.033);
////					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
////					start_stop_over_undervoltage_Sett[0].module_start_stop = stop;
////					if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
////						messageType = PTP;
////						start_stop_over_undervoltage_Sett[0].charging_current = (float)(0.033);
//				}
//				else
//				{
////					maxwell_parameter_broadcast.setcurrentlimit = (float)(0.033);
////					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
////					maxwell_parameter[0].setboot = SHUTDOWN;
//					bootMaxwell[0] = SHUTDOWN;
////					maxwell_parameter[0].setcurrentlimit = (float)(0.033);
//				}
//				if(showfaultfirsttime[9])
//				{
//					showfaultfirsttime[9] = 0;
////					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//					display("MODULE1 FAULT\n\r", 15);
//				}
////				SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//			}
//			else
//			{
//				showfaultfirsttime[9] = 1;
//				if(readalarmstatus[0] == 0x00400000 && moduleFaultflag[0] == 0 && !PEMcommflag[0] && (readalarmstatus[1] == 0x00000000 || PowerLimitfaultDisable(1, 0)) && !PEMcommflag[1])
//				{
////					evsedcmaxlimit.EVSEMaxVoltage = 1000;
////					evsedcmaxlimit.EVSEMaxCurrent = 100;
////					evsedcmaxlimit.EVSEMaxPower = 30000;
////					evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
////					evsedcmaxlimit_1.EVSEMaxCurrent_1 = 100;
////					evsedcmaxlimit_1.EVSEMaxPower_1 = 30000;
//					evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//					evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//					evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//					evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//					evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//					evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//					modulechangeover++;
//					if(modulechangeover>5)
//					{
//						if(countactivemodule>1.05 && countactivemodule<=2)
//							countactivemodule-=0.05;
//						if(countactivemodule2>1.05 && countactivemodule2<=2)
//							countactivemodule2-=0.05;
//	//					if(countactivemodule==1.0)
//	//					{
//	//						evsedcmaxlimit.EVSEMaxVoltage = 1000;
//	//						evsedcmaxlimit.EVSEMaxCurrent = 100;
//	//						evsedcmaxlimit.EVSEMaxPower = 30000;
//	//					}
//	//					if(countactivemodule2==1.0)
//	//					{
//	//										evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
//	//										evsedcmaxlimit_1.EVSEMaxCurrent_1 = 100;
//	//										evsedcmaxlimit_1.EVSEMaxPower_1 = 30000;
//	//					}
//	//					countactivemodule2=1;
//						modulechangeover = 0;
//					}
//				}
//			}

//			if((readalarmstatus[1] == 0x00400000 || readalarmstatus[1] == 0x00000000) && !PEMcommflag[1] && (moduleFaultflag[1] == 0) && (readalarmstatus[0] == 0x00400000 || readalarmstatus[0] == 0x00000000) && !PEMcommflag[0] && (moduleFaultflag[0] == 0))
//			{
//				if(chargeinfo_1.StateMachineState_1 == 0x06 && chargeinfo.StateMachineState != 0x06)
//				{
////					if(param[8] > 25.0)
////					{
////					setoutputcurrent[1] = (float)(0.033);
//					countactivemodule=1;
//					countactivemodule2=2;
////					if(boot[0] == 0x00010000)
////						boot[0] = 0x00000000;
////					if(boot[1] == 0x00010000)
////						boot[1] = 0x00000000;
//					modulechangeover2++;
//					if(modulechangeover2>5)
//					{
////						countactivemodule=1;
////						countactivemodule2=2;
//						if((bootMaxwell[0] == SHUTDOWN && moduleType == Maxwell) || (start_stop_over_undervoltage_Sett[0].module_start_stop == stop && moduleType == Tonhe))
//						{
//							bootMaxwell[0] = BOOTON;
//							display("MODULE1BOOTONGUN2CHARGING\n\r", 27);
//							start_stop_over_undervoltage_Sett[0].module_start_stop = start;
//							messageType = PTP;
////							boot[0] = 0x00000000;
//						}
//						if((bootMaxwell[1] == SHUTDOWN && moduleType == Maxwell) || (start_stop_over_undervoltage_Sett[1].module_start_stop == stop && moduleType == Tonhe))
//						{
//							bootMaxwell[1] = BOOTON;
//							display("MODULE2BOOTONGUN2CHARGING\n\r", 27);
//							start_stop_over_undervoltage_Sett[1].module_start_stop = start;
//							messageType = PTP;
////							boot[1] = 0x00000000;
//						}
////						if(countactivemodule2>=1 && countactivemodule2<2)
////							countactivemodule2+=0.2;
//						modulechangeover2 = 0;
////						if(countactivemodule2==2.0)
////						{
////							evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
////							evsedcmaxlimit_1.EVSEMaxCurrent_1 = 200;
////							evsedcmaxlimit_1.EVSEMaxPower_1 = 60000;
////						}
//					}
////					}
//				}
//				if(chargeinfo.StateMachineState == 0x06 && chargeinfo_1.StateMachineState_1 != 0x06)
//				{
////					if(param[8] > 25.0)
////					{
//					countactivemodule=2;
//					countactivemodule2=1;
//					display("MODULE2BOOTONGUN1CHARGING2\n\r", 28);
////					if(boot[0] == 0x00010000)
////						boot[0] = 0x00000000;
////					if(boot[1] == 0x00010000)
////						boot[1] = 0x00000000;
//					modulechangeover2++;
//					if(modulechangeover2>5)
//					{
////						countactivemodule=2;
////						countactivemodule2=1;
//						if((bootMaxwell[0] == SHUTDOWN && moduleType == Maxwell) || (start_stop_over_undervoltage_Sett[0].module_start_stop == stop && moduleType == Tonhe))
//						{
//							bootMaxwell[0] = BOOTON;
//							display("MODULE1BOOTONGUN1CHARGING\n\r", 27);
//							start_stop_over_undervoltage_Sett[0].module_start_stop = start;
//							messageType = PTP;
////							boot[0] = 0x00000000;
//						}
//						if((bootMaxwell[1] == SHUTDOWN && moduleType == Maxwell) || (start_stop_over_undervoltage_Sett[1].module_start_stop == stop && moduleType == Tonhe))
//						{
//							bootMaxwell[1] = BOOTON;
//							display("MODULE2BOOTONGUN1CHARGING\n\r", 27);
//							start_stop_over_undervoltage_Sett[1].module_start_stop = start;
//							messageType = PTP;
////							boot[1] = 0x00000000;
//						}
////						if(countactivemodule>=1 && countactivemodule<2)
////							countactivemodule+=0.2;
//						modulechangeover2 = 0;
////						if(countactivemodule==2.0)
////						{
////							evsedcmaxlimit.EVSEMaxVoltage = 1000;
////							evsedcmaxlimit.EVSEMaxCurrent = 200;
////							evsedcmaxlimit.EVSEMaxPower = 60000;
////						}
//					}
////					}
//				}
////				modulechangeover = 0;
//			}

//			if(((readalarmstatus[1] != 0x00400000 && PowerLimitfaultDisable(1, 1) && readalarmstatus[1] != 0x00000000) && (moduleFaultflag[1] == 1)) || PEMcommflag[1])
//			{
////				evsedcmaxlimit.EVSEMaxVoltage = 1000;
////				evsedcmaxlimit.EVSEMaxCurrent = 100;
////				evsedcmaxlimit.EVSEMaxPower = 30000;
////				evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
////				evsedcmaxlimit_1.EVSEMaxCurrent_1 = 100;
////				evsedcmaxlimit_1.EVSEMaxPower_1 = 30000;
//				evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//				evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//				evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//				evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//				modulechangeover++;
//				if(modulechangeover>5)
//				{
////					countactivemodule=1;
////					countactivemodule2=1;
//					if(countactivemodule>1.05 && countactivemodule<=2)
//						countactivemodule-=0.05;
//					if(countactivemodule2>1.05 && countactivemodule2<=2)
//						countactivemodule2-=0.05;
//					modulechangeover = 0;
////					if(countactivemodule==1.0)
////					{
////						evsedcmaxlimit.EVSEMaxVoltage = 1000;
////						evsedcmaxlimit.EVSEMaxCurrent = 100;
////						evsedcmaxlimit.EVSEMaxPower = 30000;
////					}
////					if(countactivemodule2==1.0)
////					{
////										evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
////										evsedcmaxlimit_1.EVSEMaxCurrent_1 = 100;
////										evsedcmaxlimit_1.EVSEMaxPower_1 = 30000;
////					}
//				}
////				setoutputcurrent[1] = (float)(0.033);
////				boot[1] = 0x00010000;
//				if(moduleType == Tonhe)
//				{
//					module_start_stop_broadcast.module_processing_message_flag = 0x000002;
//					module_start_stop_broadcast.module_start_stop = stop;
////					module_parameter_setting_broadcast.charging_current = (float)(0.033);
////					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
////						start_stop_over_undervoltage_Sett[1].module_start_stop = stop;
////						if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
////							messageType = PTP;
////						start_stop_over_undervoltage_Sett[1].charging_current = (float)(0.033);
//				}
//				else
//				{
////					maxwell_parameter_broadcast.setcurrentlimit = (float)(0.033);
////					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
////						maxwell_parameter[1].setboot = SHUTDOWN;
//						bootMaxwell[1] = SHUTDOWN;
////						maxwell_parameter[1].setcurrentlimit = (float)(0.033);
//				}
//				if(showfaultfirsttime[10])
//				{
//					showfaultfirsttime[10] = 0;
////					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//					display("MODULE2 FAULT\n\r", 15);
//				}
//			}
//			else
//			{
//				showfaultfirsttime[10] = 1;
//				if(readalarmstatus[1] == 0x00400000 && moduleFaultflag[1] == 0 && !PEMcommflag[1] && (readalarmstatus[0] == 0x00000000 || PowerLimitfaultDisable(0, 0)) && !PEMcommflag[0])
//				{
////					evsedcmaxlimit.EVSEMaxVoltage = 1000;
////					evsedcmaxlimit.EVSEMaxCurrent = 100;
////					evsedcmaxlimit.EVSEMaxPower = 30000;
////					evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
////					evsedcmaxlimit_1.EVSEMaxCurrent_1 = 100;
////					evsedcmaxlimit_1.EVSEMaxPower_1 = 30000;
//					evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
//					evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//					evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//					evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
//					evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//					evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//					modulechangeover++;
//					if(modulechangeover>5)
//					{
//	//					countactivemodule=1;
//	//					countactivemodule2=1;
//						if(countactivemodule>1.05 && countactivemodule<=2)
//							countactivemodule-=0.05;
//						if(countactivemodule2>1.05 && countactivemodule2<=2)
//							countactivemodule2-=0.05;
//						modulechangeover = 0;
//	//					if(countactivemodule==1.0)
//	//					{
//	//						evsedcmaxlimit.EVSEMaxVoltage = 1000;
//	//						evsedcmaxlimit.EVSEMaxCurrent = 100;
//	//						evsedcmaxlimit.EVSEMaxPower = 30000;
//	//					}
//	//					if(countactivemodule2==1.0)
//	//					{
//	//										evsedcmaxlimit_1.EVSEMaxVoltage_1 = 1000;
//	//										evsedcmaxlimit_1.EVSEMaxCurrent_1 = 100;
//	//										evsedcmaxlimit_1.EVSEMaxPower_1 = 30000;
//	//					}
//					}
//				}
//			}

//			if(overcurrent[0] == 1)
//			{
//				if(moduleType == Tonhe)
//				{
//					module_start_stop_broadcast.module_processing_message_flag = 0x0;
//					for(uint8_t i=1; i<1+NO_OF_MODULES_PER_GUN*1; i++)
//						module_start_stop_broadcast.module_processing_message_flag |= 0x01<<(i-1);
//					module_start_stop_broadcast.module_start_stop = stop;
////					module_parameter_setting_broadcast.charging_current = (float)(0.033);
////					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
////						start_stop_over_undervoltage_Sett[0].module_start_stop = stop;
////						if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
////							messageType = PTP;
////						start_stop_over_undervoltage_Sett[0].charging_current = (float)(0.033);
//				}
//				else
//				{
////					maxwell_parameter_broadcast.setcurrentlimit = (float)(0.033);
////					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
////						maxwell_parameter[0].setboot = SHUTDOWN;
//						bootMaxwell[0] = SHUTDOWN;
////						maxwell_parameter[0].setcurrentlimit = (float)(0.033);
//				}
//				if((chargeinfo_1.StateMachineState_1 == 0x06 || chargeinfo_1.StateMachineState_1 == 0x05) && (chargeinfo.StateMachineState == 0x06 || chargeinfo.StateMachineState == 0x05) && (readalarmstatus[0] == 0x00000000 || PowerLimitfaultDisable(0, 0)))
//				{
//					if((gunstatus != 0 && gunstatus < 3 && !auto_charge_flag)||(auto_charge_flag && gunstatus == 2))
//						gunstatus = 3;
//					//Turn OFF C1 and C4 if already ON
//					if(1 == GPIO_PinRead(GPIO2, 19U))
//						GPIO_PinWrite(GPIO2, 19U, 0U);
//					countactivemodule = 1 * NO_OF_MODULES_PER_GUN;
//					overcurrentGUN1 = 1;
////					if(evsedcstatus.EVSEStatusCode != 0)
////						evsedcstatus.EVSEStatusCode = 0x05;
//					if(0 == GPIO_PinRead(GPIO2, 27))
//						GPIO_PinWrite(GPIO2, 27, 1);
//					if(evsedcstatus.EVSEStatusCode == 0x01)
//						evsedcstatus.EVSEStatusCode = 0x05;
////					else if(evsedcstatus.EVSEStatusCode == 0x0C)
////						evsedcstatus.EVSEStatusCode = 0x00;
//				}
//				else if((chargeinfo.StateMachineState == 0x06 || chargeinfo.StateMachineState == 0x05) && (readalarmstatus[0] == 0x00000000 || PowerLimitfaultDisable(0, 0)) && readalarmstatus[1] != 0x00000000 && PowerLimitfaultDisable(1, 1))
//				{
//					if((gunstatus != 0 && gunstatus < 3 && !auto_charge_flag)||(auto_charge_flag && gunstatus == 2))
//						gunstatus = 3;
//					//Turn OFF C1 and C4 if already ON
//					if(1 == GPIO_PinRead(GPIO2, 19U))
//						GPIO_PinWrite(GPIO2, 19U, 0U);
//					countactivemodule = 1 * NO_OF_MODULES_PER_GUN;
//					overcurrentGUN1 = 1;
////					if(evsedcstatus.EVSEStatusCode != 0)
////						evsedcstatus.EVSEStatusCode = 0x05;
//					if(0 == GPIO_PinRead(GPIO2, 27))
//						GPIO_PinWrite(GPIO2, 27, 1);
//					if(evsedcstatus.EVSEStatusCode == 0x01)
//						evsedcstatus.EVSEStatusCode = 0x05;
//				}
//				else if((chargeinfo_1.StateMachineState_1 == 0x06 || chargeinfo_1.StateMachineState_1 == 0x05) && (readalarmstatus[0] == 0x00000000 || PowerLimitfaultDisable(0, 0)) && readalarmstatus[1] != 0x00000000 && PowerLimitfaultDisable(1, 1))
//				{
//					if((gunstatus2 != 0 && gunstatus2 < 3 && !auto_charge_flag)||(auto_charge_flag && gunstatus2 == 2))
//						gunstatus2 = 3;
//					//Turn OFF C2 and C5 if already ON
//					if(1 == GPIO_PinRead(GPIO2, 21U))
//						GPIO_PinWrite(GPIO2, 21U, 0U);
//					//Turn OFF C3 and C4 if already ON
//					if(1 == GPIO_PinRead(GPIO2, 20U))
//						GPIO_PinWrite(GPIO2, 20U, 0U);
//					countactivemodule2 = 1 * NO_OF_MODULES_PER_GUN;
//					overcurrentGUN2 = 1;
////					if(evsedcstatus_1.EVSEStatusCode_1 != 0)
////						evsedcstatus_1.EVSEStatusCode_1 = 0x05;
//					if(0 == GPIO_PinRead(GPIO2, 28))
//						GPIO_PinWrite(GPIO2, 28, 1);
//					if(evsedcstatus_1.EVSEStatusCode_1 == 0x01)
//						evsedcstatus_1.EVSEStatusCode_1 = 0x05;
//				}
////				setoutputcurrent[0] = (float)(0.033);
////				boot[0] = 0x00010000;
//				overcurrentHMIdisplay[0] = 1;
//				if(showfaultfirsttime[11])
//				{
//					showfaultfirsttime[11] = 0;
////					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//					display("OVERCURRENT MODULE1\n\r", 21);
//				}
//			}
//			else
//			{
//				showfaultfirsttime[11] = 1;
//			}
//
//			if(overcurrent[1] == 1)
//			{
//				if(moduleType == Tonhe)
//				{
//					module_start_stop_broadcast.module_processing_message_flag = 0x0;
//					for(uint8_t i=1+NO_OF_MODULES_PER_GUN*1; i<1+NO_OF_MODULES_PER_GUN*2; i++)
//						module_start_stop_broadcast.module_processing_message_flag |= 0x01<<(i-1);
//					module_start_stop_broadcast.module_start_stop = stop;
////						module_parameter_setting_broadcast.charging_current = (float)(0.033);
////						for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
////						start_stop_over_undervoltage_Sett[1].module_start_stop = stop;
////						if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
////							messageType = PTP;
////							start_stop_over_undervoltage_Sett[1].charging_current = (float)(0.033);
//				}
//				else
//				{
////						maxwell_parameter_broadcast.setcurrentlimit = (float)(0.033);
////						for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
////							maxwell_parameter[1].setboot = SHUTDOWN;
//						bootMaxwell[1] = SHUTDOWN;
////							maxwell_parameter[1].setcurrentlimit = (float)(0.033);
//				}
//				if((chargeinfo_1.StateMachineState_1 == 0x06 || chargeinfo_1.StateMachineState_1 == 0x05) && (chargeinfo.StateMachineState == 0x06 || chargeinfo.StateMachineState == 0x05) && (readalarmstatus[1] == 0x00000000 || PowerLimitfaultDisable(1, 0)))
//				{
//					if((gunstatus2 != 0 && gunstatus2 < 3 && !auto_charge_flag)||(auto_charge_flag && gunstatus2 == 2))
//						gunstatus2 = 3;
//					//Turn OFF C2 and C5 if already ON
//					if(1 == GPIO_PinRead(GPIO2, 21U))
//						GPIO_PinWrite(GPIO2, 21U, 0U);
//					countactivemodule2 = 1 * NO_OF_MODULES_PER_GUN;
//					overcurrentGUN2 = 1;
////					if(evsedcstatus_1.EVSEStatusCode_1 != 0)
////						evsedcstatus_1.EVSEStatusCode_1 = 0x05;
//					if(0 == GPIO_PinRead(GPIO2, 28))
//						GPIO_PinWrite(GPIO2, 28, 1);
//					if(evsedcstatus_1.EVSEStatusCode_1 == 0x01)
//						evsedcstatus_1.EVSEStatusCode_1 = 0x05;
////					else if(evsedcstatus_1.EVSEStatusCode_1 == 0x0C)
////						evsedcstatus_1.EVSEStatusCode_1 = 0x00;
//				}
//				else if((chargeinfo.StateMachineState == 0x06 || chargeinfo.StateMachineState == 0x05) && (readalarmstatus[1] == 0x00000000 || PowerLimitfaultDisable(1, 0)) && readalarmstatus[0] != 0x00000000 && PowerLimitfaultDisable(0, 1))
//				{
//					if((gunstatus != 0 && gunstatus < 3 && !auto_charge_flag)||(auto_charge_flag && gunstatus == 2))
//						gunstatus = 3;
//					//Turn OFF C1 and C4 if already ON
//					if(1 == GPIO_PinRead(GPIO2, 19U))
//						GPIO_PinWrite(GPIO2, 19U, 0U);
//					//Turn OFF C3 and C6 if already ON
//					if(1 == GPIO_PinRead(GPIO2, 20U))
//						GPIO_PinWrite(GPIO2, 20U, 0U);
//					countactivemodule = 1 * NO_OF_MODULES_PER_GUN;
//					overcurrentGUN1 = 1;
////					if(evsedcstatus.EVSEStatusCode != 0)
////						evsedcstatus.EVSEStatusCode = 0x05;
//					if(0 == GPIO_PinRead(GPIO2, 27))
//						GPIO_PinWrite(GPIO2, 27, 1);
//					if(evsedcstatus.EVSEStatusCode == 0x01)
//						evsedcstatus.EVSEStatusCode = 0x05;
//				}
//				else if((chargeinfo_1.StateMachineState_1 == 0x06 || chargeinfo_1.StateMachineState_1 == 0x05) && (readalarmstatus[1] == 0x00000000 || PowerLimitfaultDisable(1, 0)) && readalarmstatus[0] != 0x00000000 && PowerLimitfaultDisable(0, 1))
//				{
//					if((gunstatus2 != 0 && gunstatus2 < 3 && !auto_charge_flag)||(auto_charge_flag && gunstatus2 == 2))
//						gunstatus2 = 3;
//					//Turn OFF C2 and C5 if already ON
//					if(1 == GPIO_PinRead(GPIO2, 21U))
//						GPIO_PinWrite(GPIO2, 21U, 0U);
//					countactivemodule2 = 1 * NO_OF_MODULES_PER_GUN;
//					overcurrentGUN2 = 1;
////					if(evsedcstatus_1.EVSEStatusCode_1 != 0)
////						evsedcstatus_1.EVSEStatusCode_1 = 0x05;
//					if(0 == GPIO_PinRead(GPIO2, 28))
//						GPIO_PinWrite(GPIO2, 28, 1);
//					if(evsedcstatus_1.EVSEStatusCode_1 == 0x01)
//						evsedcstatus_1.EVSEStatusCode_1 = 0x05;
//				}
////					setoutputcurrent[1] = (float)(0.033);
////					boot[1] = 0x00010000;
//					overcurrentHMIdisplay[1] = 1;
//					if(showfaultfirsttime[12])
//					{
//						showfaultfirsttime[12] = 0;
////						SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//						display("OVERCURRENT MODULE2\n\r", 21);
//					}
//			}
//			else
//			{
//				showfaultfirsttime[12] = 1;
//			}

			if(overtemp[0])
			{
				if(firsttimefault)
				{
					//Turn OFF C1 and C4 if already ON
					if(1 == GPIO_PinRead(GPIO2, 19U))
					{
						GPIO_PinWrite(GPIO2, 19U, 0U);
						display("\n\rF3",4);
					}
//					CommSelection = 0;
//					messageselectionflag = 1;
					firsttimefault = false;
	//				LPUART_WriteBlocking(LPUART1_PERIPHERAL, "\nIMD\n", 5);
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
					display("GUN1 TEMPERATURE FAULT\n\r", 24);
				}
//				rfid_gun_map[0] = 0x00;
//				LPUART_WriteBlocking(debuggingLPUART, "Err3", 4);
//				LPUART_WriteBlocking(debuggingLPUART, "\n", 1);

//				if(showfaultfirsttime[13])
//				{
//					showfaultfirsttime[13] = 0;
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//					display("GUN1 ISOLATION FAULT\n\r", 22);
//				}

				handlefaultoperation_1 = 1;
//				gunstatus_display = 10;
				gunstatus_display = 15;
				if(session_end_reason[0] == 30)
					session_end_reason[0] = 15;
				if((((gunstatus != 0 && gunstatus < 3) || ((gun_command == 1 || gun_command == 2) && (txn_status == 0 || txn_status == 5 || txn_status == 6 || txn_status == 7) && !plug_n_play) || (plug_n_play && evsedcstatus.EVSEStatusCode == 1))/* && !auto_charge_flag*/)/*||(auto_charge_flag && gunstatus == 2)*/)
				{
					if(gunstatus == 1)
						gunstatus_display_finished_timeout = PLC_RESET_COUNTER;
					gunstatus = 3;
					counter_evdisconnect[0] = 0;
					evdisconnect_reset_flag[0] = 0;
				}
				if(no_of_modules_alive[0]>0)
					countactivemodule = no_of_modules_alive[0];
//				if(evsedcstatus.EVSEStatusCode != 0)
//					evsedcstatus.EVSEStatusCode = 0x05;
//				if(0 == GPIO_PinRead(GPIO2, 27))
//					GPIO_PinWrite(GPIO2, 27, 1);
				if(evsedcstatus.EVSEStatusCode == 0x01)
					evsedcstatus.EVSEStatusCode = 0x02;
//				else if(evsedcstatus.EVSEStatusCode == 0x0C)
//					evsedcstatus.EVSEStatusCode = 0x00;
//				if((chargeinfo_1.StateMachineState_1 == 0x06 || chargeinfo_1.StateMachineState_1 == 0x05) && (chargeinfo.StateMachineState == 0x06 || chargeinfo.StateMachineState == 0x05))
//				{
////					setoutputcurrent[0] = (float)(0.033);
////					boot[0] = 0x00010000;
//					if(moduleType == Tonhe)
//					{
////						module_parameter_setting_broadcast.charging_current = (float)(0.033);
////						for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//							start_stop_over_undervoltage_Sett[0].module_start_stop = stop;
//							messageType = PTP;
////							start_stop_over_undervoltage_Sett[0].charging_current = (float)(0.033);
//					}
//					else
//					{
////						maxwell_parameter_broadcast.setcurrentlimit = (float)(0.033);
////						for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
////							maxwell_parameter[0].setboot = SHUTDOWN;
//							bootMaxwell[0] = SHUTDOWN;
////							maxwell_parameter[0].setcurrentlimit = (float)(0.033);
//					}
//				}
//				else if((chargeinfo_1.StateMachineState_1 != 0x06 && chargeinfo_1.StateMachineState_1 != 0x05) && (chargeinfo.StateMachineState == 0x06 || chargeinfo.StateMachineState == 0x05))
//				{
//					if(1 == GPIO_PinRead(GPIO2, 20U))
//						GPIO_PinWrite(GPIO2, 20U, 0U);
////					setoutputcurrent[0] = (float)(0.033);
////					boot[0] = 0x00010000;
////					setoutputcurrent[1] = (float)(0.033);
////					boot[1] = 0x00010000;
//					if(moduleType == Tonhe)
//					{
////						module_start_stop_broadcast.module_start_stop = stop;
////						module_parameter_setting_broadcast.charging_current = (float)(0.033);
//						for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//						{
//							start_stop_over_undervoltage_Sett[j-1].module_start_stop = stop;
//							start_stop_over_undervoltage_Sett[j-1].charging_current = (float)(0.033);
//						}
//						messageType = PTP;
//					}
//					else
//					{
////						maxwell_parameter_broadcast.setboot = SHUTDOWN;
////						maxwell_parameter_broadcast.setcurrentlimit = (float)(0.033);
//						for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//						{
//							maxwell_parameter[j-1].setcurrentlimit = (float)(0.033);
////							maxwell_parameter[j-1].setboot = SHUTDOWN;
//							bootMaxwell[j-1] = SHUTDOWN;
//						}
//					}
//				}
			}

			if(overtemp[1])
			{
				if(firsttimefault2)
				{
					//Turn OFF C2 and C5 if already ON
					if(1 == GPIO_PinRead(GPIO2, 21U))
						GPIO_PinWrite(GPIO2, 21U, 0U);
//					CommSelection = 0;
//					messageselectionflag = 1;
					firsttimefault2 = false;
	//				LPUART_WriteBlocking(LPUART1_PERIPHERAL, "\nIMD\n", 5);
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
					display("GUN2 TEMPERATURE FAULT\n\r", 24);
				}
//				rfid_gun_map[1] = 0x00;
//				LPUART_WriteBlocking(debuggingLPUART, "Err2", 4);
//				LPUART_WriteBlocking(debuggingLPUART, "\n", 1);

//				if(showfaultfirsttime[14])
//				{
//					showfaultfirsttime[14] = 0;
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//					display("GUN2 ISOLATION FAULT\n\r", 22);
//				}

				handlefaultoperation_2 = 1;
//				gunstatus2_display = 10;
				gunstatus2_display = 15;
				if(session_end_reason[1] == 30)
					session_end_reason[1] = 15;
				if((((gunstatus2 != 0 && gunstatus2 < 3) || ((gun_command2 == 1 || gun_command2 == 2) && (txn_status2 == 0 || txn_status2 == 5 || txn_status2 == 6 || txn_status2 == 7) && !plug_n_play2) || (plug_n_play2 && evsedcstatus_1.EVSEStatusCode_1 == 1))/* && !auto_charge_flag*/)/*||(auto_charge_flag && gunstatus2 == 2)*/)
				{
					if(gunstatus2 == 1)
						gunstatus2_display_finished_timeout = PLC_RESET_COUNTER;
					gunstatus2 = 3;
					counter_evdisconnect[1] = 0;
					evdisconnect_reset_flag[1] = 0;
				}
				if(no_of_modules_alive[1]>0)
					countactivemodule2 = no_of_modules_alive[1];
//				if(evsedcstatus_1.EVSEStatusCode_1 != 0)
//					evsedcstatus_1.EVSEStatusCode_1 = 0x05;
//				if(0 == GPIO_PinRead(GPIO2, 28))
//					GPIO_PinWrite(GPIO2, 28, 1);
				if(evsedcstatus_1.EVSEStatusCode_1 == 0x01)
					evsedcstatus_1.EVSEStatusCode_1 = 0x02;
//				else if(evsedcstatus_1.EVSEStatusCode_1 == 0x0C)
//					evsedcstatus_1.EVSEStatusCode_1 = 0x00;
//				if((chargeinfo_1.StateMachineState_1 == 0x06 || chargeinfo_1.StateMachineState_1 == 0x05) && (chargeinfo.StateMachineState == 0x06 || chargeinfo.StateMachineState == 0x05))
//				{
////					setoutputcurrent[1] = (float)(0.033);
////					boot[1] = 0x00010000;
//					if(moduleType == Tonhe)
//					{
////						module_parameter_setting_broadcast.charging_current = (float)(0.033);
////						for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//							start_stop_over_undervoltage_Sett[1].module_start_stop = stop;
//							messageType = PTP;
////							start_stop_over_undervoltage_Sett[1].charging_current = (float)(0.033);
//					}
//					else
//					{
////						maxwell_parameter_broadcast.setcurrentlimit = (float)(0.033);
////						for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
////							maxwell_parameter[1].setboot = SHUTDOWN;
//							bootMaxwell[1] = SHUTDOWN;
////							maxwell_parameter[1].setcurrentlimit = (float)(0.033);
//					}
//				}
//				else if((chargeinfo.StateMachineState != 0x06 && chargeinfo.StateMachineState != 0x05) && (chargeinfo_1.StateMachineState_1 == 0x06 || chargeinfo_1.StateMachineState_1 == 0x05))
//				{
//					if(1 == GPIO_PinRead(GPIO2, 20U))
//						GPIO_PinWrite(GPIO2, 20U, 0U);
////					setoutputcurrent[0] = (float)(0.033);
////					boot[0] = 0x00010000;
////					setoutputcurrent[1] = (float)(0.033);
////					boot[1] = 0x00010000;
//					if(moduleType == Tonhe)
//					{
////						module_start_stop_broadcast.module_start_stop = stop;
////						module_parameter_setting_broadcast.charging_current = (float)(0.033);
//						for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//						{
//							start_stop_over_undervoltage_Sett[j-1].module_start_stop = stop;
//							start_stop_over_undervoltage_Sett[j-1].charging_current = (float)(0.033);
//						}
//						messageType = PTP;
//					}
//					else
//					{
////						maxwell_parameter_broadcast.setboot = SHUTDOWN;
////						maxwell_parameter_broadcast.setcurrentlimit = (float)(0.033);
//						for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//						{
////							maxwell_parameter[j-1].setboot = SHUTDOWN;
//							bootMaxwell[j-1] = SHUTDOWN;
//							maxwell_parameter[j-1].setcurrentlimit = (float)(0.033);
//						}
//					}
//				}
			}

			if(chargeinfo.StateMachineState == 6 && (chargeinfo_1.StateMachineState_1 <= 1/* || evsedcstatus_1.EVSEStatusCode_1 != 1 */|| chargeinfo_1.StateMachineState_1 >= 7/* || txn_status2 == 8 || gunstatus2_display == 26 || gunstatus2_display == 6*/))
			{
//				if(param[14] > demandpowerThreshold)
				if((demandpowerThreshold < evdcchargetargets.EVTargetVoltage * evdcchargetargets.EVTargetCurrent))
				{
					if(delay12flag)
						delay12flag = false;
					if(delay35Completed)
						delay35Completed = false;
//					if(delay20flag)
//						delay20flag = false;
//					if(delay43Completed)
//						delay43Completed = false;
					if(!delay36Completed)
					{
						Delay13(demandwaittime, &delay36Completed);
					}
					else
					{
						delay36Completed = false;
						demandAbove25[0] = 1;
					}
				}
				else if((demandpowerThreshold >= evdcchargetargets.EVTargetVoltage * evdcchargetargets.EVTargetCurrent) && (0.00 < evdcchargetargets.EVTargetVoltage * evdcchargetargets.EVTargetCurrent))
				{
					if(delay13flag)
						delay13flag = false;
					if(delay36Completed)
						delay36Completed = false;
//					if(delay20flag)
//						delay20flag = false;
//					if(delay43Completed)
//						delay43Completed = false;
					if(!delay35Completed)
					{
						Delay12(demandwaittime, &delay35Completed);
					}
					else
					{
						delay35Completed = false;
						demandAbove25[0] = 0;
					}
				}
//				else if(0.00 == evsedcstatus.EVSEPresentVoltage * evsedcstatus.EVSEPresentCurrent)
//				{
//					if(delay13flag)
//						delay13flag = false;
//					if(delay36Completed)
//						delay36Completed = false;
//					if(delay12flag)
//						delay12flag = false;
//					if(delay35Completed)
//						delay35Completed = false;
//					if(!delay43Completed)
//					{
//						Delay20(demandwaittime, &delay43Completed);
//					}
//					else
//					{
//						delay43Completed = false;
//						demandAbove25[0] = 0;
//						if(evsedcstatus.EVSEStatusCode == 0x01)
//						{
//							display("\n\rstop: reason: power 0\n\r", 25);
//							evsedcstatus.EVSEStatusCode = 0x02;
//						}
//					}
//				}
			}
			else if(chargeinfo_1.StateMachineState_1 == 6 && (chargeinfo.StateMachineState <= 1/* || evsedcstatus.EVSEStatusCode != 1 */|| chargeinfo.StateMachineState >= 7/* || txn_status == 8 || gunstatus_display == 26 || gunstatus_display == 6*/))
			{
//				if(param[16] > demandpowerThreshold)
				if(demandpowerThreshold < evdcchargetargets_1.EVTargetVoltage_1 * evdcchargetargets_1.EVTargetCurrent_1)
				{
					if(delay12flag)
						delay12flag = false;
					if(delay35Completed)
						delay35Completed = false;
//					if(delay20flag)
//						delay20flag = false;
//					if(delay43Completed)
//						delay43Completed = false;
					if(!delay36Completed)
					{
						Delay13(demandwaittime, &delay36Completed);
					}
					else
					{
						delay36Completed = false;
						demandAbove25[1] = 1;
					}
				}
				else if((demandpowerThreshold >= evdcchargetargets_1.EVTargetVoltage_1 * evdcchargetargets_1.EVTargetCurrent_1) && (0.00 < evdcchargetargets_1.EVTargetVoltage_1 * evdcchargetargets_1.EVTargetCurrent_1))
				{
					if(delay13flag)
						delay13flag = false;
					if(delay36Completed)
						delay36Completed = false;
//					if(delay20flag)
//						delay20flag = false;
//					if(delay43Completed)
//						delay43Completed = false;
					if(!delay35Completed)
					{
						Delay12(demandwaittime, &delay35Completed);
					}
					else
					{
						delay35Completed = false;
						demandAbove25[1] = 0;
					}
				}
//				else if(0.00 == evsedcstatus_1.EVSEPresentVoltage_1 * evsedcstatus_1.EVSEPresentCurrent_1)
//				{
//					if(delay13flag)
//						delay13flag = false;
//					if(delay36Completed)
//						delay36Completed = false;
//					if(delay12flag)
//						delay12flag = false;
//					if(delay35Completed)
//						delay35Completed = false;
//					if(!delay43Completed)
//					{
//						Delay20(demandwaittime, &delay43Completed);
//					}
//					else
//					{
//						delay43Completed = false;
//						demandAbove25[1] = 0;
//						if(evsedcstatus_1.EVSEStatusCode_1 == 0x01)
//							evsedcstatus_1.EVSEStatusCode_1 = 0x02;
//					}
//				}
			}
			else
			{
				if(delay13flag)
					delay13flag = false;
				if(delay36Completed)
					delay36Completed = false;
				if(delay12flag)
					delay12flag = false;
				if(delay35Completed)
					delay35Completed = false;
//				if(delay20flag)
//					delay20flag = false;
//				if(delay43Completed)
//					delay43Completed = false;
				demandAbove25[0] = 0;
				demandAbove25[1] = 0;
//				if((0.00 == evsedcstatus_1.EVSEPresentVoltage_1 * evsedcstatus_1.EVSEPresentCurrent_1) && chargeinfo_1.StateMachineState_1 == 6)
//				{
//					if(evsedcstatus_1.EVSEStatusCode_1 == 0x01)
//						evsedcstatus_1.EVSEStatusCode_1 = 0x02;
//				}
//				if((0.00 == evsedcstatus.EVSEPresentVoltage * evsedcstatus.EVSEPresentCurrent) && chargeinfo.StateMachineState == 6)
//				{
//					if(evsedcstatus.EVSEStatusCode == 0x01)
//					{
//						display("\n\rstop: reason2: power 0\n\r", 26);
//						evsedcstatus.EVSEStatusCode = 0x02;
//					}
//				}
			}

//			if(pluggedIN && txn_status == 6 && chargeinfo.StateMachineState == 1)
//			{
//				if(!delay43Completed)
//				{
//					Delay20(connected_timeout, &delay43Completed);
//				}
//				else
//				{
//					delay43Completed = false;
//					gunstatus_display_finished_timeout = 10;
//				}
//			}
//			else
//			{
//				delay43Completed = false;
//				if(delay20flag)
//					delay20flag = false;
//			}
//			if(pluggedIN2 && txn_status2 == 6 && chargeinfo_1.StateMachineState_1 == 1)
//			{
//				if(!delay44Completed)
//				{
//					Delay21(connected_timeout, &delay44Completed);
//				}
//				else
//				{
//					delay44Completed = false;
//					gunstatus2_display_finished_timeout = 10;
//				}
//			}
//			else
//			{
//				delay44Completed = false;
//				if(delay21flag)
//					delay21flag = false;
//			}

			IMDCheck();

		}
}

void IMDCheck()
{
	if(!RS485_bases_IMD_enabled)
	{
	if(GPIO_PinRead(GPIO2, 3U) || isolation1_status[0])	//Isolationcheck-GUN1
	{
		if(firsttimefault)
		{
			//Turn OFF C1 and C4 if already ON
			if(1 == GPIO_PinRead(GPIO2, 19U))
			{
				GPIO_PinWrite(GPIO2, 19U, 0U);
				display("\n\rF4",4);
			}
//					CommSelection = 0;
//					messageselectionflag = 1;
			firsttimefault = false;
//				LPUART_WriteBlocking(LPUART1_PERIPHERAL, "\nIMD\n", 5);
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
			display("GUN1 ISOLATION FAULT\n\r", 22);
		}
//		rfid_gun_map[0] = 0x00;
//				LPUART_WriteBlocking(debuggingLPUART, "Err3", 4);
//				LPUART_WriteBlocking(debuggingLPUART, "\n", 1);

//				if(showfaultfirsttime[13])
//				{
//					showfaultfirsttime[13] = 0;
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//					display("GUN1 ISOLATION FAULT\n\r", 22);
//				}

		handlefaultoperation_1 = 1;
//				gunstatus_display = 10;
		gunstatus_display = 14;
		if(session_end_reason[0] == 30)
			session_end_reason[0] = 14;
		if((((gunstatus != 0 && gunstatus < 3) || ((gun_command == 1 || gun_command == 2) && (txn_status == 0 || txn_status == 5 || txn_status == 6 || txn_status == 7) && !plug_n_play) || (plug_n_play && evsedcstatus.EVSEStatusCode == 1))/* && !auto_charge_flag*/)/*||(auto_charge_flag && gunstatus == 2)*/)
		{
			if(gunstatus == 1)
				gunstatus_display_finished_timeout = PLC_RESET_COUNTER;
			gunstatus = 3;
			counter_evdisconnect[0] = 0;
			evdisconnect_reset_flag[0] = 0;
		}
		if(no_of_modules_alive[0]>0)
			countactivemodule = no_of_modules_alive[0];
		evsedcstatus.EVSEIsolationStatus = 0x02;
//		if(evsedcstatus.EVSEStatusCode != 0)
//			evsedcstatus.EVSEStatusCode = 0x05;
//		if(0 == GPIO_PinRead(GPIO2, 27))
//			GPIO_PinWrite(GPIO2, 27, 1);
				if(evsedcstatus.EVSEStatusCode == 0x01)
					evsedcstatus.EVSEStatusCode = 0x02;
//				else if(evsedcstatus.EVSEStatusCode == 0x0C)
//					evsedcstatus.EVSEStatusCode = 0x00;
		if((chargeinfo_1.StateMachineState_1 == 0x06 || chargeinfo_1.StateMachineState_1 == 0x05) && (chargeinfo.StateMachineState == 0x06 || chargeinfo.StateMachineState == 0x05))
		{
//					setoutputcurrent[0] = (float)(0.033);
//					boot[0] = 0x00010000;
			if(moduleType == Tonhe)
			{
				module_start_stop_broadcast.module_processing_message_flag = 0x0;
				for(uint8_t i=1; i<1+NO_OF_MODULES_PER_GUN*1; i++)
					module_start_stop_broadcast.module_processing_message_flag |= 0x01<<(i-1);
				module_start_stop_broadcast.module_start_stop = stop;
//						module_parameter_setting_broadcast.charging_current = (float)(0.033);
//						for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//					start_stop_over_undervoltage_Sett[0].module_start_stop = stop;
//					if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
//						messageType = PTP;
//					start_stop_over_undervoltage_Sett[0].charging_current = (float)(0.033);
			}
			else
			{
//						maxwell_parameter_broadcast.setcurrentlimit = (float)(0.033);
//						for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//							maxwell_parameter[0].setboot = SHUTDOWN;
				if(moduleType == Maxwell)
					bootMaxwell[0] = SHUTDOWN;
				else
					maxwell_parameter_intragroup_broadcast[0].setboot = SHUTDOWN;
//							maxwell_parameter[0].setcurrentlimit = (float)(0.033);
			}
		}
		else if((chargeinfo_1.StateMachineState_1 != 0x06 && chargeinfo_1.StateMachineState_1 != 0x05) && (chargeinfo.StateMachineState == 0x06 || chargeinfo.StateMachineState == 0x05))
		{
			if(1 == GPIO_PinRead(GPIO2, 20U))
			{
				GPIO_PinWrite(GPIO2, 20U, 0U);
				display("\n\rF5",4);
			}
//					setoutputcurrent[0] = (float)(0.033);
//					boot[0] = 0x00010000;
//					setoutputcurrent[1] = (float)(0.033);
//					boot[1] = 0x00010000;
			if(moduleType == Tonhe)
			{
				module_parameter_setting_broadcast.module_processing_message_flag = 0x0;
				module_start_stop_broadcast.module_processing_message_flag = 0x0;
				for(uint8_t i=1; i<MODULE_MAX_ADDRESS+1; i++)
				{
					module_parameter_setting_broadcast.module_processing_message_flag |= 0x01<<(i-1);
					module_start_stop_broadcast.module_processing_message_flag |= 0x01<<(i-1);
				}
				module_parameter_setting_broadcast.charging_current = (float)(0.033);
				module_start_stop_broadcast.module_start_stop = stop;
//						module_start_stop_broadcast.module_start_stop = stop;
//						module_parameter_setting_broadcast.charging_current = (float)(0.033);
//				for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//				{
//					start_stop_over_undervoltage_Sett[j-1].module_start_stop = stop;
//					start_stop_over_undervoltage_Sett[j-1].charging_current = (float)(0.033);
//				}
//				if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
//					messageType = PTP;
			}
			else
			{
//						maxwell_parameter_broadcast.setboot = SHUTDOWN;
//						maxwell_parameter_broadcast.setcurrentlimit = (float)(0.033);
				if(moduleType == Maxwell)
				{
				for(int j=1; j<=MODULE_MAX_ADDRESS; j++)
				{
//							maxwell_parameter[j-1].setboot = SHUTDOWN;
					bootMaxwell[j-1] = SHUTDOWN;
					maxwell_parameter[j-1].setcurrentlimit = (float)(0.033);
				}
				}
				else
				{
					for(int j=1; j<=no_of_guns; j++)
					{
	//					maxwell_parameter[j-1].setboot = SHUTDOWN;
						maxwell_parameter_intragroup_broadcast[j-1].setboot = SHUTDOWN;
						maxwell_parameter_intragroup_broadcast[j-1].setcurrentlimit = (float)(0.033);
					}
				}
			}
		}
	}

	if(GPIO_PinRead(GPIO2, 4U) || isolation2_status[0])	//Isolationcheck-GUN2
	{
		if(firsttimefault2)
		{
			//Turn OFF C2 and C5 if already ON
			if(1 == GPIO_PinRead(GPIO2, 21U))
				GPIO_PinWrite(GPIO2, 21U, 0U);
//					CommSelection = 0;
//					messageselectionflag = 1;
			firsttimefault2 = false;
//				LPUART_WriteBlocking(LPUART1_PERIPHERAL, "\nIMD\n", 5);
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
			display("GUN2 ISOLATION FAULT\n\r", 22);
		}
//		rfid_gun_map[1] = 0x00;
//				LPUART_WriteBlocking(debuggingLPUART, "Err2", 4);
//				LPUART_WriteBlocking(debuggingLPUART, "\n", 1);

//				if(showfaultfirsttime[14])
//				{
//					showfaultfirsttime[14] = 0;
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//					display("GUN2 ISOLATION FAULT\n\r", 22);
//				}

		handlefaultoperation_2 = 1;
//				gunstatus2_display = 10;
		gunstatus2_display = 14;
		if(session_end_reason[1] == 30)
			session_end_reason[1] = 14;
		if((((gunstatus2 != 0 && gunstatus2 < 3) || ((gun_command2 == 1 || gun_command2 == 2) && (txn_status2 == 0 || txn_status2 == 5 || txn_status2 == 6 || txn_status2 == 7) && !plug_n_play2) || (plug_n_play2 && evsedcstatus_1.EVSEStatusCode_1 == 1))/* && !auto_charge_flag*/)/*||(auto_charge_flag && gunstatus2 == 2)*/)
		{
			if(gunstatus2 == 1)
				gunstatus2_display_finished_timeout = PLC_RESET_COUNTER;
			gunstatus2 = 3;
			counter_evdisconnect[1] = 0;
			evdisconnect_reset_flag[1] = 0;
		}
		if(no_of_modules_alive[1]>0)
			countactivemodule2 = no_of_modules_alive[1];
		evsedcstatus_1.EVSEIsolationStatus_1 = 0x02;
//		if(evsedcstatus_1.EVSEStatusCode_1 != 0)
//			evsedcstatus_1.EVSEStatusCode_1 = 0x05;
//		if(0 == GPIO_PinRead(GPIO2, 28))
//			GPIO_PinWrite(GPIO2, 28, 1);
				if(evsedcstatus_1.EVSEStatusCode_1 == 0x01)
					evsedcstatus_1.EVSEStatusCode_1 = 0x02;
//				else if(evsedcstatus_1.EVSEStatusCode_1 == 0x0C)
//					evsedcstatus_1.EVSEStatusCode_1 = 0x00;
		if((chargeinfo_1.StateMachineState_1 == 0x06 || chargeinfo_1.StateMachineState_1 == 0x05) && (chargeinfo.StateMachineState == 0x06 || chargeinfo.StateMachineState == 0x05))
		{
//					setoutputcurrent[1] = (float)(0.033);
//					boot[1] = 0x00010000;
			if(moduleType == Tonhe)
			{
				module_start_stop_broadcast.module_processing_message_flag = 0x0;
				for(uint8_t i=1+NO_OF_MODULES_PER_GUN*1; i<1+NO_OF_MODULES_PER_GUN*2; i++)
					module_start_stop_broadcast.module_processing_message_flag |= 0x01<<(i-1);
				module_start_stop_broadcast.module_start_stop = stop;
//						module_parameter_setting_broadcast.charging_current = (float)(0.033);
//						for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//					start_stop_over_undervoltage_Sett[1].module_start_stop = stop;
//					if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
//						messageType = PTP;
//					start_stop_over_undervoltage_Sett[1].charging_current = (float)(0.033);
			}
			else
			{
//						maxwell_parameter_broadcast.setcurrentlimit = (float)(0.033);
//						for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//							maxwell_parameter[1].setboot = SHUTDOWN;
				if(moduleType == Maxwell)
					bootMaxwell[1] = SHUTDOWN;
				else
					maxwell_parameter_intragroup_broadcast[1].setboot = SHUTDOWN;
//							maxwell_parameter[1].setcurrentlimit = (float)(0.033);
			}
		}
		else if((chargeinfo.StateMachineState != 0x06 && chargeinfo.StateMachineState != 0x05) && (chargeinfo_1.StateMachineState_1 == 0x06 || chargeinfo_1.StateMachineState_1 == 0x05))
		{
			if(1 == GPIO_PinRead(GPIO2, 20U))
			{
				GPIO_PinWrite(GPIO2, 20U, 0U);
				display("\n\rF6",4);
			}
//					setoutputcurrent[0] = (float)(0.033);
//					boot[0] = 0x00010000;
//					setoutputcurrent[1] = (float)(0.033);
//					boot[1] = 0x00010000;
			if(moduleType == Tonhe)
			{
				module_parameter_setting_broadcast.module_processing_message_flag = 0x0;
				module_start_stop_broadcast.module_processing_message_flag = 0x0;
				for(uint8_t i=1; i<MODULE_MAX_ADDRESS+1; i++)
				{
					module_parameter_setting_broadcast.module_processing_message_flag |= 0x01<<(i-1);
					module_start_stop_broadcast.module_processing_message_flag |= 0x01<<(i-1);
				}
				module_parameter_setting_broadcast.charging_current = (float)(0.033);
				module_start_stop_broadcast.module_start_stop = stop;
//						module_start_stop_broadcast.module_start_stop = stop;
//						module_parameter_setting_broadcast.charging_current = (float)(0.033);
//				for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//				{
//					start_stop_over_undervoltage_Sett[j-1].module_start_stop = stop;
//					start_stop_over_undervoltage_Sett[j-1].charging_current = (float)(0.033);
//				}
//				if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
//					messageType = PTP;
			}
			else
			{
//						maxwell_parameter_broadcast.setboot = SHUTDOWN;
//						maxwell_parameter_broadcast.setcurrentlimit = (float)(0.033);
				if(moduleType == Maxwell)
				{
				for(int j=1; j<=MODULE_MAX_ADDRESS; j++)
				{
//							maxwell_parameter[j-1].setboot = SHUTDOWN;
					bootMaxwell[j-1] = SHUTDOWN;
					maxwell_parameter[j-1].setcurrentlimit = (float)(0.033);
				}
				}
				else
				{
					for(int j=1; j<=no_of_guns; j++)
					{
	//					maxwell_parameter[j-1].setboot = SHUTDOWN;
						maxwell_parameter_intragroup_broadcast[j-1].setboot = SHUTDOWN;
						maxwell_parameter_intragroup_broadcast[j-1].setcurrentlimit = (float)(0.033);
					}
				}
			}
		}
	}
	}
	else
	{
	if(no_of_guns >= SINGLE_GUN)
	{
		if(positive_insulation_resistance[0] <= threshold_resistance[0] || negetive_insulation_resistance[0] <= threshold_resistance[0])
		{
			if(firsttimefault)
			{
				//Turn OFF C1 and C4 if already ON
				if(1 == GPIO_PinRead(GPIO2, 19U))
				{
					GPIO_PinWrite(GPIO2, 19U, 0U);
					display("\n\rF7",4);
				}
//					CommSelection = 0;
//					messageselectionflag = 1;
				firsttimefault = false;
//				LPUART_WriteBlocking(LPUART1_PERIPHERAL, "\nIMD\n", 5);
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
				display("GUN1 ISOLATION FAULT\n\r", 22);
			}
//			rfid_gun_map[0] = 0x00;
//				LPUART_WriteBlocking(debuggingLPUART, "Err3", 4);
//				LPUART_WriteBlocking(debuggingLPUART, "\n", 1);

//				if(showfaultfirsttime[13])
//				{
//					showfaultfirsttime[13] = 0;
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//					display("GUN1 ISOLATION FAULT\n\r", 22);
//				}

			handlefaultoperation_1 = 1;
//				gunstatus_display = 10;
			gunstatus_display = 14;
			if(session_end_reason[0] == 30)
				session_end_reason[0] = 14;
			if((((gunstatus != 0 && gunstatus < 3) || ((gun_command == 1 || gun_command == 2) && (txn_status == 0 || txn_status == 5 || txn_status == 6 || txn_status == 7) && !plug_n_play) || (plug_n_play && evsedcstatus.EVSEStatusCode == 1))/* && !auto_charge_flag*/)/*||(auto_charge_flag && gunstatus == 2)*/)
			{
				if(gunstatus == 1)
					gunstatus_display_finished_timeout = PLC_RESET_COUNTER;
				gunstatus = 3;
				counter_evdisconnect[0] = 0;
				evdisconnect_reset_flag[0] = 0;
			}
			if(no_of_modules_alive[0]>0)
				countactivemodule = no_of_modules_alive[0];
			evsedcstatus.EVSEIsolationStatus = 0x02;
//			if(evsedcstatus.EVSEStatusCode != 0)
//				evsedcstatus.EVSEStatusCode = 0x05;
//			if(0 == GPIO_PinRead(GPIO2, 27))
//				GPIO_PinWrite(GPIO2, 27, 1);
				if(evsedcstatus.EVSEStatusCode == 0x01)
					evsedcstatus.EVSEStatusCode = 0x02;
//				else if(evsedcstatus.EVSEStatusCode == 0x0C)
//					evsedcstatus.EVSEStatusCode = 0x00;
			if((chargeinfo_1.StateMachineState_1 == 0x06 || chargeinfo_1.StateMachineState_1 == 0x05) && (chargeinfo.StateMachineState == 0x06 || chargeinfo.StateMachineState == 0x05))
			{
//					setoutputcurrent[0] = (float)(0.033);
//					boot[0] = 0x00010000;
				if(moduleType == Tonhe)
				{
					module_start_stop_broadcast.module_processing_message_flag = 0x0;
					for(uint8_t i=1; i<1+NO_OF_MODULES_PER_GUN*1; i++)
						module_start_stop_broadcast.module_processing_message_flag |= 0x01<<(i-1);
					module_start_stop_broadcast.module_start_stop = stop;
//						module_parameter_setting_broadcast.charging_current = (float)(0.033);
//						for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//						start_stop_over_undervoltage_Sett[0].module_start_stop = stop;
//						if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
//							messageType = PTP;
//						start_stop_over_undervoltage_Sett[0].charging_current = (float)(0.033);
				}
				else
				{
//						maxwell_parameter_broadcast.setcurrentlimit = (float)(0.033);
//						for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//							maxwell_parameter[0].setboot = SHUTDOWN;
					if(moduleType == Maxwell)
						bootMaxwell[0] = SHUTDOWN;
					else
						maxwell_parameter_intragroup_broadcast[0].setboot = SHUTDOWN;
//							maxwell_parameter[0].setcurrentlimit = (float)(0.033);
				}
			}
			else if((chargeinfo_1.StateMachineState_1 != 0x06 && chargeinfo_1.StateMachineState_1 != 0x05) && (chargeinfo.StateMachineState == 0x06 || chargeinfo.StateMachineState == 0x05))
			{
				if(1 == GPIO_PinRead(GPIO2, 20U))
				{
					GPIO_PinWrite(GPIO2, 20U, 0U);
					display("\n\rF8",4);
				}
//					setoutputcurrent[0] = (float)(0.033);
//					boot[0] = 0x00010000;
//					setoutputcurrent[1] = (float)(0.033);
//					boot[1] = 0x00010000;
				if(moduleType == Tonhe)
				{
					module_parameter_setting_broadcast.module_processing_message_flag = 0x0;
					module_start_stop_broadcast.module_processing_message_flag = 0x0;
					for(uint8_t i=1; i<MODULE_MAX_ADDRESS+1; i++)
					{
						module_parameter_setting_broadcast.module_processing_message_flag |= 0x01<<(i-1);
						module_start_stop_broadcast.module_processing_message_flag |= 0x01<<(i-1);
					}
					module_parameter_setting_broadcast.charging_current = (float)(0.033);
					module_start_stop_broadcast.module_start_stop = stop;
//						module_start_stop_broadcast.module_start_stop = stop;
//						module_parameter_setting_broadcast.charging_current = (float)(0.033);
//					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//					{
//						start_stop_over_undervoltage_Sett[j-1].module_start_stop = stop;
//						start_stop_over_undervoltage_Sett[j-1].charging_current = (float)(0.033);
//					}
//					if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
//						messageType = PTP;
				}
				else
				{
//						maxwell_parameter_broadcast.setboot = SHUTDOWN;
//						maxwell_parameter_broadcast.setcurrentlimit = (float)(0.033);
					if(moduleType == Maxwell)
					{
					for(int j=1; j<=MODULE_MAX_ADDRESS; j++)
					{
//							maxwell_parameter[j-1].setboot = SHUTDOWN;
						bootMaxwell[j-1] = SHUTDOWN;
						maxwell_parameter[j-1].setcurrentlimit = (float)(0.033);
					}
					}
					else
					{
						for(int j=1; j<=no_of_guns; j++)
						{
		//					maxwell_parameter[j-1].setboot = SHUTDOWN;
							maxwell_parameter_intragroup_broadcast[j-1].setboot = SHUTDOWN;
							maxwell_parameter_intragroup_broadcast[j-1].setcurrentlimit = (float)(0.033);
						}
					}
				}
			}
		}
	}
	if(no_of_guns >= DUAL_GUN)
	{
		if(positive_insulation_resistance[1] <= threshold_resistance[1] || negetive_insulation_resistance[1] <= threshold_resistance[1])
		{
			if(firsttimefault2)
			{
				//Turn OFF C2 and C5 if already ON
				if(1 == GPIO_PinRead(GPIO2, 21U))
					GPIO_PinWrite(GPIO2, 21U, 0U);
//					CommSelection = 0;
//					messageselectionflag = 1;
				firsttimefault2 = false;
//				LPUART_WriteBlocking(LPUART1_PERIPHERAL, "\nIMD\n", 5);
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
				display("GUN2 ISOLATION FAULT\n\r", 22);
			}
//			rfid_gun_map[1] = 0x00;
//				LPUART_WriteBlocking(debuggingLPUART, "Err2", 4);
//				LPUART_WriteBlocking(debuggingLPUART, "\n", 1);

//				if(showfaultfirsttime[14])
//				{
//					showfaultfirsttime[14] = 0;
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//					display("GUN2 ISOLATION FAULT\n\r", 22);
//				}

			handlefaultoperation_2 = 1;
//				gunstatus2_display = 10;
			gunstatus2_display = 14;
			if(session_end_reason[1] == 30)
				session_end_reason[1] = 14;
			if((((gunstatus2 != 0 && gunstatus2 < 3) || ((gun_command2 == 1 || gun_command2 == 2) && (txn_status2 == 0 || txn_status2 == 5 || txn_status2 == 6 || txn_status2 == 7) && !plug_n_play2) || (plug_n_play2 && evsedcstatus_1.EVSEStatusCode_1 == 1))/* && !auto_charge_flag*/)/*||(auto_charge_flag && gunstatus2 == 2)*/)
			{
				if(gunstatus2 == 1)
					gunstatus2_display_finished_timeout = PLC_RESET_COUNTER;
				gunstatus2 = 3;
				counter_evdisconnect[1] = 0;
				evdisconnect_reset_flag[1] = 0;
			}
			if(no_of_modules_alive[1]>0)
				countactivemodule2 = no_of_modules_alive[1];
			evsedcstatus_1.EVSEIsolationStatus_1 = 0x02;
//			if(evsedcstatus_1.EVSEStatusCode_1 != 0)
//				evsedcstatus_1.EVSEStatusCode_1 = 0x05;
//			if(0 == GPIO_PinRead(GPIO2, 28))
//				GPIO_PinWrite(GPIO2, 28, 1);
				if(evsedcstatus_1.EVSEStatusCode_1 == 0x01)
					evsedcstatus_1.EVSEStatusCode_1 = 0x02;
//				else if(evsedcstatus_1.EVSEStatusCode_1 == 0x0C)
//					evsedcstatus_1.EVSEStatusCode_1 = 0x00;
			if((chargeinfo_1.StateMachineState_1 == 0x06 || chargeinfo_1.StateMachineState_1 == 0x05) && (chargeinfo.StateMachineState == 0x06 || chargeinfo.StateMachineState == 0x05))
			{
//					setoutputcurrent[1] = (float)(0.033);
//					boot[1] = 0x00010000;
				if(moduleType == Tonhe)
				{
					module_start_stop_broadcast.module_processing_message_flag = 0x0;
					for(uint8_t i=1+NO_OF_MODULES_PER_GUN*1; i<1+NO_OF_MODULES_PER_GUN*2; i++)
						module_start_stop_broadcast.module_processing_message_flag |= 0x01<<(i-1);
					module_start_stop_broadcast.module_start_stop = stop;
//						module_parameter_setting_broadcast.charging_current = (float)(0.033);
//						for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//						start_stop_over_undervoltage_Sett[1].module_start_stop = stop;
//						if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
//							messageType = PTP;
//						start_stop_over_undervoltage_Sett[1].charging_current = (float)(0.033);
				}
				else
				{
//						maxwell_parameter_broadcast.setcurrentlimit = (float)(0.033);
//						for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//							maxwell_parameter[1].setboot = SHUTDOWN;
					if(moduleType == Maxwell)
						bootMaxwell[1] = SHUTDOWN;
					else
						maxwell_parameter_intragroup_broadcast[1].setboot = SHUTDOWN;
//							maxwell_parameter[1].setcurrentlimit = (float)(0.033);
				}
			}
			else if((chargeinfo.StateMachineState != 0x06 && chargeinfo.StateMachineState != 0x05) && (chargeinfo_1.StateMachineState_1 == 0x06 || chargeinfo_1.StateMachineState_1 == 0x05))
			{
				if(1 == GPIO_PinRead(GPIO2, 20U))
				{
					GPIO_PinWrite(GPIO2, 20U, 0U);
					display("\n\rF9",4);
				}
//					setoutputcurrent[0] = (float)(0.033);
//					boot[0] = 0x00010000;
//					setoutputcurrent[1] = (float)(0.033);
//					boot[1] = 0x00010000;
				if(moduleType == Tonhe)
				{
					module_parameter_setting_broadcast.module_processing_message_flag = 0x0;
					module_start_stop_broadcast.module_processing_message_flag = 0x0;
					for(uint8_t i=1; i<MODULE_MAX_ADDRESS+1; i++)
					{
						module_parameter_setting_broadcast.module_processing_message_flag |= 0x01<<(i-1);
						module_start_stop_broadcast.module_processing_message_flag |= 0x01<<(i-1);
					}
					module_parameter_setting_broadcast.charging_current = (float)(0.033);
					module_start_stop_broadcast.module_start_stop = stop;
//						module_start_stop_broadcast.module_start_stop = stop;
//						module_parameter_setting_broadcast.charging_current = (float)(0.033);
//					for(int j=PTP_address_module1; j<=MODULE_MAX_ADDRESS; j++)
//					{
//						start_stop_over_undervoltage_Sett[j-1].module_start_stop = stop;
//						start_stop_over_undervoltage_Sett[j-1].charging_current = (float)(0.033);
//					}
//					if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG)
//						messageType = PTP;
				}
				else
				{
//						maxwell_parameter_broadcast.setboot = SHUTDOWN;
//						maxwell_parameter_broadcast.setcurrentlimit = (float)(0.033);
					if(moduleType == Maxwell)
					{
					for(int j=1; j<=MODULE_MAX_ADDRESS; j++)
					{
//							maxwell_parameter[j-1].setboot = SHUTDOWN;
						bootMaxwell[j-1] = SHUTDOWN;
						maxwell_parameter[j-1].setcurrentlimit = (float)(0.033);
					}
					}
					else
					{
						for(int j=1; j<=no_of_guns; j++)
						{
		//					maxwell_parameter[j-1].setboot = SHUTDOWN;
							maxwell_parameter_intragroup_broadcast[j-1].setboot = SHUTDOWN;
							maxwell_parameter_intragroup_broadcast[j-1].setcurrentlimit = (float)(0.033);
						}
					}
				}
			}
		}
	}
	if(no_of_guns >= TRIPLE_GUN)
	{
		if(positive_insulation_resistance[2] <= threshold_resistance[2] || negetive_insulation_resistance[2] <= threshold_resistance[2])
		{

		}
	}
	if(no_of_guns >= QUADRUPLE_GUN)
	{
		if(positive_insulation_resistance[3] <= threshold_resistance[3] || negetive_insulation_resistance[3] <= threshold_resistance[3])
		{

		}
	}
	}
}

uint32_t FLOAT2HEX(float data)
{
	uint32_t* temp = (uint32_t*)&data;
	return *temp;
}

void ResetUID()
{
	uid.uidByte[0] = 0;
	uid.uidByte[1] = 0;
	uid.uidByte[2] = 0;
	uid.uidByte[3] = 0;
	uid.uidByte[4] = 0;
	uid.uidByte[5] = 0;
	uid.uidByte[6] = 0;
	temp_rfid = 0x00;
//	if(autocharge_authorize_mac_flag == 1)
//		autocharge_authorize_mac_flag = 0;
//	if(gunstatus == 4)
//		gunstatus = 0;
//	if(gunstatus2 == 4)
//		gunstatus2 = 0;
//	rfid_tapped = 0;
//	if(ocpp_comm_status == 1)
//	ocpp_comm_status = 1;
}

void display_faults()
{
	if(plug_n_play)
	{
		if(pluggedIN)
		{
			if(chargeinfo.StateMachineState == 6 && !waiting_time_check_plc_comm[0] && 0 != GPIO_PinRead(GPIO2, 24U) && no_powerloss_flag == 0)
			{
				gunstatus_display = 5;
			}
			else
			{
				gunstatus_display = 1;
			}
			if(!datalogflag[0])
			{
				type_of_data = FAULT; connector = 0; start_stop = START; reason = PLUGGEDIN1; TRID = 0; meterval = 0; cost = 0; soc = 0;
//				if(SDCARD_enable_flag)
					DATA_LOG();
				datalogflag[0] = 1; datalogflag[1] = 0; /*datalogflag[2] = 0; datalogflag[3] = 0; datalogflag[4] = 0;
				datalogflag[5] = 0; datalogflag[6] = 0; datalogflag[7] = 0; datalogflag[8] = 0; datalogflag[9] = 0;
				datalogflag[10] = 0; datalogflag[11] = 0; datalogflag[12] = 0; datalogflag[13] = 0; datalogflag[14] = 0;
				datalogflag[15] = 0; datalogflag[16] = 0; datalogflag[17] = 0; datalogflag[18] = 0; datalogflag[19] = 0;
				datalogflag[20] = 0; datalogflag[21] = 0;*/
			}
			gun_command = 1;
			if(firsttimefault == 1 && (chargeinfo.ControlPilotState == 1 || chargeinfo.ControlPilotState == 2 || chargeinfo.ControlPilotState == 3))
			{
				if(gunstatus == 0 && gun_command == 1 && gunselection == 1)
				{
					if(evsedcstatus.EVSEStatusCode == 0x0c)
					{
						evsedcstatus.EVSEStatusCode = 0x01;
						charging_flag[0] = 1;
					}
				}
			}
		}
		else if(plcresetongunconnectionflag[0] && !pluggedIN && unplug_delay_display[0] == 1 && evsedcstatus.EVSEStatusCode != 1)
		{
			gunstatus_display = 0;
//			if(1 == GPIO_PinRead(GPIO2, 27))
//				GPIO_PinWrite(GPIO2, 27, 0);
			if(!datalogflag[1])
			{
				type_of_data = FAULT; connector = 0; start_stop = STOP; reason = UNPLUGGED1; TRID = 0; meterval = 0; cost = 0; soc = 0;
//				if(SDCARD_enable_flag)
					DATA_LOG();
				datalogflag[0] = 0; datalogflag[1] = 1; /*datalogflag[2] = 0; datalogflag[3] = 0; datalogflag[4] = 0;
				datalogflag[5] = 0; datalogflag[6] = 0; datalogflag[7] = 0; datalogflag[8] = 0; datalogflag[9] = 0;
				datalogflag[10] = 0; datalogflag[11] = 0; datalogflag[12] = 0; datalogflag[13] = 0; datalogflag[14] = 0;
				datalogflag[15] = 0; datalogflag[16] = 0; datalogflag[17] = 0; datalogflag[18] = 0; datalogflag[19] = 0;
				datalogflag[20] = 0; datalogflag[21] = 0;*/
			}
		}
	}
	else
	{
		if(chargeinfo.StateMachineState == 6 && !waiting_time_check_plc_comm[0] && 0 != GPIO_PinRead(GPIO2, 24U) && no_powerloss_flag == 0)
		{
			gunstatus_display = 5;
		}
		else if((pluggedIN && (txn_status == 6 || txn_status == 12) && cms_status == cms_connected && gunstatus_display != 23) || (pluggedIN && (txn_status == 6 || txn_status == 12) && cms_status != cms_connected && gunstatus_display != 23))
		{
			if(autocharge_gun_command == 0 && auto_charge_flag && chargeinfo.StateMachineState == 1 && (evsedcstatus_1.EVSEProcessingCA_1 == 3 || evsedcstatus_1.EVSEProcessingCA_1 == 0) && (evsedcstatus_1.EVSEProcessingCPD_1 == 3 || evsedcstatus_1.EVSEProcessingCPD_1 == 0) && (evsedcstatus_1.EVSEProcessingCC_1 == 3 || evsedcstatus_1.EVSEProcessingCC_1 == 0) && !ocpp_comm_failure)
			{
				autocharge_gun_command = 1;
				if(gunselection!=1)
					gunselection = 1;
			}
			gunstatus_display = 1;
			if(txn_status == 12)
				gunstatus_display = 27;
			if(!datalogflag[0])
			{
				type_of_data = FAULT; connector = 0; start_stop = STOP; reason = PLUGGEDIN1; TRID = 0; meterval = 0; cost = 0; soc = 0;
//				if(SDCARD_enable_flag)
					DATA_LOG();
				datalogflag[0] = 1; datalogflag[1] = 0; /*datalogflag[2] = 0; datalogflag[3] = 0; datalogflag[4] = 0;
				datalogflag[5] = 0; datalogflag[6] = 0; datalogflag[7] = 0; datalogflag[8] = 0; datalogflag[9] = 0;
				datalogflag[10] = 0; datalogflag[11] = 0; datalogflag[12] = 0; datalogflag[13] = 0; datalogflag[14] = 0;
				datalogflag[15] = 0; datalogflag[16] = 0; datalogflag[17] = 0; datalogflag[18] = 0; datalogflag[19] = 0;
				datalogflag[20] = 0; datalogflag[21] = 0;*/
			}
		}
		else if(/*pluggedIN && */txn_status == 8/* && cms_status == cms_connected*/)
		{
			gunstatus_display = 6;
		}
		else if(txn_status == 12/* && cms_status == cms_connected*/)
		{
			gunstatus_display = 27;
		}
		else if(chargeinfo.StateMachineState == 1)
		{
			gunstatus_display = 2;
		}
		else if((!pluggedIN && (txn_status == 4/* || txn_status == 8*/) && cms_status == cms_connected && plcresetongunconnectionflag[0] && unplug_delay_display[0] == 1 && evsedcstatus.EVSEStatusCode != 1) || (!pluggedIN && txn_status != 8 && txn_status != 12 && cms_status != cms_connected && plcresetongunconnectionflag[0] && unplug_delay_display[0] == 1 && evsedcstatus.EVSEStatusCode != 1))
		{
			gunstatus_display = 0;
//			if(1 == GPIO_PinRead(GPIO2, 27))
//				GPIO_PinWrite(GPIO2, 27, 0);
			if(!datalogflag[1])
			{
				type_of_data = FAULT; connector = 0; start_stop = STOP; reason = UNPLUGGED1; TRID = 0; meterval = 0; cost = 0; soc = 0;
//				if(SDCARD_enable_flag)
					DATA_LOG();
				datalogflag[0] = 0; datalogflag[1] = 1; /*datalogflag[2] = 0; datalogflag[3] = 0; datalogflag[4] = 0;
				datalogflag[5] = 0; datalogflag[6] = 0; datalogflag[7] = 0; datalogflag[8] = 0; datalogflag[9] = 0;
				datalogflag[10] = 0; datalogflag[11] = 0; datalogflag[12] = 0; datalogflag[13] = 0; datalogflag[14] = 0;
				datalogflag[15] = 0; datalogflag[16] = 0; datalogflag[17] = 0; datalogflag[18] = 0; datalogflag[19] = 0;
				datalogflag[20] = 0; datalogflag[21] = 0;*/
			}
		}
	}
	if(plug_n_play2)
	{
		if(pluggedIN2)
		{
			if(chargeinfo_1.StateMachineState_1 == 6 && !waiting_time_check_plc_comm[1] && 0 != GPIO_PinRead(GPIO2, 26U) && no_powerloss_flag == 0)
			{
				gunstatus2_display = 5;
			}
			else
			{
				gunstatus2_display = 1;
			}
			if(!datalogflag[2])
			{
				type_of_data = FAULT; connector = 0; start_stop = START; reason = PLUGGEDIN2; TRID = 0; meterval = 0; cost = 0; soc = 0;
//				if(SDCARD_enable_flag)
					DATA_LOG();
				/*datalogflag[0] = 0; datalogflag[1] = 0; */datalogflag[2] = 1; datalogflag[3] = 0; /*datalogflag[4] = 0;
				datalogflag[5] = 0; datalogflag[6] = 0; datalogflag[7] = 0; datalogflag[8] = 0; datalogflag[9] = 0;
				datalogflag[10] = 0; datalogflag[11] = 0; datalogflag[12] = 0; datalogflag[13] = 0; datalogflag[14] = 0;
				datalogflag[15] = 0; datalogflag[16] = 0; datalogflag[17] = 0; datalogflag[18] = 0; datalogflag[19] = 0;
				datalogflag[20] = 0; datalogflag[21] = 0;*/
			}
			gun_command2 = 1;
			if(firsttimefault2 == 1 && (chargeinfo_1.ControlPilotState_1 == 1 || chargeinfo_1.ControlPilotState_1 == 2 || chargeinfo_1.ControlPilotState_1 == 3))
			{
				if(gunstatus2 == 0 && gun_command2 == 1 && gunselection == 2)
				{
					if(evsedcstatus_1.EVSEStatusCode_1 == 0x0c)
					{
						evsedcstatus_1.EVSEStatusCode_1 = 0x01;
						charging_flag[1] = 1;
						display("\n\rdisplay_faults...\n\r", 21);
					}
				}
			}
		}
		else if(plcresetongunconnectionflag[1] && !pluggedIN2 && unplug_delay_display[1] == 1 && evsedcstatus_1.EVSEStatusCode_1 != 1)
		{
			gunstatus2_display = 0;
//			if(1 == GPIO_PinRead(GPIO2, 28))
//				GPIO_PinWrite(GPIO2, 28, 0);
			if(!datalogflag[3])
			{
				type_of_data = FAULT; connector = 0; start_stop = STOP; reason = UNPLUGGED2; TRID = 0; meterval = 0; cost = 0; soc = 0;
//				if(SDCARD_enable_flag)
					DATA_LOG();
				/*datalogflag[0] = 0; datalogflag[1] = 0; */datalogflag[2] = 0; datalogflag[3] = 1; /*datalogflag[4] = 0;
				datalogflag[5] = 0; datalogflag[6] = 0; datalogflag[7] = 0; datalogflag[8] = 0; datalogflag[9] = 0;
				datalogflag[10] = 0; datalogflag[11] = 0; datalogflag[12] = 0; datalogflag[13] = 0; datalogflag[14] = 0;
				datalogflag[15] = 0; datalogflag[16] = 0; datalogflag[17] = 0; datalogflag[18] = 0; datalogflag[19] = 0;
				datalogflag[20] = 0; datalogflag[21] = 0;*/
			}
		}
	}
	else
	{
		if(chargeinfo_1.StateMachineState_1 == 6 && !waiting_time_check_plc_comm[1] && 0 != GPIO_PinRead(GPIO2, 26U) && no_powerloss_flag == 0)
		{
			gunstatus2_display = 5;
		}
		else if((pluggedIN2 && (txn_status2 == 6 || txn_status2 == 12) && cms_status == cms_connected && gunstatus2_display != 23) || (pluggedIN2 && (txn_status2 == 6 || txn_status2 == 12) && cms_status != cms_connected && gunstatus2_display != 23))
		{
			if(autocharge_gun_command2 == 0 && auto_charge_flag && chargeinfo_1.StateMachineState_1 == 1 && (evsedcstatus.EVSEProcessingCA == 3 || evsedcstatus.EVSEProcessingCA == 0) && (evsedcstatus.EVSEProcessingCPD == 3 || evsedcstatus.EVSEProcessingCPD == 0) && (evsedcstatus.EVSEProcessingCC == 3 || evsedcstatus.EVSEProcessingCC == 0) && !ocpp_comm_failure)
			{
				autocharge_gun_command2 = 1;
				if(gunselection!=2)
					gunselection = 2;
			}
			gunstatus2_display = 1;
			if(txn_status2 == 12)
				gunstatus2_display = 27;
			if(!datalogflag[2])
			{
				type_of_data = FAULT; connector = 0; start_stop = STOP; reason = PLUGGEDIN2; TRID = 0; meterval = 0; cost = 0; soc = 0;
//				if(SDCARD_enable_flag)
					DATA_LOG();
				/*datalogflag[0] = 0; datalogflag[1] = 0; */datalogflag[2] = 1; datalogflag[3] = 0; /*datalogflag[4] = 0;
				datalogflag[5] = 0; datalogflag[6] = 0; datalogflag[7] = 0; datalogflag[8] = 0; datalogflag[9] = 0;
				datalogflag[10] = 0; datalogflag[11] = 0; datalogflag[12] = 0; datalogflag[13] = 0; datalogflag[14] = 0;
				datalogflag[15] = 0; datalogflag[16] = 0; datalogflag[17] = 0; datalogflag[18] = 0; datalogflag[19] = 0;
				datalogflag[20] = 0; datalogflag[21] = 0;*/
			}
		}
		else if(/*pluggedIN2 && */txn_status2 == 8/* && cms_status == cms_connected*/)
		{
			gunstatus2_display = 6;
		}
		else if(txn_status2 == 12/* && cms_status == cms_connected*/)
		{
			gunstatus2_display = 27;
		}
		else if(chargeinfo_1.StateMachineState_1 == 1)
		{
			gunstatus2_display = 2;
		}
		else if((!pluggedIN2 && (txn_status2 == 4/* || txn_status2 == 8*/) && cms_status == cms_connected && plcresetongunconnectionflag[1] && unplug_delay_display[1] == 1 && evsedcstatus_1.EVSEStatusCode_1 != 1) || (!pluggedIN2 && txn_status2 != 8  && txn_status2 != 12 && cms_status != cms_connected && plcresetongunconnectionflag[1] && unplug_delay_display[1] == 1 && evsedcstatus_1.EVSEStatusCode_1 != 1))
		{
			gunstatus2_display = 0;
//			if(1 == GPIO_PinRead(GPIO2, 28))
//				GPIO_PinWrite(GPIO2, 28, 0);
			if(!datalogflag[3])
			{
				type_of_data = FAULT; connector = 0; start_stop = STOP; reason = UNPLUGGED2; TRID = 0; meterval = 0; cost = 0; soc = 0;
//				if(SDCARD_enable_flag)
					DATA_LOG();
				/*datalogflag[0] = 0; datalogflag[1] = 0; */datalogflag[2] = 0; datalogflag[3] = 1; /*datalogflag[4] = 0;
				datalogflag[5] = 0; datalogflag[6] = 0; datalogflag[7] = 0; datalogflag[8] = 0; datalogflag[9] = 0;
				datalogflag[10] = 0; datalogflag[11] = 0; datalogflag[12] = 0; datalogflag[13] = 0; datalogflag[14] = 0;
				datalogflag[15] = 0; datalogflag[16] = 0; datalogflag[17] = 0; datalogflag[18] = 0; datalogflag[19] = 0;
				datalogflag[20] = 0; datalogflag[21] = 0;*/
			}
		}
	}
//	if(plc1_vehicle_error)
//	{
////		gunstatus_display = 12;
//		gunstatus_display = 9;
//		if(!datalogflag[4])
//		{
//			if(0 == GPIO_PinRead(GPIO2, 27))
//				GPIO_PinWrite(GPIO2, 27, 1);
//			type_of_data = FAULT; connector = 0; start_stop = STOP; reason = VEHICLE1ERROR; TRID = 0; meterval = 0; cost = 0; soc = 0;
////			if(SDCARD_enable_flag)
//				DATA_LOG();
//			/*datalogflag[0] = 0; datalogflag[1] = 0; datalogflag[2] = 0; datalogflag[3] = 0;*/ datalogflag[4] = 1;
//			/*datalogflag[5] = 0; datalogflag[6] = 0; datalogflag[7] = 0; datalogflag[8] = 0; datalogflag[9] = 0;
//			/*datalogflag[10] = 0; datalogflag[11] = 0; datalogflag[12] = 0; datalogflag[13] = 0; datalogflag[14] = 0;
//			/*datalogflag[15] = 0; datalogflag[16] = 0; datalogflag[17] = 0; datalogflag[18] = 0; datalogflag[19] = 0;
//			datalogflag[20] = 0; datalogflag[21] = 0; */datalogflag[22] = 0; /*datalogflag[23] = 0;*/
//		}
//	}
//	else
//	{
//		datalogflag[4] = 0;
//	}
//	if(plc2_vehicle_error)
//	{
////		gunstatus2_display = 12;
//		gunstatus2_display = 9;
//		if(!datalogflag[5])
//		{
//			type_of_data = FAULT; connector = 0; start_stop = STOP; reason = VEHICLE2ERROR; TRID = 0; meterval = 0; cost = 0; soc = 0;
////			if(SDCARD_enable_flag)
//				DATA_LOG();
//			/*datalogflag[0] = 0; datalogflag[1] = 0; datalogflag[2] = 0; datalogflag[3] = 0; datalogflag[4] = 0;*/
//			datalogflag[5] = 1; /*datalogflag[6] = 0; datalogflag[7] = 0; datalogflag[8] = 0; datalogflag[9] = 0;
//			datalogflag[10] = 0; datalogflag[11] = 0; datalogflag[12] = 0; datalogflag[13] = 0; datalogflag[14] = 0;
//			datalogflag[15] = 0; datalogflag[16] = 0; datalogflag[17] = 0; datalogflag[18] = 0; datalogflag[19] = 0;
//			datalogflag[20] = 0; datalogflag[21] = 0; datalogflag[22] = 0; */datalogflag[23] = 0;
//		}
//	}
//	else
//	{
//		datalogflag[5] = 0;
//	}
//	if(GPIO_PinRead(GPIO2, 0U))
//	{
////		gunstatus_display = 2;
////		gunstatus2_display = 2;
//		gunstatus_display = 11;
//		gunstatus2_display = 11;
//		if(!datalogflag[6])
//		{
//			if(0 == GPIO_PinRead(GPIO2, 27))
//				GPIO_PinWrite(GPIO2, 27, 1);
//			if(0 == GPIO_PinRead(GPIO2, 28))
//				GPIO_PinWrite(GPIO2, 28, 1);
//			type_of_data = FAULT; connector = 0; start_stop = STOP; reason = EMERGENCY; TRID = 0; meterval = 0; cost = 0; soc = 0;
////			if(SDCARD_enable_flag)
//				DATA_LOG();
//			/*datalogflag[0] = 0; datalogflag[1] = 0; datalogflag[2] = 0; datalogflag[3] = 0; datalogflag[4] = 0;
//			datalogflag[5] = 0; */datalogflag[6] = 1; /*datalogflag[7] = 0; datalogflag[8] = 0; datalogflag[9] = 0;
//			datalogflag[10] = 0; datalogflag[11] = 0; datalogflag[12] = 0; datalogflag[13] = 0; datalogflag[14] = 0;
//			datalogflag[15] = 0; datalogflag[16] = 0; datalogflag[17] = 0; datalogflag[18] = 0; datalogflag[19] = 0;
//			datalogflag[20] = 0; datalogflag[21] = 0;*/datalogflag[22] = 0; datalogflag[23] = 0;
//		}
//	}
//	else
//	{
//		datalogflag[6] = 0;
//	}
//	if(GPIO_PinRead(GPIO2, 1U))
//	{
////		gunstatus_display = 9;
////		gunstatus2_display = 9;
//				gunstatus_display = 19;
//				gunstatus2_display = 19;
//				if(!datalogflag[7])
//				{
//					if(0 == GPIO_PinRead(GPIO2, 27))
//						GPIO_PinWrite(GPIO2, 27, 1);
//					if(0 == GPIO_PinRead(GPIO2, 28))
//						GPIO_PinWrite(GPIO2, 28, 1);
//					type_of_data = FAULT; connector = 0; start_stop = STOP; reason = EARTHFAULT; TRID = 0; meterval = 0; cost = 0; soc = 0;
////					if(SDCARD_enable_flag)
//						DATA_LOG();
//					/*datalogflag[0] = 0; datalogflag[1] = 0; datalogflag[2] = 0; datalogflag[3] = 0; datalogflag[4] = 0;
//					datalogflag[5] = 0; datalogflag[6] = 0; */datalogflag[7] = 1; /*datalogflag[8] = 0; datalogflag[9] = 0;
//					datalogflag[10] = 0; datalogflag[11] = 0; datalogflag[12] = 0; datalogflag[13] = 0; datalogflag[14] = 0;
//					datalogflag[15] = 0; datalogflag[16] = 0; datalogflag[17] = 0; datalogflag[18] = 0; datalogflag[19] = 0;
//					datalogflag[20] = 0; datalogflag[21] = 0;*/datalogflag[22] = 0; datalogflag[23] = 0;
//				}
//	}
//	else
//	{
//		datalogflag[7] = 0;
//	}
//	if(GPIO_PinRead(GPIO2, 2U))
//	{
////		gunstatus_display = 15;
////		gunstatus2_display = 15;
//		gunstatus_display = 18;
//		gunstatus2_display = 18;
//		if(!datalogflag[8])
//		{
//			if(0 == GPIO_PinRead(GPIO2, 27))
//				GPIO_PinWrite(GPIO2, 27, 1);
//			if(0 == GPIO_PinRead(GPIO2, 28))
//				GPIO_PinWrite(GPIO2, 28, 1);
//			type_of_data = FAULT; connector = 0; start_stop = STOP; reason = DOORSWITCH; TRID = 0; meterval = 0; cost = 0; soc = 0;
////			if(SDCARD_enable_flag)
//				DATA_LOG();
//			/*datalogflag[0] = 0; datalogflag[1] = 0; datalogflag[2] = 0; datalogflag[3] = 0; datalogflag[4] = 0;
//			datalogflag[5] = 0; datalogflag[6] = 0; datalogflag[7] = 0; */datalogflag[8] = 1; /*datalogflag[9] = 0;
//			datalogflag[10] = 0; datalogflag[11] = 0; datalogflag[12] = 0; datalogflag[13] = 0; datalogflag[14] = 0;
//			datalogflag[15] = 0; datalogflag[16] = 0; datalogflag[17] = 0; datalogflag[18] = 0; datalogflag[19] = 0;
//			datalogflag[20] = 0; datalogflag[21] = 0;*/datalogflag[22] = 0; datalogflag[23] = 0;
//		}
//	}
//	else
//	{
//		datalogflag[8] = 0;
//	}
//	if(GPIO_PinRead(GPIO2, 3U))
//	{
////		gunstatus_display = 10;
//		gunstatus_display = 14;
//		if(!datalogflag[9])
//		{
//			if(0 == GPIO_PinRead(GPIO2, 27))
//				GPIO_PinWrite(GPIO2, 27, 1);
//			type_of_data = FAULT; connector = 0; start_stop = STOP; reason = IMD1FAULT; TRID = 0; meterval = 0; cost = 0; soc = 0;
////			if(SDCARD_enable_flag)
//				DATA_LOG();
//			/*datalogflag[0] = 0; datalogflag[1] = 0; datalogflag[2] = 0; datalogflag[3] = 0; datalogflag[4] = 0;
//			datalogflag[5] = 0; datalogflag[6] = 0; datalogflag[7] = 0; datalogflag[8] = 0; */datalogflag[9] = 1;
//			/*datalogflag[10] = 0; datalogflag[11] = 0; datalogflag[12] = 0; datalogflag[13] = 0; datalogflag[14] = 0;
//			datalogflag[15] = 0; datalogflag[16] = 0; datalogflag[17] = 0; datalogflag[18] = 0; datalogflag[19] = 0;
//			datalogflag[20] = 0; datalogflag[21] = 0;*/datalogflag[22] = 0; /*datalogflag[23] = 0;*/
//		}
//	}
//	else
//	{
//		datalogflag[9] = 0;
//	}
//	if(GPIO_PinRead(GPIO2, 4U))
//	{
////		gunstatus2_display = 10;
//		gunstatus2_display = 14;
//		if(!datalogflag[10])
//		{
//			if(0 == GPIO_PinRead(GPIO2, 28))
//				GPIO_PinWrite(GPIO2, 28, 1);
//			type_of_data = FAULT; connector = 0; start_stop = STOP; reason = IMD2FAULT; TRID = 0; meterval = 0; cost = 0; soc = 0;
////			if(SDCARD_enable_flag)
//				DATA_LOG();
//			/*datalogflag[0] = 0; datalogflag[1] = 0; datalogflag[2] = 0; datalogflag[3] = 0; datalogflag[4] = 0;
//			datalogflag[5] = 0; datalogflag[6] = 0; datalogflag[7] = 0; datalogflag[8] = 0; datalogflag[9] = 0;*/
//			datalogflag[10] = 1; /*datalogflag[11] = 0; datalogflag[12] = 0; datalogflag[13] = 0; datalogflag[14] = 0;
//			datalogflag[15] = 0; datalogflag[16] = 0; datalogflag[17] = 0; datalogflag[18] = 0; datalogflag[19] = 0;
//			datalogflag[20] = 0; datalogflag[21] = 0; datalogflag[22] = 0; */datalogflag[23] = 0;
//		}
//	}
//	else
//	{
//		datalogflag[10] = 0;
//	}
	if(acmetercommfailure || dcmetercommfailure || (!CheckGunWiseModuleWorking(1) && (pluggedIN || ACCONTACTORFIRSTTIMEON) && rectifier_fault_detect_on))
	{
//		gunstatus_display = 8;
		if(dcmetercommfailure)
		{
		gunstatus_display = 7;
		if(session_end_reason[0] == 30)
			session_end_reason[0] = 7;
		if(!datalogflag[11])
		{
//			if(0 == GPIO_PinRead(GPIO2, 27))
//				GPIO_PinWrite(GPIO2, 27, 1);
			type_of_data = FAULT; connector = 0; start_stop = STOP; reason = DC1METERCOMMERROR; TRID = 0; meterval = 0; cost = 0; soc = 0;
//			if(SDCARD_enable_flag)
				DATA_LOG();
			/*datalogflag[0] = 0; datalogflag[1] = 0; datalogflag[2] = 0; datalogflag[3] = 0; datalogflag[4] = 0;
			datalogflag[5] = 0; datalogflag[6] = 0; datalogflag[7] = 0; datalogflag[8] = 0; datalogflag[9] = 0;
			datalogflag[10] = 0; */datalogflag[11] = 1; /*datalogflag[12] = 0; datalogflag[13] = 0; datalogflag[14] = 0;
			datalogflag[15] = 0; datalogflag[16] = 0; datalogflag[17] = 0; datalogflag[18] = 0; datalogflag[19] = 0;
			datalogflag[20] = 0; datalogflag[21] = 0;*/ datalogflag[22] = 0; /*datalogflag[23] = 0;*/
		}
		}
		else if(acmetercommfailure)
		{
//		if(0 == GPIO_PinRead(GPIO2, 28))
//			GPIO_PinWrite(GPIO2, 28, 1);
//		gunstatus2_display = 8;
		gunstatus_display = 7;
		gunstatus2_display = 7;
		if(session_end_reason[0] == 30)
			session_end_reason[0] = 7;
		if(session_end_reason[1] == 30)
			session_end_reason[1] = 7;
		if(!datalogflag[11])
		{
			type_of_data = FAULT; connector = 0; start_stop = STOP; reason = METERCOMMERROR; TRID = 0; meterval = 0; cost = 0; soc = 0;
//			if(SDCARD_enable_flag)
				DATA_LOG();
			/*datalogflag[0] = 0; datalogflag[1] = 0; datalogflag[2] = 0; datalogflag[3] = 0; datalogflag[4] = 0;
			datalogflag[5] = 0; datalogflag[6] = 0; datalogflag[7] = 0; datalogflag[8] = 0; datalogflag[9] = 0;
			datalogflag[10] = 0; */datalogflag[11] = 1; /*datalogflag[12] = 0; datalogflag[13] = 0; datalogflag[14] = 0;
			datalogflag[15] = 0; datalogflag[16] = 0; datalogflag[17] = 0; datalogflag[18] = 0; datalogflag[19] = 0;
			datalogflag[20] = 0; datalogflag[21] = 0; */datalogflag[22] = 0; datalogflag[23] = 0;
		}
		}
		else
		{
			gunstatus_display = 10;
			if(session_end_reason[0] == 30)
				session_end_reason[0] = 10;
			if(!datalogflag[13])
			{
//				if(0 == GPIO_PinRead(GPIO2, 27))
//					GPIO_PinWrite(GPIO2, 27, 1);
//				if(0 == GPIO_PinRead(GPIO2, 28))
//					GPIO_PinWrite(GPIO2, 28, 1);
				type_of_data = FAULT; connector = 0; start_stop = STOP; reason = RECTIFIERFAULT1; TRID = 0; meterval = 0; cost = 0; soc = 0;
//				if(SDCARD_enable_flag)
					DATA_LOG();
				/*datalogflag[0] = 0; datalogflag[1] = 0; datalogflag[2] = 0; datalogflag[3] = 0; datalogflag[4] = 0;
				datalogflag[5] = 0; datalogflag[6] = 0; datalogflag[7] = 0; datalogflag[8] = 0; datalogflag[9] = 0;
				datalogflag[10] = 0; datalogflag[11] = 0; datalogflag[12] = 0; */datalogflag[13] = 1; /*datalogflag[14] = 0;
				datalogflag[15] = 0; datalogflag[16] = 0; datalogflag[17] = 0; datalogflag[18] = 0; datalogflag[19] = 0;
				datalogflag[20] = 0; datalogflag[21] = 0;*/ datalogflag[22] = 0; /*datalogflag[23] = 0;*/
			}
		}
	}
	else
	{
		if(datalogflag[11])
			datalogflag[11] = 0;
		if(datalogflag[13])
			datalogflag[13] = 0;
	}
	if(acmetercommfailure || dc2metercommfailure || (!CheckGunWiseModuleWorking(2) && (pluggedIN2 || ACCONTACTORFIRSTTIMEON) && rectifier_fault_detect_on))
	{
		if(dc2metercommfailure)
		{
//		if(0 == GPIO_PinRead(GPIO2, 28))
//			GPIO_PinWrite(GPIO2, 28, 1);
//		gunstatus2_display = 8;
		gunstatus2_display = 7;
		if(session_end_reason[1] == 30)
			session_end_reason[1] = 7;
		if(!datalogflag[12])
		{
			type_of_data = FAULT; connector = 0; start_stop = STOP; reason = DC2METERCOMMERROR; TRID = 0; meterval = 0; cost = 0; soc = 0;
//			if(SDCARD_enable_flag)
				DATA_LOG();
			/*datalogflag[0] = 0; datalogflag[1] = 0; datalogflag[2] = 0; datalogflag[3] = 0; datalogflag[4] = 0;
			datalogflag[5] = 0; datalogflag[6] = 0; datalogflag[7] = 0; datalogflag[8] = 0; datalogflag[9] = 0;
			datalogflag[10] = 0; datalogflag[11] = 0; */datalogflag[12] = 1; /*datalogflag[13] = 0; datalogflag[14] = 0;
			datalogflag[15] = 0; datalogflag[16] = 0; datalogflag[17] = 0; datalogflag[18] = 0; datalogflag[19] = 0;
			datalogflag[20] = 0; datalogflag[21] = 0; datalogflag[22] = 0; */datalogflag[23] = 0;
		}
		}
		else if(acmetercommfailure)
		{
//		if(0 == GPIO_PinRead(GPIO2, 28))
//			GPIO_PinWrite(GPIO2, 28, 1);
//		gunstatus2_display = 8;
		gunstatus_display = 7;
		gunstatus2_display = 7;
		if(session_end_reason[0] == 30)
			session_end_reason[0] = 7;
		if(session_end_reason[1] == 30)
			session_end_reason[1] = 7;
		if(!datalogflag[12])
		{
			type_of_data = FAULT; connector = 0; start_stop = STOP; reason = METERCOMMERROR; TRID = 0; meterval = 0; cost = 0; soc = 0;
//			if(SDCARD_enable_flag)
				DATA_LOG();
			/*datalogflag[0] = 0; datalogflag[1] = 0; datalogflag[2] = 0; datalogflag[3] = 0; datalogflag[4] = 0;
			datalogflag[5] = 0; datalogflag[6] = 0; datalogflag[7] = 0; datalogflag[8] = 0; datalogflag[9] = 0;
			datalogflag[10] = 0; datalogflag[11] = 0; */datalogflag[12] = 1; /*datalogflag[13] = 0; datalogflag[14] = 0;
			datalogflag[15] = 0; datalogflag[16] = 0; datalogflag[17] = 0; datalogflag[18] = 0; datalogflag[19] = 0;
			datalogflag[20] = 0; datalogflag[21] = 0; */datalogflag[22] = 0; datalogflag[23] = 0;
		}
		}
		else
		{
//			gunstatus_display = 10;
			gunstatus2_display = 10;
			if(session_end_reason[1] == 30)
				session_end_reason[1] = 10;
			if(!datalogflag[13])
			{
//				if(0 == GPIO_PinRead(GPIO2, 27))
//					GPIO_PinWrite(GPIO2, 27, 1);
//				if(0 == GPIO_PinRead(GPIO2, 28))
//					GPIO_PinWrite(GPIO2, 28, 1);
				type_of_data = FAULT; connector = 0; start_stop = STOP; reason = RECTIFIERFAULT2; TRID = 0; meterval = 0; cost = 0; soc = 0;
//				if(SDCARD_enable_flag)
					DATA_LOG();
				/*datalogflag[0] = 0; datalogflag[1] = 0; datalogflag[2] = 0; datalogflag[3] = 0; datalogflag[4] = 0;
				datalogflag[5] = 0; datalogflag[6] = 0; datalogflag[7] = 0; datalogflag[8] = 0; datalogflag[9] = 0;
				datalogflag[10] = 0; datalogflag[11] = 0; datalogflag[12] = 0; */datalogflag[13] = 1; /*datalogflag[14] = 0;
				datalogflag[15] = 0; datalogflag[16] = 0; datalogflag[17] = 0; datalogflag[18] = 0; datalogflag[19] = 0;
				datalogflag[20] = 0; datalogflag[21] = 0;*/ /*datalogflag[22] = 0;*/ datalogflag[23] = 0;
			}
		}
	}
	else
	{
		if(datalogflag[12])
			datalogflag[12] = 0;
		if(datalogflag[13])
			datalogflag[13] = 0;
	}
//	if((PEMcommflag[0] && PEMcommflag[1]) || (readalarmstatus[0]!=0x00000000 && readalarmstatus[0]!=0x00400000 && PowerLimitfaultDisable(0, 1) && moduleFaultflag[0] == 1 && readalarmstatus[1]!=0x00000000 && readalarmstatus[1]!=0x00400000 && PowerLimitfaultDisable(1, 1) && moduleFaultflag[1] == 1))
//	{
	if(!CheckGunWiseModuleWorking(1) && !CheckGunWiseModuleWorking(2) && rectifier_fault_detect_on)
	{
//		gunstatus_display = 6;
//		gunstatus2_display = 6;
		if((pluggedIN || pluggedIN2 || ACCONTACTORFIRSTTIMEON) && rectifier_fault_detect_on)
		{
			gunstatus_display = 10;
			gunstatus2_display = 10;
			if(session_end_reason[0] == 30)
				session_end_reason[0] = 10;
			if(session_end_reason[1] == 30)
				session_end_reason[1] = 10;
			if(!datalogflag[13])
			{
//				if(0 == GPIO_PinRead(GPIO2, 27))
//					GPIO_PinWrite(GPIO2, 27, 1);
//				if(0 == GPIO_PinRead(GPIO2, 28))
//					GPIO_PinWrite(GPIO2, 28, 1);
				type_of_data = FAULT; connector = 0; start_stop = STOP; reason = RECTIFIERFAULT; TRID = 0; meterval = 0; cost = 0; soc = 0;
//				if(SDCARD_enable_flag)
					DATA_LOG();
				/*datalogflag[0] = 0; datalogflag[1] = 0; datalogflag[2] = 0; datalogflag[3] = 0; datalogflag[4] = 0;
				datalogflag[5] = 0; datalogflag[6] = 0; datalogflag[7] = 0; datalogflag[8] = 0; datalogflag[9] = 0;
				datalogflag[10] = 0; datalogflag[11] = 0; datalogflag[12] = 0; */datalogflag[13] = 1; /*datalogflag[14] = 0;
				datalogflag[15] = 0; datalogflag[16] = 0; datalogflag[17] = 0; datalogflag[18] = 0; datalogflag[19] = 0;
				datalogflag[20] = 0; datalogflag[21] = 0;*/ datalogflag[22] = 0; datalogflag[23] = 0;
			}
		}
		PEMcommfailure = 1;
//		if(allowratereset)
//		{
//			rateresetcounter++;
//			if(rateresetcounter>7)
//			{
//				ratesetflag = 0;
//				rateresetcounter=0;
//				allowratereset=0;
//			}
//		}
	}
	else
	{
		datalogflag[13] = 0;
		PEMCommRecoveredFlag=0;
		PEMcommfailure = 0;
//		allowratereset=0;
//		rateresetcounter=0;
	}
	if(!CheckGunWiseModuleWorking(1) && rectifier_fault_detect_on)
	{
		if((pluggedIN || ACCONTACTORFIRSTTIMEON) && rectifier_fault_detect_on)
		{
			gunstatus_display = 10;
			if(session_end_reason[0] == 30)
				session_end_reason[0] = 10;
//			gunstatus2_display = 10;
//			if(!datalogflag[13])
//			{
//				if(0 == GPIO_PinRead(GPIO2, 27))
//					GPIO_PinWrite(GPIO2, 27, 1);
//				if(0 == GPIO_PinRead(GPIO2, 28))
//					GPIO_PinWrite(GPIO2, 28, 1);
//				type_of_data = FAULT; connector = 0; start_stop = STOP; reason = RECTIFIERFAULT; TRID = 0; meterval = 0; cost = 0; soc = 0;
////				if(SDCARD_enable_flag)
//					DATA_LOG();
//				/*datalogflag[0] = 0; datalogflag[1] = 0; datalogflag[2] = 0; datalogflag[3] = 0; datalogflag[4] = 0;
//				datalogflag[5] = 0; datalogflag[6] = 0; datalogflag[7] = 0; datalogflag[8] = 0; datalogflag[9] = 0;
//				datalogflag[10] = 0; datalogflag[11] = 0; datalogflag[12] = 0; */datalogflag[13] = 1; /*datalogflag[14] = 0;
//				datalogflag[15] = 0; datalogflag[16] = 0; datalogflag[17] = 0; datalogflag[18] = 0; datalogflag[19] = 0;
//				datalogflag[20] = 0; datalogflag[21] = 0;*/ datalogflag[22] = 0; datalogflag[23] = 0;
//			}
		}
	}
	else
	{

	}
	if(!CheckGunWiseModuleWorking(2) && rectifier_fault_detect_on)
	{
		if((pluggedIN2 || ACCONTACTORFIRSTTIMEON) && rectifier_fault_detect_on)
		{
			gunstatus2_display = 10;
			if(session_end_reason[1] == 30)
				session_end_reason[1] = 10;
//			gunstatus2_display = 10;
//			if(!datalogflag[13])
//			{
//				if(0 == GPIO_PinRead(GPIO2, 27))
//					GPIO_PinWrite(GPIO2, 27, 1);
//				if(0 == GPIO_PinRead(GPIO2, 28))
//					GPIO_PinWrite(GPIO2, 28, 1);
//				type_of_data = FAULT; connector = 0; start_stop = STOP; reason = RECTIFIERFAULT; TRID = 0; meterval = 0; cost = 0; soc = 0;
////				if(SDCARD_enable_flag)
//					DATA_LOG();
//				/*datalogflag[0] = 0; datalogflag[1] = 0; datalogflag[2] = 0; datalogflag[3] = 0; datalogflag[4] = 0;
//				datalogflag[5] = 0; datalogflag[6] = 0; datalogflag[7] = 0; datalogflag[8] = 0; datalogflag[9] = 0;
//				datalogflag[10] = 0; datalogflag[11] = 0; datalogflag[12] = 0; */datalogflag[13] = 1; /*datalogflag[14] = 0;
//				datalogflag[15] = 0; datalogflag[16] = 0; datalogflag[17] = 0; datalogflag[18] = 0; datalogflag[19] = 0;
//				datalogflag[20] = 0; datalogflag[21] = 0;*/ datalogflag[22] = 0; datalogflag[23] = 0;
//			}
		}
	}
	else
	{

	}
	if(plc_failure==1 && 0 != GPIO_PinRead(GPIO2, 24U) && !waiting_time_check_plc_comm[0]/* && ACCONTACTORFIRSTTIMEON && chargeinfo.ControlPilotState>=0 && chargeinfo.ControlPilotState<=3 && gunstatus_display!=6*/)
	{
//		gunstatus_display = 7;
		gunstatus_display = 9;
		if(session_end_reason[0] == 30)
			session_end_reason[0] = 9;
		if(!datalogflag[14])
		{
//			if(0 == GPIO_PinRead(GPIO2, 27))
//				GPIO_PinWrite(GPIO2, 27, 1);
			type_of_data = FAULT; connector = 0; start_stop = STOP; reason = PLC1FAULT; TRID = 0; meterval = 0; cost = 0; soc = 0;
//			if(SDCARD_enable_flag)
				DATA_LOG();
			/*datalogflag[0] = 0; datalogflag[1] = 0; datalogflag[2] = 0; datalogflag[3] = 0; datalogflag[4] = 0;
			datalogflag[5] = 0; datalogflag[6] = 0; datalogflag[7] = 0; datalogflag[8] = 0; datalogflag[9] = 0;
			datalogflag[10] = 0; datalogflag[11] = 0; datalogflag[12] = 0; datalogflag[13] = 0; */datalogflag[14] = 1;
			/*datalogflag[15] = 0; datalogflag[16] = 0; datalogflag[17] = 0; datalogflag[18] = 0; datalogflag[19] = 0;
			datalogflag[20] = 0; datalogflag[21] = 0;*/ datalogflag[22] = 0; /*datalogflag[23] = 0;*/
		}
	}
	else
	{
		datalogflag[14] = 0;
	}
	if(plc2_failure==1 && 0 != GPIO_PinRead(GPIO2, 26U) && !waiting_time_check_plc_comm[1]/* && ACCONTACTORFIRSTTIMEON && chargeinfo_1.ControlPilotState_1>=0 && chargeinfo_1.ControlPilotState_1<=3 && gunstatus2_display!=6*/)
	{
//		gunstatus2_display = 7;
		gunstatus2_display = 9;
		if(session_end_reason[1] == 30)
			session_end_reason[1] = 9;
		if(!datalogflag[15])
		{
//			if(0 == GPIO_PinRead(GPIO2, 28))
//				GPIO_PinWrite(GPIO2, 28, 1);
			type_of_data = FAULT; connector = 0; start_stop = STOP; reason = PLC2FAULT; TRID = 0; meterval = 0; cost = 0; soc = 0;
//			if(SDCARD_enable_flag)
				DATA_LOG();
			/*datalogflag[0] = 0; datalogflag[1] = 0; datalogflag[2] = 0; datalogflag[3] = 0; datalogflag[4] = 0;
			datalogflag[5] = 0; datalogflag[6] = 0; datalogflag[7] = 0; datalogflag[8] = 0; datalogflag[9] = 0;
			datalogflag[10] = 0; datalogflag[11] = 0; datalogflag[12] = 0; datalogflag[13] = 0; datalogflag[14] = 0;*/
			datalogflag[15] = 1; /*datalogflag[16] = 0; datalogflag[17] = 0; datalogflag[18] = 0; datalogflag[19] = 0;
			datalogflag[20] = 0; datalogflag[21] = 0; datalogflag[22] = 0; */datalogflag[23] = 0;
		}
	}
	else
	{
		datalogflag[15] = 0;
	}
	if(plc1_vehicle_error)
	{
//		gunstatus_display = 12;
		gunstatus_display = 26;
		if(session_end_reason[0] == 30)
			session_end_reason[0] = 26;
		if(!datalogflag[4])
		{
//			if(0 == GPIO_PinRead(GPIO2, 27))
//				GPIO_PinWrite(GPIO2, 27, 1);
			type_of_data = FAULT; connector = 0; start_stop = STOP; reason = VEHICLE1ERROR; TRID = 0; meterval = 0; cost = 0; soc = 0;
//			if(SDCARD_enable_flag)
				DATA_LOG();
			/*datalogflag[0] = 0; datalogflag[1] = 0; datalogflag[2] = 0; datalogflag[3] = 0;*/ datalogflag[4] = 1;
			/*datalogflag[5] = 0; datalogflag[6] = 0; datalogflag[7] = 0; datalogflag[8] = 0; datalogflag[9] = 0;
			/*datalogflag[10] = 0; datalogflag[11] = 0; datalogflag[12] = 0; datalogflag[13] = 0; datalogflag[14] = 0;
			/*datalogflag[15] = 0; datalogflag[16] = 0; datalogflag[17] = 0; datalogflag[18] = 0; datalogflag[19] = 0;
			datalogflag[20] = 0; datalogflag[21] = 0; */datalogflag[22] = 0; /*datalogflag[23] = 0;*/
		}
	}
	else
	{
		datalogflag[4] = 0;
	}
	if(plc2_vehicle_error)
	{
//		gunstatus2_display = 12;
		gunstatus2_display = 26;
		if(session_end_reason[1] == 30)
			session_end_reason[1] = 26;
		if(!datalogflag[5])
		{
			type_of_data = FAULT; connector = 0; start_stop = STOP; reason = VEHICLE2ERROR; TRID = 0; meterval = 0; cost = 0; soc = 0;
//			if(SDCARD_enable_flag)
				DATA_LOG();
			/*datalogflag[0] = 0; datalogflag[1] = 0; datalogflag[2] = 0; datalogflag[3] = 0; datalogflag[4] = 0;*/
			datalogflag[5] = 1; /*datalogflag[6] = 0; datalogflag[7] = 0; datalogflag[8] = 0; datalogflag[9] = 0;
			datalogflag[10] = 0; datalogflag[11] = 0; datalogflag[12] = 0; datalogflag[13] = 0; datalogflag[14] = 0;
			datalogflag[15] = 0; datalogflag[16] = 0; datalogflag[17] = 0; datalogflag[18] = 0; datalogflag[19] = 0;
			datalogflag[20] = 0; datalogflag[21] = 0; datalogflag[22] = 0; */datalogflag[23] = 0;
		}
	}
	else
	{
		datalogflag[5] = 0;
	}
	if(overtemp[0])
	{
//		gunstatus_display = 11;
				gunstatus_display = 15;
				if(session_end_reason[0] == 30)
					session_end_reason[0] = 15;
				if(!datalogflag[16])
				{
//					if(0 == GPIO_PinRead(GPIO2, 27))
//						GPIO_PinWrite(GPIO2, 27, 1);
					type_of_data = FAULT; connector = 0; start_stop = STOP; reason = OVERTEMPERATURE1; TRID = 0; meterval = 0; cost = 0; soc = 0;
//					if(SDCARD_enable_flag)
						DATA_LOG();
					/*datalogflag[0] = 0; datalogflag[1] = 0; datalogflag[2] = 0; datalogflag[3] = 0; datalogflag[4] = 0;
					datalogflag[5] = 0; datalogflag[6] = 0; datalogflag[7] = 0; datalogflag[8] = 0; datalogflag[9] = 0;
					datalogflag[10] = 0; datalogflag[11] = 0; datalogflag[12] = 0; datalogflag[13] = 0; datalogflag[14] = 0;
					datalogflag[15] = 0; */datalogflag[16] = 1; /*datalogflag[17] = 0; datalogflag[18] = 0; datalogflag[19] = 0;
					datalogflag[20] = 0; datalogflag[21] = 0;*/ datalogflag[22] = 0; /*datalogflag[23] = 0;*/
				}
	}
	else
	{
		datalogflag[16] = 0;
	}
	if(overtemp[1])
	{
		gunstatus2_display = 15;
		if(session_end_reason[1] == 30)
			session_end_reason[1] = 15;
		if(!datalogflag[17])
		{
//			if(0 == GPIO_PinRead(GPIO2, 28))
//				GPIO_PinWrite(GPIO2, 28, 1);
			type_of_data = FAULT; connector = 0; start_stop = STOP; reason = OVERTEMPERATURE2; TRID = 0; meterval = 0; cost = 0; soc = 0;
//			if(SDCARD_enable_flag)
				DATA_LOG();
			/*datalogflag[0] = 0; datalogflag[1] = 0; datalogflag[2] = 0; datalogflag[3] = 0; datalogflag[4] = 0;
			datalogflag[5] = 0; datalogflag[6] = 0; datalogflag[7] = 0; datalogflag[8] = 0; datalogflag[9] = 0;
			datalogflag[10] = 0; datalogflag[11] = 0; datalogflag[12] = 0; datalogflag[13] = 0; datalogflag[14] = 0;
			datalogflag[15] = 0; datalogflag[16] = 0; */datalogflag[17] = 1; /*datalogflag[18] = 0; datalogflag[19] = 0;
			datalogflag[20] = 0; datalogflag[21] = 0; datalogflag[22] = 0; */datalogflag[23] = 0;
		}
	}
	else
	{
		datalogflag[17] = 0;
	}
	if(acovervoltageflag)
	{
//		gunstatus_display = 4;
//		gunstatus2_display = 4;
				gunstatus_display = 21;
				gunstatus2_display = 21;
				if(session_end_reason[0] == 30)
					session_end_reason[0] = 21;
				if(session_end_reason[1] == 30)
					session_end_reason[1] = 21;
				if(!datalogflag[18])
				{
//					if(0 == GPIO_PinRead(GPIO2, 27))
//						GPIO_PinWrite(GPIO2, 27, 1);
//					if(0 == GPIO_PinRead(GPIO2, 28))
//						GPIO_PinWrite(GPIO2, 28, 1);
					type_of_data = FAULT; connector = 0; start_stop = STOP; reason = OVERVOLTAGEAC; TRID = 0; meterval = 0; cost = 0; soc = 0;
//					if(SDCARD_enable_flag)
						DATA_LOG();
					/*datalogflag[0] = 0; datalogflag[1] = 0; datalogflag[2] = 0; datalogflag[3] = 0; datalogflag[4] = 0;
					datalogflag[5] = 0; datalogflag[6] = 0; datalogflag[7] = 0; datalogflag[8] = 0; datalogflag[9] = 0;
					datalogflag[10] = 0; datalogflag[11] = 0; datalogflag[12] = 0; datalogflag[13] = 0; datalogflag[14] = 0;
					datalogflag[15] = 0; datalogflag[16] = 0; datalogflag[17] = 0; */datalogflag[18] = 1; /*datalogflag[19] = 0;
					datalogflag[20] = 0; datalogflag[21] = 0; */datalogflag[22] = 0; datalogflag[23] = 0;
				}
	}
	else
	{
		datalogflag[18] = 0;
	}
	if(acundervoltageflag || undervoltage_hmidisplay[0] || undervoltage_hmidisplay[1])
	{
//		gunstatus_display = 3;
//		gunstatus2_display = 3;
		if(undervoltage_hmidisplay[0] || acundervoltageflag)
		{
			gunstatus_display = 20;
			if(session_end_reason[0] == 30)
				session_end_reason[0] = 20;
		}
		if(undervoltage_hmidisplay[1] || acundervoltageflag)
		{
			gunstatus2_display = 20;
			if(session_end_reason[1] == 30)
				session_end_reason[1] = 20;
		}
		if(!datalogflag[19] && acundervoltageflag)
		{
//			if(0 == GPIO_PinRead(GPIO2, 27))
//				GPIO_PinWrite(GPIO2, 27, 1);
//			if(0 == GPIO_PinRead(GPIO2, 28))
//				GPIO_PinWrite(GPIO2, 28, 1);
			type_of_data = FAULT; connector = 0; start_stop = STOP; reason = UNDERVOLTAGEAC; TRID = 0; meterval = 0; cost = 0; soc = 0;
//			if(SDCARD_enable_flag)
				DATA_LOG();
			/*datalogflag[0] = 0; datalogflag[1] = 0; datalogflag[2] = 0; datalogflag[3] = 0; datalogflag[4] = 0;
			datalogflag[5] = 0; datalogflag[6] = 0; datalogflag[7] = 0; datalogflag[8] = 0; datalogflag[9] = 0;
			datalogflag[10] = 0; datalogflag[11] = 0; datalogflag[12] = 0; datalogflag[13] = 0; datalogflag[14] = 0;
			datalogflag[15] = 0; datalogflag[16] = 0; datalogflag[17] = 0; datalogflag[18] = 0; */datalogflag[19] = 1;
			/*datalogflag[20] = 0; datalogflag[21] = 0; */datalogflag[22] = 0; datalogflag[23] = 0;
		}
	}
	else
	{
		datalogflag[19] = 0;
	}
	if(overcurrent_hmidisplay[0] == 1)
	{
		gunstatus_display = 22;
		if(session_end_reason[0] == 30)
			session_end_reason[0] = 22;
		if(!datalogflag[20])
		{
//			if(0 == GPIO_PinRead(GPIO2, 27))
//				GPIO_PinWrite(GPIO2, 27, 1);
			type_of_data = FAULT; connector = 0; start_stop = STOP; reason = OVERCURRENTDC1; TRID = 0; meterval = 0; cost = 0; soc = 0;
//			if(SDCARD_enable_flag)
				DATA_LOG();
			/*datalogflag[0] = 0; datalogflag[1] = 0; datalogflag[2] = 0; datalogflag[3] = 0; datalogflag[4] = 0;
			datalogflag[5] = 0; datalogflag[6] = 0; datalogflag[7] = 0; datalogflag[8] = 0; datalogflag[9] = 0;
			datalogflag[10] = 0; datalogflag[11] = 0; datalogflag[12] = 0; datalogflag[13] = 0; datalogflag[14] = 0;
			datalogflag[15] = 0; datalogflag[16] = 0; datalogflag[17] = 0; datalogflag[18] = 0; datalogflag[19] = 0;*/
			datalogflag[20] = 1; /*datalogflag[21] = 0; */datalogflag[22] = 0; /*datalogflag[23] = 0;*/
		}
	}
	else
	{
		datalogflag[20] = 0;
	}
	if(overcurrent_hmidisplay[1] == 1)
	{
		gunstatus2_display = 22;
		if(session_end_reason[1] == 30)
			session_end_reason[1] = 22;
		if(!datalogflag[21])
		{
//			if(0 == GPIO_PinRead(GPIO2, 28))
//				GPIO_PinWrite(GPIO2, 28, 1);
			type_of_data = FAULT; connector = 0; start_stop = STOP; reason = OVERCURRENTDC2; TRID = 0; meterval = 0; cost = 0; soc = 0;
//			if(SDCARD_enable_flag)
				DATA_LOG();
			/*datalogflag[0] = 0; datalogflag[1] = 0; datalogflag[2] = 0; datalogflag[3] = 0; datalogflag[4] = 0;
			datalogflag[5] = 0; datalogflag[6] = 0; datalogflag[7] = 0; datalogflag[8] = 0; datalogflag[9] = 0;
			datalogflag[10] = 0; datalogflag[11] = 0; datalogflag[12] = 0; datalogflag[13] = 0; datalogflag[14] = 0;
			datalogflag[15] = 0; datalogflag[16] = 0; datalogflag[17] = 0; datalogflag[18] = 0; datalogflag[19] = 0;
			datalogflag[20] = 0; */datalogflag[21] = 1; /*datalogflag[22] = 0; */datalogflag[23] = 0;
		}
	}
	else
	{
		datalogflag[21] = 0;
	}
	if(GPIO_PinRead(GPIO2, 0U))
	{
//		gunstatus_display = 2;
//		gunstatus2_display = 2;
		gunstatus_display = 11;
		gunstatus2_display = 11;
		if(session_end_reason[0] == 30)
			session_end_reason[0] = 11;
		if(session_end_reason[1] == 30)
			session_end_reason[1] = 11;
		if(!datalogflag[6])
		{
//			if(0 == GPIO_PinRead(GPIO2, 27))
//				GPIO_PinWrite(GPIO2, 27, 1);
//			if(0 == GPIO_PinRead(GPIO2, 28))
//				GPIO_PinWrite(GPIO2, 28, 1);
			type_of_data = FAULT; connector = 0; start_stop = STOP; reason = EMERGENCY; TRID = 0; meterval = 0; cost = 0; soc = 0;
//			if(SDCARD_enable_flag)
				DATA_LOG();
			/*datalogflag[0] = 0; datalogflag[1] = 0; datalogflag[2] = 0; datalogflag[3] = 0; datalogflag[4] = 0;
			datalogflag[5] = 0; */datalogflag[6] = 1; /*datalogflag[7] = 0; datalogflag[8] = 0; datalogflag[9] = 0;
			datalogflag[10] = 0; datalogflag[11] = 0; datalogflag[12] = 0; datalogflag[13] = 0; datalogflag[14] = 0;
			datalogflag[15] = 0; datalogflag[16] = 0; datalogflag[17] = 0; datalogflag[18] = 0; datalogflag[19] = 0;
			datalogflag[20] = 0; datalogflag[21] = 0;*/datalogflag[22] = 0; datalogflag[23] = 0;
		}
	}
	else
	{
		datalogflag[6] = 0;
	}
	if(GPIO_PinRead(GPIO2, 2U))
	{
//		gunstatus_display = 15;
//		gunstatus2_display = 15;
		gunstatus_display = 18;
		gunstatus2_display = 18;
		if(session_end_reason[0] == 30)
			session_end_reason[0] = 18;
		if(session_end_reason[1] == 30)
			session_end_reason[1] = 18;
		if(!datalogflag[8])
		{
//			if(0 == GPIO_PinRead(GPIO2, 27))
//				GPIO_PinWrite(GPIO2, 27, 1);
//			if(0 == GPIO_PinRead(GPIO2, 28))
//				GPIO_PinWrite(GPIO2, 28, 1);
			type_of_data = FAULT; connector = 0; start_stop = STOP; reason = EARTHFAULT; TRID = 0; meterval = 0; cost = 0; soc = 0;
//			if(SDCARD_enable_flag)
				DATA_LOG();
			/*datalogflag[0] = 0; datalogflag[1] = 0; datalogflag[2] = 0; datalogflag[3] = 0; datalogflag[4] = 0;
			datalogflag[5] = 0; datalogflag[6] = 0; datalogflag[7] = 0; */datalogflag[8] = 1; /*datalogflag[9] = 0;
			datalogflag[10] = 0; datalogflag[11] = 0; datalogflag[12] = 0; datalogflag[13] = 0; datalogflag[14] = 0;
			datalogflag[15] = 0; datalogflag[16] = 0; datalogflag[17] = 0; datalogflag[18] = 0; datalogflag[19] = 0;
			datalogflag[20] = 0; datalogflag[21] = 0;*/datalogflag[22] = 0; datalogflag[23] = 0;
		}
	}
	else
	{
		datalogflag[8] = 0;
	}
	if(GPIO_PinRead(GPIO2, 27U))
	{
//		gunstatus_display = 15;
//		gunstatus2_display = 15;
		gunstatus_display = 13;
		gunstatus2_display = 13;
		if(session_end_reason[0] == 30)
			session_end_reason[0] = 13;
		if(session_end_reason[1] == 30)
			session_end_reason[1] = 13;
//		if(!datalogflag[8])
//		{
////			if(0 == GPIO_PinRead(GPIO2, 27))
////				GPIO_PinWrite(GPIO2, 27, 1);
////			if(0 == GPIO_PinRead(GPIO2, 28))
////				GPIO_PinWrite(GPIO2, 28, 1);
//			type_of_data = FAULT; connector = 0; start_stop = STOP; reason = EARTHFAULT; TRID = 0; meterval = 0; cost = 0; soc = 0;
////			if(SDCARD_enable_flag)
//				DATA_LOG();
//			/*datalogflag[0] = 0; datalogflag[1] = 0; datalogflag[2] = 0; datalogflag[3] = 0; datalogflag[4] = 0;
//			datalogflag[5] = 0; datalogflag[6] = 0; datalogflag[7] = 0; */datalogflag[8] = 1; /*datalogflag[9] = 0;
//			datalogflag[10] = 0; datalogflag[11] = 0; datalogflag[12] = 0; datalogflag[13] = 0; datalogflag[14] = 0;
//			datalogflag[15] = 0; datalogflag[16] = 0; datalogflag[17] = 0; datalogflag[18] = 0; datalogflag[19] = 0;
//			datalogflag[20] = 0; datalogflag[21] = 0;*/datalogflag[22] = 0; datalogflag[23] = 0;
//		}
	}
	else
	{
//		datalogflag[8] = 0;
	}
	if(GPIO_PinRead(GPIO2, 1U))
	{
//		gunstatus_display = 9;
//		gunstatus2_display = 9;
		no_powerloss_flag = 1;
				gunstatus_display = 19;
				gunstatus2_display = 19;
				if((session_end_reason[0] == 30 || session_end_reason[0] == 18) && chargeinfo.StateMachineState >=6 && chargeinfo.StateMachineState <= 12)
					session_end_reason[0] = 19;
				if((session_end_reason[1] == 30 || session_end_reason[1] == 18) && chargeinfo_1.StateMachineState_1 >=6 && chargeinfo_1.StateMachineState_1 <= 12)
					session_end_reason[1] = 19;
				if(!datalogflag[7])
				{
//					if(0 == GPIO_PinRead(GPIO2, 27))
//						GPIO_PinWrite(GPIO2, 27, 1);
//					if(0 == GPIO_PinRead(GPIO2, 28))
//						GPIO_PinWrite(GPIO2, 28, 1);
					type_of_data = FAULT; connector = 0; start_stop = STOP; reason = DOORSWITCH; TRID = 0; meterval = 0; cost = 0; soc = 0;
//					if(SDCARD_enable_flag)
						DATA_LOG();
					/*datalogflag[0] = 0; datalogflag[1] = 0; datalogflag[2] = 0; datalogflag[3] = 0; datalogflag[4] = 0;
					datalogflag[5] = 0; datalogflag[6] = 0; */datalogflag[7] = 1; /*datalogflag[8] = 0; datalogflag[9] = 0;
					datalogflag[10] = 0; datalogflag[11] = 0; datalogflag[12] = 0; datalogflag[13] = 0; datalogflag[14] = 0;
					datalogflag[15] = 0; datalogflag[16] = 0; datalogflag[17] = 0; datalogflag[18] = 0; datalogflag[19] = 0;
					datalogflag[20] = 0; datalogflag[21] = 0;*/datalogflag[22] = 0; datalogflag[23] = 0;
				}
	}
	else
	{
		datalogflag[7] = 0;
		if(no_powerloss_flag)
		{
			waiting_time_check_plc_comm[0] = true;
			waiting_time_check_plc_comm[1] = true;
			no_powerloss_flag = 0;
		}
	}
	if(GPIO_PinRead(GPIO2, 3U))
	{
//		gunstatus_display = 10;
		gunstatus_display = 14;
		if(session_end_reason[0] == 30)
			session_end_reason[0] = 14;
		if(!datalogflag[9])
		{
//			if(0 == GPIO_PinRead(GPIO2, 27))
//				GPIO_PinWrite(GPIO2, 27, 1);
			type_of_data = FAULT; connector = 0; start_stop = STOP; reason = IMD1FAULT; TRID = 0; meterval = 0; cost = 0; soc = 0;
//			if(SDCARD_enable_flag)
				DATA_LOG();
			/*datalogflag[0] = 0; datalogflag[1] = 0; datalogflag[2] = 0; datalogflag[3] = 0; datalogflag[4] = 0;
			datalogflag[5] = 0; datalogflag[6] = 0; datalogflag[7] = 0; datalogflag[8] = 0; */datalogflag[9] = 1;
			/*datalogflag[10] = 0; datalogflag[11] = 0; datalogflag[12] = 0; datalogflag[13] = 0; datalogflag[14] = 0;
			datalogflag[15] = 0; datalogflag[16] = 0; datalogflag[17] = 0; datalogflag[18] = 0; datalogflag[19] = 0;
			datalogflag[20] = 0; datalogflag[21] = 0;*/datalogflag[22] = 0; /*datalogflag[23] = 0;*/
		}
	}
	else
	{
		datalogflag[9] = 0;
	}
	if(GPIO_PinRead(GPIO2, 4U))
	{
//		gunstatus2_display = 10;
		gunstatus2_display = 14;
		if(session_end_reason[1] == 30)
			session_end_reason[1] = 14;
		if(!datalogflag[10])
		{
//			if(0 == GPIO_PinRead(GPIO2, 28))
//				GPIO_PinWrite(GPIO2, 28, 1);
			type_of_data = FAULT; connector = 0; start_stop = STOP; reason = IMD2FAULT; TRID = 0; meterval = 0; cost = 0; soc = 0;
//			if(SDCARD_enable_flag)
				DATA_LOG();
			/*datalogflag[0] = 0; datalogflag[1] = 0; datalogflag[2] = 0; datalogflag[3] = 0; datalogflag[4] = 0;
			datalogflag[5] = 0; datalogflag[6] = 0; datalogflag[7] = 0; datalogflag[8] = 0; datalogflag[9] = 0;*/
			datalogflag[10] = 1; /*datalogflag[11] = 0; datalogflag[12] = 0; datalogflag[13] = 0; datalogflag[14] = 0;
			datalogflag[15] = 0; datalogflag[16] = 0; datalogflag[17] = 0; datalogflag[18] = 0; datalogflag[19] = 0;
			datalogflag[20] = 0; datalogflag[21] = 0; datalogflag[22] = 0; */datalogflag[23] = 0;
		}
	}
	else
	{
		datalogflag[10] = 0;
	}
	if(gunstatus_display == 0 || gunstatus_display == 1 || gunstatus_display == 5 || gunstatus_display == 6)
	{
//		if(1 == GPIO_PinRead(GPIO2, 27))
//			GPIO_PinWrite(GPIO2, 27, 0);
		if(0 == GPIO_PinRead(GPIO2, 26) && AC_meter_make == 2)
			GPIO_PinWrite(GPIO2, 26, 1);
	}
	else
	{
		if(1 == GPIO_PinRead(GPIO2, 26) && AC_meter_make == 2)
			GPIO_PinWrite(GPIO2, 26, 0);
	}
	if(gunstatus2_display == 0 || gunstatus2_display == 1 || gunstatus2_display == 5 || gunstatus2_display == 6)
	{
//		if(1 == GPIO_PinRead(GPIO2, 28))
//			GPIO_PinWrite(GPIO2, 28, 0);
	}
	if(evsedcstatus.EVSEStatusCode == 0x01 && chargeinfo.StateMachineState != 0x06 && gunstatus_display == 0x01)
		gunstatus_display = 4;
	if(evsedcstatus_1.EVSEStatusCode_1 == 0x01 && chargeinfo_1.StateMachineState_1 != 0x06 && gunstatus2_display == 0x01)
		gunstatus2_display = 4;
	if(plc_state[0] == 1 && plc_status[1] == 1 && chargeinfo.StateMachineState == 0x00 && gunstatus_display < 7 && plcresetongunconnectionflag[0] && unplug_delay_display[0] == 1 && evsedcstatus.EVSEStatusCode != 1 && txn_status != 8 && txn_status != 12)
		gunstatus_display = 0;
	if(plc_state[1] == 1 && plc2_status[1] == 1 && chargeinfo_1.StateMachineState_1 == 0x00 && gunstatus2_display < 7 && plcresetongunconnectionflag[1] && unplug_delay_display[1] == 1 && evsedcstatus_1.EVSEStatusCode_1 != 1 && txn_status2 != 8 && txn_status2 != 12)
		gunstatus2_display = 0;
	if(txn_status == 13 || commissioning_flag == 1)
	{
		gunstatus_display = 23;
		if(session_end_reason[0] == 30)
			session_end_reason[0] = 23;
	}
	if(txn_status2 == 13 || commissioning_flag == 1)
	{
		gunstatus2_display = 23;
		if(session_end_reason[1] == 30)
			session_end_reason[1] = 23;
	}
	gun_status_indication(GUN1);
	gun_status_indication(GUN2);
}

void plcerrorcodedisplay()
{
	errorplc[0] = errorcodes_1.Category0_1 + errorcodes_1.Severity0_1*32 + errorcodes_1.Interface0_1*128 + errorcodes_1.ErrorCode0_1*256 + errorcodes_1.Category1_1*65536 + errorcodes_1.Severity1_1*2097152 + errorcodes_1.Interface1_1*8388608 + errorcodes_1.ErrorCode1_1*16777216;
	errorplc[1] = errorcodes_1.Category2_1 + errorcodes_1.Severity2_1*32 + errorcodes_1.Interface2_1*128 + errorcodes_1.ErrorCode2_1*256 + errorcodes_1.Category3_1*65536 + errorcodes_1.Severity3_1*2097152 + errorcodes_1.Interface3_1*8388608 + errorcodes_1.ErrorCode3_1*16777216;
	errorplc[2] = errorcodes.Category0 + errorcodes.Severity0*32 + errorcodes.Interface0*128 + errorcodes.ErrorCode0*256 + errorcodes.Category1*65536 + errorcodes.Severity1*2097152 + errorcodes.Interface1*8388608 + errorcodes.ErrorCode1*16777216;
	errorplc[3] = errorcodes.Category2 + errorcodes.Severity2*32 + errorcodes.Interface2*128 + errorcodes.ErrorCode2*256 + errorcodes.Category3*65536 + errorcodes.Severity3*2097152 + errorcodes.Interface3*8388608 + errorcodes.ErrorCode3*16777216;
	if(lasterrorplc[0]!=errorplc[0] || lasterrorplc[1]!=errorplc[1] || lasterrorplc[2]!=errorplc[2] || lasterrorplc[3]!=errorplc[3])
	{
		display_counter[9] = 0;
		if(lasterrorplc[0]!=errorplc[0])
		{
//			SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
			display("errorplc1[0]: \n\r", 15);
//			SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
			displaydecimaldata32bit(&errorplc[0], 1);
			display("\n\r", 2);
		}
		if(lasterrorplc[1]!=errorplc[1])
		{
//			SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
			display("errorplc1[1]: \n\r", 15);
//			SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
			displaydecimaldata32bit(&errorplc[1], 1);
			display("\n\r", 2);
		}
		if(lasterrorplc[2]!=errorplc[2])
		{
//			SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
			display("errorplc2[0]: \n\r", 15);
//			SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
			displaydecimaldata32bit(&errorplc[2], 1);
			display("\n\r", 2);
		}
		if(lasterrorplc[3]!=errorplc[3])
		{
//			SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
			display("errorplc2[1]: \n\r", 15);
//			SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
			displaydecimaldata32bit(&errorplc[3], 1);
			display("\n\r", 2);
		}
	}
	else
	{
		display_counter[9]++;
		if(display_counter[9]>12)
		{
			display_counter[9] = 0;
//			SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
			display("errorplc1[0]: \n\r", 15);
//			SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
			displaydecimaldata32bit(&errorplc[0], 1);
			display("\n\r", 2);
//			SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
			display("errorplc1[1]: \n\r", 15);
//			SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
			displaydecimaldata32bit(&errorplc[1], 1);
			display("\n\r", 2);
//			SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
			display("errorplc2[0]: \n\r", 15);
//			SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
			displaydecimaldata32bit(&errorplc[2], 1);
			display("\n\r", 2);
//			SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
			display("errorplc2[1]: \n\r", 15);
//			SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
			displaydecimaldata32bit(&errorplc[3], 1);
			display("\n\r", 2);
		}
	}
	lasterrorplc[0] = errorplc[0];
	lasterrorplc[1] = errorplc[1];
	lasterrorplc[2] = errorplc[2];
	lasterrorplc[3] = errorplc[3];
}

//void setCommSelection(uint8_t normal_comm_sequence, uint8_t updated_communication_sequence, uint8_t save_current_routine)
//{
//	if(/*pluggedIN || pluggedIN2 || */ACCONTACTORFIRSTTIMEON)
//	{
//		CommSelection = normal_comm_sequence;
//	}
//	else
//	{
//		CommSelection = updated_communication_sequence;
//		savecurrentroutine = save_current_routine;
//	}
//}

void offlinecharging()
{
	if(cms_status != cms_connected)
	{
		if(firsttimefault == 1 && (chargeinfo.ControlPilotState == 1 || chargeinfo.ControlPilotState == 2 || chargeinfo.ControlPilotState == 3))
		{
			if(gunstatus == 0 && (temp_rfid == rfidTagIDs[0] || temp_rfid == rfidTagIDs[1] || temp_rfid == rfidTagIDs[2] || temp_rfid == rfidTagIDs[3] || temp_rfid == rfidTagIDs[4] || temp_rfid == rfidTagIDs[5] || temp_rfid == rfidTagIDs[6] || temp_rfid == rfidTagIDs[7] || temp_rfid == rfidTagIDs[8] || temp_rfid == rfidTagIDs[9]) && gunselection == 1)
			{
//				rfid_gun_map[0] = temp_rfid;
//						LPUART_WriteBlocking(debuggingLPUART, "OCPP2\n", 6);
//						LPUART_WriteBlocking(debuggingLPUART, &evsedcstatus.EVSEStatusCode, 1);
				//				LPUART_WriteBlocking(debuggingLPUART, "OCPP\n", 5);
//										display("OCPP2\n\r", 7);
				//				LPUART_WriteBlocking(debuggingLPUART, &ocppreceiveddata[0], 9);
//						    	        displaydecimaldata((uint32_t*)&evsedcstatus.EVSEStatusCode, 1);
//						    	        display("\n\r", 2);
				if(evsedcstatus.EVSEStatusCode == 0x0c)
				{
					evsedcstatus.EVSEStatusCode = 0x01;
					charging_flag[0] = 1;
				}
		//    	    								rfid = false;
				if(!rfid_auth_flag_onetime_update)
				{
//					rfid_auth_flag = 1;
					rfid_auth_flag_onetime_update = 1;
				}
//						gunselection = 0;
				counter_ocpp = 0;
//										ResetUID();
		//    	    								LPUART_WriteBlocking(LPUART1_PERIPHERAL, "\nstart!\n", 8);	/*........7-Byte RFID.........*/
		//    	    								LPUART_WriteBlocking(LPUART1_PERIPHERAL, &uid.uidByte[0], 7);	/*........7-Byte RFID.........*/
			}
			else if((gunstatus == 1 || gunstatus == 2) && (temp_rfid == rfidTagIDs[0] || temp_rfid == rfidTagIDs[1] || temp_rfid == rfidTagIDs[2] || temp_rfid == rfidTagIDs[3] || temp_rfid == rfidTagIDs[4] || temp_rfid == rfidTagIDs[5] || temp_rfid == rfidTagIDs[6] || temp_rfid == rfidTagIDs[7] || temp_rfid == rfidTagIDs[8] || temp_rfid == rfidTagIDs[9]) && gunselection == 1)
			{
//				rfid_gun_map[0] = 0x00000000;
				temp_rfid = 0x00000000;
				display("\n\rstop charging offline...\n\r", 28);
				if(evsedcstatus.EVSEStatusCode == 0x01)
					evsedcstatus.EVSEStatusCode = 0x02;
				RFID_REMOTE_STOP_FLAG[0] = 1;
		//    	    								rfid = false;
				if(!rfid_auth_flag_onetime_update)
				{
//					rfid_auth_flag = 1;
					rfid_auth_flag_onetime_update = 1;
				}
//						gunselection = 0;
				counter_ocpp = 0;
//										ResetUID();
		//    	    								LPUART_WriteBlocking(LPUART1_PERIPHERAL, "\nstop!\n", 7);	/*........7-Byte RFID.........*/
		//    	    								LPUART_WriteBlocking(LPUART1_PERIPHERAL, &uid.uidByte[0], 7);	/*........7-Byte RFID.........*/
			}
		}
		if(firsttimefault2 == 1 && (chargeinfo_1.ControlPilotState_1 == 1 || chargeinfo_1.ControlPilotState_1 == 2 || chargeinfo_1.ControlPilotState_1 == 3))
		{
			if(gunstatus2 == 0 && (temp_rfid == rfidTagIDs[0] || temp_rfid == rfidTagIDs[1] || temp_rfid == rfidTagIDs[2] || temp_rfid == rfidTagIDs[3] || temp_rfid == rfidTagIDs[4] || temp_rfid == rfidTagIDs[5] || temp_rfid == rfidTagIDs[6] || temp_rfid == rfidTagIDs[7] || temp_rfid == rfidTagIDs[8] || temp_rfid == rfidTagIDs[9]) && gunselection == 2)
			{
//				rfid_gun_map[1] = temp_rfid;
				if(evsedcstatus_1.EVSEStatusCode_1 == 0x0c)
				{
					evsedcstatus_1.EVSEStatusCode_1 = 0x01;
					charging_flag[1] = 1;
					display("\n\rofflinecharging...\n\r", 22);
				}
		//    	    								rfid = false;
				if(!rfid_auth_flag_onetime_update2)
				{
//					rfid_auth_flag = 1;
					rfid_auth_flag_onetime_update2 = 1;
				}
//						gunselection = 0;
				counter_ocpp = 0;
//										ResetUID();
		//    	    								LPUART_WriteBlocking(LPUART1_PERIPHERAL, "\nstart!\n", 8);	/*........7-Byte RFID.........*/
		//    	    								LPUART_WriteBlocking(LPUART1_PERIPHERAL, &uid.uidByte[0], 7);	/*........7-Byte RFID.........*/
			}
			else if((gunstatus2 == 1 || gunstatus2 == 2) && (temp_rfid == rfidTagIDs[0] || temp_rfid == rfidTagIDs[1] || temp_rfid == rfidTagIDs[2] || temp_rfid == rfidTagIDs[3] || temp_rfid == rfidTagIDs[4] || temp_rfid == rfidTagIDs[5] || temp_rfid == rfidTagIDs[6] || temp_rfid == rfidTagIDs[7] || temp_rfid == rfidTagIDs[8] || temp_rfid == rfidTagIDs[9]) && gunselection == 2)
			{
//				rfid_gun_map[1] = 0x00000000;
				temp_rfid = 0x00000000;
				if(evsedcstatus_1.EVSEStatusCode_1 == 0x01)
					evsedcstatus_1.EVSEStatusCode_1 = 0x02;
				RFID_REMOTE_STOP_FLAG[1] = 1;
		//    	    								rfid = false;
				if(!rfid_auth_flag_onetime_update2)
				{
//					rfid_auth_flag = 1;
					rfid_auth_flag_onetime_update2 = 1;
				}
//						gunselection = 0;
				counter_ocpp = 0;
//										ResetUID();
		//    	    								LPUART_WriteBlocking(LPUART1_PERIPHERAL, "\nstop!\n", 7);	/*........7-Byte RFID.........*/
		//    	    								LPUART_WriteBlocking(LPUART1_PERIPHERAL, &uid.uidByte[0], 7);	/*........7-Byte RFID.........*/
			}
		}
	}
}

void RFID_RESET_CONDITION_CHECK()
{
	if(plug_n_play && gunselection == 1)
							{
								ResetUID();
								if(rfid_auth_flag == 4)
									rfid_auth_flag = 23;
							}
							if(plug_n_play2 && gunselection == 2)
							{
								ResetUID();
								if(rfid_auth_flag == 4)
									rfid_auth_flag = 23;
							}
							if(gunselection == 1)
							{
								if(firsttimefault == false || (chargeinfo.ControlPilotState != 0x01 && chargeinfo.ControlPilotState != 0x02 && chargeinfo.ControlPilotState != 0x03) || chargeinfo.StateMachineState == 0)
								{
									ResetUID();
									if(rfid_auth_flag == 4)
										rfid_auth_flag = 23;
								}
							}
							else if(gunselection == 2)
							{
								if(firsttimefault2 == false || (chargeinfo_1.ControlPilotState_1 != 0x01 && chargeinfo_1.ControlPilotState_1 != 0x02 && chargeinfo_1.ControlPilotState_1 != 0x03) || chargeinfo_1.StateMachineState_1 == 0)
								{
									ResetUID();
									if(rfid_auth_flag == 4)
										rfid_auth_flag = 23;
								}
							}
							else if(gunselection==0)
							{
								if(rfid_auth_flag == 4)
									rfid_auth_flag = 23;
								ResetUID();
							}
//							if((gunselection==2 && temp_rfid == rfid_gun_map[0]) || (gunselection==1 && temp_rfid == rfid_gun_map[1]))
//							{
//								rfid_auth_flag = 23;
//								ResetUID();
//							}
							if(txn_status == 13 && txn_status2 == 13)
							{
								if(rfid_auth_flag == 4)
									rfid_auth_flag = 23;
								ResetUID();
							}
							offlinecharging();
//							if(evstatusdisplay.EVSoC > 100)
//								evstatusdisplay.EVSoC = 0;
//							if(evstatusdisplay_1.EVSoC_1 > 100)
//								evstatusdisplay_1.EVSoC_1 = 0;
}

void RFID_SENSING()
{
	/*...........................RFID...........................*/
	if(rfid)
	{
//		GPIO_PinWrite(GPIO3, 21U, 1U);
//		if(!delay31Completed)
//		{
//			Delay6(10000000, &delay31Completed);
//		}
//		else
//		{
//			delay31Completed = false;
			PCD_Init();
//		}
		if(PICC_IsNewCardPresent())		/*.......Check if RFID Tag has been tapped against the Reader.......*/
		{
			if(moduleType == Maxwell || moduleType == Belectriq)
				display("line4291\n\r", 10);
			if(PICC_ReadCardSerial())	/*.......Read RFID TagID.......*/
			{
				if(moduleType == Maxwell || moduleType == Belectriq)
					display("line4294\n\r", 10);
				if(_7byteflag)
				{
					temp_rfid = (((uint64_t)uid.uidByte[0])<<48) | (((uint64_t)uid.uidByte[1])<<40) | (((uint64_t)uid.uidByte[2])<<32) | (((uint64_t)uid.uidByte[3])<<24) | (((uint64_t)uid.uidByte[4])<<16) | (((uint64_t)uid.uidByte[5])<<8) | ((uint64_t)uid.uidByte[6]);
					if(rfid_auth_flag == 0 || rfid_auth_flag == 23)
						rfid_auth_flag = 4;
					display("TAPPED RFID: ", 13);
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
					displaydecimaldata8bit(&uid.uidByte[0], 7);
					display("\n\r", 2);
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//					if(!GPIO_PinRead(GPIO2, 30U))
//						GPIO_PinWrite(GPIO2, 30U, 1);
//    	    					LPUART_WriteBlocking(debuggingLPUART, &uid.uidByte[0], 7);	/*........7-Byte RFID.........*/
//    	    					if((RFID_ID[0] == uid.uidByte[0]) && (RFID_ID[1] == uid.uidByte[1]) && (RFID_ID[2] == uid.uidByte[2]) && (RFID_ID[3] == uid.uidByte[3]) && (RFID_ID[4] == uid.uidByte[4]) && (RFID_ID[5] == uid.uidByte[5]) && (RFID_ID[6] == uid.uidByte[6]))
//    	    					{
//						if(plug_n_play && gunselection == 1)
//						{
//							ResetUID();
//							rfid_auth_flag = 0;
//						}
//						if(plug_n_play2 && gunselection == 2)
//						{
//							ResetUID();
//							rfid_auth_flag = 0;
//						}
//						if(gunselection == 1)
//						{
//							if(firsttimefault == false || (chargeinfo.ControlPilotState != 0x01 && chargeinfo.ControlPilotState != 0x02 && chargeinfo.ControlPilotState != 0x03) || chargeinfo.StateMachineState == 0)
//							{
//								ResetUID();
//								rfid_auth_flag = 0;
//							}
//						}
//						else if(gunselection == 2)
//						{
//							if(firsttimefault2 == false || (chargeinfo_1.ControlPilotState_1 != 0x01 && chargeinfo_1.ControlPilotState_1 != 0x02 && chargeinfo_1.ControlPilotState_1 != 0x03) || chargeinfo_1.StateMachineState_1 == 0)
//							{
//								ResetUID();
//								rfid_auth_flag = 0;
//							}
//						}
//						else if(gunselection==0)
//						{
//							rfid_auth_flag = 0;
//							ResetUID();
//						}
//						if((gunselection==2 && temp_rfid == rfid_gun_map[0]) || (gunselection==1 && temp_rfid == rfid_gun_map[1]))
//						{
//							rfid_auth_flag = 0;
//							ResetUID();
//						}
//						if(txn_status == 13 || txn_status2 == 13)
//						{
//							rfid_auth_flag = 0;
//							ResetUID();
//						}
//    	    					}
//    	    					else
//    	    						rfid_auth_flag = 2;
				}
				else
				{
					temp_rfid = (((uint64_t)uid.uidByte[0])<<24) | (((uint64_t)uid.uidByte[1])<<16) | (((uint64_t)uid.uidByte[2])<<8) | ((uint64_t)uid.uidByte[3]);
					if(rfid_auth_flag == 0 || rfid_auth_flag == 23)
						rfid_auth_flag = 4;
					display("TAPPED RFID: ", 13);
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
					displaydecimaldata8bit(&uid.uidByte[0], 4);
					display("\n\r", 2);
//					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//					if(!GPIO_PinRead(GPIO2, 30U))
//						GPIO_PinWrite(GPIO2, 30U, 1);
//    	    					LPUART_WriteBlocking(debuggingLPUART, &uid.uidByte[0], 4);	/*........4-Byte RFID.........*/
//    	    					if((RFID_ID[0] == uid.uidByte[0]) && (RFID_ID[1] == uid.uidByte[1]) && (RFID_ID[2] == uid.uidByte[2]) && (RFID_ID[3] == uid.uidByte[3]))
//    	    					{
//					if(plug_n_play && gunselection == 1)
//					{
//						ResetUID();
//						rfid_auth_flag = 0;
//					}
//					if(plug_n_play2 && gunselection == 2)
//					{
//						ResetUID();
//						rfid_auth_flag = 0;
//					}
//						if(gunselection == 1)
//						{
//							if(firsttimefault == false || (chargeinfo.ControlPilotState != 0x01 && chargeinfo.ControlPilotState != 0x02 && chargeinfo.ControlPilotState != 0x03) || chargeinfo.StateMachineState == 0)
//							{
//								ResetUID();
//								rfid_auth_flag = 0;
//							}
//						}
//						else if(gunselection == 2)
//						{
//							if(firsttimefault2 == false || (chargeinfo_1.ControlPilotState_1 != 0x01 && chargeinfo_1.ControlPilotState_1 != 0x02 && chargeinfo_1.ControlPilotState_1 != 0x03) || chargeinfo_1.StateMachineState_1 == 0)
//							{
//								ResetUID();
//								rfid_auth_flag = 0;
//							}
//						}
//						else if(gunselection==0)
//						{
//							rfid_auth_flag = 0;
//							ResetUID();
//						}
//						if((gunselection==2 && temp_rfid == rfid_gun_map[0]) || (gunselection==1 && temp_rfid == rfid_gun_map[1]))
//						{
//							rfid_auth_flag = 0;
//							ResetUID();
//						}
//						if(txn_status == 13 || txn_status2 == 13)
//						{
//							rfid_auth_flag = 0;
//							ResetUID();
//						}
//    	    					}
//    	    					else
//    	    						rfid_auth_flag = 2;
				}
			}
		}
//    	    		ResetUID();
//		GPIO_PinWrite(GPIO3, 21U, 1U);
	}
}

void RFID()
{
	if(moduleType == Tonhe)
		RFID_SENSING();
//	/*...........................RFID...........................*/
//	if(rfid)
//	{
////		GPIO_PinWrite(GPIO3, 21U, 1U);
////		if(!delay31Completed)
////		{
////			Delay6(10000000, &delay31Completed);
////		}
////		else
////		{
////			delay31Completed = false;
//			PCD_Init();
////		}
//		if(PICC_IsNewCardPresent())		/*.......Check if RFID Tag has been tapped against the Reader.......*/
//		{
//			if(PICC_ReadCardSerial())	/*.......Read RFID TagID.......*/
//			{
//				if(_7byteflag)
//				{
//					temp_rfid = (((uint64_t)uid.uidByte[0])<<48) | (((uint64_t)uid.uidByte[1])<<40) | (((uint64_t)uid.uidByte[2])<<32) | (((uint64_t)uid.uidByte[3])<<24) | (((uint64_t)uid.uidByte[4])<<16) | (((uint64_t)uid.uidByte[5])<<8) | ((uint64_t)uid.uidByte[6]);
//					rfid_auth_flag = 4;
//					display("TAPPED RFID: ", 13);
////					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//					displaydecimaldata8bit(&uid.uidByte[0], 7);
//					display("\n\r", 2);
////					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//					if(!GPIO_PinRead(GPIO2, 30U))
//						GPIO_PinWrite(GPIO2, 30U, 1);
////    	    					LPUART_WriteBlocking(debuggingLPUART, &uid.uidByte[0], 7);	/*........7-Byte RFID.........*/
////    	    					if((RFID_ID[0] == uid.uidByte[0]) && (RFID_ID[1] == uid.uidByte[1]) && (RFID_ID[2] == uid.uidByte[2]) && (RFID_ID[3] == uid.uidByte[3]) && (RFID_ID[4] == uid.uidByte[4]) && (RFID_ID[5] == uid.uidByte[5]) && (RFID_ID[6] == uid.uidByte[6]))
////    	    					{
//						if(plug_n_play && gunselection == 1)
//						{
//							ResetUID();
//							rfid_auth_flag = 0;
//						}
//						if(plug_n_play2 && gunselection == 2)
//						{
//							ResetUID();
//							rfid_auth_flag = 0;
//						}
//						if(gunselection == 1)
//						{
//							if(firsttimefault == false || (chargeinfo.ControlPilotState != 0x01 && chargeinfo.ControlPilotState != 0x02 && chargeinfo.ControlPilotState != 0x03))
//							{
//								ResetUID();
//								rfid_auth_flag = 0;
//							}
//						}
//						else if(gunselection == 2)
//						{
//							if(firsttimefault2 == false || (chargeinfo_1.ControlPilotState_1 != 0x01 && chargeinfo_1.ControlPilotState_1 != 0x02 && chargeinfo_1.ControlPilotState_1 != 0x03))
//							{
//								ResetUID();
//								rfid_auth_flag = 0;
//							}
//						}
//						else if(gunselection==0)
//						{
//							rfid_auth_flag = 0;
//							ResetUID();
//						}
//						if((gunselection==2 && temp_rfid == rfid_gun_map[0]) || (gunselection==1 && temp_rfid == rfid_gun_map[1]))
//						{
//							rfid_auth_flag = 0;
//							ResetUID();
//						}
//						if(txn_status == 13 || txn_status2 == 13)
//						{
//							rfid_auth_flag = 0;
//							ResetUID();
//						}
////    	    					}
////    	    					else
////    	    						rfid_auth_flag = 2;
//				}
//				else
//				{
//					temp_rfid = (((uint64_t)uid.uidByte[0])<<24) | (((uint64_t)uid.uidByte[1])<<16) | (((uint64_t)uid.uidByte[2])<<8) | ((uint64_t)uid.uidByte[3]);
//					rfid_auth_flag = 4;
//					display("TAPPED RFID: ", 13);
////					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//					displaydecimaldata8bit(&uid.uidByte[0], 4);
//					display("\n\r", 2);
////					SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//					if(!GPIO_PinRead(GPIO2, 30U))
//						GPIO_PinWrite(GPIO2, 30U, 1);
////    	    					LPUART_WriteBlocking(debuggingLPUART, &uid.uidByte[0], 4);	/*........4-Byte RFID.........*/
////    	    					if((RFID_ID[0] == uid.uidByte[0]) && (RFID_ID[1] == uid.uidByte[1]) && (RFID_ID[2] == uid.uidByte[2]) && (RFID_ID[3] == uid.uidByte[3]))
////    	    					{
//					if(plug_n_play && gunselection == 1)
//					{
//						ResetUID();
//						rfid_auth_flag = 0;
//					}
//					if(plug_n_play2 && gunselection == 2)
//					{
//						ResetUID();
//						rfid_auth_flag = 0;
//					}
//						if(gunselection == 1)
//						{
//							if(firsttimefault == false || (chargeinfo.ControlPilotState != 0x01 && chargeinfo.ControlPilotState != 0x02 && chargeinfo.ControlPilotState != 0x03))
//							{
//								ResetUID();
//								rfid_auth_flag = 0;
//							}
//						}
//						else if(gunselection == 2)
//						{
//							if(firsttimefault2 == false || (chargeinfo_1.ControlPilotState_1 != 0x01 && chargeinfo_1.ControlPilotState_1 != 0x02 && chargeinfo_1.ControlPilotState_1 != 0x03))
//							{
//								ResetUID();
//								rfid_auth_flag = 0;
//							}
//						}
//						else if(gunselection==0)
//						{
//							rfid_auth_flag = 0;
//							ResetUID();
//						}
//						if((gunselection==2 && temp_rfid == rfid_gun_map[0]) || (gunselection==1 && temp_rfid == rfid_gun_map[1]))
//						{
//							rfid_auth_flag = 0;
//							ResetUID();
//						}
//						if(txn_status == 13 || txn_status2 == 13)
//						{
//							rfid_auth_flag = 0;
//							ResetUID();
//						}
////    	    					}
////    	    					else
////    	    						rfid_auth_flag = 2;
//				}
//			}
//		}
////    	    		ResetUID();
////		GPIO_PinWrite(GPIO3, 21U, 1U);
//	}

//	if(!bypassflag)
//		communication_routine_change();

//	for(uint8_t i = 1; i<1+MODULE_MAX_ADDRESS; i++)
//	{
//		if(readoutputcurrent[i-1] >= 95.0)
//			overcurrent[i-1] = 1;
//		else
//			overcurrent[i-1] = 0;
//	}

	faultRead();	/*.........Fault Check........*/

	display_faults();

//	display_counter[0]++;
//	if(display_counter[0]>5)
//	{
//		display_counter[0]=0;
		display("RFID\n\r", 6);
//	}

	BUZZER_CONTROL_ON_RFID_TAP();

	CONTROL_PERIPHERAL_COMM_ON_VEHICLE_STATE();

//	temperatureflagchangefunction();

//	if(gunstatus != 1 && gunstatus != 2 && gun_command == 0)
//		gunstatus = 0;
//	if(gunstatus2 != 1 && gunstatus2 != 2 && gun_command2 == 0)
//		gunstatus2 = 0;

//	if(gunstatus == 3 && gun_command == 0)
//		gunstatus = 0;
//	if(gunstatus2 == 3 && gun_command2 == 0)
//		gunstatus2 = 0;

	PLCResetFunction();

//	charging_duration_print();

//	date_time_update();

	AUTO_CHARGE_FUNCTION();

	timeoutCheckforAutocharge();

//	GUN_DETECT();

	AMT_QTY_BASED_STOP_CHARGE_CONTROL();

	if(pluggedIN && !pluggedIN2 && !auto_charge_flag)
		gunselection=1;
	else if(pluggedIN2 && !pluggedIN && !auto_charge_flag)
		gunselection=2;

	if(gunselection != 0 && gunselection != 1 && gunselection != 2 && !auto_charge_flag)
		gunselection = 0;
	if(chargingMode != 0 && chargingMode != 1 && chargingMode != 2)
		chargingMode = 0;
	if(chargingMode2 != 0 && chargingMode2 != 1 && chargingMode2 != 2)
		chargingMode2 = 0;
//	if(settingsetflag!=0 && settingsetflag!=1)
//		settingsetflag=1;

//	plcerrorcodedisplay();

//	APPTask();

	WDOG_Refresh(WDOG1);
		/*...........................RFID...........................*/
}

void CONTROL_PERIPHERAL_COMM_ON_VEHICLE_STATE()
{
	if(GPIO_PinRead(GPIO2, 22) && (CheckGunWiseModuleWorking(1) || CheckGunWiseModuleWorking(2) || !rectifier_fault_detect_on))
	{
//	if((chargeinfo.StateMachineState > 0x06 || chargeinfo.StateMachineState == 0x00 || (chargeinfo.StateMachineState == 0x01 && evsedcstatus.EVSEStatusCode != 0x01)) && (chargeinfo_1.StateMachineState_1 > 0x06 || chargeinfo_1.StateMachineState_1 == 0x00 || (chargeinfo_1.StateMachineState_1 == 0x01 && evsedcstatus_1.EVSEStatusCode_1 != 0x01)))
//	{
		if(((evsedcstatus.EVSEStatusCode == 0x01 && chargeinfo.StateMachineState != 0x06 && charging_initiated_flag[0] == 1) || (evsedcstatus_1.EVSEStatusCode_1 == 0x01 && chargeinfo_1.StateMachineState_1 != 0x06 && charging_initiated_flag[1] == 1) || sudden_drop_flag[0] || sudden_drop_flag[1]) && gunstatus != 3 && gunstatus2 != 3)
		{
			meter_disable_flag = 0;
			if(HMI_COMM_ENABLED)
				HMICommflag = false;
			if(METER_COMM_ENABLED)
				meter = false;
			if(RFID_COMM_ENABLED)
				rfid = false;
			if(TEMP_COMM_ENABLED)
				temperatureFlag = false;
//			if(OCPP_COMM_ENABLED)
//				OCPPFlag = false;
			if(IMD_RS485_ENABLED)
				IMD_flag = false;
		}
		else if(((evsedcstatus.EVSEStatusCode != 0x01 || chargeinfo.StateMachineState == 0x06) && (evsedcstatus_1.EVSEStatusCode_1 != 0x01 || chargeinfo_1.StateMachineState_1 == 0x06)) || gunstatus == 3 || gunstatus2 == 3)
		{
			meter_disable_flag = 0;
			if(!rfid && RFID_COMM_ENABLED)
				rfid = true;
			if(!temperatureFlag && TEMP_COMM_ENABLED)
				temperatureFlag = true;
//			if(!OCPPFlag && OCPP_COMM_ENABLED)
//				OCPPFlag = true;
			if(!HMICommflag && HMI_COMM_ENABLED)
				HMICommflag = true;
			if(!meter && METER_COMM_ENABLED)
				meter = true;
			if(!IMD_flag && IMD_RS485_ENABLED)
				IMD_flag = true;
			if(charging_initiated_flag[0] == 1)
				charging_initiated_flag[0] = 0;
			if(charging_initiated_flag[1] == 1)
				charging_initiated_flag[1] = 0;
		}

//	else if(chargeinfo.StateMachineState == 0x06 || chargeinfo_1.StateMachineState_1 == 0x06)
//	{
//		if(!rfid && RFID_COMM_ENABLED)
//			rfid = true;
//		if(!temperatureFlag && TEMP_COMM_ENABLED)
//			temperatureFlag = true;
//		if(!OCPPFlag && OCPP_COMM_ENABLED)
//			OCPPFlag = true;
//		if(!HMICommflag && HMI_COMM_ENABLED)
//			HMICommflag = true;
//		if(!IMD_flag && IMD_RS485_ENABLED)
//			IMD_flag = true;
////		if((evstatusdisplay.EVSoC < 90 || evstatusdisplay.EVSoC > 100)&&(evstatusdisplay_1.EVSoC_1 < 90 || evstatusdisplay_1.EVSoC_1 > 100))
////		{
//			meter_disable_flag = 0;
//			if(!meter && METER_COMM_ENABLED)
//				meter = true;
//			if(charging_initiated_flag == 1)
//				charging_initiated_flag = 0;
////		}
////		else
////		{
////			meter_disable_flag = 1;
////								meterhmicounter++;
////								if(meterhmicounter > 5)
////								{
////			//						LPUART_WriteBlocking(debuggingLPUART, "T3\n", 3);
////									meterhmicounter = 0;
////			//						HMICommflag = true;
////									if(!meter && METER_COMM_ENABLED)
////										meter = true;
////								}
////		}
//	}
	}
	else
	{
		meter_disable_flag = 0;
		if(!HMICommflag && HMI_COMM_ENABLED)
			HMICommflag = true;
		if(!meter && METER_COMM_ENABLED)
			meter = true;
		if(!rfid && RFID_COMM_ENABLED)
			rfid = true;
		if(!temperatureFlag && TEMP_COMM_ENABLED)
			temperatureFlag = true;
//		if(!OCPPFlag && OCPP_COMM_ENABLED)
//			OCPPFlag = true;
		if(!IMD_flag && IMD_RS485_ENABLED)
			IMD_flag = true;
		if(charging_initiated_flag[0] == 1)
			charging_initiated_flag[0] = 0;
		if(charging_initiated_flag[1] == 1)
			charging_initiated_flag[1] = 0;
//		if(!PLCCommFlag)
//			PLCCommFlag = true;
	}
}

void BUZZER_CONTROL_ON_RFID_TAP()
{
	if((rfid_auth_flag >= 1 && rfid_auth_flag <= 4) || (rfid_auth_flag >= 22 && rfid_auth_flag <= 24) || gunstatus == 4 || gunstatus2 == 4)
	{
//		delay26Completed = 0;
//		delay3flag = false;
		if(!delay24Completed)
		{
			Delay11(RFID_DISPLAY_RESET, &delay24Completed);
//						display("Time\n\r", 6);
		}
		else
		{
//			if(GPIO_PinRead(GPIO2, 30U))
//				GPIO_PinWrite(GPIO2, 30U, 0);
			rfid_auth_flag = 0;
			if(!charging_initiated_flag[0] && gunstatus == 4)
				charging_initiated_flag[0] = 1;
			if(!charging_initiated_flag[1] && gunstatus2 == 4)
				charging_initiated_flag[1] = 1;
			delay24Completed = 0;
//						display("Time2\n\r", 7);
		}
//		if(!delay27Completed)
//		{
//			Delay2(1000000, &delay27Completed);
////						display("Time\n\r", 6);
//		}
//		else
//		{
//			if(GPIO_PinRead(GPIO2, 30U))
//				GPIO_PinWrite(GPIO2, 30U, 0);
//			delay27Completed = 0;
////						display("Time2\n\r", 7);
//		}
	}
	else
	{
		delay24Completed = 0;
		delay11flag = false;
//		delay27Completed = 0;
//		delay2flag = false;
//		if(!delay26Completed)
//		{
//			Delay3(1000000, &delay26Completed);
////						display("Time\n\r", 6);
//		}
//		else
//		{
//			if(GPIO_PinRead(GPIO2, 30U))
//				GPIO_PinWrite(GPIO2, 30U, 0);
//			delay26Completed = 0;
////						display("Time2\n\r", 7);
//		}
	}
}

void DISPLAY_PARAMETERS()
{

	if(lastCPState[0] != chargeinfo.ControlPilotState)
	{
		display_counter[1]=0;
//		SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
		display("CPSTATE[0]: ", 12);
//		SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
		displaydecimaldata8bit(&chargeinfo.ControlPilotState, 1);
		display("\n\r", 2);
//		SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
	}
	else
	{
		display_counter[1]++;
		if(display_counter[1]>5)
		{
			display_counter[1]=0;
//			SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
			display("CPSTATE[0]: ", 12);
//			SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
			displaydecimaldata8bit(&chargeinfo.ControlPilotState, 1);
			display("\n\r", 2);
//			SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
		}
	}
	lastCPState[0] = chargeinfo.ControlPilotState;

	if(lastCPState[1] != chargeinfo_1.ControlPilotState_1)
	{
		display_counter[2]=0;
//		SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
		display("CPSTATE[1]: ", 12);
//		SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
		displaydecimaldata8bit(&chargeinfo_1.ControlPilotState_1, 1);
		display("\n\r", 2);
//		SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
	}
	else
	{
		display_counter[2]++;
		if(display_counter[2]>5)
		{
			display_counter[2]=0;
//			SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
			display("CPSTATE[1]: ", 12);
//			SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
			displaydecimaldata8bit(&chargeinfo_1.ControlPilotState_1, 1);
			display("\n\r", 2);
//			SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
		}
	}
	lastCPState[1] = chargeinfo_1.ControlPilotState_1;

	if(lastPEMcommfailurestatus!=PEMcommfailure)
	{
		display_counter[4] = 0;
//		SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
		display("PEMcommfailure\n\r", 16);
//		SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
		displaydecimaldata8bit(&PEMcommfailure, 1);
		display("\n\r", 2);
	}
	else
	{
		display_counter[4]++;
		if(display_counter[4]>10)
		{
			display_counter[4] = 0;
//			SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
			display("PEMcommfailure\n\r", 16);
//			SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
			displaydecimaldata8bit(&PEMcommfailure, 1);
			display("\n\r", 2);
		}
	}
	lastPEMcommfailurestatus=PEMcommfailure;

	display_counter[5]++;
	if(display_counter[5]>7)
	{
		display_counter[5] = 0;
		uint8_t display_countactivemodule = countactivemodule * 100;
//		SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
		display("ActiveModule Gun1: \n\r", 21);
//		SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
		displaydecimaldata8bit(&display_countactivemodule, 1);
		display("\n\r", 2);

		uint8_t display_countactivemodule2 = countactivemodule2 * 100;
//		SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
		display("ActiveModule Gun2: \n\r", 21);
//		SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
		displaydecimaldata8bit(&display_countactivemodule2, 1);
		display("\n\r", 2);
	}

	if(lastgunselection!=gunselection)
	{
		display_counter[7] = 0;
//		SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
		display("GunSelection: \n\r", 16);
//		SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
		displaydecimaldata8bit(&gunselection, 1);
		display("\n\r", 2);
	}
	else
	{
		display_counter[7]++;
		if(display_counter[7] > 8)
		{
			display_counter[7] = 0;
//			SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
			display("GunSelection: \n\r", 16);
//			SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
			displaydecimaldata8bit(&gunselection, 1);
			display("\n\r", 2);
		}
	}
	lastgunselection = gunselection;

	if(lastchargingmode[0] != chargingMode || lastchargingmode[1] != chargingMode2)
	{
		display_counter[6] = 0;
		if(lastchargingmode[0] != chargingMode)
		{
//			SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
			display("ChargingMode: \n\r", 16);
//			SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
			displaydecimaldata8bit(&chargingMode, 1);
			display("\n\r", 2);
		}

		if(lastchargingmode[1] != chargingMode2)
		{
//			SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
			display("ChargingMode2: \n\r", 17);
//			SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
			displaydecimaldata8bit(&chargingMode2, 1);
			display("\n\r", 2);
		}
	}
	else
	{
		display_counter[6]++;
		if(display_counter[6]>9)
		{
			display_counter[6] = 0;
//			SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
			display("ChargingMode: \n\r", 16);
//			SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
			displaydecimaldata8bit(&chargingMode, 1);
			display("\n\r", 2);

//			SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
			display("ChargingMode2: \n\r", 17);
//			SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
			displaydecimaldata8bit(&chargingMode2, 1);
			display("\n\r", 2);
		}
	}
	lastchargingmode[0] = chargingMode;
	lastchargingmode[1] = chargingMode2;
}

void AMT_QTY_BASED_STOP_CHARGE_CONTROL()
{
	if(chargeinfo_1.StateMachineState_1 == 6 && gunstatus2_display == 5)
	{
		if(chargingMode2 == 1)
		{
			total_quantity[1] = amount_gun[1] / rate;
			if(total_quantity[1] <= param[15] - initialEnergy2)
			{
				if((((gunstatus2 != 0 && gunstatus2 < 3) || ((gun_command2 == 1 || gun_command2 == 2) && (txn_status2 == 0 || txn_status2 == 5 || txn_status2 == 6 || txn_status2 == 7) && !plug_n_play2) || (plug_n_play2 && evsedcstatus_1.EVSEStatusCode_1 == 1))/* && !auto_charge_flag*/)/*||(auto_charge_flag && gunstatus2 == 2)*/)
				{
					if(gunstatus2 == 1)
						gunstatus2_display_finished_timeout = PLC_RESET_COUNTER;
					gunstatus2 = 3;
					counter_evdisconnect[1] = 0;
					evdisconnect_reset_flag[1] = 0;
				}
//				if(evsedcstatus_1.EVSEStatusCode_1 != 0)
//					evsedcstatus_1.EVSEStatusCode_1 = 0x02;
				if(evsedcstatus_1.EVSEStatusCode_1 == 0x01)
					evsedcstatus_1.EVSEStatusCode_1 = 0x02;
			}
		}
		else if(chargingMode2 == 2)
		{
			total_quantity[1] = unit_gun[1];
			if(total_quantity[1] <= param[15] - initialEnergy2)
			{
				if((((gunstatus2 != 0 && gunstatus2 < 3) || ((gun_command2 == 1 || gun_command2 == 2) && (txn_status2 == 0 || txn_status2 == 5 || txn_status2 == 6 || txn_status2 == 7) && !plug_n_play2) || (plug_n_play2 && evsedcstatus_1.EVSEStatusCode_1 == 1))/* && !auto_charge_flag*/)/*||(auto_charge_flag && gunstatus2 == 2)*/)
				{
					if(gunstatus2 == 1)
						gunstatus2_display_finished_timeout = PLC_RESET_COUNTER;
					gunstatus2 = 3;
					counter_evdisconnect[1] = 0;
					evdisconnect_reset_flag[1] = 0;
				}
//				if(evsedcstatus_1.EVSEStatusCode_1 != 0)
//					evsedcstatus_1.EVSEStatusCode_1 = 0x02;
				if(evsedcstatus_1.EVSEStatusCode_1 == 0x01)
					evsedcstatus_1.EVSEStatusCode_1 = 0x02;
			}
		}
	}

	if(chargeinfo.StateMachineState == 6 && gunstatus_display == 5)
	{
		if(chargingMode == 1)
		{
			total_quantity[0] = amount_gun[0] / rate;
			if(total_quantity[0] <= param[12] - initialEnergy)
			{
				if((((gunstatus != 0 && gunstatus < 3) || ((gun_command == 1 || gun_command == 2) && (txn_status == 0 || txn_status == 5 || txn_status == 6 || txn_status == 7) && !plug_n_play) || (plug_n_play && evsedcstatus.EVSEStatusCode == 1))/* && !auto_charge_flag*/)/*||(auto_charge_flag && gunstatus == 2)*/)
				{
					if(gunstatus == 1)
						gunstatus_display_finished_timeout = PLC_RESET_COUNTER;
					gunstatus = 3;
					counter_evdisconnect[0] = 0;
					evdisconnect_reset_flag[0] = 0;
				}
//				if(evsedcstatus.EVSEStatusCode != 0)
//					evsedcstatus.EVSEStatusCode = 0x02;
				if(evsedcstatus.EVSEStatusCode == 0x01)
				{
					evsedcstatus.EVSEStatusCode = 0x02;
					display("\n\rstop amt_qty_charge...\n\r", 26);
				}
			}
		}
		else if(chargingMode == 2)
		{
			total_quantity[0] = unit_gun[0];
			if(total_quantity[0] <= param[12] - initialEnergy)
			{
				if((((gunstatus != 0 && gunstatus < 3) || ((gun_command == 1 || gun_command == 2) && (txn_status == 0 || txn_status == 5 || txn_status == 6 || txn_status == 7) && !plug_n_play) || (plug_n_play && evsedcstatus.EVSEStatusCode == 1))/* && !auto_charge_flag*/)/*||(auto_charge_flag && gunstatus == 2)*/)
				{
					if(gunstatus == 1)
						gunstatus_display_finished_timeout = PLC_RESET_COUNTER;
					gunstatus = 3;
					counter_evdisconnect[0] = 0;
					evdisconnect_reset_flag[0] = 0;
				}
//				if(evsedcstatus.EVSEStatusCode != 0)
//					evsedcstatus.EVSEStatusCode = 0x02;
				if(evsedcstatus.EVSEStatusCode == 0x01)
				{
					evsedcstatus.EVSEStatusCode = 0x02;
					display("\n\rstop amt_qty_charge 2 ...\n\r", 29);
				}
			}
		}
	}
}

void ACCONTACTOROPERATE()
{
	if(gun_command == 0 && gun_command2 == 0)
	{
		if(1 == GPIO_PinRead(GPIO2, 22))
		{
			ACCONTACTORFIRSTTIMEON = 0;
			rectifier_fault_detect_on = 0;
			GPIO_PinWrite(GPIO2, 22U, 0U);
			display("ACCONTACTOROFF\n\r", 16);
		}

//		qrcode_macid_reset(0);

		if(auto_charge_flag)
		{
			autocharge_gun_command = 0;
			autocharge_gun_command2 = 0;
			autocharge_macid = 0;
			autocharge_authorize_mac_flag = 0;
//			evsedcstatus.EVSEProcessingCA = 0x03;
//			evsedcstatus.EVSEProcessingCC = 0x03;
//			evsedcstatus.EVSEProcessingCPD = 0x03;
//			evsedcstatus_1.EVSEProcessingCA_1 = 0x03;
//			evsedcstatus_1.EVSEProcessingCC_1 = 0x03;
//			evsedcstatus_1.EVSEProcessingCPD_1 = 0x03;
		}
	}
	else
	{
		if(0 == GPIO_PinRead(GPIO2, 22))
		{
			ACCONTACTORFIRSTTIMEON = 1;
			GPIO_PinWrite(GPIO2, 22U, 1U);
			firsttimeenter = 1;
			WDOG_Refresh(WDOG1);
			display("ACCONTACTORON\n\r", 15);
		}
	}
}

void GUN_DETECT()
{
	if((chargeinfo.ControlPilotState == 0x00 || chargeinfo.ControlPilotState >= 4) && (chargeinfo_1.ControlPilotState_1 == 0x00 || chargeinfo_1.ControlPilotState_1 >= 4))
	{
//		if((chargeinfo.StateMachineState == 0 || chargeinfo.StateMachineState == 15) && (chargeinfo_1.StateMachineState_1 == 0 || chargeinfo_1.StateMachineState_1 == 15))
//		{
		delay42Completed = false;
		delay19flag = false;
		if(!delay39Completed)
		{
			Delay16(10000000, &delay39Completed);
		}
		else
		{
			delay39Completed = false;
			if(1 == GPIO_PinRead(GPIO2, 22))
			{
				ACCONTACTORFIRSTTIMEON = 0;
				rectifier_fault_detect_on = 0;
//				settingsetflag = 0;
				GPIO_PinWrite(GPIO2, 22U, 0U);
	//			if(0 == GPIO_PinRead(GPIO2, 26U))		//PLC2 reset
	//				GPIO_PinWrite(GPIO2, 26U, 1U);
	//			if(0 == GPIO_PinRead(GPIO2, 24U))		//PLC1 reset
	//				GPIO_PinWrite(GPIO2, 24U, 1U);
	//			SDK_DelayAtLeastUs(3000000, CLOCK_GetFreq(kCLOCK_CpuClk));
			}
	//					PEMComm=0;
	//		display_counter[3]++;
	//		if(display_counter[3]>6)
	//		{
	//			display_counter[3] = 0;
//			if(chargeinfo.ControlPilotState == 0 && chargeinfo_1.ControlPilotState_1 == 0)
				display("ACCONTACTOROFF\n\r", 16);
	//			SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
	//		}
//		}

//				qrcode_macid_reset(0);

			if(auto_charge_flag)
			{
				autocharge_gun_command = 0;
				autocharge_gun_command2 = 0;
				autocharge_macid = 0;
				autocharge_authorize_mac_flag = 0;
				evsedcstatus.EVSEProcessingCA = 0x03;
				evsedcstatus.EVSEProcessingCC = 0x03;
				evsedcstatus.EVSEProcessingCPD = 0x03;
				evsedcstatus_1.EVSEProcessingCA_1 = 0x03;
				evsedcstatus_1.EVSEProcessingCC_1 = 0x03;
				evsedcstatus_1.EVSEProcessingCPD_1 = 0x03;
			}
		}
	}
	else if((chargeinfo.ControlPilotState >= 1 && chargeinfo.ControlPilotState <= 3 && commissioning_var[0] == 1)||(chargeinfo_1.ControlPilotState_1 >= 1 && chargeinfo_1.ControlPilotState_1 <= 3 && commissioning_var[1] == 1))
	{
		delay39Completed = false;
		delay16flag = false;
//		if((chargeinfo.StateMachineState > 0 && chargeinfo.StateMachineState < 15) || (chargeinfo_1.StateMachineState_1 > 0 && chargeinfo_1.StateMachineState_1 < 15))
//		{
		if(!delay42Completed)
		{
			Delay19(2000000, &delay42Completed);
		}
		else
		{
			delay42Completed = false;
			if(0 == GPIO_PinRead(GPIO2, 22))
			{
				ACCONTACTORFIRSTTIMEON = 1;
//				settingsetflag = 1;
				GPIO_PinWrite(GPIO2, 22U, 1U);
	//						CommSelection = 3;
	//			setCommSelection(3,3,2);
				firsttimeenter = 1;
				WDOG_Refresh(WDOG1);
				display("ACCONTACTORON\n\r", 15);
	//			SDK_DelayAtLeastUs(3000000, CLOCK_GetFreq(kCLOCK_CpuClk));
			}
//		}
		}
	}

//	if(plc_status[1] == 1 && plc2_status[1] == 0)
//	{
//		if(!delay40Completed)
//		{
//			Delay17(20000000, &delay40Completed);
//		}
//		else
//		{
//			delay40Completed = false;
//			if(auto_charge_flag && autocharge_gun_command == 2)
//			{
//				autocharge_gun_command = 0;
//				autocharge_macid = 0;
//				autocharge_authorize_mac_flag = 0;
//				evsedcstatus.EVSEProcessingCA = 0x03;
//				evsedcstatus.EVSEProcessingCC = 0x03;
//				evsedcstatus.EVSEProcessingCPD = 0x03;
//			}
//		}
//	}
//
//	if(plc2_status[1] == 1 && plc_status[1] == 0)
//	{
//		if(!delay41Completed)
//		{
//			Delay18(20000000, &delay41Completed);
//		}
//		else
//		{
//			delay41Completed = false;
//			if(auto_charge_flag && autocharge_gun_command2 == 2)
//			{
//				autocharge_gun_command2 = 0;
//				autocharge_macid = 0;
//				autocharge_authorize_mac_flag = 0;
//				evsedcstatus_1.EVSEProcessingCA_1 = 0x03;
//				evsedcstatus_1.EVSEProcessingCC_1 = 0x03;
//				evsedcstatus_1.EVSEProcessingCPD_1 = 0x03;
//			}
//		}
//	}
}

void temperatureflagchangefunction()
{
//	if(last_CommSelection == 4)
//	{
		switch(read_temperature_flag)
		{
			case 0:
				read_temperature_flag = 1;
//				CommSelection = 4;
				break;
			case 1:
				read_temperature_flag = 2;
				break;
			case 2:
				read_temperature_flag = 3;
//				CommSelection = 4;
				break;
			case 3:
				read_temperature_flag = 4;
				break;
			case 4:
				read_temperature_flag = 5;
//				CommSelection = 4;
				break;
			case 5:
				read_temperature_flag = 6;
				break;
			case 6:
				read_temperature_flag = 7;
//				CommSelection = 4;
				break;
			case 7:
				read_temperature_flag = 0;
				break;
			default:
				break;
		}
//	}
}

void PLCResetFunction()
{
	if((0 == GPIO_PinRead(GPIO2, 26U)) && (AC_meter_make != 2))		//
	{
		if(!delay32Completed)
		{
			Delay9(PLC_RESET_TIME, &delay32Completed);
		}
		else
		{
			delay32Completed = false;
			GPIO_PinWrite(GPIO2, 26U, 1U);
			unlock_connector_flag[1] = 0;
			waiting_time_check_plc_comm[1] = true;
			plcresetongunconnectionflag[1] = true;
//			if(auto_charge_flag && autocharge_gun_command2 == 1)
//			{
//				autocharge_gun_command2 = 2;
////				autocharge_authorize_mac_flag = 1;
//			}
//			else if(auto_charge_flag && autocharge_gun_command2 == 3)
//			{
//				autocharge_gun_command2 = 0;
//				autocharge_macid = 0;
//				autocharge_authorize_mac_flag = 0;
//			}
//			if(auto_charge_flag && autocharge_gun_command2 == 3)
//			{
//				autocharge_gun_command2 = 0;
//				autocharge_macid = 0;
//				autocharge_authorize_mac_flag = 0;
//				evsedcstatus_1.EVSEProcessingCA_1 = 0x03;
//				evsedcstatus_1.EVSEProcessingCC_1 = 0x03;
//				evsedcstatus_1.EVSEProcessingCPD_1 = 0x03;
//			}
//			PLCCommFlag = true;
		}
	}
	if(0 == GPIO_PinRead(GPIO2, 24U))		//
	{
		if(!delay33Completed)
		{
			Delay10(PLC_RESET_TIME, &delay33Completed);
		}
		else
		{
			delay33Completed = false;
			GPIO_PinWrite(GPIO2, 24U, 1U);
			unlock_connector_flag[0] = 0;
			waiting_time_check_plc_comm[0] = true;
			plcresetongunconnectionflag[0] = true;
//			if(auto_charge_flag && autocharge_gun_command == 1)
//			{
//				autocharge_gun_command = 2;
////				autocharge_authorize_mac_flag = 1;
//			}
//			else if(auto_charge_flag && autocharge_gun_command == 3)
//			{
//				autocharge_gun_command = 0;
//				autocharge_macid = 0;
//				autocharge_authorize_mac_flag = 0;
//			}
//			if(auto_charge_flag && autocharge_gun_command == 3)
//			{
//				autocharge_gun_command = 0;
//				autocharge_macid = 0;
//				autocharge_authorize_mac_flag = 0;
//				evsedcstatus.EVSEProcessingCA = 0x03;
//				evsedcstatus.EVSEProcessingCC = 0x03;
//				evsedcstatus.EVSEProcessingCPD = 0x03;
//			}
//			PLCCommFlag = true;
		}
	}
	if(gunstatus2_display_finished_timeout == PLC_RESET_COUNTER)
	{
//		if(plc_failure)
//			PLCCommFlag = false;
		if((1 == GPIO_PinRead(GPIO2, 26U)) && (AC_meter_make != 2))		//PLC2 reset
			GPIO_PinWrite(GPIO2, 26U, 0U);
		gunstatus2_display_finished_timeout = 0;
		evdisconnect_reset_flag[1] = 2;
//		if(auto_charge_flag && autocharge_gun_command2 == 1)
//		{
//			autocharge_gun_command2 = 2;
//			autocharge_authorize_mac_flag = 1;
//		}
//		else if(auto_charge_flag && autocharge_gun_command2 == 3)
//			autocharge_gun_command2 = 0;
	}
	if(gunstatus_display_finished_timeout == PLC_RESET_COUNTER)
	{
//		if(plc2_failure)
//			PLCCommFlag = false;
		if(1 == GPIO_PinRead(GPIO2, 24U))		//PLC1 reset
			GPIO_PinWrite(GPIO2, 24U, 0U);
		gunstatus_display_finished_timeout = 0;
		evdisconnect_reset_flag[0] = 2;
//		if(auto_charge_flag && autocharge_gun_command == 1)
//		{
//			autocharge_gun_command = 2;
//			autocharge_authorize_mac_flag = 1;
//		}
//		else if(auto_charge_flag && autocharge_gun_command == 3)
//			autocharge_gun_command = 0;
	}
	if(chargeinfo.ControlPilotState >= 4 && LASTCPSTATE < 4)
	{
		if(1 == GPIO_PinRead(GPIO2, 24U))		//PLC1 reset
			GPIO_PinWrite(GPIO2, 24U, 0U);

	}
	if(chargeinfo_1.ControlPilotState_1 >= 4 && LASTCPSTATE2 < 4)
	{
		if((1 == GPIO_PinRead(GPIO2, 26U)) && (AC_meter_make != 2))		//PLC2 reset
			GPIO_PinWrite(GPIO2, 26U, 0U);

	}
	LASTCPSTATE = chargeinfo.ControlPilotState;
	LASTCPSTATE2 = chargeinfo_1.ControlPilotState_1;
}

void display_func()
{
	if(!delay4Completed)
	{
		Delay4(1000000, &delay4Completed);
	}
	else
	{
		delay4Completed = false;
//		if(((evsedcstatus.EVSEStatusCode != 1 && chargeinfo.StateMachineState < 0x02) || chargeinfo.StateMachineState > 0x05) && ((evsedcstatus_1.EVSEStatusCode_1 != 1 && chargeinfo_1.StateMachineState_1 < 0x02) || chargeinfo_1.StateMachineState_1 > 0x05))
//		{
		if(((evsedcstatus.EVSEStatusCode != 0x01 || chargeinfo.StateMachineState == 0x06) && (evsedcstatus_1.EVSEStatusCode_1 != 0x01 || chargeinfo_1.StateMachineState_1 == 0x06)) || gunstatus == 3 || gunstatus2 == 3)
		{
		for(uint8_t i=1; i<=MODULE_MAX_ADDRESS; i++)
		{
			display(".....Module ", 11);
			displaydecimaldata8bit(&i, 1);
			display(".....\n\r\n\r", 9);
			static uint16_t temp;
//		LPUART_WriteBlocking(LPUART5, "S", 1);
		display("State", 5);
//		LPUART_WriteBlocking(LPUART5, &i, 1);
		displaydecimaldata8bit(&i, 1);
		display(": ", 2);
//		LPUART_WriteBlocking(LPUART5, &(charging_module_state[i-1].charging_module_state), 1);
		displaydecimaldata8bit(&(charging_module_state[i-1].charging_module_state), 1);
//		LPUART_WriteBlocking(LPUART5, "\n", 1);
		display("\r\n", 2);
//		LPUART_WriteBlocking(LPUART5, "V", 1);
//		LPUART_WriteBlocking(LPUART5, &i, 1);
//		LPUART_WriteBlocking(LPUART5, &(charging_module_state[i-1].charging_module_output_voltage), 4);
//		LPUART_WriteBlocking(LPUART5, "\n", 1);
		display("Voltage1", 8);
		displaydecimaldata8bit(&i, 1);
		display(": ", 2);
		temp = (uint16_t)(charging_module_state[i-1].charging_module_output_voltage);
		displaydecimaldata16bit(&temp, 1);
		display("\r\n", 2);

//		display("Voltage2", 8);
//		displaydecimaldata8bit(&i, 1);
//		display(": ", 2);
//		temp = (uint16_t)(readoutputvoltage[i-1]);
//		displaydecimaldata16bit(&temp, 1);
//		display("\r\n", 2);
//		LPUART_WriteBlocking(LPUART5, "I", 1);
//		LPUART_WriteBlocking(LPUART5, &i, 1);
//		LPUART_WriteBlocking(LPUART5, &(charging_module_state[i-1].charging_module_output_current), 4);
//		LPUART_WriteBlocking(LPUART5, "\n", 1);
		display("Current", 7);
		displaydecimaldata8bit(&i, 1);
		display(": ", 2);
		temp = (uint16_t)(charging_module_state[i-1].charging_module_output_current);
		displaydecimaldata16bit(&temp, 1);
		display("\r\n", 2);
//		LPUART_WriteBlocking(LPUART5, "F", 1);
//		LPUART_WriteBlocking(LPUART5, &i, 1);
//		LPUART_WriteBlocking(LPUART5, &(charging_module_state[i-1].fault_alarm), 2);
//		LPUART_WriteBlocking(LPUART5, "\n", 1);
		display("Fault", 5);
		displaydecimaldata8bit(&i, 1);
		display(": ", 2);
		displaydecimaldata16bit(&(charging_module_state[i-1].fault_alarm), 1);
		display("\r\n", 2);
//		LPUART_WriteBlocking(LPUART5, "PFC-F", 5);
//		LPUART_WriteBlocking(LPUART5, &i, 1);
//		LPUART_WriteBlocking(LPUART5, &(charging_module_state[i-1].pfc_fault), 1);
//		LPUART_WriteBlocking(LPUART5, "\n", 1);
		display("PFC Fault", 9);
		displaydecimaldata8bit(&i, 1);
		display(": ", 2);
		displaydecimaldata8bit(&(charging_module_state[i-1].pfc_fault), 1);
		display("\r\n", 2);
//		LPUART_WriteBlocking(LPUART5, "Conf", 4);
//		LPUART_WriteBlocking(LPUART5, &i, 1);
//		LPUART_WriteBlocking(LPUART5, &(start_stop_over_undervoltage_conf[i-1].commanmd_receive_confirmation), 1);
//		LPUART_WriteBlocking(LPUART5, "\n", 1);
		display("Confirmation", 12);
		displaydecimaldata8bit(&i, 1);
		display(": ", 2);
		displaydecimaldata8bit(&(start_stop_over_undervoltage_conf[i-1].commanmd_receive_confirmation), 1);
		display("\r\n", 2);
//		LPUART_WriteBlocking(LPUART5, "AC-R", 4);
//		LPUART_WriteBlocking(LPUART5, &i, 1);
//		LPUART_WriteBlocking(LPUART5, &(ac_info[i-1].A_phase_voltage), 4);
//		LPUART_WriteBlocking(LPUART5, "\n", 1);
		display("Vac-R", 5);
		displaydecimaldata8bit(&i, 1);
		display(": ", 2);
		temp = (uint16_t)(ac_info[i-1].A_phase_voltage);
		displaydecimaldata16bit(&temp, 1);
		display("\r\n", 2);
//		LPUART_WriteBlocking(LPUART5, "AC-Y", 4);
//		LPUART_WriteBlocking(LPUART5, &i, 1);
//		LPUART_WriteBlocking(LPUART5, &(ac_info[i-1].B_phase_voltage), 4);
//		LPUART_WriteBlocking(LPUART5, "\n", 1);
		display("Vac-Y", 5);
		displaydecimaldata8bit(&i, 1);
		display(": ", 2);
		temp = (uint16_t)(ac_info[i-1].B_phase_voltage);
		displaydecimaldata16bit(&temp, 1);
		display("\r\n", 2);
//		LPUART_WriteBlocking(LPUART5, "AC-B", 4);
//		LPUART_WriteBlocking(LPUART5, &i, 1);
//		LPUART_WriteBlocking(LPUART5, &(ac_info[i-1].C_phase_voltage), 4);
//		LPUART_WriteBlocking(LPUART5, "\n", 1);
		display("Vac-B", 5);
		displaydecimaldata8bit(&i, 1);
		display(": ", 2);
		temp = (uint16_t)(ac_info[i-1].C_phase_voltage);
		displaydecimaldata16bit(&temp, 1);
		display("\r\n", 2);
//		LPUART_WriteBlocking(LPUART5, "T", 4);
//		LPUART_WriteBlocking(LPUART5, &i, 1);
//		LPUART_WriteBlocking(LPUART5, &(ac_info[i-1].ambient_temperature), 2);
//		LPUART_WriteBlocking(LPUART5, "\n", 1);
		display("Temperature", 11);
		displaydecimaldata8bit(&i, 1);
		display(": ", 2);
		displaydecimaldata16bit(&(ac_info[i-1].ambient_temperature), 1);
		display("\r\n", 2);
		display("Extended Fault\r\n", 16);
//		LPUART_WriteBlocking(LPUART5, "EXT-F-MS", 8);
//		LPUART_WriteBlocking(LPUART5, &i, 1);
//		LPUART_WriteBlocking(LPUART5, &(extended_fault_info[i-1].module_state), 2);
//		LPUART_WriteBlocking(LPUART5, "\n", 1);
		display("Module State", 12);
		displaydecimaldata8bit(&i, 1);
		display(": ", 2);
		displaydecimaldata16bit(&(extended_fault_info[i-1].module_state), 1);
		display("\r\n", 2);
//		LPUART_WriteBlocking(LPUART5, "EXT-F-FW", 8);
//		LPUART_WriteBlocking(LPUART5, &i, 1);
//		LPUART_WriteBlocking(LPUART5, &(extended_fault_info[i-1].fault_warning), 2);
//		LPUART_WriteBlocking(LPUART5, "\n", 1);
		display("Fault Warning", 13);
		displaydecimaldata8bit(&i, 1);
		display(": ", 2);
		displaydecimaldata16bit(&(extended_fault_info[i-1].fault_warning), 1);

		if(INPUT_MODE_CONFIGURATION_BROADCAST_FLAG == 1)
		{
			display("IMCB", 4);
			displaydecimaldata8bit(&i, 1);
			display(": ", 2);
			displaydecimaldata8bit(&(input_mode_configuration.input_mode_config), 1);
//			INPUT_MODE_CONFIGURATION_BROADCAST_FLAG = 0;
		}

		display("\r\n\r\n", 4);
//		display("\r\n", 2);
//		display("\r\n", 2);
		start_stop_over_undervoltage_conf[i-1].commanmd_receive_confirmation = 0;
		charging_module_state[i-1].charging_module_state = 0xff;
		extended_fault_info[i-1].module_state = 0xffff;
		}
		PLC_DISPLAY();
		OTHER_DATA_DISPLAY();
		}
		PLC_MODULE_OTHER_DATA_DISPLAY();
//		PLC_DISPLAY();

//		display("\r\n", 2);
//		display("GunStatus Display: ", 19);
//		displaydecimaldata8bit(&gunstatus_display, 1);
//		display("\r\n", 2);
//		display("GunStatus Display 2: ", 21);
//		displaydecimaldata8bit(&gunstatus2_display, 1);
//		display("\r\n", 2);
//		OTHER_DATA_DISPLAY();
//		chargingState();
//		PLC_RECEIVED_PARAMETER_RESET();
	}
}

void display_func_maxwell()
{
	if(!delay4Completed)
	{
		Delay4(1000000, &delay4Completed);
	}
	else
	{
		if(MODULE_CAN_TRANSFER_COMPLETE_FLAG)
		{
		delay4Completed = false;
		if(((evsedcstatus.EVSEStatusCode != 1 && chargeinfo.StateMachineState < 0x02) || chargeinfo.StateMachineState > 0x05) && ((evsedcstatus_1.EVSEStatusCode_1 != 1 && chargeinfo_1.StateMachineState_1 < 0x02) || chargeinfo_1.StateMachineState_1 > 0x05))
		{
			RFID_SENSING();
//		for(uint8_t i=1; i<=MODULE_MAX_ADDRESS; i++)
//		{
//			display(".....Module ", 11);
//			displaydecimaldata8bit(&i, 1);
//			display(".....\n\r\n\r", 9);
//			static uint16_t temp;
////		LPUART_WriteBlocking(LPUART5, "S", 1);
//		display("Alarm State", 11);
////		LPUART_WriteBlocking(LPUART5, &i, 1);
//		displaydecimaldata8bit(&i, 1);
//		display(": ", 2);
////		LPUART_WriteBlocking(LPUART5, &(charging_module_state[i-1].charging_module_state), 1);
//		displaydecimaldata32bit(&(maxwell_parameter[i-1].readalarmstatus), 1);
////		LPUART_WriteBlocking(LPUART5, "\n", 1);
//		display("\r\n", 2);
//		display("Boot", 4);
////		LPUART_WriteBlocking(LPUART5, &i, 1);
//		displaydecimaldata8bit(&i, 1);
//		display(": ", 2);
////		LPUART_WriteBlocking(LPUART5, &(charging_module_state[i-1].charging_module_state), 1);
//		displaydecimaldata32bit(&maxwell_parameter_intragroup_broadcast[i-1].setboot, 1);
////		LPUART_WriteBlocking(LPUART5, "\n", 1);
//		display("\r\n", 2);
//		display("TargetVol", 9);
////		LPUART_WriteBlocking(LPUART5, &i, 1);
//		displaydecimaldata8bit(&i, 1);
//		display(": ", 2);
////		LPUART_WriteBlocking(LPUART5, &(charging_module_state[i-1].charging_module_state), 1);
//		displaydecimaldata16bit(&evdcchargetargets.EVTargetVoltage, 1);
////		LPUART_WriteBlocking(LPUART5, "\n", 1);
//		display("\r\n", 2);
//		display("TargetCur", 9);
////		LPUART_WriteBlocking(LPUART5, &i, 1);
//		displaydecimaldata8bit(&i, 1);
//		display(": ", 2);
////		LPUART_WriteBlocking(LPUART5, &(charging_module_state[i-1].charging_module_state), 1);
//		displaydecimaldata16bit(&evdcchargetargets.EVTargetCurrent, 1);
////		LPUART_WriteBlocking(LPUART5, "\n", 1);
//		display("\r\n", 2);
//		display("Setcurrentlimit", 15);
////		LPUART_WriteBlocking(LPUART5, &i, 1);
//		displaydecimaldata8bit(&i, 1);
//		display(": ", 2);
//		temp = (uint16_t)(maxwell_parameter_intragroup_broadcast[i-1].setcurrentlimit * 100);
////		LPUART_WriteBlocking(LPUART5, &(charging_module_state[i-1].charging_module_state), 1);
//		displaydecimaldata16bit(&temp, 1);
////		LPUART_WriteBlocking(LPUART5, "\n", 1);
//		display("\r\n", 2);
//		display("Setoutputvoltage", 16);
////		LPUART_WriteBlocking(LPUART5, &i, 1);
//		displaydecimaldata8bit(&i, 1);
//		display(": ", 2);
//		temp = (uint16_t)maxwell_parameter_intragroup_broadcast[i-1].setoutputvoltage;
////		LPUART_WriteBlocking(LPUART5, &(charging_module_state[i-1].charging_module_state), 1);
//		displaydecimaldata16bit(&temp, 1);
////		LPUART_WriteBlocking(LPUART5, "\n", 1);
//		display("\r\n", 2);
////		LPUART_WriteBlocking(LPUART5, "V", 1);
////		LPUART_WriteBlocking(LPUART5, &i, 1);
////		LPUART_WriteBlocking(LPUART5, &(charging_module_state[i-1].charging_module_output_voltage), 4);
////		LPUART_WriteBlocking(LPUART5, "\n", 1);
//		display("EVSEPresentVoltage", 18);
////		LPUART_WriteBlocking(LPUART5, &i, 1);
//		displaydecimaldata8bit(&i, 1);
//		display(": ", 2);
////		LPUART_WriteBlocking(LPUART5, &(charging_module_state[i-1].charging_module_state), 1);
//		displaydecimaldata16bit(&evsedcstatus.EVSEPresentVoltage, 1);
////		LPUART_WriteBlocking(LPUART5, "\n", 1);
//		display("\r\n", 2);
//		display("EVSEPresentCurrent", 18);
////		LPUART_WriteBlocking(LPUART5, &i, 1);
//		displaydecimaldata8bit(&i, 1);
//		display(": ", 2);
////		LPUART_WriteBlocking(LPUART5, &(charging_module_state[i-1].charging_module_state), 1);
//		displaydecimaldata16bit(&evsedcstatus.EVSEPresentCurrent, 1);
////		LPUART_WriteBlocking(LPUART5, "\n", 1);
//		display("\r\n", 2);
//		display("Voltage", 7);
//		displaydecimaldata8bit(&i, 1);
//		display(": ", 2);
//		temp = (uint16_t)(readoutputvoltage[i-1]);
//		displaydecimaldata16bit(&temp, 1);
//		display("\r\n", 2);
////		LPUART_WriteBlocking(LPUART5, "I", 1);
////		LPUART_WriteBlocking(LPUART5, &i, 1);
////		LPUART_WriteBlocking(LPUART5, &(charging_module_state[i-1].charging_module_output_current), 4);
////		LPUART_WriteBlocking(LPUART5, "\n", 1);
//		display("Current", 7);
//		displaydecimaldata8bit(&i, 1);
//		display(": ", 2);
//		temp = (uint16_t)(readoutputcurrent[i-1]);
//		displaydecimaldata16bit(&temp, 1);
//		display("\r\n", 2);
//
//		display("Ambient Temperature", 19);
//		displaydecimaldata8bit(&i, 1);
//		display(": ", 2);
//		temp = (uint16_t)(maxwell_parameter[i-1].readpaneltemp);
//		displaydecimaldata16bit(&temp, 1);
//		display("\r\n", 2);
////		LPUART_WriteBlocking(LPUART5, "EXT-F-MS", 8);
////		LPUART_WriteBlocking(LPUART5, &i, 1);
////		LPUART_WriteBlocking(LPUART5, &(extended_fault_info[i-1].module_state), 2);
////		LPUART_WriteBlocking(LPUART5, "\n", 1);
//		display("PFC temperature", 15);
//		displaydecimaldata8bit(&i, 1);
//		display(": ", 2);
//		temp = (uint16_t)(maxwell_parameter[i-1].readPFCboardtemp);
//		displaydecimaldata16bit(&temp, 1);
//		display("\r\n", 2);
////		LPUART_WriteBlocking(LPUART5, "EXT-F-FW", 8);
////		LPUART_WriteBlocking(LPUART5, &i, 1);
////		LPUART_WriteBlocking(LPUART5, &(extended_fault_info[i-1].fault_warning), 2);
////		LPUART_WriteBlocking(LPUART5, "\n", 1);
//		display("DCDC temperature", 16);
//		displaydecimaldata8bit(&i, 1);
//		display(": ", 2);
//		temp = (uint16_t)(maxwell_parameter[i-1].readtempDCboard);
//		displaydecimaldata16bit(&temp, 1);
//		display("\r\n\r\n", 4);
////		display("\r\n", 2);
////		display("\r\n", 2);
////		maxwell_parameter[i-1].readalarmstatus = 0xffffffff;
//		}
//		PLC_DISPLAY();
//		OTHER_DATA_DISPLAY();
		}
		PLC_MODULE_OTHER_DATA_DISPLAY();
//		PLC_DISPLAY();
//		display("\r\n", 2);
//		display("GunStatus Display: ", 19);
//		displaydecimaldata8bit(&gunstatus_display, 1);
//		display("\r\n", 2);
//		display("GunStatus Display 2: ", 21);
//		displaydecimaldata8bit(&gunstatus2_display, 1);
//		display("\r\n", 2);
//		}
//		OTHER_DATA_DISPLAY();
//		chargingState();
//		PLC_RECEIVED_PARAMETER_RESET();
//		}
		}
	}
}

void OTHER_DATA_DISPLAY()
{
	display("\r\n", 2);
	display("GunStatus Display: ", 19);
	displaydecimaldata8bit(&gunstatus_display, 1);

	display("\r\n", 2);
	display("GunStatus Display 2: ", 21);
	displaydecimaldata8bit(&gunstatus2_display, 1);
	display("\r\n", 2);

	uint32_t temp;
//	uint32_t temp = SessionEnergyConsumption * 1000;
//	display("ENERGY CONSUMPTION: ", 20);
//	displaydecimaldata32bit(&temp, 1);
//	display("\r\n", 2);
//
//	temp = SessionEnergyConsumption2 * 1000;
//	display("ENERGY CONSUMPTION2: ", 21);
//	displaydecimaldata32bit(&temp, 1);
//	display("\r\n", 2);

//	display("AUTOCHARGE GUN COMMAND: ", 24);
//	displaydecimaldata8bit(&autocharge_gun_command, 1);
//	display("\r\n", 2);
//
//	display("AUTOCHARGE GUN COMMAND 2: ", 26);
//	displaydecimaldata8bit(&autocharge_gun_command2, 1);
//	display("\r\n", 2);
//
//	display("AUTOCHARGE MAC ID: ", 19);
//	displaydecimaldata64bit(&autocharge_macid, 1);
//	display("\r\n", 2);
//
//	display("AUTOCHARGE MAC FLAG: ", 21);
//	displaydecimaldata8bit((uint8_t*)&autocharge_authorize_mac_flag, 1);
//	display("\r\n", 2);

	display("GUNSTATUS: ", 11);
	displaydecimaldata8bit(&gunstatus, 1);
	display("\r\n", 2);

	display("GUNSTATUS2: ", 12);
	displaydecimaldata8bit(&gunstatus2, 1);
	display("\r\n", 2);

	display("GUNSTATUS DISPLAY FINISHED TIMEOUT: ", 36);
	displaydecimaldata8bit(&gunstatus_display_finished_timeout, 1);
	display("\r\n", 2);

	display("GUNSTATUS DISPLAY FINISHED TIMEOUT 2: ", 38);
	displaydecimaldata8bit(&gunstatus2_display_finished_timeout, 1);
	display("\r\n", 2);

	display("DCMETERCOMMCOUNTER: ", 20);
	displaydecimaldata8bit(&dcmetercommcounter, 1);
	display("\r\n", 2);

	display("DC2METERCOMMCOUNTER: ", 21);
	displaydecimaldata8bit(&dc2metercommcounter, 1);
	display("\r\n", 2);

	display("ACMETERCOMMCOUNTER: ", 20);
	displaydecimaldata8bit(&acmetercommcounter, 1);
	display("\r\n", 2);

	display("DATE: ", 6);
	displaydecimaldata8bit(&(date_time.day), 1);
	display("\r\n", 2);

	display("MONTH: ", 6);
	displaydecimaldata8bit(&(date_time.month), 1);
	display("\r\n", 2);

	display("YEAR: ", 6);
	displaydecimaldata16bit(&(date_time.year), 1);
	display("\r\n", 2);

	display("HOUR: ", 6);
	displaydecimaldata8bit(&(date_time.hour), 1);
	display("\r\n", 2);

	display("MINUTES: ", 9);
	displaydecimaldata8bit(&(date_time.minute), 1);
	display("\r\n", 2);

	display("SECONDS: ", 9);
	displaydecimaldata8bit(&(date_time.second), 1);
	display("\r\n", 2);

	display("GUN COMMAND: ", 13);
	displaydecimaldata8bit(&gun_command, 1);
	display("\r\n", 2);

	display("GUN COMMAND 2: ", 15);
	displaydecimaldata8bit(&gun_command2, 1);
	display("\r\n", 2);

	display("GUN SELECTION: ", 15);
	displaydecimaldata8bit(&gunselection, 1);
	display("\r\n", 2);

//	display("PEMcommflag: ", 13);
//	displaydecimaldata8bit(&PEMcommflag[0], 1);
//	display("\r\n", 2);
//
//	display("PEMcommflag2: ", 14);
//	displaydecimaldata8bit(&PEMcommflag[1], 1);
//	display("\r\n", 2);

	display("CountActiveModule1: ", 20);
	temp = countactivemodule * 100;
	displaydecimaldata32bit(&temp, 1);
	display("\r\n", 2);

	display("CountActiveModule2: ", 20);
	temp = countactivemodule2 * 100;
	displaydecimaldata32bit(&temp, 1);
	display("\r\n", 2);

	display("PLUGGEDIN: ", 11);
	displaydecimaldata8bit(&pluggedIN, 1);
	display("\r\n", 2);

	display("PLUGGEDIN2: ", 12);
	displaydecimaldata8bit(&pluggedIN2, 1);
	display("\r\n", 2);

	display("PLCFLAG1: ", 10);
	displaydecimaldata8bit(&plcresetongunconnectionflag[0], 1);
	display("\r\n", 2);

	display("PLCFLAG2: ", 10);
	displaydecimaldata8bit(&unplug_delay_display[0], 1);
	display("\r\n", 2);

	display("PLCFLAG3: ", 10);
	displaydecimaldata8bit(&plcresetongunconnectionflag[1], 1);
	display("\r\n", 2);

	display("PLCFLAG4: ", 10);
	displaydecimaldata8bit(&unplug_delay_display[1], 1);
	display("\r\n", 2);

//	display("EVSEMAXPOWER: ", 14);
//	displaydecimaldata32bit(&evsedcmaxlimit.EVSEMaxPower, 1);
//	display("\r\n", 2);
//
//	display("EVSEMAXVOLTAGE: ", 16);
//	displaydecimaldata16bit(&evsedcmaxlimit.EVSEMaxVoltage, 1);
//	display("\r\n", 2);
//
//	display("EVSEMAXCURRENT: ", 16);
//	displaydecimaldata16bit(&evsedcmaxlimit.EVSEMaxCurrent, 1);
//	display("\r\n", 2);

	display("RFID STATUS: ", 13);
	displaydecimaldata16bit(&rfid_auth_flag, 1);
	display("\r\n", 2);

//	display("TEMP RFID: ", 11);
//	displaydecimaldata64bit(&temp_rfid, 1);
//	display("\r\n", 2);

}

void PLC_MODULE_OTHER_DATA_DISPLAY()
{

//	if(LAST_MODULE_COUNTER_FLAG4 != MODULE_COUNTER_FLAG4)
//	{
//		display("MODULE DATA: ", 13);
//		displaydecimaldata8bit(&MODULE_TRANSMIT_FRAME[0], MODULE_TRANSMIT_FRAME_COUNTER);
//		display("\r\n", 2);
//		for(int i = 0; i<MODULE_TRANSMIT_FRAME_COUNTER; i++)
//			MODULE_TRANSMIT_FRAME[i] = 0;
//		MODULE_TRANSMIT_FRAME_COUNTER = 0;
//		LAST_MODULE_COUNTER_FLAG4 = MODULE_COUNTER_FLAG4;
//	}
	if(moduleType == Maxwell && ((evsedcstatus.EVSEStatusCode != 1 && chargeinfo.StateMachineState < 0x02) || chargeinfo.StateMachineState > 0x05) && ((evsedcstatus_1.EVSEStatusCode_1 != 1 && chargeinfo_1.StateMachineState_1 < 0x02) || chargeinfo_1.StateMachineState_1 > 0x05))
	{
	display("\r\n", 2);
	display("GunStatus Display: ", 19);
	displaydecimaldata8bit(&gunstatus_display, 1);
	display("\r\n", 2);
	display("GunStatus Display 2: ", 21);
	displaydecimaldata8bit(&gunstatus2_display, 1);
	display("\r\n", 2);
	if(chargeinfo.StateMachineState == 6)
	{
			display("TargetCur: ", 11);
			displaydecimaldata16bit(&evdcchargetargets.EVTargetCurrent, 1);
			display("\r\n", 2);
	}
	if(chargeinfo_1.StateMachineState_1 == 6)
	{
			display("TargetCur 2: ", 13);
			displaydecimaldata16bit(&evdcchargetargets_1.EVTargetCurrent_1, 1);
			display("\r\n", 2);
	}
	for(uint8_t i=1; i<=MODULE_MAX_ADDRESS; i++)
	{
			static uint16_t temp;
			display("Current", 7);
			displaydecimaldata8bit(&i, 1);
			display(": ", 2);
			temp = (uint16_t)(readoutputcurrent[i-1]);
			displaydecimaldata16bit(&temp, 1);
			display("\r\n", 2);
	}
	if(!ACCONTACTORFIRSTTIMEON)
	{
		display("DATE: ", 6);
		displaydecimaldata8bit(&(date_time.day), 1);
		display("\r\n", 2);

		display("MONTH: ", 6);
		displaydecimaldata8bit(&(date_time.month), 1);
		display("\r\n", 2);

		display("YEAR: ", 6);
		displaydecimaldata16bit(&(date_time.year), 1);
		display("\r\n", 2);

		display("HOUR: ", 6);
		displaydecimaldata8bit(&(date_time.hour), 1);
		display("\r\n", 2);

		display("MINUTES: ", 9);
		displaydecimaldata8bit(&(date_time.minute), 1);
		display("\r\n", 2);

		display("SECONDS: ", 9);
		displaydecimaldata8bit(&(date_time.second), 1);
		display("\r\n", 2);
	}
	}
	if(LAST_PLC_COUNTER_FLAG2 != PLC_COUNTER_FLAG2)
	{
//	if(((evsedcstatus.EVSEStatusCode != 1 && chargeinfo.StateMachineState < 0x02) || chargeinfo.StateMachineState > 0x05) && ((evsedcstatus_1.EVSEStatusCode_1 != 1 && chargeinfo_1.StateMachineState_1 < 0x02) || chargeinfo_1.StateMachineState_1 > 0x05))
//	{
	if(((evsedcstatus.EVSEStatusCode != 0x01 || chargeinfo.StateMachineState == 0x06) && (evsedcstatus_1.EVSEStatusCode_1 != 0x01 || chargeinfo_1.StateMachineState_1 == 0x06)) || gunstatus == 3 || gunstatus2 == 3)
	{
	display(".....PLC RECEIVED ID.....\n\r", 27);
	displaydecimaldata32bit(&PLC_ID_array[0], COUNTER);
	display("\r\n\r\n", 4);
	}
	for(int i = 0; i<COUNTER; i++)
		PLC_ID_array[i] = 0;
	COUNTER = 0;
	LAST_PLC_COUNTER_FLAG2 = PLC_COUNTER_FLAG2;
	}

	if(LAST_PLC_COUNTER_FLAG4 != PLC_COUNTER_FLAG4)
	{
//	if(((evsedcstatus.EVSEStatusCode != 1 && chargeinfo.StateMachineState < 0x02) || chargeinfo.StateMachineState > 0x05) && ((evsedcstatus_1.EVSEStatusCode_1 != 1 && chargeinfo_1.StateMachineState_1 < 0x02) || chargeinfo_1.StateMachineState_1 > 0x05))
//	{
	if(((evsedcstatus.EVSEStatusCode != 0x01 || chargeinfo.StateMachineState == 0x06) && (evsedcstatus_1.EVSEStatusCode_1 != 0x01 || chargeinfo_1.StateMachineState_1 == 0x06)) || gunstatus == 3 || gunstatus2 == 3)
	{
	display(".....PLC TRANSMIT ID.....\n\r", 27);
	displaydecimaldata32bit(&PLC_TRANSMIT_ID_array[0], TRANSMIT_COUNTER);
	display("\r\n\r\n", 4);
	}
	for(int i = 0; i<TRANSMIT_COUNTER; i++)
		PLC_TRANSMIT_ID_array[i] = 0;
	TRANSMIT_COUNTER = 0;
	LAST_PLC_COUNTER_FLAG4 = PLC_COUNTER_FLAG4;
	}

//	display("PLC Flag 1: ", 12);
//	displaydecimaldata32bit(&PLC_COUNTER_FLAG, 1);
//	display("\r\n", 2);
//	display("PLC Flag 2: ", 12);
//	displaydecimaldata32bit(&PLC_COUNTER_FLAG2, 1);
//	display("\r\n", 2);
//	display("PLC Flag 3: ", 12);
//	displaydecimaldata32bit(&PLC_COUNTER_FLAG3, 1);
//	display("\r\n", 2);
//	display("PLC Flag 4: ", 12);
//	displaydecimaldata32bit(&PLC_COUNTER_FLAG4, 1);
//	display("\r\n", 2);
//	display("module Flag 3: ", 15);
//	displaydecimaldata32bit(&MODULE_COUNTER_FLAG3, 1);
//	display("\r\n", 2);
//	display("module Flag 4: ", 15);
//	displaydecimaldata32bit(&MODULE_COUNTER_FLAG4, 1);
//	display("\r\n", 2);
//	display("Module Received Counter: ", 25);
//	displaydecimaldata32bit(&MODULE_RECEIVED_COUNTER, 1);
//	display("\r\n", 2);

}


void PLC_DISPLAY()
{
	display(".....PLC 1 info.....\n\r\n\r", 24);
//	display("SLACInfo\n\r", 10);
//	display("QCASWVERSIONPATCH: ", 19);
//	displaydecimaldata8bit(&slacinfo.QcaSwVersionPatch, 1);
//	display("\r\n", 2);
//	display("QCASWVERSIONMINOR: ", 19);
//	displaydecimaldata8bit(&slacinfo.QcaSwVersionMinor, 1);
//	display("\r\n", 2);
//	display("QCASWVERSIONMAJOR: ", 19);
//	displaydecimaldata8bit(&slacinfo.QcaSwVersionMajor, 1);
//	display("\r\n", 2);
//	display("MEASUREDATTENUATION: ", 21);
//	displaydecimaldata8bit(&slacinfo.MeasuredAttenuation, 1);
//	display("\r\n", 2);
//	display("QCASWENUM: ", 11);
//	displaydecimaldata8bit(&slacinfo.QcaSwEnum, 1);
//	display("\r\n", 2);
//	display("QCASLACCONFIG: ", 15);
//	displaydecimaldata8bit(&slacinfo.QcaSlacConfig, 1);
//	display("\r\n", 2);
//	display("SLACLINKSTATUS: ", 16);
//	displaydecimaldata8bit(&slacinfo.SLACLinkStatus, 1);
//	display("\r\n", 2);

//	display("HARDWARESTATUS\n\r", 16);
//	display("GPIO7STATUS: ", 13);
//	displaydecimaldata8bit(&hardwarestatus.GPIO7Status, 1);
//	display("\r\n", 2);
//	display("GPIO6STATUS: ", 13);
//	displaydecimaldata8bit(&hardwarestatus.GPIO6Status, 1);
//	display("\r\n", 2);
//	display("GPIO5STATUS: ", 13);
//	displaydecimaldata8bit(&hardwarestatus.GPIO5Status, 1);
//	display("\r\n", 2);
//	display("GPIO4STATUS: ", 13);
//	displaydecimaldata8bit(&hardwarestatus.GPIO4Status, 1);
//	display("\r\n", 2);
//	display("GPIO7ADCVAL: ", 13);
//	displaydecimaldata16bit(&hardwarestatus.GPIO7ADCValue, 1);
//	display("\r\n", 2);
//	display("GPIO3STATUS: ", 13);
//	displaydecimaldata8bit(&hardwarestatus.GPIO3Status, 1);
//	display("\r\n", 2);
//	display("GPIO2STATUS: ", 13);
//	displaydecimaldata8bit(&hardwarestatus.GPIO2Status, 1);
//	display("\r\n", 2);
//	display("GPIO2ADCVAL: ", 13);
//	displaydecimaldata16bit(&hardwarestatus.GPIO2ADCValue, 1);
//	display("\r\n", 2);

//	display("EVMACADDR: ", 11);
//	displaydecimaldata64bit(&evmacaddress_0.evmacaddress, 1);
//	display("\r\n", 2);

	display(".....EVDCENERGYLIMITS.....\n\r", 28);
	display("EVENERGYREQUEST\n\r", 17);
	displaydecimaldata32bit(&evdcenergylimits.EVEnergyRequest, 1);
	display("\r\n", 2);
	display("EVENERGYCAPACITY: ", 18);
	displaydecimaldata32bit(&evdcenergylimits.EVEnergyCapacity, 1);
	display("\r\n\r\n", 4);

//	display("BOOTCONFIG: ", 12);
//	displaydecimaldata8bit(&bootconfig.BootloaderVersion, 1);
//	display("\r\n", 2);

	display(".....ERRORCODES.....\n\r", 22);
	display("ERRORCODE3: ", 12);
	displaydecimaldata8bit(&errorcodes.ErrorCode3, 1);
	display("\r\n", 2);
	display("INTERFACE3: ", 12);
	displaydecimaldata8bit(&errorcodes.Interface3, 1);
	display("\r\n", 2);
	display("SEVERITY3: ", 11);
	displaydecimaldata8bit(&errorcodes.Severity3, 1);
	display("\r\n", 2);
	display("CATEGORY3: ", 11);
	displaydecimaldata8bit(&errorcodes.Category3, 1);
	display("\r\n", 2);
	display("ERRORCODE2: ", 12);
	displaydecimaldata8bit(&errorcodes.ErrorCode2, 1);
	display("\r\n", 2);
	display("INTERFACE2: ", 12);
	displaydecimaldata8bit(&errorcodes.Interface2, 1);
	display("\r\n", 2);
	display("SEVERITY2: ", 11);
	displaydecimaldata8bit(&errorcodes.Severity2, 1);
	display("\r\n", 2);
	display("CATEGORY2: ", 11);
	displaydecimaldata8bit(&errorcodes.Category2, 1);
	display("\r\n", 2);
	display("ERRORCODE1: ", 12);
	displaydecimaldata8bit(&errorcodes.ErrorCode1, 1);
	display("\r\n", 2);
	display("INTERFACE1: ", 12);
	displaydecimaldata8bit(&errorcodes.Interface1, 1);
	display("\r\n", 2);
	display("SEVERITY1: ", 11);
	displaydecimaldata8bit(&errorcodes.Severity1, 1);
	display("\r\n", 2);
	display("CATEGORY1: ", 11);
	displaydecimaldata8bit(&errorcodes.Category1, 1);
	display("\r\n", 2);
	display("ERRORCODE0: ", 12);
	displaydecimaldata8bit(&errorcodes.ErrorCode0, 1);
	display("\r\n", 2);
	display("INTERFACE0: ", 12);
	displaydecimaldata8bit(&errorcodes.Interface0, 1);
	display("\r\n", 2);
	display("SEVERITY0: ", 11);
	displaydecimaldata8bit(&errorcodes.Severity0, 1);
	display("\r\n", 2);
	display("CATEGORY0: ", 11);
	displaydecimaldata8bit(&errorcodes.Category0, 1);
	display("\r\n\r\n", 4);

	display(".....CHARGEINFO.....\n\r", 22);
	display("DIODEPRESENCE: ", 15);
	displaydecimaldata8bit(&chargeinfo.DiodePresence, 1);
	display("\r\n", 2);
	display("TCPSTATUS: ", 11);
	displaydecimaldata8bit(&chargeinfo.TCPStatus, 1);
	display("\r\n", 2);
	display("ALIVECOUNTER: ", 14);
	displaydecimaldata8bit(&chargeinfo.AliveCounter, 1);
	display("\r\n", 2);
	display("CONTROLPILOTSTATE: ", 19);
	displaydecimaldata8bit(&chargeinfo.ControlPilotState, 1);
	display("\r\n", 2);
	display("ACTUALCHARGEPROTOCOL: ", 22);
	displaydecimaldata8bit(&chargeinfo.ActualChargeProtocol, 1);
	display("\r\n", 2);
	display("PROXIMITYPINSTATE: ", 19);
	displaydecimaldata8bit(&chargeinfo.ProximityPinState, 1);
	display("\r\n", 2);
	display("STATEMACHINESTATE: ", 19);
	displaydecimaldata8bit(&chargeinfo.StateMachineState, 1);
	display("\r\n", 2);
	display("CONTROLPILOTDUTYCYCLE: ", 23);
	displaydecimaldata8bit(&chargeinfo.ControlPilotDutyCycle, 1);
	display("\r\n\r\n", 4);

	display(".....EVSTATUSDISPLAY.....\n\r", 27);
	display("EVTIMETOFULLSOC: ", 17);
	displaydecimaldata32bit(&evstatusdisplay.EVTimeToFullSoC, 1);
	display("\r\n", 2);
	display("EVREADY: ", 9);
	displaydecimaldata8bit(&evstatusdisplay.EVReady, 1);
	display("\r\n", 2);
	display("EVTIMETOBULKSOC: ", 17);
	displaydecimaldata32bit(&evstatusdisplay.EVTimeToBulkSoC, 1);
	display("\r\n", 2);
	display("EVRESSCONDITIONING: ", 20);
	displaydecimaldata8bit(&evstatusdisplay.EVRESSConditioning, 1);
	display("\r\n", 2);
	display("EVCABINCONDITIONING: ", 21);
	displaydecimaldata8bit(&evstatusdisplay.EVCabinConditioning, 1);
	display("\r\n", 2);
	display("EVERRORCODE: ", 13);
	displaydecimaldata8bit(&evstatusdisplay.EVErrorCode, 1);
	display("\r\n", 2);
	display("EVBULKCHARGINGCOMPLETE: ", 24);
	displaydecimaldata8bit(&evstatusdisplay.EVBulkChargingComplete, 1);
	display("\r\n", 2);
	display("EVCHARGINGCOMPLETE: ", 20);
	displaydecimaldata8bit(&evstatusdisplay.EVChargingComplete, 1);
	display("\r\n", 2);
	display("EVSOC: ", 7);
	displaydecimaldata8bit(&evstatusdisplay.EVSoC, 1);
	display("\r\n\r\n", 4);

	display(".....EVDCCHARGETARGETS.....\n\r", 29);
	display("EVPRECHARGEVOLTAGE: ", 20);
	displaydecimaldata16bit(&evdcchargetargets.EVPreChargeVoltage, 1);
	display("\r\n", 2);
	display("EVTARGETVOLTAGE: ", 17);
	displaydecimaldata16bit(&evdcchargetargets.EVTargetVoltage, 1);
	display("\r\n", 2);
	display("EVTARGETCURRENT: ", 17);
	displaydecimaldata16bit(&evdcchargetargets.EVTargetCurrent, 1);
	display("\r\n\r\n", 4);

	display(".....EVDCMAXLIMITS.....\n\r", 25);
	display("EVBULKSOC: ", 11);
	displaydecimaldata8bit(&evdcmaxlimits.EVBulkSoC, 1);
	display("\r\n", 2);
	display("EVFULLSOC: ", 11);
	displaydecimaldata8bit(&evdcmaxlimits.EVFullSoC, 1);
	display("\r\n", 2);
	display("EVMAXVOLTAGE: ", 14);
	displaydecimaldata16bit(&evdcmaxlimits.EVMaxVoltage, 1);
	display("\r\n", 2);
	display("EVMAXPOWER: ", 12);
	displaydecimaldata32bit(&evdcmaxlimits.EVMaxPower, 1);
	display("\r\n", 2);
	display("EVMAXCURRENT: ", 14);
	displaydecimaldata16bit(&evdcmaxlimits.EVMaxCurrent, 1);
	display("\r\n\r\n", 4);

//	display("SOFTWAREINFO\n\r", 14);
//	display("SOFTWAREVERSIONHASH: ", 21);
//	displaydecimaldata32bit(&softwareinfo.SoftwareVersionHash, 1);
//	display("\r\n", 2);
//	display("SOFTWAREVERSIONCONFIG: ", 23);
//	displaydecimaldata8bit(&softwareinfo.SoftwareVersionConfig, 1);
//	display("\r\n", 2);
//	display("SOFTWAREVERSIONPATCH: ", 22);
//	displaydecimaldata8bit(&softwareinfo.SoftwareVersionPatch, 1);
//	display("\r\n", 2);
//	display("SOFTWAREVERSIONMINOR: ", 22);
//	displaydecimaldata8bit(&softwareinfo.SoftwareVersionMinor, 1);
//	display("\r\n", 2);
//	display("SOFTWAREVERSIONMAJOR: ", 22);
//	displaydecimaldata8bit(&softwareinfo.SoftwareVersionMajor, 1);
//	display("\r\n", 2);
	display(".....PLC 2 info.....\n\r\n\r", 24);
//	display("SLACInfo2\n\r", 11);
//	display("QCASWVERSIONPATCH: ", 19);
//	displaydecimaldata8bit(&slacinfo_1.QcaSwVersionPatch_1, 1);
//	display("\r\n", 2);
//	display("QCASWVERSIONMINOR: ", 19);
//	displaydecimaldata8bit(&slacinfo_1.QcaSwVersionMinor_1, 1);
//	display("\r\n", 2);
//	display("QCASWVERSIONMAJOR: ", 19);
//	displaydecimaldata8bit(&slacinfo_1.QcaSwVersionMajor_1, 1);
//	display("\r\n", 2);
//	display("MEASUREDATTENUATION: ", 21);
//	displaydecimaldata8bit(&slacinfo_1.MeasuredAttenuation_1, 1);
//	display("\r\n", 2);
//	display("QCASWENUM: ", 11);
//	displaydecimaldata8bit(&slacinfo_1.QcaSwEnum_1, 1);
//	display("\r\n", 2);
//	display("QCASLACCONFIG: ", 15);
//	displaydecimaldata8bit(&slacinfo_1.QcaSlacConfig_1, 1);
//	display("\r\n", 2);
//	display("SLACLINKSTATUS: ", 16);
//	displaydecimaldata8bit(&slacinfo_1.SLACLinkStatus_1, 1);
//	display("\r\n", 2);

//	display("HARDWARESTATUS2\n\r", 17);
//	display("GPIO7STATUS: ", 13);
//	displaydecimaldata8bit(&hardwarestatus_1.GPIO7Status_1, 1);
//	display("\r\n", 2);
//	display("GPIO6STATUS: ", 13);
//	displaydecimaldata8bit(&hardwarestatus_1.GPIO6Status_1, 1);
//	display("\r\n", 2);
//	display("GPIO5STATUS: ", 13);
//	displaydecimaldata8bit(&hardwarestatus_1.GPIO5Status_1, 1);
//	display("\r\n", 2);
//	display("GPIO4STATUS: ", 13);
//	displaydecimaldata8bit(&hardwarestatus_1.GPIO4Status_1, 1);
//	display("\r\n", 2);
//	display("GPIO7ADCVAL: ", 13);
//	displaydecimaldata16bit(&hardwarestatus_1.GPIO7ADCValue_1, 1);
//	display("\r\n", 2);
//	display("GPIO3STATUS: ", 13);
//	displaydecimaldata8bit(&hardwarestatus_1.GPIO3Status_1, 1);
//	display("\r\n", 2);
//	display("GPIO2STATUS: ", 13);
//	displaydecimaldata8bit(&hardwarestatus_1.GPIO2Status_1, 1);
//	display("\r\n", 2);
//	display("GPIO2ADCVAL: ", 13);
//	displaydecimaldata16bit(&hardwarestatus_1.GPIO2ADCValue_1, 1);
//	display("\r\n", 2);

//	display("EVMACADDR2: ", 12);
//	displaydecimaldata64bit(&evmacaddress_1.evmacaddress_1, 1);
//	display("\r\n", 2);

	display(".....EVDCENERGYLIMITS2.....\n\r", 29);
	display("EVENERGYREQUEST\n\r", 17);
	displaydecimaldata32bit(&evdcenergylimits_1.EVEnergyRequest_1, 1);
	display("\r\n", 2);
	display("EVENERGYCAPACITY: ", 18);
	displaydecimaldata32bit(&evdcenergylimits_1.EVEnergyCapacity_1, 1);
	display("\r\n\r\n", 4);

//	display("BOOTCONFIG2: ", 13);
//	displaydecimaldata8bit(&bootconfig_1.BootloaderVersion_1, 1);
//	display("\r\n", 2);

	display(".....ERRORCODES2.....\n\r", 23);
	display("ERRORCODE3: ", 12);
	displaydecimaldata8bit(&errorcodes_1.ErrorCode3_1, 1);
	display("\r\n", 2);
	display("INTERFACE3: ", 12);
	displaydecimaldata8bit(&errorcodes_1.Interface3_1, 1);
	display("\r\n", 2);
	display("SEVERITY3: ", 11);
	displaydecimaldata8bit(&errorcodes_1.Severity3_1, 1);
	display("\r\n", 2);
	display("CATEGORY3: ", 11);
	displaydecimaldata8bit(&errorcodes_1.Category3_1, 1);
	display("\r\n", 2);
	display("ERRORCODE2: ", 12);
	displaydecimaldata8bit(&errorcodes_1.ErrorCode2_1, 1);
	display("\r\n", 2);
	display("INTERFACE2: ", 12);
	displaydecimaldata8bit(&errorcodes_1.Interface2_1, 1);
	display("\r\n", 2);
	display("SEVERITY2: ", 11);
	displaydecimaldata8bit(&errorcodes_1.Severity2_1, 1);
	display("\r\n", 2);
	display("CATEGORY2: ", 11);
	displaydecimaldata8bit(&errorcodes_1.Category2_1, 1);
	display("\r\n", 2);
	display("ERRORCODE1: ", 12);
	displaydecimaldata8bit(&errorcodes_1.ErrorCode1_1, 1);
	display("\r\n", 2);
	display("INTERFACE1: ", 12);
	displaydecimaldata8bit(&errorcodes_1.Interface1_1, 1);
	display("\r\n", 2);
	display("SEVERITY1: ", 11);
	displaydecimaldata8bit(&errorcodes_1.Severity1_1, 1);
	display("\r\n", 2);
	display("CATEGORY1: ", 11);
	displaydecimaldata8bit(&errorcodes_1.Category1_1, 1);
	display("\r\n", 2);
	display("ERRORCODE0: ", 12);
	displaydecimaldata8bit(&errorcodes_1.ErrorCode0_1, 1);
	display("\r\n", 2);
	display("INTERFACE0: ", 12);
	displaydecimaldata8bit(&errorcodes_1.Interface0_1, 1);
	display("\r\n", 2);
	display("SEVERITY0: ", 11);
	displaydecimaldata8bit(&errorcodes_1.Severity0_1, 1);
	display("\r\n", 2);
	display("CATEGORY0: ", 11);
	displaydecimaldata8bit(&errorcodes_1.Category0_1, 1);
	display("\r\n\r\n", 4);

	display(".....CHARGEINFO2.....\n\r", 23);
	display("DIODEPRESENCE: ", 15);
	displaydecimaldata8bit(&chargeinfo_1.DiodePresence_1, 1);
	display("\r\n", 2);
	display("TCPSTATUS: ", 11);
	displaydecimaldata8bit(&chargeinfo_1.TCPStatus_1, 1);
	display("\r\n", 2);
	display("ALIVECOUNTER: ", 14);
	displaydecimaldata8bit(&chargeinfo_1.AliveCounter_1, 1);
	display("\r\n", 2);
	display("CONTROLPILOTSTATE: ", 19);
	displaydecimaldata8bit(&chargeinfo_1.ControlPilotState_1, 1);
	display("\r\n", 2);
	display("ACTUALCHARGEPROTOCOL: ", 22);
	displaydecimaldata8bit(&chargeinfo_1.ActualChargeProtocol_1, 1);
	display("\r\n", 2);
	display("PROXIMITYPINSTATE: ", 19);
	displaydecimaldata8bit(&chargeinfo_1.ProximityPinState_1, 1);
	display("\r\n", 2);
	display("STATEMACHINESTATE: ", 19);
	displaydecimaldata8bit(&chargeinfo_1.StateMachineState_1, 1);
	display("\r\n", 2);
	display("CONTROLPILOTDUTYCYCLE: ", 23);
	displaydecimaldata8bit(&chargeinfo_1.ControlPilotDutyCycle_1, 1);
	display("\r\n\r\n", 4);

	display(".....EVSTATUSDISPLAY2.....\n\r", 28);
	display("EVTIMETOFULLSOC: ", 17);
	displaydecimaldata32bit(&evstatusdisplay_1.EVTimeToFullSoC_1, 1);
	display("\r\n", 2);
	display("EVREADY: ", 9);
	displaydecimaldata8bit(&evstatusdisplay_1.EVReady_1, 1);
	display("\r\n", 2);
	display("EVTIMETOBULKSOC: ", 17);
	displaydecimaldata32bit(&evstatusdisplay_1.EVTimeToBulkSoC_1, 1);
	display("\r\n", 2);
	display("EVRESSCONDITIONING: ", 20);
	displaydecimaldata8bit(&evstatusdisplay_1.EVRESSConditioning_1, 1);
	display("\r\n", 2);
	display("EVCABINCONDITIONING: ", 21);
	displaydecimaldata8bit(&evstatusdisplay_1.EVCabinConditioning_1, 1);
	display("\r\n", 2);
	display("EVERRORCODE: ", 13);
	displaydecimaldata8bit(&evstatusdisplay_1.EVErrorCode_1, 1);
	display("\r\n", 2);
	display("EVBULKCHARGINGCOMPLETE: ", 24);
	displaydecimaldata8bit(&evstatusdisplay_1.EVBulkChargingComplete_1, 1);
	display("\r\n", 2);
	display("EVCHARGINGCOMPLETE: ", 20);
	displaydecimaldata8bit(&evstatusdisplay_1.EVChargingComplete_1, 1);
	display("\r\n", 2);
	display("EVSOC: ", 7);
	displaydecimaldata8bit(&evstatusdisplay_1.EVSoC_1, 1);
	display("\r\n\r\n", 4);

	display(".....EVDCCHARGETARGETS2.....\n\r", 30);
	display("EVPRECHARGEVOLTAGE: ", 20);
	displaydecimaldata16bit(&evdcchargetargets_1.EVPreChargeVoltage_1, 1);
	display("\r\n", 2);
	display("EVTARGETVOLTAGE: ", 17);
	displaydecimaldata16bit(&evdcchargetargets_1.EVTargetVoltage_1, 1);
	display("\r\n", 2);
	display("EVTARGETCURRENT: ", 17);
	displaydecimaldata16bit(&evdcchargetargets_1.EVTargetCurrent_1, 1);
	display("\r\n\r\n", 4);

	display(".....EVDCMAXLIMITS2.....\n\r", 26);
	display("EVBULKSOC: ", 11);
	displaydecimaldata8bit(&evdcmaxlimits_1.EVBulkSoC_1, 1);
	display("\r\n", 2);
	display("EVFULLSOC: ", 11);
	displaydecimaldata8bit(&evdcmaxlimits_1.EVFullSoC_1, 1);
	display("\r\n", 2);
	display("EVMAXVOLTAGE: ", 14);
	displaydecimaldata16bit(&evdcmaxlimits_1.EVMaxVoltage_1, 1);
	display("\r\n", 2);
	display("EVMAXPOWER: ", 12);
	displaydecimaldata32bit(&evdcmaxlimits_1.EVMaxPower_1, 1);
	display("\r\n", 2);
	display("EVMAXCURRENT: ", 14);
	displaydecimaldata16bit(&evdcmaxlimits_1.EVMaxCurrent_1, 1);
	display("\r\n\r\n", 4);

//	display("SOFTWAREINFO2\n\r", 15);
//	display("SOFTWAREVERSIONHASH: ", 21);
//	displaydecimaldata32bit(&softwareinfo_1.SoftwareVersionHash_1, 1);
//	display("\r\n", 2);
//	display("SOFTWAREVERSIONCONFIG: ", 23);
//	displaydecimaldata8bit(&softwareinfo_1.SoftwareVersionConfig_1, 1);
//	display("\r\n", 2);
//	display("SOFTWAREVERSIONPATCH: ", 22);
//	displaydecimaldata8bit(&softwareinfo_1.SoftwareVersionPatch_1, 1);
//	display("\r\n", 2);
//	display("SOFTWAREVERSIONMINOR: ", 22);
//	displaydecimaldata8bit(&softwareinfo_1.SoftwareVersionMinor_1, 1);
//	display("\r\n", 2);
//	display("SOFTWAREVERSIONMAJOR: ", 22);
//	displaydecimaldata8bit(&softwareinfo_1.SoftwareVersionMajor_1, 1);
//	display("\r\n", 2);
}

void communication_routine_change()
{
	switch(last_CommSelection)
	{
		case 0:
			CommSelection = 2;
			break;
		case 2:
			CommSelection = 1;
			break;
		case 1:
			CommSelection = 3;
			break;
		case 3:
			CommSelection = 4;
			break;
		case 4:
			CommSelection = 0;
			break;
//		case 6:
//			CommSelection = 0;
//			break;
		default:
			break;
	}
}

void charging_duration_print()
{
	if(TIME_COUNTER_GUN1 > 99999)
	{
		SEC_COUNTER_GUN1++;
		TIME_COUNTER_GUN1 = 0;
	}
	if(SEC_COUNTER_GUN1 > 59)
	{
		mins++;
		SEC_COUNTER_GUN1 = 0;
	}
	if(mins > 59)
	{
		hrs++;
		mins = 0;
	}

	if(TIME_COUNTER_GUN2 > 99999)
	{
		SEC_COUNTER_GUN2++;
		TIME_COUNTER_GUN2 = 0;
	}
	if(SEC_COUNTER_GUN2 > 59)
	{
		mins2++;
		SEC_COUNTER_GUN2 = 0;
	}
	if(mins2 > 59)
	{
		hrs2++;
		mins2 = 0;
	}
}

void waiting_for_plc_comm()
{
	if(waiting_time_check_plc_comm[0])
	{
			if(!delay49Completed)
			{
				Delay25(10000000, &delay49Completed);
			}
			else
			{
				delay49Completed = false;
				waiting_time_check_plc_comm[0] = false;
			}
	}
	if(waiting_time_check_plc_comm[1])
	{
			if(!delay50Completed)
			{
				Delay26(10000000, &delay50Completed);
			}
			else
			{
				delay50Completed = false;
				waiting_time_check_plc_comm[1] = false;
			}
	}
}

void RFIDResetTimeout()
{
	if(!delay47Completed)
	{
		Delay24(30000000, &delay47Completed);
	}
	else
	{
		if(1 == GPIO_PinRead(GPIO2, 27))
			GPIO_PinWrite(GPIO2, 27, 0);
		if(!delay48Completed)
		{
			Delay24(500000, &delay48Completed);
		}
		else
		{
			delay47Completed = false;
			delay48Completed = false;
			if(0 == GPIO_PinRead(GPIO2, 27))
				GPIO_PinWrite(GPIO2, 27, 1);
		}
	}
}

void oneminutetimeoutondisconnect()
{
	if(chargeinfo.StateMachineState == 0x00 && charginginitiateflag == 0)
	{
		if(!delay45Completed)
		{
			Delay22(60000000, &delay45Completed);
		}
		else
		{
			delay45Completed = false;
			charginginitiateflag = 1;
//			unplug_delay_display[0] = 0;
		}
	}
	else
	{
		delay45Completed = false;
		delay22flag = false;
	}
	if(chargeinfo_1.StateMachineState_1 == 0x00 && charginginitiateflag2 == 0)
	{
		if(!delay46Completed)
		{
			Delay23(60000000, &delay46Completed);
		}
		else
		{
			delay46Completed = false;
			charginginitiateflag2 = 1;
//			unplug_delay_display[1] = 0;
		}
	}
	else
	{
		delay46Completed = false;
		delay23flag = false;
	}
}

void rectifier_fault_detection_waittime()
{
	if(ACCONTACTORFIRSTTIMEON && !rectifier_fault_detect_on)
	{
		if(!delay51Completed)
		{
			Delay27(PEM_FAULT_SENSING_WAITIME, &delay51Completed);
		}
		else
		{
			delay51Completed = false;
			rectifier_fault_detect_on = 1;
		}
	}
	else
	{
		delay51Completed = false;
		delay27flag = false;
	}
}

void overcurrent_trip_vehicle_side_manage()
{
//	if((evdcchargetargets.EVTargetCurrent < lasttargetcurrent[0]) && (10 < lasttargetcurrent[0] - evdcchargetargets.EVTargetCurrent))
//	{
//		sudden_drop_flag[0] = true;
//		if(!dcmetercommfailure && !plc_failure && !plc1_vehicle_error && !handlefaultoperation_1)
//		{
			if(MULTIPLE_CHARGING_GUN_NO == 1 && (chargeinfo_1.StateMachineState_1 == 0x01 || chargeinfo_1.StateMachineState_1 == 0x06) && chargeinfo.StateMachineState == 0x06)
			{
				if(((evdcchargetargets.EVTargetCurrent < lasttargetcurrent[0]) && (5 <= (lasttargetcurrent[0] - evdcchargetargets.EVTargetCurrent))) || ((evdcchargetargets.EVTargetCurrent < evsedcstatus.EVSEPresentCurrent) && (5 <= (evsedcstatus.EVSEPresentCurrent - evdcchargetargets.EVTargetCurrent))))
				{
					sudden_drop_flag[0] = true;
					counter_overcurrent_trip[0] = 0;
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
						module_parameter_setting_broadcast.module_processing_message_flag = 0x0;
						for(uint8_t i=1; i<1+NO_OF_MODULES_PER_GUN*1; i++)
							module_parameter_setting_broadcast.module_processing_message_flag |= 0x01<<(i-1);
						module_parameter_setting_broadcast.charging_current = (float)((float)(evdcchargetargets.EVTargetCurrent) * chargingscalingfactor / (countactivemodule));
						if(evdcchargetargets.EVTargetVoltage <= evdcmaxlimits.EVMaxVoltage)
							module_parameter_setting_broadcast.charging_voltage = (float)(evdcchargetargets.EVTargetVoltage);
					}
				}
				else
				{
					if((evsedcstatus.EVSEPresentCurrent <= evdcchargetargets.EVTargetCurrent)/* || (5 > fabs(evdcchargetargets.EVTargetCurrent - evsedcstatus.EVSEPresentCurrent))*/ && counter_overcurrent_trip[0] >= 20)
					{
						if(sudden_drop_flag[0])
							sudden_drop_flag[0] = false;
					}
					else if(counter_overcurrent_trip[0] < 20)
					{
						counter_overcurrent_trip[0]++;
					}
				}
			}
			else if((chargeinfo_1.StateMachineState_1 == 0x00 || chargeinfo_1.StateMachineState_1 >= 0x07) && chargeinfo.StateMachineState == 0x06)
			{
				if(((evdcchargetargets.EVTargetCurrent < lasttargetcurrent[0]) && (5 <= (lasttargetcurrent[0] - evdcchargetargets.EVTargetCurrent))) || ((evdcchargetargets.EVTargetCurrent < evsedcstatus.EVSEPresentCurrent) && (5 <= (evsedcstatus.EVSEPresentCurrent - evdcchargetargets.EVTargetCurrent))))
				{
					sudden_drop_flag[0] = true;
					counter_overcurrent_trip[0] = 0;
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
					}
				}
				else
				{
					if((evsedcstatus.EVSEPresentCurrent <= evdcchargetargets.EVTargetCurrent)/* || (5 > fabs(evdcchargetargets.EVTargetCurrent - evsedcstatus.EVSEPresentCurrent))*/ && counter_overcurrent_trip[0] >= 20)
					{
						if(sudden_drop_flag[0])
							sudden_drop_flag[0] = false;
					}
					else if(counter_overcurrent_trip[0] < 20)
					{
						counter_overcurrent_trip[0]++;
					}
				}
			}
//		}
//	}
	lasttargetcurrent[0] = evdcchargetargets.EVTargetCurrent;
//	if((evdcchargetargets_1.EVTargetCurrent_1 < lasttargetcurrent[1]) && (10 < lasttargetcurrent[1] - evdcchargetargets_1.EVTargetCurrent_1))
//	{
//		sudden_drop_flag[1] = true;
//		if(!dc2metercommfailure && !plc2_failure && !plc2_vehicle_error && !handlefaultoperation_2)
//		{
			if(MULTIPLE_CHARGING_GUN_NO == 2 && (chargeinfo.StateMachineState == 0x01 || chargeinfo.StateMachineState == 0x06) && chargeinfo_1.StateMachineState_1 == 0x06)
			{
				if(((evdcchargetargets_1.EVTargetCurrent_1 < lasttargetcurrent[1]) && (5 <= (lasttargetcurrent[1] - evdcchargetargets_1.EVTargetCurrent_1))) || ((evdcchargetargets_1.EVTargetCurrent_1 < evsedcstatus_1.EVSEPresentCurrent_1) && (5 <= (evsedcstatus_1.EVSEPresentCurrent_1 - evdcchargetargets_1.EVTargetCurrent_1))))
				{
					sudden_drop_flag[1] = true;
					counter_overcurrent_trip[1] = 0;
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
						module_parameter_setting_broadcast.module_processing_message_flag = 0x0;
						for(uint8_t i=1+NO_OF_MODULES_PER_GUN*1; i<1+NO_OF_MODULES_PER_GUN*2; i++)
							module_parameter_setting_broadcast.module_processing_message_flag |= 0x01<<(i-1);
						module_parameter_setting_broadcast.charging_current = (float)((float)(evdcchargetargets_1.EVTargetCurrent_1) * chargingscalingfactor2 / (countactivemodule2));
						if(evdcchargetargets_1.EVTargetVoltage_1 <= evdcmaxlimits_1.EVMaxVoltage_1)
							module_parameter_setting_broadcast.charging_voltage = (float)(evdcchargetargets_1.EVTargetVoltage_1);
					}
				}
				else
				{
					if((evsedcstatus_1.EVSEPresentCurrent_1 <= evdcchargetargets_1.EVTargetCurrent_1)/* || (5 > fabs(evdcchargetargets_1.EVTargetCurrent_1 - evsedcstatus_1.EVSEPresentCurrent_1))*/ && counter_overcurrent_trip[1] >= 20)
					{
						if(sudden_drop_flag[1])
							sudden_drop_flag[1] = false;
					}
					else if(counter_overcurrent_trip[1] < 20)
					{
						counter_overcurrent_trip[1]++;
					}
				}
			}
			else if((chargeinfo.StateMachineState == 0x00 || chargeinfo.StateMachineState >= 0x07) && chargeinfo_1.StateMachineState_1 == 0x06)
			{
				if(((evdcchargetargets_1.EVTargetCurrent_1 < lasttargetcurrent[1]) && (5 <= (lasttargetcurrent[1] - evdcchargetargets_1.EVTargetCurrent_1))) || ((evdcchargetargets_1.EVTargetCurrent_1 < evsedcstatus_1.EVSEPresentCurrent_1) && (5 <= (evsedcstatus_1.EVSEPresentCurrent_1 - evdcchargetargets_1.EVTargetCurrent_1))))
				{
					sudden_drop_flag[1] = true;
					counter_overcurrent_trip[1] = 0;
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
					}
				}
				else
				{
					if((evsedcstatus_1.EVSEPresentCurrent_1 <= evdcchargetargets_1.EVTargetCurrent_1)/* || (5 > fabs(evdcchargetargets_1.EVTargetCurrent_1 - evsedcstatus_1.EVSEPresentCurrent_1))*/ && counter_overcurrent_trip[1] >= 20)
					{
						if(sudden_drop_flag[1])
							sudden_drop_flag[1] = false;
					}
					else if(counter_overcurrent_trip[1] < 20)
					{
						counter_overcurrent_trip[1]++;
					}
				}
			}
//		}
//	}
//	else
//	{
//		if((evsedcstatus_1.EVSEPresentCurrent_1 <= evdcchargetargets_1.EVTargetCurrent_1) || (5 > fabs(evdcchargetargets_1.EVTargetCurrent_1 - evsedcstatus_1.EVSEPresentCurrent_1)))
//		{
//			if(sudden_drop_flag[1])
//				sudden_drop_flag[1] = false;
//		}
//	}
	lasttargetcurrent[1] = evdcchargetargets_1.EVTargetCurrent_1;
}

void gun_status_indication(gunno gun_no)
{
	if(gun_no == 1)
	{
		switch(gunstatus_display)
		{
			case 0:
				GPIO_ON_OFF(G_ON, 1);
				break;
			case 1:
				GPIO_ON_OFF(R_G_ON, 1);
				break;
			case 2:
				GPIO_ON_OFF(B_R_ON, 1);
				break;
			case 3:
				GPIO_ON_OFF(R_G_ON, 1);
				break;
			case 4:
				GPIO_ON_OFF(R_G_ON, 1);
				break;
			case 5:
				GPIO_ON_OFF(B_ON, 1);
				break;
			case 6:
				GPIO_ON_OFF(B_R_G_ON, 1);
				break;
			default:
				GPIO_ON_OFF(R_ON, 1);
				break;
		}
	}
	else if(gun_no == 2)
	{
		switch(gunstatus2_display)
		{
			case 0:
				GPIO_ON_OFF(G_ON, 2);
				break;
			case 1:
				GPIO_ON_OFF(R_G_ON, 2);
				break;
			case 2:
				GPIO_ON_OFF(B_R_ON, 2);
				break;
			case 3:
				GPIO_ON_OFF(R_G_ON, 2);
				break;
			case 4:
				GPIO_ON_OFF(R_G_ON, 2);
				break;
			case 5:
				GPIO_ON_OFF(B_ON, 2);
				break;
			case 6:
				GPIO_ON_OFF(B_R_G_ON, 2);
				break;
			default:
				GPIO_ON_OFF(R_ON, 2);
				break;
		}
	}
}

//void date_time_update()
//{
//	if(DATE_TIME_TIMER > 99999)
//	{
//		date_time2[0].seconds++;
//		DATE_TIME_TIMER = 0;
//	}
//	if(date_time2[0].seconds > 59)
//	{
//		date_time2[0].minutes++;
//		date_time2[0].seconds = 0;
//	}
//	if(date_time2[0].minutes > 59)
//	{
//		date_time2[0].hour++;
//		date_time2[0].minutes = 0;
//	}
//}

void power_sharing_on_both_gun_connected()
{
	if((chargeinfo.StateMachineState > 1 && chargeinfo.StateMachineState < 6) || (chargeinfo_1.StateMachineState_1 > 1 && chargeinfo_1.StateMachineState_1 < 6) || (chargeinfo_1.StateMachineState_1 == 6 && chargeinfo.StateMachineState == 6))
	{
		if(1 == GPIO_PinRead(GPIO2, 20U))
			GPIO_PinWrite(GPIO2, 20U, 0);
	}
}

void evdisconnect_reset()
{
		if(plc1_vehicle_error == 1 || (!GPIO_PinRead(GPIO2, 0) && gunstatus_display == 11) || (!GPIO_PinRead(GPIO2, 1) && gunstatus_display == 19) || (!GPIO_PinRead(GPIO2, 2) && gunstatus_display == 18) || (!GPIO_PinRead(GPIO2, 3) && gunstatus_display == 14) || (!overcurrent[0] && gunstatus_display == 22) || (!undervoltage[0] && gunstatus_display == 20))
		{
			if(!delay40Completed)
			{
				Delay17(7000000, &delay40Completed);
			}
			else
			{
				delay40Completed = false;
				if(undervoltage_hmidisplay[0] && gunstatus_display == 20)
					undervoltage_hmidisplay[0] = 0;
				if(overcurrent_hmidisplay[0] && gunstatus_display == 22)
					overcurrent_hmidisplay[0] = 0;
				if(plc1_vehicle_error)
				{
					plc1_vehicle_error = 0;
					evdisconnect_ocpp_updated[0] = 0;
					gunstatus_display = 6;
				}
				if(txn_status == 8 && (gunstatus_display == 11 || gunstatus_display == 18 || gunstatus_display == 19 || gunstatus_display == 14 || gunstatus_display == 20 || gunstatus_display == 22))
					gunstatus_display = 6;
				else if(!pluggedIN && plcresetongunconnectionflag[0] && unplug_delay_display[0] == 1 && evsedcstatus.EVSEStatusCode != 1 && txn_status != 8 && txn_status != 12 && (gunstatus_display == 11 || gunstatus_display == 18 || gunstatus_display == 19 || gunstatus_display == 14 || gunstatus_display == 20 || gunstatus_display == 22))
					gunstatus_display = 0;
				else if(pluggedIN && txn_status != 8 && (gunstatus_display == 11 || gunstatus_display == 18 || gunstatus_display == 19 || gunstatus_display == 14 || gunstatus_display == 20 || gunstatus_display == 22))
					gunstatus_display = 2;
			}
		}
		else
		{
			delay40Completed = false;
			delay17flag = false;
		}

		if(plc2_vehicle_error == 1 || (!GPIO_PinRead(GPIO2, 0) && gunstatus2_display == 11) || (!GPIO_PinRead(GPIO2, 1) && gunstatus2_display == 19) || (!GPIO_PinRead(GPIO2, 2) && gunstatus2_display == 18) || (!GPIO_PinRead(GPIO2, 4) && gunstatus2_display == 14) || (!overcurrent[1] && gunstatus2_display == 22) || (!undervoltage[1] && gunstatus2_display == 20))
		{
				if(!delay41Completed)
				{
					Delay18(7000000, &delay41Completed);
				}
				else
				{
					delay41Completed = false;
					if(undervoltage_hmidisplay[1] && gunstatus2_display == 20)
						undervoltage_hmidisplay[1] = 0;
					if(overcurrent_hmidisplay[1] && gunstatus2_display == 22)
						overcurrent_hmidisplay[1] = 0;
					if(plc2_vehicle_error == 1)
					{
						plc2_vehicle_error = 0;
						evdisconnect_ocpp_updated[1] = 0;
						gunstatus2_display = 6;
					}
					if(txn_status2 == 8 && (gunstatus2_display == 11 || gunstatus2_display == 18 || gunstatus2_display == 19 || gunstatus2_display == 14 || gunstatus2_display == 20 || gunstatus2_display == 22))
						gunstatus2_display = 6;
					else if(!pluggedIN2 && plcresetongunconnectionflag[1] && unplug_delay_display[1] == 1 && evsedcstatus_1.EVSEStatusCode_1 != 1 && txn_status2 != 8 && txn_status2 != 12 && (gunstatus2_display == 11 || gunstatus2_display == 18 || gunstatus2_display == 19 || gunstatus2_display == 14 || gunstatus2_display == 20 || gunstatus2_display == 22))
						gunstatus2_display = 0;
					else if(pluggedIN2 && txn_status2 != 8 && (gunstatus2_display == 11 || gunstatus2_display == 18 || gunstatus2_display == 19 || gunstatus2_display == 14 || gunstatus2_display == 20 || gunstatus2_display == 22))
						gunstatus2_display = 2;
				}
		}
		else
		{
			delay41Completed = false;
			delay18flag = false;
		}
}

void EVSEProcessingFinish()
{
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
}

//void set_autocharge_from_esp32()
//{
////	static bool reboot_flag = 0;
////	static bool last_autocharge_acknowledgement = 0;
////	if(autocharge_acknowledgement == 1 && last_autocharge_acknowledgement == 0 && autocharge_acknowledgement != last_autocharge_acknowledgement)
////	{
//////		auto_charge_flag = auto_charge_flag2;
////		if(auto_charge_flag2 != auto_charge_flag && auto_charge_flag == 1 && auto_charge_flag2 == 0)
////			reboot_flag = 1;
////		else
//	if(auto_charge_flag2 != 2)
//		auto_charge_flag = auto_charge_flag2;
////	}
////	last_autocharge_acknowledgement = autocharge_acknowledgement;
////	if(reboot_flag)
////		NVIC_SystemReset();
//}

//void qrcode_macid_reset(uint8_t connectorID)
//{
//	if(connectorID == 1)
//	{
//	if(qrcode_macid[0]!=0)
//		qrcode_macid[0] = 0;
//	if(qrcode_macid_received_flag[0] != 0)
//		qrcode_macid_received_flag[0] = 0;
//	}
//	else if(connectorID == 2)
//	{
//	if(qrcode_macid[1]!=0)
//		qrcode_macid[1] = 0;
//	if(qrcode_macid_received_flag[1] != 0)
//		qrcode_macid_received_flag[1] = 0;
//	}
//	else
//	{
//		if(qrcode_macid[0]!=0)
//			qrcode_macid[0] = 0;
//		if(qrcode_macid_received_flag[0] != 0)
//			qrcode_macid_received_flag[0] = 0;
//		if(qrcode_macid[1]!=0)
//			qrcode_macid[1] = 0;
//		if(qrcode_macid_received_flag[1] != 0)
//			qrcode_macid_received_flag[1] = 0;
//	}
//}

void commissioning_time()
{
	if(powerloss_data_from_esp32[0] == 0)
		commissioning_var[0] = 1;

	if(powerloss_data_from_esp32[1] == 0)
		commissioning_var[1] = 1;

	static uint8_t last_statemachinestate[4] = {0};

	if(chargeinfo.StateMachineState == 0 && last_statemachinestate[0] != chargeinfo.StateMachineState)
	{
		commissioning_var[0] = 1;
	}
	last_statemachinestate[0] = chargeinfo.StateMachineState;

	if(chargeinfo_1.StateMachineState_1 == 0 && last_statemachinestate[1] != chargeinfo_1.StateMachineState_1)
	{
		commissioning_var[1] = 1;
	}
	last_statemachinestate[1] = chargeinfo_1.StateMachineState_1;

	if(commissioning_flag == 1 && cms_status == cms_connected)
		commissioning_flag = 0;
}

void smart_charging_function()
{

}

void finalTXPschedulemaking(uint8_t connectorID)
{
    if(connectorID == 1)
    {
        finalschedule_1[0][0] = smartchargingschedule_TXP[0][0];
        finalschedule_1[0][1] = smartchargingschedule_TXP[0][1];
        uint8_t index = 0;
        uint8_t i=1;
        bool onetimesave = 0;
        for(i=1; i<3; i++)
        {
            if(smartchargingschedule_TXP[i][0] != 0)
            {
                finalschedule_1[i][0] = smartchargingschedule_TXP[i][0];
                finalschedule_1[i][1] = smartchargingschedule_TXP[i][1];
                index = i;
            }
            else
            {
                break;
            }
        }
        for(i=index+1; i<6; i++)
        {
            finalschedule_1[i][0] = 0;
            finalschedule_1[i][1] = 0;
        }
        length[0] = index+1;
    }
    else if(connectorID == 2)
    {
        finalschedule_2[0][0] = smartchargingschedule_2_TXP[0][0];
        finalschedule_2[0][1] = smartchargingschedule_2_TXP[0][1];
        uint8_t index = 0;
        uint8_t i=1;
        bool onetimesave = 0;
        for(i=1; i<3; i++)
        {
            if(smartchargingschedule_2_TXP[i][0] != 0)
            {
                finalschedule_2[i][0] = smartchargingschedule_2_TXP[i][0];
                finalschedule_2[i][1] = smartchargingschedule_2_TXP[i][1];
                index = i;
            }
            else
            {
                break;
            }
        }
        for(i=index+1; i<6; i++)
        {
            finalschedule_2[i][0] = 0;
            finalschedule_2[i][1] = 0;
        }
        length[1] = index+1;
    }
}

void finalschedulemaking(uint8_t connectorID)
{
    if(connectorID == 1)
    {
        uint8_t index = 0;
        uint8_t i=0;
        bool onetimesave = 0;
    	if(chargingprofiletype[0] == 3)
    	{
    		finalschedule_1[0][0] = smartchargingschedule_CPMP[0][0];
    		finalschedule_1[0][1] = smartchargingschedule_CPMP[0][1];
    		index = 1;
    		i = 1;
    		for(i=1; i<3; i++)
    		{
    			if(smartchargingschedule_CPMP[i][0] != 0)
    			{
    				finalschedule_1[i][0] = smartchargingschedule_CPMP[i][0];
    				finalschedule_1[i][1] = smartchargingschedule_CPMP[i][1];
    				index = i+1;
    			}
    			else
    			{
    				break;
    			}
    		}
    	}
    	if(chargingprofiletype[1] == 1)
    	{
    		finalschedule_1[index][0] = smartchargingschedule_TXDP[0][0];
    		finalschedule_1[index][1] = smartchargingschedule_TXDP[0][1];
    		for(i=index+1; i<6; i++)
    		{
    			if(smartchargingschedule_TXDP[i-index][0] != 0 && 2 >= (i-index))
    			{
    				finalschedule_1[i][0] = smartchargingschedule_TXDP[i-index][0];
    				finalschedule_1[i][1] = smartchargingschedule_TXDP[i-index][1];
    			}
    			else
    			{
    				break;
    			}
    		}
    	}
        if(i == 6)
            length[0] = 6;
        while(i<6)
        {
            if(!onetimesave)
            {
                length[0] = i;
                onetimesave = 1;
            }
            finalschedule_1[i][0] = 0;
            finalschedule_1[i][1] = 0;
            i++;
        }
    }
    else if(connectorID == 2)
    {
        uint8_t index = 0;
        uint8_t i=0;
        bool onetimesave = 0;
    	if(chargingprofiletype[0] == 3)
    	{
    		finalschedule_2[0][0] = smartchargingschedule_CPMP[0][0];
    		finalschedule_2[0][1] = smartchargingschedule_CPMP[0][1];
    		index = 1;
    		i=1;
    		for(i=1; i<3; i++)
    		{
    			if(smartchargingschedule_CPMP[i][0] != 0)
    			{
    				finalschedule_2[i][0] = smartchargingschedule_CPMP[i][0];
    				finalschedule_2[i][1] = smartchargingschedule_CPMP[i][1];
    				index = i+1;
    			}
    			else
    			{
    				break;
    			}
    		}
    	}
    	if(chargingprofiletype[2] == 1)
    	{
    		finalschedule_2[index][0] = smartchargingschedule_2_TXDP[0][0];
    		finalschedule_2[index][1] = smartchargingschedule_2_TXDP[0][1];
    		for(i=index+1; i<6; i++)
    		{
    			if(smartchargingschedule_2_TXDP[i-index][0] != 0 && 2 >= (i-index))
    			{
    				finalschedule_2[i][0] = smartchargingschedule_2_TXDP[i-index][0];
    				finalschedule_2[i][1] = smartchargingschedule_2_TXDP[i-index][1];
    			}
    			else
    			{
    				break;
    			}
    		}
    	}
        if(i == 6)
            length[1] = 6;
        while(i<6)
        {
            if(!onetimesave)
            {
                length[1] = i;
                onetimesave = 1;
            }
            finalschedule_2[i][0] = 0;
            finalschedule_2[i][1] = 0;
            i++;
        }
    }
}

void sorting(uint8_t connectorID)
{
    if(connectorID == 1)
    {
    for(uint8_t i=0; i<(length[0]-1); i++)
    {
        uint32_t min = 90000;
        uint8_t index = 0;
        for(uint8_t j=i; j<(length[0]); j++)
        {
            if(min >= finalschedule_1[j][0])
            {
                min = finalschedule_1[j][0];
                index = j;
            }
        }
        uint32_t swap = finalschedule_1[index][0];
        finalschedule_1[index][0] = finalschedule_1[i][0];
        finalschedule_1[i][0] = swap;
        swap = finalschedule_1[index][1];
        finalschedule_1[index][1] = finalschedule_1[i][1];
        finalschedule_1[i][1] = swap;
    }
    }
    else if(connectorID == 2)
    {
    for(uint8_t i=0; i<(length[1]-1); i++)
    {
        uint32_t min = 90000;
        uint8_t index = 0;
        for(uint8_t j=i; j<(length[1]); j++)
        {
            if(min >= finalschedule_2[j][0])
            {
                min = finalschedule_2[j][0];
                index = j;
            }
        }
        uint32_t swap = finalschedule_2[index][0];
        finalschedule_2[index][0] = finalschedule_2[i][0];
        finalschedule_2[i][0] = swap;
        swap = finalschedule_2[index][1];
        finalschedule_2[index][1] = finalschedule_2[i][1];
        finalschedule_2[i][1] = swap;
    }
    }
}

void calculate_realtime_in_sec()
{
	static bool start_time_flag[4]={0};
	static uint32_t start_time[4]={0};
	static uint32_t total_time_sec_temp = 0;
	if(((date_time.hour == 18 && date_time.minute >= 30) || date_time.hour > 18) && date_time.hour < 24)
	{
		total_time_sec_temp = date_time.hour * 3600 + date_time.minute * 60 + date_time.second - 66600;
	}
	else
	{
		total_time_sec_temp = date_time.hour * 3600 + date_time.minute * 60 + date_time.second + 19800;
	}

	if(gun_command == 1 && start_time_flag[0] == 0)
	{
		start_time[0] = total_time_sec_temp;
		start_time_flag[0] = 1;
	}
	else if(gun_command == 1 || gun_command == 2)
	{
		total_time_sec[0] = total_time_sec_temp - start_time[0];
	}
	else if(gunstatus == 3 || gun_command == 3)
	{
		start_time_flag[0] = 0;
	}

	if(gun_command2 == 1 && start_time_flag[1] == 0)
	{
		start_time[1] = total_time_sec_temp;
		start_time_flag[1] = 1;
	}
	else if(gun_command2 == 1 || gun_command2 == 2)
	{
		total_time_sec[1] = total_time_sec_temp - start_time[1];
	}
	else if(gunstatus2 == 3 || gun_command2 == 3)
	{
		start_time_flag[1] = 0;
	}
}

void setMaxRating(uint8_t connectorID, uint32_t limit)
{
	if(connectorID == 1)
	{
		if((chargingrateunit[0] == 1 && chargingprofiletype[0] == 3) || (chargingrateunit[1] == 1 && chargingprofiletype[1] == 1))
		{
			if(MAX_CURRENT <= limit)
			{
				evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
				evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
			}
			else
			{
				evsedcmaxlimit.EVSEMaxCurrent = (uint16_t)limit;
//				evsedcmaxlimit.EVSEMaxPower = limit * (MAX_POWER / MAX_CURRENT);
				evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
			}
		}
		else if((chargingrateunit[0] == 0 && chargingprofiletype[0] == 3) || (chargingrateunit[1] == 0 && chargingprofiletype[1] == 1))
		{
			if(MAX_POWER <= limit)
			{
				evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
				evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
			}
			else
			{
				evsedcmaxlimit.EVSEMaxPower = limit;
//				if(MAX_CURRENT <= limit * 1000 / 300)
//					evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//				else
//					evsedcmaxlimit.EVSEMaxCurrent = limit * 1000 / 300;
				evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
			}
		}
	}
	else if(connectorID == 2)
	{
		if((chargingrateunit[0] == 1 && chargingprofiletype[0] == 3) || (chargingrateunit[2] == 1 && chargingprofiletype[2] == 1))
		{
			if(MAX_CURRENT <= limit)
			{
				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
			}
			else
			{
				evsedcmaxlimit_1.EVSEMaxCurrent_1 = (uint16_t)limit;
//				evsedcmaxlimit_1.EVSEMaxPower_1 = limit * (MAX_POWER / MAX_CURRENT);
				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
			}
		}
		else if((chargingrateunit[0] == 0 && chargingprofiletype[0] == 3) || (chargingrateunit[2] == 0 && chargingprofiletype[2] == 1))
		{
			if(MAX_POWER <= limit)
			{
				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
			}
			else
			{
				evsedcmaxlimit_1.EVSEMaxPower_1 = limit;
//				if(MAX_CURRENT <= limit * 1000 / 300)
//					evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//				else
//					evsedcmaxlimit_1.EVSEMaxCurrent_1 = limit * 1000 / 300;
				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
			}
		}
	}
}

void updateProfile(uint8_t connectorID, uint32_t *schedule)
{
	static bool sch_flag[11] = {0};
	if(connectorID == 1)
		total_time_sec_final = total_time_sec[0];
	else if(connectorID == 2)
		total_time_sec_final = total_time_sec[1];
	if(*(schedule + 2) != 0 && (total_time_sec_final >= *(schedule + 0) && *(schedule + 2) >= *(schedule + 0) && total_time_sec_final < *(schedule + 2)))
	{
		setMaxRating(connectorID, *(schedule + 1));
		if(schedulecompleteflag[connectorID-1])
			schedulecompleteflag[connectorID-1] = 0;
		if(sch_flag[0] == 0)
		{
			display("\n\rsch0", 6);
			sch_flag[0] = 1;
			sch_flag[1] = 0;
			sch_flag[2] = 0;
			sch_flag[3] = 0;
			sch_flag[4] = 0;
			sch_flag[5] = 0;
			sch_flag[6] = 0;
			sch_flag[7] = 0;
			sch_flag[8] = 0;
			sch_flag[9] = 0;
			sch_flag[10] = 0;
		}
	}
	else if(*(schedule + 2) == 0)
	{
		setMaxRating(connectorID, *(schedule + 1));
		if(duration[0] != 0 && total_time_sec_final >= duration[0])
			set_MAX_ratings(connectorID);
		if(!schedulecompleteflag[connectorID-1])
			schedulecompleteflag[connectorID-1] = 1;
		if(sch_flag[1] == 0)
		{
			display("\n\rsch1", 6);
			sch_flag[0] = 0;
			sch_flag[1] = 1;
			sch_flag[2] = 0;
			sch_flag[3] = 0;
			sch_flag[4] = 0;
			sch_flag[5] = 0;
			sch_flag[6] = 0;
			sch_flag[7] = 0;
			sch_flag[8] = 0;
			sch_flag[9] = 0;
			sch_flag[10] = 0;
		}
	}
	else if(*(schedule + 4) != 0 && (total_time_sec_final >= *(schedule + 2) && *(schedule + 4) >= *(schedule + 2) && total_time_sec_final < *(schedule + 4)))
	{
		setMaxRating(connectorID, *(schedule + 3));
		if(schedulecompleteflag[connectorID-1])
			schedulecompleteflag[connectorID-1] = 0;
		if(sch_flag[2] == 0)
		{
			display("\n\rsch2", 6);
			sch_flag[0] = 0;
			sch_flag[1] = 0;
			sch_flag[2] = 1;
			sch_flag[3] = 0;
			sch_flag[4] = 0;
			sch_flag[5] = 0;
			sch_flag[6] = 0;
			sch_flag[7] = 0;
			sch_flag[8] = 0;
			sch_flag[9] = 0;
			sch_flag[10] = 0;
		}
	}
	else if(*(schedule + 4) == 0 && (total_time_sec_final >= *(schedule + 2) || total_time_sec_final < *(schedule + 0)))
	{
		setMaxRating(connectorID, *(schedule + 3));
		if(duration[0] != 0 && total_time_sec_final >= duration[0])
			set_MAX_ratings(connectorID);
		if(!schedulecompleteflag[connectorID-1])
			schedulecompleteflag[connectorID-1] = 1;
		if(sch_flag[3] == 0)
		{
			display("\n\rsch3", 6);
			sch_flag[0] = 0;
			sch_flag[1] = 0;
			sch_flag[2] = 0;
			sch_flag[3] = 1;
			sch_flag[4] = 0;
			sch_flag[5] = 0;
			sch_flag[6] = 0;
			sch_flag[7] = 0;
			sch_flag[8] = 0;
			sch_flag[9] = 0;
			sch_flag[10] = 0;
		}
	}
	else if(*(schedule + 6) != 0 && (total_time_sec_final >= *(schedule + 4) && *(schedule + 6) >= *(schedule + 4) && total_time_sec_final < *(schedule + 6)))
	{
		setMaxRating(connectorID, *(schedule + 5));
		if(schedulecompleteflag[connectorID-1])
			schedulecompleteflag[connectorID-1] = 0;
		if(sch_flag[4] == 0)
		{
			display("\n\rsch4", 6);
			sch_flag[0] = 0;
			sch_flag[1] = 0;
			sch_flag[2] = 0;
			sch_flag[3] = 0;
			sch_flag[4] = 1;
			sch_flag[5] = 0;
			sch_flag[6] = 0;
			sch_flag[7] = 0;
			sch_flag[8] = 0;
			sch_flag[9] = 0;
			sch_flag[10] = 0;
		}
	}
	else if(*(schedule + 6) == 0 && (total_time_sec_final >= *(schedule + 4) || total_time_sec_final < *(schedule + 0)))
	{
		setMaxRating(connectorID, *(schedule + 5));
		if(duration[0] != 0 && total_time_sec_final >= duration[0])
			set_MAX_ratings(connectorID);
		if(!schedulecompleteflag[connectorID-1])
			schedulecompleteflag[connectorID-1] = 1;
		if(sch_flag[5] == 0)
		{
			display("\n\rsch5:", 7);
			display("array: ", 7);
			uint32_t temp[12];
			temp[0] = *(schedule + 0);
			temp[1] = *(schedule + 1);
			temp[2] = *(schedule + 2);
			temp[3] = *(schedule + 3);
			temp[4] = *(schedule + 4);
			temp[5] = *(schedule + 5);
			temp[6] = *(schedule + 6);
			temp[7] = *(schedule + 7);
			temp[8] = *(schedule + 8);
			temp[9] = *(schedule + 9);
			temp[10] = *(schedule + 10);
			temp[11] = *(schedule + 11);
			displaydecimaldata32bit(&temp, 12);
			sch_flag[0] = 0;
			sch_flag[1] = 0;
			sch_flag[2] = 0;
			sch_flag[3] = 0;
			sch_flag[4] = 0;
			sch_flag[5] = 1;
			sch_flag[6] = 0;
			sch_flag[7] = 0;
			sch_flag[8] = 0;
			sch_flag[9] = 0;
			sch_flag[10] = 0;
		}
	}
	else if(*(schedule + 8) != 0 && (total_time_sec_final >= *(schedule + 6) && *(schedule + 8) >= *(schedule + 6) && total_time_sec_final < *(schedule + 8)))
	{
		setMaxRating(connectorID, *(schedule + 7));
		if(schedulecompleteflag[connectorID-1])
			schedulecompleteflag[connectorID-1] = 0;
		if(sch_flag[6] == 0)
		{
			display("\n\rsch6", 6);
			sch_flag[0] = 0;
			sch_flag[1] = 0;
			sch_flag[2] = 0;
			sch_flag[3] = 0;
			sch_flag[4] = 0;
			sch_flag[5] = 0;
			sch_flag[6] = 1;
			sch_flag[7] = 0;
			sch_flag[8] = 0;
			sch_flag[9] = 0;
			sch_flag[10] = 0;
		}
	}
	else if(*(schedule + 8) == 0 && (total_time_sec_final >= *(schedule + 6) || total_time_sec_final < *(schedule + 0)))
	{
		setMaxRating(connectorID, *(schedule + 7));
		if(duration[0] != 0 && total_time_sec_final >= duration[0])
			set_MAX_ratings(connectorID);
		if(!schedulecompleteflag[connectorID-1])
			schedulecompleteflag[connectorID-1] = 1;
		if(sch_flag[7] == 0)
		{
			display("\n\rsch7", 6);
			sch_flag[0] = 0;
			sch_flag[1] = 0;
			sch_flag[2] = 0;
			sch_flag[3] = 0;
			sch_flag[4] = 0;
			sch_flag[5] = 0;
			sch_flag[6] = 0;
			sch_flag[7] = 1;
			sch_flag[8] = 0;
			sch_flag[9] = 0;
			sch_flag[10] = 0;
		}
	}
	else if(*(schedule + 10) != 0 && (total_time_sec_final >= *(schedule + 8) && *(schedule + 10) >= *(schedule + 8) && total_time_sec_final < *(schedule + 10)))
	{
		setMaxRating(connectorID, *(schedule + 9));
		if(schedulecompleteflag[connectorID-1])
			schedulecompleteflag[connectorID-1] = 0;
		if(sch_flag[8] == 0)
		{
			display("\n\rsch8", 6);
			sch_flag[0] = 0;
			sch_flag[1] = 0;
			sch_flag[2] = 0;
			sch_flag[3] = 0;
			sch_flag[4] = 0;
			sch_flag[5] = 0;
			sch_flag[6] = 0;
			sch_flag[7] = 0;
			sch_flag[8] = 1;
			sch_flag[9] = 0;
			sch_flag[10] = 0;
		}
	}
	else if(*(schedule + 10) == 0 && (total_time_sec_final >= *(schedule + 8) || total_time_sec_final < *(schedule + 0)))
	{
		setMaxRating(connectorID, *(schedule + 9));
		if(duration[0] != 0 && total_time_sec_final >= duration[0])
			set_MAX_ratings(connectorID);
		if(!schedulecompleteflag[connectorID-1])
			schedulecompleteflag[connectorID-1] = 1;
		if(sch_flag[9] == 0)
		{
			display("\n\rsch9", 6);
			sch_flag[0] = 0;
			sch_flag[1] = 0;
			sch_flag[2] = 0;
			sch_flag[3] = 0;
			sch_flag[4] = 0;
			sch_flag[5] = 0;
			sch_flag[6] = 0;
			sch_flag[7] = 0;
			sch_flag[8] = 0;
			sch_flag[9] = 1;
			sch_flag[10] = 0;
		}
	}
	else if(*(schedule + 10) != 0 && (total_time_sec_final >= *(schedule + 10) || total_time_sec_final < *(schedule + 0)))
	{
		setMaxRating(connectorID, *(schedule + 11));
		if(duration[0] != 0 && total_time_sec_final >= duration[0])
			set_MAX_ratings(connectorID);
		if(!schedulecompleteflag[connectorID-1])
			schedulecompleteflag[connectorID-1] = 1;
		if(sch_flag[10] == 0)
		{
			display("\n\rsch10", 7);
			sch_flag[0] = 0;
			sch_flag[1] = 0;
			sch_flag[2] = 0;
			sch_flag[3] = 0;
			sch_flag[4] = 0;
			sch_flag[5] = 0;
			sch_flag[6] = 0;
			sch_flag[7] = 0;
			sch_flag[8] = 0;
			sch_flag[9] = 0;
			sch_flag[10] = 1;
		}
	}
}

//void updateProfile(uint32_t *schedule)
//{
//	if(total_time_sec >= *(schedule + 0) && *(schedule + 2) >= *(schedule + 0) && total_time_sec < *(schedule + 2))
//	{
//		if(chargingrateunit[0] == 1)
//		{
//			if(MAX_CURRENT <= *(schedule + 1))
//			{
//				if(chargingprofiletype[1] == 0 && chargingprofiletype[2] == 0)
//				{
//					evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//					evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//					evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//					evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//				}
//				else
//				{
//					if(chargingprofiletype[1] == 1)
//					{
//						evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//						evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//					}
//					if(chargingprofiletype[2] == 1)
//					{
//						evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//						evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//					}
//				}
//			}
//			else
//			{
//				if(chargingprofiletype[1] == 0 && chargingprofiletype[2] == 0)
//				{
//					evsedcmaxlimit.EVSEMaxCurrent = *(schedule + 1);
//					evsedcmaxlimit_1.EVSEMaxCurrent_1 = *(schedule + 1);
//					evsedcmaxlimit.EVSEMaxPower = (MAX_POWER * evsedcmaxlimit.EVSEMaxCurrent) / MAX_CURRENT;
//					evsedcmaxlimit_1.EVSEMaxPower_1 = (MAX_POWER * evsedcmaxlimit_1.EVSEMaxCurrent_1) / MAX_CURRENT;
//				}
//				else
//				{
//					if(chargingprofiletype[1] == 1)
//					{
//						evsedcmaxlimit.EVSEMaxCurrent = *(schedule + 1);
//						evsedcmaxlimit.EVSEMaxPower = (MAX_POWER * evsedcmaxlimit.EVSEMaxCurrent) / MAX_CURRENT;
//					}
//					if(chargingprofiletype[2] == 1)
//					{
//						evsedcmaxlimit_1.EVSEMaxCurrent_1 = *(schedule + 1);
//						evsedcmaxlimit_1.EVSEMaxPower_1 = (MAX_POWER * evsedcmaxlimit_1.EVSEMaxCurrent_1) / MAX_CURRENT;
//					}
//				}
//			}
//		}
//		else
//		{
//				if(chargingprofiletype[1] == 0 && chargingprofiletype[2] == 0)
//				{
//					if(MAX_POWER <= *(schedule + 1) * 1000)
//					{
//						evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//						evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//					}
//					else
//					{
//						evsedcmaxlimit.EVSEMaxPower = *(schedule + 1) * 1000;
//						evsedcmaxlimit_1.EVSEMaxPower_1 = *(schedule + 1) * 1000;
//					}
//					if(MAX_CURRENT <= evsedcmaxlimit.EVSEMaxPower / 300)
//					{
//						evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//						evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//					}
//					else
//					{
//						evsedcmaxlimit.EVSEMaxCurrent = evsedcmaxlimit.EVSEMaxPower / 300;
//						evsedcmaxlimit_1.EVSEMaxCurrent_1 = evsedcmaxlimit_1.EVSEMaxPower_1 / 300;
//					}
//				}
//				else
//				{
//					if(chargingprofiletype[1] == 1)
//					{
//						if(MAX_POWER <= *(schedule + 1) * 1000)
//							evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//						else
//							evsedcmaxlimit.EVSEMaxPower = *(schedule + 1) * 1000;
//						if(MAX_CURRENT <= evsedcmaxlimit.EVSEMaxPower / 300)
//							evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//						else
//							evsedcmaxlimit.EVSEMaxCurrent = evsedcmaxlimit.EVSEMaxPower / 300;
//					}
//					if(chargingprofiletype[2] == 1)
//					{
//						if(MAX_POWER <= *(schedule + 1) * 1000)
//							evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//						else
//							evsedcmaxlimit_1.EVSEMaxPower_1 = *(schedule + 1) * 1000;
//						if(MAX_CURRENT <= evsedcmaxlimit_1.EVSEMaxPower_1 / 300)
//							evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//						else
//							evsedcmaxlimit_1.EVSEMaxCurrent_1 = evsedcmaxlimit_1.EVSEMaxPower_1 / 300;
//					}
//				}
//		}
//	}
//	else if(total_time_sec >= *(schedule + 2) && *(schedule + 4) >= *(schedule + 2) && total_time_sec < *(schedule + 4))
//	{
//		if(chargingrateunit[0] == 1)
//		{
//			if(MAX_CURRENT <= *(schedule + 3))
//			{
//				if(chargingprofiletype[1] == 0 && chargingprofiletype[2] == 0)
//				{
//					evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//					evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//					evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//					evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//				}
//				else
//				{
//					if(chargingprofiletype[1] == 1)
//					{
//						evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//						evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//					}
//					if(chargingprofiletype[2] == 1)
//					{
//						evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//						evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//					}
//				}
//			}
//			else
//			{
//				if(chargingprofiletype[1] == 0 && chargingprofiletype[2] == 0)
//				{
//					evsedcmaxlimit.EVSEMaxCurrent = *(schedule + 3);
//					evsedcmaxlimit_1.EVSEMaxCurrent_1 = *(schedule + 3);
//					evsedcmaxlimit.EVSEMaxPower = (MAX_POWER * evsedcmaxlimit.EVSEMaxCurrent) / MAX_CURRENT;
//					evsedcmaxlimit_1.EVSEMaxPower_1 = (MAX_POWER * evsedcmaxlimit_1.EVSEMaxCurrent_1) / MAX_CURRENT;
//				}
//				else
//				{
//					if(chargingprofiletype[1] == 1)
//					{
//						evsedcmaxlimit.EVSEMaxCurrent = *(schedule + 3);
//						evsedcmaxlimit.EVSEMaxPower = (MAX_POWER * evsedcmaxlimit.EVSEMaxCurrent) / MAX_CURRENT;
//					}
//					if(chargingprofiletype[2] == 1)
//					{
//						evsedcmaxlimit_1.EVSEMaxCurrent_1 = *(schedule + 3);
//						evsedcmaxlimit_1.EVSEMaxPower_1 = (MAX_POWER * evsedcmaxlimit_1.EVSEMaxCurrent_1) / MAX_CURRENT;
//					}
//				}
//			}
//		}
//		else
//		{
//				if(chargingprofiletype[1] == 0 && chargingprofiletype[2] == 0)
//				{
//					if(MAX_POWER <= *(schedule + 3) * 1000)
//					{
//						evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//						evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//					}
//					else
//					{
//						evsedcmaxlimit.EVSEMaxPower = *(schedule + 3) * 1000;
//						evsedcmaxlimit_1.EVSEMaxPower_1 = *(schedule + 3) * 1000;
//					}
//					if(MAX_CURRENT <= evsedcmaxlimit.EVSEMaxPower / 300)
//					{
//						evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//						evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//					}
//					else
//					{
//						evsedcmaxlimit.EVSEMaxCurrent = evsedcmaxlimit.EVSEMaxPower / 300;
//						evsedcmaxlimit_1.EVSEMaxCurrent_1 = evsedcmaxlimit_1.EVSEMaxPower_1 / 300;
//					}
//				}
//				else
//				{
//					if(chargingprofiletype[1] == 1)
//					{
//						if(MAX_POWER <= *(schedule + 3) * 1000)
//							evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//						else
//							evsedcmaxlimit.EVSEMaxPower = *(schedule + 3) * 1000;
//						if(MAX_CURRENT <= evsedcmaxlimit.EVSEMaxPower / 300)
//							evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//						else
//							evsedcmaxlimit.EVSEMaxCurrent = evsedcmaxlimit.EVSEMaxPower / 300;
//					}
//					if(chargingprofiletype[2] == 1)
//					{
//						if(MAX_POWER <= *(schedule + 3) * 1000)
//							evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//						else
//							evsedcmaxlimit_1.EVSEMaxPower_1 = *(schedule + 3) * 1000;
//						if(MAX_CURRENT <= evsedcmaxlimit_1.EVSEMaxPower_1 / 300)
//							evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//						else
//							evsedcmaxlimit_1.EVSEMaxCurrent_1 = evsedcmaxlimit_1.EVSEMaxPower_1 / 300;
//					}
//				}
//		}
//	}
//	else if(total_time_sec >= *(schedule + 4) || total_time_sec < *(schedule + 0))
//	{
//		if(chargingrateunit[0] == 1)
//		{
//			if(MAX_CURRENT <= *(schedule + 5))
//			{
//				if(chargingprofiletype[1] == 0 && chargingprofiletype[2] == 0)
//				{
//					evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//					evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//					evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//					evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//					if(!schedulecompleteflag[0])
//						schedulecompleteflag[0] = 1;
//				}
//				else
//				{
//					if(chargingprofiletype[1] == 1)
//					{
//						evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//						evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//						if(!schedulecompleteflag[1])
//							schedulecompleteflag[1] = 1;
//					}
//					if(chargingprofiletype[2] == 1)
//					{
//						evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//						evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//						if(!schedulecompleteflag[2])
//							schedulecompleteflag[2] = 1;
//					}
//				}
//			}
//			else
//			{
//				if(chargingprofiletype[1] == 0 && chargingprofiletype[2] == 0)
//				{
//					evsedcmaxlimit.EVSEMaxCurrent = *(schedule + 5);
//					evsedcmaxlimit_1.EVSEMaxCurrent_1 = *(schedule + 5);
//					evsedcmaxlimit.EVSEMaxPower = (MAX_POWER * evsedcmaxlimit.EVSEMaxCurrent) / MAX_CURRENT;
//					evsedcmaxlimit_1.EVSEMaxPower_1 = (MAX_POWER * evsedcmaxlimit_1.EVSEMaxCurrent_1) / MAX_CURRENT;
//					if(!schedulecompleteflag[0])
//						schedulecompleteflag[0] = 1;
//				}
//				else
//				{
//					if(chargingprofiletype[1] == 1)
//					{
//						evsedcmaxlimit.EVSEMaxCurrent = *(schedule + 5);
//						evsedcmaxlimit.EVSEMaxPower = (MAX_POWER * evsedcmaxlimit.EVSEMaxCurrent) / MAX_CURRENT;
//						if(!schedulecompleteflag[1])
//							schedulecompleteflag[1] = 1;
//					}
//					if(chargingprofiletype[2] == 1)
//					{
//						evsedcmaxlimit_1.EVSEMaxCurrent_1 = *(schedule + 5);
//						evsedcmaxlimit_1.EVSEMaxPower_1 = (MAX_POWER * evsedcmaxlimit_1.EVSEMaxCurrent_1) / MAX_CURRENT;
//						if(!schedulecompleteflag[2])
//							schedulecompleteflag[2] = 1;
//					}
//				}
//			}
//		}
//		else
//		{
//				if(chargingprofiletype[1] == 0 && chargingprofiletype[2] == 0)
//				{
//					if(MAX_POWER <= *(schedule + 5) * 1000)
//					{
//						evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//						evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//					}
//					else
//					{
//						evsedcmaxlimit.EVSEMaxPower = *(schedule + 5) * 1000;
//						evsedcmaxlimit_1.EVSEMaxPower_1 = *(schedule + 5) * 1000;
//					}
//					if(MAX_CURRENT <= evsedcmaxlimit.EVSEMaxPower / 300)
//					{
//						evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//						evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//					}
//					else
//					{
//						evsedcmaxlimit.EVSEMaxCurrent = evsedcmaxlimit.EVSEMaxPower / 300;
//						evsedcmaxlimit_1.EVSEMaxCurrent_1 = evsedcmaxlimit_1.EVSEMaxPower_1 / 300;
//					}
//					if(!schedulecompleteflag[0])
//						schedulecompleteflag[0] = 1;
//				}
//				else
//				{
//					if(chargingprofiletype[1] == 1)
//					{
//						if(MAX_POWER <= *(schedule + 5) * 1000)
//							evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
//						else
//							evsedcmaxlimit.EVSEMaxPower = *(schedule + 5) * 1000;
//						if(MAX_CURRENT <= evsedcmaxlimit.EVSEMaxPower / 300)
//							evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
//						else
//							evsedcmaxlimit.EVSEMaxCurrent = evsedcmaxlimit.EVSEMaxPower / 300;
//						if(!schedulecompleteflag[1])
//							schedulecompleteflag[1] = 1;
//					}
//					if(chargingprofiletype[2] == 1)
//					{
//						if(MAX_POWER <= *(schedule + 5) * 1000)
//							evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
//						else
//							evsedcmaxlimit_1.EVSEMaxPower_1 = *(schedule + 5) * 1000;
//						if(MAX_CURRENT <= evsedcmaxlimit_1.EVSEMaxPower_1 / 300)
//							evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
//						else
//							evsedcmaxlimit_1.EVSEMaxCurrent_1 = evsedcmaxlimit_1.EVSEMaxPower_1 / 300;
//						if(!schedulecompleteflag[2])
//							schedulecompleteflag[2] = 1;
//					}
//				}
//		}
//	}
//	/* Step 1 - If schedule 1 received from esp32 then make "initialchargingscheduleupdated[index] = 1".
//	 * Step 2 - After it is send 1 to esp32, make "initialchargingscheduleupdated[index] = 0". It is send 0 to esp32.
//	 * Step 3 - On changing from 1 to 0 at esp32 side, it will send schedule 2 to NXP controller.
//	 * Step 4 - On receiving schedule 2 from esp32 the steps 1-3 are repeated again. At the end schedule 3 is received.
//	 * Step 5 - On receiving schedule 3 from esp32 the variable(initialchargingscheduleupdated[index]) will not be updated further.
//	 * Step 6 - Now the variable "chargingscheduleupdated[index]" will be updated to 1 on every schedule that is completed.
//	 * Step 7 - The completed schedule is removed from index 1 and the schedules on index 2 and 3 are shifted to index 1 and 2.
//	 * Step 8 - Now the variable "chargingscheduleupdated[index]" is updated to 0 and send to esp32.
//	 * Step 9 - On this value changing from 1 to 0 the esp32 will send anathor schedule that will be updated at index 3.
//	 * Step 10 - Now steps 6-9 will be repeated continously.
//	 *  */
//}

void compare_profiles_for_same_time(uint8_t connectorID)
{
	if(connectorID == 1)
	{
		for(int i=0; i<3; i++)
		{
			for(int j=i; j<3; j++)
			{
				if(i == 0 && (j == 0 || (j > 0 && smartchargingschedule_CPMP[j][0] != 0)) && smartchargingschedule_TXDP[i][0] == smartchargingschedule_CPMP[j][0])
					smartchargingschedule_TXDP[i][0] += 1;
				else if(i > 0 && smartchargingschedule_TXDP[i][0] != 0 && j > 0 && smartchargingschedule_CPMP[j][0] != 0 && smartchargingschedule_TXDP[i][0] == smartchargingschedule_CPMP[j][0])
					smartchargingschedule_TXDP[i][0] += 1;
			}
		}
	}
	else if(connectorID == 2)
	{
		for(int i=0; i<3; i++)
		{
			for(int j=i; j<3; j++)
			{
				if(i == 0 && (j == 0 || (j > 0 && smartchargingschedule_CPMP[j][0] != 0)) && smartchargingschedule_2_TXDP[i][0] == smartchargingschedule_CPMP[j][0])
					smartchargingschedule_2_TXDP[i][0] += 1;
				else if(i > 0 && smartchargingschedule_2_TXDP[i][0] != 0 && j > 0 && smartchargingschedule_CPMP[j][0] != 0 && smartchargingschedule_2_TXDP[i][0] == smartchargingschedule_CPMP[j][0])
					smartchargingschedule_2_TXDP[i][0] += 1;
			}
		}
	}
}

void power_delivery_capacity()
{
	set_MAX_ratings(1);
	set_MAX_ratings(2);
}

void smartchargingfunction()
{
	if(date_time.year >= 2025 && ((chargingprofiletype[0] == 3) || (chargingprofiletype[1] == 1) || (chargingprofiletype[2] == 1) || (chargingprofiletype[1] == 2) || (chargingprofiletype[2] == 2)))
	{
		calculate_realtime_in_sec();
		if(chargingprofiletype[2] != 2 && (chargingprofiletype[2] == 1 || chargingprofiletype[0] == 3))
		{
			compare_profiles_for_same_time(2);
			finalschedulemaking(2);
			sorting(2);
		}
		else if(chargingprofiletype[2] == 2)
		{
			finalTXPschedulemaking(2);
			sorting(2);
		}
		if(chargingprofiletype[1] != 2 && (chargingprofiletype[1] == 1 || chargingprofiletype[0] == 3))
		{
			compare_profiles_for_same_time(1);
			finalschedulemaking(1);
			sorting(1);
		}
		else if(chargingprofiletype[1] == 2)
		{
			finalTXPschedulemaking(1);
			sorting(1);
		}

		static uint16_t schedule_display_counter = 0;

		if(schedule_display_counter > SCHEDULE_DISPLAY_COUNTER_MAX)
		{
			display("\n\rtime1(sec): ", 14);
			displaydecimaldata32bit(&total_time_sec[0], 1);
			display("\n\rtime2(sec): ", 14);
			displaydecimaldata32bit(&total_time_sec[1], 1);
			display("\n\rCPMP: ", 8);
			displaydecimaldata32bit(&smartchargingschedule_CPMP[0][0], 6);
			display("\n\rSCType0: ", 11);
			displaydecimaldata8bit(&chargingprofiletype[0], 1);
			display("\n\rTXDP: ", 8);
			displaydecimaldata32bit(&smartchargingschedule_TXDP[0][0], 6);
			display("\n\rSCType1: ", 11);
			displaydecimaldata8bit(&chargingprofiletype[1], 1);
			display("\n\rSche: ", 8);
			displaydecimaldata32bit(&finalschedule_1[0][0], 12);
			schedule_display_counter = 0;
		}
		else
		{
			schedule_display_counter++;
		}

		if((finalschedule_1[0][0] != 0 || finalschedule_1[0][1] != 0) && (gun_command == 1 || gun_command == 2))
			updateProfile(1, &finalschedule_1[0][0]);
		if((finalschedule_2[0][0] != 0 || finalschedule_2[0][1] != 0) && (gun_command2 == 1 || gun_command2 == 2))
			updateProfile(2, &finalschedule_2[0][0]);
	}
	else
	{
		set_MAX_ratings(1);
		set_MAX_ratings(2);
	}
}

void temperaturederating()
{
	uint8_t max[4] = {0};
	if(gun1temp[0] >= gun1temp[1])
		max[0] = gun1temp[0];
	else
		max[0] = gun1temp[1];
	if(max[0] >= 50 && max[0] < 60 && chargingscalingfactor >= 0.9)
		chargingscalingfactor = 0.9;
	else if(max[0] >= 60 && max[0] < 70 && chargingscalingfactor >= 0.8)
		chargingscalingfactor = 0.8;
	else if(max[0] >= 70 && max[0] < 80 && chargingscalingfactor >= 0.7)
		chargingscalingfactor = 0.7;
	if(gun2temp[0] >= gun2temp[1])
		max[1] = gun2temp[0];
	else
		max[1] = gun2temp[1];
	if(max[1] >= 50 && max[1] < 60 && chargingscalingfactor2 >= 0.9)
		chargingscalingfactor2 = 0.9;
	else if(max[1] >= 60 && max[1] < 70 && chargingscalingfactor2 >= 0.8)
		chargingscalingfactor2 = 0.8;
	else if(max[1] >= 70 && max[1] < 80 && chargingscalingfactor2 >= 0.7)
		chargingscalingfactor2 = 0.7;
}

void SD_Card_Test(void)
{
	//------------------[ Mount The SD Card ]--------------------
	f_mount(&FatFs, "0:", 1);

	//------------------[ Get & Print The SD Card Size & Free Space ]--------------------
	f_getfree("", &FreeClusters, &FS_Ptr);
	TotalSize = (uint32_t)((FS_Ptr->n_fatent - 2) * FS_Ptr->csize * 0.5);
	FreeSpace = (uint32_t)(FreeClusters * FS_Ptr->csize * 0.5);
//	LPUART_WriteBlocking(LPUART5, "Total Size: ", 12);
//	LPUART_WriteBlocking(LPUART5, &TotalSize, 4);
//	LPUART_WriteBlocking(LPUART5, "\n", 1);
//	LPUART_WriteBlocking(LPUART5, "Free Space: ", 12);
//	LPUART_WriteBlocking(LPUART5, &FreeSpace, 4);
//	LPUART_WriteBlocking(LPUART5, "\n", 1);
}

void DATA_LOGGING(bool flag)
{
//	FILE *file = NULL;
//
//	// printf("%f\n", meterval);
//
//
//
//	// func(&date_time[0]);
//	// func(&date_time[1]);
//	file = fopen("helloworld.txt", "r");
//	for(int i=0;i<50;i++)
//	{
//		if(NULL != fgets(R_buffer_temp[i], 200, file))
//			countlines++;
//	}
//	fclose(file);
//	char R_buffer_temp[50][200], R_buffer[50][200], transaction_buffer[50][200], fault_buffer[50][200];
	char R_buffer_temp[50][200], R_buffer[50][200];

	if(flag == 0)
	{
		if(f_open(&Fil, "helloworld.txt", FA_READ) != FR_OK)
			FileOpenFailed = 1;
		else
		{
			FileOpenFailed = 0;
			for(int i=0;i<50;i++)
			{
				if(NULL != f_gets(R_buffer_temp[i], 200, &Fil))
					countlines++;
			}
		}
		f_close(&Fil);
	}
//    printf("countlines: %d\n",countlines);

//    LPUART_WriteBlocking(LPUART5, "countlines: ", 12);
//    LPUART_WriteBlocking(LPUART5, &countlines, 1);

////    LPUART_WriteBlocking(LPUART5, "1\n", 2);
//    type_of_data = TRANSACTION; connector = 1; start_stop = START; reason = NO_REASON; TRID = 201304; meterval = 302.56; cost = 0; soc = 65;
//    DATA_LOG();             	//1
////    LPUART_WriteBlocking(LPUART5, "2\n", 2);
//    type_of_data = TRANSACTION; connector = 2; start_stop = START; reason = NO_REASON; TRID = 201305; meterval = 4543.98; cost = 0; soc = 30;
//    DATA_LOG();             	//2
////    LPUART_WriteBlocking(LPUART5, "3\n", 2);
//    type_of_data = FAULT; connector = 0; start_stop = STOP; reason = PLC1FAULT; TRID = 0; meterval = 0; cost = 0; soc = 0;
//    DATA_LOG();             	//3
////    LPUART_WriteBlocking(LPUART5, "4\n", 2);
//    type_of_data = TRANSACTION; connector = 1; start_stop = STOP; reason = PLC1FAULT; TRID = 201304; meterval = 350.78; cost = 20.00; soc = 78;
//    DATA_LOG();             	//4
////    LPUART_WriteBlocking(LPUART5, "5\n", 2);
//    type_of_data = FAULT; connector = 0; start_stop = STOP; reason = AVAILABLE1; TRID = 0; meterval = 0; cost = 0; soc = 0;
//    DATA_LOG();             	//5
////    LPUART_WriteBlocking(LPUART5, "6\n", 2);
//    type_of_data = FAULT; connector = 0; start_stop = STOP; reason = PLUGGEDIN1; TRID = 0; meterval = 0; cost = 0; soc = 0;
//    DATA_LOG();             	//6
////    LPUART_WriteBlocking(LPUART5, "7\n", 2);
//    type_of_data = FAULT; connector = 0; start_stop = STOP; reason = RECTIFIERFAULT; TRID = 0; meterval = 0; cost = 0; soc = 0;
//    DATA_LOG();             	//7
////    LPUART_WriteBlocking(LPUART5, "8\n", 2);
//    type_of_data = TRANSACTION; connector = 2; start_stop = STOP; reason = RECTIFIERFAULT; TRID = 201305; meterval = 4768.76; cost = 25.98; soc = 54;
//    DATA_LOG();        	   	//8
////    LPUART_WriteBlocking(LPUART5, "9\n", 2);
//    type_of_data = FAULT; connector = 0; start_stop = STOP; reason = AVAILABLE1; TRID = 0; meterval = 0; cost = 0; soc = 0;
//    DATA_LOG();				//9
//    type_of_data = FAULT; connector = 0; start_stop = STOP; reason = PLUGGEDIN1; TRID = 0; meterval = 0; cost = 0; soc = 0;
//    DATA_LOG();				//10
//    type_of_data = FAULT; connector = 0; start_stop = STOP; reason = AVAILABLE2; TRID = 0; meterval = 0; cost = 0; soc = 0;
//    DATA_LOG();				//11
//    type_of_data = FAULT; connector = 0; start_stop = STOP; reason = PLUGGEDIN2; TRID = 0; meterval = 0; cost = 0; soc = 0;
//    DATA_LOG();				//12
//    type_of_data = TRANSACTION; connector = 1; start_stop = START; reason = NO_REASON; TRID = 546783424; meterval = 351.0; cost = 0; soc = 54;
//    DATA_LOG();        	   	//13
//    type_of_data = FAULT; connector = 0; start_stop = STOP; reason = EMERGENCY; TRID = 0; meterval = 0; cost = 0; soc = 0;
//    DATA_LOG();				//14
//    type_of_data = TRANSACTION; connector = 1; start_stop = STOP; reason = EMERGENCY; TRID = 546783424; meterval = 171345543.0; cost = 1234567; soc = 100;
//    DATA_LOG();        	   	//15
//    type_of_data = FAULT; connector = 0; start_stop = STOP; reason = DC1METERCOMMERROR; TRID = 0; meterval = 0; cost = 0; soc = 0;
//    DATA_LOG();				//16
//    type_of_data = FAULT; connector = 0; start_stop = STOP; reason = DC2METERCOMMERROR; TRID = 0; meterval = 0; cost = 0; soc = 0;
//    DATA_LOG();				//17
//    type_of_data = FAULT; connector = 0; start_stop = STOP; reason = AVAILABLE1; TRID = 0; meterval = 0; cost = 0; soc = 0;
//    DATA_LOG();				//18
//    type_of_data = FAULT; connector = 0; start_stop = STOP; reason = AVAILABLE2; TRID = 0; meterval = 0; cost = 0; soc = 0;
//    DATA_LOG();				//19
//    type_of_data = FAULT; connector = 0; start_stop = STOP; reason = PLUGGEDIN2; TRID = 0; meterval = 0; cost = 0; soc = 0;
//    DATA_LOG();				//20
//    type_of_data = TRANSACTION; connector = 2; start_stop = START; reason = NO_REASON; TRID = 34567654; meterval = 4769.0; cost = 0; soc = 78;
//    DATA_LOG();        	   	//21
//    type_of_data = TRANSACTION; connector = 2; start_stop = STOP; reason = RFID_AUTH; TRID = 34567654; meterval = 4800.0; cost = 15.0; soc = 86;
//    DATA_LOG();        	   	//22
//    type_of_data = FAULT; connector = 0; start_stop = STOP; reason = VEHICLE2ERROR; TRID = 0; meterval = 0; cost = 0; soc = 0;
//    DATA_LOG();				//23
//    type_of_data = FAULT; connector = 0; start_stop = STOP; reason = PLC2FAULT; TRID = 0; meterval = 0; cost = 0; soc = 0;
//    DATA_LOG();				//24
//    type_of_data = FAULT; connector = 0; start_stop = STOP; reason = FINISHING2; TRID = 0; meterval = 0; cost = 0; soc = 0;
//    DATA_LOG();				//25
//    type_of_data = FAULT; connector = 0; start_stop = STOP; reason = AVAILABLE2; TRID = 0; meterval = 0; cost = 0; soc = 0;
//    DATA_LOG();				//26
//    type_of_data = FAULT; connector = 0; start_stop = STOP; reason = PLUGGEDIN2; TRID = 0; meterval = 0; cost = 0; soc = 0;
//    DATA_LOG();              //27

//    file = fopen("helloworld.txt","r");
//    for(int i=0; i<50; i++)
//    {
//    	fgets(R_buffer[i], 200, file);
//        if(R_buffer[i][1] == '1' || R_buffer[i][1] == '2')
//        {
//        	memcpy(transaction_buffer[countTRbuffer], R_buffer[i], strlen(R_buffer[i]));
//        	countTRbuffer++;
//        }
//        else if(R_buffer[i][1] == ' ')
//        {
//        	memcpy(fault_buffer[countFAULTbuffer], R_buffer[i], strlen(R_buffer[i]));
//        	countFAULTbuffer++;
//        }
//    }
//    fclose(file);

	else
	{
		countTRbuffer = 0;
		countFAULTbuffer = 0;
		index_transaction_logs = 0;
		index_fault_logs = 0;
		tr_address=0;
		event_address=0;
		f_open(&Fil, "helloworld.txt", FA_READ);
		for(int i=0; i<50; i++)
		{
			f_gets(R_buffer[i], 200, &Fil);
			if(R_buffer[i][1] == '1' || R_buffer[i][1] == '2')
			{
//  	  		memcpy(transaction_buffer[countTRbuffer], R_buffer[i], strlen(R_buffer[i]));
				strcpy(transaction_buffer[countTRbuffer], R_buffer[i]);
				countTRbuffer++;
			}
			else if(R_buffer[i][1] == ' ')
			{
//    			memcpy(fault_buffer[countFAULTbuffer], R_buffer[i], strlen(R_buffer[i]));
				strcpy(fault_buffer[countFAULTbuffer], R_buffer[i]);
				countFAULTbuffer++;
			}
		}
		f_close(&Fil);
//
////    file = fopen("eventlog.txt", "w");
////    fputs("           DATE                          TIME                                EVENT         \n", file);
////    fputs("___________________________________________________________________________________________\n", file);
////    for(int i=countFAULTbuffer-1; i>=0; i--)
////        fputs(fault_buffer[i], file);
////    fclose(file);

		f_open(&Fil, "eventlog.txt", FA_WRITE | FA_READ | FA_CREATE_ALWAYS);
		f_puts("           DATE                          TIME                                EVENT         \n", &Fil);
		f_puts("___________________________________________________________________________________________\n", &Fil);
		for(int i=countFAULTbuffer-1; i>=0; i--)
			f_puts(fault_buffer[i], &Fil);
		f_close(&Fil);

////    file = fopen("transactionlog.txt", "w");
////    fputs("GUN   TR.ID  CONDITION  DATE        TIME   SOC(%)  VEHICLEMAC       METERVAL(kWh)     EVENT       COST\n", file);
////    fputs("______________________________________________________________________________________________________\n", file);
////    for(int i=countTRbuffer-1; i>=0; i--)
////        fputs(transaction_buffer[i], file);
////    fclose(file);

		f_open(&Fil, "transactionlog.txt", FA_WRITE | FA_READ | FA_CREATE_ALWAYS);
		f_puts("GUN   TR.ID  CONDITION  DATE        TIME   SOC(%)  VEHICLEMAC       METERVAL(kWh)     EVENT       COST\n", &Fil);
		f_puts("______________________________________________________________________________________________________\n", &Fil);
		for(int i=countTRbuffer-1; i>=0; i--)
			f_puts(transaction_buffer[i], &Fil);
		f_close(&Fil);

////    file = fopen("eventlog.txt","r");
////    for(int i=0; i<countFAULTbuffer+2; i++)
////        fgets(fault_buffer[i], 200, file);
////    fclose(file);

		f_open(&Fil, "eventlog.txt", FA_READ);
		for(int i=0; i<countFAULTbuffer+2; i++)
			f_gets(fault_buffer[i], 200, &Fil);
		f_close(&Fil);

////    file = fopen("transactionlog.txt","r");
////    for(int i=0; i<countTRbuffer+2; i++)
////        fgets(transaction_buffer[i], 200, file);
////    fclose(file);

		f_open(&Fil, "transactionlog.txt", FA_READ);
		for(int i=0; i<countTRbuffer+2; i++)
			f_gets(transaction_buffer[i], 200, &Fil);
		f_close(&Fil);
	}

//    printf(".........................COMPLETE BUFFER...........................\n");
//
//    for(int j=0; j<countlines; j++)
//    {
//        for(int i=0; i<strlen(R_buffer[j]); i++)
//            printf("%c", R_buffer[j][i]);
//    }
//
//    printf(".........................TRANSACTION BUFFER...........................\n");
//    printf("countTRbuffer: %d\n", countTRbuffer);
//    for(int j=2; j<countTRbuffer+2; j++)
//    {
//        for(int i=0; i<strlen(transaction_buffer[j]); i++)
//            printf("%c", transaction_buffer[j][i]);
//    }
//
//    printf(".........................FAULT BUFFER...........................\n");
//    printf("countFAULTbuffer: %d\n", countFAULTbuffer);
//    for(int j=2; j<countFAULTbuffer+2; j++)
//    {
//        for(int i=0; i<strlen(fault_buffer[j]); i++)
//            printf("%c", fault_buffer[j][i]);
//    }

//    LPUART_WriteBlocking(LPUART5, "\n.........................COMPLETE BUFFER...........................\n", 69);
//
//    for(int j=0; j<countlines; j++)
//        LPUART_WriteBlocking(LPUART5, &R_buffer[j][0], strlen(R_buffer[j]));
//
//    LPUART_WriteBlocking(LPUART5, ".........................TRANSACTION BUFFER...........................\n", 71);
//    LPUART_WriteBlocking(LPUART5, "countTRbuffer: ", 15);
//    LPUART_WriteBlocking(LPUART5, &countTRbuffer, 1);
//    LPUART_WriteBlocking(LPUART5, "\n", 1);
//    for(int j=2; j<countTRbuffer+2; j++)
//        LPUART_WriteBlocking(LPUART5, &transaction_buffer[j][0], strlen(transaction_buffer[j]));
//
//    LPUART_WriteBlocking(LPUART5, ".........................FAULT BUFFER...........................\n", 65);
//    LPUART_WriteBlocking(LPUART5, "countFAULTbuffer: ", 18);
//    LPUART_WriteBlocking(LPUART5, &countFAULTbuffer, 1);
//    LPUART_WriteBlocking(LPUART5, "\n", 1);
//    for(int j=2; j<countFAULTbuffer+2; j++)
//        LPUART_WriteBlocking(LPUART5, &fault_buffer[j][0], strlen(fault_buffer[j]));
}

bool PowerLimitfaultDisable(int GUN_NO, bool logical_and)
{
	if(moduleType == Maxwell || moduleType == Belectriq)
	{
		if(logical_and)
			return true;
		else
			return false;
	}
	else
	{
		if(logical_and)
			return (readalarmstatus[GUN_NO] != 0x00004000);
		else
			return (readalarmstatus[GUN_NO] == 0x00004000);
	}
}

void AUTO_CHARGE_FUNCTION()
{
	if(autocharge_gun_command == 1 && auto_charge_flag)
	{
		if(firsttimefault == 1 && (chargeinfo.ControlPilotState == 1 || chargeinfo.ControlPilotState == 2 || chargeinfo.ControlPilotState == 3))
		{
			if(gunstatus == 0 && autocharge_gun_command == 1/* && gunselection == 1*/)
			{
				if(evsedcstatus.EVSEStatusCode == 0x0c)
				{
					evsedcstatus.EVSEStatusCode = 0x01;
					charging_flag[0] = 1;
				}
			}
		}
	}
	if(autocharge_gun_command2 == 1 && auto_charge_flag)
	{
		if(firsttimefault2 == 1 && (chargeinfo_1.ControlPilotState_1 == 1 || chargeinfo_1.ControlPilotState_1 == 2 || chargeinfo_1.ControlPilotState_1 == 3))
		{
			if(gunstatus2 == 0 && autocharge_gun_command2 == 1/* && gunselection == 2*/)
			{
				if(evsedcstatus_1.EVSEStatusCode_1 == 0x0c)
				{
					evsedcstatus_1.EVSEStatusCode_1 = 0x01;
					charging_flag[1] = 1;
					display("\n\rautocharge function...\n\r", 26);
				}
			}
		}
	}
}

void timeoutCheckforAutocharge()
{
	if(auto_charge_flag && autocharge_gun_command == 3)
	{
		if(!delay37Completed)
		{
			Delay14(30000000, &delay37Completed);
		}
		else
		{
			delay37Completed = false;
			autocharge_gun_command = 0;
//			autocharge_macid = 0;
			if(!dual_gun_simultaneous_charging_flag[1])
			{
				autocharge_authorize_mac_flag = 0;
				autocharge_macid = 0;
			}
//			gunstatus_display_finished_timeout = 10;
		}
	}
	else
	{
		delay37Completed = false;
		delay14flag = false;
	}
	if(auto_charge_flag && autocharge_gun_command2 == 3)
	{
		if(!delay38Completed)
		{
			Delay15(30000000, &delay38Completed);
		}
		else
		{
			delay38Completed = false;
			autocharge_gun_command2 = 0;
//			autocharge_macid = 0;
			if(!dual_gun_simultaneous_charging_flag[0])
			{
				autocharge_authorize_mac_flag = 0;
				autocharge_macid = 0;
			}
//			gunstatus2_display_finished_timeout = 10;
		}
	}
	else
	{
		delay38Completed = false;
		delay15flag = false;
	}
}

void system_reboot()
{
	if(chargeinfo.StateMachineState == 0x00 && chargeinfo.ControlPilotState == 0x00 && chargeinfo_1.StateMachineState_1 == 0x00 && chargeinfo_1.ControlPilotState_1 == 0x00)
	{
		if(!delay52Completed)
		{
			Delay28(SYSTEM_REBOOT_TIME_IDLE, &delay52Completed);
		}
		else
		{
			delay52Completed = false;
			NVIC_SystemReset();
		}
	}
	else
	{
		delay52Completed = false;
		delay28flag = false;
	}
}

void delay_between_log_display()
{
	if(transaction_display_flag == 0 && fault_display_flag == 0 && logs_display_selection != last_logs_display_selection && logs_display_selection)
	{
		transaction_display_flag = 1;
		fault_display_flag = 1;
		DATA_LOGGING(1);
	}
	last_logs_display_selection = logs_display_selection;
}

bool CheckGunWiseModuleWorking(uint8_t gun_no)
{
	switch(gun_no)
	{
		case 1:
			//NO_OF_MODULES_PER_GUN = 2, MODULE_MAX_ADDRESS = 4 :- 1 + 2 * 1 <= 1 + 4 => 3 <= 5 => true
			//NO_OF_MODULES_PER_GUN = 1, MODULE_MAX_ADDRESS = 2 :- 1 + 1 * 1 <= 1 + 2 => 2 <= 3 => true
			//NO_OF_MODULES_PER_GUN = 1, MODULE_MAX_ADDRESS = 4 :- 1 + 1 * 1 <= 1 + 4 => 2 <= 5 => true
			if(1 + NO_OF_MODULES_PER_GUN * 1 <= 1 + MODULE_MAX_ADDRESS)
			{
				for(uint8_t i = 1; i < 1 + NO_OF_MODULES_PER_GUN * 1; i++)
				{
					if(PEMcommflag[i-1] == 0 && moduleFaultflag[i-1] == 0)
						return true;
				}
				return false;
			}
			break;
		case 2:
			//NO_OF_MODULES_PER_GUN = 2, MODULE_MAX_ADDRESS = 4 :- 1 + 2 * 2 <= 1 + 4 => 5 <= 5 => true
			//NO_OF_MODULES_PER_GUN = 1, MODULE_MAX_ADDRESS = 2 :- 1 + 1 * 2 <= 1 + 2 => 3 <= 3 => true
			//NO_OF_MODULES_PER_GUN = 1, MODULE_MAX_ADDRESS = 4 :- 1 + 1 * 2 <= 1 + 4 => 3 <= 5 => true
			if(1 + NO_OF_MODULES_PER_GUN * 2 <= 1 + MODULE_MAX_ADDRESS)
			{
				for(uint8_t i = 1 + NO_OF_MODULES_PER_GUN * (2 - 1); i < 1 + NO_OF_MODULES_PER_GUN * 2; i++)
				{
					if(PEMcommflag[i-1] == 0 && moduleFaultflag[i-1] == 0)
						return true;
				}
				return false;
			}
			break;
		case 3:
			//NO_OF_MODULES_PER_GUN = 2, MODULE_MAX_ADDRESS = 4 :- 1 + 2 * 3 <= 1 + 4 => 7 <= 5 => false
			//NO_OF_MODULES_PER_GUN = 1, MODULE_MAX_ADDRESS = 2 :- 1 + 1 * 3 <= 1 + 2 => 4 <= 3 => false
			//NO_OF_MODULES_PER_GUN = 1, MODULE_MAX_ADDRESS = 4 :- 1 + 1 * 3 <= 1 + 4 => 4 <= 5 => true
			if(1 + NO_OF_MODULES_PER_GUN * 3 <= 1 + MODULE_MAX_ADDRESS)
			{
				for(uint8_t i = 1 + NO_OF_MODULES_PER_GUN * (3 - 1); i < 1 + NO_OF_MODULES_PER_GUN * 3; i++)
				{
					if(PEMcommflag[i-1] == 0 && moduleFaultflag[i-1] == 0)
						return true;
				}
				return false;
			}
			break;
		case 4:
			//NO_OF_MODULES_PER_GUN = 2, MODULE_MAX_ADDRESS = 4 :- 1 + 2 * 4 <= 1 + 4 => 9 <= 5 => false
			//NO_OF_MODULES_PER_GUN = 1, MODULE_MAX_ADDRESS = 2 :- 1 + 1 * 4 <= 1 + 2 => 5 <= 3 => false
			//NO_OF_MODULES_PER_GUN = 1, MODULE_MAX_ADDRESS = 4 :- 1 + 1 * 4 <= 1 + 4 => 5 <= 5 => true
			if(1 + NO_OF_MODULES_PER_GUN * 4 <= 1 + MODULE_MAX_ADDRESS)
			{
				for(uint8_t i = 1 + NO_OF_MODULES_PER_GUN * (4 - 1); i < 1 + NO_OF_MODULES_PER_GUN * 4; i++)
				{
					if(PEMcommflag[i-1] == 0 && moduleFaultflag[i-1] == 0)
						return true;
				}
				return false;
			}
			break;
		default:
			break;
	}
}

void CheckModuleWorking(uint8_t gun_no, uint8_t *no_of_modules_alive)
{
	*no_of_modules_alive = 0;
	switch(gun_no)
	{
		case 1:
			//NO_OF_MODULES_PER_GUN = 2, MODULE_MAX_ADDRESS = 4 :- 1 + 2 * 1 <= 1 + 4 => 3 <= 5 => true
			//NO_OF_MODULES_PER_GUN = 1, MODULE_MAX_ADDRESS = 2 :- 1 + 1 * 1 <= 1 + 2 => 2 <= 3 => true
			//NO_OF_MODULES_PER_GUN = 1, MODULE_MAX_ADDRESS = 4 :- 1 + 1 * 1 <= 1 + 4 => 2 <= 5 => true
			if(1 + NO_OF_MODULES_PER_GUN * 1 <= 1 + MODULE_MAX_ADDRESS)
			{
				for(uint8_t i = 1; i < 1 + NO_OF_MODULES_PER_GUN * 1; i++)
				{
					if(PEMcommflag[i-1] == 0 && moduleFaultflag[i-1] == 0)
						(*no_of_modules_alive)++;
				}
			}
			break;
		case 2:
			//NO_OF_MODULES_PER_GUN = 2, MODULE_MAX_ADDRESS = 4 :- 1 + 2 * 2 <= 1 + 4 => 5 <= 5 => true
			//NO_OF_MODULES_PER_GUN = 1, MODULE_MAX_ADDRESS = 2 :- 1 + 1 * 2 <= 1 + 2 => 3 <= 3 => true
			//NO_OF_MODULES_PER_GUN = 1, MODULE_MAX_ADDRESS = 4 :- 1 + 1 * 2 <= 1 + 4 => 3 <= 5 => true
			if(1 + NO_OF_MODULES_PER_GUN * 2 <= 1 + MODULE_MAX_ADDRESS)
			{
				for(uint8_t i = 1 + NO_OF_MODULES_PER_GUN * (2 - 1); i < 1 + NO_OF_MODULES_PER_GUN * 2; i++)
				{
					if(PEMcommflag[i-1] == 0 && moduleFaultflag[i-1] == 0)
						(*no_of_modules_alive)++;
				}
			}
			break;
		case 3:
			//NO_OF_MODULES_PER_GUN = 2, MODULE_MAX_ADDRESS = 4 :- 1 + 2 * 3 <= 1 + 4 => 7 <= 5 => false
			//NO_OF_MODULES_PER_GUN = 1, MODULE_MAX_ADDRESS = 2 :- 1 + 1 * 3 <= 1 + 2 => 4 <= 3 => false
			//NO_OF_MODULES_PER_GUN = 1, MODULE_MAX_ADDRESS = 4 :- 1 + 1 * 3 <= 1 + 4 => 4 <= 5 => true
			if(1 + NO_OF_MODULES_PER_GUN * 3 <= 1 + MODULE_MAX_ADDRESS)
			{
				for(uint8_t i = 1 + NO_OF_MODULES_PER_GUN * (3 - 1); i < 1 + NO_OF_MODULES_PER_GUN * 3; i++)
				{
					if(PEMcommflag[i-1] == 0 && moduleFaultflag[i-1] == 0)
						(*no_of_modules_alive)++;
				}
			}
			break;
		case 4:
			//NO_OF_MODULES_PER_GUN = 2, MODULE_MAX_ADDRESS = 4 :- 1 + 2 * 4 <= 1 + 4 => 9 <= 5 => false
			//NO_OF_MODULES_PER_GUN = 1, MODULE_MAX_ADDRESS = 2 :- 1 + 1 * 4 <= 1 + 2 => 5 <= 3 => false
			//NO_OF_MODULES_PER_GUN = 1, MODULE_MAX_ADDRESS = 4 :- 1 + 1 * 4 <= 1 + 4 => 5 <= 5 => true
			if(1 + NO_OF_MODULES_PER_GUN * 4 <= 1 + MODULE_MAX_ADDRESS)
			{
				for(uint8_t i = 1 + NO_OF_MODULES_PER_GUN * (4 - 1); i < 1 + NO_OF_MODULES_PER_GUN * 4; i++)
				{
					if(PEMcommflag[i-1] == 0 && moduleFaultflag[i-1] == 0)
						(*no_of_modules_alive)++;
				}
			}
			break;
		default:
			break;
	}
}

void store_hardware_faults()
{
	static bool temp[5] = {0}, last_temp[5] = {0};
	temp[0] = GPIO_PinRead(GPIO2, 0U);
	if(temp[0] == 1 && ((temp[0] != last_temp[0] && last_temp[0] == 0) || emergency_status[0] == 0))
	{
		emergency_status[0] = temp[0];
		emergency_status[1] = emergency_status[0];
	}
	last_temp[0] = temp[0];
	temp[1] = GPIO_PinRead(GPIO2, 1U);
	if(temp[1] == 1 && ((temp[1] != last_temp[1] && last_temp[1] == 0) || powerloss_status[0] == 0))
	{
		powerloss_status[0] = temp[1];
		powerloss_status[1] = powerloss_status[0];
	}
	last_temp[1] = temp[1];
	temp[2] = GPIO_PinRead(GPIO2, 2U);
	if(temp[2] == 1 && ((temp[2] != last_temp[2] && last_temp[2] == 0) || groundfault_status[0] == 0))
	{
		groundfault_status[0] = temp[2];
		groundfault_status[1] = groundfault_status[0];
	}
	last_temp[2] = temp[2];
	temp[3] = GPIO_PinRead(GPIO2, 3U);
	if(temp[3] == 1 && ((temp[3] != last_temp[3] && last_temp[3] == 0) || isolation1_status[0] == 0))
	{
		isolation1_status[0] = temp[3];
		isolation1_status[1] = isolation1_status[0];
	}
	last_temp[3] = temp[3];
	temp[4] = GPIO_PinRead(GPIO2, 4U);
	if(temp[4] == 1 && ((temp[4] != last_temp[4] && last_temp[4] == 0) || isolation2_status[0] == 0))
	{
		isolation2_status[0] = temp[4];
		isolation2_status[1] = isolation2_status[0];
	}
	last_temp[4] = temp[4];
}

void ready_gun_for_next_txn()
{
	if(txn_status == 4 && chargeinfo.StateMachineState == 0)
	{
		autocharge_gun_command = 0;
//		autocharge_macid = 0;
//		autocharge_authorize_mac_flag = 0;
		evsedcstatus.EVSEProcessingCA = 0x03;
		evsedcstatus.EVSEProcessingCC = 0x03;
		evsedcstatus.EVSEProcessingCPD = 0x03;
	}
	if(txn_status2 == 4 && chargeinfo_1.StateMachineState_1 == 0)
	{
		autocharge_gun_command2 = 0;
//		autocharge_macid = 0;
//		autocharge_authorize_mac_flag = 0;
		evsedcstatus_1.EVSEProcessingCA_1 = 0x03;
		evsedcstatus_1.EVSEProcessingCC_1 = 0x03;
		evsedcstatus_1.EVSEProcessingCPD_1 = 0x03;
	}
}

void set_MAX_ratings(uint8_t connectorID)
{
	if(connectorID == 1)
	{
	if(chargeinfo.StateMachineState > 1 && chargeinfo.StateMachineState <= 6 && chargeinfo_1.StateMachineState_1 > 1 && chargeinfo_1.StateMachineState_1 <= 6)
	{
		evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
		evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT2;
		evsedcmaxlimit.EVSEMaxPower = MAX_POWER2;
		if(!CheckGunWiseModuleWorking(1) && rectifier_fault_detect_on)
		{
			evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
			evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT3;
			evsedcmaxlimit.EVSEMaxPower = MAX_POWER3;
		}
	}
	else
	{
		evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
		evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT;
		evsedcmaxlimit.EVSEMaxPower = MAX_POWER;
		if(!CheckGunWiseModuleWorking(1) && rectifier_fault_detect_on)
		{
			evsedcmaxlimit.EVSEMaxVoltage = MAX_VOLTAGE;
			evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT3;
			evsedcmaxlimit.EVSEMaxPower = MAX_POWER3;
		}
		if(!CheckGunWiseModuleWorking(2) && rectifier_fault_detect_on)
		{
			if(evsedcmaxlimit.EVSEMaxCurrent != MAX_CURRENT3)
				evsedcmaxlimit.EVSEMaxCurrent = MAX_CURRENT2;
			if(evsedcmaxlimit.EVSEMaxPower != MAX_POWER3)
				evsedcmaxlimit.EVSEMaxPower = MAX_POWER2;
		}
	}
	}
	else
	{
		if(chargeinfo.StateMachineState > 1 && chargeinfo.StateMachineState <= 6 && chargeinfo_1.StateMachineState_1 > 1 && chargeinfo_1.StateMachineState_1 <= 6)
		{
			evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
			evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT2;
			evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER2;
			if(!CheckGunWiseModuleWorking(2) && rectifier_fault_detect_on)
			{
				evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT3;
				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER3;
			}
		}
		else
		{
			evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
			evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT;
			evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER;
			if(!CheckGunWiseModuleWorking(2) && rectifier_fault_detect_on)
			{
				evsedcmaxlimit_1.EVSEMaxVoltage_1 = MAX_VOLTAGE;
				evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT3;
				evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER3;
			}
			if(!CheckGunWiseModuleWorking(1) && rectifier_fault_detect_on)
			{
				if(evsedcmaxlimit_1.EVSEMaxCurrent_1 != MAX_CURRENT3)
					evsedcmaxlimit_1.EVSEMaxCurrent_1 = MAX_CURRENT2;
				if(evsedcmaxlimit_1.EVSEMaxPower_1 != MAX_POWER3)
					evsedcmaxlimit_1.EVSEMaxPower_1 = MAX_POWER2;
			}
		}
	}
}

//void CAN_CONFIGURE()
//{
//	  IOMUXC_SetPinConfig(
//		  IOMUXC_GPIO_AD_B0_04_FLEXCAN1_TX,          /* GPIO_AD_B0_04 functional properties : */
//	      0x90B1U);                               /* Slew Rate Field: Fast Slew Rate
//	                                                 Drive Strength Field: R0/6
//	                                                 Speed Field: 100MHz - 150MHz
//	                                                 Open Drain Enable Field: Open Drain Disabled
//	                                                 Pull / Keep Enable Field: Pull/Keeper Enabled
//	                                                 Pull / Keep Select Field: Keeper
//	                                                 Pull Up / Down Config. Field: 100K Ohm Pull Up
//	                                                 Hyst. Enable Field: Hysteresis Disabled */
//	  IOMUXC_SetPinConfig(
//		  IOMUXC_GPIO_AD_B0_05_FLEXCAN1_RX,          /* GPIO_AD_B0_05 PAD functional properties : */
//	      0x70A0U);                               /* Slew Rate Field: Slow Slew Rate
//	                                                 Drive Strength Field: R0/4
//	                                                 Speed Field: 100MHz - 150MHz
//	                                                 Open Drain Enable Field: Open Drain Disabled
//	                                                 Pull / Keep Enable Field: Pull/Keeper Enabled
//	                                                 Pull / Keep Select Field: Pull
//	                                                 Pull Up / Down Config. Field: 47K Ohm Pull Up
//	                                                 Hyst. Enable Field: Hysteresis Disabled */
//	  IOMUXC_SetPinConfig(
//		  IOMUXC_GPIO_SD_B0_04_FLEXCAN2_TX,          /* GPIO_SD_B0_04 PAD functional properties : */
//	      0x10B0U);                               /* Slew Rate Field: Slow Slew Rate
//	                                                 Drive Strength Field: R0/6
//	                                                 Speed Field: 100MHz - 150MHz
//	                                                 Open Drain Enable Field: Open Drain Disabled
//	                                                 Pull / Keep Enable Field: Pull/Keeper Enabled
//	                                                 Pull / Keep Select Field: Keeper
//	                                                 Pull Up / Down Config. Field: 100K Ohm Pull Down
//	                                                 Hyst. Enable Field: Hysteresis Disabled */
//	  IOMUXC_SetPinConfig(
//	      IOMUXC_GPIO_SD_B0_05_FLEXCAN2_RX,          /* GPIO_SD_B0_05 PAD functional properties : */
//	      0x10B0U);                               /* Slew Rate Field: Slow Slew Rate
//	                                                 Drive Strength Field: R0/6
//	                                                 Speed Field: 100MHz - 150MHz
//	                                                 Open Drain Enable Field: Open Drain Disabled
//	                                                 Pull / Keep Enable Field: Pull/Keeper Enabled
//	                                                 Pull / Keep Select Field: Keeper
//	                                                 Pull Up / Down Config. Field: 100K Ohm Pull Down
//	                                                 Hyst. Enable Field: Hysteresis Disabled */
//}
