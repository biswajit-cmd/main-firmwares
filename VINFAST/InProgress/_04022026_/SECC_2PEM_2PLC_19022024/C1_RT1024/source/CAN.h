/*
 * CAN.h
 *
 *  Created on: 02-Jun-2023
 *      Author: Administrator
 */

#ifndef CAN_H_
#define CAN_H_

#include <stdio.h>
#include "fsl_flexcan.h"
#include "peripherals.h"

extern bool CAN_receive_flag;
extern bool receive_complete_flag;
extern uint8_t messageselectionflag;
extern bool CAN_transmit_flag;
extern bool transmit_complete_flag;

extern flexcan_handle_t flexcanHandle;
extern volatile bool txComplete;
extern volatile bool rxComplete;
extern volatile bool wakenUp;
extern flexcan_mb_transfer_t txXfer, rxXfer;
extern flexcan_frame_t frame;
#define DLC (8)
extern uint8_t rxCompleteCounter;
extern uint8_t txCompleteCounter;
extern bool rxCompleteFlag;
extern bool txCompleteFlag;
extern bool changeoutputvoltage;
extern bool errorvar;
extern bool unhandled_interrupt;
extern uint32_t statuscounter;
extern void flexcanenablePEMinterrupts();
extern void flexcandisablePEMTXinterrupts();
extern void flexcanenablePEMTXinterrupts();
extern void flexcanenablePEMRXinterrupts();
extern void flexcandisablePEMRXinterrupts();
extern void flexcandisablePEMinterrupts();
extern bool PEMinterruptenableflag;
extern bool PEMTXinterruptenableflag;
extern bool PEMRXinterruptenableflag;
extern float setoutputvoltage, setoutputvoltage1, setoutputvoltage2;
extern float readoutputvoltage[8];
extern float readoutputcurrent[8];
extern uint32_t readalarmstatus[8];
extern uint32_t boot[8];
extern float setoutputcurrent[8];
extern float setoutputcurrent2;
//extern uint8_t currentmoduleno;
#define no_of_modules 2
extern void PEMFaultInfo();
extern float countactivemodule, countactivemodule2;
extern bool onetimeupdate[8], onetimeupdate2[8];
extern bool onetimeupdate3;
extern bool onetimeupdate4;
extern uint8_t module1failurecounter, module2failurecounter;
extern bool PEMComm;
#endif /* CAN_H_ */
