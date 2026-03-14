/*
 * modbus.h
 *
 *  Created on: 02-Jun-2023
 *      Author: Administrator
 */

#ifndef MODBUS_H_
#define MODBUS_H_

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include "peripherals.h"
#include "fsl_lpuart.h"

extern uint8_t receiveBuffer[200];
extern void ACEnergyMeter(uint32_t, uint32_t);
extern void DCEnergyMeter(uint32_t, uint32_t);
extern float byte2float(uint8_t*, bool);
extern void ftoc(float*, uint8_t);
extern bool modbusFlag;
extern bool modbusRequestFlag;
extern bool modbusResponseFlag;
extern bool f1;
extern bool f2;
extern float param[50];
extern uint16_t RBMS[20];
extern uint8_t afterpoint[20];
extern uint8_t beforepoint[20][10];
extern uint8_t CommSelection;
extern uint8_t last_CommSelection;
extern uint8_t ACMeterComm;
extern uint8_t readCounter;
extern bool acovervoltageflag;
extern bool acundervoltageflag;
extern bool meter;
extern uint32_t uarttimeout;
extern uint8_t meter_type; 			// 0 - AC, 1 - GUN1 DC, 2 - GUN2 DC
//extern uint8_t AC_meter_make; 			// 0 - Selec, 1 - Elmeasure
//extern uint8_t DC_meter_make[4];	// 0 - Rishabh, 1 - Elmeasure
extern void metercommfunc(uint8_t *meter_type);
extern bool RS485_bases_IMD_enabled;
extern bool IMD_flag, IMD_RS485_ENABLED;
extern uint8_t IMD_message_selection;
extern uint8_t IO_Status[4];
extern uint16_t imd_dc_voltage_sensed[4];
extern uint32_t total_insulation_resistance[4];
extern uint32_t positive_insulation_resistance[4];
extern uint32_t negetive_insulation_resistance[4];
extern bool IMDcomm;
extern uint8_t IMDcommcounter;
extern uint16_t meterTXflag, meterRXflag;
enum{
	IMD_RS485_CHINESE,
	IMD_RS485_BACANCY,
	IMD_RS485_BELECTRIQ,
};
#endif /* MODBUS_H_ */
