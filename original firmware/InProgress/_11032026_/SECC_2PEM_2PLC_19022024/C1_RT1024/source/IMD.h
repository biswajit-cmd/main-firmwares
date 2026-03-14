/*
 * IMD.h
 *
 *  Created on: 12-Jul-2024
 *      Author: Administrator
 */

#ifndef IMD_H_
#define IMD_H_

#include "fsl_common.h"
#include "fsl_lpuart.h"
#include "modbus.h"
#include "Tonhe.h"
#include "delay.h"
#include "PLC.h"

extern uint16_t relay_delayms_configure[2];
extern uint32_t threshold_resistance[4];
#define IMD_type IMD_RS485_BACANCY
#define imd_dc_voltage_resolution 0.1
extern bool IMDCommfailure;

#endif /* IMD_H_ */
