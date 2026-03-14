/*
 * ADC.h
 *
 *  Created on: 14-Dec-2023
 *      Author: Administrator
 */

#ifndef ADC_H_
#define ADC_H_

#include <stdint.h>
#include <stdbool.h>

extern void read_temperature();
extern uint8_t read_temperature_flag;
extern uint32_t ADCVal[4];
extern float Rtherm[4];
extern float gun1temp[2];
extern float gun2temp[2];
extern bool overtemp[2];
extern uint8_t COUNTER_OVERTEMP[2];
#endif /* ADC_H_ */
