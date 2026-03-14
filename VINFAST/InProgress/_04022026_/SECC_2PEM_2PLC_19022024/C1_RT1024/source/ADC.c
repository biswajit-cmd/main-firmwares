/*
 * ADC.c
 *
 *  Created on: 14-Dec-2023
 *      Author: Administrator
 */

#include <math.h>
#include "ADC.h"
#include "peripherals.h"
#include "delay.h"

void read_temperature()
{
	if(read_temperature_flag == 0)
		ADC_SetChannelConfig(ADC1_PERIPHERAL, ADC1_CH0_CONTROL_GROUP, &ADC1_channels_config[0]);
	else if(read_temperature_flag == 1)
	{
		ADCVal[0] = ADC_GetChannelConversionValue(ADC1_PERIPHERAL, ADC1_CH0_CONTROL_GROUP);
		if(ADCVal[0] != 4096)
		{
			Rtherm[0] = 1000.0 * ADCVal[0] / (fabs(4096 - ADCVal[0]));
			if(Rtherm[0]>=1000.0 && Rtherm[0]<=1500.0)
				gun1temp[0] = (Rtherm[0] - 1000.0) / 3.85;
			uint8_t gun1_dc_temperature0 = (uint8_t)gun1temp[0];
//			LPUART_WriteBlocking(debuggingLPUART, "T0:\n", 4);
//			LPUART_WriteBlocking(debuggingLPUART, &ADCVal[0], 2);
//			LPUART_WriteBlocking(debuggingLPUART, "\n", 1);
//			display_counter[10]++;
//			if(display_counter[10]>13)
//			{
//				display_counter[10] = 0;
//				SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
				display("TemperatureGUN1DC+: ", 20);
//				SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
				displaydecimaldata8bit(&gun1_dc_temperature0, 1);
//				SDK_DelayAtLeastUs(50, CLOCK_GetFreq(kCLOCK_CpuClk));
				display("\n\r", 2);
//				SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//			}

			if(gun1temp[0] > 80.0)
			{
				COUNTER_OVERTEMP[0]++;
				if(COUNTER_OVERTEMP[0] > 2)
				{
					overtemp[0] = 1;
					COUNTER_OVERTEMP[0] = 0;
				}
			}
			else
			{
				overtemp[0] = 0;
				COUNTER_OVERTEMP[0] = 0;
			}

		}
	}
	else if(read_temperature_flag == 2)
		ADC_SetChannelConfig(ADC1_PERIPHERAL, ADC1_CH0_CONTROL_GROUP, &ADC1_channels_config[1]);
	else if(read_temperature_flag == 3)
	{
		ADCVal[1] = ADC_GetChannelConversionValue(ADC1_PERIPHERAL, ADC1_CH0_CONTROL_GROUP);
		if(ADCVal[1] != 4096)
		{
			Rtherm[1] = 1000.0 * ADCVal[1] / (fabs(4096 - ADCVal[1]));
			if(Rtherm[1]>=1000.0 && Rtherm[1]<=1500.0)
				gun1temp[1] = (Rtherm[1] - 1000.0) / 3.85;
			uint8_t gun1_dc_temperature1 = (uint8_t)gun1temp[1];
//			LPUART_WriteBlocking(debuggingLPUART, "T1:\n", 4);
//			LPUART_WriteBlocking(debuggingLPUART, &ADCVal[1], 2);
//			LPUART_WriteBlocking(debuggingLPUART, "\n", 1);
//			display_counter[11]++;
//			if(display_counter[11]>13)
//			{
//				display_counter[11] = 0;
				display("TemperatureGUN1DC-: ", 20);
//				SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
				displaydecimaldata8bit(&gun1_dc_temperature1, 1);
//				SDK_DelayAtLeastUs(50, CLOCK_GetFreq(kCLOCK_CpuClk));
				display("\n\r", 2);
//				SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//			}
//			if(gun1temp[1] > 80.0)
//				overtemp[0] = 1;
//			else
//				overtemp[0] = 0;
			if(gun1temp[1] > 80.0)
			{
				COUNTER_OVERTEMP[0]++;
				if(COUNTER_OVERTEMP[0] > 2)
				{
					overtemp[0] = 1;
					COUNTER_OVERTEMP[0] = 0;
				}
			}
			else
			{
				overtemp[0] = 0;
				COUNTER_OVERTEMP[0] = 0;
			}
		}
	}
	else if(read_temperature_flag == 4)
		ADC_SetChannelConfig(ADC1_PERIPHERAL, ADC1_CH0_CONTROL_GROUP, &ADC1_channels_config[2]);
	else if(read_temperature_flag == 5)
	{
		ADCVal[2] = ADC_GetChannelConversionValue(ADC1_PERIPHERAL, ADC1_CH0_CONTROL_GROUP);
		if(ADCVal[2] != 4096)
		{
			Rtherm[2] = 1000.0 * ADCVal[2] / (fabs(4096 - ADCVal[2]));
			if(Rtherm[2]>=1000.0 && Rtherm[2]<=1500.0)
				gun2temp[0] = (Rtherm[2] - 1000.0) / 3.85;
			uint8_t gun2_dc_temperature0 = (uint8_t)gun2temp[0];
//			LPUART_WriteBlocking(debuggingLPUART, "T2:\n", 4);
//			LPUART_WriteBlocking(debuggingLPUART, &ADCVal[2], 2);
//			LPUART_WriteBlocking(debuggingLPUART, "\n", 1);
//			display_counter[12]++;
//			if(display_counter[12]>13)
//			{
//				display_counter[12] = 0;
				display("TemperatureGUN2DC+: ", 20);
//				SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
				displaydecimaldata8bit(&gun2_dc_temperature0, 1);
//				SDK_DelayAtLeastUs(50, CLOCK_GetFreq(kCLOCK_CpuClk));
				display("\n\r", 2);
//				SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//			}
//			if(gun2temp[0] > 80.0)
//				overtemp[1] = 1;
//			else
//				overtemp[1] = 0;
			if(gun2temp[0] > 80.0)
			{
				COUNTER_OVERTEMP[1]++;
				if(COUNTER_OVERTEMP[1] > 2)
				{
					overtemp[1] = 1;
					COUNTER_OVERTEMP[1] = 0;
				}
			}
			else
			{
				overtemp[1] = 0;
				COUNTER_OVERTEMP[1] = 0;
			}
		}
	}
	else if(read_temperature_flag == 6)
		ADC_SetChannelConfig(ADC1_PERIPHERAL, ADC1_CH0_CONTROL_GROUP, &ADC1_channels_config[3]);
	else if(read_temperature_flag == 7)
	{
		ADCVal[3] = ADC_GetChannelConversionValue(ADC1_PERIPHERAL, ADC1_CH0_CONTROL_GROUP);
		if(ADCVal[3] != 4096)
		{
			Rtherm[3] = 1000.0 * ADCVal[3] / (fabs(4096 - ADCVal[3]));
			if(Rtherm[3]>=1000.0 && Rtherm[3]<=1500.0)
				gun2temp[1] = (Rtherm[3] - 1000.0) / 3.85;
			uint8_t gun2_dc_temperature1 = (uint8_t)gun2temp[1];
//			LPUART_WriteBlocking(debuggingLPUART, "T3:\n", 4);
//			LPUART_WriteBlocking(debuggingLPUART, &ADCVal[3], 2);
//			LPUART_WriteBlocking(debuggingLPUART, "\n", 1);
//			display_counter[13]++;
//			if(display_counter[13]>13)
//			{
//				display_counter[13] = 0;
				display("TemperatureGUN2DC-: ", 20);
//				SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
				displaydecimaldata8bit(&gun2_dc_temperature1, 1);
//				SDK_DelayAtLeastUs(50, CLOCK_GetFreq(kCLOCK_CpuClk));
				display("\n\r", 2);
//				SDK_DelayAtLeastUs(100, CLOCK_GetFreq(kCLOCK_CpuClk));
//			}
//			if(gun2temp[1] > 80.0)
//				overtemp[1] = 1;
//			else
//				overtemp[1] = 0;
			if(gun2temp[1] > 80.0)
			{
				COUNTER_OVERTEMP[1]++;
				if(COUNTER_OVERTEMP[1] > 2)
				{
					overtemp[1] = 1;
					COUNTER_OVERTEMP[1] = 0;
				}
			}
			else
			{
				overtemp[1] = 0;
				COUNTER_OVERTEMP[1] = 0;
			}
		}
	}
}
