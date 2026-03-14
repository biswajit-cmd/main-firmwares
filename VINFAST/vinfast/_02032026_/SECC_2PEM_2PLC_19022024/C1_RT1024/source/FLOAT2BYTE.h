/*
 * FLOAT2BYTE.h
 *
 *  Created on: 02-Jun-2023
 *      Author: Administrator
 */

#ifndef FLOAT2BYTE_H_
#define FLOAT2BYTE_H_

#include <math.h>
#include <stdint.h>
extern uint8_t binaryarray[32];
extern uint8_t exponent;
extern float mantisa;
extern uint32_t convertFloatToHexString(float);
extern uint32_t FLOAT2HEX(float);
extern void signfunction(float);
extern uint8_t calculateexponent(float);
extern void binaryfunctionforexponent(uint8_t, uint8_t, uint8_t*);
extern void binaryfunctionformantisa(float, uint8_t*);
extern void convertbinarytohex(uint32_t*, uint8_t*, uint8_t*, uint8_t*, uint8_t*);
extern void calculate_CRC(uint8_t*, uint8_t*, uint8_t);

#endif /* FLOAT2BYTE_H_ */
