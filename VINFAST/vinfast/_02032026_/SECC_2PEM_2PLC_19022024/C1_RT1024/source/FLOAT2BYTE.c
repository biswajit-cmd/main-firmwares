/*
 * FLOAT2BYTE.c
 *
 *  Created on: 02-Jun-2023
 *      Author: Administrator
 */

#include "FLOAT2BYTE.h"

uint8_t binaryarray[32] = {0};
uint8_t exponent;
float mantisa;
uint32_t convertFloatToHexString(float);
void signfunction(float);
uint8_t calculateexponent(float);
void binaryfunctionforexponent(uint8_t, uint8_t, uint8_t*);
void binaryfunctionformantisa(float, uint8_t*);
void convertbinarytohex(uint32_t*, uint8_t*, uint8_t*, uint8_t*, uint8_t*);
void display();
void displayHex(float, uint32_t*);
void calculate_CRC(uint8_t*, uint8_t*, uint8_t);

uint32_t convertFloatToHexString(float number)
{
	uint32_t hexvalue = 0;
	signfunction(number);
    exponent = calculateexponent((float)(fabs(number)));
    binaryfunctionforexponent(0, exponent, &binaryarray[8]);
    mantisa = (float) (fabs(number) / pow(2,exponent-127)) - 1;
    binaryfunctionformantisa(mantisa, &binaryarray[9]);
    convertbinarytohex(&hexvalue, &binaryarray[7], &binaryarray[15], &binaryarray[23], &binaryarray[31]);
    return hexvalue;
}

void convertbinarytohex(uint32_t*hexvalue, uint8_t*array, uint8_t*array1, uint8_t*array2, uint8_t*array3)
{
	uint8_t temp[4] = {0};
    for(uint8_t i=0; i<8; i++)
    {
        *(temp+0) = *(temp+0) + (*array) * pow(2,i);
        array = array - 1;
        *(temp+1) = *(temp+1) + (*array1) * pow(2,i);
        array1 = array1 - 1;
        *(temp+2) = *(temp+2) + (*array2) * pow(2,i);
        array2 = array2 - 1;
        *(temp+3) = *(temp+3) + (*array3) * pow(2,i);
        array3 = array3 - 1;
    }
    *hexvalue = (uint32_t)((uint32_t)(*(temp+3) * pow(256,0)) + (uint32_t)(*(temp+2) * pow(256,1)) + (uint32_t)(*(temp+1) * pow(256,2)) + (uint32_t)(*(temp+0) * pow(256,3)));
}

void binaryfunctionformantisa(float mantisa, uint8_t*array)
{
    for(uint8_t i=0; i<23; i++)
    {
    *array = (uint8_t)((float)(mantisa*2) / 1);
    mantisa = (float)((float)(mantisa*2) - *array);
    array = array + 1;
    }
}

void signfunction(float number)
{
    if (number >= 0.0)
        binaryarray[0] = 0;
    else
        binaryarray[0] = 1;
}

uint8_t calculateexponent(float number)
{
    int8_t x = -5;
    while(number - (float)pow(2,x) >= 0.0)
        x++;
    x--;
    return (uint8_t)(x + 127);
}

void binaryfunctionforexponent(uint8_t digit, uint8_t exponent, uint8_t*array)
{
    *array = exponent % 2;
    exponent = exponent / 2;
    digit++;
    array = array - 1;
    if(digit != 8)
        binaryfunctionforexponent(digit, exponent, array);
}

void calculate_CRC(uint8_t* crcbyte, uint8_t* data, uint8_t DataLength)
{
  uint16_t crc = 0xFFFF;
  uint8_t pos = 0;
  while(pos < DataLength) {
    crc ^= data[pos];
    uint8_t i = 8;
    while(i) {
      i -= 1;
      if(crc & 1){
        crc >>= 1;
        crc ^= 0xA001;
      }
      else{
        crc >>= 1;
      }
    }
    pos += 1;
  }
  *crcbyte = crc % 256;
  crcbyte = crcbyte + 1;
  *crcbyte = crc / 256;
}

