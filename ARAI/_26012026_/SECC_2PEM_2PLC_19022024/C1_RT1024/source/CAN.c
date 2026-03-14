/*
 * CAN.c
 *
 *  Created on: 02-Jun-2023
 *      Author: Administrator
 */

#include "CAN.h"

bool CAN_receive_flag = false;
bool receive_complete_flag = false;
uint8_t messageselectionflag = 0;
bool CAN_transmit_flag = false;
bool transmit_complete_flag = false;
