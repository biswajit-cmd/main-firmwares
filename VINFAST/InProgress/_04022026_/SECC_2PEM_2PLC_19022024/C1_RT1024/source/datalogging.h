/*
 * datalogging.h
 *
 *  Created on: 28-Aug-2024
 *      Author: Administrator
 */

#ifndef DATALOGGING_H_
#define DATALOGGING_H_

#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include "ff.h"
#include "fatfs.h"
#include "FATFS_SD.h"

typedef enum{
    NO_REASON,
    RFID_AUTH,
    REMOTESTOP,
    EMERGENCY,
    DOORSWITCH,
    EARTHFAULT,
    IMD1FAULT,
    IMD2FAULT,
    PLC1FAULT,
    PLC2FAULT,
    VEHICLE1ERROR,
    VEHICLE2ERROR,
    DC1METERCOMMERROR,
    DC2METERCOMMERROR,
    METERCOMMERROR,
    RECTIFIERFAULT,
    OVERTEMPERATURE1,
    OVERTEMPERATURE2,
    OVERVOLTAGEAC,
    UNDERVOLTAGEAC,
    OVERCURRENTAC,
    OVERVOLTAGEDC1,
    OVERVOLTAGEDC2,
    OVERCURRENTDC1,
    OVERCURRENTDC2,
    AVAILABLE1,
    AVAILABLE2,
    FINISHING1,
    FINISHING2,
    PLUGGEDIN1,
    PLUGGEDIN2,
	UNPLUGGED1,
	UNPLUGGED2,
	NO_FAULT,
	NO_FAULT2,
	RECTIFIERFAULT1,
	RECTIFIERFAULT2,
}REASON;

typedef enum{
    START,
    STOP,
}START_STOP;

typedef enum{
    TRANSACTION,
    FAULT,
}TYPE_OF_DATA;

//typedef struct{
//    uint8_t date;
//    uint8_t month;
//    uint8_t hour;
//    uint8_t minutes;
//    uint8_t seconds;
//    uint16_t year;
//}DATE_TIME;

extern char W_buffer[200];
extern void store_decimal(uint32_t, char*);
extern void store_float(float, char*);
extern void date_(uint8_t, uint8_t, uint16_t);
extern void time(uint8_t, uint8_t, uint8_t);
extern void transaction_data();
extern void fault_data();
extern void reason_identification(REASON);
extern void store_data_in_SDCARD();
extern void DATA_LOG();
extern void TransactionID(uint32_t*);
extern void findlen(uint32_t, uint8_t*);
extern void MeterValue(uint32_t);
extern void Cost(uint32_t);
extern void func(snvs_hp_rtc_datetime_t*);
extern void VehicleMACID(uint8_t*);

extern START_STOP start_stop;
extern TYPE_OF_DATA type_of_data;
extern REASON reason, fault_reason;
extern uint8_t connector, fault_connector;
extern uint32_t TRID;
extern float meterval;
extern uint8_t vehiclemac[6];
extern float cost;
extern uint8_t soc;
extern uint8_t countlines, countTRbuffer, countFAULTbuffer;

extern snvs_hp_rtc_datetime_t date_time2[10];
extern snvs_hp_rtc_datetime_t date_time, start_time[4], stop_time[4];

extern void READ_WRITE();
extern uint8_t SDCARD_TX_RX_TIMEOUT_COUNTER, SDCARD_TX_RX_TIMEOUT_COUNTER2, SDCARD_TX_RX_TIMEOUT_COUNTER3;
extern bool SDCARD_TX_RX_TIMEOUT_FLAG, SDCARD_TX_RX_TIMEOUT_FLAG2, SDCARD_TX_RX_TIMEOUT_FLAG3;
extern FRESULT FR_Status;
extern char RW_Buffer[200];
extern FATFS FatFs;
extern FIL Fil;
extern FATFS *FS_Ptr;
extern UINT RWC, WWC; // Read/Write Word Counter
extern DWORD FreeClusters;
extern uint32_t TotalSize, FreeSpace;
extern bool FileOpenFailed;
extern bool datalogflag[24];
extern char transaction_buffer[50][200], fault_buffer[50][200];
extern bool transaction_display_flag, fault_display_flag;
#endif /* DATALOGGING_H_ */
