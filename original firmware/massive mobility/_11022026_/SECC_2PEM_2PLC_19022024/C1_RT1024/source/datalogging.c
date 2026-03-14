/*
 * datalogging.c
 *
 *  Created on: 28-Aug-2024
 *      Author: Administrator
 */

#include "datalogging.h"
#include "delay.h"

char W_buffer[200];
void store_decimal(uint32_t, char*);
void store_float(float, char*);
void date_(uint8_t, uint8_t, uint16_t);
void time(uint8_t, uint8_t, uint8_t);
void transaction_data();
void fault_data();
void reason_identification(REASON);
void store_data_in_SDCARD();
void DATA_LOG();
void TransactionID(uint32_t*);
void findlen(uint32_t, uint8_t*);
void MeterValue(uint32_t);
void Cost(uint32_t);
void func(snvs_hp_rtc_datetime_t*);
void VehicleMACID(uint8_t*);

START_STOP start_stop = START;
TYPE_OF_DATA type_of_data;
REASON reason = OVERCURRENTAC, fault_reason = PLC1FAULT;
uint8_t connector = 1, fault_connector = 1;
uint32_t TRID = 45657;
float meterval = 123.79;
uint8_t vehiclemac[6] = {234,156,176,122,122,134};
float cost = 657.76;
uint8_t soc = 25;
uint8_t countlines = 0, countTRbuffer = 0, countFAULTbuffer = 0;

//DATE_TIME date_time2[10] = {{14, 8, 11, 37, 53, 2024},{14, 8, 11, 47, 0, 2024},{14, 8, 11, 54, 23, 2024},{14, 8, 12, 05, 23, 2024},{14, 8, 12, 15, 23, 2024},{14, 8, 12, 30, 2, 2024},{14, 8, 12, 35, 56, 2024},{14, 8, 12, 37, 34, 2024},{14, 8, 12, 45, 33, 2024},{14, 8, 13, 15, 23, 2024}};
//DATE_TIME date_time;
//int main()
//{
//    FILE *file = NULL;
//
//    // printf("%f\n", meterval);
//
//
//
//    // func(&date_time[0]);
//    // func(&date_time[1]);
//    file = fopen("helloworld.txt", "r");
//    for(int i=0;i<50;i++)
//    {
//        if(NULL != fgets(R_buffer_temp[i], 200, file))
//            countlines++;
//    }
//    fclose(file);
//
//    printf("countlines: %d\n",countlines);
//
//    write_data_2_SDCARD(TRANSACTION, file, 1, START, 201304, 302.56, NO_REASON, 65, cost, &vehiclemac[0], &countlines, &date_time2[0]);             //1
//    write_data_2_SDCARD(TRANSACTION, file, 2, START, 201305, 4543.98, NO_REASON, 30, cost, &vehiclemac[0], &countlines, &date_time2[0]);            //2
//    write_data_2_SDCARD(FAULT, file, 0, STOP, 0, 0, PLC1FAULT, 0, 0, &vehiclemac[0], &countlines, &date_time2[1]);                                  //3
//    write_data_2_SDCARD(TRANSACTION, file, 1, STOP, 201304, 350.78, PLC1FAULT, 78, cost, &vehiclemac[0], &countlines, &date_time2[1]);              //4
//    write_data_2_SDCARD(FAULT, file, 0, STOP, 0, 0, AVAILABLE1, 0, 0, &vehiclemac[0], &countlines, &date_time2[1]);                                 //5
//    write_data_2_SDCARD(FAULT, file, 0, STOP, 0, 0, PLUGGEDIN1, 0, 0, &vehiclemac[0], &countlines, &date_time2[1]);                                 //6
//    write_data_2_SDCARD(FAULT, file, 0, STOP, 0, 0, RECTIFIERFAULT, 0, 0, &vehiclemac[0], &countlines, &date_time2[1]);                             //7
//    write_data_2_SDCARD(TRANSACTION, file, 2, STOP, 201305, 4768.76, RECTIFIERFAULT, 54, cost, &vehiclemac[0], &countlines, &date_time2[1]);        //8
//    write_data_2_SDCARD(FAULT, file, 0, STOP, 0, 0, AVAILABLE1, 0, 0, &vehiclemac[0], &countlines, &date_time2[2]);                                 //9
//    write_data_2_SDCARD(FAULT, file, 0, STOP, 0, 0, PLUGGEDIN1, 0, 0, &vehiclemac[0], &countlines, &date_time2[2]);                                 //10
//    write_data_2_SDCARD(FAULT, file, 0, STOP, 0, 0, AVAILABLE2, 0, 0, &vehiclemac[0], &countlines, &date_time2[2]);                                 //11
//    write_data_2_SDCARD(FAULT, file, 0, STOP, 0, 0, PLUGGEDIN2, 0, 0, &vehiclemac[0], &countlines, &date_time2[2]);                                 //12
//    write_data_2_SDCARD(TRANSACTION, file, 1, START, 546783424, 351.0, NO_REASON, 54, cost, &vehiclemac[0], &countlines, &date_time2[3]);           //13
//    write_data_2_SDCARD(FAULT, file, 0, STOP, 0, 0, EMERGENCY, 0, 0, &vehiclemac[0], &countlines, &date_time2[4]);                                  //14
//    write_data_2_SDCARD(TRANSACTION, file, 1, STOP, 546783424, 171345543.0, EMERGENCY, 100, 1234567, &vehiclemac[0], &countlines, &date_time2[4]);     //15
//    write_data_2_SDCARD(FAULT, file, 0, STOP, 0, 0, DC1METERCOMMERROR, 0, 0, &vehiclemac[0], &countlines, &date_time2[4]);                          //16
//    write_data_2_SDCARD(FAULT, file, 0, STOP, 0, 0, DC2METERCOMMERROR, 0, 0, &vehiclemac[0], &countlines, &date_time2[4]);                          //17
//    write_data_2_SDCARD(FAULT, file, 0, STOP, 0, 0, AVAILABLE1, 0, 0, &vehiclemac[0], &countlines, &date_time2[5]);                                 //18
//    write_data_2_SDCARD(FAULT, file, 0, STOP, 0, 0, AVAILABLE2, 0, 0, &vehiclemac[0], &countlines, &date_time2[5]);                                 //19
//    write_data_2_SDCARD(FAULT, file, 0, STOP, 0, 0, PLUGGEDIN2, 0, 0, &vehiclemac[0], &countlines, &date_time2[5]);                                 //20
//    write_data_2_SDCARD(TRANSACTION, file, 2, START, 34567654, 4769.0, NO_REASON, 78, cost, &vehiclemac[0], &countlines, &date_time2[6]);           //21
//    write_data_2_SDCARD(TRANSACTION, file, 2, STOP, 34567654, 4800.0, RFID_AUTH, 86, cost, &vehiclemac[0], &countlines, &date_time2[7]);            //22
//    write_data_2_SDCARD(FAULT, file, 0, STOP, 0, 0, VEHICLE2ERROR, 0, 0, &vehiclemac[0], &countlines, &date_time2[8]);                              //23
//    write_data_2_SDCARD(FAULT, file, 0, STOP, 0, 0, PLC2FAULT, 0, 0, &vehiclemac[0], &countlines, &date_time2[9]);                                  //24
//    write_data_2_SDCARD(FAULT, file, 0, STOP, 0, 0, FINISHING2, 0, 0, &vehiclemac[0], &countlines, &date_time2[9]);                                 //25
//    write_data_2_SDCARD(FAULT, file, 0, STOP, 0, 0, AVAILABLE2, 0, 0, &vehiclemac[0], &countlines, &date_time2[9]);                                 //26
//    write_data_2_SDCARD(FAULT, file, 0, STOP, 0, 0, PLUGGEDIN2, 0, 0, &vehiclemac[0], &countlines, &date_time2[9]);                                 //27
//
//    file = fopen("helloworld.txt","r");
//    for(int i=0; i<50; i++)
//    {
//        fgets(R_buffer[i], 200, file);
//        if(R_buffer[i][1] == '1' || R_buffer[i][1] == '2')
//        {
//            memcpy(transaction_buffer[countTRbuffer], R_buffer[i], strlen(R_buffer[i]));
//            countTRbuffer++;
//        }
//        else if(R_buffer[i][1] == ' ')
//        {
//            memcpy(fault_buffer[countFAULTbuffer], R_buffer[i], strlen(R_buffer[i]));
//            countFAULTbuffer++;
//        }
//    }
//    fclose(file);
//
//    file = fopen("eventlog.txt", "w");
//    fputs("           DATE                          TIME                                EVENT         \n", file);
//    fputs("___________________________________________________________________________________________\n", file);
//    for(int i=countFAULTbuffer-1; i>=0; i--)
//        fputs(fault_buffer[i], file);
//    fclose(file);
//    file = fopen("transactionlog.txt", "w");
//    fputs("GUN   TR.ID  CONDITION  DATE        TIME   SOC(%)  VEHICLEMAC       METERVAL(kWh)     EVENT       COST\n", file);
//    fputs("______________________________________________________________________________________________________\n", file);
//    for(int i=countTRbuffer-1; i>=0; i--)
//        fputs(transaction_buffer[i], file);
//    fclose(file);
//
//    file = fopen("eventlog.txt","r");
//    for(int i=0; i<countFAULTbuffer+2; i++)
//        fgets(fault_buffer[i], 200, file);
//    fclose(file);
//
//    file = fopen("transactionlog.txt","r");
//    for(int i=0; i<countTRbuffer+2; i++)
//        fgets(transaction_buffer[i], 200, file);
//    fclose(file);
//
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
//}

void func(snvs_hp_rtc_datetime_t *date_time)
{
    printf("%d\t%d\t%d\n", (*date_time).day, (*date_time).minute, (*date_time).second);
    // printf("%d\t%d\t%d\n", date_time[1].date, date_time[1].minutes, date_time[1].seconds);
    // printf("%d\t%d\t%d\n", date_time[2].date, date_time[2].minutes, date_time[2].seconds);
}

void DATA_LOG()
{
	WDOG_Refresh(WDOG1_PERIPHERAL);
    // printf("1: ");
    // func(data_time);
    if(countlines<20)
    {
        store_data_in_SDCARD();
    }
    else
    {
//        file = fopen("helloworld.txt","r");
//        for(int i=0; i<20; i++)
//            fgets(temp_buffer[i], 200, file);
//        fclose(file);
//        remove("helloworld.txt");
//        // store_data_in_SDCARD(type_of_data, file, connector, start_stop, TRID, meterval, reason, soc, cost, vehiclemac, countlines);
//        file = fopen("helloworld.txt","a");
//        for(int i=10; i<20; i++)
//            fputs(temp_buffer[i], file);
//        fclose(file);
//        *countlines = *countlines - 10;
//        store_data_in_SDCARD(type_of_data, file, connector, start_stop, TRID, meterval, reason, soc, cost, vehiclemac, countlines, data_time);

    	char temp_buffer[50][200];

        f_open(&Fil, "helloworld.txt", FA_READ);
        for(int i=0; i<20; i++)
        	f_gets(temp_buffer[i], 200, &Fil);
        f_close(&Fil);
        f_unlink("helloworld.txt");
    	f_open(&Fil, "helloworld.txt", FA_WRITE | FA_READ | FA_CREATE_ALWAYS);
        for(int i=1; i<20; i++)
        	f_puts(temp_buffer[i], &Fil);
        f_close(&Fil);
        countlines = countlines - 1;
        store_data_in_SDCARD();
    }
}

void store_decimal(uint32_t a, char * b)
{
    int i = 0, len;
    char c[100];
    if(a == 0)
    {
    	c[i] = (a%10) + '0';
	    len = 1;
	    for(i=0;i<len; i++)
	        *(b+i) = c[len-1-i];
    }
    else
    {
    	while(a!=0)
    	    {
    	        c[i] = (a%10) + '0';
    	        i++;
    	        a/=10;
    	    }
    	    len = i;
    	    for(i=0;i<len; i++)
    	        *(b+i) = c[len-1-i];
    }
}

void store_float(float a, char * b)
{
    uint32_t decimal_val = a;
    uint32_t fraction_val = (int)((a - decimal_val) * 100);
    store_decimal(decimal_val, &(*(b + strlen(b))));
    strcat(b, ".");
    store_decimal(fraction_val, &(*(b + strlen(b))));
}

void date_(uint8_t D, uint8_t M, uint16_t Y)
{
    if(D<10)
        strcat(W_buffer, "0");
    store_decimal((uint32_t)D, &W_buffer[strlen(W_buffer)]);
    strcat(W_buffer, "/");
    if(M<10)
        strcat(W_buffer, "0");
    store_decimal((uint32_t)M, &W_buffer[strlen(W_buffer)]);
    strcat(W_buffer, "/");
    if(Y<10)
        strcat(W_buffer, "0");
    store_decimal((uint32_t)Y, &W_buffer[strlen(W_buffer)]);
}

void time(uint8_t hr, uint8_t min, uint8_t sec)
{
    if(hr<10)
        strcat(W_buffer, "0");
    store_decimal((uint32_t)hr, &W_buffer[strlen(W_buffer)]);
    strcat(W_buffer, ":");
    if(min<10)
        strcat(W_buffer, "0");
    store_decimal((uint32_t)min, &W_buffer[strlen(W_buffer)]);
    strcat(W_buffer, ":");
    if(sec<10)
        strcat(W_buffer, "0");
    store_decimal((uint32_t)sec, &W_buffer[strlen(W_buffer)]);
    strcat(W_buffer, " ");
}

void transaction_data()
{
    // printf("3: ");
    // func(date_time);
    // printf("\n%f\n", meterval);
    // strcpy(W_buffer, "TR");
    strcpy(W_buffer, " ");
    store_decimal(connector, &W_buffer[strlen(W_buffer)]);
    strcat(W_buffer, " ");
    TransactionID(&TRID);
    if(start_stop == START)
        strcat(W_buffer, " START ");
    else
        strcat(W_buffer, " STOP  ");
    date_(date_time.day, date_time.month, date_time.year);
    strcat(W_buffer, "   ");
    time(date_time.hour, date_time.minute, date_time.second);
    strcat(W_buffer, " ");
    store_decimal(soc, &W_buffer[strlen(W_buffer)]);
    if(soc<10)
        strcat(W_buffer, "  ");
    else if(soc<100)
        strcat(W_buffer, " ");
    strcat(W_buffer, " ");
    for(int i=0; i<6; i++)
    {
        // store_decimal(*(vehiclemac+i), &W_buffer[strlen(W_buffer)]);
        VehicleMACID(&vehiclemac[i]);
        if(i<5)
            strcat(W_buffer, ":");
    }
    strcat(W_buffer, "    ");
    MeterValue((uint32_t)meterval);
    if(start_stop == STOP)
    {
        strcat(W_buffer, "    ");
        reason_identification(reason);
        strcat(W_buffer, "  ");
        Cost((uint32_t)cost);
    }
    strcat(W_buffer, "\n");
}

void fault_data()
{
    // printf("4: ");
    // func(date_time);
    // strcpy(W_buffer, "FLT");
    strcpy(W_buffer, "         ");
    date_(date_time.day, date_time.month, date_time.year);
    strcat(W_buffer, "                    ");
    time(date_time.hour, date_time.minute, date_time.second);
    strcat(W_buffer, "                         ");
    reason_identification(reason);
    strcat(W_buffer, "\n");
}

void reason_identification(REASON reason)
{
    switch(reason)
    {
        case NO_REASON:
            break;
        case RFID_AUTH:
            strcat(W_buffer, "   RFIDSTOP   ");
            break;
        case REMOTESTOP:
            strcat(W_buffer, "  REMOTESTOP  ");
            break;
        case EMERGENCY:
            strcat(W_buffer, " EMERGENCYSTOP");
            break;
        case DOORSWITCH:
            strcat(W_buffer, "  DOORSWITCH  ");
            break;
        case EARTHFAULT:
            strcat(W_buffer, "  EARTHFAULT  ");
            break;
        case IMD1FAULT:
            strcat(W_buffer, "   IMD1FAULT  ");
            break;
        case IMD2FAULT:
            strcat(W_buffer, "   IMD2FAULT  ");
            break;
        case PLC1FAULT:
            strcat(W_buffer, "   PLC1FAULT  ");
            break;
        case PLC2FAULT:
            strcat(W_buffer, "   PLC2FAULT  ");
            break;
        case VEHICLE1ERROR:
            strcat(W_buffer, "VEHICLE1FAULT ");
            break;
        case VEHICLE2ERROR:
            strcat(W_buffer, "VEHICLE2FAULT ");
            break;
        case DC1METERCOMMERROR:
            strcat(W_buffer, "DC1METERFAULT ");
            break;
        case DC2METERCOMMERROR:
            strcat(W_buffer, "DC2METERFAULT ");
            break;
        case METERCOMMERROR:
            strcat(W_buffer, "  METERFAULT  ");
            break;
        case RECTIFIERFAULT:
            strcat(W_buffer, "RECTIFIERFAULT");
            break;
        case OVERTEMPERATURE1:
            strcat(W_buffer, "GUN1 OVERTEMP ");
            break;
        case OVERTEMPERATURE2:
            strcat(W_buffer, "GUN2 OVERTEMP ");
            break;
        case OVERVOLTAGEAC:
            strcat(W_buffer, "ACOVERVOLTAGE ");
            break;
        case UNDERVOLTAGEAC:
            strcat(W_buffer, "ACUNDERVOLTAGE");
            break;
        case OVERCURRENTAC:
            strcat(W_buffer, "ACOVERCURRENT ");
            break;
        case OVERVOLTAGEDC1:
            strcat(W_buffer, "DC1OVERVOLTAGE");
            break;
        case OVERVOLTAGEDC2:
            strcat(W_buffer, "DC2OVERVOLTAGE");
            break;
        case OVERCURRENTDC1:
            strcat(W_buffer, "DC1OVERCURRENT");
            break;
        case OVERCURRENTDC2:
            strcat(W_buffer, "DC2OVERCURRENT");
            break;
        case AVAILABLE1:
            strcat(W_buffer, "AVAILABLE GUN1");
            break;
        case AVAILABLE2:
            strcat(W_buffer, "AVAILABLE GUN2");
            break;
        case FINISHING1:
            strcat(W_buffer, "FINISHING GUN1");
            break;
        case FINISHING2:
            strcat(W_buffer, "FINISHING GUN2");
            break;
        case PLUGGEDIN1:
            strcat(W_buffer, "PLUGGEDIN GUN1");
            break;
        case PLUGGEDIN2:
            strcat(W_buffer, "PLUGGEDIN GUN2");
            break;
        case UNPLUGGED1:
            strcat(W_buffer, "UNPLUGGED GUN1");
            break;
        case UNPLUGGED2:
            strcat(W_buffer, "UNPLUGGED GUN2");
            break;
        case NO_FAULT:
            strcat(W_buffer, "NO FAULT GUN1 ");
            break;
        case NO_FAULT2:
            strcat(W_buffer, "NO FAULT GUN2 ");
            break;
        default:
            break;
    }
}

void store_data_in_SDCARD()
{
//    // printf("2 :");
//    // func(date_time);
//    file = fopen("helloworld.txt","a");
//    (*countlines)++;
//    if(type_of_data == TRANSACTION)
//        transaction_data(connector, start_stop, TRID, meterval, reason, soc, cost, vehiclemac, date_time);
//    else
//        fault_data(date_time, reason);
//    fputs(W_buffer, file);
//    memset(W_buffer, '\0', strlen(W_buffer));
//    // if(*countlines == 10)
//    // {
//    //     rewind(file);
//    //     *countlines = 0;
//    //     countTRbuffer = 0;
//    //     countFAULTbuffer = 0;
//    // }
//    fclose(file);
	if(FileOpenFailed)
	{
		if(f_open(&Fil, "helloworld.txt", FA_WRITE | FA_READ | FA_CREATE_ALWAYS) != FR_OK)
			FileOpenFailed = 1;
		else
			FileOpenFailed = 0;
	}
	else
	{
		f_open(&Fil, "helloworld.txt", FA_OPEN_EXISTING | FA_WRITE);
		f_lseek(&Fil, f_size(&Fil)); // Move The File Pointer To The EOF (End-Of-File)
	}
    countlines++;
    if(type_of_data == TRANSACTION)
        transaction_data();
    else
        fault_data();
	f_puts(W_buffer, &Fil);
    memset(W_buffer, '\0', strlen(W_buffer));
    f_close(&Fil);
}

void VehicleMACID(uint8_t *MACID)
{
    uint8_t len=0;
    findlen((uint32_t)*MACID, &len);
    switch(len)
    {
        case 0:
            strcat(W_buffer, "   ");
            break;
        case 1:
            store_decimal(*MACID, &W_buffer[strlen(W_buffer)]);
            strcat(W_buffer, "  ");
            break;
        case 2:
            store_decimal(*MACID, &W_buffer[strlen(W_buffer)]);
            strcat(W_buffer, " ");
            break;
        case 3:
            store_decimal(*MACID, &W_buffer[strlen(W_buffer)]);
            break;
        default:
            store_decimal(*MACID, &W_buffer[strlen(W_buffer)]);
            break;
    }
}

void TransactionID(uint32_t *TRID)
{
    uint8_t len=0;
    findlen(*TRID, &len);
    strcat(W_buffer, " ");
    switch(len)
    {
        case 0:
            strcat(W_buffer, "         ");
            break;
        case 1:
            strcat(W_buffer, "    ");
            store_decimal(*TRID, &W_buffer[strlen(W_buffer)]);
            strcat(W_buffer, "    ");
            break;
        case 2:
            strcat(W_buffer, "    ");
            store_decimal(*TRID, &W_buffer[strlen(W_buffer)]);
            strcat(W_buffer, "   ");
            break;
        case 3:
            strcat(W_buffer, "   ");
            store_decimal(*TRID, &W_buffer[strlen(W_buffer)]);
            strcat(W_buffer, "   ");
            break;
        case 4:
            strcat(W_buffer, "   ");
            store_decimal(*TRID, &W_buffer[strlen(W_buffer)]);
            strcat(W_buffer, "  ");
            break;
        case 5:
            strcat(W_buffer, "  ");
            store_decimal(*TRID, &W_buffer[strlen(W_buffer)]);
            strcat(W_buffer, "  ");
            break;
        case 6:
            strcat(W_buffer, "  ");
            store_decimal(*TRID, &W_buffer[strlen(W_buffer)]);
            strcat(W_buffer, " ");
            break;
        case 7:
            strcat(W_buffer, " ");
            store_decimal(*TRID, &W_buffer[strlen(W_buffer)]);
            strcat(W_buffer, " ");
            break;
        case 8:
            strcat(W_buffer, " ");
            store_decimal(*TRID, &W_buffer[strlen(W_buffer)]);
            break;
        case 9:
            store_decimal(*TRID, &W_buffer[strlen(W_buffer)]);
            break;
        default:
            store_decimal(*TRID, &W_buffer[strlen(W_buffer)]);
            break;
    }
    strcat(W_buffer, " ");
}

void MeterValue(uint32_t meterval)
{
    uint8_t len=0;
    findlen(meterval, &len);
    switch(len)
    {
        case 0:
            strcat(W_buffer, "         ");
            break;
        case 1:
            strcat(W_buffer, "    ");
            store_decimal(meterval, &W_buffer[strlen(W_buffer)]);
            strcat(W_buffer, "    ");
            break;
        case 2:
            strcat(W_buffer, "    ");
            store_decimal(meterval, &W_buffer[strlen(W_buffer)]);
            strcat(W_buffer, "   ");
            break;
        case 3:
            strcat(W_buffer, "   ");
            store_decimal(meterval, &W_buffer[strlen(W_buffer)]);
            strcat(W_buffer, "   ");
            break;
        case 4:
            strcat(W_buffer, "   ");
            store_decimal(meterval, &W_buffer[strlen(W_buffer)]);
            strcat(W_buffer, "  ");
            break;
        case 5:
            strcat(W_buffer, "  ");
            store_decimal(meterval, &W_buffer[strlen(W_buffer)]);
            strcat(W_buffer, "  ");
            break;
        case 6:
            strcat(W_buffer, "  ");
            store_decimal(meterval, &W_buffer[strlen(W_buffer)]);
            strcat(W_buffer, " ");
            break;
        case 7:
            strcat(W_buffer, " ");
            store_decimal(meterval, &W_buffer[strlen(W_buffer)]);
            strcat(W_buffer, " ");
            break;
        case 8:
            strcat(W_buffer, " ");
            store_decimal(meterval, &W_buffer[strlen(W_buffer)]);
            break;
        case 9:
            store_decimal(meterval, &W_buffer[strlen(W_buffer)]);
            break;
        default:
            store_decimal(meterval, &W_buffer[strlen(W_buffer)]);
            break;
    }
}

void Cost(uint32_t cost)
{
    uint8_t len=0;
    findlen(cost, &len);
    switch(len)
    {
        case 0:
            strcat(W_buffer, "       ");
            break;
        case 1:
            strcat(W_buffer, "  ");
            store_decimal(cost, &W_buffer[strlen(W_buffer)]);
            strcat(W_buffer, "    ");
            break;
        case 2:
            strcat(W_buffer, "  ");
            store_decimal(cost, &W_buffer[strlen(W_buffer)]);
            strcat(W_buffer, "   ");
            break;
        case 3:
            strcat(W_buffer, " ");
            store_decimal(cost, &W_buffer[strlen(W_buffer)]);
            strcat(W_buffer, "   ");
            break;
        case 4:
            strcat(W_buffer, " ");
            store_decimal(cost, &W_buffer[strlen(W_buffer)]);
            strcat(W_buffer, "  ");
            break;
        case 5:
            strcat(W_buffer, " ");
            store_decimal(cost, &W_buffer[strlen(W_buffer)]);
            strcat(W_buffer, " ");
            break;
        case 6:
            store_decimal(cost, &W_buffer[strlen(W_buffer)]);
            strcat(W_buffer, " ");
            break;
        case 7:
            store_decimal(cost, &W_buffer[strlen(W_buffer)]);
            break;
        default:
            store_decimal(cost, &W_buffer[strlen(W_buffer)]);
            break;
    }
}

void findlen(uint32_t var, uint8_t *len)
{
    uint8_t i=0;
    if(var == 0)
    	*len = 1;
    else
    {
    	while(var!=0)
    	{
    		i+=1;
    		var/=10;
    	}
    	*len = i;
    }
}
