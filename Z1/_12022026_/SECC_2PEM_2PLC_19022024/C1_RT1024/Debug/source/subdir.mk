################################################################################
# Automatically-generated file. Do not edit!
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../source/ADC.c \
../source/C1_RT1024.c \
../source/CAN.c \
../source/FLOAT2BYTE.c \
../source/HMI.c \
../source/IMD.c \
../source/PLC.c \
../source/RFID.c \
../source/Tonhe.c \
../source/datalogging.c \
../source/delay.c \
../source/energymeter.c \
../source/ioexpander.c \
../source/ocpp.c \
../source/semihost_hardfault.c \
../source/usb_device_descriptor.c \
../source/virtual_com.c 

C_DEPS += \
./source/ADC.d \
./source/C1_RT1024.d \
./source/CAN.d \
./source/FLOAT2BYTE.d \
./source/HMI.d \
./source/IMD.d \
./source/PLC.d \
./source/RFID.d \
./source/Tonhe.d \
./source/datalogging.d \
./source/delay.d \
./source/energymeter.d \
./source/ioexpander.d \
./source/ocpp.d \
./source/semihost_hardfault.d \
./source/usb_device_descriptor.d \
./source/virtual_com.d 

OBJS += \
./source/ADC.o \
./source/C1_RT1024.o \
./source/CAN.o \
./source/FLOAT2BYTE.o \
./source/HMI.o \
./source/IMD.o \
./source/PLC.o \
./source/RFID.o \
./source/Tonhe.o \
./source/datalogging.o \
./source/delay.o \
./source/energymeter.o \
./source/ioexpander.o \
./source/ocpp.o \
./source/semihost_hardfault.o \
./source/usb_device_descriptor.o \
./source/virtual_com.o 


# Each subdirectory must supply rules for building sources it contributes
source/%.o: ../source/%.c source/subdir.mk
	@echo 'Building file: $<'
	@echo 'Invoking: MCU C Compiler'
	arm-none-eabi-gcc -D__REDLIB__ -DCPU_MIMXRT1024CAG4B -DCPU_MIMXRT1024CAG4B_cm7 -DSDK_OS_BAREMETAL -DXIP_EXTERNAL_FLASH=1 -DXIP_BOOT_HEADER_ENABLE=1 -DSERIAL_PORT_TYPE_UART=1 -DSDK_DEBUGCONSOLE=1 -DCR_INTEGER_PRINTF -DPRINTF_FLOAT_ENABLE=0 -D__MCUXPRESSO -D__USE_CMSIS -DDEBUG -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\drivers" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\xip" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\device" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\CMSIS" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\component\serial_manager" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\component\uart" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\utilities" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\component\lists" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\board" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\usb\device\class\cdc" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\usb\device\class" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\usb\device\include" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\usb\device\source" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\usb\device\source\ehci" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\usb\include" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\usb\phy" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\component\osa" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\source" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\usb\host" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\usb\host\class" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\usb\output\source\device" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\usb\output\source\device\class" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\source\generated" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\FATFS\App" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\FATFS\Target" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\Middlewares\Third_Party\FatFs\src" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\Middlewares\Third_Party\FatFs\src\option" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\MIDWARE\FATFS_SD" -O0 -fno-common -g3 -gdwarf-4 -Wall -c -ffunction-sections -fdata-sections -ffreestanding -fno-builtin -fmerge-constants -fmacro-prefix-map="$(<D)/"= -mcpu=cortex-m7 -mfpu=fpv5-sp-d16 -mfloat-abi=hard -mthumb -D__REDLIB__ -fstack-usage -specs=redlib.specs -MMD -MP -MF"$(@:%.o=%.d)" -MT"$(@:%.o=%.o)" -MT"$(@:%.o=%.d)" -o "$@" "$<"
	@echo 'Finished building: $<'
	@echo ' '


clean: clean-source

clean-source:
	-$(RM) ./source/ADC.d ./source/ADC.o ./source/C1_RT1024.d ./source/C1_RT1024.o ./source/CAN.d ./source/CAN.o ./source/FLOAT2BYTE.d ./source/FLOAT2BYTE.o ./source/HMI.d ./source/HMI.o ./source/IMD.d ./source/IMD.o ./source/PLC.d ./source/PLC.o ./source/RFID.d ./source/RFID.o ./source/Tonhe.d ./source/Tonhe.o ./source/datalogging.d ./source/datalogging.o ./source/delay.d ./source/delay.o ./source/energymeter.d ./source/energymeter.o ./source/ioexpander.d ./source/ioexpander.o ./source/ocpp.d ./source/ocpp.o ./source/semihost_hardfault.d ./source/semihost_hardfault.o ./source/usb_device_descriptor.d ./source/usb_device_descriptor.o ./source/virtual_com.d ./source/virtual_com.o

.PHONY: clean-source

