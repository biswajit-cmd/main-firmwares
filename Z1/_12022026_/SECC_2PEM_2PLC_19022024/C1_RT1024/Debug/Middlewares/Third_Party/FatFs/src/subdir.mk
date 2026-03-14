################################################################################
# Automatically-generated file. Do not edit!
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Middlewares/Third_Party/FatFs/src/diskio.c \
../Middlewares/Third_Party/FatFs/src/ff.c \
../Middlewares/Third_Party/FatFs/src/ff_gen_drv.c 

C_DEPS += \
./Middlewares/Third_Party/FatFs/src/diskio.d \
./Middlewares/Third_Party/FatFs/src/ff.d \
./Middlewares/Third_Party/FatFs/src/ff_gen_drv.d 

OBJS += \
./Middlewares/Third_Party/FatFs/src/diskio.o \
./Middlewares/Third_Party/FatFs/src/ff.o \
./Middlewares/Third_Party/FatFs/src/ff_gen_drv.o 


# Each subdirectory must supply rules for building sources it contributes
Middlewares/Third_Party/FatFs/src/%.o: ../Middlewares/Third_Party/FatFs/src/%.c Middlewares/Third_Party/FatFs/src/subdir.mk
	@echo 'Building file: $<'
	@echo 'Invoking: MCU C Compiler'
	arm-none-eabi-gcc -D__REDLIB__ -DCPU_MIMXRT1024CAG4B -DCPU_MIMXRT1024CAG4B_cm7 -DSDK_OS_BAREMETAL -DXIP_EXTERNAL_FLASH=1 -DXIP_BOOT_HEADER_ENABLE=1 -DSERIAL_PORT_TYPE_UART=1 -DSDK_DEBUGCONSOLE=1 -DCR_INTEGER_PRINTF -DPRINTF_FLOAT_ENABLE=0 -D__MCUXPRESSO -D__USE_CMSIS -DDEBUG -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\drivers" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\xip" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\device" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\CMSIS" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\component\serial_manager" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\component\uart" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\utilities" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\component\lists" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\board" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\usb\device\class\cdc" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\usb\device\class" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\usb\device\include" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\usb\device\source" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\usb\device\source\ehci" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\usb\include" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\usb\phy" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\component\osa" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\source" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\usb\host" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\usb\host\class" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\usb\output\source\device" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\usb\output\source\device\class" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\source\generated" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\FATFS\App" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\FATFS\Target" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\Middlewares\Third_Party\FatFs\src" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\Middlewares\Third_Party\FatFs\src\option" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\MIDWARE\FATFS_SD" -O0 -fno-common -g3 -gdwarf-4 -Wall -c -ffunction-sections -fdata-sections -ffreestanding -fno-builtin -fmerge-constants -fmacro-prefix-map="$(<D)/"= -mcpu=cortex-m7 -mfpu=fpv5-sp-d16 -mfloat-abi=hard -mthumb -D__REDLIB__ -fstack-usage -specs=redlib.specs -MMD -MP -MF"$(@:%.o=%.d)" -MT"$(@:%.o=%.o)" -MT"$(@:%.o=%.d)" -o "$@" "$<"
	@echo 'Finished building: $<'
	@echo ' '


clean: clean-Middlewares-2f-Third_Party-2f-FatFs-2f-src

clean-Middlewares-2f-Third_Party-2f-FatFs-2f-src:
	-$(RM) ./Middlewares/Third_Party/FatFs/src/diskio.d ./Middlewares/Third_Party/FatFs/src/diskio.o ./Middlewares/Third_Party/FatFs/src/ff.d ./Middlewares/Third_Party/FatFs/src/ff.o ./Middlewares/Third_Party/FatFs/src/ff_gen_drv.d ./Middlewares/Third_Party/FatFs/src/ff_gen_drv.o

.PHONY: clean-Middlewares-2f-Third_Party-2f-FatFs-2f-src

