################################################################################
# Automatically-generated file. Do not edit!
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../drivers/fsl_adc.c \
../drivers/fsl_clock.c \
../drivers/fsl_common.c \
../drivers/fsl_common_arm.c \
../drivers/fsl_dmamux.c \
../drivers/fsl_edma.c \
../drivers/fsl_flexcan.c \
../drivers/fsl_gpio.c \
../drivers/fsl_lpspi.c \
../drivers/fsl_lpspi_edma.c \
../drivers/fsl_lpuart.c \
../drivers/fsl_lpuart_edma.c \
../drivers/fsl_pit.c \
../drivers/fsl_snvs_hp.c \
../drivers/fsl_snvs_lp.c \
../drivers/fsl_wdog.c \
../drivers/fsl_xbara.c 

C_DEPS += \
./drivers/fsl_adc.d \
./drivers/fsl_clock.d \
./drivers/fsl_common.d \
./drivers/fsl_common_arm.d \
./drivers/fsl_dmamux.d \
./drivers/fsl_edma.d \
./drivers/fsl_flexcan.d \
./drivers/fsl_gpio.d \
./drivers/fsl_lpspi.d \
./drivers/fsl_lpspi_edma.d \
./drivers/fsl_lpuart.d \
./drivers/fsl_lpuart_edma.d \
./drivers/fsl_pit.d \
./drivers/fsl_snvs_hp.d \
./drivers/fsl_snvs_lp.d \
./drivers/fsl_wdog.d \
./drivers/fsl_xbara.d 

OBJS += \
./drivers/fsl_adc.o \
./drivers/fsl_clock.o \
./drivers/fsl_common.o \
./drivers/fsl_common_arm.o \
./drivers/fsl_dmamux.o \
./drivers/fsl_edma.o \
./drivers/fsl_flexcan.o \
./drivers/fsl_gpio.o \
./drivers/fsl_lpspi.o \
./drivers/fsl_lpspi_edma.o \
./drivers/fsl_lpuart.o \
./drivers/fsl_lpuart_edma.o \
./drivers/fsl_pit.o \
./drivers/fsl_snvs_hp.o \
./drivers/fsl_snvs_lp.o \
./drivers/fsl_wdog.o \
./drivers/fsl_xbara.o 


# Each subdirectory must supply rules for building sources it contributes
drivers/%.o: ../drivers/%.c drivers/subdir.mk
	@echo 'Building file: $<'
	@echo 'Invoking: MCU C Compiler'
	arm-none-eabi-gcc -D__REDLIB__ -DCPU_MIMXRT1024CAG4B -DCPU_MIMXRT1024CAG4B_cm7 -DSDK_OS_BAREMETAL -DXIP_EXTERNAL_FLASH=1 -DXIP_BOOT_HEADER_ENABLE=1 -DSERIAL_PORT_TYPE_UART=1 -DSDK_DEBUGCONSOLE=1 -DCR_INTEGER_PRINTF -DPRINTF_FLOAT_ENABLE=0 -D__MCUXPRESSO -D__USE_CMSIS -DDEBUG -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\drivers" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\xip" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\device" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\CMSIS" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\component\serial_manager" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\component\uart" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\utilities" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\component\lists" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\board" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\usb\device\class\cdc" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\usb\device\class" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\usb\device\include" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\usb\device\source" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\usb\device\source\ehci" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\usb\include" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\usb\phy" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\component\osa" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\source" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\usb\host" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\usb\host\class" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\usb\output\source\device" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\usb\output\source\device\class" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\source\generated" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\FATFS\App" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\FATFS\Target" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\Middlewares\Third_Party\FatFs\src" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\Middlewares\Third_Party\FatFs\src\option" -I"D:\Workspace\Final DC Charger Code R&D\parallel module testing (Belectriq)\_12022026_\SECC_2PEM_2PLC_19022024\C1_RT1024\MIDWARE\FATFS_SD" -O0 -fno-common -g3 -gdwarf-4 -Wall -c -ffunction-sections -fdata-sections -ffreestanding -fno-builtin -fmerge-constants -fmacro-prefix-map="$(<D)/"= -mcpu=cortex-m7 -mfpu=fpv5-sp-d16 -mfloat-abi=hard -mthumb -D__REDLIB__ -fstack-usage -specs=redlib.specs -MMD -MP -MF"$(@:%.o=%.d)" -MT"$(@:%.o=%.o)" -MT"$(@:%.o=%.d)" -o "$@" "$<"
	@echo 'Finished building: $<'
	@echo ' '


clean: clean-drivers

clean-drivers:
	-$(RM) ./drivers/fsl_adc.d ./drivers/fsl_adc.o ./drivers/fsl_clock.d ./drivers/fsl_clock.o ./drivers/fsl_common.d ./drivers/fsl_common.o ./drivers/fsl_common_arm.d ./drivers/fsl_common_arm.o ./drivers/fsl_dmamux.d ./drivers/fsl_dmamux.o ./drivers/fsl_edma.d ./drivers/fsl_edma.o ./drivers/fsl_flexcan.d ./drivers/fsl_flexcan.o ./drivers/fsl_gpio.d ./drivers/fsl_gpio.o ./drivers/fsl_lpspi.d ./drivers/fsl_lpspi.o ./drivers/fsl_lpspi_edma.d ./drivers/fsl_lpspi_edma.o ./drivers/fsl_lpuart.d ./drivers/fsl_lpuart.o ./drivers/fsl_lpuart_edma.d ./drivers/fsl_lpuart_edma.o ./drivers/fsl_pit.d ./drivers/fsl_pit.o ./drivers/fsl_snvs_hp.d ./drivers/fsl_snvs_hp.o ./drivers/fsl_snvs_lp.d ./drivers/fsl_snvs_lp.o ./drivers/fsl_wdog.d ./drivers/fsl_wdog.o ./drivers/fsl_xbara.d ./drivers/fsl_xbara.o

.PHONY: clean-drivers

