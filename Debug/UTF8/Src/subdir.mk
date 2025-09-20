################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (12.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../UTF8/Src/Fontmaker.c \
../UTF8/Src/IOT47_VN_font.c \
../UTF8/Src/graphic.c 

OBJS += \
./UTF8/Src/Fontmaker.o \
./UTF8/Src/IOT47_VN_font.o \
./UTF8/Src/graphic.o 

C_DEPS += \
./UTF8/Src/Fontmaker.d \
./UTF8/Src/IOT47_VN_font.d \
./UTF8/Src/graphic.d 


# Each subdirectory must supply rules for building sources it contributes
UTF8/Src/%.o UTF8/Src/%.su UTF8/Src/%.cyclo: ../UTF8/Src/%.c UTF8/Src/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32WB5Mxx -c -I../Core/Inc -I../Drivers/STM32WBxx_HAL_Driver/Inc -I../Drivers/STM32WBxx_HAL_Driver/Inc/Legacy -I../Drivers/CMSIS/Device/ST/STM32WBxx/Include -I../Drivers/CMSIS/Include -I../STM32_WPAN/App -I../Utilities/lpm/tiny_lpm -I../Middlewares/ST/STM32_WPAN -I../Middlewares/ST/STM32_WPAN/interface/patterns/ble_thread -I../Middlewares/ST/STM32_WPAN/interface/patterns/ble_thread/tl -I../Middlewares/ST/STM32_WPAN/interface/patterns/ble_thread/shci -I../Middlewares/ST/STM32_WPAN/utilities -I../Middlewares/ST/STM32_WPAN/ble/core -I../Middlewares/ST/STM32_WPAN/ble/core/auto -I../Middlewares/ST/STM32_WPAN/ble/core/template -I../Middlewares/ST/STM32_WPAN/ble/svc/Inc -I../Middlewares/ST/STM32_WPAN/ble/svc/Src -I../Utilities/sequencer -I../Middlewares/ST/STM32_WPAN/ble -I"D:/Do an/Luan_van/ECG_Medical_Device/ssd1306/Inc" -I"D:/Do an/Luan_van/ECG_Medical_Device/UTF8/Inc" -I"D:/Do an/Luan_van/ECG_Medical_Device/mpu6050/Inc" -I"D:/Do an/Luan_van/ECG_Medical_Device/SimpleKalMan/Inc" -I"D:/Do an/Luan_van/ECG_Medical_Device/Queue/Inc" -I"D:/Do an/Luan_van/ECG_Medical_Device/custom_BLE/Inc" -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-UTF8-2f-Src

clean-UTF8-2f-Src:
	-$(RM) ./UTF8/Src/Fontmaker.cyclo ./UTF8/Src/Fontmaker.d ./UTF8/Src/Fontmaker.o ./UTF8/Src/Fontmaker.su ./UTF8/Src/IOT47_VN_font.cyclo ./UTF8/Src/IOT47_VN_font.d ./UTF8/Src/IOT47_VN_font.o ./UTF8/Src/IOT47_VN_font.su ./UTF8/Src/graphic.cyclo ./UTF8/Src/graphic.d ./UTF8/Src/graphic.o ./UTF8/Src/graphic.su

.PHONY: clean-UTF8-2f-Src

