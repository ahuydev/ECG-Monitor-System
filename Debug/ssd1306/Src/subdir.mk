################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (12.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../ssd1306/Src/ssd1306.c \
../ssd1306/Src/ssd1306_fonts.c \
../ssd1306/Src/ssd1306_tests.c 

OBJS += \
./ssd1306/Src/ssd1306.o \
./ssd1306/Src/ssd1306_fonts.o \
./ssd1306/Src/ssd1306_tests.o 

C_DEPS += \
./ssd1306/Src/ssd1306.d \
./ssd1306/Src/ssd1306_fonts.d \
./ssd1306/Src/ssd1306_tests.d 


# Each subdirectory must supply rules for building sources it contributes
ssd1306/Src/%.o ssd1306/Src/%.su ssd1306/Src/%.cyclo: ../ssd1306/Src/%.c ssd1306/Src/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32WB5Mxx -c -I../Core/Inc -I../Drivers/STM32WBxx_HAL_Driver/Inc -I../Drivers/STM32WBxx_HAL_Driver/Inc/Legacy -I../Drivers/CMSIS/Device/ST/STM32WBxx/Include -I../Drivers/CMSIS/Include -I../STM32_WPAN/App -I../Utilities/lpm/tiny_lpm -I../Middlewares/ST/STM32_WPAN -I../Middlewares/ST/STM32_WPAN/interface/patterns/ble_thread -I../Middlewares/ST/STM32_WPAN/interface/patterns/ble_thread/tl -I../Middlewares/ST/STM32_WPAN/interface/patterns/ble_thread/shci -I../Middlewares/ST/STM32_WPAN/utilities -I../Middlewares/ST/STM32_WPAN/ble/core -I../Middlewares/ST/STM32_WPAN/ble/core/auto -I../Middlewares/ST/STM32_WPAN/ble/core/template -I../Middlewares/ST/STM32_WPAN/ble/svc/Inc -I../Middlewares/ST/STM32_WPAN/ble/svc/Src -I../Utilities/sequencer -I../Middlewares/ST/STM32_WPAN/ble -I"D:/Do an/Luan_van/ECG_Medical_Device/ssd1306/Inc" -I"D:/Do an/Luan_van/ECG_Medical_Device/UTF8/Inc" -I"D:/Do an/Luan_van/ECG_Medical_Device/mpu6050/Inc" -I"D:/Do an/Luan_van/ECG_Medical_Device/SimpleKalMan/Inc" -I"D:/Do an/Luan_van/ECG_Medical_Device/Queue/Inc" -I"D:/Do an/Luan_van/ECG_Medical_Device/custom_BLE/Inc" -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-ssd1306-2f-Src

clean-ssd1306-2f-Src:
	-$(RM) ./ssd1306/Src/ssd1306.cyclo ./ssd1306/Src/ssd1306.d ./ssd1306/Src/ssd1306.o ./ssd1306/Src/ssd1306.su ./ssd1306/Src/ssd1306_fonts.cyclo ./ssd1306/Src/ssd1306_fonts.d ./ssd1306/Src/ssd1306_fonts.o ./ssd1306/Src/ssd1306_fonts.su ./ssd1306/Src/ssd1306_tests.cyclo ./ssd1306/Src/ssd1306_tests.d ./ssd1306/Src/ssd1306_tests.o ./ssd1306/Src/ssd1306_tests.su

.PHONY: clean-ssd1306-2f-Src

