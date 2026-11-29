# STS Studio, adapted from Feetec Firmware Contributors (MIT).
# Link order matches the original released application.
OUT ?= ../build/firmware
TARGET = $(OUT)/sts3215-f6p6
OBJ = $(OUT)/obj
ARM = arm-none-eabi-
MCU = -mcpu=cortex-m3 -mthumb
CFLAGS = $(MCU) -Os -Wall -fdata-sections -ffunction-sections -DGD32F130_150
CPPFLAGS = -Isrc -Ilib/CMSIS -Ilib/SPL/Include -I$(OBJ)
LD_SCRIPT = linker/GD32F130C6T.ld
LDFLAGS = $(MCU) -nostartfiles -specs=nano.specs -T$(LD_SCRIPT) -lc -lm -lnosys -Wl,--gc-sections -Wl,-Map=$(TARGET).map,--cref
MODULES = main uart_protocol pid_motor eeprom vtables util encoder i2c led adc motion pid motor uart_subsys dual_feedback encoder_bus profile cal_motion servo_regs
MODULES += kinematics as5600
OBJECTS = $(addprefix $(OBJ)/,$(addsuffix .o,$(MODULES))) $(OBJ)/startup_gd32f130.o

# Optimize Studio modules together. Preserve the native, separately compiled
# register drivers and startup ABI. These modules use fixed-width wire layouts.
STUDIO_MODULES = dual_feedback encoder_bus profile cal_motion kinematics as5600 servo_regs
$(addprefix $(OBJ)/,$(addsuffix .o,$(STUDIO_MODULES))): CFLAGS += -flto -fno-strict-aliasing -fno-ipa-sra -fno-ipa-cp -fno-inline-functions-called-once

.PHONY: all
all: $(TARGET).bin

$(OBJ)/%.o: src/%.c | $(OBJ)
	$(ARM)gcc -c $(CFLAGS) $(CPPFLAGS) -MMD -MP $< -o $@

$(OBJ)/profile.o: $(OBJ)/build_identity.h

$(OBJ)/startup_gd32f130.o: linker/startup_gd32f130.s | $(OBJ)
	$(ARM)gcc -x assembler-with-cpp -c $(MCU) $< -o $@

$(OBJ):
	mkdir -p $@

$(OBJ)/build_identity.h: FORCE | $(OBJ)
	python3 build_identity.py $@

.PHONY: FORCE
FORCE:

$(TARGET).elf: $(OBJECTS) $(LD_SCRIPT) Makefile
	$(ARM)gcc $(OBJECTS) $(LDFLAGS) -o $@
	$(ARM)size $@

$(TARGET).bin: $(TARGET).elf tools/pad_image.py
	$(ARM)objcopy -O binary $< $@
	python3 tools/pad_image.py $< $@

-include $(addprefix $(OBJ)/,$(addsuffix .d,$(MODULES)))
