# STS Studio, adapted from Feetec Firmware Contributors (MIT).
# Link order matches the original released application.
OUT ?= ../build/firmware
TARGET = $(OUT)/sts3215-f6p6
OBJ = $(OUT)/obj
ARM = arm-none-eabi-
MCU = -mcpu=cortex-m3 -mthumb
CFLAGS = $(MCU) -Oz -Wall -fdata-sections -ffunction-sections -DGD32F130_150
CPPFLAGS = -Isrc -Ilib/CMSIS -Ilib/SPL/Include -I$(OBJ)
LD_SCRIPT = linker/GD32F130C6T.ld
LDFLAGS = $(MCU) -nostartfiles -specs=nano.specs -T$(LD_SCRIPT) -lc -lm -lnosys -Wl,--gc-sections -Wl,-Map=$(TARGET).map,--cref
MODULES = main uart_protocol pid_motor eeprom vtables util encoder i2c led adc motion pid motor uart_subsys dual_feedback encoder_bus profile cal_motion servo_regs
MODULES += kinematics as5600
OBJECTS = $(addprefix $(OBJ)/,$(addsuffix .o,$(MODULES))) $(OBJ)/startup_gd32f130.o

# Optimize across native and Studio modules while retaining the original assembly
# reset/IRQ interface and the entry points used to exercise the shipped ELF.
CFLAGS += -flto -fno-strict-aliasing -fno-ipa-sra -fno-ipa-cp -fno-inline-functions-called-once
CFLAGS += -fno-schedule-insns2 -fno-tree-sra
LDFLAGS += -fno-schedule-insns2 -fno-tree-sra
ELF_ENTRY_POINTS = adc_read_voltage dual_motor_sample dual_output_sample dual_protected_effort dual_watch \
    eeprom_page_load_defaults encoder_bus_init encoder_bus_output_sample encoder_capture_drive encoder_pwm_update encoder_read_complete \
    encoder_start_read encoder_ticks kinematics_sample kinematics_watch_output overload_protect pid_output_apply position_motion_guard \
    position_pid_reset profile_poll ring_buf_obj_init servo_apply_baud servo_defaults_init servo_regs_load_eeprom \
    timer_tick_update uart_state_init update_temperature
comma := ,
LDFLAGS += $(addprefix -Wl$(comma)-u$(comma),$(ELF_ENTRY_POINTS))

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
