##############################################################################
# Makefile — SPS30 Firmware for STM32F411CEU6
# Toolchain: arm-none-eabi-gcc
# Standard : MISRA C:2012 (supplemented by -Wall -Wextra -Wpedantic)
##############################################################################

TARGET  := sps30_firmware
BUILD   := build
DEVICE  := STM32F411xE

# ── Toolchain ────────────────────────────────────────────────────────────────
CC      := arm-none-eabi-gcc
OBJCOPY := arm-none-eabi-objcopy
SIZE    := arm-none-eabi-size

# ── Source directories ───────────────────────────────────────────────────────
SRC_DIRS := Src
INC_DIRS := Inc \
            Drivers/CMSIS/Device/ST/STM32F4xx/Include \
            Drivers/CMSIS/Include

# ── Source files ─────────────────────────────────────────────────────────────
SRCS := Src/main.c          \
        Src/system_clock.c   \
        Src/usart_driver.c   \
        Src/shdlc.c          \
        Src/sps30.c          \
        Drivers/CMSIS/Device/ST/STM32F4xx/Source/system_stm32f4xx.c

# Startup file (assembler)
ASRC := Drivers/CMSIS/Device/ST/STM32F4xx/Source/startup_stm32f411xe.s

# ── Linker script ─────────────────────────────────────────────────────────────
LDSCRIPT := STM32F411CEUx_FLASH.ld

# ── Object files ──────────────────────────────────────────────────────────────
OBJS  := $(addprefix $(BUILD)/, $(SRCS:.c=.o))
OBJS  += $(addprefix $(BUILD)/, $(ASRC:.s=.o))

# ── CPU / FPU flags ───────────────────────────────────────────────────────────
CPU_FLAGS := -mcpu=cortex-m4         \
             -mthumb                  \
             -mfpu=fpv4-sp-d16        \
             -mfloat-abi=hard

# ── Preprocessor defines ──────────────────────────────────────────────────────
DEFS := -D$(DEVICE) \
        -DUSE_HAL_DRIVER

# ── Include paths ─────────────────────────────────────────────────────────────
INCS := $(addprefix -I, $(INC_DIRS))

# ── Warning and diagnostic flags ──────────────────────────────────────────────
# These flags approximate MISRA C:2012 enforcement at compiler level.
# A dedicated static-analysis tool (PC-lint Plus / MISRA GCC plugin) is
# required for full compliance verification.
WARN_FLAGS := -Wall                    \
              -Wextra                  \
              -Wpedantic               \
              -Wstrict-prototypes      \
              -Wmissing-prototypes     \
              -Wmissing-declarations   \
              -Wcast-align             \
              -Wconversion             \
              -Wsign-conversion        \
              -Wdouble-promotion       \
              -Wfloat-equal            \
              -Wshadow                 \
              -Wundef                  \
              -Wunused                 \
              -Wnull-dereference       \
              -Wformat=2               \
              -Werror

# ── Compiler flags ────────────────────────────────────────────────────────────
CFLAGS := $(CPU_FLAGS)     \
          $(DEFS)           \
          $(INCS)           \
          $(WARN_FLAGS)     \
          -std=c99          \
          -Os               \
          -ffunction-sections \
          -fdata-sections   \
          -ffreestanding    \
          -fno-common       \
          -fstack-usage     \
          -g3               \
          -MMD -MP

# ── Linker flags ──────────────────────────────────────────────────────────────
LDFLAGS := $(CPU_FLAGS)                    \
            -T$(LDSCRIPT)                   \
            -Wl,--gc-sections               \
            -Wl,-Map=$(BUILD)/$(TARGET).map \
            -Wl,--cref                      \
            -nostdlib                       \
            -lc -lgcc

# ── Rules ─────────────────────────────────────────────────────────────────────
.PHONY: all clean flash size

all: $(BUILD)/$(TARGET).elf $(BUILD)/$(TARGET).hex $(BUILD)/$(TARGET).bin
	$(SIZE) $<

$(BUILD)/$(TARGET).elf: $(OBJS)
	@mkdir -p $(@D)
	$(CC) $(OBJS) $(LDFLAGS) -o $@

$(BUILD)/$(TARGET).hex: $(BUILD)/$(TARGET).elf
	$(OBJCOPY) -O ihex $< $@

$(BUILD)/$(TARGET).bin: $(BUILD)/$(TARGET).elf
	$(OBJCOPY) -O binary -S $< $@

# C objects
$(BUILD)/%.o: %.c
	@mkdir -p $(@D)
	$(CC) $(CFLAGS) -c $< -o $@

# Assembler objects
$(BUILD)/%.o: %.s
	@mkdir -p $(@D)
	$(CC) $(CPU_FLAGS) -x assembler-with-cpp -c $< -o $@

# Dependency files
-include $(OBJS:.o=.d)

clean:
	rm -rf $(BUILD)

# Flash via ST-Link using OpenOCD
flash: $(BUILD)/$(TARGET).elf
	openocd -f interface/stlink.cfg \
	        -f target/stm32f4x.cfg  \
	        -c "program $< verify reset exit"

size: $(BUILD)/$(TARGET).elf
	$(SIZE) --format=berkeley $<
