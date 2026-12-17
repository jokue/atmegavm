# Optional AVR firmware builder (requires avr-gcc & avr-objcopy)
# Usage:
#   make -C firmware            # Builds libboard.a + example .bin images
#   make -C firmware clean

AVR_CC      ?= avr-gcc
AVR_AR      ?= avr-ar
AVR_OBJCOPY ?= avr-objcopy
AVR_OBJDUMP ?= avr-objdump

MCU         ?= atmega32
F_CPU       ?= 1000000UL
CFLAGS      := -std=c99 -Os -mmcu=$(MCU) -DF_CPU=$(F_CPU) -Wall -Wextra -Ilibboard

OUT_DIR     := build
LIB_SRCS    := $(wildcard libboard/*.c)
LIB_OBJS    := $(patsubst libboard/%.c,$(OUT_DIR)/libboard/%.o,$(LIB_SRCS))
LIB_TARGET  := $(OUT_DIR)/libboard.a

EXAMPLES    := hello_usart board_demo
BINS        := $(patsubst %,$(OUT_DIR)/%.bin,$(EXAMPLES))

.PHONY: all clean

all: $(LIB_TARGET) $(BINS)

$(OUT_DIR)/libboard/%.o: libboard/%.c
	@mkdir -p $(dir $@)
	$(AVR_CC) $(CFLAGS) -c $< -o $@

$(LIB_TARGET): $(LIB_OBJS)
	$(AVR_AR) rcs $@ $^

$(OUT_DIR)/%.elf: examples/%.c $(LIB_TARGET)
	@mkdir -p $(dir $@)
	$(AVR_CC) $(CFLAGS) $< -L$(OUT_DIR) -lboard -o $@

$(OUT_DIR)/%.bin: $(OUT_DIR)/%.elf
	$(AVR_OBJCOPY) -O binary -R .eeprom $< $@
	@echo "Built $@"

clean:
	rm -rf $(OUT_DIR)
