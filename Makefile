MCU ?= atmega16
F_CPU ?= 1000000UL
AVR_CC ?= avr-gcc
AVR_OBJCOPY ?= avr-objcopy
HOST_CC ?= cc
CPPFLAGS := -DF_CPU=$(F_CPU)
CFLAGS := -std=c99 -Wall -Wextra -Werror -Os -mmcu=$(MCU)
BUILD_DIR := build
FIRMWARE := $(BUILD_DIR)/firmware
TEST_RUNNER := $(BUILD_DIR)/test_controller

.PHONY: all test lint flash clean

all: $(FIRMWARE).hex

$(BUILD_DIR):
	mkdir -p $@

$(FIRMWARE).elf: code.c controller.c controller.h | $(BUILD_DIR)
	$(AVR_CC) $(CPPFLAGS) $(CFLAGS) code.c controller.c -o $@

$(FIRMWARE).hex: $(FIRMWARE).elf
	$(AVR_OBJCOPY) -O ihex -R .eeprom $< $@

$(TEST_RUNNER): tests/test_controller.c controller.c controller.h | $(BUILD_DIR)
	$(HOST_CC) -std=c99 -Wall -Wextra -Werror -I. tests/test_controller.c controller.c -o $@

test: $(TEST_RUNNER)
	./$(TEST_RUNNER)

lint:
	$(AVR_CC) $(CPPFLAGS) $(CFLAGS) -fsyntax-only code.c controller.c
	$(HOST_CC) -std=c99 -Wall -Wextra -Werror -I. -fsyntax-only tests/test_controller.c controller.c

flash: $(FIRMWARE).hex
	avrdude -p $(MCU) -c $(PROGRAMMER) -U flash:w:$<:i

clean:
	rm -rf $(BUILD_DIR)
