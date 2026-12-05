# Arduino IDE installs these tools outside PATH on Windows.
ifeq ($(OS),Windows_NT)
ARDUINO_TOOLS := $(subst \,/,$(LOCALAPPDATA))/Arduino15/packages/arduino/tools
ARDUINO_AVR_GCC := $(lastword $(sort $(wildcard $(ARDUINO_TOOLS)/avr-gcc/*/bin/avr-gcc.exe)))
ARDUINO_AVRDUDE := $(lastword $(sort $(wildcard $(ARDUINO_TOOLS)/avrdude/*/bin/avrdude.exe)))
endif

AVR_PREFIX ?= $(if $(ARDUINO_AVR_GCC),$(patsubst %gcc.exe,%,$(ARDUINO_AVR_GCC)),avr-)
AVRDUDE ?= $(if $(ARDUINO_AVRDUDE),$(ARDUINO_AVRDUDE),avrdude)
AVRDUDE_CONFIG ?= $(if $(filter $(ARDUINO_AVRDUDE),$(AVRDUDE)),$(wildcard $(dir $(ARDUINO_AVRDUDE))../etc/avrdude.conf))
PORT ?=

CC = $(AVR_PREFIX)gcc
OBJCOPY = $(AVR_PREFIX)objcopy
SIZE = $(AVR_PREFIX)size

TARGET = gantry-uno
MCU = atmega328p
SOURCES = Src/main.c Src/board.c Src/gantry.c Src/motion_planner.c Src/serial_console.c Src/joystick.c
HEADERS = $(wildcard Inc/*.h)
TARGET_FLAGS = -mmcu=$(MCU) -DF_CPU=16000000UL
CFLAGS = -std=gnu11 -Os -Wall -Wextra -Werror -ffunction-sections -fdata-sections
LDFLAGS = -Wl,--gc-sections

.PHONY: all flash size sim clean rebuild
all: $(TARGET).hex

# Remove the firmware and simulator build outputs.
clean:
ifeq ($(OS),Windows_NT)
	-del /Q $(TARGET).elf $(TARGET).hex 2>NUL
	-rmdir /S /Q build 2>NUL
else
	rm -f $(TARGET).elf $(TARGET).hex
	rm -rf build
endif

# Clean, then build the firmware from scratch.
rebuild:
	$(MAKE) clean
	$(MAKE) all

# Native simulator: the real firmware logic with sim/sim_board.c in place of
# Src/board.c and Src/main.c. Run ./build/gantry-sim and connect to the
# printed pseudo-terminal. Linux and macOS only.
HOST_CC ?= cc
SIM_SOURCES = sim/sim_board.c Src/gantry.c Src/motion_planner.c Src/serial_console.c Src/joystick.c
sim: build/gantry-sim

build/gantry-sim: $(SIM_SOURCES) $(HEADERS) Makefile
	mkdir -p build
	$(HOST_CC) -std=gnu11 -O2 -Wall -Wextra -Werror -Wno-format-truncation -IInc $(SIM_SOURCES) -o $@

$(TARGET).elf: $(SOURCES) $(HEADERS) Makefile
	"$(CC)" $(TARGET_FLAGS) $(CFLAGS) -IInc $(SOURCES) $(LDFLAGS) -o "$@"

$(TARGET).hex: $(TARGET).elf
	"$(OBJCOPY)" -O ihex -R .eeprom "$<" "$@"

size: $(TARGET).elf
	"$(SIZE)" -C --mcu=$(MCU) "$<"

flash: $(TARGET).hex
	$(if $(strip $(PORT)),,$(error Set PORT to the Uno serial port, for example PORT=COM7))
	"$(AVRDUDE)" $(if $(AVRDUDE_CONFIG),-C "$(AVRDUDE_CONFIG)") -p $(MCU) -c arduino -P "$(PORT)" -b 115200 -D -U "flash:w:$(TARGET).hex:i"

