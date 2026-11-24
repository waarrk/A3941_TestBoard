PROJECT := a3941_testboard
PLUGINS := /Applications/STM32CubeIDE.app/Contents/Eclipse/plugins
TOOLS_BIN := $(firstword $(wildcard $(PLUGINS)/*gnu-tools-for-stm32.*.macosaarch64_*/tools/bin)):$(firstword $(wildcard $(PLUGINS)/*externaltools.make.macosaarch64_*/tools/bin))
PROGRAMMER := $(firstword $(wildcard $(PLUGINS)/*cubeprogrammer.macosaarch64_*/tools/bin/STM32_Programmer_CLI))
export PATH := $(TOOLS_BIN):$(PATH)

BUILD_TYPE ?= Debug
BUILD_DIR := build/$(BUILD_TYPE)

.PHONY: all flash monitor step sine stop duty clean

all: $(BUILD_DIR)/Makefile
	cmake --build $(BUILD_DIR)

$(BUILD_DIR)/Makefile:
	cmake -S . -B $(BUILD_DIR) -G "Unix Makefiles" -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake -DCMAKE_BUILD_TYPE=$(BUILD_TYPE)

flash: all
	"$(PROGRAMMER)" -c port=SWD -w $(BUILD_DIR)/$(PROJECT).elf -v -rst

monitor: all
	python3 tools/stlink.py monitor

step: all
	python3 tools/stlink.py step

sine: all
	python3 tools/stlink.py sine

stop: all
	python3 tools/stlink.py stop

duty: all
	python3 tools/stlink.py duty $(M) $(DUTY)

clean:
	rm -rf build
