PROJECT := a3941_cmdvel
PLUGINS := /Applications/STM32CubeIDE.app/Contents/Eclipse/plugins
TOOLS_BIN := $(firstword $(wildcard $(PLUGINS)/*gnu-tools-for-stm32.*.macosaarch64_*/tools/bin)):$(firstword $(wildcard $(PLUGINS)/*externaltools.make.macosaarch64_*/tools/bin))
PROGRAMMER := $(firstword $(wildcard $(PLUGINS)/*cubeprogrammer.macosaarch64_*/tools/bin/STM32_Programmer_CLI))
export PATH := $(TOOLS_BIN):$(PATH)

BUILD_TYPE ?= Debug
BUILD_DIR := build/$(BUILD_TYPE)

.PHONY: all flash clean

all: $(BUILD_DIR)/Makefile
	cmake --build $(BUILD_DIR)

$(BUILD_DIR)/Makefile:
	cmake -S . -B $(BUILD_DIR) -G "Unix Makefiles" -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake -DCMAKE_BUILD_TYPE=$(BUILD_TYPE)

flash: all
	"$(PROGRAMMER)" -c port=SWD -w $(BUILD_DIR)/$(PROJECT).elf -v -rst

clean:
	rm -rf build

.PHONY: drive plot
drive:
	python3 tools/drive.py $(PORT)

plot:
	python3.14 tools/plot.py $(PORT)

.PHONY: host-test
host-test:
	mkdir -p build/host
	cc -std=c11 -Wall -Wextra -Werror -IApp/Inc App/test/test_host.c App/Src/frame.c App/Src/drive.c App/Src/velocity.c -o build/host/test_host
	build/host/test_host
