RADIOPORT ?= $(or $(PORT),/dev/ttyACM0)

IDF_VERSION ?= v6.1.1
IDF_BRANCH ?= $(IDF_VERSION)

# ESP-IDF location, in order: .IDF_PATH file, ./esp-idf (from 'make prepare'),
# then an EIM installation in ~/.espressif/$(IDF_VERSION) ('make eim-sdk').
IDF_PATH ?= $(shell if [ -f .IDF_PATH ]; then cat .IDF_PATH; elif [ -d "`pwd`/esp-idf" ]; then echo "`pwd`/esp-idf"; else echo '$(HOME)/.espressif/$(IDF_VERSION)/esp-idf'; fi)
IDF_TOOLS_PATH ?= $(shell if [ -f .IDF_TOOLS_PATH ]; then cat .IDF_TOOLS_PATH; elif [ -d "`pwd`/esp-idf-tools" ]; then echo "`pwd`/esp-idf-tools"; else echo '$(HOME)/.espressif/tools'; fi)
IDF_SOURCE ?= $(shell if [ -f .IDF_PATH ] || [ -d "`pwd`/esp-idf" ]; then echo '$(IDF_PATH)/export.sh'; else echo '$(HOME)/.espressif/tools/activate_idf_$(IDF_VERSION).sh'; fi)
IDF_INSTALL_PATH ?= $(shell echo `pwd`/esp-idf)
IDF_INSTALL_TOOLS_PATH ?= $(shell echo `pwd`/esp-idf-tools)
IDF_EXPORT_QUIET ?= 1
IDF_GITHUB_ASSETS ?= dl.espressif.com/github_assets
MAKEFLAGS += --silent

SHELL := /usr/bin/env bash

DEVICE ?= tanmatsu
BUILD ?= build/$(DEVICE)

export IDF_TOOLS_PATH
export IDF_GITHUB_ASSETS

# General targets

.PHONY: all
all: build flash

.PHONY: install
install: flash

# Preparation

.PHONY: prepare
prepare: submodules sdk

.PHONY: submodules
submodules:
	if [ ! -f .submodules_update_done ] || [ ! -f components/esp_hosted/CMakeLists.txt ]; then \
		echo "Updating submodules"; \
		git submodule update --init --recursive; \
		touch .submodules_update_done; \
	fi

.PHONY: sdk
sdk:
	if test -d "$(IDF_INSTALL_PATH)"; then echo -e "ESP-IDF target folder exists!\r\nPlease remove the folder or un-set the environment variable."; exit 1; fi
	if test -d "$(IDF_INSTALL_TOOLS_PATH)"; then echo -e "ESP-IDF tools target folder exists!\r\nPlease remove the folder or un-set the environment variable."; exit 1; fi
	git clone --recursive --branch "$(IDF_BRANCH)" https://github.com/espressif/esp-idf.git "$(IDF_INSTALL_PATH)" --depth=1 --shallow-submodules
	cd "$(IDF_INSTALL_PATH)"; git submodule update --init --recursive
	cd "$(IDF_INSTALL_PATH)"; IDF_TOOLS_PATH="$(IDF_INSTALL_TOOLS_PATH)" bash install.sh all

.PHONY: eim-sdk
eim-sdk:
	eim install --do-not-track true -i $(IDF_VERSION)

.PHONY: check-sdk
check-sdk:
	if test -d "$(IDF_PATH)"; then \
		printf '%s\n' "ESP-IDF $(IDF_VERSION) found at $(IDF_PATH)"; \
	else \
		printf 'ESP-IDF SDK not found. %s\n' "Install ESP-IDF $(IDF_VERSION) with 'make prepare' (into this folder) or 'make eim-sdk' (Espressif installation manager), or set IDF_PATH and IDF_TOOLS_PATH (or create .IDF_PATH and .IDF_TOOLS_PATH)." >&2; \
		exit 1; \
	fi

.PHONY: print-sdk
print-sdk:
	echo "ESP-IDF version:            $(IDF_VERSION)"
	echo "ESP-IDF path:               $(IDF_PATH)"
	echo "ESP-IDF tools:              $(IDF_TOOLS_PATH)"
	echo "ESP-IDF source command:     $(IDF_SOURCE)"

.PHONY: removesdk
removesdk:
	rm -rf "$(IDF_INSTALL_PATH)"
	rm -rf "$(IDF_INSTALL_TOOLS_PATH)"

.PHONY: refreshsdk
refreshsdk: removesdk sdk

.PHONY: menuconfig
menuconfig:
	source "$(IDF_SOURCE)" && idf.py menuconfig -DDEVICE=$(DEVICE)

# Cleaning

.PHONY: clean
clean:
	rm -rf $(BUILD)
	rm -f .submodules_update_done
	rm -f sdkconfig_*

.PHONY: fullclean
fullclean: clean
	rm -f sdkconfig
	rm -f sdkconfig.old
	rm -f sdkconfig.ci
	rm -f sdkconfig.defaults

# Check if build environment is set up correctly
.PHONY: checkbuildenv
checkbuildenv: check-sdk
	if [ -z "$(IDF_PATH)" ]; then echo "IDF_PATH is not set!"; exit 1; fi
	if [ -z "$(IDF_TOOLS_PATH)" ]; then echo "IDF_TOOLS_PATH is not set!"; exit 1; fi

# Building

.PHONY: build
build: checkbuildenv submodules
	source "$(IDF_SOURCE)" >/dev/null && idf.py -B $(BUILD) -DDEVICE=$(DEVICE) build

.PHONY: merge
merge: build
	source "$(IDF_SOURCE)" >/dev/null && idf.py -B $(BUILD) -DDEVICE=$(DEVICE) merge-bin

# Hardware

.PHONY: flash
flash: build
	source "$(IDF_SOURCE)" && \
	idf.py -B $(BUILD) flash -p $(RADIOPORT)

.PHONY: flashmonitor
flashmonitor: build
	source "$(IDF_SOURCE)" && \
	idf.py -B $(BUILD) flash -p $(RADIOPORT) monitor

.PHONY: erase
erase:
	source "$(IDF_SOURCE)" && idf.py -B $(BUILD) erase-flash -p $(RADIOPORT)

.PHONY: monitor
monitor:
	source "$(IDF_SOURCE)" && idf.py -B $(BUILD) monitor -p $(RADIOPORT)

.PHONY: openocd
openocd:
	source "$(IDF_SOURCE)" && idf.py -B $(BUILD) -DDEVICE=$(DEVICE) openocd

.PHONY: gdb
gdb:
	source "$(IDF_SOURCE)" && idf.py -B $(BUILD) -DDEVICE=$(DEVICE) gdb

.PHONY: gdbtui
gdbtui:
	source "$(IDF_SOURCE)" && idf.py -B $(BUILD) -DDEVICE=$(DEVICE) gdbtui

# Tools

.PHONY: size
size:
	source "$(IDF_SOURCE)" && idf.py -B $(BUILD) size

.PHONY: size-components
size-components:
	source "$(IDF_SOURCE)" && idf.py -B $(BUILD) size-components

.PHONY: size-files
size-files:
	source "$(IDF_SOURCE)" && idf.py -B $(BUILD) size-files

# Formatting

.PHONY: format
format:
	find main/tanmatsu/ -iname '*.h' -o -iname '*.c' -o -iname '*.cpp' | xargs clang-format -i

# Generate instruction json file
.PHONY: distrib
distrib:
	python generate_instructions.py


.PHONY: oldmerge
oldmerge:
	python -m esptool --chip esp32c6 merge_bin -o build/merged.bin --flash_size 8MB --flash_freq 80m 0x0 build/tanmatsu/bootloader/bootloader.bin 0x8000 build/tanmatsu/partition_table/partition-table.bin 0xd000 build/tanmatsu/ota_data_initial.bin 0x10000 build/tanmatsu/tanmatsu-radio.bin

.PHONY: compress
compress: merge
	zlib-flate -compress=9 > $(BUILD)/merged-binary.zz < $(BUILD)/merged-binary.bin
	echo "[{\"file\": \"merged-binary.zz\", \"offset\": 0, \"size\": $$(wc -c $(BUILD)/merged-binary.bin | awk '{print $$1}')}]" > $(BUILD)/instructions.json
