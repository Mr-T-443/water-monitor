LEO_DIR       := leonardo
ESP_DIR       := esp8266
PUMP_DIR      := node_pump_controller
BUILD         := build
LEO_BUILD     := $(BUILD)/leonardo
ESP_BUILD     := $(BUILD)/esp8266
PUMP_BUILD    := $(BUILD)/node_pump_controller

MCU           := atmega32u4
F_CPU         := 16000000UL
PORT          ?= /dev/ttyACM0
BAUD          := 57600
LEO_TARGET    := sht40_node

ESP_PORT      ?= /dev/ttyUSB0
ESP_ENV       ?= esp07
ESP_OTA_ENV   ?= esp07_ota

PUMP_PORT     ?= /dev/ttyUSB1
PUMP_ENV      ?= esp12f
PUMP_OTA_ENV  ?= esp12f_ota

LEO_SRCS      := $(addprefix $(LEO_DIR)/,main.c config.c sampler.c adc_hal.c twi.c sht40.c bmp280.c ina3221.c ds18b20.c probe.c rain.c ultrasonic.c uart.c led.c)
LEO_HDRS      := $(addprefix $(LEO_DIR)/,main.h config.h sampler.h adc_hal.h twi.h sht40.h bmp280.h ina3221.h ds18b20.h probe.h rain.h ultrasonic.h uart.h led.h)
LEO_TEST_SRC  := $(LEO_DIR)/tests/test_firmware.c $(addprefix $(LEO_DIR)/,config.c sampler.c adc_hal.c sht40.c bmp280.c ina3221.c ds18b20.c probe.c rain.c ultrasonic.c uart.c led.c)

ESP_SRCS      := $(addprefix $(ESP_DIR)/src/,main.cpp wifi_mgr.cpp ota_mgr.cpp leo_uart.cpp mqtt_mgr.cpp espnow_link.cpp status_led.cpp tds_mgr.cpp)
ESP_HDRS      := $(addprefix $(ESP_DIR)/include/,config.h wifi_mgr.h ota_mgr.h leo_uart.h mqtt_mgr.h espnow_link.h status_led.h tds_mgr.h)
ESP_TEST_SRC  := $(ESP_DIR)/tests/test_esp8266.cpp $(addprefix $(ESP_DIR)/src/,wifi_mgr.cpp ota_mgr.cpp leo_uart.cpp mqtt_mgr.cpp espnow_link.cpp status_led.cpp tds_mgr.cpp)

PUMP_SRCS     := $(addprefix $(PUMP_DIR)/src/,main.cpp wifi_mgr.cpp ota_mgr.cpp nv_store.cpp input_mgr.cpp ina3221_mgr.cpp buzzer.cpp led_strip.cpp espnow_rx.cpp pump_ctrl.cpp mqtt_mgr.cpp status_led.cpp)
PUMP_HDRS     := $(addprefix $(PUMP_DIR)/include/,config.h wifi_mgr.h ota_mgr.h nv_store.h input_mgr.h ina3221_mgr.h buzzer.h led_strip.h espnow_rx.h pump_ctrl.h mqtt_mgr.h status_led.h)
PUMP_TEST_SRC := $(PUMP_DIR)/tests/test_pump_controller.cpp $(addprefix $(PUMP_DIR)/src/,wifi_mgr.cpp ota_mgr.cpp nv_store.cpp input_mgr.cpp ina3221_mgr.cpp buzzer.cpp led_strip.cpp espnow_rx.cpp pump_ctrl.cpp mqtt_mgr.cpp status_led.cpp)

CC            := avr-gcc
HOST_CC       := gcc
HOST_CXX      := g++
CCACHE        := $(shell command -v ccache 2>/dev/null)
NPROC         ?= $(shell nproc 2>/dev/null || getconf _NPROCESSORS_ONLN 2>/dev/null || echo 4)
OBJCOPY       := avr-objcopy
SIZE          := avr-size
NM            := avr-nm
AVRDUDE       := avrdude
PIO           := pio
PIO_RUN       := $(PIO) run -j $(NPROC)
LIZARD        := lizard

CLEAN_GOALS   := clean distclean uninstall
MIXED_CLEAN   := $(and $(filter $(CLEAN_GOALS),$(MAKECMDGOALS)),$(filter-out $(CLEAN_GOALS),$(MAKECMDGOALS)))
ifeq ($(filter -j%,$(MAKEFLAGS)),)
ifeq ($(MIXED_CLEAN),)
MAKEFLAGS     += -j$(NPROC) -Otarget
endif
endif

cc_wrap = $(if $(CCACHE),$(if $(filter %/ccache,$(realpath $(shell command -v $(1) 2>/dev/null))),$(1),$(CCACHE) $(1)),$(1))
AVR_CC        := $(call cc_wrap,$(CC))
NATIVE_CC     := $(call cc_wrap,$(HOST_CC))
NATIVE_CXX    := $(call cc_wrap,$(HOST_CXX))

LEO_ROM_WATER  := $(shell python3 -c 'import os, re, sys; sys.path.insert(0,"scripts"); import load_env; m=load_env.load_dotenv_map(".env"); v=m.get("DS18B20_ROM_WATER",""); pat=re.compile(r"^0x[0-9A-Fa-f]{2}(,0x[0-9A-Fa-f]{2}){7}$$"); (sys.stderr.write("Invalid DS18B20_ROM_WATER\n") or sys.exit(1)) if v and not pat.match(v) else print("-DDS18B20_ROM_WATER=\"{"+v+"}\"") if v else None')
CFLAGS_LEO     := -mmcu=$(MCU) -DF_CPU=$(F_CPU) -std=c99 -Wall -Wextra -Werror -I$(LEO_DIR) \
                  -mcall-prologues -ffunction-sections -fdata-sections -funsigned-char \
                  -funsigned-bitfields -fpack-struct -fshort-enums $(LEO_ROM_WATER)
CFLAGS_LEO_REL := -Os -flto=auto -fno-fat-lto-objects
CFLAGS_LEO_DBG := -Og -g3
LDFLAGS_LEO    := -mmcu=$(MCU) -Wl,--gc-sections,--relax

CFLAGS_HOST_C   := -std=c99 -O2 -Wall -Wextra -Werror -fsanitize=address,undefined -I$(LEO_DIR) $(LEO_ROM_WATER)
CFLAGS_HOST_CXX := -std=c++17 -O2 -Wall -Wextra -Werror -fsanitize=address,undefined -DUNIT_TEST_HOST
DEPFLAGS        = -MMD -MP -MF $(@:.o=.d)

LEO_OBJ_DIR       := $(LEO_BUILD)/obj
LEO_DBG_OBJ_DIR   := $(LEO_BUILD)/obj_dbg
LEO_TEST_OBJ_DIR  := $(LEO_BUILD)/obj_test
ESP_TEST_OBJ_DIR  := $(ESP_BUILD)/obj_test
PUMP_TEST_OBJ_DIR := $(PUMP_BUILD)/obj_test

LEO_OBJS       := $(patsubst $(LEO_DIR)/%.c,$(LEO_OBJ_DIR)/%.o,$(LEO_SRCS))
LEO_DBG_OBJS   := $(patsubst $(LEO_DIR)/%.c,$(LEO_DBG_OBJ_DIR)/%.o,$(LEO_SRCS))
LEO_TEST_OBJS  := $(patsubst $(LEO_DIR)/%.c,$(LEO_TEST_OBJ_DIR)/%.o,$(LEO_TEST_SRC))
ESP_TEST_OBJS  := $(patsubst $(ESP_DIR)/%.cpp,$(ESP_TEST_OBJ_DIR)/%.o,$(ESP_TEST_SRC))
PUMP_TEST_OBJS := $(patsubst $(PUMP_DIR)/%.cpp,$(PUMP_TEST_OBJ_DIR)/%.o,$(PUMP_TEST_SRC))

LEO_REL_FLAGS   := $(LEO_OBJ_DIR)/.flags
LEO_DBG_FLAGS   := $(LEO_DBG_OBJ_DIR)/.flags
LEO_TEST_FLAGS  := $(LEO_TEST_OBJ_DIR)/.flags
ESP_TEST_FLAGS  := $(ESP_TEST_OBJ_DIR)/.flags
PUMP_TEST_FLAGS := $(PUMP_TEST_OBJ_DIR)/.flags

LEO_REL_SIG   := $(AVR_CC) $(CFLAGS_LEO) $(CFLAGS_LEO_REL) $(LDFLAGS_LEO)
LEO_DBG_SIG   := $(AVR_CC) $(CFLAGS_LEO) $(CFLAGS_LEO_DBG) $(LDFLAGS_LEO)
LEO_TEST_SIG  := $(NATIVE_CC) $(CFLAGS_HOST_C) -lm
ESP_TEST_SIG  := $(NATIVE_CXX) $(CFLAGS_HOST_CXX) -I$(ESP_DIR)/include
PUMP_TEST_SIG := $(NATIVE_CXX) $(CFLAGS_HOST_CXX) -I$(PUMP_DIR)/include

define sync_flags
$(eval _cur := $(strip $(2)))\
$(eval _old := $(strip $(if $(wildcard $(1)),$(file <$(1)),)))\
$(if $(and $(wildcard $(1)),$(if $(subst $(_cur),,$(_old))$(subst $(_old),,$(_cur)),,1)),,\
  $(shell mkdir -p $(dir $(1)))$(file >$(1),$(_cur)))
endef

NON_BUILD_GOALS := clean distclean help kill download uninstall monesp monleo
ifneq ($(and $(MAKECMDGOALS),$(if $(filter-out $(NON_BUILD_GOALS),$(MAKECMDGOALS)),,only_non_build)),only_non_build)
$(call sync_flags,$(LEO_REL_FLAGS),$(LEO_REL_SIG))
$(call sync_flags,$(LEO_DBG_FLAGS),$(LEO_DBG_SIG))
$(call sync_flags,$(LEO_TEST_FLAGS),$(LEO_TEST_SIG))
$(call sync_flags,$(ESP_TEST_FLAGS),$(ESP_TEST_SIG))
$(call sync_flags,$(PUMP_TEST_FLAGS),$(PUMP_TEST_SIG))
endif

.PHONY: all release build-leonardo build-ds18b20-scanner build-esp8266 build-esp07 build-nodemcuv2 \
        build-pump build-pump-nodemcuv2 debug \
        run upload-leonardo upload-ds18b20-scanner upload-esp8266-usb upload-esp8266-ota \
        upload-esp07-usb upload-esp07-ota upload-nodemcuv2-usb upload-nodemcuv2-ota \
        upload-pump-usb upload-pump-ota \
        monesp monleo test audit download install uninstall kill clean distclean help

all: release

release: build-leonardo build-esp8266 build-pump

build-leonardo: $(LEO_BUILD)/$(LEO_TARGET).hex
	$(SIZE) --format=avr --mcu=$(MCU) $(LEO_BUILD)/$(LEO_TARGET).elf

$(LEO_BUILD)/$(LEO_TARGET).hex: $(LEO_BUILD)/$(LEO_TARGET).elf
	$(OBJCOPY) -O ihex -R .eeprom $< $@

$(LEO_BUILD)/$(LEO_TARGET).elf: $(LEO_OBJS) $(LEO_REL_FLAGS) | $(LEO_BUILD)
	$(AVR_CC) $(CFLAGS_LEO) $(CFLAGS_LEO_REL) $(LDFLAGS_LEO) $(LEO_OBJS) -o $@

debug: $(LEO_BUILD)/$(LEO_TARGET)_dbg.elf
	$(SIZE) --format=avr --mcu=$(MCU) $<

$(LEO_BUILD)/$(LEO_TARGET)_dbg.elf: $(LEO_DBG_OBJS) $(LEO_DBG_FLAGS) | $(LEO_BUILD)
	$(AVR_CC) $(CFLAGS_LEO) $(CFLAGS_LEO_DBG) $(LDFLAGS_LEO) $(LEO_DBG_OBJS) -o $@

$(LEO_OBJ_DIR)/%.o: $(LEO_DIR)/%.c $(LEO_REL_FLAGS)
	@mkdir -p $(dir $@)
	$(AVR_CC) $(CFLAGS_LEO) $(CFLAGS_LEO_REL) $(DEPFLAGS) -c $< -o $@

$(LEO_DBG_OBJ_DIR)/%.o: $(LEO_DIR)/%.c $(LEO_DBG_FLAGS)
	@mkdir -p $(dir $@)
	$(AVR_CC) $(CFLAGS_LEO) $(CFLAGS_LEO_DBG) $(DEPFLAGS) -c $< -o $@

ESP07_MAX_BYTES := 480000

define check_esp07_size
	@sz=$$(wc -c < "$(1)"); if [ "$$sz" -gt $(ESP07_MAX_BYTES) ]; then \
		printf "ERROR: %s (%s B) exceeds ESP-07 OTA limit (%s B)\n" "$(1)" "$$sz" "$(ESP07_MAX_BYTES)" >&2; exit 1; \
	fi; printf "ESP-07 binary size: %s / %s bytes OK\n" "$$sz" "$(ESP07_MAX_BYTES)"
endef

build-esp8266: | $(ESP_BUILD)
	$(PIO_RUN) -d $(ESP_DIR) -e $(ESP_ENV)
	$(if $(filter esp07,$(ESP_ENV)),$(call check_esp07_size,$(ESP_DIR)/.pio/build/$(ESP_ENV)/firmware.bin))
	cmp -s $(ESP_DIR)/.pio/build/$(ESP_ENV)/firmware.bin $(ESP_BUILD)/firmware.bin || \
		cp $(ESP_DIR)/.pio/build/$(ESP_ENV)/firmware.bin $(ESP_BUILD)/firmware.bin

build-esp07: | $(ESP_BUILD)
	$(PIO_RUN) -d $(ESP_DIR) -e esp07
	$(call check_esp07_size,$(ESP_DIR)/.pio/build/esp07/firmware.bin)
	cmp -s $(ESP_DIR)/.pio/build/esp07/firmware.bin $(ESP_BUILD)/firmware_esp07.bin || \
		cp $(ESP_DIR)/.pio/build/esp07/firmware.bin $(ESP_BUILD)/firmware_esp07.bin

build-nodemcuv2: | $(ESP_BUILD)
	$(PIO_RUN) -d $(ESP_DIR) -e nodemcuv2
	cmp -s $(ESP_DIR)/.pio/build/nodemcuv2/firmware.bin $(ESP_BUILD)/firmware_nodemcuv2.bin || \
		cp $(ESP_DIR)/.pio/build/nodemcuv2/firmware.bin $(ESP_BUILD)/firmware_nodemcuv2.bin

build-pump: | $(PUMP_BUILD)
	$(PIO_RUN) -d $(PUMP_DIR) -e $(PUMP_ENV)
	cmp -s $(PUMP_DIR)/.pio/build/$(PUMP_ENV)/firmware.bin $(PUMP_BUILD)/firmware.bin || \
		cp $(PUMP_DIR)/.pio/build/$(PUMP_ENV)/firmware.bin $(PUMP_BUILD)/firmware.bin

build-pump-nodemcuv2: | $(PUMP_BUILD)
	$(PIO_RUN) -d $(PUMP_DIR) -e nodemcuv2
	cmp -s $(PUMP_DIR)/.pio/build/nodemcuv2/firmware.bin $(PUMP_BUILD)/firmware_nodemcuv2.bin || \
		cp $(PUMP_DIR)/.pio/build/nodemcuv2/firmware.bin $(PUMP_BUILD)/firmware_nodemcuv2.bin

ifeq ($(origin PORT),command line)
LEO_UPLOAD_WAIT := p="$(PORT)"; printf "Waiting for %s...\n" "$$p"; until [ -e "$$p" ]; do sleep 0.1; done
else
LEO_UPLOAD_WAIT := printf "Waiting for /dev/ttyACM*...\n"; p=""; until p=$$(ls /dev/ttyACM* 2>/dev/null | head -n1) && [ -n "$$p" ]; do sleep 0.1; done
endif

define leo_flash_hex
	@$(LEO_UPLOAD_WAIT); sleep 0.2; \
	printf "Flashing %s on %s...\n" "$(1)" "$$p"; \
	$(AVRDUDE) -v -p$(MCU) -cavr109 -P"$$p" -b$(BAUD) -D -Uflash:w:$(1):i
endef

SCAN_DIR      := extras/leonardo_ds18b20_scanner
SCAN_BUILD    := $(BUILD)/ds18b20_scanner
AVR_CORE_ROOT ?= $(HOME)/.platformio/packages/framework-arduino-avr
AVR_CORE_DIR  := $(AVR_CORE_ROOT)/cores/arduino
AVR_VAR_DIR   := $(AVR_CORE_ROOT)/variants/leonardo
CXX           := avr-g++
AVR_CXX       := $(call cc_wrap,$(CXX))
SCAN_USB_DEFS := -mmcu=$(MCU) -DF_CPU=$(F_CPU) -DARDUINO=10808 -DARDUINO_AVR_LEONARDO -DARDUINO_ARCH_AVR \
                 -DUSB_VID=0x2341 -DUSB_PID=0x8036 -DUSB_MANUFACTURER="\"Arduino LLC\"" -DUSB_PRODUCT="\"Arduino Leonardo\"" \
                 -Os -flto=auto -fno-fat-lto-objects -ffunction-sections -fdata-sections \
                 -I$(SCAN_DIR) -I$(AVR_CORE_DIR) -I$(AVR_VAR_DIR)
SCAN_CORE_C   := wiring.c wiring_digital.c hooks.c
SCAN_CORE_CPP := USBCore.cpp CDC.cpp PluggableUSB.cpp Print.cpp Stream.cpp WString.cpp abi.cpp new.cpp main.cpp
SCAN_OBJS     := $(SCAN_BUILD)/ds_scan.o $(SCAN_BUILD)/usb_cdc.o \
                 $(addprefix $(SCAN_BUILD)/,$(SCAN_CORE_C:.c=.c.o) $(SCAN_CORE_CPP:.cpp=.cpp.o))

build-ds18b20-scanner: $(SCAN_BUILD)/scanner.hex

$(SCAN_BUILD):
	mkdir -p $@

$(SCAN_BUILD)/ds_scan.o: $(SCAN_DIR)/ds_scan.c $(SCAN_DIR)/ds_scan.h | $(SCAN_BUILD)
	$(AVR_CC) $(SCAN_USB_DEFS) -std=c99 -Wall -Wextra -Werror -c $< -o $@

$(SCAN_BUILD)/usb_cdc.o: $(SCAN_DIR)/usb_cdc.cpp $(SCAN_DIR)/ds_scan.h | $(SCAN_BUILD)
	$(AVR_CXX) $(SCAN_USB_DEFS) -std=gnu++11 -fno-exceptions -fno-threadsafe-statics -Wall -Wextra -Werror -c $< -o $@

$(SCAN_BUILD)/%.c.o: $(AVR_CORE_DIR)/%.c | $(SCAN_BUILD)
	$(AVR_CC) $(SCAN_USB_DEFS) -std=gnu11 -c $< -o $@

$(SCAN_BUILD)/%.cpp.o: $(AVR_CORE_DIR)/%.cpp | $(SCAN_BUILD)
	$(AVR_CXX) $(SCAN_USB_DEFS) -std=gnu++11 -fno-exceptions -fno-threadsafe-statics -c $< -o $@

$(SCAN_BUILD)/scanner.elf: $(SCAN_OBJS)
	$(AVR_CC) $(LDFLAGS_LEO) $^ -lm -o $@
	$(SIZE) --format=avr --mcu=$(MCU) $@

$(SCAN_BUILD)/scanner.hex: $(SCAN_BUILD)/scanner.elf
	$(OBJCOPY) -O ihex -R .eeprom $< $@

upload-leonardo: build-leonardo
	$(call leo_flash_hex,$(LEO_BUILD)/$(LEO_TARGET).hex)

upload-ds18b20-scanner: build-ds18b20-scanner
	$(call leo_flash_hex,$(SCAN_BUILD)/scanner.hex)

monleo:
	@python3 scripts/monleo.py $(PORT)

run: upload-leonardo

upload-esp8266-usb:
	$(PIO_RUN) -d $(ESP_DIR) -e $(ESP_ENV) -t upload --upload-port $(ESP_PORT)

upload-esp8266-ota:
	$(if $(OTA_HOST),OTA_HOST="$(OTA_HOST)") $(if $(OTA_PASS),OTA_PASS="$(OTA_PASS)") $(PIO_RUN) -d $(ESP_DIR) -e $(ESP_OTA_ENV) -t upload

upload-esp07-usb:
	$(PIO_RUN) -d $(ESP_DIR) -e esp07 -t upload --upload-port $(ESP_PORT)

upload-esp07-ota:
	$(if $(OTA_HOST),OTA_HOST="$(OTA_HOST)") $(if $(OTA_PASS),OTA_PASS="$(OTA_PASS)") $(PIO_RUN) -d $(ESP_DIR) -e esp07_ota -t upload

upload-nodemcuv2-usb:
	$(PIO_RUN) -d $(ESP_DIR) -e nodemcuv2 -t upload --upload-port $(ESP_PORT)

upload-nodemcuv2-ota:
	$(if $(OTA_HOST),OTA_HOST="$(OTA_HOST)") $(if $(OTA_PASS),OTA_PASS="$(OTA_PASS)") $(PIO_RUN) -d $(ESP_DIR) -e nodemcuv2_ota -t upload

upload-pump-usb:
	$(PIO_RUN) -d $(PUMP_DIR) -e $(PUMP_ENV) -t upload --upload-port $(PUMP_PORT)

upload-pump-ota:
	$(if $(OTA_HOST),OTA_HOST="$(OTA_HOST)") $(if $(OTA_PASS),OTA_PASS="$(OTA_PASS)") $(PIO_RUN) -d $(PUMP_DIR) -e $(PUMP_OTA_ENV) -t upload

monesp:
	python3 scripts/monesp.py $(if $(MQTT_TOPIC),-t "$(MQTT_TOPIC)") $(if $(MQTT_BROKER),-b "$(MQTT_BROKER)")

test: $(LEO_BUILD)/test_firmware $(ESP_BUILD)/test_esp8266 $(PUMP_BUILD)/test_pump_controller
	$(LEO_BUILD)/test_firmware
	$(ESP_BUILD)/test_esp8266
	$(PUMP_BUILD)/test_pump_controller
	python3 scripts/test_load_env.py

$(LEO_BUILD)/test_firmware: $(LEO_TEST_OBJS) $(LEO_TEST_FLAGS) | $(LEO_BUILD)
	$(NATIVE_CC) $(CFLAGS_HOST_C) $(LEO_TEST_OBJS) -lm -o $@

$(LEO_TEST_OBJ_DIR)/%.o: $(LEO_DIR)/%.c $(LEO_TEST_FLAGS)
	@mkdir -p $(dir $@)
	$(NATIVE_CC) $(CFLAGS_HOST_C) $(DEPFLAGS) -c $< -o $@

$(ESP_BUILD)/test_esp8266: $(ESP_TEST_OBJS) $(ESP_TEST_FLAGS) | $(ESP_BUILD)
	$(NATIVE_CXX) $(CFLAGS_HOST_CXX) $(ESP_TEST_OBJS) -o $@

$(ESP_TEST_OBJ_DIR)/%.o: $(ESP_DIR)/%.cpp $(ESP_TEST_FLAGS) $(wildcard $(ESP_DIR)/include/secrets.h)
	@mkdir -p $(dir $@)
	$(NATIVE_CXX) $(CFLAGS_HOST_CXX) -I$(ESP_DIR)/include $(DEPFLAGS) -c $< -o $@

$(PUMP_BUILD)/test_pump_controller: $(PUMP_TEST_OBJS) $(PUMP_TEST_FLAGS) | $(PUMP_BUILD)
	$(NATIVE_CXX) $(CFLAGS_HOST_CXX) $(PUMP_TEST_OBJS) -o $@

$(PUMP_TEST_OBJ_DIR)/%.o: $(PUMP_DIR)/%.cpp $(PUMP_TEST_FLAGS) $(wildcard $(PUMP_DIR)/include/secrets.h)
	@mkdir -p $(dir $@)
	$(NATIVE_CXX) $(CFLAGS_HOST_CXX) -I$(PUMP_DIR)/include $(DEPFLAGS) -c $< -o $@

$(LEO_REL_FLAGS):
	@mkdir -p $(@D) && printf '%s\n' '$(strip $(LEO_REL_SIG))' > $@

$(LEO_DBG_FLAGS):
	@mkdir -p $(@D) && printf '%s\n' '$(strip $(LEO_DBG_SIG))' > $@

$(LEO_TEST_FLAGS):
	@mkdir -p $(@D) && printf '%s\n' '$(strip $(LEO_TEST_SIG))' > $@

$(ESP_TEST_FLAGS):
	@mkdir -p $(@D) && printf '%s\n' '$(strip $(ESP_TEST_SIG))' > $@

$(PUMP_TEST_FLAGS):
	@mkdir -p $(@D) && printf '%s\n' '$(strip $(PUMP_TEST_SIG))' > $@

-include $(LEO_OBJS:.o=.d) $(LEO_DBG_OBJS:.o=.d) $(LEO_TEST_OBJS:.o=.d) $(ESP_TEST_OBJS:.o=.d) $(PUMP_TEST_OBJS:.o=.d)

audit: build-leonardo build-ds18b20-scanner
	$(LIZARD) -t $(NPROC) -C 10 $(LEO_SRCS) $(LEO_HDRS) $(ESP_SRCS) $(ESP_HDRS) $(PUMP_SRCS) $(PUMP_HDRS) $(SCAN_DIR)/ds_scan.c $(SCAN_DIR)/ds_scan.h $(SCAN_DIR)/usb_cdc.cpp
	$(NM) -S --size-sort -r $(LEO_BUILD)/$(LEO_TARGET).elf | head -n 20

download:
	@command -v $(CC) >/dev/null && command -v $(OBJCOPY) >/dev/null && command -v $(AVRDUDE) >/dev/null && \
	 command -v $(PIO) >/dev/null && command -v g++ >/dev/null && command -v $(LIZARD) >/dev/null

.NOTPARALLEL: install
install: upload-leonardo upload-esp8266-usb

uninstall: clean

kill:
	-pkill -f "(avrdude|platformio)" || true

clean:
	rm -rf $(BUILD) $(ESP_DIR)/.pio/build $(ESP_DIR)/.pio/build_cache $(PUMP_DIR)/.pio/build $(PUMP_DIR)/.pio/build_cache

distclean:
	rm -rf $(BUILD) $(ESP_DIR)/.pio $(PUMP_DIR)/.pio

$(LEO_BUILD) $(ESP_BUILD) $(PUMP_BUILD):
	mkdir -p $@

help:
	@printf "Targets:\n"
	@printf "  make release             Build Leonardo, ESP-07 monitor & ESP-12F pump controller\n"
	@printf "  make build-leonardo      Build Arduino Leonardo firmware (build/leonardo/sht40_node.hex)\n"
	@printf "  make build-esp8266       Build ESP-07 monitor firmware (build/esp8266/firmware.bin)\n"
	@printf "  make build-pump          Build ESP-12F pump controller (build/node_pump_controller/firmware.bin)\n"
	@printf "  make upload-leonardo     Flash Leonardo via USB (PORT=$(PORT))\n"
	@printf "  make upload-esp8266-usb  Flash ESP-07 via USB-UART (ESP_PORT=$(ESP_PORT))\n"
	@printf "  make upload-esp8266-ota  Flash ESP-07 via OTA (uses .env)\n"
	@printf "  make upload-pump-usb     Flash ESP-12F pump controller via USB (PUMP_PORT=$(PUMP_PORT))\n"
	@printf "  make upload-pump-ota     Flash ESP-12F pump controller via OTA (uses .env)\n"
	@printf "  make build-ds18b20-scanner  Build avr-gcc Leonardo DS18B20 USB hot-swap ROM scanner\n"
	@printf "  make upload-ds18b20-scanner Flash DS18B20 USB ROM scanner to Leonardo (PORT=$(PORT))\n"
	@printf "  make monleo              Monitor Leonardo USB CDC serial output (PORT=$(PORT))\n"
	@printf "  make monesp              Monitor all water_monitor/# MQTT JSONL topics\n"
	@printf "  make test                Run host ASan/UBSan + adversarial fuzz tests for all 3 targets\n"
	@printf "  make audit               Run lizard (CC <= 10) across all codebases & check AVR symbols\n"
	@printf "  make clean               Remove build/ and .pio build/cache artifacts (keep libdeps)\n"
	@printf "  make distclean           Remove build/ and entire .pio/ directories (including libdeps)\n"
