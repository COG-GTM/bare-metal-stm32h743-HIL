######################################################
#                                                    #
#                     Makefile                       #
# Martin Doff-Sotta (martin.doff-sotta@eng.ox.ac.uk) #
#                                                    #
######################################################

TARGET = main

MCU_SPEC = cortex-m7

# Define the chip architecture.
LD_SCRIPT = STM32H743VITX_FLASH.ld

# Toolchain: use /opt/gcc-arm/bin if present, otherwise whatever is on PATH.
TOOLCHAIN ?= $(if $(wildcard /opt/gcc-arm/bin/arm-none-eabi-gcc),/opt/gcc-arm/bin,$(dir $(shell which arm-none-eabi-gcc)))
CC  = $(TOOLCHAIN)/arm-none-eabi-gcc
CPP = $(TOOLCHAIN)/arm-none-eabi-g++
AS  = $(TOOLCHAIN)/arm-none-eabi-as
LD  = $(TOOLCHAIN)/arm-none-eabi-ld
OC  = $(TOOLCHAIN)/arm-none-eabi-objcopy
OD  = $(TOOLCHAIN)/arm-none-eabi-objdump
OS  = $(TOOLCHAIN)/arm-none-eabi-size

# Assembly directives.
ASFLAGS += -mcpu=$(MCU_SPEC)
ASFLAGS += -mthumb

# C compilation directives
CFLAGS += -mcpu=$(MCU_SPEC)
CFLAGS += -mthumb
CFLAGS += -mhard-float
CFLAGS += -mfloat-abi=hard
CFLAGS += -mfpu=fpv5-d16
CFLAGS += -Wall
CFLAGS += -g
CFLAGS += -Os
CFLAGS += -fmessage-length=0 -fno-common
CFLAGS += -ffunction-sections -fdata-sections
CFLAGS += -std=c99

# C++ compilation directives
CPPFLAGS += -mcpu=$(MCU_SPEC)
CPPFLAGS += -mthumb
CPPFLAGS += -mhard-float
CPPFLAGS += -mfloat-abi=hard
CPPFLAGS += -mfpu=fpv5-d16
CPPFLAGS += -Wall
CPFLAGS += -g
CPPFLAGS += -Os
CPPFLAGS += -fmessage-length=0 -fno-common
CPPFLAGS += -ffunction-sections -fdata-sections
CPPFLAGS += -fno-exceptions

# Linker directives.
LSCRIPT = ./$(LD_SCRIPT)
LFLAGS += -mcpu=$(MCU_SPEC)
LFLAGS += -mthumb
LFLAGS += -mhard-float
LFLAGS += -mfloat-abi=hard
LFLAGS += -mfpu=fpv5-d16
LFLAGS += -Wall
LFLAGS += --specs=nosys.specs
LFLAGS += --static
LFLAGS += -Wl,-Map=$(TARGET).map
LFLAGS += -Wl,--gc-sections
LFLAGS += -lgcc
LFLAGS += -lc
LFLAGS += -T$(LSCRIPT)

# Source files.
AS_SRC    = ./startup/startup_stm32h743vitx.s
C_SRC   = ./src/main.c
C_SRC  += ./src/pid.c
C_SRC  += ./src/system_stm32h7xx.c

INCLUDE  += -I./include
INCLUDE  += -I./drivers

OBJS  = $(C_SRC:.c=.o)
OBJS += $(CPP_SRC:.cpp=.o)
OBJS += $(AS_SRC:.s=.o)

.PHONY: all
all: $(TARGET).bin

%.o: %.s
	$(AS) $(ASFLAGS) -c $< -o $@

%.o: %.c
	$(CC) -c $(CFLAGS) $(INCLUDE) $< -o $@

%.o: %.cpp
	$(CPP) -c $(CPPFLAGS) $(INCLUDE) $< -o $@

src/main.o src/pid.o: include/pid.h include/ctrl_config.h include/hil_protocol.h

$(TARGET).elf: $(OBJS)
	$(CPP) $^ $(LFLAGS) -o $@

$(TARGET).bin: $(TARGET).elf
	$(OC) -S -O binary $< $@
	$(OS) $<

# ---------------------------------------------------------------------------
# Host-side software HIL: the same src/pid.c compiled with the host gcc and
# closed against a Python aircraft plant over a pseudo-terminal.
# ---------------------------------------------------------------------------
HOST_CC ?= gcc
HOST_CFLAGS = -Wall -Wextra -std=c99 -O2 -I./include -I./host
HOST_BIN = host/pid_node
HOST_TESTS = host/pid_test host/hil_test

.PHONY: host
host: $(HOST_BIN) $(HOST_TESTS)

$(HOST_BIN): host/pid_node.c host/hil_io.c host/hil_io.h src/pid.c include/pid.h include/ctrl_config.h include/hil_protocol.h
	$(HOST_CC) $(HOST_CFLAGS) host/pid_node.c host/hil_io.c src/pid.c -o $@

host/pid_test: host/pid_test.c src/pid.c include/pid.h
	$(HOST_CC) $(HOST_CFLAGS) host/pid_test.c src/pid.c -o $@ -lm

host/hil_test: host/hil_test.c host/hil_io.c host/hil_io.h include/hil_protocol.h
	$(HOST_CC) $(HOST_CFLAGS) host/hil_test.c host/hil_io.c -o $@

.PHONY: test
test: $(HOST_TESTS)
	./host/pid_test
	./host/hil_test

.PHONY: hil
hil: $(HOST_BIN)
	python3 host/plant.py --controller ./$(HOST_BIN) --out host/results

# Closed-loop acceptance test (requirements in host/hil_check.py).
.PHONY: hil-check renode-check
hil-check: $(HOST_BIN)
	python3 host/hil_check.py --controller ./$(HOST_BIN)

renode-check: $(TARGET).elf
	python3 host/hil_check.py --elf $(TARGET).elf

# Baseline build (firmware ELF + host node) of another revision, for before/after.
# main before the anti-windup change
BASELINE ?= c55587e
BASELINE_DIR = build/baseline
.PHONY: baseline
baseline:
	git worktree prune
	if [ -d $(BASELINE_DIR) ]; then rev=$$(git rev-parse --verify $(BASELINE)^{commit}) || exit 1; git -C $(BASELINE_DIR) checkout --detach $$rev; \
	else git worktree add --detach $(BASELINE_DIR) $(BASELINE); fi
	$(MAKE) -C $(BASELINE_DIR) -B all host

# Live before/after telemetry dashboard (needs `make all host baseline`).
DASHBOARD_PORT ?= 8080
.PHONY: dashboard
dashboard: all host
	python3 host/dashboard/server.py --port $(DASHBOARD_PORT) --baseline $(BASELINE_DIR)

.PHONY: flash 
flash: all
	st-flash erase 
	st-flash write ./$(TARGET).bin 0x08000000 

.PHONY: clean
clean:
	rm -f $(OBJS)
	rm -f $(TARGET).elf
	rm -f $(TARGET).bin
	rm -f $(TARGET).map
	rm -f $(HOST_BIN) $(HOST_TESTS)