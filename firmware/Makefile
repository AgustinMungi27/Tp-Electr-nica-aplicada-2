PREFIX   ?= arm-none-eabi-
CC       := $(PREFIX)gcc
OBJCOPY  := $(PREFIX)objcopy
SIZE     := $(PREFIX)size
OPENOCD  ?= openocd

CFLAGS  = -mcpu=cortex-m3 -mthumb -g -Wall -Wextra -O1
CFLAGS += -Isrc -I. -ICMSIS
CFLAGS += -IFreeRTOS/include -IFreeRTOS/Source/include
CFLAGS += -IFreeRTOS/portable/GCC/ARM_CM3
CFLAGS += -DSTM32F103xB
CFLAGS += -ffunction-sections -fdata-sections
CFLAGS += -MMD -MP

LDFLAGS  = -T ld/STM32F103XB_FLASH.ld -nostartfiles
LDFLAGS += -Wl,--gc-sections -Wl,-Map=app.map

SRCS = CMSIS/startup_stm32f103xb.s \
       CMSIS/system_stm32f1xx.c \
       CMSIS/syscalls.c \
       src/main.c \
       src/usb_cdc.c \
       FreeRTOS/list.c \
       FreeRTOS/queue.c \
       FreeRTOS/tasks.c \
       FreeRTOS/timers.c \
       FreeRTOS/portable/MemMang/heap_4.c \
       FreeRTOS/portable/GCC/ARM_CM3/port.c

OBJS = $(SRCS:.c=.o)
OBJS := $(OBJS:.s=.o)
DEPS = $(OBJS:.o=.d)

# Compatibilidad con Blue Pill original y clones.
# CPUTAPID=0 hace que OpenOCD no rechace clones por un IDCODE diferente.
OPENOCD_INTERFACE ?= interface/stlink.cfg
OPENOCD_TRANSPORT ?= swd
OPENOCD_TARGET    ?= target/stm32f1x.cfg
CPUTAPID          ?= 0

.PHONY: all flash flash-cs32 flash-original erase clean size

all: app.elf app.bin app.hex size

%.o: %.c
	$(CC) $(CFLAGS) -c -o $@ $<

%.o: %.s
	$(CC) -c -mcpu=cortex-m3 -mthumb -o $@ $<

-include $(DEPS)

app.elf: $(OBJS)
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS)

app.bin: app.elf
	$(OBJCOPY) -O binary $< $@

app.hex: app.elf
	$(OBJCOPY) -O ihex $< $@

size: app.elf
	$(SIZE) $<

flash: app.elf
	$(OPENOCD) -f $(OPENOCD_INTERFACE) \
		-c "transport select $(OPENOCD_TRANSPORT)" \
		-c "set CPUTAPID $(CPUTAPID)" \
		-f $(OPENOCD_TARGET) \
		-c "reset_config none" \
		-c "program app.elf verify reset exit"

flash-cs32: app.elf
	$(MAKE) flash CPUTAPID=0x2ba01477

flash-original: app.elf
	$(MAKE) flash CPUTAPID=0x1ba01477

erase:
	$(OPENOCD) -f $(OPENOCD_INTERFACE) \
		-c "transport select $(OPENOCD_TRANSPORT)" \
		-c "set CPUTAPID $(CPUTAPID)" \
		-f $(OPENOCD_TARGET) \
		-c "reset_config none" \
		-c "init; reset halt; stm32f1x mass_erase 0; reset run; shutdown"

clean:
	rm -f $(OBJS) $(DEPS) app.elf app.bin app.hex app.map
