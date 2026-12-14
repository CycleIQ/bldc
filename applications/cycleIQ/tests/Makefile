# Host unit tests for the cycleIQ app (CycleIQ/bldc#2).
#
# Builds the pure-logic cycleIQ modules for the host against small fakes of the
# VESC and ChibiOS APIs (fakes/), once per hardware variant:
#   standard    cycleiq_mini
#   high_power  cycleiq_75_100 (CYCLEIQ_HIGH_POWER)
#
#   make -C applications/cycleIQ/tests run
#   make -C applications/cycleIQ/tests clean run CC=clang
#   make -C applications/cycleIQ/tests clean run \
#     EXTRA_CFLAGS=-fsanitize=address,undefined

ROOT := ../../..
APP := ..

# Production modules under test. pas.c, sensors.c, comm.c and service.c need
# timers, ADCs, CAN or threads; see README.md.
APP_SRCS := $(APP)/control.c $(APP)/data.c $(APP)/walk.c
TEST_SRCS := test_main.c test_control.c test_data.c test_walk.c fakes/fakes.c
SRCS := $(APP_SRCS) $(TEST_SRCS)
HDRS := $(wildcard *.h fakes/*.h fakes/include/*.h $(APP)/*.h)

# Same language mode and warnings as the firmware build (make/fw.mk), as
# errors.
CFLAGS ?= -std=gnu99 -D_GNU_SOURCE -O1 -g
CFLAGS += -Wall -Wextra -Wundef -Wstrict-prototypes -Wshadow -Werror
# The firmware treats unsuffixed float constants (and M_PI) as float and warns
# on double promotion. gcc can match that; clang has no
# -fsingle-precision-constant, so it builds with double constants instead.
ifeq ($(findstring clang,$(shell $(CC) --version 2>/dev/null)),)
CFLAGS += -fsingle-precision-constant -Wdouble-promotion
endif
CFLAGS += $(EXTRA_CFLAGS)

# fakes/include comes first so VESC and ChibiOS headers resolve to the fakes.
# The upstream VESC util headers are system includes: they are not ours to fix.
CPPFLAGS := -Ifakes/include -Ifakes -I$(APP) \
	-I$(ROOT)/external/cycleiq-protocol/include -isystem $(ROOT)/util
LDLIBS := -lm

BINS := build/standard/cycleiq_tests build/high_power/cycleiq_tests

.PHONY: all run clean

all: $(BINS)

run: $(BINS)
	@set -e; for bin in $(BINS); do echo "== $$bin"; ./$$bin; done

clean:
	rm -rf build

build/standard/cycleiq_tests: $(SRCS) $(HDRS) Makefile
	@mkdir -p $(@D)
	$(CC) $(CPPFLAGS) $(CFLAGS) $(SRCS) $(LDLIBS) -o $@

build/high_power/cycleiq_tests: $(SRCS) $(HDRS) Makefile
	@mkdir -p $(@D)
	$(CC) $(CPPFLAGS) -DCYCLEIQ_HIGH_POWER $(CFLAGS) $(SRCS) $(LDLIBS) -o $@
