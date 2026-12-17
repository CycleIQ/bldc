# Host unit tests for the cycleIQ app.
#
#   make -C applications/cycleIQ/tests run     core/ purity check, then the tests
#   make -C applications/cycleIQ/tests check   core/ purity check, generator
#                                               tests and params --check
#   make -C applications/cycleIQ/tests clean run CC=clang
#   make -C applications/cycleIQ/tests clean run \
#     EXTRA_CFLAGS=-fsanitize=address,undefined

ROOT := ../../..
APP := ..

# Every pure module in core/ is built; hal/ (glue to VESC, ChibiOS and the
# STM32) never is. check_core.py keeps core/ pure (see README.md).
APP_SRCS := $(sort $(wildcard $(APP)/core/*.c))
TEST_SRCS := $(sort $(wildcard test_*.c)) scenario.c

# The boards' pin capability tables (test_pin_roles.c), pure data on core/pin_roles.h.
BOARD_DIRS := $(sort $(dir $(wildcard $(ROOT)/hwconf/cycleIQ/*/cycleiq_pins_*.c)))
BOARD_SRCS := $(sort $(wildcard $(ROOT)/hwconf/cycleIQ/*/cycleiq_pins_*.c))

# A test-only parameter table with every type, generated into build/gen/ as
# tparams.{h,c} (test_params.c). Never committed or built into the firmware.
GEN := $(APP)/params/gen_params.py
GEN_DIR := build/gen

SRCS := $(APP_SRCS) $(TEST_SRCS) $(BOARD_SRCS) $(GEN_DIR)/tparams.c
HDRS := $(wildcard *.h $(APP)/core/*.h $(ROOT)/hwconf/cycleIQ/*/cycleiq_pins_*.h) $(GEN_DIR)/tparams.h

# Same language mode and warnings as the firmware build (make/fw.mk), as
# errors.
CFLAGS ?= -std=gnu99 -D_GNU_SOURCE -O1 -g
CFLAGS += -Wall -Wextra -Wundef -Wstrict-prototypes -Wshadow -Werror
# The firmware treats unsuffixed float constants as float and warns on double
# promotion. gcc can match that; clang has no -fsingle-precision-constant, so
# it builds with double constants instead.
ifeq ($(findstring clang,$(shell $(CC) --version 2>/dev/null)),)
CFLAGS += -fsingle-precision-constant -Wdouble-promotion
endif
CFLAGS += $(EXTRA_CFLAGS)

CPPFLAGS := -I$(APP) -I$(GEN_DIR) -I$(ROOT)/external/cycleiq-protocol/include $(addprefix -I,$(BOARD_DIRS))
LDLIBS := -lm

BIN := build/cycleiq_tests

PYTHON ?= python3

.PHONY: all run check clean

all: $(BIN)

run: check $(BIN)
	./$(BIN)

check:
	$(PYTHON) check_core.py --self-test
	$(PYTHON) check_core.py $(APP)/core
	$(PYTHON) -B -m unittest discover -s $(APP)/params -p 'test_*.py'
	$(PYTHON) $(GEN) --check

# One run writes both files (no grouped targets: macOS has GNU make 3.81).
$(GEN_DIR)/tparams.c: params_types.toml $(GEN)
	$(PYTHON) $(GEN) --table params_types.toml --out-dir $(GEN_DIR) --prefix tparams
	@touch $@

$(GEN_DIR)/tparams.h: $(GEN_DIR)/tparams.c

clean:
	rm -rf build

$(BIN): $(SRCS) $(HDRS) Makefile
	@mkdir -p $(@D)
	$(CC) $(CPPFLAGS) $(CFLAGS) $(SRCS) $(LDLIBS) -o $@
