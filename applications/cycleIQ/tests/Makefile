# Host unit tests for the cycleIQ app.
#
#   make -C applications/cycleIQ/tests run     core/ purity check, then the tests
#   make -C applications/cycleIQ/tests check   core/ purity check only
#   make -C applications/cycleIQ/tests clean run CC=clang
#   make -C applications/cycleIQ/tests clean run \
#     EXTRA_CFLAGS=-fsanitize=address,undefined

ROOT := ../../..
APP := ..

# Every pure module in core/ is built; hal/ (glue to VESC, ChibiOS and the
# STM32) never is. check_core.py keeps core/ pure (see README.md).
APP_SRCS := $(sort $(wildcard $(APP)/core/*.c))
TEST_SRCS := $(sort $(wildcard test_*.c)) scenario.c
SRCS := $(APP_SRCS) $(TEST_SRCS)
HDRS := $(wildcard *.h $(APP)/core/*.h)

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

CPPFLAGS := -I$(APP) -I$(ROOT)/external/cycleiq-protocol/include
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

clean:
	rm -rf build

$(BIN): $(SRCS) $(HDRS) Makefile
	@mkdir -p $(@D)
	$(CC) $(CPPFLAGS) $(CFLAGS) $(SRCS) $(LDLIBS) -o $@
