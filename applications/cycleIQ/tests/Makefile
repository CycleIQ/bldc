# Host unit tests for the cycleIQ app.
#
#   make -C applications/cycleIQ/tests run
#   make -C applications/cycleIQ/tests clean run CC=clang
#   make -C applications/cycleIQ/tests clean run \
#     EXTRA_CFLAGS=-fsanitize=address,undefined

ROOT := ../../..
APP := ..

# App modules under test: pure C only (see README.md). For example
# APP_SRCS := $(APP)/assist.c
APP_SRCS :=
TEST_SRCS := $(wildcard test_*.c)
SRCS := $(APP_SRCS) $(TEST_SRCS)
HDRS := $(wildcard *.h $(APP)/*.h)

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

.PHONY: all run clean

all: $(BIN)

run: $(BIN)
	./$(BIN)

clean:
	rm -rf build

$(BIN): $(SRCS) $(HDRS) Makefile
	@mkdir -p $(@D)
	$(CC) $(CPPFLAGS) $(CFLAGS) $(SRCS) $(LDLIBS) -o $@
