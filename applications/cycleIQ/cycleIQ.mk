# The cycleIQ app's sources, included from applications/applications.mk (the
# one line the fork adds to an upstream file). The entry point,
# applications/app_cycleiq.c, is built through APP_CUSTOM_TO_USE (set in
# hwconf/cycleIQ/<target>/hw_<target>.h).
#
# Every .c in core/ (pure logic) and hal/ (glue) is built. The firmware puts
# all objects in one flat directory, so each file name must be unique across
# the whole firmware (upstream included).

APPSRC += $(sort $(wildcard applications/cycleIQ/core/*.c) $(wildcard applications/cycleIQ/hal/*.c))

APPINC += applications/cycleIQ

# The board's pin capability table. PROJECT is the target (fw.mk); other boards
# have none and match nothing.
APPSRC += $(wildcard hwconf/cycleIQ/$(PROJECT)/cycleiq_pins_$(PROJECT).c)
APPINC += $(wildcard hwconf/cycleIQ/$(PROJECT))

include external/cycleiq-protocol/cycleiq_protocol.mk

# Drop LispBM on cycleIQ boards to leave room in flash for the app (make/fw.mk
# includes this file before checking USE_LISPBM; pass USE_LISPBM=1 to make to
# turn it back on).
ifneq ($(wildcard hwconf/cycleIQ/$(PROJECT)),)
USE_LISPBM := 0
endif
