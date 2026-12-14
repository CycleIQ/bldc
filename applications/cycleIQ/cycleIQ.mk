# The cycleIQ app's sources, included from applications/applications.mk (the
# one line the fork adds to an upstream file). The entry point,
# applications/app_cycleiq.c, is built through APP_CUSTOM_TO_USE (set in
# hwconf/cycleIQ/<target>/hw_<target>.h); list the app's other .c files here.

APPSRC +=

APPINC += applications/cycleIQ

include external/cycleiq-protocol/cycleiq_protocol.mk
