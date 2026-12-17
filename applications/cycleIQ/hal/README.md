# hal/

Thin glue between the pure `core/` modules and VESC, ChibiOS and the STM32:
building the `core_inputs_t` snapshot, applying `core_outputs_t`, the sampling
ISR, CAN mailboxes and storage. See
[`docs/architecture.md`](../docs/architecture.md#glue-hal) for the planned
modules. Glue makes no decisions beyond I/O.

`cycleIQ.mk` builds every `.c` here into the firmware; the host tests never
build `hal/`. Name files `hal_<what>.c`: the firmware build puts every object
in one flat directory, so a `.c` name must be unique in the whole firmware.
