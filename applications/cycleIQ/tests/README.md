# cycleIQ host tests

Unit and scenario tests that build the cycleIQ app's pure logic, `core/`, for
the host (Linux or macOS) and run it without a controller.

```sh
make -C applications/cycleIQ/tests run
```

`run` first runs the core purity check (below), then builds and runs one test
binary. Needs a C compiler (`cc`, gcc or clang), `make` and `python3`. The flags follow the
firmware build (`make/fw.mk`): `-std=gnu99`, the same warnings, all as errors.
With gcc, unsuffixed float constants are single precision as on the STM32. To
match CI:

```sh
make -C applications/cycleIQ/tests clean run CC=gcc
make -C applications/cycleIQ/tests clean run CC=clang
make -C applications/cycleIQ/tests clean run \
  EXTRA_CFLAGS="-fsanitize=address,undefined -fno-sanitize-recover=all"
```

Use `clean` when switching compiler or flags.

## Layout

```
applications/cycleIQ/
  core/        pure logic: every .c is built here and into the firmware
  hal/         glue to VESC, ChibiOS and the STM32: firmware only, never here
  tests/
    test_<module>.c   one per core/ module
    test_core_assist.c  scenarios for the assist pipeline, with a motor model
    test_core_power.c   scenarios for the power states: display silence, OFF, limp-home
    test_core_selftest.c scenarios for startup self-test, Hall sanity and TORQUE unload interlock
    params_types.toml test-only parameter table with every type (test_params.c)
    scenario.{h,c}    steps core_step() at 1 ms over a scripted timeline
    check_core.py     the core purity check
    test.h            CHECK, CHECK_NEAR, RUN_TEST
```

The `Makefile` builds every `core/*.c`, every `test_*.c`, `scenario.c`, the
boards' pin tables (`hwconf/cycleIQ/*/cycleiq_pins_*.c`, plain data on
`core/pin_roles.h`) and the generated `build/gen/tparams.c` into
`build/cycleiq_tests`. `check` (run
first by `run`) also runs the parameter generator's unit tests and
`gen_params.py --check` (see `../params/README.md`). Tests include core headers as `"core/<module>.h"`.

## The core purity check

Only pure modules are tested: plain C that includes no ChibiOS, VESC or STM32
header and gets its inputs (time, speeds, sensor values) as arguments. Keep the
code that talks to the hardware and to VESC thin, in `hal/`, and put the logic
where these tests can reach it, instead of faking ChibiOS and VESC for the
host.

`check_core.py` enforces that on every `.c` and `.h` in `core/`
(`make -C applications/cycleIQ/tests check` runs it alone):

- **Includes:** only the standard C headers in its `ALLOWED_SYSTEM_HEADERS`
  (`stdint.h`, `stdbool.h`, `math.h`, ...) and headers that sit in `core/`.
  Anything else (`ch.h`, `hal.h`, `mc_interface.h`, `stm32*`, `hal/`, the
  protocol library) fails.
- **No hidden state:** a file-level variable that isn't `const`, `static` or
  not, fails. State goes in a struct the caller owns and passes by pointer.
  `static const` tables are fine; `static const char *p` is not (the pointer
  can change).
- **No pins outside the input layer:** only the modules in its `INPUT_LAYER`
  may include `pin_roles.h`, `sampler.h`, `input_plan.h` or `input_map.h`,
  directly or through another header. The rest get named inputs
  (`inputs.h`).

It is a small parser, not a compiler, and errs on the strict side. It also
runs its own cases first (`--self-test`); add a case there when you change a
rule.

## Adding a module and its test

1. Put `<module>.{h,c}` in `core/`. Keep comments minimal (AGENTS.md); the
   test is what documents its behaviour, including missing, stale and
   invalid sensor or bus data where it enters. New code trusts its pointers and
   parameters, so those need no tests. Both makefiles pick it up. Object files
   share one flat directory in the firmware build, so the file name must be
   unique in the whole firmware (`signal.c` and `core.c` are; check before you
   add one).
2. Write `tests/test_<module>.c` with `static void` test functions using
   `CHECK` and `CHECK_NEAR` from `test.h`, and a `run_<module>_tests()` that
   calls each with `RUN_TEST`.
3. Declare `run_<module>_tests()` in `test.h` and call it from `main()` in
   `test_main.c`.
4. Wire the module into its caller in the same PR (usually `core_step()`, or the
   glue for the input layer): no code lands without a caller in the firmware.

## Scenario tests

`scenario.h` runs `core_step()` the way the control thread will, one tick per
millisecond. A test gives it two callbacks: `set_inputs` changes inputs at the
ticks it wants (inputs persist between ticks), and `check_outputs` asserts on
the outputs and state after each tick. `scenario_init()` takes the start time,
so a scenario can cross the `uint32_t` millisecond wrap. `test_core.c` has an
example.
