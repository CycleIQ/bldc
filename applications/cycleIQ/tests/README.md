# cycleIQ host tests

Unit tests that build cycleIQ app logic for the host (Linux or macOS) and run
it without a controller. There are none yet: the app is a starter, and its
modules come with the rewrite.

```sh
make -C applications/cycleIQ/tests run
```

Needs a C compiler (`cc`, gcc or clang) and `make`. The flags follow the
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

## What gets tested

Only pure modules: plain C that includes no ChibiOS, VESC or STM32 header and
gets its inputs (time, speed, sensor values) as arguments. Keep the code that
talks to the hardware and to VESC thin, and put the logic where these tests can
reach it, instead of faking ChibiOS and VESC for the host.

## Adding a test

1. Add the module's `.c` to `APP_SRCS` in the `Makefile`.
2. Write `test_<module>.c` with `static void` test functions using `CHECK` and
   `CHECK_NEAR` from `test.h`, and a `run_<module>_tests()` that calls each
   with `RUN_TEST`. The `Makefile` picks up every `test_*.c`.
3. Declare `run_<module>_tests()` in `test.h` and call it from `main()` in
   `test_main.c`.
