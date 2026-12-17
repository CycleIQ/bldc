# Parameters

`params.toml` is the one table of every cycleIQ parameter
([architecture](../docs/architecture.md#one-parameter-table)).
`gen_params.py` turns it into C, and the generated files are committed:

- `core/params.h`: `params_t` (one field per parameter), the `PARAMS_ID_*`
  ids, one enum per enum parameter, and the metadata type
- `core/params.c`: `params_defaults()`, `params_validate()` and the `const`
  metadata table `params_meta[]`

Don't edit those two files by hand. Change the table, then regenerate from the
repo root:

```sh
python3 applications/cycleIQ/params/gen_params.py          # rewrite core/params.{h,c}
python3 applications/cycleIQ/params/gen_params.py --check  # exit 1 if they are stale
```

CI runs `--check`, so a PR that changes the table without regenerating (or
edits the generated files) fails. The generator needs Python 3.11 or newer
(`tomllib`) and nothing outside the standard library; CI runs it with the
`python3` of ubuntu-24.04 (3.12).

## Adding a parameter

1. Add a `[[param]]` entry to `params.toml`. Add it at the end: the table's
   order gives the ids.
2. Run `gen_params.py` and commit the table and both generated files.
3. Read it from `params_t` where it's used; don't hard-code the constant.
4. `make -C applications/cycleIQ/tests run` (it also runs `--check`).

A parameter whose range, default or apply time affects how the motor behaves
(current, speed, assist, walk, timeouts) is a `safety` change: it needs
Dawid's approval first.

## Keys

| Key | Required | Meaning |
| --- | --- | --- |
| `name` | yes | `lower_snake_case` field name, with the unit in it (`speed_kph`, `current_a`) |
| `type` | yes | `bool`, `u8`, `u16`, `i16`, `u32`, `f32` or `enum` |
| `values` | enums | list of `lower_snake_case` names; stored as the index, in a `uint8_t` |
| `unit` | yes | unit text for tools (`"A"`, `"mm"`), `""` if none |
| `min`, `max` | yes, except `bool` and `enum` | inclusive range. An enum names values (default: first and last); a bool uses `true`/`false` (default: both) |
| `default` | yes | in `min..max`. For an array, one value for every element or a list of `count` values |
| `count` | no | fixed array length (1 to 32), e.g. 5 for one value per gear |
| `access` | yes | `rider` (display), `tuner` (VESC Tool) or `locked` |
| `apply` | yes | `live` (next tick) or `boot` (next OFF/ON) |
| `description` | yes | one line, at most 90 characters |

An enum `max` below the last value declares a value for later and rejects it
now: `drive_type` lists `mid` but has `max = "hub"`, so v1 accepts only hub.

`f32` bounds must be finite; values are rounded to `float` as the compiler
would, and a NaN never passes validation. The generator stops with an error on
anything it can't turn into correct C: an unknown key, type, access or apply,
a bound that doesn't fit the type, `min` above `max`, a default out of range,
a duplicate name or a C keyword as a name.

## Tests

- `test_gen_params.py`: the generator's own checks and its `--check`
  (`python3 -m unittest discover -s applications/cycleIQ/params -p 'test_*.py'`).
- `tests/test_params.c`: the generated C. Besides the real table it uses
  `tests/params_types.toml`, a test-only table with every type, which the test
  Makefile generates as `tparams.{h,c}` in `tests/build/gen/`.

Both run in `make -C applications/cycleIQ/tests run`.
