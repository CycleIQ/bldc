#!/usr/bin/env python3
"""Generates the cycleIQ parameter code from the parameter table.

    python3 applications/cycleIQ/params/gen_params.py           regenerate
    python3 applications/cycleIQ/params/gen_params.py --check   fail if stale

Reads params.toml (next to this script) and writes core/params.h and
core/params.c: params_t, params_defaults(), params_validate() and the const
metadata table params_meta[]. The output depends only on the table, so the
same table always gives the same bytes. `--check` writes nothing and exits 1,
with a diff, when the committed files differ from what the table gives; CI
runs it.

`--table`, `--out-dir` and `--prefix` generate from another table under
another name; the host tests use them to build a table with every type.

Standard library only (tomllib, Python 3.11 or newer). The table format is
in README.md. The generator rejects a table it can't turn into correct C: an
unknown type, access or apply, a bound outside the type, min above max, a
default outside min..max, a non-finite f32 bound, a duplicate name.
"""

import argparse
import decimal
import difflib
import math
import os
import re
import struct
import sys
import tomllib

TYPES = {
    # name: (C type, lowest value, highest value); None for f32 and enum
    "bool": ("bool", 0, 1),
    "u8": ("uint8_t", 0, 0xFF),
    "u16": ("uint16_t", 0, 0xFFFF),
    "i16": ("int16_t", -0x8000, 0x7FFF),
    "u32": ("uint32_t", 0, 0xFFFFFFFF),
    "f32": ("float", None, None),
    "enum": ("uint8_t", 0, 0xFF),
}
ACCESS = ("rider", "tuner", "locked")
APPLY = ("live", "boot")
# applications/cycleIQ/.clang-format
COLUMN_LIMIT = 120

KEYS_REQUIRED = {"name", "type", "unit", "default", "access", "apply", "description"}
KEYS_OPTIONAL = {"min", "max", "values", "count"}
NAME_RE = re.compile(r"^[a-z][a-z0-9_]*$")
C_KEYWORDS = set(
    "auto break case char const continue default do double else enum extern float for goto if inline int long"
    " register restrict return short signed sizeof static struct switch typedef union unsigned void volatile while"
    " bool true false".split()
)
MAX_COUNT = 32
# Keeps the generated comment lines within the 120-column style.
MAX_TEXT = 90


class TableError(Exception):
    pass


def f32(value):
    """Rounds a Python float to the nearest float32, as the C compiler does."""
    return struct.unpack("<f", struct.pack("<f", float(value)))[0]


def c_float(value):
    """A C float literal for a float32 value: the shortest decimal that rounds
    back to the same float32."""
    for digits in range(1, 10):
        text = f"{value:.{digits}g}"
        if f32(text) == value:
            break
    text = format(decimal.Decimal(text), "f")
    if "." not in text:
        text += ".0"
    return text + "f"


def c_int(value, ctype):
    return f"{value}u" if ctype == "uint32_t" else str(value)


class Param:
    def __init__(self, entry, index):
        where = f"param #{index + 1}"
        if not isinstance(entry, dict):
            raise TableError(f"{where}: not a table")
        keys = set(entry)
        missing = KEYS_REQUIRED - keys
        unknown = keys - KEYS_REQUIRED - KEYS_OPTIONAL
        if missing:
            raise TableError(f"{where}: missing {', '.join(sorted(missing))}")
        if unknown:
            raise TableError(f"{where}: unknown key {', '.join(sorted(unknown))}")

        self.name = entry["name"]
        if not isinstance(self.name, str) or not NAME_RE.match(self.name):
            raise TableError(f"{where}: name must be lower_snake_case")
        if self.name in C_KEYWORDS:
            raise TableError(f"{where}: name {self.name} is a C keyword")
        where = self.name
        self.where = where

        self.type = entry["type"]
        if self.type not in TYPES:
            raise TableError(f"{where}: type must be one of {', '.join(TYPES)}")
        self.ctype, self.type_lo, self.type_hi = TYPES[self.type]

        for key, allowed in (("access", ACCESS), ("apply", APPLY)):
            if entry[key] not in allowed:
                raise TableError(f"{where}: {key} must be one of {', '.join(allowed)}")
        self.access = entry["access"]
        self.apply = entry["apply"]

        for key in ("unit", "description"):
            if not isinstance(entry[key], str):
                raise TableError(f"{where}: {key} must be a string")
            if "*/" in entry[key] or "\n" in entry[key] or len(entry[key]) > MAX_TEXT:
                raise TableError(f"{where}: {key} must be one line of at most {MAX_TEXT} characters, without */")
        self.unit = entry["unit"]
        self.description = entry["description"]
        if '"' in self.unit or "\\" in self.unit:
            raise TableError(f"{where}: unit must not contain quotes or backslashes")

        self.count = entry.get("count")
        if self.count is not None:
            if type(self.count) is not int or not 1 <= self.count <= MAX_COUNT:
                raise TableError(f"{where}: count must be an integer from 1 to {MAX_COUNT}")

        self.values = entry.get("values")
        if self.type == "enum":
            self._parse_enum(entry)
        elif self.values is not None:
            raise TableError(f"{where}: values is only for type enum")
        elif self.type == "bool":
            self._parse_bool(entry)
        elif self.type == "f32":
            self._parse_f32(entry)
        else:
            self._parse_int(entry)

        defaults = entry["default"]
        if self.count is None:
            if isinstance(defaults, list):
                raise TableError(f"{where}: a list default needs count")
            self.defaults = [self._value(defaults, "default")]
        elif isinstance(defaults, list):
            if len(defaults) != self.count:
                raise TableError(f"{where}: default has {len(defaults)} values, count is {self.count}")
            self.defaults = [self._value(d, "default") for d in defaults]
        else:
            self.defaults = [self._value(defaults, "default")] * self.count
        for d in self.defaults:
            if not self.min <= d <= self.max:
                raise TableError(f"{where}: default {d} is outside {self.min}..{self.max}")

    def _parse_enum(self, entry):
        values = self.values
        if not isinstance(values, list) or not values:
            raise TableError(f"{self.where}: an enum needs a non-empty values list")
        for v in values:
            if not isinstance(v, str) or not NAME_RE.match(v):
                raise TableError(f"{self.where}: enum value {v!r} must be lower_snake_case")
        if len(set(values)) != len(values):
            raise TableError(f"{self.where}: duplicate enum value")
        if len(values) > self.type_hi + 1:
            raise TableError(f"{self.where}: too many enum values")
        self.min = self._value(entry.get("min", values[0]), "min")
        self.max = self._value(entry.get("max", values[-1]), "max")
        if self.min > self.max:
            raise TableError(f"{self.where}: min is above max")

    def _parse_bool(self, entry):
        self.min = self._value(entry.get("min", False), "min")
        self.max = self._value(entry.get("max", True), "max")
        if self.min > self.max:
            raise TableError(f"{self.where}: min is above max")

    def _parse_int(self, entry):
        for key in ("min", "max"):
            if key not in entry:
                raise TableError(f"{self.where}: {key} is required for {self.type}")
        self.min = self._value(entry["min"], "min")
        self.max = self._value(entry["max"], "max")
        if self.min > self.max:
            raise TableError(f"{self.where}: min is above max")

    def _parse_f32(self, entry):
        for key in ("min", "max"):
            if key not in entry:
                raise TableError(f"{self.where}: {key} is required for f32")
        self.min = self._value(entry["min"], "min")
        self.max = self._value(entry["max"], "max")
        if self.min > self.max:
            raise TableError(f"{self.where}: min is above max")

    def _value(self, raw, what):
        """Checks one min, max or default and returns it as a number."""
        where = f"{self.where}: {what}"
        if self.type == "enum":
            if raw not in self.values:
                raise TableError(f"{where} {raw!r} is not one of the values")
            return self.values.index(raw)
        if self.type == "bool":
            if type(raw) is not bool:
                raise TableError(f"{where} must be true or false")
            return int(raw)
        if self.type == "f32":
            if type(raw) not in (int, float):
                raise TableError(f"{where} must be a number")
            try:
                value = f32(raw)
            except OverflowError:
                value = math.inf
            if not math.isfinite(value):
                raise TableError(f"{where} must be finite as a float")
            return value
        if type(raw) is not int:
            raise TableError(f"{where} must be an integer")
        if not self.type_lo <= raw <= self.type_hi:
            raise TableError(f"{where} {raw} does not fit {self.type}")
        return raw

    def c_value(self, value, prefix):
        if self.type == "enum":
            return enum_const(prefix, self.name, self.values[value])
        if self.type == "bool":
            return "true" if value else "false"
        if self.type == "f32":
            return c_float(value)
        return c_int(value, self.ctype)

    def range_text(self):
        if self.type == "enum":
            return f"{self.values[self.min]}..{self.values[self.max]}"
        if self.type == "bool":
            return f"{bool(self.min)}..{bool(self.max)}".lower()
        return f"{self.min:g}..{self.max:g}" if self.type == "f32" else f"{self.min}..{self.max}"

    def default_text(self):
        def one(v):
            if self.type == "enum":
                return self.values[v]
            if self.type == "bool":
                return "true" if v else "false"
            return f"{v:g}" if self.type == "f32" else str(v)

        texts = [one(v) for v in self.defaults]
        if len(set(texts)) == 1:
            return texts[0]
        return "{ " + ", ".join(texts) + " }"


def enum_const(prefix, name, value):
    return f"{prefix}_{name}_{value}".upper()


def id_const(prefix, name):
    return f"{prefix}_ID_{name}".upper()


def load_table(path):
    with open(path, "rb") as f:
        try:
            data = tomllib.load(f)
        except tomllib.TOMLDecodeError as e:
            raise TableError(f"{path}: {e}") from e
    unknown = set(data) - {"param"}
    if unknown:
        raise TableError(f"{path}: unknown top-level key {', '.join(sorted(unknown))}")
    entries = data.get("param")
    if not isinstance(entries, list) or not entries:
        raise TableError(f"{path}: no [[param]] entries")
    params = [Param(e, i) for i, e in enumerate(entries)]
    names = [p.name for p in params]
    for name in names:
        if names.count(name) > 1:
            raise TableError(f"{path}: duplicate name {name}")
    return params


def header_comment(source, script):
    return [
        f"// Generated by {script} from {source}. Do not edit:",
        "// change the table and run the generator (params/README.md).",
    ]


def gen_header(params, prefix, source, script):
    up = prefix.upper()
    guard = f"CYCLEIQ_CORE_{up}_H"
    out = ["/*"]
    out += [
        f" * {prefix}: the cycleIQ parameters, one field per row of {source}.",
        " *",
        f" * {prefix}_t holds every parameter. A field's comment gives its unit, range,",
        " * default, access level and when a change applies. An array field (such as",
        " * one value per gear) has the same range for every element.",
        " *",
        f" * - {prefix}_defaults() fills a {prefix}_t with the defaults, which always",
        " *   validate.",
        f" * - {prefix}_validate() checks every field against its range and returns",
        " *   false at the first one out of range. A NaN never passes an f32 range.",
        " *   An enum field holds the index of one of its values; values past the",
        " *   max (such as a value declared for later) are rejected.",
        f" * - {prefix}_meta[] describes each parameter, indexed by {up}_ID_*. Bounds",
        " *   are in min_int/max_int for bool, enum and integer types and in",
        " *   min_f32/max_f32 for f32.",
        " *",
        f" * {up}_ID_* follow the order of the table.",
        " */",
    ]
    out += header_comment(source, script)
    out += [f"#ifndef {guard}", f"#define {guard}", "", "#include <stdbool.h>", "#include <stdint.h>", ""]

    out += ["typedef enum {"]
    out += [f"\t{id_const(prefix, p.name)}," for p in params]
    out += [f"\t{up}_COUNT,", f"}} {prefix}_id_t;", ""]

    out += ["typedef enum {"]
    out += [f"\t{up}_TYPE_{t.upper()}," for t in TYPES]
    out += [f"}} {prefix}_type_t;", ""]
    out += ["typedef enum {"]
    out += [f"\t{up}_ACCESS_{a.upper()}," for a in ACCESS]
    out += [f"}} {prefix}_access_t;", ""]
    out += ["typedef enum {"]
    out += [f"\t{up}_APPLY_{a.upper()}," for a in APPLY]
    out += [f"}} {prefix}_apply_t;", ""]

    for p in params:
        if p.type != "enum":
            continue
        out += [f"// {p.name}: values of {prefix}_t.{p.name}", "typedef enum {"]
        out += [f"\t{enum_const(prefix, p.name, v)}," for v in p.values]
        out += [f"}} {prefix}_{p.name}_t;", ""]

    out += ["typedef struct {"]
    for i, p in enumerate(params):
        if i:
            out.append("")
        unit = f" [{p.unit}]" if p.unit else ""
        out.append(f"\t// {p.description}{unit}")
        out.append(
            f"\t// range {p.range_text()}, default {p.default_text()}, access {p.access}, apply {p.apply}"
            + (f", enum {prefix}_{p.name}_t" if p.type == "enum" else "")
        )
        dim = f"[{p.count}]" if p.count is not None else ""
        out.append(f"\t{p.ctype} {p.name}{dim};")
    out += [f"}} {prefix}_t;", ""]

    out += [
        "typedef struct {",
        f"\t{prefix}_id_t id;",
        "\tconst char *name;",
        "\tconst char *unit;",
        f"\t{prefix}_type_t type;",
        f"\t{prefix}_access_t access;",
        f"\t{prefix}_apply_t apply;",
        "\t// array length; 1 for a scalar",
        "\tuint8_t count;",
        "\t// bounds of bool, enum and integer types; 0 for f32",
        "\tint64_t min_int;",
        "\tint64_t max_int;",
        "\t// bounds of f32; 0 for the other types",
        "\tfloat min_f32;",
        "\tfloat max_f32;",
        f"}} {prefix}_meta_t;",
        "",
        f"extern const {prefix}_meta_t {prefix}_meta[{up}_COUNT];",
        "",
        "// Fills p with the defaults. A NULL p is ignored.",
        f"void {prefix}_defaults({prefix}_t *p);",
        "",
        "// True if every field is in range. Otherwise false, and *bad_id (if bad_id",
        f"// isn't NULL) is the first parameter out of range, or {up}_COUNT for a NULL p.",
        f"bool {prefix}_validate(const {prefix}_t *p, {prefix}_id_t *bad_id);",
        "",
        "#endif",
    ]
    return "\n".join(out) + "\n"


def range_condition(p, ref, prefix):
    """C condition that is true when ref is out of range; None if it can't be."""
    if p.type == "f32":
        return f"!({ref} >= {c_float(p.min)} && {ref} <= {c_float(p.max)})"
    if p.type == "bool":
        conds = []
        if p.min:
            conds.append(f"!{ref}")
        if not p.max:
            conds.append(ref)
        return " || ".join(conds) or None
    conds = []
    # Skip a bound the type already guarantees: the compiler warns about it.
    if p.min > p.type_lo:
        conds.append(f"{ref} < {p.c_value(p.min, prefix)}")
    if p.max < p.type_hi:
        conds.append(f"{ref} > {p.c_value(p.max, prefix)}")
    return " || ".join(conds) or None


def gen_source(params, prefix, source, script):
    up = prefix.upper()
    out = header_comment(source, script)
    out += [f'#include "{prefix}.h"', "", "#include <stddef.h>", ""]

    out += [f"const {prefix}_meta_t {prefix}_meta[{up}_COUNT] = {{"]
    for p in params:
        if p.type == "f32":
            ints = ("0", "0")
            floats = (c_float(p.min), c_float(p.max))
        else:
            ints = (str(p.min), str(p.max))
            floats = ("0.0f", "0.0f")
        out += [
            f"\t[{id_const(prefix, p.name)}] = {{",
            f"\t\t.id = {id_const(prefix, p.name)},",
            f'\t\t.name = "{p.name}",',
            f'\t\t.unit = "{p.unit}",',
            f"\t\t.type = {up}_TYPE_{p.type.upper()},",
            f"\t\t.access = {up}_ACCESS_{p.access.upper()},",
            f"\t\t.apply = {up}_APPLY_{p.apply.upper()},",
            f"\t\t.count = {p.count or 1},",
            f"\t\t.min_int = {ints[0]},",
            f"\t\t.max_int = {ints[1]},",
            f"\t\t.min_f32 = {floats[0]},",
            f"\t\t.max_f32 = {floats[1]},",
            "\t},",
        ]
    out += ["};", ""]

    out += [f"static const {prefix}_t defaults = {{"]
    for p in params:
        values = [p.c_value(v, prefix) for v in p.defaults]
        if p.count is None:
            out.append(f"\t.{p.name} = {values[0]},")
        else:
            line = f"\t.{p.name} = {{ {', '.join(values)} }},"
            if len(line.expandtabs(4)) <= COLUMN_LIMIT:
                out.append(line)
            else:
                # One per line with a trailing comma, a form clang-format keeps.
                out += [f"\t.{p.name} = {{"] + [f"\t\t{v}," for v in values] + ["\t},"]
    out += ["};", ""]

    out += [
        f"void {prefix}_defaults({prefix}_t *p) {{",
        "\tif (p == NULL) {",
        "\t\treturn;",
        "\t}",
        "\t*p = defaults;",
        "}",
        "",
        f"static bool reject({prefix}_id_t id, {prefix}_id_t *bad_id) {{",
        "\tif (bad_id != NULL) {",
        "\t\t*bad_id = id;",
        "\t}",
        "\treturn false;",
        "}",
        "",
        f"bool {prefix}_validate(const {prefix}_t *p, {prefix}_id_t *bad_id) {{",
        "\tif (p == NULL) {",
        f"\t\treturn reject({up}_COUNT, bad_id);",
        "\t}",
    ]
    for p in params:
        pid = id_const(prefix, p.name)
        if p.count is None:
            cond = range_condition(p, f"p->{p.name}", prefix)
            if cond is None:
                out += [f"\t// {p.name}: every value of the type is in range"]
                continue
            out += [f"\tif ({cond}) {{", f"\t\treturn reject({pid}, bad_id);", "\t}"]
        else:
            cond = range_condition(p, f"p->{p.name}[i]", prefix)
            if cond is None:
                out += [f"\t// {p.name}: every value of the type is in range"]
                continue
            body = [f"\t\tif ({cond}) {{"]
            if len(body[0].expandtabs(4)) > COLUMN_LIMIT:
                # A local keeps a long name's condition on one line, a form clang-format keeps.
                body = [f"\t\t{p.ctype} v = p->{p.name}[i];", f"\t\tif ({range_condition(p, 'v', prefix)}) {{"]
            out += (
                [f"\tfor (int i = 0; i < {p.count}; i++) {{"]
                + body
                + [f"\t\t\treturn reject({pid}, bad_id);", "\t\t}", "\t}"]
            )
    out += ["\treturn true;", "}"]
    return "\n".join(out) + "\n"


def main(argv=None):
    here = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--check", action="store_true", help="exit 1 if the generated files are stale")
    ap.add_argument("--table", default=os.path.join(here, "params.toml"))
    ap.add_argument("--out-dir", default=os.path.join(here, "..", "core"))
    ap.add_argument("--prefix", default="params")
    args = ap.parse_args(argv)

    if not re.match(r"^[a-z][a-z0-9_]*$", args.prefix):
        print("gen_params.py: --prefix must be lower_snake_case", file=sys.stderr)
        return 2
    try:
        params = load_table(args.table)
    except (TableError, OSError) as e:
        print(f"gen_params.py: {e}", file=sys.stderr)
        return 1

    # Paths in the generated comments are fixed so the output doesn't depend
    # on where the generator runs from.
    if args.prefix == "params":
        source, script = "params/params.toml", "params/gen_params.py"
    else:
        source, script = os.path.basename(args.table), "params/gen_params.py"
    files = {
        f"{args.prefix}.h": gen_header(params, args.prefix, source, script),
        f"{args.prefix}.c": gen_source(params, args.prefix, source, script),
    }

    stale = False
    for name, text in files.items():
        path = os.path.normpath(os.path.join(args.out_dir, name))
        try:
            with open(path, encoding="utf-8", newline="") as f:
                current = f.read()
        except FileNotFoundError:
            current = None
        if current == text:
            continue
        if args.check:
            stale = True
            if current is None:
                print(f"gen_params.py: {os.path.normpath(path)} is missing", file=sys.stderr)
            else:
                sys.stderr.writelines(
                    difflib.unified_diff(
                        current.splitlines(True), text.splitlines(True), f"{path} (committed)", f"{path} (generated)"
                    )
                )
        else:
            os.makedirs(args.out_dir, exist_ok=True)
            with open(path, "w", encoding="utf-8", newline="") as f:
                f.write(text)
            print(f"gen_params.py: wrote {os.path.normpath(path)}")

    if stale:
        print(
            "gen_params.py: generated files are stale; run python3 applications/cycleIQ/params/gen_params.py",
            file=sys.stderr,
        )
        return 1
    if args.check:
        print(f"gen_params.py: {len(params)} parameters, generated files are current")
    return 0


if __name__ == "__main__":
    sys.exit(main())
