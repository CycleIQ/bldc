"""Unit tests for gen_params.py: tables it must reject, and stable output.

    python3 -m unittest discover -s applications/cycleIQ/params -p 'test_*.py'

The host tests (tests/test_params.c) check the generated C itself.
"""

import contextlib
import io
import os
import tempfile
import unittest

import gen_params

HERE = os.path.dirname(os.path.abspath(__file__))

GOOD = """
[[param]]
name = "x"
type = "u8"
unit = "mm"
min = 1
max = 9
default = 5
access = "tuner"
apply = "live"
description = "x"
"""


def table(text):
    f = tempfile.NamedTemporaryFile("w", suffix=".toml", delete=False)
    f.write(text)
    f.close()
    return f.name


def run(path, out_dir, *extra):
    err = io.StringIO()
    with contextlib.redirect_stderr(err), contextlib.redirect_stdout(io.StringIO()):
        code = gen_params.main(["--table", path, "--out-dir", out_dir, "--prefix", "p", *extra])
    return code, err.getvalue()


def generate(text, *extra):
    out_dir = tempfile.mkdtemp()
    path = table(text)
    code, err = run(path, out_dir, *extra)
    os.unlink(path)
    return code, err, out_dir


class Rejects(unittest.TestCase):
    def assert_rejected(self, text, message):
        code, err, _ = generate(text)
        self.assertEqual(code, 1, err)
        self.assertIn(message, err)

    def test_good_table(self):
        code, err, out_dir = generate(GOOD)
        self.assertEqual(code, 0, err)
        self.assertEqual(sorted(os.listdir(out_dir)), ["p.c", "p.h"])

    def test_default_outside_range(self):
        self.assert_rejected(GOOD.replace("default = 5", "default = 10"), "outside")

    def test_min_above_max(self):
        self.assert_rejected(GOOD.replace("min = 1", "min = 10"), "min is above max")

    def test_bound_outside_type(self):
        self.assert_rejected(GOOD.replace("max = 9", "max = 256"), "does not fit u8")

    def test_unknown_type_access_apply_key(self):
        self.assert_rejected(GOOD.replace('"u8"', '"u64"'), "type must be")
        self.assert_rejected(GOOD.replace('"tuner"', '"admin"'), "access must be")
        self.assert_rejected(GOOD.replace('"live"', '"now"'), "apply must be")
        self.assert_rejected(GOOD + 'colour = "red"\n', "unknown key")

    def test_missing_key(self):
        self.assert_rejected(GOOD.replace('unit = "mm"\n', ""), "missing unit")

    def test_duplicate_name_and_keyword(self):
        self.assert_rejected(GOOD + GOOD, "duplicate name")
        self.assert_rejected(GOOD.replace('name = "x"', 'name = "int"'), "C keyword")

    def test_f32_needs_finite_bounds(self):
        text = GOOD.replace('"u8"', '"f32"').replace("max = 9", "max = inf")
        self.assert_rejected(text, "finite")
        text = GOOD.replace('"u8"', '"f32"').replace("max = 9", "max = 1e39")
        self.assert_rejected(text, "finite")

    def test_enum_bounds_are_values(self):
        text = GOOD.replace('"u8"', '"enum"').replace("min = 1", 'values = ["a", "b"]')
        self.assert_rejected(text.replace("max = 9", 'max = "c"').replace("default = 5", 'default = "a"'), "not one")

    def test_array_default_length(self):
        text = GOOD.replace("default = 5", "count = 3\ndefault = [1, 2]")
        self.assert_rejected(text, "count is 3")


class Output(unittest.TestCase):
    def test_deterministic(self):
        path = table(GOOD)
        a, b = tempfile.mkdtemp(), tempfile.mkdtemp()
        self.assertEqual(run(path, a)[0], 0)
        self.assertEqual(run(path, b)[0], 0)
        os.unlink(path)
        for name in ("p.c", "p.h"):
            with open(os.path.join(a, name)) as fa, open(os.path.join(b, name)) as fb:
                self.assertEqual(fa.read(), fb.read())

    def test_check_detects_stale_and_missing(self):
        code, err, out_dir = generate(GOOD, "--check")
        self.assertEqual(code, 1)
        self.assertIn("missing", err)
        path = table(GOOD)
        self.assertEqual(run(path, out_dir)[0], 0)
        self.assertEqual(run(path, out_dir, "--check")[0], 0)
        with open(os.path.join(out_dir, "p.c"), "a") as f:
            f.write("// edited\n")
        code, err = run(path, out_dir, "--check")
        self.assertEqual(code, 1)
        self.assertIn("-// edited", err)  # the diff shows the edit
        os.unlink(path)

    def test_long_array_defaults_wrap_one_per_line(self):
        text = GOOD.replace("max = 9", "max = 200").replace("default = 5", "count = 30\ndefault = 100")
        code, err, out_dir = generate(text)
        self.assertEqual(code, 0, err)
        with open(os.path.join(out_dir, "p.c")) as f:
            c = f.read()
        self.assertIn("\t.x = {\n" + "\t\t100,\n" * 30 + "\t},\n", c)
        self.assertTrue(all(len(line.expandtabs(4)) <= 120 for line in c.splitlines() if line.startswith("\t.")))

        code, err, out_dir = generate(GOOD.replace("default = 5", "count = 3\ndefault = 5"))
        with open(os.path.join(out_dir, "p.c")) as f:
            self.assertIn("\t.x = { 5, 5, 5 },\n", f.read())

    def test_long_array_name_check_uses_a_local(self):
        name = "a_very_long_parameter_name_for_the_range_check"
        text = GOOD.replace('name = "x"', f'name = "{name}"').replace("default = 5", "count = 5\ndefault = 5")
        code, err, out_dir = generate(text)
        self.assertEqual(code, 0, err)
        with open(os.path.join(out_dir, "p.c")) as f:
            c = f.read()
        self.assertIn(f"\t\tuint8_t v = p->{name}[i];\n\t\tif (v < 1 || v > 9) {{\n", c)
        self.assertTrue(all(len(line.expandtabs(4)) <= 120 for line in c.splitlines()))

        code, err, out_dir = generate(GOOD.replace("default = 5", "count = 5\ndefault = 5"))
        with open(os.path.join(out_dir, "p.c")) as f:
            self.assertIn("\t\tif (p->x[i] < 1 || p->x[i] > 9) {\n", f.read())

    def test_float_literals(self):
        self.assertEqual(gen_params.c_float(gen_params.f32(0.1)), "0.1f")
        self.assertEqual(gen_params.c_float(gen_params.f32(100)), "100.0f")
        self.assertEqual(gen_params.c_float(gen_params.f32(-2.5)), "-2.5f")


if __name__ == "__main__":
    unittest.main()
