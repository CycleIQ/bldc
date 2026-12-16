#!/usr/bin/env python3
"""Checks that core/ stays pure, so the host tests can cover it.

    python3 check_core.py ../core        check every .c and .h in ../core
    python3 check_core.py --self-test    check the checker on built-in cases

Fails (exit 1) and names the file and line when a core/ file:

- includes anything but a standard C header from ALLOWED_SYSTEM_HEADERS or a
  quoted header that exists in core/ itself. That rules out ChibiOS (ch.h,
  hal.h), VESC (mc_interface.h, datatypes.h, ...), STM32 (stm32f4xx.h, ...),
  hal/ and the protocol library: core/ gets its inputs as arguments.
- defines a file-level variable that isn't const. Module state lives in
  structs passed by pointer (docs/architecture.md, "No hidden state"). This
  covers `static` variables and plain globals; `extern` declarations,
  functions, types and `const` objects (`static const float k[]`,
  `static const char *const name`) are fine. A pointer to const that is
  itself writable (`static const char *p`) is a variable and fails.

The parse is a small tokenizer, not a C compiler: comments, strings and
preprocessor lines are skipped and declarations are found at brace depth 0.
It is strict on purpose; rewrite code it misreads rather than loosen it.
"""

import os
import re
import sys

ALLOWED_SYSTEM_HEADERS = {
    "float.h",
    "limits.h",
    "math.h",
    "stdbool.h",
    "stddef.h",
    "stdint.h",
    "string.h",
}

INCLUDE_RE = re.compile(r'^\s*#\s*include\s*([<"])([^>"]+)[>"]')
TOKEN_RE = re.compile(r"[A-Za-z_]\w*|\d[\w.]*|\S")


def strip_comments_and_strings(text, keep_strings=False):
    """Blanks comments (and string/char literals), keeping line numbers."""
    out = []
    i, n = 0, len(text)
    while i < n:
        c = text[i]
        if text.startswith("//", i):
            j = text.find("\n", i)
            i = n if j < 0 else j
        elif text.startswith("/*", i):
            j = text.find("*/", i + 2)
            j = n if j < 0 else j + 2
            out.append("\n" * text.count("\n", i, j))
            i = j
        elif c in "\"'":
            j = i + 1
            while j < n and text[j] != c and text[j] != "\n":
                j += 2 if text[j] == "\\" else 1
            out.append(text[i : j + 1] if keep_strings else c + c)
            i = j + 1
        else:
            out.append(c)
            i += 1
    return "".join(out)


def check_includes(path, text, core_headers):
    errors = []
    for lineno, line in enumerate(text.splitlines(), 1):
        m = INCLUDE_RE.match(line)
        if not m:
            continue
        kind, name = m.groups()
        if kind == "<" and name not in ALLOWED_SYSTEM_HEADERS:
            errors.append(f"{path}:{lineno}: includes <{name}>, not an allowed standard C header")
        elif kind == '"' and name not in core_headers:
            errors.append(f'{path}:{lineno}: includes "{name}", not a header in core/')
    return errors


def top_level_statements(text):
    """Yields (line, tokens) for each declaration at brace depth 0.

    Function bodies and struct/enum/union bodies are skipped; an initializer
    in braces stays part of its declaration.
    """
    tokens = []
    in_directive = False
    for lineno, line in enumerate(text.splitlines(), 1):
        # Preprocessor lines, with their backslash continuations, are skipped.
        if in_directive or line.lstrip().startswith("#"):
            in_directive = line.rstrip().endswith("\\")
            continue
        tokens.extend((lineno, t) for t in TOKEN_RE.findall(line))

    stmt, depth, i = [], 0, 0
    while i < len(tokens):
        lineno, tok = tokens[i]
        if tok == "{":
            words = [t for _, t in stmt]
            if "=" in words:  # brace initializer: keep it in the statement
                depth = 1
                stmt.append((lineno, tok))
                i += 1
                while i < len(tokens) and depth:
                    t = tokens[i][1]
                    depth += {"{": 1, "}": -1}.get(t, 0)
                    i += 1
                continue
            body_depth = 1
            i += 1
            while i < len(tokens) and body_depth:
                t = tokens[i][1]
                body_depth += {"{": 1, "}": -1}.get(t, 0)
                i += 1
            if words and words[-1] == ")":  # function body: statement ends
                stmt = []
            else:  # struct/enum/union body: the declarators follow
                stmt.append((lineno, "{}"))
            continue
        if tok == ";":
            if stmt:
                yield stmt[0][0], [t for _, t in stmt]
            stmt = []
        else:
            stmt.append((lineno, tok))
        i += 1


def is_mutable_variable(words):
    if not words or words[0] in ("typedef", "extern"):
        return False
    if "typedef" in words or "extern" in words:
        return False
    # The declarator part, before any initializer or array size.
    head = words
    for stop in ("=", "["):
        if stop in head:
            head = head[: head.index(stop)]
    if "(" in head:
        k = head.index("(")
        if k + 1 >= len(head) or head[k + 1] != "*":
            return False  # a function prototype
    if words[-1] == "{}":
        return False  # a bare struct/enum/union definition
    if "*" in head:
        last_star = len(head) - 1 - head[::-1].index("*")
        return "const" not in head[last_star:]
    return "const" not in head


def check_statics(path, text):
    errors = []
    for lineno, words in top_level_statements(text):
        if is_mutable_variable(words):
            errors.append(f"{path}:{lineno}: file-level variable that isn't const: {' '.join(words)}")
    return errors


def check_file(path, core_headers):
    with open(path, encoding="utf-8") as f:
        raw = f.read()
    return check_source(path, raw, core_headers)


def check_source(path, raw, core_headers):
    includes = check_includes(path, strip_comments_and_strings(raw, keep_strings=True), core_headers)
    return includes + check_statics(path, strip_comments_and_strings(raw))


def check_dir(core_dir):
    names = sorted(os.listdir(core_dir))
    core_headers = {n for n in names if n.endswith(".h")}
    sources = [n for n in names if n.endswith((".c", ".h"))]
    errors = []
    for name in sources:
        errors += check_file(os.path.join(core_dir, name), core_headers)
    return sources, errors


SELF_TEST_CASES = [
    # (should fail, source)
    (False, '#include <stdint.h>\n#include "signal.h"\nint f(void);\n'),
    (False, "static const float k[2] = { 1.0f, 2.0f };\n"),
    (False, 'static const char *const name = "x";\n'),
    (False, "typedef struct { int a; } s_t;\nstruct p { int b; };\n"),
    (False, "extern int g;\nstatic int helper(int a);\n"),
    (False, "static int helper(int a) {\n\tstatic int n;\n\treturn a + n;\n}\n"),
    (False, "enum { A = 1, B };\n// static int x;\n/* static int y; */\n"),
    (False, '// #include "ch.h"\n/* #include <hal.h> */\n'),
    (False, "#define M(x) \\\n\tstatic int x;\nvoid f(void) {\n}\n"),
    (True, '#include "ch.h"\n'),
    (True, '#include "mc_interface.h"\n'),
    (True, "#include <stm32f4xx.h>\n"),
    (True, '#include "../hal/hal_motor.h"\n'),
    (True, "static int count;\n"),
    (True, "static float gain = 1.0f;\n"),
    (True, "static const char *p;\n"),
    (True, "static float buf[4] = { 0 };\n"),
    (True, "static struct { int a; } st;\n"),
    (True, "static void (*cb)(void);\n"),
    (True, "int global_count;\n"),
    (True, "static volatile\n\tuint32_t ticks;\n"),
]


def self_test():
    failures = 0
    for expect_fail, src in SELF_TEST_CASES:
        errors = check_source("case", src, {"signal.h"})
        if bool(errors) != expect_fail:
            failures += 1
            print(f"check_core self-test FAIL (expected {'errors' if expect_fail else 'none'}): {src!r} -> {errors}")
    print(f"check_core self-test: {len(SELF_TEST_CASES)} cases, {failures} failed")
    return failures == 0


def main(argv):
    if argv == ["--self-test"]:
        return 0 if self_test() else 1
    if len(argv) != 1:
        print(__doc__.strip().splitlines()[0], file=sys.stderr)
        print("usage: check_core.py CORE_DIR | --self-test", file=sys.stderr)
        return 2
    sources, errors = check_dir(argv[0])
    for e in errors:
        print(e)
    if errors:
        print(f"check_core: {len(errors)} problem(s) in core/; see the rules at the top of check_core.py")
        return 1
    print(f"check_core: {len(sources)} core/ files are pure (allowed includes, no mutable file-level variables)")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
