#!/usr/bin/env python3
"""Builds and runs the host tests of Game Studio mode."""
import os
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
SOURCE = ROOT / "src/gamestudio"
PINS = {"PIN_PSX_ACK": 16, "PIN_PSX_SEL": 17, "PIN_PSX_CLK": 18, "PIN_PSX_CMD": 19, "PIN_PSX_DAT": 20}


def translate_pio():
    """The PIO programs as tables for test_bus.c, and their C part"""
    text, c_code = (SOURCE / "gamestudio_spi.pio").read_text().split("% c-sdk {", 1)
    out = ["typedef enum { OP_WAIT, OP_IN, OP_PULL, OP_OUT, OP_SET_PINS, OP_SET_PINDIRS, OP_SET_X, OP_JMP_X_DEC,"
           " OP_JMP_NOT_OSRE } op_t;",
           "typedef struct { op_t op; int a; unsigned b; } instruction_t;",
           "typedef struct { unsigned wrap_target, wrap; instruction_t code[32]; } program_t;",
           "#define SEL_RISE_BIT_ (8u << (4u * (PIN_PSX_SEL % 8u)))",
           "static const program_t programs[] = {"]
    names = []
    total = 0
    for program in text.split(".program ")[1:]:
        name, source = program.split("\n", 1)
        names.append(name)
        lines, labels, target, wrap = [], {}, 0, None
        for line in source.splitlines():
            line = line.split(";", 1)[0].strip()
            if line == ".wrap_target":
                target = len(lines)
            elif line == ".wrap":
                wrap = len(lines) - 1
            elif line.endswith(":"):
                labels[line[:-1]] = len(lines)
            elif line:
                lines.append(line.replace(",", " ").split())
        code = []
        for op, *args in lines:
            if op == "wait":
                assert args[1] == "gpio"
                code.append(f"{{OP_WAIT, {args[0]}, {args[2]}}}")
            elif op == "jmp":
                code.append(f"{{{ {'x--': 'OP_JMP_X_DEC', '!osre': 'OP_JMP_NOT_OSRE'}[args[0]]}, {labels[args[1]]}, 0}}")
            elif op == "set":
                kind = {"pins": "OP_SET_PINS", "pindirs": "OP_SET_PINDIRS", "x": "OP_SET_X"}[args[0]]
                code.append(f"{{{kind}, {args[1]}, 0}}")
            else:
                assert (op, args) in (("in", ["pins", "1"]), ("out", ["pins", "1"]), ("pull", ["block"])), (op, args)
                code.append(f"{{OP_{op.upper()}, 0, 0}}")
        total += len(code)
        out.append(f"    {{{target}, {wrap}, {{{', '.join(code)}}}}}, /* {name} */")
    out.append("};")
    assert names == ["gs_reader", "gs_writer", "gs_gate"]
    assert total <= 32, "PIO0 has 32 instructions"
    header = ["#pragma once", '#include "sim.h"']
    for name in names:
        header.append(f'static const pio_program_t {name}_program = {{"{name}"}};')
        header.append(f"#define {name}_program_get_default_config(o) sim_default_config(&{name}_program, o)")
    return "\n".join(out) + "\n", "\n".join(header) + c_code.split("%}", 1)[0]


def main():
    cc = os.environ.get("CC", "cc")
    common = ["-std=gnu11", "-Wall", "-Wextra", "-Werror", f"-I{HERE}/stubs", f"-I{SOURCE}"]
    sanitize = ["-g", "-fsanitize=address,undefined", "-fno-sanitize-recover=all"]
    cart, protocol = str(SOURCE / "gb_cart.c"), str(SOURCE / "gs_protocol.c")
    with tempfile.TemporaryDirectory() as tmp:
        programs, header = translate_pio()
        Path(tmp, "pio_programs.inc").write_text(programs)
        Path(tmp, "gamestudio_spi.pio.h").write_text(header)
        pins = [f"-D{name}={value}" for name, value in PINS.items()]
        tests = {
            "cart": [*common, *sanitize, str(HERE / "test_cart.c"), cart],
            "files": [*common, *sanitize, "-Wno-format-truncation", f"-I{ROOT}/src", f"-I{ROOT}/ext/mce_common/psram",
                      f"-I{ROOT}/ext/ESP8266SdFatWrapper/include", str(HERE / "test_files.c"), cart],
            "bus": [*common, "-O2", *pins, f"-I{tmp}", str(HERE / "test_bus.c"), cart, protocol],
        }
        for name in sys.argv[1:] or tests:
            binary = str(Path(tmp, name))
            subprocess.run([cc, *tests[name], "-o", binary], check=True)
            directory = Path(tmp, name + "_dir")
            directory.mkdir()
            subprocess.run([binary], check=True, cwd=directory, timeout=300)


if __name__ == "__main__":
    main()
