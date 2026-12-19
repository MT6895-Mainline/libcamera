#!/usr/bin/env python3
# SPDX-License-Identifier: LGPL-2.1-or-later
"""Compile GLSL compute shaders to SPIR-V and emit a C header."""
import glob
import os
import shutil
import struct
import subprocess
import sys
import tempfile
from pathlib import Path


def find_compiler():
    override = os.environ.get("GLSLC")
    if override:
        path = shutil.which(override)
        if not path:
            sys.exit(f"error: invalid GLSLC executable: {override}")
        return path, "glslang" if Path(path).name == "glslangValidator" else "glslc"
    ndk = os.environ.get("ANDROID_NDK_HOME")
    if ndk:
        path = Path(ndk) / "shader-tools/linux-x86_64/glslc"
        if os.access(path, os.X_OK):
            return str(path), "glslc"
    for name, kind in (("glslc", "glslc"), ("glslangValidator", "glslang")):
        path = shutil.which(name)
        if path:
            return path, kind
    sdk = os.environ.get("ANDROID_HOME") or os.environ.get("ANDROID_SDK_ROOT") or str(Path.home() / "Android/Sdk")
    for pattern in (
        f"{sdk}/ndk/*/shader-tools/linux-x86_64/glslc",
        "/opt/android-ndk*/shader-tools/linux-x86_64/glslc",
    ):
        matches = sorted(glob.glob(pattern), reverse=True)
        for m in matches:
            if os.access(m, os.X_OK):
                return m, "glslc"
    sys.exit("error: no GLSL compiler found (set GLSLC or install glslc/glslangValidator)")


def compile_one(compiler, kind, src: Path, dst: Path):
    if kind == "glslc":
        cmd = [compiler, "-O", "--target-env=vulkan1.1", str(src), "-o", str(dst)]
    else:
        cmd = [compiler, "-V", "--target-env", "vulkan1.1", "-o", str(dst), str(src)]
    subprocess.run(cmd, check=True)


def main():
    if len(sys.argv) < 3:
        sys.exit(f"usage: {sys.argv[0]} <output.h> <shader1.comp> [shader2.comp ...]")
    out_header = Path(sys.argv[1])
    sources = [Path(p) for p in sys.argv[2:]]
    compiler, kind = find_compiler()

    lines = [
        "/* Generated from Rubens GLSL compute shaders; do not edit. */",
        "#pragma once",
        "#include <stddef.h>",
        "#include <stdint.h>",
        "",
    ]

    with tempfile.TemporaryDirectory(prefix="rubens-spv-") as td:
        for src in sources:
            spv = Path(td) / (src.stem + ".spv")
            compile_one(compiler, kind, src, spv)
            data = spv.read_bytes()
            if len(data) % 4 != 0:
                sys.exit(f"error: {spv} size {len(data)} is not 4-byte aligned")
            words = struct.unpack(f"<{len(data) // 4}I", data)
            sym = src.stem
            lines.append(f"static const uint32_t {sym}_spv[] = {{")
            for i in range(0, len(words), 8):
                chunk = ", ".join(f"0x{w:08x}u" for w in words[i:i + 8])
                lines.append(f"    {chunk},")
            lines.append("};")
            lines.append(f"static const size_t {sym}_spv_size = {len(data)};")
            lines.append("")

    out_header.parent.mkdir(parents=True, exist_ok=True)
    out_header.write_text("\n".join(lines), encoding="utf-8")


if __name__ == "__main__":
    main()
