#!/usr/bin/env python3
"""Compile kllm_agx_ops.cu with kudacc's AGX backend and refresh
../src/agx_kllm_shaders_gen.h, preserving the legacy ltu8 bench shader."""
import os
import subprocess
import sys
import tempfile

here = os.path.dirname(os.path.abspath(__file__))
root = os.path.abspath(os.path.join(here, "../../../../../../.."))
kudacc = os.environ.get("KUDACC", os.path.join(root, "projects/kudacc/bin/kudacc"))
layout = os.path.join(here, "kllm_agx_layout.txt")
src = os.path.join(here, "kllm_agx_ops.cu")
out = os.path.join(here, "../src/agx_kllm_shaders_gen.h")

inc = open(os.path.join(here, "kllm_ltu8.inc")).read().splitlines()
ltu8_desc = [l for l in inc if '"kllm_ltu8"' in l]
if len(ltu8_desc) != 1:
    sys.exit("kllm_ltu8.inc must contain exactly one ltu8 descriptor line")
ltu8_desc = ltu8_desc[0]
ltu8_defs = "\n".join(l for l in inc if not l.startswith("# ") and l != ltu8_desc) + "\n"

with tempfile.TemporaryDirectory(prefix="kudacc-agx.") as tmp:
    raw = os.path.join(tmp, "raw.h")
    env = dict(os.environ, KUDACC_AGX_LAYOUT=layout)
    subprocess.run([kudacc, "--target", "agx", "-o", raw, src],
                   check=True, env=env)
    text = open(raw).read()

text = text.replace("#define AGX_KLLM_SHADER_COUNT 8",
                    "#define AGX_KLLM_SHADER_COUNT 9", 1)
if "#define AGX_KLLM_SHADER_COUNT 9" not in text:
    sys.exit("unexpected kernel count in generated header")
# Insert ltu8 blobs before the descriptor table, and its descriptor at the end.
table_pos = text.index("static const agx_shader_desc_t agx_kllm_shaders")
text = text[:table_pos] + ltu8_defs + text[table_pos:]
end_pos = text.rindex("};")
text = text[:end_pos] + ltu8_desc + "\n" + text[end_pos:]
open(out, "w").write(text)
print("wrote", out)
