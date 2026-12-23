# SPDX-License-Identifier: Apache-2.0
"""Build the A210 RVV test executables in an initialized EwokOS SDK."""
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import sys

here = Path(__file__).resolve().parent
top, sdk, tile = (Path(x).resolve() for x in sys.argv[1:4])
projects = Path(os.environ.get("TOQR_PROJECTS", top / "projects"))
kuda = projects / "kuda/libs/kuda"
llm = projects / "llm"
math = top / "system/basic/libs/openlibm"
out = sdk / "toqr-obj"
out.mkdir(exist_ok=True)
stage = sdk / "rootfs"
etc = stage / "etc/toqr"
etc.mkdir(parents=True, exist_ok=True)

def tool(key, default):
    return shlex.split(os.environ.get(key) or default)

def run(args):
    subprocess.run(list(map(str, args)), check=True)

base_cc = tool("CC", "riscv64-unknown-elf-gcc")
vec_cc = tool("RVV_CC", os.environ.get("CC") or "riscv64-unknown-elf-gcc")
linker = tool("LD_BIN", "riscv64-unknown-elf-ld")
libgcc = os.environ.get("LIBGCC") or subprocess.check_output(
    base_cc + ["-march=rv64gc", "-mabi=lp64d", "-print-libgcc-file-name"], text=True).strip()
inc = [sdk / "include", here, here.parents[2] / "include", kuda / "include", kuda / "src",
       kuda / "ops", llm / "include"]
# User program entry does not set gp. Keep symbol accesses PC-relative.
flags = ["-O2", "-mabi=lp64d", "-mno-relax", "-fPIC", "-ffreestanding", "-fno-math-errno",
         "-ffunction-sections", "-fdata-sections", "-D__ewokos__=1"]
def obj(name, source, extra=(), vector=False):
    target = out / (name + ".o")
    cc = vec_cc if vector else base_cc
    march = "-march=rv64gcv" if vector else "-march=rv64gc"
    run([*cc, march, *flags, *extra, *["-I" + str(p) for p in inc], "-c", source, "-o", target])
    return target

def link(name, objects):
    run([*linker, "--no-relax", "--gc-sections", "-Ttext=100", *objects, "-L" + str(sdk / "lib"),
         "--start-group", "-lewoksys", "-lc", "-lgloss", "--end-group", *shlex.split(libgcc),
         "-o", stage / "bin" / name])

# Build a source subset of upstream TORQ-Tile in freestanding mode.
tile_flags = ["-DTORQ_TILE_FREESTANDING=1", "-I" + str(tile)]
tile_cpp = [
    "elementwise/add_f32_f32/addvv_f32_f32_f32/tqt_addvv_f32_f32_f32_8vl_rvv.cpp",
    "elementwise/mul_f32_f32/mulvv_f32_f32_f32/tqt_mulvv_f32_f32_f32_8vl_rvv.cpp",
    "activation/silu_f32_f32/silu_f32_f32/tqt_silu_f32_f32_1x4vl_rvv.cpp",
    "gemm/gemm_f32_f32/sgemm_f32_f32_f32/tqt_sgemm_f32_f32_f32_8x3vl_rvv.cpp",
    "gemm/gemm_f32_f32/sgemm_f32_f32_f32t/tqt_sgemm_f32_f32_f32t_8x3vl_rvv.cpp",
    "gemm/gemm_i8_u4/gemm_1xnbias_clamp_f32_qsi8d256p_qau4c32p/"
    "tqt_gemm_1xnbias_clamp_f32_qsi8d256p_qau4c32p_4x1vl_rvv.cpp",
    "gemm/gemm_i8_i6/gemm_1xnbias_clamp_f32_qsi8d256p_qsi6c16p/"
    "tqt_gemm_1xnbias_clamp_f32_qsi8d256p_qsi6c16p_4x1vl_rvv.cpp",
]
cpp_flags = [*tile_flags, "-std=c++17", "-fno-exceptions", "-fno-rtti"]
common = []
for name in tile_cpp:
    extra = cpp_flags
    # Specialize only the inner panel kernels of the pinned Q4_K and Q6_K drivers.
    if "qau4c32p" in name:
        extra = [*extra, "-include", here / "tile_q4_rvv.h"]
    elif "qsi6c16p" in name:
        extra = [*extra, "-include", here / "tile_q6_rvv.h"]
    common.append(obj(Path(name).stem, tile / "src" / name, extra, vector=True))
common.extend(obj(name, here / (name + ".c"), [*tile_flags, "-DKUDA_SIM"], vector=True)
              for name in ("llama_ops_rvv", "quant_gemv_rvv"))
common.append(obj("tile_attention_rvv", here / "tile_attention_rvv.c", tile_flags, vector=True))
for name in ("api", "mem", "module", "stream", "launch", "occupancy", "graph",
             "cubin", "fatbin", "kfatbin", "bsp_default"):
    common.append(obj(name, kuda / "src" / (name + ".c")))
# Retain allocation, memory copies, streams and events from KUDA's host
# backend. Its operator registry is empty and TORQ installs its own launch.
common.append(obj("host_services", kuda / "src/backend_sim.c",
                  ["-Dkuda_backend_sim=toqr_host_services"]))
common.extend(obj(n, here / (n + ".c")) for n in ("backend", "probe"))

engine = [obj(p.stem, p) for p in sorted((llm / "libs").glob("*/src/*.c"))]
# GCC can emit calls that other compilers lower to instructions or supply
# through their runtimes. Provide those symbols with EwokOS openlibm.
math_names = ("e_exp", "e_expf", "e_pow", "e_powf", "s_copysign", "s_copysignf", "s_expm1",
              "s_expm1f", "s_scalbn", "s_scalbnf", "s_tanh", "s_tanhf", "e_sqrt", "e_sqrtf",
              "s_fabs", "s_fabsf", "s_fmaxf", "s_floor",
              "s_cos", "s_cosf", "s_sin", "s_sinf", "s_sincos", "s_sincosf",
              "e_rem_pio2", "e_rem_pio2f",
              "k_rem_pio2", "k_cos", "k_cosf", "k_sin", "k_sinf")
math_flags = ["-I" + str(math / "include"), "-I" + str(math / "src")]
math_objs = [obj(n, math / "src" / (n + ".c"), math_flags) for n in math_names]
link("a210-rvv-check", common + math_objs + [obj("check", here / "check.c")])
link("a210-rvv-graph", common + math_objs + [obj("check_graph", here / "graph.c")])
bench = [obj(n, here / (n + ".c")) for n in ("bench", "check_quant_gemv", "check_gqa")]
link("a210-rvv-bench", common + engine + math_objs + bench)
for obsolete in ("toqr-check", "toqr-bench"):
    (stage / "bin" / obsolete).unlink(missing_ok=True)
obsolete_manifests = ("ops.toqr", "llama-torq-tile.toqr", "llama-rvv.toqr",
                      "llama-scalar.toqr", "llama-shl-rvv.toqr")
for obsolete in obsolete_manifests:
    (etc / obsolete).unlink(missing_ok=True)
for manifest in ("ops.torq", "llama-torq-tile.torq"):
    shutil.copy(here / manifest, etc)

# Generate the upstream's tiny Q4_K/Q6_K Llama fixture using the host compiler.
cli = (llm / "bin/llm/llm.c").read_text()
(out / "llama-fixture.inc").write_text(cli[cli.index("static uint32_t lcg ="):cli.index("static void k4_u(")])
host = tool("HOSTCC", "cc")
strip = "-Wl,-dead_strip" if sys.platform == "darwin" else "-Wl,--gc-sections"
run([*host, "-O2", "-ffunction-sections", "-fdata-sections", strip, "-I" + str(out),
     "-I" + str(llm / "include"), "-I" + str(kuda / "ops"), "-I" + str(kuda / "include"),
     here / "gen-fixture.c", llm / "libs/gguf/src/gguf.c", llm / "libs/gguf/src/quant.c",
     "-lm", "-o", out / "gen-fixture"])
run([out / "gen-fixture", etc / "tiny-llama.gguf"])
