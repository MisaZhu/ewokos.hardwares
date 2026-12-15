# SpacemiT K3 EwokOS 快速上手教程

> 语言: [English](QUICKSTART.md) | **中文**

本教程介绍如何在 **SpacemiT K3**（8× X100 应用/调度核 + 8× A100 AI 计算核，支持 RVV 1.0 VLEN=1024、IME2 矩阵扩展与 8×384 KiB TCM）上构建 EwokOS 内核与用户态系统、使用 `kudacc` 将 CUDA 算子编译为 RV64GCV/IME2 机器码、在主机 QEMU 环境下进行无板验证，以及在目标板上运行算子校验与 GGUF 大模型推理。

---

## 1. 环境准备

### 1.1 目标硬件

- 任意基于 SpacemiT K3 SoC 的开发板：
  - 8 × X100（hart 0..7，RV64 RVA23，VLEN=256）：运行 EwokOS 内核与 KUDA 运行时调度
  - 8 × A100（hart 8..15，RV64 RVA23*，VLEN=1024 + IME2 + 8×384 KiB TCM）：执行 AI 算子计算
- 串口控制台（115200 8N1）；如需通过网络传输镜像或模型，另备以太网连接

### 1.2 主机工具链

确保以下交叉编译与构建工具已在 `PATH` 中（支持常见 Linux / macOS 开发主机）：

```bash
# 必需工具
riscv64-unknown-linux-gnu-gcc --version   # 交叉编译 EwokOS 内核与用户态
clang --version                           # kudacc-rv 编译 RV64GCV/Zvfh/IME2 内核（建议 Clang 18+）
python3 --version                         # 构建辅助脚本与 Pass 命中检查

# 可选（无开发板时在主机跑 RV64+RVV 全量算子回归）
qemu-riscv64 --version                    # 建议 QEMU 8.2+（支持 rva23s64 / vlen=1024）
```

### 1.3 源码目录结构

假设 EwokOS 顶层仓库位于 `<EWOKOS_ROOT>`：

```text
<EWOKOS_ROOT>/
├── kernel/                       # EwokOS RV64 内核（16 核 HMP + RVV 上下文切换）
├── system/                       # EwokOS 基础用户态（libc / 驱动 / shell）
├── hardwares/spacemit/k3/        # K3 BSP（FDT TCM 发现、libk3ai、libkudabsp、k3_rvk_check）
└── projects/
    ├── kuda/                     # KUDA 核心层与统一 .cu 算子库
    ├── kudacc/                   # CUDA -> RV64GCV / SpacemiT IME2 编译器
    └── llm/                      # GGUF 大模型推理引擎
```

---

## 2. 构建内核、用户态与推理程序

以下命令均在 `<EWOKOS_ROOT>` 根目录执行：

### 2.1 编译 K3 内核

```bash
make -C hardwares/spacemit/k3/kernel
```

产物位于 `hardwares/spacemit/k3/kernel/kernel7.img` 与 `kernel7.elf`。内核启动时会自动解析设备树（FDT）中的 A100 TCM 物理地址窗口，并通过 `k3_platform_data_t` 传递给用户态。

### 2.2 编译用户态系统、KUDA 与 `llm`

```bash
# 1. 编译 K3 用户态 rootfs（含 libk3ai、libkuda、libkudabsp）
make -C hardwares/spacemit/k3/system

# 2. 编译 KUDA 板端校验与基准程序（生成 k3_rvk_check 等）
make -C hardwares/spacemit/k3/system/libs/kuda test

# 3. 编译 GGUF 大模型推理程序 llm
make -C projects/llm/bin/llm HW=k3 ARCH=riscv

# 4. 可选：打包 ext3 rootfs 镜像（如需指定工具路径可设置 MKE2FS / E2FSCK）
hardwares/spacemit/k3/tools/pack_rootfs.sh
```

主要构建产物位于 `system/build_riscv/k3/`：
- 静态库：`lib/libk3ai.a`、`lib/libkuda.a`、`lib/libkudabsp.a`
- 板端校验程序：`rootfs/bin/k3_rvk_check`
- 推理程序：`projects/llm/bin/llm/build/llm`（可安装或复制到目标根文件系统的 `/bin/llm`）

---

## 3. 使用 `kudacc` 将 CUDA 算子编译为 RISC-V

### 3.1 构建主机端编译器

```bash
make -C projects/kudacc all
```

生成 `projects/kudacc/bin/kudacc`（驱动、前端与 C/RVV 代码生成器）和 `projects/kudacc/bin/kudacc-rv`（RV64 PIC 编译/链接与 `.rvk` 打包后端）。

### 3.2 编译 `.cu` 源文件生成 `.kfatbin`

针对 SpacemiT K3（启用 VLEN=1024、Zvfh、Zicbop 与 IME2 量化矩阵加速）：

```bash
./projects/kudacc/bin/kudacc \
    --target spacemit.k3 \
    -o ops_rv.kfatbin \
    projects/kuda/scripts/ops_all.cu
```

常用编译选项：

| 选项 | 作用 |
| --- | --- |
| `--target spacemit.k3` | 目标为 SpacemiT K3 A100（启用 VLEN=1024 + Zicbop + IME2 自动向量化/矩阵化） |
| `--target riscv64` | 通用标准 RV64GCV（零厂商私有扩展，可运行于任意 RVV 1.0 芯片或 QEMU） |
| `--strict-fp32` | 严格 IEEE-754 FP32 数学库路径（关闭快速近似，透传至精确 libm） |
| `--trace-passes` | 输出每个 kernel 命中的优化 Pass（`grid_unroll_jam` / `IME2` / `SPMD` 等）及拒绝原因 |
| `-o <file>.rvk --rvk` | 直接输出单架构 `.rvk` PIC 镜像 |

也可通过 K3 KUDA Makefile 一键构建 `k3_rvk_check` 与 `rootfs/lib/kuda/ops_rv.kfatbin`：

```bash
make -C hardwares/spacemit/k3/system/libs/kuda rvk
```

### 3.3 无开发板：主机单测与 QEMU 全量回归

在没有实体开发板时，可在主机完成前端单测、Pass 命中与 Soundness CI 检查以及 QEMU RV64+RVV 双 VLEN（1024 / 256）正确性回归：

```bash
# 前端 / 作用域 / GLSL / 打包单测 + Pass 命中与 Soundness CI 断言
make -C projects/kudacc test check-passes

# QEMU 全量算子验证（内置算子 + 自定义 CUDA 算子，覆盖 VLEN=1024 与 VLEN=256）
make -C projects/kudacc check-rv
```

---

## 4. 部署与上板运行

将构建得到的内核、rootfs（或二进制、`ops_rv.kfatbin` 与 GGUF 模型）部署到目标板。具体引导方式（SD/eMMC、TFTP/PXE 或 Type-C fastboot）取决于板卡固件配置，可参考 [K3 硬件调试流程](K3_HW_DEBUG_FLOW.zh.md)。

### 4.1 可选：通过网络挂载 NFS 与 SSH 调试

若在开发阶段希望通过网络加载较大的 GGUF 模型与测试程序，可在 EwokOS 串口终端中启用网络、挂载 NFS 并启动 SSH：

```sh
# 获取 IP 并查看网卡状态
/bin/ipconfig
/bin/devcmd /dev/eth0 status

# 挂载远端 NFS 目录（请替换为实际的服务器地址、导出路径与挂载点）
/bin/ipcserv /drivers/nfsfsd <MOUNT_DIR> <NFS_SERVER_IP>:<NFS_EXPORT>

# 按需启动 SSH 服务（若系统未自启）
/bin/bgrun /sbin/sshd <SSH_PORT>
```

随后可从开发主机通过 `ssh -p <SSH_PORT> <USER>@<BOARD_IP>` 登录执行命令。

---

## 5. 板端算子验证与 LLM 推理

以下示例使用 `<BIN_DIR>`（如 `/bin` 或挂载目录）、`<FATBIN_DIR>`（如 `/lib/kuda` 或挂载目录）与 `<MODEL_PATH>` 表示目标板上的实际文件路径。

### 5.1 运行 `k3_rvk_check` 算子校验与微基准

```sh
# 默认路径校验（未传参时默认加载 /lib/kuda/ops_rv.kfatbin）
<BIN_DIR>/k3_rvk_check <FATBIN_DIR>/ops_rv.kfatbin

# 同时验证自定义 CUDA 算子集（将 custom_rv.kfatbin 作为第 2 参数）
<BIN_DIR>/k3_rvk_check <FATBIN_DIR>/ops_rv.kfatbin <FATBIN_DIR>/custom_rv.kfatbin

# 纯编译模式验证（关闭手写量化快路径，全部执行 kudacc 编译产物）
export K3_RVK_FAST_QUANT=0
<BIN_DIR>/k3_rvk_check <FATBIN_DIR>/ops_rv.kfatbin <FATBIN_DIR>/custom_rv.kfatbin
```

通过后会输出各算子的数值误差对比以及 8× A100 微基准吞吐结果，并以 `K3_RVK_CHECK_ALL_PASSED` 结束。

### 5.2 运行 GGUF 大模型推理

```sh
# 单次文本生成（将 <MODEL_PATH> 替换为板端 GGUF 模型路径）
<BIN_DIR>/llm --gen <MODEL_PATH> \
    --cubin <FATBIN_DIR>/ops_rv.kfatbin \
    --prompt "Explain RISC-V vector extension in two sentences." \
    --tokens 64 --temp 0

# Prefill / Decode 吞吐基准测试
<BIN_DIR>/llm --bench <MODEL_PATH> \
    --cubin <FATBIN_DIR>/ops_rv.kfatbin \
    --pp 64 --tg 32
```

如需强制全部算子都走 `kudacc` 编译产物（用于对比手写算子与纯编译路径），可在运行 `llm` 前设置 `export K3_KUDA_FORCE_COMPILED=1`。

### 5.3 常用运行时环境变量

| 环境变量 | 默认值 | 说明 |
| --- | --- | --- |
| `K3_KUDA_THREADS` | `8` | A100 工作线程数（绑定至 hart 8..15） |
| `K3_KUDA_FORCE_COMPILED` | `0` | 设为 `1` 时强制所有算子走 `kudacc` 编译产物（`k3_rvk_check` 自动开启） |
| `K3_RVK_FAST_QUANT` | `1` | `1` 允许量化快路径；`0` 强制量化算子纯走 `kudacc` 生成的 RVK 代码 |
| `K3_RVK_TCM` | `1` | 设为 `0` 时禁用 A100 TCM，全部回退普通 DRAM（用于 A/B 对比调试） |
| `K3_RVK_TILE_MAX_MB` | `256` | IME2 权重 Tile Cache 最大内存配额（MiB） |

---

## 6. 常见问题排查

1. **EwokOS Shell 参数引号**
   EwokOS 内置 shell 不会剥离单引号 `'...'`，传递包含空格的 `--prompt` 参数时请使用双引号 `"..."`。
2. **使用 NFS 替换文件时的目录缓存**
   若通过 `nfsfsd` 挂载共享目录，覆盖同名大文件（如二进制或 `.kfatbin`）后客户端可能仍缓存旧的目录项或文件大小。更新测试文件时建议放入新建子目录，或重新挂载 NFS。
3. **ABI v5（`hw_caps`）配套部署**
   新版 `kudacc` 生成的 `.kfatbin` 通过 `rvk_rt_ctx.hw_caps`（ABI v5）探测 IME2 能力，需与同步编译的 `libkudabsp` 配套使用。若与旧版 `libkudabsp` 混用，程序会自动安全回退至标准 RVV 路径，但不会启用 IME2 加速。
4. **排查自定义 CUDA 算子优化路径**
   在开发机编译时加上 `--trace-passes`，即可查看每个 kernel 命中的优化 Pass 与回退原因：
   ```bash
   ./projects/kudacc/bin/kudacc --target spacemit.k3 --trace-passes -o test.kfatbin my_kernel.cu
   ```
