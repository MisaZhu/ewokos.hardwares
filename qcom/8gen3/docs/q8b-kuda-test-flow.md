# Q8B KUDA PXE 部署与算子测试流程

本文记录 Radxa Dragon Q8B / Adreno 690 上 KUDA GLSL compute 算子的 PXE 部署和测试流程。

原则：只写 TFTP 中的临时测试载荷，不写 SD/UFS，不修改持久启动项；先验证数值，再采用性能数据；候选出现正确性或稳定性回归时，回退到最近已验证版本。

## 1. 路径与前置条件

```sh
ROOT=/Users/tony/work/ewokos
MACHINE=$ROOT/machines/qcom/8gen3
KUDA=$MACHINE/system/libs/kuda
TFTP=/Users/tony/work/pxe/pxe/tftp
IMAGE=/tmp/q8b-kuda-candidate.q8b
PROFILE=/tmp/q8b-kuda-candidate.rd
MCP=/tmp/board_mcp_call.py
```

前置条件：

- MCP 板卡服务监听 `127.0.0.1:8899`，`/tmp/board_mcp_call.py` 可调用其工具。
- PXE 网口为 `en7`，主机地址 `192.168.8.1`，板卡地址 `192.168.8.10`。
- PXE 引导文件为 `qcom8gen3/BOOTAA64.EFI`。
- TFTP 中已有匹配的内核 `8gen3/KERNEL.BIN`。
- Q8B 串口为 `/dev/cu.usbserial-0035E5950`，不要与同环境其他板卡的串口混用。
- 修改 KUDA C 或测试程序时，AArch64 交叉编译环境已经按仓库要求配置。

## 2. 构建测试产物

### 2.1 仅修改 GLSL shader

使用 host compiler 生成新的 `ops.q8b`：

```sh
make -C "$KUDA" -f tools/Makefile.host image \
  OUT=/tmp/q8b-kuda-host \
  IMAGE="$IMAGE" \
  HOST_CC=clang HOST_CXX=clang++
```

若当前工作树因并行 WIP 出现 `glcpp-parse.c` parser 宏缺失，可沿用本机的 `/tmp/q8b-kuda-host-cc` 包装器：

```sh
make -C "$KUDA" -f tools/Makefile.host image \
  OUT=/tmp/q8b-kuda-host \
  IMAGE="$IMAGE" \
  HOST_CC=/tmp/q8b-kuda-host-cc HOST_CXX=clang++
```

检查生成日志：

- 每个 kernel 均编译成功，没有 GLSL/NIR/ir3 错误。
- kernel 数量、`local_size`、SSBO 和 uniform 数量符合预期。
- 输出路径是本轮的 `$IMAGE`，不是旧的默认镜像。

### 2.2 修改 KUDA C 或测试程序

```sh
make -C "$MACHINE/system/libs" kuda HW=8gen3 ARCH=aarch64
make -C "$MACHINE/system" final
```

`final` 将 `system/build_aarch64/8gen3/rootfs` 的产物复制到 `machines/qcom/8gen3/system/build_aarch64`，然后删除 staging rootfs；最终目录中的其他文件保留。

若还要使用自定义 shader 镜像，在 `final` 之后复制 `$IMAGE`，覆盖最终目录中的默认 `ops.q8b`。

## 3. 准备自动测试 profile

将以下内容保存为 `$PROFILE`：

```rd
@/bin/ipcserv /drivers/timerd
@/bin/ipcserv /drivers/ramfsd            /tmp
@/bin/ipcserv /drivers/8gen3/uartd        /dev/tty0
@set_stdio /dev/tty0
@export ADRENO_ENABLE=1
@export KUDA_GEMV_WARPS 128
@/bin/ipcserv /drivers/8gen3/g2dd        /dev/g2d
@cd /tmp
@/bin/kuda_vec_add /lib/kuda/ops.q8b
@/bin/sleep 1
@/bin/devcmd /dev/g2d submit profile 1
@/bin/devcmd /dev/g2d submit reset
@/bin/devcmd /dev/g2d stat reset
@/bin/kuda_vec_add /lib/kuda/ops.q8b --bench
@/bin/devcmd /dev/g2d submit
@/bin/devcmd /dev/g2d stat
@/bin/devcmd /dev/g2d submit profile 0
```

该 profile 分为两段：

- 第一段执行完整正确性测试。
- 第二段清空 g2d 统计后执行带宽基准。
- `KUDA_GEMV_WARPS` 显式固定为 128；做 warp cap 对比时，A/B 两侧只修改该值并记录。
- 使用固定 profile 自动执行，避免交互串口长命令丢字符。

## 4. 打包与部署

### 4.1 备份当前载荷

```sh
cp -p "$TFTP/8gen3/INITRAMFS.IMG" /tmp/q8b-kuda-previous-initramfs.img
cp -p "$MACHINE/system/build_aarch64/lib/kuda/ops.q8b" \
  /tmp/q8b-kuda-previous-ops.q8b
```

### 4.2 打包 self-root initramfs

```sh
cp -p "$IMAGE" "$MACHINE/system/build_aarch64/lib/kuda/ops.q8b"
make -C "$MACHINE/efi" \
  KUDA_TEST=1 KUDA_RAMFS_SOURCE="$PROFILE" initramfs
```

生成文件：

```text
machines/qcom/8gen3/efi/initramfs-kuda.img
```

`KUDA_TEST=1` 会打入 g2dd、固件、`kuda_vec_add` 和 `/lib/kuda/ops.q8b`，并设置 `rootfs=self`，因此测试不依赖板卡持久 rootfs。

### 4.3 部署到 TFTP 并校验

```sh
cp -p "$MACHINE/efi/initramfs-kuda.img" "$TFTP/8gen3/INITRAMFS.IMG"
shasum -a 256 \
  "$MACHINE/efi/initramfs-kuda.img" \
  "$TFTP/8gen3/INITRAMFS.IMG"
```

两个 SHA-256 必须一致。该操作只覆盖 PXE/TFTP 测试载荷，不写板卡持久介质。

## 5. PXE 启动与日志读取

检查 PXE 和串口状态：

```sh
python3 "$MCP" pxe_status
python3 "$MCP" serial_log '{"action":"status"}'
```

需要恢复串口监控时：

```sh
python3 "$MCP" serial_log \
  '{"action":"start","device":"/dev/cu.usbserial-0035E5950"}'
```

确认 TFTP 根目录、网口和引导文件正确后，通过已授权接口复位：

```sh
python3 "$MCP" board_reboot
```

读取启动和测试日志：

```sh
python3 "$MCP" serial_log '{"action":"read","lines":160}'
```

按时间段提取：

```sh
python3 "$MCP" serial_log \
  '{"action":"read","since":"2026-11-30 18:37:00","lines":300}'
```

正常顺序为：UEFI 从 TFTP 读取内核和 initramfs，EwokOS 启动，g2dd probe 成功，随后自动执行正确性测试和 `--bench`。

## 6. 正确性判定

只有全部通过后，才能采用性能数据。

### 6.1 基础与量化算子

检查：

- vec_add 非对齐 offset、GEMV 输入/输出 offset、rmsnorm、rope 和 eltwise 链均通过。
- Q4_K 覆盖小 N、奇数 N、大 N，以及 K=256/2048/5632/8192/8448 等代表形状。
- Q6_K 覆盖小 N、奇数 N、大 N 和尾部非 4B 对齐情况。
- Q4_K/Q6_K 的 `nb=32` 快路径与 `nb=33` 回退边界均通过。
- 输出没有 `mismatch`、`invalid image`、提交超时或异常终止。
- 最终出现 `Q8B KUDA vec_add PASS`。
- g2d 统计中 `err=0`、`spin_fail=0`。

Q6_K block 为 210B。新增测试分配权重缓冲时使用：

```c
kuMemAlloc(&dw, (wn + 3) & ~3u)
```

避免非 pooled SSBO 描述符按 4B 对齐后，末尾 half 的 32 位读取越界。

量化参考使用独立 double 累加。不能只与旧浮点归约顺序比较；当前 block8 测试容差为：

```c
1e-4f * (1.0f + fabs(ref[i]))
```

若改变数据映射或归约顺序，应先分析真实误差，不能为让测试通过而持续放宽容差。

### 6.2 Attention

普通和 softcap=20 均需覆盖：

- chained=0/1 和输入/输出 offset。
- `plen=64`：常规短上下文。
- `plen=2048`：shared score cache 上限。
- `plen=2049`：标量回退路径。

最后检查 `qk incremental norm/rope/attention`，确认增量链未回归。

## 7. 带宽基准与候选比较

`kuda_vec_add --bench` 覆盖：

- vec_add 和大形状 F32 GEMV，作为本机实测带宽参照。
- Q4_K/Q6_K 典型大矩阵和边界形状。

记录每个形状的 `ms/iter` 和 `GB/s`。这些是当前实现的实测参照，不是硬件理论峰值；不能仅凭 vec_add 或 F32 GEMV 就宣称量化算子已接近理论性能。

候选比较规则：

1. 正确性全部通过后，才读取带宽数据。
2. A/B 使用相同测试顺序、迭代次数和 `KUDA_GEMV_WARPS`。
3. 小差异需要重复测量，多轮结果先平均再比较，不能把噪声当作收益。
4. 出现正确性错误、提交超时或稳定性回归时，回退对应改动，其速度数据无效。
5. 报告中的数据标注“已测”；源码推导或预期收益标注“推断”。

## 8. 故障恢复

### 8.1 PXE 未启动

检查：

```sh
python3 "$MCP" pxe_status
python3 "$MCP" eud_hw_status
```

确认：

- PXE 引擎运行，网口为 `en7`，地址为 `192.168.8.1`。
- 引导文件为 `qcom8gen3/BOOTAA64.EFI`。
- TFTP 中存在 `8gen3/KERNEL.BIN` 和本轮 `8gen3/INITRAMFS.IMG`。
- EUD 在位时可再次调用 `board_reboot`。
- 暖复位出现 DHCPOFFER 后无 ACK，或 EUD/串口长期不恢复时，断电约 10 秒后重新上电。

### 8.2 串口无输出

依次检查：

1. `serial-cache.log` 的修改时间是否仍更新。
2. 当前设备是否为 Q8B 的 `usbserial-0035E5950`。
3. 重启串口监控，缓存会保留：

   ```sh
   python3 "$MCP" serial_log '{"action":"stop"}'
   python3 "$MCP" serial_log \
     '{"action":"start","device":"/dev/cu.usbserial-0035E5950"}'
   ```

4. 检查 EUD 是否重新枚举，再决定远程复位或冷启动。

未恢复真实串口输出前，不继续给出测试结论。

### 8.3 `invalid image` 或 kernel 加载失败

- 检查 generator 中参数大小、pointer ordinal、scalar ordinal 和 SSBO 数量。
- 检查 `ADRENO_PROG_VERSION`、KUDA image version 与 daemon/compiler 是否匹配。
- 确认实际加载的是 initramfs 内 `/lib/kuda/ops.q8b`，不是旧构建目录中的镜像。
- 临时诊断完成后删除诊断代码，再生成最终候选。

## 9. 回退与清理

保留最近已验证的 `ops.q8b`、initramfs 和源码 patch。候选失败时恢复对应文件，并重新打包、校验 TFTP 载荷。

恢复旧 PXE 镜像：

```sh
cp -p /tmp/q8b-kuda-previous-initramfs.img "$TFTP/8gen3/INITRAMFS.IMG"
shasum -a 256 /tmp/q8b-kuda-previous-initramfs.img \
  "$TFTP/8gen3/INITRAMFS.IMG"
```

结束测试时：

- 不自行 commit。
- 恢复 TFTP 到使用前状态，或明确保留指定候选供下一轮使用。
- 串口监控是共享常驻工具，确认没有其他会话使用后再决定是否停止。
- 汇总实际修改文件、已测结果、未测项和当前最佳可回退版本。

## 10. 提交模式与开关

KUDA 的一次 launch 经 g2dclient IPC 到 g2dd，再由 `bsp_cl` 提交到 GPU ring。8gen3 的 `bsp_cl.h` 定义了 `BSP_CL_DEFERRED`，提交有三种模式：

| 模式 | 开关 | 行为 |
|---|---|---|
| 批量 + 延迟回收（默认） | 无 | 不超过 128 个 workgroup 的 launch 先暂存在客户端，随下一个大 launch 或下一个同步点一次 IPC 发出（`G2D_DEV_CNTL_CL_BATCH`，每批最多 8 个，uniform 内联）；launch 敲门铃即返回 |
| 仅延迟回收 | `KUDA_Q8B_BATCH=0` | 每个 launch 一次 IPC，敲门铃即返回，由后续提交或 `g2d_cl_finish()` 回收 |
| 同步 | `KUDA_Q8B_SYNC=1` | 每个 launch 等到 GPU 完成才返回（A/B 与排错用） |

要点：

- 暂存的小 launch 要等到下一个大 launch 或同步点才发出；它们与前后 launch 的相对顺序保持不变。同步点包括上下文/stream/event 同步、主机与设备间的 memcpy 和 memset、释放设备内存、卸载模块、销毁上下文。
- 三种模式都必须通过完整自检；改动 backend、g2dclient、g2dd 或 ring 之后三种模式各跑一遍，默认模式再加跑 `submit chain 0` 和 `submit queue 0`。
- 延迟回收的等待先忙等再睡眠。忙等次数用 `devcmd /dev/g2d submit clbusy <n>` 调整，默认 `RING_DEFER_BUSY_TRIES`（1000000）。忙等不足时等待落到 1024 Hz 的系统节拍上，耗时被量化到约 1 ms 的整数倍；出现这种台阶状的 bench 值时先查这一项，量化的数值不能用于比较。
- 一个 KUDA 镜像的 kernel 数不能超过 `ADRENO_3D_MAX_PROGS`（64）。
- 同一批次的 launch 在驱动里串进同一次 ring 提交（一个门铃、一个 fence），并且在上一次提交还在执行时就开始构建，除非上一次提交里有同一个 kernel。同一个 kernel 在一条链里只出现一次，重复时先把前面的发出去。`devcmd /dev/g2d submit chain <n>` 切换：0 每个 launch 单独提交且等上一个完成后再构建，1 串联（默认），2 串联且链内后续 launch 不再清缓存（与 1 测不出差别）。llm 实测 chain 1 比 chain 0 快约 1.4%。
- 延迟提交时如果上一次提交还没回收，ring 先把新的一次写进第二个暂存 IB 并敲门铃，再等上一次完成；返回时仍然最多只有一次提交未回收。`devcmd /dev/g2d submit queue <0|1>` 切换（默认 1）。llm 实测 queue 1 比 queue 0 快约 1.1%；小算子 bench 每次都同步，测不出差别。

## 11. GEMV 生成器

Q4_K/Q6_K 的四个 GEMV shader 由 `tools/gen_gemv.py` 生成，不要手改：

```sh
cd "$KUDA"
python3 tools/gen_gemv.py q4k  1 4 shaders/q4k_gemv.comp  2
python3 tools/gen_gemv.py q4k3 1 8 shaders/q4k_gemv3.comp 1
python3 tools/gen_gemv.py q6k  1 4 shaders/q6k_gemv.comp  4
python3 tools/gen_gemv.py q6k3 1 4 shaders/q6k_gemv3.comp 4
```

参数依次为每 lane 的权重字数 W、每个 lane 组的行数 R、输出文件、K-split 段数 S。含义：

- 一个 workgroup 有 64 个 lane，按 lane 组划分（Q4_K 每组 32/W 个 lane，Q6_K 每组 16/W 个）。
- K-split：S 个 lane 组处理相同的行，各负责该行一段块。它缩短单个 wave 的循环长度，降低每次 launch 的固定耗时。
- shader 中的 `// q8b_rows_per_group <n>` 注释由生成器写出，`tools/generate.c` 读取后记入镜像，backend 据此计算 workgroup 数。
- 行内求和分级进行：每个 lane 先求部分和，再每个 lane 组一个 lane 求和，S>1 时再跨段求和。
- Q4_K 的块头（scale/min）不由每个 lane 各自解码：每 `Q4_CHUNK`（2）个块为一段，每个 lane 解码一个（行、块、子块对）的头，把 4 个乘积写入 shared 内存，共用该子块对的 8 个 lane 再读回。Q4_K 只支持 W=1。
- 编译结果对源码写法敏感：等价的源码改写可能让寄存器数在 12 和 16 之间变化，生成后用反汇编日志核对寄存器数和 `max_waves`，并以板测为准。
- `Q8B_ALIAS=1` 生成缓存驻留探针（所有行读前 16 行的权重），用来分离内存带宽与指令开销；`Q8B_NO_RPG=1` 去掉行数标记，由 bench 自行指定 workgroup 数。这两种镜像只用于测量，数值自检不适用。

改 W/R/S 后必须重新对拍并用 `KUDA_BENCH_FILTER=scan` 扫描各形状；`scan` 只测单权重 shader，融合版要用 `KUDA_BENCH_FILTER=k3_`（输出单位是 GB/s），两者分开看。同一启动内 A/B，候选镜像放 NFS，用 `kuda_vec_add /mnt/nfs/ops-<tag>.q8b --bench` 逐个加载。

## 12. shader 性能经验（Adreno 690，已测）

- 一个 wave 对全部 lane 逐条指令执行。只有一个 lane 做事的长串行循环（例如 `if (lane == 0u)` 里对 64 项求和）会让整个 wave 陪跑，应改成分级归约。
- 每 lane 处理更多权重字（W=2/4）会抬高寄存器数（12 升到 16–32），实测全部更慢。
- R 和 S 要分单权重、融合两种 shader 各测：Q4_K 单权重 4 行分 2 段最好，融合版 8 行不分段更好（gate/up 40.7 → 42.9 GB/s，q/k/v 35.2 → 36.2）；R=1/2/6 和融合版 16 行都更慢。Q6_K 单权重 4 行分 4 段最好，融合版同结构但把分段边界提到 pass 循环外快得多（q/k/v 30.8 → 37.6 GB/s），单权重照做反而更慢。
- Q6_K 每 pass 的行偏移用一次乘法加增量（`min(ob + r * U, last * U)`）比每行两次乘法快约 1%；Q4_K 照做反而慢约 2%，不要照搬。y 写回只有一个 lane 组的前 R 个 lane 有份，写成 `if` 比写成循环略快。
- 手工把循环不变量（分段边界、x 起点）提到 pass 循环外，只有融合 Q6_K 有收益；Q4_K 这样做会让块内循环变长、变慢。
- 把 `mul + add` 合成 `mad` 实测没有收益；减少 `?:`（sel）有收益。
- 小算子在 bench 里每次约 10 µs，其中 GPU 侧很少：把 dispatch 的各段状态重复发一遍都测不出增加，把 `CP_EXEC_CS` 重复一遍（等于多执行一次）vec_add 只多 0.8 µs、rmsnorm 多 6 µs、attention 多 9 µs。其余推断是 CPU 侧每个 launch 的处理和提交之间的空档（未直接测量），所以靠批量、串联和提前构建来压，而不是改 dispatch 的状态。
- Q4_K 头部表的段长取 2 最好；4 和 8 在 K=8192 的形状上更慢。
- Q4_K 的时间不是指令条数决定的：把每 pass 的 prologue 少写约 55 条槽（行偏移改增量）反而略慢。用只去掉某一类读取、数值不对的测量镜像分解 32768×2048（0.900 ms）：去掉权重读取省 25%，去掉 x 读取省 9%，去掉块头读取省 3%，去掉 shared 读取省 7%，四类全去掉仍要 0.427 ms（纯运算和 barrier）。把 min 项从内循环挪走最多只值 3%，不值得为它改结构。
- 小算子里 argmax（128256 项，约 67 µs）和 attention decode（plen=30，约 19 µs）都远超它们的数据量所需，是延迟受限而不是 lane 不够：argmax 每 lane 读 16 个而不是 8 个更慢，attention 把一个位置的点积分给 2/4 个 lane 也略慢。rmsnorm 去掉第二个 barrier（各 lane 冗余求和）或改成 32 lane 单 wave 都更慢。workgroup 线程数在 `kuda/src/image.c`、`bsp_cl.c`、`g2dd.c` 三处都限死 256（驱动本身允许 1024）；三处一起放宽后 512 线程的 argmax 只快 10%（约 0.03%/step），1024 线程更慢，不值得为此改共享驱动。
- 每次 dispatch 开头的 `CACHE_INVALIDATE` 不能省：只在连续同一 kernel 时去掉，小算子每次快 1.5–3 µs；对所有 dispatch 去掉时 `gemv+rms` 对拍失败，llm 端到端也没有变快。`WAIT_FOR_IDLE`、静态寄存器表、`SET_MARKER`、shader 预载逐项去掉都测不出差别。

## 13. 其他注意事项

- 同一启动内多次分配、释放 200 MB 以上的缓冲后，后续的大块分配可能失败（bench 缺行、日志出现 `alloc failed`）。需要大缓冲的 llm 和 `q6k_lm_head` 测试放在 profile 最前，一个启动内不要超过 3 次。
- macOS 文件系统不区分大小写，板端 NFS 查找区分大小写。NFS 上的镜像名不要与已有文件只差大小写，否则会覆盖旧文件，且板端报 `file not found`。
- 修改 `system/gui` 下的 g2dclient 或 g2dd 后，用下面的顺序重建，再把 staging 目录中的 `drivers/8gen3/g2dd`、`bin/llm`、`bin/kuda_vec_add` 复制到机器构建目录：g2dclient → `libs/bsp` → `libs/adreno` → g2dd → `libs/kuda` → `kuda_vec_add` → `projects/llm/bin/llm`。g2dd 与客户端必须同批部署，批量提交的协议只在两侧都更新后可用。
- `llm` 的端到端数据用固定提示和 `--temp 0 --tokens 16 --ignore-eos`，同时核对生成文本不变；`--prof` 给出分项耗时，但每个 launch 都会等待完成，其总速率不能与正常运行比较。
