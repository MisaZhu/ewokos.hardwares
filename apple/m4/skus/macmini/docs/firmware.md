# Apple M4（Mac16,10 / J773g）固件获取

WiFi、蓝牙与 AVD 固件文件体积较大且包含版权/设备个体校准数据，不纳入 git。`firmware/` 目录由 `.gitignore` 忽略，需要在本机按本文准备。构建 `system` 时会把：

- `firmware/brcm/*` 安装到 rootfs 的 `/etc/firmware/brcm/`
- `firmware/apple/avd-fw-v5-t1.bin` 安装到 `/usr/lib/firmware/apple/`

缺少 firmware 时 `make -C hardwares/apple/m4/skus/macmini desktop` 会直接报错并提示本文。

## 目录结构

```text
hardwares/apple/m4/firmware/macmini/
├── apple/
│   └── avd-fw-v5-t1.bin
└── brcm/
    ├── brcmfmac4388c2-pcie.apple,sakhalin.bin
    ├── brcmfmac4388c2-pcie.apple,sakhalin.sig
    ├── brcmfmac4388c2-pcie.apple,sakhalin.clm_blob
    ├── brcmfmac4388c2-pcie.apple,sakhalin.txcap_blob
    ├── brcmfmac4388c2-pcie.txt
    ├── brcmbt4388c2-apple,sakhalin-a.bin
    ├── brcmbt4388c2-apple,sakhalin-a.ptb
    └── brcmbt4388c2-btbf-cal.bin
```

## 1. Wi-Fi 通用固件（从 macOS 恢复映像）

以下文件对同型号 Mac mini（J773g / BCM4388C2，AMKOR 模块）通用，来自 macOS 恢复/安装映像（Release Recovery）的 Wi-Fi 驱动固件目录。将 `$REC` 设为挂载后的恢复映像根目录：

```bash
SRC="$REC/System/Library/DriverExtensions/com.apple.DriverKit-AppleBCMWLAN.dext/Firmware/C-4388__s-C2"
# 旧版目录布局可能是：
# SRC="$REC/usr/share/firmware/wifi/C-4388__s-C2"

mkdir -p hardwares/apple/m4/firmware/macmini/brcm

cp "$SRC/sakhalin.trx" \
  hardwares/apple/m4/firmware/macmini/brcm/brcmfmac4388c2-pcie.apple,sakhalin.bin
cp "$SRC/sakhalin.sig" \
  hardwares/apple/m4/firmware/macmini/brcm/brcmfmac4388c2-pcie.apple,sakhalin.sig
cp "$SRC/sakhalin.clmb" \
  hardwares/apple/m4/firmware/macmini/brcm/brcmfmac4388c2-pcie.apple,sakhalin.clm_blob
cp "$SRC/sakhalin.txcb" \
  hardwares/apple/m4/firmware/macmini/brcm/brcmfmac4388c2-pcie.apple,sakhalin.txcap_blob
cp "$SRC/P-sakhalin-X0_M-WLMT_V-u__m-4.9.txt" \
  hardwares/apple/m4/firmware/macmini/brcm/brcmfmac4388c2-pcie.txt
```

若恢复映像中目录名不同，可在 `$REC` 下搜索 `sakhalin.trx` 与 `P-sakhalin-X0_M-WLMT_V-u__m-4.9.txt`，使用同目录下的 `.sig`、`.clmb`、`.txcb`。

## 2. 蓝牙通用固件（从 macOS 恢复映像）

来自恢复映像的 `usr/share/firmware/bluetooth/`。本基线使用 AMKOR 模块，对应仓库名中的 `-a` 后缀；不要选 `_DEV`、`USI` 或其他板型文件：

```bash
BLU="$REC/usr/share/firmware/bluetooth"
ls "$BLU" | grep -Ei '4388.*PCIE.*Sakhalin.*AMKOR'

cp "$BLU/<匹配的 BCM4388C2 PCIE macOS Sakhalin AMKOR 文件名>.bin" \
  hardwares/apple/m4/firmware/macmini/brcm/brcmbt4388c2-apple,sakhalin-a.bin
cp "$BLU/<匹配的 BCM4388C2 PCIE macOS Sakhalin AMKOR 文件名>.ptb" \
  hardwares/apple/m4/firmware/macmini/brcm/brcmbt4388c2-apple,sakhalin-a.ptb
```

## 3. 蓝牙 BTBF 校准（必须从目标机自己的 macOS FactoryData 提取）

`brcmbt4388c2-btbf-cal.bin` 是每台机器独立的射频校准（BTBF），不能跨机复制。目标机启动过 macOS 时，挂载的硬件卷中有 FactoryData：

```text
/System/Volumes/Hardware/FactoryData/System/Library/Caches/com.apple.factorydata/BWCl-sakhalin-4388-C2-*
```

选择文件名后缀与目标机 ECID 对应的 `BWCl-sakhalin-4388-C2-*`。在 macOS 上可用如下脚本提取 `BTBF` 记录（依赖 Python 3，不需要额外包）；脚本会校验 `BLOB` 头和长度并写出 `brcmbt4388c2-btbf-cal.bin`：

```python
#!/usr/bin/env python3
import sys
from pathlib import Path

def read_tag(data, pos):
    first = data[pos]
    pos += 1
    constructed = bool(first & 0x20)
    num = first & 0x1f
    if num != 0x1f:
        return constructed, num, pos
    num = 0
    for i in range(5):
        o = data[pos]
        pos += 1
        num = (num << 7) | (o & 0x7f)
        if not (o & 0x80):
            break
    return constructed, num, pos

def parse(data):
    out = []
    pos = 0
    while pos < len(data):
        constructed, num, pos = read_tag(data, pos)
        length = data[pos]
        pos += 1
        if length & 0x80:
            n = length & 0x7f
            length = int.from_bytes(data[pos:pos + n], "big")
            pos += n
        val = data[pos:pos + length]
        pos += length
        out.append((constructed, num, val))
    return out

def extract_btbf(path):
    nodes = parse(path.read_bytes())
    assert len(nodes) == 1 and nodes[0][0] and nodes[0][1] == 0x10
    outer = parse(nodes[0][2])
    assert outer[0][2] == b"IMG4" and outer[1][0] and outer[1][1] == 0x10
    payload = parse(outer[1][2])
    assert payload[0][2] == b"IM4P" and payload[1][2] == b"BWCl" and payload[3][1] == 4
    records = parse(payload[3][2])
    assert len(records) == 1 and records[0][1] == 0x10
    want = int.from_bytes(b"BTBF", "little")
    matches = []

    def visit(items, depth=0):
        assert depth <= 8
        for constructed, num, val in items:
            if not constructed:
                continue
            ch = parse(val)
            if (num == 0x10 and ch and ch[0][1] == 2 and ch[0][2] and
                    not (ch[0][2][0] & 0x80) and len(ch[0][2]) <= 8 and
                    int.from_bytes(ch[0][2], "big") == want):
                assert len(ch) == 3 and not ch[1][0] and ch[2][1] == 4
                blob = ch[2][2]
                assert 4 <= len(blob) <= 32768 and blob.startswith(b"BLOB")
                matches.append(blob)
            else:
                visit(ch, depth + 1)

    visit(parse(records[0][2]))
    assert len(matches) == 1
    return matches[0]

if __name__ == "__main__":
    src = Path(sys.argv[1])
    dst = Path(sys.argv[2]) if len(sys.argv) > 2 else Path(
        "hardwares/apple/m4/firmware/macmini/brcm/brcmbt4388c2-btbf-cal.bin")
    blob = extract_btbf(src)
    dst.parent.mkdir(parents=True, exist_ok=True)
    dst.write_bytes(blob)
    print(f"wrote {dst} ({len(blob)} bytes)")
```

使用：

```bash
python3 extract_btbf.py \
  "/System/Volumes/Hardware/FactoryData/System/Library/Caches/com.apple.factorydata/BWCl-sakhalin-4388-C2-<ECID>" \
  hardwares/apple/m4/firmware/macmini/brcm/brcmbt4388c2-btbf-cal.bin
```

## 4. AVD 视频解码固件

`avd-fw-v5-t1.bin` 来自开源项目 `AsahiLinux/avd-fw`，按如下方式构建（需要 `meson` 与交叉编译器配置 `llvm.ini`；基线使用的版本为 `v0.2.1`，启用 H.264/H.265/AV1/VP9）：

```bash
git clone https://github.com/AsahiLinux/avd-fw
cd avd-fw
git checkout v0.2.1
meson setup build --cross-file=llvm.ini -Dvideo-codecs=all
meson compile -C build
cp "$(find build -name avd-fw-v5-t1.bin | head -1)" \
  /path/to/ewokos/hardwares/apple/m4/firmware/macmini/apple/avd-fw-v5-t1.bin
```

## 5. 校验与重建 rootfs

通用固件的校验值（同一版本镜像应一致；BTBF 因机器而异，仅校验 `BLOB` 头和长度）：

```bash
shasum -a 256 hardwares/apple/m4/firmware/macmini/brcm/* hardwares/apple/m4/firmware/macmini/apple/*
```

参考校验值：

- `brcmfmac4388c2-pcie.apple,sakhalin.bin`：`11e0b21d877e132cf0005a29400113594553686061fdc2ea674b17ffb4d8366e`
- `brcmfmac4388c2-pcie.apple,sakhalin.sig`：`16a460480579307e5c7fcb1128149651cf0495fc844b418c9e57398ea797e6d5`
- `brcmfmac4388c2-pcie.apple,sakhalin.clm_blob`：`915b1486cb376f92f4a1fce119e88925a3b072788701ae5f7746aec3a14da8fd`
- `brcmfmac4388c2-pcie.apple,sakhalin.txcap_blob`：`59843e4d554968318e44715d07c5f2fa2eef687f05bb6bed99b1758ef58b3283`
- `brcmfmac4388c2-pcie.txt`：`395ebc6465ef4c69f93cbee5ad2be45ac05c0a68c34b53c700809e5e046a71c5`
- `brcmbt4388c2-apple,sakhalin-a.bin`：`fc1061aa3964465e68bdf6e83578b512b74c0d7053f98bfbc0fe9c8de839ea69`
- `brcmbt4388c2-apple,sakhalin-a.ptb`：`3863f3682fef22fd022009484d20df0030820929d473b036708d1441dbee5179`
- `avd-fw-v5-t1.bin`：`d715a1fdb81e5fa599aac50e4784a1ad477547cad4bf3d7a060f85ba44177329`

重新构建 rootfs：

```bash
make -C hardwares/apple/m4/skus/macmini desktop -j1
```

验证固件已经进入 rootfs 树：

```bash
ls -l hardwares/apple/m4/skus/macmini/build_aarch64/etc/firmware/brcm/
ls -l hardwares/apple/m4/skus/macmini/build_aarch64/usr/lib/firmware/apple/avd-fw-v5-t1.bin
```

> Wi-Fi 联网凭据仍由目标 rootfs 的 `/etc/wlan/network.json` 配置，仓库中保持空模板；固件获取不包含任何 Wi-Fi 账号或密码。
