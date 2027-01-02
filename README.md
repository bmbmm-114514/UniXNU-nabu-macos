等可以日用再人工写一下README（

# UniXNU-nabu-macos

**Xiaomi Pad 5（`nabu`，Qualcomm SM8150 / Snapdragon 860，ARMv8.2-A）** 原生 **macOS 27.3（`26C5035r`，XNU `12377.121.6`，`arm64e`，4KB 页）** 移植仓库，基于 [**UniXNU**](https://github.com/UniXNU/UniXNU) 构建。

> **状态概览（已真机验证至 `v72`）**：系统已在 Xiaomi Pad 5（`fd85b529`）上实现原生 macOS 27.3 桌面启动与多项核心外设驱动实测：**11.34 GiB 可用内存**、**SM8150 DPU 5.0 三缓冲 120.00 Hz 硬件 VBlank + 独立硬件光标层**、**Adreno 640 硬件 IRQ 与 A2D 270° 旋转直出扫描**、**`NativeAdrenoMetal` + Turnip OOM 回收（Safari 零黑块）**、**SM8150-AC Venus 硬件视频解码（H.264/HEVC → macOS 27.3 原生 `VideoToolbox`）**、**WCN3990 原生 Wi-Fi（VHT80 866 Mbps）**、**PM8150B USB-PD/PPS + LN8000 33W 快充**、**EL1 Patch-on-First-Trap 软件 PAC 加速（2.4× CPU 提速）**、**`FEAT_SHA3`/`FEAT_SHA512` 完整模拟与用户态 16 KB 对齐（Electron/Chromium/V8 应用可用）**、以及 **原生 10 指直触式多点触控屏**。

---

## 核心技术突破：ARMv8.2-A 纯软件 PAC 与 EL1 首次捕获补丁

Apple 原厂 macOS 27.3（`26C5035r`）内核与预链接 kext 均为 **`arm64e`** 架构，广泛使用 **ARMv8.3 `FEAT_PAuth`（指针认证，PAC）** 以及多项 ARMv8.3+ / 8.4+ / 8.5+ / SHA3 / `FEAT_JSCVT` 指令。而 SM8150（Kryo 485）属于 **ARMv8.2-A**，硬件上不具备 `FEAT_PAuth`。

本仓库在 [`patches/xnu-macos27/nabu-arm82-sw-pac.patch`](patches/xnu-macos27/nabu-arm82-sw-pac.patch) 与 [`patches/xnu-macos27/nabu-sw-pac-decoupled-text.patch`](patches/xnu-macos27/nabu-sw-pac-decoupled-text.patch) 中实现了纯 ARMv8.2-A 的 **Software PAC Trap-and-Emulate + EL1 Patch-on-First-Trap** 机制（`HAS_SOFT_PAC=1`、`HAS_NATIVE_PAC=0`）：

- **EL1 快速路径 + 异常捕获模拟**：在不修改 Apple 二进制镜像、不破坏代码签名的前提下，原样运行原厂 `arm64e` 预链接 kext；原厂 `com.apple.kec.corecrypto` 通过全部 **18/18 FIPS 自检（121 ms）**。
- **PAC 与延伸指令全覆盖**：涵盖 `PAC*`、`AUT*`、`XPAC*`、`PACGA` 等核心操作，并同步模拟 `EOR3`、`BCAX`、`DIT`、`SB`、`CNTVCTSS`/`CNTPCTSS`、`LDRAA`/`LDRAB`、`FEAT_JSCVT` 等指令与相关系统寄存器访问。
- **EL1 Patch-on-First-Trap 加速（`v58d` / `v60` / `v61c`）**：在 `cc_fips_test` FIPS POST 通过后，对 `dyld_shared_cache` 区间 `[0x180000000, 0x380000000)` 启用首次捕获即热补丁与 SMP 快速重试路径（保留 `XPACI`/`XPACD`），实测 **`kern.nabu_pac_patched=682,048`**，Shell 基准测试 **2.4× CPU 提速**，零代码签名错误（当前正在继续优化 `shared_region_pager` 4K/16K 代码签名交互，目标 `v64`）。

---

## 功能状态矩阵（真机实测 `fd85b529`）

| 子系统 | 状态 | 验证版本 | 关键实测指标 / 特性 |
| --- | --- | --- | --- |
| 内核与 SW-PAC | 已验证 | `v58d` / `v61c` | XNU `12377.121.6`（4KB 页），18/18 FIPS 自检，EL1 Patch-on-First-Trap（2.4× CPU 提速），解耦 `shared_region_pager` 零 SIGBUS |
| 内存管理 | 已验证 | `v60` / `v60b` / `v61c` | 高低位 outside-memory 双区回收 **+1.49 GiB**，总可用 **`11.34 GiB`（`12,175,015,936` B / 12 GB）**，Adreno 640 `pmap_valid_page()` 支持 |
| 显示（DPU 5.0） | 已验证 | `v54i` / `v56d` / `v59b` / `v61c` | 3 缓冲翻页，**120.00 Hz 硬件 VBlank IRQ**，Source-Split **独立硬件光标层（`DMA2`，120 Hz，0 underrun）**，macOS 27.3 `Slot 470/471` ABI 修复 |
| GPU（Adreno 640） | 已验证 | `v53b` / `v54i` / `v56d` / `v61c` | **硬件 IRQ（SPI 300）**，**32 个 GPU client slots**，**A2D 270° 硬件旋转直出扫描（`4.48 ms`）**，`pmap_valid_page` 检查与 uncached blit 回退 |
| 视频解码（Venus） | 已验证 | `v72` | `kern.vt_paravirt=2`，H.264/HEVC 经 Venus 4.x/5.x 端到端直连 macOS 27.3 原生 `VideoToolbox`（`400x272` `min_bufs=7`，单帧解码 `~93 ms`） |
| Wi-Fi（WCN3990） | 已验证 | `v52d` / `v53b` | SM8150 原生 macOS 27.3 Wi-Fi，WPA2/DHCP/SSH/HTTP/HTTPS 实测，**VHT80 866 Mbps**，延迟 **`~4 ms` RTT**，下行 **`12.5 MB/s`** |
| 充电与电源 | 已验证 | `v55c` / `v56d` | PM8150B **USB-PD 3.0 PPS** + **LN8000 2:1 电荷泵（33W 快充，`~30W` 输入、`+3.5A` 净充电流）**，电量 1% 抖动滤波，`NabuButtons` 消抖 |
| 触控输入 | 已验证 | `v62` / `v63` | 原生 macOS 27.3（`Mac17,11`）**10 指 `0x0D/0x04` 直触式多点触控屏**（`displayUUID == IOMFBUUID` 配对 + 270° 横屏缩放），保留 `nabu-touch-mode=0` 鼠标+手势回退 |
| 机型信息（ADT） | 已验证 | `v63` | 安全注入「关于本机」：`Xiaomi Pad 5` / `Xiaomi Pad 5 11-inch 120Hz` / `Snapdragon 860` / `Adreno 640` |

---

## 真机验证里程碑（Changelog & Verified Builds）

### `v72` — SM8150-AC Venus Phase 3（H.264/HEVC 硬件解码 → macOS 27.3 `VideoToolbox`）
- 新增 [`package/NabuVenusSession.{h,c}`](package/NabuVenusSession.h)、[`package/NabuVenusMedia.cpp`](package/NabuVenusMedia.cpp) 与 [`package/video/{IrisMedia.h,VtWire.h,VtHost.cpp,VtParavirt.cpp}`](package/video/VtParavirt.cpp)，扩展 [`package/NabuVideoProbe.{h,cpp}`](package/NabuVideoProbe.h) 并接入 [`scripts/build-nabu-macos27-peripherals.py`](scripts/build-nabu-macos27-peripherals.py) 及宿主单测 [`tools/test_nabu_venus_session.c`](tools/test_nabu_venus_session.c)。
- 真机端到端验证通过：通过 `kern.vt_paravirt=2` 注册 `AppleVideoToolboxParavirtualizationDriver` + `UserClient`，将 H.264/HEVC 解码会话桥接至 SM8150-AC Venus 4.x/5.x 硬件引擎；实测 `NabuVenus: session 2 SEQ_CHANGED 400x272 (aligned 512x288) min_bufs=7`，像素级正确解码单帧耗时 `~93 ms`。

### `v71h` — SM8150-AC Venus 硬件视频解码器 Phase 1 + Phase 2 验证通过
- 新增 [`package/NabuHwLocks.{h,cpp}`](package/NabuHwLocks.h)、[`package/Sm8150VideoCc.{h,c}`](package/Sm8150VideoCc.h)、[`package/NabuVenusHfi.{h,c}`](package/NabuVenusHfi.h) 与 [`package/NabuVideoProbe.{h,cpp}`](package/NabuVideoProbe.h)，并在 `NabuModemPas.cpp`/`NabuWifiWlfw.cpp` 中统一接入 SCM、RPMh TCS 1 与 `apps_smmu` 共享硬件锁。
- 配套新增宿主单元测试 [`tools/test_sm8150_videocc.c`](tools/test_sm8150_videocc.c) 与 [`tools/test_nabu_venus_hfi.c`](tools/test_nabu_venus_hfi.c)，接入 [`scripts/build-nabu-macos27-peripherals.py`](scripts/build-nabu-macos27-peripherals.py) 与 [`package/SourceStorage.cpp`](package/SourceStorage.cpp)。
- 真机实测（`nabu-video=3`）：RPMh TCS 1 `mmcx.lvl` + `MM3`/`MM2`、`Sm8150VideoCc` Trion PLL + `VENUS`/`VCODEC0` GDSC、`WRAPPER_HW_VERSION=0x5010002f`、`apps_smmu` V2 `SID 0x2300/0x60` `cb=54`、TrustZone `PAS_ID=9` 小米签名 `venus.mbn` 启动成功，HFI 4XX 1 MiB 共享队列 `SYS_INIT` 返回 `err=0x0 props=75 intr=0x4 fw=14:VIDEO.IR.1.2-00045-PROD-1`，零 900E / 零 Wi-Fi 冲突。

### `v70b` — GPU VA 槽位重平衡（`ControlCenter` 96 MiB × 4 与常规槽位 32 MiB）
- 在 [`gpu/upstream/Adreno6xx/NativeAdrenoPublish.cpp`](gpu/upstream/Adreno6xx/NativeAdrenoPublish.cpp) 中重平衡 GPU VA 窗口（总区间 `0x20000000..0xFE000000`）：`ControlCenter`/`SystemUIServer`/`System Settings`/`Finder`/`Dock` 分配至 `slots 6..9`（**96 MiB × 4**），常规客户端提升至 `slots 10..31`（**32 MiB × 22**），保留 Electron/Chromium/GPU Helper 专属 `slots 4..5`（**256 MiB × 2**）；同步调整 `WindowServer`（896 MiB）、`Safari`（128 MiB）与 `iconservicesagen`（160 MiB）。
- 真机验证菜单栏 Wi-Fi / 电池图标显示正常，零 `ControlCenter` 崩溃。

### `v70` — Electron/Chromium/第三方 GPU Helper 256 MiB VA 槽位扩容
- 在 [`gpu/upstream/Adreno6xx/NativeAdrenoPublish.cpp`](gpu/upstream/Adreno6xx/NativeAdrenoPublish.cpp) 中将 GPU VA 槽位 `slots 4..5` 扩容至 **256 MiB × 2**，定向分配给 Electron/Chromium/第三方 GPU Helper（`Helper`/`GPU`/`Electron`/`Chrome`/`Chromium`/`Code`/`DeepSeek`）；将 `System Settings`/`Finder`/`Dock` 移至 `slots 6..7`（128 MiB × 2），常规客户端使用 `slots 8..31`（26 MiB × 24，总区间 `0x20000000..0xFF000000`）。
- 真机验证 `DeepSeek Harness` 默认 Adreno 640 Metal GPU 渲染，零 OOM / 零 `AttachmentFormats` 报错。

### `v69b` — `FEAT_SHA3`/`FEAT_SHA512` 完整模拟与用户态 16 KB 对齐
- 在 [`patches/xnu-macos27/nabu-arm82-sw-pac.patch`](patches/xnu-macos27/nabu-arm82-sw-pac.patch) 中补齐完整 `FEAT_SHA3`（`EOR3`/`BCAX`/`XAR`/`RAX1`）与 `FEAT_SHA512`（`SHA512H`/`H2`/`SU0`/`SU1`）模拟。
- 新增 [`patches/xnu-macos27/nabu-user-16k-align.patch`](patches/xnu-macos27/nabu-user-16k-align.patch) 并接入 [`patches/xnu-macos27/series`](patches/xnu-macos27/series)：在 4 KB 页 `nabu` 上为 `>= 16 KB` 用户态动态映射（`VM_FLAGS_ANYWHERE`）与 Mach-O ASLR slide 自动提升 16 KB 对齐（同步修正 `vm_map_store_find_space_random` 对齐掩码），解锁 Electron/Chromium/V8 应用（真机验证 `DeepSeek Harness`）。

### `v68b` — Adreno 640 OOM 回收 `NativeAdrenoMetal` + Turnip
- 集成 Adreno 640 OOM 回收机制到 `NativeAdrenoMetal` + Turnip（含 `BelowFloor` 绕过与 4K 重签）。
- 真机验证 Safari 访问 Bing / Baidu 零黑块。

### `v63`（`0afa077`）— 原生多点触控屏与「关于本机」
- 实现原生 macOS 27.3（`Mac17,11`）10 指 `0x0D/0x04` Direct Multi-Touch Digitizer，通过 `displayUUID == IOMFBUUID` 与内建屏幕精确配对，支持 270° 横屏坐标映射。
- 保留 `nabu-touch-mode=0` 作为 Mouse + Gestures 兼容回退模式。
- 安全注入「关于本机」ADT 机型与显示标识（`Xiaomi Pad 5` / `Xiaomi Pad 5 11-inch 120Hz` / `Snapdragon 860` / `Adreno 640`）。
- 验证镜像：`esp-v63-full.img`（SHA-256: `769f02f932caebfcbfccbcbe4533c35f25261c7e898afef4a22ca9ab9ac6c1f8`）。

### `v61c`（`a6d103b`）— 解耦 SW-PAC、11.34 GiB 内存、A640 blit 与 27.3 ABI 修复
- 解耦 `shared_region_pager` EL1 Patch-on-First-Trap（[`nabu-sw-pac-decoupled-text.patch`](patches/xnu-macos27/nabu-sw-pac-decoupled-text.patch)），消除 SIGBUS；实测 `nabuRevalOk=123/0`、`kern.nabu_pac_patched=682,048`。
- 合入高低位 outside-memory 双区回收（[`nabu-outside-memory-hi-lo.patch`](patches/xnu-macos27/nabu-outside-memory-hi-lo.patch)），恢复 **+1.49 GiB RAM**，总可用达 **`11.34 GiB`（`12,175,015,936` B）**。
- 增加 Adreno 640 GPU `pmap_valid_page()` 校验与 uncached blit 回退，修复 macOS 27.3 显示 `Slot 470/471` ABI。
- 真机指标：`flips=1800`、`gBlit=1799`、`curEn=1 curUpd=310 curMove=396`、`mdpSt=0x28000300`、`fault=0`、`vbHz=120.00`。
- 验证镜像：`esp-v61c-full.img`（SHA-256: `a75251aabc813e07bf8175a0f38c485936d71f063c0aca02888e7007d7f61ce0`）。

### `v59b`（`02b4fb3`）— SM8150 DPU 5.0 独立硬件光标层
- 实现 `LM_0`/`LM_1` Source-Split 自动探测与单 `DMA2` 全局坐标独立硬件光标层，`DPU_STAGE_BASE` → `DPU_STAGE_0` 混合层级提升。
- 配置 `DMA2`/`DMA3` QoS LUT、`VBIF_RT` AXI 实时优先级与 `SSPP_SW_PIX_EXT`，配合门控 `CTL_FETCH_PIPE_ACTIVE` 杜绝 underrun。
- `board.toml` 默认开启 `nabu-hw-cursor=1`，实测全屏 120 Hz 光标顺滑、`mdpSt=0x28000300`（0 underrun）、`fault=0`。

### `v58d`（`d8567cd`）— EL1 Patch-on-First-Trap SW-PAC 加速
- 在 `cc_fips_test` FIPS POST 通过后激活 `dyld_shared_cache` 区间 EL1 Patch-on-First-Trap，消除 SW-PAC、`CNTVCTSS`/`CNTPCTSS`、`LDRAA`/`LDRAB`、`DIT` 的重复异常开销。
- 实测 `kern.nabu_pac_patched=617,193`，Shell 基准测试 **2.41× 提速**，0 代码签名错误。
- 验证镜像：`esp-v58d-full.img`（SHA-256: `8f5895010b0e92022cfd7d861f968f8714f8ac26b6a4b1623db07c3b49d46881`）。

### `v56d`（`c1d4dd1`）— Adreno 640 A2D 270° 旋转直出与双 SSPP 原子翻页
- 新增 [`gpu/a640/NabuGpuRotateBlit.cpp`](gpu/a640/NabuGpuRotateBlit.cpp)，利用 Adreno 640 硬件 A2D 引擎实现 270° 旋转直出扫描（实测 **`4.48 ms`**）及 120 Hz 双 SSPP 原子翻页。
- 优化 `NabuBattery` 电量 1% 抖动滤波与 `NabuButtons` 按键消抖逻辑。

### `v55c`（`2ac25b7`）— 小米 33W 快充（PM8150B USB-PD/PPS + LN8000）
- 新增 [`package/NabuFastCharge.cpp`](package/NabuFastCharge.cpp)，实现 PM8150B USB-PD 3.0 Fixed/PPS Sink（PPID `0x217`）与 `LN8000 @ 0x51`（GENI I2C4 @ `0x00890000`）2:1 电荷泵控制（`nabu-fastchg=2`）。
- 120W GaN 实测：**~30W 输入**（10.86V / 3.0A），`ibus=2743 mA`，**净充电流 `+3554 mA`（`+3.5A`）**，`tbat=35.0°C`，`vbat=4019 mV`，约 20 秒内 SOC 42% → 44%。
- 验证镜像：`esp-v55c-full.img`（SHA-256: `be7296b75559294c3bbdaab33743ff3f14c1ac4d55d462ca34e7625410959dfb`）。

### `v54i`（`6f20a2d`）— DPU 5.0 三缓冲、120 Hz VBlank IRQ 与 A640 GPU IRQ
- 实现 SM8150 DPU 5.0 三缓冲扫描输出与 **120.00 Hz 硬件 VBlank 中断**（[`package/NabuDpuVblank.cpp`](package/NabuDpuVblank.cpp)）。
- 启用 Adreno 640 **硬件 IRQ（SPI 300）**，完善显存与用户态提交路径。

### `v53b`（`bac8210`）— WCN3990 VHT80 866 Mbps、`FEAT_JSCVT` 与 32 GPU Slots
- 在 `v52d` 原生 Wi-Fi（WPA2/DHCP/SSH/HTTP/HTTPS）基础上升级至 **VHT80 866 Mbps**，实测 **`~4 ms` RTT**、**`12.5 MB/s` 下行速率**。
- 补齐 ARMv8.3 `FEAT_JSCVT` 指令模拟，GPU client slots 扩展至 **32**，修复 Safari 渲染兼容性问题。

---

## 关键文件与目录结构

| 路径 | 说明 |
| --- | --- |
| [`board.toml`](board.toml) | 设备配置（含 `macos-27.3-26C5035r` override、`Mac17,11` 标识与启动参数，如 `nabu-hw-cursor=1`、`nabu-fastchg=2`） |
| [`configs/nabu_macos_4k_defconfig`](configs/nabu_macos_4k_defconfig) | macOS 27.3（4KB 页 + `CONFIG_XNU_ARM82_SW_PAC=y`）内核 defconfig |
| [`dts/nabu-macos.dts`](dts/nabu-macos.dts) | macOS 27.3 板级设备树 |
| [`patches/xnu-macos27/`](patches/xnu-macos27/) | macOS 27.3 XNU 补丁序列（含 `nabu-arm82-sw-pac.patch`、`nabu-sw-pac-decoupled-text.patch`、`nabu-outside-memory-hi-lo.patch`、`nabu-darwin26-userspace-4k.patch` 等） |
| [`patches/display/`](patches/display/) | macOS 27.3 显示框架与 ABI 补丁（`nabu-legacy-display-macos27.patch`） |
| [`package/`](package/) | 板级原生驱动：`NabuDpuVblank.cpp`、`NabuWifiWmi.cpp`、`NabuFastCharge.cpp`、`NabuBattery.cpp`、`NabuButtons.cpp`、`NabuSpmi.h` |
| [`platform/NabuTouch.cpp`](platform/NabuTouch.cpp) | 原生 macOS 27.3 10 指直触式多点触控驱动（含 `nabu-touch-mode=0` 鼠标+手势回退） |
| [`gpu/`](gpu/) | Adreno 640 Metal/加速与 A2D 270° 旋转直出（`gpu/a640/NabuGpuRotateBlit.cpp`、`gpu/upstream/Adreno6xx/`） |
| [`scripts/`](scripts/) | 构建、显示 ABI 注入与 ADT 注入脚本（含 `inject-nabu-touch-adt.py`、`build-nabu-legacy-display-27.py` 等） |
| `configs/nabu_*`、`dts/nabu.dts`、`patches/xnu/` | 上游继承的 iPadOS 17.7（`21H16`）配置、设备树与内核补丁（历史参考） |

---

## 构建方式与合规声明

### 构建

需要 macOS 环境、**Xcode 26.6** 工具链及用户自备的 Apple macOS 27.3（`26C5035r`）IPSW 输入。通过 UniXNU 编排构建：

```bash
./unixnu defconfig nabu_macos_4k_defconfig --os macos-27
./unixnu build kernel
./unixnu build payload
```

### 合规声明

本仓库严格遵守 Apple 软件许可要求：**不存储、不包含、也不分发任何 Apple IPSW、kernelcache 或专有固件 blob**。所有 Apple 系统镜像与厂商固件均需由用户在本地自行合法获取并作为构建输入。

---

## 致谢与许可

### 致谢

- [**UniXNU/UniXNU**](https://github.com/UniXNU/UniXNU) — 上游跨平台 XNU 构建与启动框架
- [**zzweiqing/UniXNU-nabu**](https://github.com/zzweiqing/UniXNU-nabu) — Xiaomi Pad 5 (`nabu`) 硬件基础与 iPadOS 17.7（`21H16`）移植参考
- [**UniXNU/UniXNU-sheng**](https://github.com/UniXNU/UniXNU-sheng) — macOS 27.3（`26C5035r`）移植参考

### 许可

本项目基于 **BSD-2-Clause-Patent** 许可证开源，详见 [`LICENSE`](LICENSE)。
