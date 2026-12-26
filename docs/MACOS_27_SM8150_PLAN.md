# Xiaomi Pad 5 (`nabu`, SM8150) 移植原生 macOS 27.3（路线 B：ARMv8.2 软件 PAC 模拟）技术方案

> 工作区位置：`/home/bm/AI agent/Antigravity/rom/macOS-nabu/UniXNU-nabu-macos`（与 `GooglebookOS` 完全物理隔离，零影响现有系统）  
> 核心技术路径：**UniXNU `macos-27.3-26C5035r`（4KB 页）+ SM8150 ARMv8.2 软件 PAC 陷入模拟引擎（`nabu-arm82-sw-pac.patch`）**

---

## 1. 为什么路线 B 在 SM8150 上可行？

- `UniXNU` 上游的 `macos-27.3-26C5035r` 使用 **`arm64e`**（ARMv8.3 PAC），而小米平板 5 的 **SM8150（Kryo 485）是 ARMv8.2-A**，硬件缺少 `FEAT_PAuth`。
- 关键突破口：
  1. **约 90% 的 PAC 指令处于 Hint 空间**（`PACIASP` / `AUTIASP` / `PACIBSP` / `AUTIBSP` / `XPACLRI`），在 ARMv8.2 硬件上天然按 **NOP 全速执行、0 陷入开销**；
  2. **其余约 10% 的非 Hint PAC 指令**（`PAC*` / `AUT*` / `XPAC*` / `PACGA` / `BRA*` / `BLRA*` / `RETA*` / `LDRA*`）在 ARMv8.2 上触发 `ESR_EC_UNCATEGORIZED (0x00)`，可由我们在 XNU `osfmk/arm64/sleh.c` 中实现的 **`arm82_try_emulate_pac()`** 统一陷入模拟，**同时覆盖 EL0（macOS `arm64e` 用户态）与 EL1（苹果预链接 `arm64e` kext）**，且**不破坏任何苹果代码签名与 `dyld_shared_cache`**！
  3. **早期启动与异常跳板免陷入**：在 `BCM2837.h` / `pac_asm.h` / `locore.s` 中引入 `HAS_SOFT_PAC=1`（关闭 `HAS_NATIVE_PAC`），跳过所有 `APIAKey_EL1` 等 ARMv8.3 密钥寄存器读写与 `SCTLR_PAC_KEYS_ENABLED` 置位，并将 `locore.s` 异常入口内的 7 处 `pacia`/`autia`/`braa`/`blraa` 退化为纯 `nop`/`br`/`blr`。

---

## 2. 已落地的核心文件

1. **`patches/xnu/nabu-arm82-sw-pac.patch`**：
   - 完整的 ARMv8.2 软件 PAC 补丁（`BCM2837.h` + `machine_routines_apple.c` + `machine_routines_asm.s` + `locore.s` + `sleh.c`）；
   - 已覆盖 5 大类全部非 Hint ARMv8.3 PAC 指令：`PAC*`/`AUT*`/`XPAC*`、`PACGA`、`RETAA`/`RETAB`、`BRAA*`/`BLRAA*`、`LDRAA`/`LDRAB`（含前/后变址写回与 EL0 `copyin`）。
2. **`configs/nabu_macos_4k_defconfig`**：
   - 融合 `UniXNU-nabu` 硬件配置（UFS + RAM Block + Legacy Display + Adreno 640）与 `UniXNU-sheng` 的 `macos_4k` 4KB 页配置，开启 `CONFIG_XNU_ARM82_SW_PAC=y`。
3. **`.github/workflows/build-macos-27.yml`**：
   - 面向 GitHub Actions `macos-15`（免费云端 Xcode）的构建工作流骨架。

---

## 3. 下一步推进里程碑

1. **阶段 1（云端验证编译）**：
   - 在 GitHub 建仓 `bmbmm-114514/UniXNU-nabu-macos`，把 `nabu-arm82-sw-pac.patch` 加入 `patches/xnu/series`，在 GitHub Actions `macos-15` runner 上跑通 `xnu-12377.121.6` + `macos-27.3-26C5035r` 的 **arm64e + SW-PAC 内核编译**（验证 0 编译错误、0 补丁冲突）。
2. **阶段 2（预链接与 Data seed）**：
   - 按 `UniXNU/docs/zh/porting/macos.md` 在 macOS runner 上提取 `UniversalMac_27.3_26C5035r_Restore.ipsw` 的 kernelcache、trustcache 与 Data seed，完成 `XnuPrelink` 预链接。
3. **阶段 3（无损实机点亮串口/屏幕日志）**：
   - 在平板不破坏现有 Googlebook OS 系统的前提下，验证 `UniXNU.efi` + `DarwinBoot.efi` 加载 `kernel.macho` 到 XNU 早期日志输出，观测 `arm82_try_emulate_pac` 在真实 SM8150 上首次命中并放行 `arm64e` kext 与 `launchd`。
