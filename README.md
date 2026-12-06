# RTLWireDriver

> 因为常见 RTL81xx 驱动让我的 CPU 不能进低功耗，所以一气之下做了它。

面向 macOS 26（兼容向下扩展至 macOS 12/13+，x86_64）的现代、零第三方依赖 Realtek PCIe 有线网卡内核驱动（`RTLWireDriver.kext`）。参考 Linux 主线 `r8169` 统一架构从零重构，一套代码覆盖 Realtek 百兆 / 千兆 / 2.5G / 5G PCIe 有线网卡，重点解决黑苹果下 **PCIe ASPM 省电、CPU Package C-state 驻留、AppleVTD（IOMMU）兼容与休眠唤醒断流**问题。

---

## 核心特性

1. **深度省电与 ASPM L1 + CLKREQ#（不挡 CPU 低功耗）**
   - 严格遵循 Linux 主线 `r8169` 的 `rtl_hw_aspm_clkreq_enable()` 时序，联动配置芯片侧 Exit-L1 唤醒源（ERI `0xD4` / MAC OCP `0xC0AC`）、`Config5.ASPM_en`、`Config2.ClkReqEn` / `INT_CFG0_8125.ClkReqEn`、`MISC.PWM_EN` 与 PCIe Config Space `Link Control`（L1 + Clock PM），并自动规避 `RTL8168GU` / `RTL8107E` 等已知 ASPM 硬件勘误芯片。
   - 优先使用 **MSI 中断** + `IOFilterInterruptEventSource` 快速过滤，且看门狗定时器在空闲/拔线时**零唤醒**，确保拔线或空闲时不阻塞 CPU Package C-state。
2. **纯 `IONetworkFamily` 架构、零第三方依赖**
   - 直接基于 Apple 官方公开 `IOEthernetController` / `IOEthernetInterface` 实现，无需 Lilu 或任何第三方依赖，直接通过 OpenCore EFI 注入，完整保留 SIP。
   - 向下兼容的 `OSBundleLibraries` KPI 版本设定（`IONetworkingFamily 3.2` / `IOPCIFamily 2.9` / `kpi.* 16.0`），优先保障 macOS 26.5 编译与运行，同时兼容 macOS 12/13+。
3. **100% 原生 AppleVTD（IOMMU）安全 DMA**
   - 严禁裸物理地址 DMA。全部 Tx/Rx 描述符环、256 槽常规收发缓冲及 16×64KB TSO/Jumbo 分散聚合池均通过 `IOBufferMemoryDescriptor` + `IODMACommand(kMapped / gen64IOVMSegments)` 映射，开启 AppleVTD 时稳定不崩溃。
4. **完整硬件卸载与内嵌固件补丁**
   - 支持 IPv4 / IPv6 硬件校验和卸载（`RXCSUM` / `TXCSUM`）、TSO v2（`TSO4` / `TSO6`）、802.1Q 硬件 VLAN、IEEE 802.3 CRC32 多播过滤、最高 9000 MTU 动态 Jumbo Frame、8168/8125 双套中断合并（Coalescing）以及 LTR / EEE 精细控制。
   - 内置 Linux `r8169_firmware.c` 微型补丁解释器与常用芯片 PHY/OCP 稳定性补丁，解决协商降速与休眠唤醒后断流问题。

---

## 硬件支持范围

采用统一 PCIe 架构（通过 `TxConfig` XID `(TxConfig >> 20) & 0xFCF` 自动识别），覆盖以下芯片家族：

| 速率等级 | 支持型号 | PCI ID（Vendor `0x10EC` 等） |
|---|---|---|
| **百兆 PCIe（100M）** | RTL8101E ~ RTL8107E、RTL8401 / RTL8402 | `0x8136` |
| **千兆 PCIe（1G）** | RTL8111/8168 B~H / EP / FP / KB / KD / 8118 / 8119、RTL8411 / 8411B、Killer E2600 | `0x8168`、`0x8161`、`0x8162`、`0x2600`、`0001:8168` |
| **2.5G PCIe** | RTL8125A / B / BP / CP / D、Killer E3000 | `0x8125`、`0x2502`、`0x3000` |
| **5G PCIe** | RTL8126A、Killer E5000 | `0x8126`、`0x5000` |

> **说明**：老式 PCI 总线的 RTL8169/8110 与 10G 万兆 RTL8127 暂未纳入范围。

---

## 目录结构

- `RTLWireDriver/Info.plist` — 全系 PCIe `IOPCIPrimaryMatch`、`IOPCIClassMatch`、KPI 依赖与默认省电配置。
- `RTLWireDriver/RTLHardware.hpp` — 寄存器定义、芯片家族与 `MAC_VER` 枚举、16 字节 DMA 描述符及固件操作码。
- `RTLWireDriver/RTLHal.hpp/.cpp` — 硬件抽象层（MMIO、XID 识别、软复位、16/32 位中断与 TxPoll 路由、ERI / MAC OCP / GPHY OCP / EPHY 总线、MAC 读写、ASPM L1 + CLKREQ#、LTR、中断合并与 Jumbo 配置）。
- `RTLWireDriver/RTLPhy.hpp/.cpp` — 统一 MDIO / GPHY OCP / Clause 45 MMD 驱动，支持 10M ~ 5G 自动协商、强制速率与 EEE 控制。
- `RTLWireDriver/RTLFirmware.hpp/.cpp` — Linux `r8169_firmware.c` 补丁字节码解释器与各芯片 PHY/OCP 稳定性补丁表。
- `RTLWireDriver/RTLDmaRing.hpp/.cpp` — AppleVTD 安全 Tx/Rx DMA 环形队列、硬件校验和、TSO v2 与 VLAN 收发引擎。
- `RTLWireDriver/RTLWireDriver.hpp/.cpp` — `IOEthernetController` 主类、BAR 自动映射、MSI 中断过滤、多播哈希、看门狗恢复与 D3↔D0 休眠唤醒状态机。

---

## 编译与 OpenCore 注入

1. 使用 Xcode（`MacOSX26.5.sdk`）打开 `RTLWireDriver.xcodeproj`，选择 `RTLWireDriver` target（`x86_64`）编译生成 `RTLWireDriver.kext`。
2. 将 `RTLWireDriver.kext` 放入 `EFI/OC/Kexts/` 并在 `config.plist -> Kernel -> Add` 启用。
3. **请务必禁用其他 Realtek 网卡驱动**（如 `RealtekRTL8111.kext`、`LucyRTL8125Ethernet.kext`、`RealtekRTL8100.kext`），避免 PCI 设备抢占。

---

## 可配置项（`boot-args` > `DeviceProperties` > `Info.plist`）

所有易受主板 BIOS 影响的省电与中断特性均支持三级覆盖（优先级：`boot-args` 最高，其次 OpenCore `DeviceProperties`，最后 `Info.plist` 默认值）：

| `Info.plist` / `DeviceProperties` 键 | `boot-args` 参数 | 默认值 | 说明 |
|---|---|---|---|
| `EnableASPM` | `rtlwire_aspm=0\|1` | `true` | 开启/关闭 PCIe ASPM L1 省电（拔线自动加开 CLKREQ# 极限省电） |
| `EnableClkPM` | `rtlwire_clkpm=0\|1` | `false` | 插线状态下是否同时关闭 PCIe 参考时钟（`false` 兼顾低延迟与深 C-state，`true` 极限省电） |
| `EnableEEE` | `rtlwire_eee=0\|1` | `false` | 开启/关闭 Energy Efficient Ethernet（遇老旧交换机掉线可设为 `0`） |
| `EnableLTR` | `rtlwire_ltr=0\|1` | `true` | 开启/关闭 PCIe Latency Tolerance Reporting |
| `EnableMSI` | `rtlwire_msi=0\|1` | `true` | 优先使用 MSI 中断（设为 `0` 回退至传统 INTx） |
| `EnableWOL` | `rtlwire_wol=0\|1` | `false` | 睡眠时是否启用 Magic Packet 网络唤醒 |
| `DebugLog` | `rtlwire_debug=0\|1` | `false` | 输出详细内核调试日志 |

---

## 验证加载与状态检查

重启进入系统后，可在终端运行以下命令验证：

```zsh
# 1. 检查内核扩展是否已加载
kmutil showloaded --list-only | grep -i RTLWireDriver

# 2. 查看芯片识别、MSI 中断、ASPM 状态与 BSD 网口名
ioreg -r -c RTLWireDriver -l | grep -E "RTLChipName|RTLChipFamily|RTLXid|RTLInterruptMode|RTLASPMActive|RTLAppleVTDSafe|BSD Name"

# 3. 查看驱动启动与链路协商日志
sudo dmesg | grep RTLWireDriver

# 4. 检查网口速率与硬件卸载状态（将 en0 替换为实际 BSD Name）
ifconfig en0
```

---

## 开源协议与署名要求

本项目采用 **GNU General Public License v3.0 (GPL-3.0)** 协议开源，并附带基于 GPLv3 第 7(b) 条的署名要求（详见根目录 `LICENSE` 与 `NOTICE`）：

1. 任何对本项目的源代码或二进制形式的**引用、修改、二次分发、派生作品或集成**，**必须在显著位置明确署名原作者 `Angus (angus666888)`**，并附上原仓库链接：`https://github.com/angus666888/RTLWireDriver`。
2. 必须完整保留本仓库根目录下的 `LICENSE`、`NOTICE` 文件以及源码中的原始版权声明。
3. 任何派生作品均须以 **GPL-3.0（或更新版本）** 完整公开对应源代码。
