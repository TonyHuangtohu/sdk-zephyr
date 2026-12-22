# 在 nRF52840 DK / nRF54L15 DK 上用软件实现经典蓝牙（BR）A2DP Sink —— 实现总结

适用环境：nRF52840 DK（`nrf52840dk/nrf52840`）与 nRF54L15 DK（`nrf54l15dk/nrf54l15/cpuapp`，推荐 Revision 2）、nRF Connect SDK v3.4.1（Zephyr 4.4.2）。两块板共用**完全同一份应用源码**。
本文总结已经跑通的双平台实现、实现与移植过程中遇到的困难和解决办法、与事前参考文档《在 nRF52840 上实现 A2DP 经典蓝牙（BR）：技术难点与折衷》（`nrf52840-a2dp-br-1.0.pdf`，下文简称"参考文档"）的对照，以及遗留问题。

> 结论先行：nRF52840 与 nRF54L15 均只有 BLE 射频，没有经典蓝牙控制器。本应用用 `NRF_RADIO` 的 `Nrf_1Mbit` 模式在软件里实现了 BR 基带、链路管理（LMP）和安全（SSP + AES-CCM），通过一个虚拟 HCI 接到 Zephyr 自带的经典蓝牙主机栈。Windows 电脑和 iPhone 都能搜索到它、配对、连接，并向它播放音乐。
>
> **2026-10-28 起接上真实音频输出；2026-11-10 至 2026-11-26 完成 nRF54L15 双平台移植与 P5/P6 稳定性收尾**：收到的 SBC 在 MCU 上软件解码，经 I2S 送给外接的 TLV320DAC3100 音频 codec，耳机里能听到声音。经过统计线程优先级降级、阻尼比例伺服、`miss>16` 防交替 `SKIP`、`max_bitpool=14` 与 52840 codec PLL `R=1` 修复后，**双平台正常版均已通过 Windows PC（48 kHz、`122 kbps`）11–16 分钟单一连续流全零错误验收**（`lost=0, underruns=0, qdrop=0, pcmdrop=0, decerr=0, late=0, micbad=0`）；iPhone（44.1 kHz）同时连接 Apple Watch 场景下在 `bitpool=12` 时也可连续播放 10 分 48 秒不中断（详见第 6、8 节）。
>
> **2026-11-27 至 2026-12-22 完成 nRF54L15 RX-only 三槽（DM3 / DH3）实验实现与 D1–D7 全量验证**：在零修改 SDK、保持双板共享同一份应用源码且 nRF52840 零污染的前提下，通过显式 Kconfig 实验开关（`CONFIG_BR_SW_3SLOT_RX_EXP=y`）在 nRF54L15 上实现了满载加密 DM3（121 B，DMA 206 B）与 DH3（183 B，DMA 202 B）分段基带/CCM 流水线接收、双向 `LMP_MAX_SLOT` 协商与按 L2CAP MTU 派生的 `1005 B` SBC 回调容量修正。板上实测证实 DM3/DH3 满载加密包均稳定交付且 `min_slack ≥ 47 µs`、`late=micbad=0`，在 iPhone 多链路共存同码率对照中显著消除了 1-slot 分片供给缺口引发的持续丢包与欠载，并在 `bitpool=24` 下完成 Windows 48 kHz（183.0 kbps）近距洁净 11.5 分钟全零错误复测与 iPhone 共存（168.1 kbps）10.6 分钟连续长播；nRF52840DK 共享源码 `d7_52840` 亦已完成编译零污染核验及 10.9 分钟 Windows 48 kHz（`bitpool=14`）单槽 DH1 实机回归（详见第 9 节）。

---

## 1. 实现结果

| 项目 | 状态 |
|---|---|
| 被搜索（inquiry scan）、被连接（page scan） | 已实现并实测 |
| 连接态：POLL/NULL/DM1/DH1、ARQ（ARQN/SEQN）、流控位 | 已实现并实测 |
| LMP：特性/扩展特性、版本、名称、监督超时、max_slot、QoS、时钟偏移、Ping | 已实现；其余 PDU 回 `LMP_not_accepted` |
| 安全简单配对 SSP（P-256，Numeric Comparison / Just Works） | 已实现并实测，链路密钥类型 8（未认证的 P-256 组合密钥） |
| Secure Connections 认证（h4/h5） | 已实现并实测 |
| 链路加密 AES-CCM | 已实现并实测 |
| Zephyr 主机栈：L2CAP、SDP、AVDTP、A2DP Sink | 复用 Zephyr，经虚拟 HCI 接入 |
| 收到 SBC 媒体包并统计 | 已实现 |
| SBC 解码（软件，libsbc） | 已实现并实测（`decerr` 一直为 0，单包最长解码约 60 ms，含被抢占时间） |
| I2S + TLV320 音频输出，44.1 / 48 kHz 切换、音量、启动提示音 | 已实现并实测，耳机里能听到声音 |
| codec 时钟频率伺服、缓冲水位跟踪 | 已实现并实测（见 3.10） |

实测数据（最终双平台正常版，共享源码，`max_bitpool=14`，Windows 电脑作音源）：

- **nRF54L15 DK Rev2（`001057771714`，2026-11-24）**：48 kHz、122 kbps，**单一连续流 11 分 25.6 秒（`685,623 ms`）**，`32,133 pkts` / `10.54 MB`，**`lost=0`、`underruns=0`、`qdrop=0`、`pcmdrop=0`、`decerr=0`、`late=0`、`micbad=0`**，`dec_max=2907 us`，`resp max=529 us`、`avg=496 us`，`rate err` 稳在 `[-142, +137] ppm`（日志 `handoff/p6_54l15_release_20261124.log`）。
- **nRF52840 DK（`1050284305`，2026-11-26）**：48 kHz、122 kbps，**单一连续流 16 分 05.0 秒（`965,026 ms`）**，`45,233 pkts` / `14.84 MB`，**`lost=0`、`underruns=0`、`qdrop=0`、`pcmdrop=0`、`decerr=0`、`late=0`、`micbad=0`**，`dec_max=7049 us`，`resp max=569 us`、`avg=535 us`，`rate err` 稳在 `[-143, +259] ppm`（日志 `handoff/p6_52840_release_20261126.log`）。
- **历史对照（2026-10-28/29 `bitpool=16` 与 2026-11-16 iPhone 实测）**：早期 `bitpool=16` 下 Windows 48 kHz（134 kbps）150 秒全零错误，iPhone 16（44.1 kHz、124 kbps，且同时连接 Apple Watch）开播前几十秒因同微网轮询空隙出现卡顿；2026-11-16 在 nRF54L15 上用 `bitpool=12`（101 kbps）实测 iPhone + Apple Watch 连续播放 10 分 48 秒仅丢 21 包（0.11%）。

资源占用（最终正常版构建，含音频）：
- **nRF52840 DK**：Flash `211,204 B`（20.14%），RAM `133,832 B`（51.05%）。
- **nRF54L15 DK**：Flash `215,740 B`（13.82%），RAM `132,080 B`（50.38%）。

---

## 2. 总体架构

```
 Windows / iPhone（主机，Central）
        │  2.4 GHz，BR GFSK
┌───────┴──────────────────────────────────────────────────────────┐
│ nRF52840                                                        │
│  NRF_RADIO (Nrf_1Mbit) + TIMER4 + PPI                           │
│   └─ br_ll.c   链路控制器：inquiry/page scan、连接态收发、ARQ、 │
│                 加密包的收发时序（RADIO / TIMER4 中断里完成）    │
│   └─ br_bb.c   基带算法：同步字、HEC、CRC16、白化、FEC 1/3、2/3、│
│                 跳频选择内核、FHS 编解码                         │
│  线程 br_ctrl（优先级 K_PRIO_PREEMPT(2)）                        │
│   └─ br_ctrl.c / br_ctrl_sec.inc  虚拟 HCI + HCI 命令 + LMP      │
│   └─ br_sec.c  P-256 检验、SHA-256/HMAC、f1/f2/f3/g/h3/h4/h5、   │
│                 AES（硬件 ECB）、AES-CCM、规范测试向量自检       │
│  ─ 虚拟 HCI（devicetree 绑定 custom,br-sw-hci）                 │
│  Zephyr 经典蓝牙主机栈：HCI core / L2CAP BR / SDP / AVDTP / A2DP │
│  main.c  注册 SDP 记录与 SBC Sink 端点；接收回调把媒体包放进    │
│          消息队列；解码线程（优先级 9）软件解 SBC、写环形缓冲、  │
│          做频率伺服；按键调音量                                  │
│  audio_out.c  GPIO 复位 TLV320、I2S0（从机，TX）双缓冲、环形缓冲、│
│          codec 寄存器配置、启动提示音、PLL 频率伺服              │
└────────────────┬─────────────────────────────────────────────────┘
                 │ I2S（MCK / SCK / LRCK / SDOUT）+ I2C（0x18）
            TLV320（DAC3100 类）→ 耳机
```

数据流：`radio ISR → ev_q → br_ctrl 线程 → Zephyr L2CAP/AVDTP → sbc_stream_recv → pkt_q（6 包）→ 解码线程 → 环形缓冲（9600 帧）→ I2S ISR（每 5 ms 取 240 帧）→ codec`。

文件与规模（行数，2026-10-12 的统计）：`br_ll.c` 1153、`br_ctrl_sec.inc` 862、`br_ctrl.c` 779、`br_sec.c` 1141、`br_bb.c` 414、`main.c` 176，其余为头文件、`sdp_attrs.inc`、`app.overlay` 和绑定文件。此后新增 `audio_out.c/.h`（约 450 行），`main.c` 增加了解码线程、按键和统计（约 360 行），`br_ll.c` 增加了统计输出。

音频与调试板级接线（已拆分为 `boards/nrf52840dk_nrf52840.overlay` 与 `boards/nrf54l15dk_nrf54l15_cpuapp.overlay`，nRF 均为 I2S 从机、TLV320DAC3100 为主机、I2C 地址 `0x18`、100 kHz，复位线均使用 `led3` 别名且低有效，用 `gpio_pin_set_raw` 直接控制电平）：

| 信号 / 资源 | nRF52840 DK (`nrf52840dk/nrf52840`) | nRF54L15 DK (`nrf54l15dk/nrf54l15/cpuapp`) |
|---|---|---|
| I2S 外设与 MCK | `i2s0`（4 MHz，`32MDIV8`） | `i2s20`（16 MHz，`32MDIV2`） |
| MCK / SCK / LRCK / SDOUT | `P1.04 / P1.03 / P1.02 / P1.01` | `P1.07 / P1.06 / P1.05 / P1.04` |
| I2C（SDA / SCL） | `i2c0`（`P0.26 / P0.27`） | `i2c21`（`P1.11 / P1.12`） |
| Codec RESET（`led3`，低有效） | `P0.16` | `P1.14` |
| 控制台串口 | `uart0`（VCOM0） | `uart30`（`P0.00 / P0.01`，VCOM0；因 `i2s20` 占用 `uart20` 引脚） |
| 链路层定时器 / PPI | `TIMER4`（16 MHz prescaler 4 → 1 MHz）+ `nrfx_gppi` | `TIMER10`（32 MHz prescaler 5 → 1 MHz）+ `nrfx_gppi` |
| AES-CCM 实现 | 硬件 `NRF_ECB` | 软件 AES（128 MHz M33 下比 52840 ECB 更快） |
| 默认 `BD_ADDR` | `A1:B2:47:3A:2B:1C` | `A1:B2:47:3A:2B:54` |
| 默认设备名 | `nRF52840 经典蓝牙音箱` | `nRF54L15 经典蓝牙音箱` |

关键配置：

- `boards/*.overlay`：`zephyr,bt-hci` 指向 `custom,br-sw-hci` 节点（`bt-hci-bus = "virtual"`，`bt-hci-quirks = "no-auto-dle"`），同时配置各自芯片的 `i2s-node0` 别名、引脚组和 `tlv320@18`。
- 共用 `prj.conf`：`CONFIG_BT_CLASSIC`、`CONFIG_BT_AVDTP`、`CONFIG_BT_A2DP`、`CONFIG_BT_A2DP_SINK`、`CONFIG_BT_MAX_CONN=2`、`CONFIG_BT_LL_SOFTDEVICE=n`、`CONFIG_BT_LL_SW_SPLIT=n`、`CONFIG_I2C`、`CONFIG_GPIO`、`CONFIG_NRFX_I2S`、`CONFIG_RING_BUFFER`、`CONFIG_LIBSBC`、`CONFIG_DK_LIBRARY`（**文件必须是无 BOM 的 UTF-8**）。
- 板级 `boards/*.conf`：各自指定设备名、`CONFIG_NRFX_GPPI`、定时器/I2S 实例及 54L15 所需的 `CONFIG_NRFX_POWER` 等；设备抽象与平台时序常数集中在 `src/br_hw.h`。
- SDK 没有被修改（调试期间动过的 `avdtp.c`、`l2cap_br.c` 已恢复，与原文件逐字节一致）。Zephyr 的安全级别没有降低：AVDTP 仍要求 L2 安全级别，所以必须真正完成 SSP、认证和加密。

### 构建与烧录

统一使用 sysbuild 布局（NCS v3.4.1 / 工具链 `4f5b6ad6dd`），不同目标与配置使用独立构建目录（默认构建两块板均关闭三槽实验位、锁定 `max_bitpool=14`，对应 48 kHz ~123 kbps / 44.1 kHz ~113 kbps）：

```powershell
# nRF52840 DK 默认构建与烧录（1-slot，bitpool=14）
nrfutil sdk-manager toolchain launch --toolchain-bundle-id 4f5b6ad6dd --chdir C:\ncs\classic -- `
  west build -p always -b nrf52840dk/nrf52840 -d zephyr\samples\bluetooth\classic\a2dp_sink_nrf1M_sw_br\build zephyr\samples\bluetooth\classic\a2dp_sink_nrf1M_sw_br
nrfutil sdk-manager toolchain launch --toolchain-bundle-id 4f5b6ad6dd --chdir C:\ncs\classic -- `
  west flash --no-rebuild -d zephyr\samples\bluetooth\classic\a2dp_sink_nrf1M_sw_br\build --dev-id <52840 序列号> --erase-mode ranges

# nRF54L15 DK 默认构建与烧录（1-slot，EXP=n，bitpool=14）
nrfutil sdk-manager toolchain launch --toolchain-bundle-id 4f5b6ad6dd --chdir C:\ncs\classic -- `
  west build -p always -b nrf54l15dk/nrf54l15/cpuapp -d zephyr\samples\bluetooth\classic\a2dp_sink_nrf1M_sw_br\build_nrf54l15 zephyr\samples\bluetooth\classic\a2dp_sink_nrf1M_sw_br
nrfutil sdk-manager toolchain launch --toolchain-bundle-id 4f5b6ad6dd --chdir C:\ncs\classic -- `
  west flash --no-rebuild -d zephyr\samples\bluetooth\classic\a2dp_sink_nrf1M_sw_br\build_nrf54l15 --dev-id <54L15 序列号> --erase-mode ranges

# nRF54L15 DK 三槽（DM3/DH3）RX-only 实验构建（推荐稳定档 bitpool=24：48 kHz 183 kbps / 44.1 kHz 168 kbps）
# - 仅支持 nRF54L15；省略 -DCONFIG_BR_SW_SBC_MAX_BITPOOL=24 时默认三槽 + bitpool=14
# - 如需叠加调试断言，将 EXTRA_CONF_FILE 改为两文件分号拼接（含 handoff\debug_assert.conf）
nrfutil sdk-manager toolchain launch --toolchain-bundle-id 4f5b6ad6dd --chdir C:\ncs\classic -- `
  west build -p always -b nrf54l15dk/nrf54l15/cpuapp `
  -d zephyr\samples\bluetooth\classic\a2dp_sink_nrf1M_sw_br\build_nrf54l15_3slot `
  zephyr\samples\bluetooth\classic\a2dp_sink_nrf1M_sw_br -- `
  -DEXTRA_CONF_FILE=C:\ncs\classic\zephyr\samples\bluetooth\classic\a2dp_sink_nrf1M_sw_br\handoff\exp_3slot.conf `
  -DCONFIG_BR_SW_SBC_MAX_BITPOOL=24
nrfutil sdk-manager toolchain launch --toolchain-bundle-id 4f5b6ad6dd --chdir C:\ncs\classic -- `
  west flash --no-rebuild -d zephyr\samples\bluetooth\classic\a2dp_sink_nrf1M_sw_br\build_nrf54l15_3slot --dev-id <54L15 序列号> --erase-mode ranges
```

三槽实验构建上电后，串口会额外打印 `SBC ep: max_bitpool=24 pkt_max=1005 (l2cap_mtu=1017)` 与 `br_ctrl: 54L feat0=0x1d exp_3slot=1` 供核验；`EXTRA_CONF_FILE` 建议使用绝对路径以避免 sysbuild 相对路径歧义。

**nRF54L15 三槽 `CONFIG_BR_SW_SBC_MAX_BITPOOL` 选档与探索说明**（合法编译范围 **`14–53`**，仅在启用 `exp_3slot.conf` 时开放；非实验构建与 nRF52840 锁定 `14`；下表按 joint stereo / 8 subbands / 16 blocks 计算）：

| `bitpool` | SBC 帧长 | Windows 48 kHz 净码率（DM3 理论上限 387 kbps） | iPhone 44.1 kHz 净码率（DH3 理论上限 586 kbps） | 验证状态与建议 |
|---:|---:|---:|---:|---|
| `14`（默认） | `41 B` | `~123 kbps` | `~113 kbps` | **已实测**：三槽同码率 A/B 基准，显著改善 iPhone 共存断续 |
| `16`（低档） | `45 B` | `~135 kbps` | `~124 kbps` | **已实测**：三槽起步档（摸底通过） |
| **`24`（中档，推荐）** | **`61 B`** | **`~183 kbps`** | **`~168 kbps`** | **已实测稳定档**：超过 1-slot DH1 理论上限，双源均通过 ≥10 分钟长播（Windows 近距 11.5 min 全 0 错，iPhone 共存 10.6 min `lost=0`） |
| `32`（高档） | `77 B` | `~231 kbps` | `~212 kbps` | **已实测压力档**：Windows 仅发 DM3 时余量偏紧（摸底出现轻度丢包），iPhone DH3 仅轻微欠载 |
| `33–53`（自行探索） | `79–119 B` | `237–357 kbps` | `218–328 kbps` | **尚未实测**：Windows DM3 扣去协议头与重传后极易拥塞；仅在 **iPhone（走 DH3）单连、近距低干扰** 场景下有上探空间 |

自行上探更高 `bitpool` 时不会触发缓冲溢出：`PKT_MAX = 1005 B` 严格按 `BT_L2CAP_RX_MTU - 12` 派生，对端会自动减少单包内的 SBC 帧数以适应 MTU（如 `bitpool=53` 时每包 ≤8 帧 = `953 B`），异常超长也会被 `oversize` 安全拦截。探索时直接观察串口的 `SBC: bp ...`（确认对端实际使用的 bitpool）、`lost`、`underruns`、`oversize`、`paybad` 与 `min_slack` 即可判断所在环境的稳定上限。

两块板的日志均在 VCOM0（115200 baud；54L15 因 overlay 将 `zephyr,console` 重定向至 `uart30` 而输出到 VCOM0）。烧录务必同时显式指定 `--dev-id` 与 `--erase-mode ranges`，不要整片擦除或无故执行 `--recover`。

### 测试方法

1. DK 上电后复位，串口应打印 `SECSELFTEST failures=0`、`Bluetooth initialized`、`BR/EDR set connectable and discoverable done`。
2. 在 Windows 蓝牙设置里添加设备，选 `nRF52840 经典蓝牙音箱`，配对。串口依次出现 `SSP: pairing complete`、`AUTH: success`、`ENC: AES-CCM encryption started`、`a2dp connected success`、`stream configured`、`stream established`。
3. 把 Windows 声音输出选成该设备并播放音乐，串口每 2 秒打印一行 `A2DP: N pkts ... lost ... (xxx kbps)`，随后是 `audio:`、`LLSTAT`、`LLTYPES` 行（含义见 3.11）。
4. 注意：DK 不保存链路密钥，**每次 DK 复位后都要在电脑上删除旧设备再重新配对**。
5. 音频：DK 上电后，耳机里应先听到两声约 150 ms 的"滴滴"（I2S 和 codec 自检），串口打印 `audio: codec rate error ... (D trim ...)` 若干行。播放时 BTN1 / BTN2 调音量（每次 ±5，默认 -60，范围 0 到 -100）。
6. 注意：串口工具占用 COM3 时，不要同时用其它程序读该端口。

---

## 3. 遇到的困难与解决办法

### 3.1 物理层与同步

- **硬件地址匹配只有 40 位，BR 同步字有 64 位。** 做法：把同步字的前 40 位交给硬件匹配，其余 24 位由软件在收到后校验；发射时 8 位前导加同步字剩余部分放进 payload 发出。实测接收可靠。ADDRESS 事件出现在包起始后约 53 µs，处理时统一按这个偏移回推包起始时刻。
- **同步字、HEC、CRC、白化、FEC。** 全部由软件实现，并用真实设备发出的 FHS 逐项对照验证。白化是 7 位 LFSR；连接态白化种子由主机时钟位 CLK6–1 决定；inquiry 响应的 FHS 白化种子经验上是 `0x30 | (X>>1)`（仅对奇数 X 验证过）。
- **发射时序标定。** 回包必须在主机包起始后整 625 µs 开始发射。用 TIMER 比较事件经 PPI 直接触发 `TXEN`，不依赖中断延迟。`TXEN` 到空口第一位的实测延迟约 49 µs（标称 41 µs），写成 `TX_RAMP_US=49`。
- **同一优先级的中断。** RADIO 中断和 TIMER4 中断必须同优先级，抢占会导致挂死。

### 3.2 跳频

- 跳频选择内核按 Core 规范推导（`perm5`、寄存器组先偶数后奇数信道），inquiry、page、连接态各自一套输入。已用真实的 inquiry/page 过程验证。
- 软件只在 inquiry scan 时扫描奇数 X：偶数 X 的白化种子没有搞清楚，所以没有使用。
- 内核里已经带有 AFH 信道表的处理函数，但 LMP 层还没有接上（见遗留问题）。

### 3.3 接入 Zephyr 主机栈

- 做了一个虚拟 HCI 驱动（`br_ctrl.c`）：HCI 命令在 `br_ctrl` 线程里处理，ACL 数据在链路层与主机之间搬运，Number of Completed Packets 由链路层的确认触发。
- Zephyr 主机在初始化时要求控制器声明 LE 能力。HCI 里谎报了 LE 支持（Read Local Features / Extended Features 里置位），但空口 LMP 特性里**不声明** LE 控制器能力，也没有任何 LE 功能。
- `bt-hci-quirks = "no-auto-dle"` 避免主机发 LE 数据长度命令。

### 3.4 配对：一开始 Windows 走了传统 PIN 配对

- 现象：Windows 提示输入 PIN，空口出现 `LMP_in_rand`，SSP 从未发生。
- 原因：Zephyr 触发 Read Remote Extended Features 时，我们发出的 `LMP_features_req_ext` 里**本机特征全是 0**，Windows 控制器因此把"对端主机不支持 SSP"覆盖记录下来。
- 解决：请求里填入真实的本机扩展特征页（`local_ext_page()`）。之后 Windows 直接走 SSP。

### 3.5 加密：Windows 一直 NAK 我们的加密包

- 现象：加密启动后，我们发出的加密 DM1 被无限重传，Windows 的 ARQN 始终为 NAK；`micbad` 一直为 0，说明 Windows 在 MIC 校验之前就判包无效。
- 误区：怀疑密钥字节序、IV 字节序、方向位、h3 参数顺序，甚至写了"链路内变体搜索"（利用 ARQN 当作对端是否解出来的判据，一次尝试 24 种组合），结果全都没有被确认。实际上密钥、IV、方向一直是对的，用规范 Part G 的 11 组 AES-CCM 样例数据自检也全部通过。
- 真正的原因：基带规范规定**负载头的长度字段不包含 MIC**，MIC 位于负载体与 CRC 之间，MIC 最高字节先发（我们按规范样例数据里的 MIC 字节顺序发送，Windows 接受）。我们之前把 MIC 计入了长度。
- 解决：发送与接收两个方向都改成"长度 = 明文长度，后面再跟 4 字节 MIC"；DM1 / DH1 的选择只看明文长度；接收窗口由 41 字节加到 48 字节，容纳 DM1 / DH1 加 MIC。

### 3.6 加密之后的时序：响应来不及

这是最耗时的一环，改动是逐步叠加的。

| 问题 | 数据 | 解决 |
|---|---|---|
| 软件 AES 太慢 | 每块 19.7 µs；17 字节的 CCM 要 154 µs | 改用 nRF52840 的 ECB 外设（每块约 10 µs，含锁中断和搬数据），17 字节 CCM 约 73 µs |
| 发送侧每次现算 CCM | 响应超时，队首包永远发不出去 | 队首包的 CCM 在放进队列时（线程里）或在上一个包还在空中时（ISR 里）预先算好；密文只依赖载荷计数器，计数器只在被确认时才变化 |
| 接收侧 CCM 在包结束后才算 | DH1 加密包的响应在 581 µs 才准备好（截止约 571 µs），约 40% 超时 | 用 RADIO 的比特计数比较（BCMATCH）：包头收到后（约 150 µs）就解析包头并**预计算 CCM 中不依赖密文的部分**（B0/B1 的 CBC-MAC 链和密钥流）；包结束时只剩对密文的 1–2 次 AES |
| 固定接收窗口浪费时间 | 窗口末尾在约 437 µs | 第一次 BCMATCH 后读出载荷长度，**把第二次 BCMATCH 设在包的真实结尾**，到点就处理 |
| 构造应答耗时 | 约 30–50 µs | 应答跳频信道在装载接收时就算好；包头解码结果从 BCMATCH 阶段复用；**先配置射频并预约 TXEN，再构造应答包体**——射频要在发射开始约 72 µs 后才读包体，接入码剩余的 3 字节是常量且不清除 |
| 控制器线程每个 ACL 分片打印一行 | 115200 波特下约 5 ms 一行，事件队列塞满，我们因此 NAK 对端 | 去掉逐分片打印（`LM_TRACE`、`BR_LL_DEBUG` 默认关闭） |

最终结果：响应平均约 524–533 µs，最大约 570 µs，截止约 571 µs，实测测试期间 `late=0`。

没有奏效的尝试：把代码重定位到 RAM 执行（`zephyr_code_relocate`）反而更慢——Cortex-M4 从 SRAM 取指走系统总线，与数据访问争用；指令缓存本来就是开着的。

### 3.7 SSP 与安全库

- P-256 密钥对、ECDH 通过 PSA Crypto 完成；`f1/f2/f3/g/h3/h4/h5`、HMAC-SHA-256、AES、AES-CCM 自己实现，开机自检用规范样例数据覆盖，目前 `SECSELFTEST failures=0`。
- 响应方 SSP（Windows 发起）、发起方 SSP（Zephyr 主机要求认证时由我们发起）、认证、加密启动全部写在 `br_ctrl_sec.inc`，状态机按 LMP 事务划分。
- `LMP_ENCRYPTION_MODE_REQ(0)` 在两端都支持 Secure Connections 时按规范回 `NOT_ACCEPTED(0x25)`。
- Windows 在加密建立后会发 `LMP_PING_REQ`（验证链路完整性）。早期我们回"不支持"，后来改为回 `LMP_PING_RES`，并在特征页 2 声明 Ping。这不是 0 包问题的原因，但是规范要求的行为。

### 3.8 没有空口嗅探仪

参考文档预见了这一点。实际采用的办法：

- 用串口把 LMP/L2CAP/AVDTP 和链路层统计打出来，以 Windows 电脑作为"参考实现"，靠它的反应判断我们哪里不对。
- 用 ARQN 作为"对端是否解出来了"的判据来做在线搜索（如上面的 24 种变体）。
- 用 Windows 注册表里缓存的对端特征、系统事件日志里的配对记录、`pycaw` 读端点音量和峰值电平，辅助判断 Windows 一侧的状态。

### 3.9 Windows 一侧的坑（测试环境）

- 烧录或复位后的第一次配对，Windows 的 WinRT 常常直接返回"已配对（保护级别 None）"，空口上什么都没发生；再试一次才会真正配对。
- 2026-10-11 出现过"配对、认证、加密、`stream started` 都正常，但一个媒体包也收不到"：主机在 START 之后只发 NULL/POLL，空口上没有 DH1 数据。排除了设备名、调试代码、Ping、Windows 里的旧设备记录（换全新蓝牙地址也一样）、A2DP 服务状态、AVDTP/L2CAP 信令（与成功抓包一致）、端点静音和音量。只**重启 Windows** 后恢复，因此判断是 Windows 蓝牙栈或 Intel 适配器长时间运行后的状态问题，不是固件问题。以后遇到同样现象，先重启 Windows，或用 iPhone 作音源验证。
- `prj.conf` 必须是无 BOM 的 UTF-8：Windows PowerShell 5.1 的 `Set-Content -Encoding UTF8` 会加 BOM，导致 Kconfig 第 1 行报错。

### 3.10 音频输出（2026-10-28 新增）

**播放链路。**

- **解码在单独线程里做。** `sbc_stream_recv` 只把负载（含 1 字节 SBC 头，最长 1000 字节）复制进 6 个槽的消息队列，不在回调里解码。解码线程（优先级 9，栈 3 KB）取包、按时间戳补静音、逐帧调用 `sbc_decode`；单声道复制成立体声。
- **环形缓冲。** 9600 帧（48 kHz 下 200 ms，单个 uint32 存一帧左右声道），I2S 中断读、解码线程写，用自由计数的读写指针，不加锁。
- **I2S。** 用 `nrfx_i2s`，只发不收，从机模式；两个各 240 帧（5 ms）的缓冲交替，`NEXT_BUFFERS_NEEDED` 中断里取走下一块。
- **起播与欠载。** 环形缓冲积到约 100 ms（4800 帧）才开始播放；中途欠载时输出静音并重新等待积累到同样的量。起播前 60 ms 的版本在 iPhone 上开头几秒水位太低，容易卡，后来提高到 100 ms。
- **启动自检。** 上电后输出两声 1 kHz 的 150 ms 提示音，并持续 6 秒测量 codec 速率误差，用来确认 I2S 与 codec 时钟通路正常。

**codec（TLV320DAC3100）PLL 配置（2026-11-24 已按数据手册修正为统一 `R=1`）。** TLV320DAC3100 数据手册 SLAS671C 第 6.3.11.1 节明确要求：小数分频模式（`D ≠ 0`）必须满足 `80 MHz ≤ PLL_CLKIN × R × J.D / P ≤ 110 MHz` 且 **`R = 1`**。早期 52840 版本照抄 16 MHz 的 `J=5` 并把 `R` 改成 4 来凑 4 MHz MCK，违反了 `R = 1`，导致开机随机频偏 0.4%–1%、空闲 `rate error` ±1800 ppm 抖动，且在 2026-11-10 空闲约 842 秒后出现 PLL 失锁停走。最终双平台统一满足 `P=1, R=1`：

| 平台与 MCK | 采样率 | J | D | PLL 输出 | NDAC / MDAC / DOSR | D_TRIM_MAX |
|---|---|---|---|---|---|---|
| nRF54L15（16 MHz，`32MDIV2`） | 48 kHz | 5 | 3760（`0x0EB0`） | 86.016 MHz | 7 / 2 / 128 | ±1200 |
| nRF54L15（16 MHz，`32MDIV2`） | 44.1 kHz | 5 | 6448（`0x1930`） | 90.3168 MHz | 8 / 2 / 128 | ±1200 |
| nRF52840（4 MHz，`32MDIV8`） | 48 kHz | 21 | 5040（`0x13B0`） | 86.016 MHz | 7 / 2 / 128 | ±4000 |
| nRF52840（4 MHz，`32MDIV8`） | 44.1 kHz | 22 | 5792（`0x16A0`） | 90.3168 MHz | 8 / 2 / 128 | ±4000 |

此外：先启动 I2S（让 MCK 先跑起来）再配置 codec 的 PLL；先申请 HFXO（I2S 需要）；`br_ll.c` 里的 `hfclk_start()` 改成"HFXO 已经在运行就直接返回"，否则它会死等一个不会再来的 `HFCLKSTARTED` 事件。流配置完成时从 SBC 配置里解析采样率和声道数，在解码线程里于 `stream started` 之后重配 codec（约 350 ms，其间到达的包进队列，偶尔丢 1–3 个）。

**实测对比（`R=1` 修复后）：** nRF54L15（16 MHz MCK）开机 `D trim` 仅 `1–2` LSB、空闲 `rate error` 稳在 `0 ~ +24 ppm`；nRF52840（4 MHz MCK）改用 `R=1, J=21/22` 后，开机 6 秒收敛稳定在 `0 ppm`（`D trim -9..-22` LSB），正常空闲 `rate error` 从旧版 ±1800 ppm 大幅收紧至 **`-60 ~ +61 ppm`**（断连后稳在 `-30 ~ +30 ppm`，达 32.768 kHz RTC 量化下限），PC 播放 16 分钟全程无停走。不过 52840 在第 4 次重启空闲 25 秒时仍偶发过一次 `blocks` 停走，表明 4 MHz MCLK 低于 TI 同系列 codec 小数分频推荐的 10–20 MHz 下限，低概率 PLL 失锁在 4 MHz MCLK 下未能 100% 根除。

**解决：动态比例频率伺服 + 阻尼水位偏置（2026-11-16 修正）。**

- `audio_out_servo(bias_ppm)` 每秒调用一次：用相邻两次的块数和时间戳算出 codec 速率误差（ppm），按 `1 / (j_nominal × 10000 + d_nominal)` 动态折算成 D 的修正量（增益 0.7，受 `D_TRIM_MAX` 限幅），写回 D 寄存器。每次重配 codec 后第一次调用只记基准。
- 解码线程每 200 ms 看一次**滤波后的缓冲水位**（约 1.6 秒时间常数）：围绕中点 `cap/2`（4800 帧）设 `±cap/16`（±600 帧）零偏置死区，死区外给出按比例计算的 `target_bias`（上限 `±1500 ppm`），`bias_ppm` 每 200 ms 以不超过 `30 ppm` 平滑追随 `target_bias`（停播、重置或回到死区即平滑归零）。这彻底消除了早期版本“水位回死区后偏置保持 `+1500 ppm` 不归零、每 60 秒抽干一次缓冲”的自激振荡。
- 时间戳缺口补静音时保留当前包所需环形缓冲空间（`nframes * 128`），避免补静音挤满缓冲造成真实音频 `pcmdrop`。

### 3.11 调试开关与日志含义

播放期间串口每 2 秒输出：

- `A2DP: N pkts F frames B bytes lost L over T ms (K kbps)`：收到的包数、帧数、字节数、A2DP 序号缺口数、平均码率。
- `audio: fill X/9600 underruns U blocks N qdrop Q pcmdrop P decerr E dec_max M us rate err R ppm`：环形缓冲水位、欠载次数、已送出的 I2S 块数、消息队列丢包、环形缓冲溢出丢帧、解码错误、单包最长处理时间、codec 速率误差。
- `LLSTAT ok bad miss late tx paybad micbad resp max/avg`：链路层统计。`ok` 是收到有效包头的次数，`miss` 是没有收到任何东西的接收窗口数（包括主机本来就没发的槽），`bad` 是包头校验失败，`paybad` 是负载校验失败，`late` 是应答超时，`micbad` 是 MIC 校验失败。
- `LLTYPES null poll dm1 dh1 other`：收到的各种基带包类型的累计计数。
- `CHMISS%`（每 10 秒一行）：79 个跳频信道各自的"空槽比例"，两位十进制，用来判断干扰是集中在某些信道还是均匀分布。

---

## 4. 与参考文档的对照

参考文档写于实现之前，是一份"难点与折衷"分析。下表逐项对照实际结果。

### 4.1 技术难点

| 参考文档的判断 | 实际结果 |
|---|---|
| 必须用 `Nrf_1Mbit` 模式（频偏 ±170 kHz，调制指数 0.34），BLE 1M 模式的 ±250 kHz 超出 BR 要求 | 采用 `Nrf_1Mbit`；电脑和 iPhone 能正常解调我们的信号、我们也能解调它们。**没有用综测仪测过 Δf1avg / Δf2max / Δf2avg，射频指标仍是未验证项** |
| 前导码固定 8 位交替码，与 BR 4 位前导不兼容 | 如预期：硬件前导加同步字前 40 位，其余 24 位放进 payload 发出，接收端软件二次校验 |
| 接收同步是最大的物理层风险（BR 同步字不是交替码，AGC 能否锁定要实验验证） | 在 Intel 适配器（Windows）和 iPhone 上都能稳定接收；没有在更多手机和不同射频环境下系统验证 |
| 单包上限 255 字节，能容纳 DH3，容纳不了 DH5 | **没有实现 DH3**。只用 DM1/DH1（单时隙），通过特性位不声明多时隙，主机只发 1 时隙包。实测 DH1 加密包已能跑到约 134 kbps，足够承载 SBC |
| 每个时隙要完成跳频计算、重配射频、收包、校验、回包，依赖 TIMER + PPI | 如预期：用 TIMER4 比较事件经 PPI 触发 `RXEN/TXEN`；加密之后时间预算变得很紧，用 BCMATCH、预计算和"先预约发射再构造包体"才满足（见 3.6） |
| 时钟同步：28 位本地时钟、每收到一个包重新校准 | 如预期：以主机的包起始为基准，每个有效包重新同步 `t_ref/clk_ref`；时间基准是 HFCLK 驱动的 TIMER4（1 MHz），没有使用低功耗时钟，也没有单独做晶振漂移补偿 |
| 基带包处理全部由软件完成（BCH 同步字、1/3 FEC、HEC、白化、CRC、2/3 FEC、ARQ） | 全部实现并用真实设备验证 |
| 跳频：多种序列；AFH "实际上必须实现" | 跳频内核（inquiry/page/连接态）已实现；AFH 内核函数已写，但 LMP 层**没有接上 `LMP_SET_AFH`**，仍按 79 信道跳频。**我们的 LMP 特性里没有声明"AFH 能力从机"（第 4 字节 bit3 为 0）**，按规范主机不会对我们使用 AFH；2026-10-29 的信道统计里 79 个信道的空槽比例基本一致，也没有显示被干扰的信道，所以目前没有证据表明 AFH 是丢包的原因，是否仍要实现 AFH 取决于以后的测试 |
| 建链：inquiry scan、page scan、角色切换要能处理 | inquiry scan（奇数 X）、page scan、FHS 都已实现；没有 EIR；角色切换请求落入默认分支回"不接受" |
| LMP：优雅拒绝 sniff、SCO、EDR 切换 | 已做：默认分支回 `LMP_not_accepted`（或扩展形式） |
| SSP：Just Works，P-256/P-192，CryptoCell-310 可加速 ECDH 和 AES | SSP 已实现（P-256，通过 PSA Crypto）；**没有专门检查 PSA 后端是否由 CryptoCell-310 承担**。AES 用的是 ECB 外设而不是 CryptoCell |
| 链路加密两条路线（E0 或 Secure Connections + AES-CCM），BR 包格式与 nRF CCM 外设不匹配，需要借助 ECB 自行组装 | 选择 **Secure Connections + AES-CCM**，用 ECB 自行组装 CCM，与参考文档预测一致；没有实现 E0 |
| 链路密钥存储与回连 | **没有实现**：密钥只在 RAM，DK 复位后需要重新配对 |
| 主机栈复用 Zephyr 的 BR/EDR 栈，用虚拟 HCI 接入 | 如预期；包含 L2CAP、SDP、AVDTP、A2DP Sink；**没有 AVRCP** |
| 音频链路：SBC 解码、抖动缓冲、时钟漂移补偿、I2S 输出 | **已实现（2026-10-28）**：软件 SBC 解码、200 ms 环形缓冲加 100 ms 起播预填、基于 32 kHz 晶振的 codec PLL 频率伺服加水位偏置（时钟漂移补偿）、I2S 到 TLV320。**参考文档没有预见到 nRF52840 只有 4 MHz MCK、codec PLL 输入过低导致速率不准的问题**（见 3.10） |
| 系统调度：链路层硬实时，最高优先级 | 如预期：链路层在 RADIO/TIMER4 中断里完成；控制器线程优先级 `K_PRIO_PREEMPT(2)` |
| 调试工具有限（没有空口嗅探仪） | 如预期：见 3.8 |
| 认证与合规：无法通过 SIG 认证 | 没有涉及，仍成立 |

### 4.2 折衷项

| 折衷项 | 参考文档的建议 | 实际做法 |
|---|---|---|
| 只做 BR，放弃 EDR | 硬件决定 | 一致 |
| 最多 3 时隙包 | 不声明 5 时隙，只用 DH1/DH3 | 比计划更保守：只用 1 时隙（DM1/DH1） |
| 只做从机、单连接 | 拒绝角色切换 | 一致：空口只有一条 ACL 链路。`BT_MAX_CONN` 原为 1，2026-11-10 起改为 2，不是为了多连接，而是让 L2CAP 信令缓冲池有 2 个缓冲区（见第 7 节） |
| 只支持 SBC，限制 bitpool | 中等 bitpool | SBC Sink 端点现注册为 bitpool 2–14（由原 2–16 调低，兼顾音质与 1-slot DH1 带宽余量，48 kHz 约 122 kbps） |
| 优先 DH 而非 DM | 省去 2/3 FEC 的软件开销 | DM1 与 DH1 都实现了；加密后应答短包用 DM1 |
| 精简 LMP | 不做 sniff、hold、SCO/eSCO | 一致 |
| 只实现一条安全路线 | E0 与 AES-CCM 二选一 | 选了 AES-CCM；**代价是不支持不具备 Secure Connections 的音源** |
| 必须实现 AFH | 增加复杂度 | **未完成**，见遗留问题 |
| 误同步率与匹配位数 | 硬件 40 位，其余软件校验 | 一致 |
| 抖动缓冲 | 按延迟与 RAM 设定 | 已实现：环形缓冲 9600 帧（48 kHz 下 200 ms），起播与欠载后重新预填约 100 ms；延迟约 100–150 ms |
| 待机功耗与回连速度 | 调整 page scan | 没有评估 |
| 与 BLE 并发 | 放弃或互斥 | 放弃，没有任何 BLE 功能 |
| 放弃官方认证 | 接受商业风险 | 仍成立 |

### 4.3 总体评价

参考文档的判断大体准确：接收同步、时序、安全、互操作四个"高风险"项都被验证是真正的难点，而且难点集中出现在**加密之后的时序预算**上，这一点参考文档只笼统地提到"软件校验与解码都在一个时隙内"，没有预见到 AES-CCM 的计算量会成为瓶颈。参考文档没有提到、实际花了很多时间的有两点：一是 LMP 扩展特性里主机 SSP 支持位的细节（3.4），二是规范里"长度字段不含 MIC"这种容易被忽略的约定（3.5）。

---

## 5. 遗留问题

1. **iPhone 多设备微网场景下的 1-slot 容量限制（详见第 6、8 节）。** 2026-11-16 飞行模式离线电影对照与 LL 快照已查明：测试用 iPhone 同时连接 Apple Watch 时，主机在同一微网内向另一 `AM_ADDR` 发包（`BADAM`）并造成连续 10–15 ms 空槽，单时隙 DH1 在 `bitpool=16` 下无足够余量吸收；将最大 `bitpool` 调至 `14`（Windows PC 48 kHz 双板全零错误）或 `12`（iPhone + Apple Watch 连续 10 分 48 秒仅丢 0.11%）已大幅缓解，彻底解决仍需支持 DH3 多时隙包。
2. **AFH 没有接上。** `LMP_SET_AFH` 目前被直接忽略（`br_ctrl.c` 中 `case LMP_SET_AFH: break;`，没有任何日志）。因为我们没有声明 AFH 能力从机，按规范主机不应对我们使用 AFH，且信道统计显示各信道空槽比例均匀，目前**没有证据**表明它与丢包有关。若以后日志证明主机仍发送 `LMP_SET_AFH`，`br_hop_set_afh()` 已经写好，只需在 `br_ctrl.c` 里解析信道表和生效时刻（instant）并在指定时刻切换。建议先加一行常驻日志观察。
3. **超长时与多环境稳定性数据仍可补充。** 双平台正常版均已通过 Windows PC 11–16 分钟单一连续流全零错误回归（54L15 11 分 25 秒、52840 16 分 05 秒），但尚未做小时级耐久测试、高频反复断连重连压测与复杂射频环境测试。
4. **52840 响应时间余量仍偏薄，54L15 余量充裕。** 52840 上 `resp max = 569 us`、`avg = 535 us`（截止约 `571 us`）；54L15 上得益于 128 MHz M33 与软件 AES，`resp max = 529 us`、`avg = 496 us`，余量明显更宽。两者在 11–16 分钟测试中均 `late = 0`。
5. **52840 4 MHz MCLK 下的偶发 codec PLL 失锁。** 改用 `R=1, J=21/22` 后 52840 的时钟精度与抖动已接近 32.768 kHz RTC 量化极限（`0 / ±30 ppm`），但 2026-11-26 实测中第 4 次重启空闲 25 秒时仍出现一次 `blocks` 停走（无 I2C 报错）。原因是 4 MHz MCLK 低于 TI 同系列 codec 小数分频推荐的 10–20 MHz 下限；nRF54L15 使用 16 MHz MCLK 无此问题。若要在 52840 上彻底消除，需外接 10–20 MHz MCLK 或增加 I2S 停走看门狗自动重配 codec。另外，**nRF54L15 Revision 1（QFAA-B00）存在音频时钟链路启动异常，生产/开发请使用 Revision 2**。
6. **没有 AVRCP。** 手机/电脑上的播放控制、音量同步不可用。
7. **只支持 Secure Connections + AES-CCM。** 不支持 E0 和传统 PIN 配对，不具备 Secure Connections 的老设备无法使用；MIC 连续失败的处理（规范 9.5：3 次触发密钥刷新，第 4 次断开）没有实现；加密暂停/恢复（key refresh）没有实现。
8. **链路密钥不保存。** DK 每次复位都要在电脑上删除旧设备再重新配对；没有"回连已配对设备"的流程。
9. **inquiry 的限制。** 没有发送 EIR，inquiry 结果里看不到设备名（要等主机做名称请求才能显示）；只在奇数 X 上响应 inquiry，被搜索到的概率相应降低。
10. **射频指标未实测。** 调制指数、Δf1avg、Δf2max、Δf2avg/Δf1avg、接收灵敏度、邻道抑制、与 Wi-Fi 共存都没有用仪器测过；`Nrf_1Mbit` 的高斯滤波 BT 值仍是未知项。
11. **兼容性测试范围小。** 只在一台 Windows 电脑（Intel 适配器）和一部 iPhone 上验证过；安卓和更多芯片厂商的手机、不同系统版本都没有测。
12. **Windows 侧的不稳定行为。** 配对第一次常常没有空口动作，偶尔需要重启 Windows 才能恢复媒体包（见 3.9）。固件侧没有发现问题，但没有彻底查清 Windows 方面的原因。
13. **L2CAP 信令缓冲池只靠调大规避（2026-11-10）。** iPhone 点 Disconnect 死机已通过 `CONFIG_BT_MAX_CONN=2` 解决（见第 7 节），但 SDK 里 `l2cap_br.c` 仍有 9 处 `bt_l2cap_create_pdu(&br_sig_pool, 0)` 不判空，一次要发的信令包超过 2 个时理论上还会再崩。稳妥做法是给这些调用补上 NULL 判断，并把池调大（例如 `CONFIG_BT_MAX_CONN * 4`）；这要改 SDK 源文件，目前没有做。
14. **杂项。** 设备地址（`DEV_LAP/UAP/NAP`）和设备名是写死的；没有角色切换、sniff、SCO/eSCO、多点连接；功耗没有评估；无法通过蓝牙 SIG 认证，射频法规认证（FCC/CE/SRRC）需自行完成。

---

## 6. iPhone 播放卡顿的调查（2026-10-28 至 29，未结案）

**现象。** 用 iPhone 16（44.1 kHz，SBC 配置 `0x21 0x15`，每包 12 帧）播放，开始后几十秒内严重卡顿，之后恢复；用 Windows 电脑（48 kHz，`0x11 0x15`，每包 8 帧）全程流畅。两者的 SBC 比特池都是 16，码率分别约 124 kbps 与 134 kbps，所以**不是码率或采样率造成的**。用户一度怀疑与 44.1 / 48 kHz 有关，对比日志后排除。

**排除的原因（有日志支撑）。**

| 假设 | 判断依据 |
|---|---|
| 解码跟不上、缓冲设计不对 | `decerr` 一直为 0；解码线程不是瓶颈；电脑上同样代码、同样缓冲全程 `underruns 0` |
| 加密或我们的应答来不及 | `late=0`、`micbad=0`、应答平均约 534 µs，两个设备下都一样 |
| 校验失败多 | `bad` 与 `paybad` 在两个设备下都只占约 0.2% |
| 某些频道被干扰 | `CHMISS%` 显示 79 个信道的空槽比例基本一致，没有集中在某一段 |
| 主机改用了 DM1 小包导致容量不够 | `LLTYPES` 显示几乎全是 DH1，卡顿阶段 `dm1` 每 2 秒只增加十几个；`null` / `poll` 也很少 |
| 没处理 AFH | 我们没有声明 AFH 从机能力；各信道空槽均匀；没有收到 `LMP_SET_AFH` 的证据（目前只是被忽略，没有日志） |

**数据特征。**

- 卡顿阶段：每 2 秒收到约 800 个有效包头（其中约 780 个 DH1），空槽比例 40%–72%（刚开始最高），A2DP 序号每 2 秒缺约 45 个，吞吐约 30 kbps，缓冲水位长期在 0–3000 帧。
- 恢复阶段：每 2 秒约 1250 个有效包头，空槽比例约 23%，序号不再缺失，吞吐升到 40–50 kbps 以上（补发积压的数据），缓冲水位恢复到 6000 帧以上。
- 电脑：每 2 秒约 1350 个有效包头，空槽比例约 15%，吞吐稳定 134 kbps。

也就是说，卡顿阶段的链路是"主机只在约一半的发送机会里发数据"，我们这边收到的包是干净的，但数量不够，主机因此来不及发完、放弃重传，A2DP 序号出现缺口。

**当前最可能的解释（尚未证实）：** iPhone 的蓝牙与 Wi-Fi 共用同一个 2.4 GHz 射频，视频/流媒体 App 在开头会通过 Wi-Fi 大量缓冲，此期间蓝牙只能分到一部分空中时间；缓冲完成后 Wi-Fi 变空闲，蓝牙恢复满速。这与"开头几十秒卡、之后好"的现象吻合，也解释了为什么电脑不受影响。

**容量背景。** 当前只用单时隙包：DH1 每包最多 27 字节，理论上每秒最多约 800 个包、约 172 kbps；电脑上约 680 个包/秒、134 kbps，已经用掉其中约 80%。主机时间被抢走一半时，剩余容量不足以承载约 124 kbps 的音频，所以一定会丢。

**下一步建议。**

1. **先验证共存假设（不需要改代码）：** iPhone 开飞行模式再手动打开蓝牙，播放手机里已下载的本地音乐，看开头卡顿是否消失。
2. 如果确认是共存问题，两条路线：
   - 快速但牺牲音质：把 SBC Sink 端点声明的最大 bitpool 从 16 降到 10 左右（`main.c` 里的 `BT_A2DP_SBC_SINK_EP`），码率约 91 kbps，主机只拿到一半空中时间也勉强够。
   - 彻底但改动大：支持 DH3 / DH5 多时隙包。在 `local_feat_air` 第 0 字节声明 3 时隙、5 时隙（bit0、bit1），并修改 `br_ll.c` 的接收窗口、长度解析、应答时序（多时隙包期间保持同一信道，应答推迟到包结束后的下一个槽）和 RX 缓冲。同样的数据占用的空中时间约为 DH1 的一半。
3. 在 `br_ctrl.c` 的 `LMP_SET_AFH` 分支及默认分支加常驻日志，确认 iPhone 是否发送 AFH 或其它我们没有处理的 LMP 命令。
4. 在接收路径里统计"重复收到的包"（`dup`），区分"主机因为没收到我们的 ACK 而重发"和"主机根本没在发"。
5. 对比不同音源：本地音乐 / 在线视频、Windows 强制 44.1 kHz，再加一部安卓手机。

---

## 7. iPhone 点 Disconnect 后死机的调查与修复（2026-11-10，已解决）

**现象。** 用 iPhone 配对并播放后，在 iPhone 上点 Disconnect，板子必然死机；用 Windows 电脑配对后断开则没有这个问题。

**抓到的日志。** 抓 COM3，死机前最后一行是 `a2dp disconnected`，随后：

```
***** MPU FAULT *****
  Data Access Violation
  MMFAR Address: 0x10
r0/a1:  0x0000000c ...  r14/lr: 0x0001de49
Faulting instruction address (r15/pc): 0x0000c81a
```

**定位。** 用 `arm-zephyr-eabi-addr2line` 把 PC、LR 解析到构建目录里的 `zephyr.elf`：

- PC `0xc81a` → `net_buf_simple_add()`（`lib/net_buf/buf_simple.c:64`）
- LR `0x1de49` → `bt_l2cap_br_chan_disconnect()`（`subsys/bluetooth/host/classic/l2cap_br.c:4690` 附近）

`r0 = 0xc` 恰好是 `&buf->b` 在 `buf == NULL` 时的偏移，`MMFAR = 0x10` 是 NULL 加偏移，所以是 `buf = bt_l2cap_create_pdu(&br_sig_pool, 0)` 返回了 NULL，代码没有判空就直接 `net_buf_add(buf, …)`。

**根本原因。**

1. `br_sig_pool`（BR/EDR 信令包缓冲池）的大小就是 `CONFIG_BT_MAX_CONN`（`l2cap_br.c:190`），我们的配置是 **1**，整个池只有 1 个缓冲区。
2. `bt_l2cap_create_pdu_timeout()` 在系统工作队列线程里会把超时强制改成 `K_NO_WAIT`（`l2cap.c:708-711`），池空了立刻返回 NULL，不会等待。
3. 区别在于**谁先关媒体通道**：
   - **电脑**：先自己关掉 AVDTP 媒体通道，再断信令通道。日志里 `stream released` 在 `a2dp disconnected` 之前。到 `avdtp_release_work` 运行时没有媒体通道要关，板子不用主动发 L2CAP 断开请求。
   - **iPhone**：先断 AVDTP 信令通道，媒体通道还开着。日志里 `a2dp disconnected` 在 `stream released` 之前。信令通道断开后 `avdtp_release_work`（`avdtp.c:1775`）在系统工作队列里发现媒体通道仍有效，调用 `avdtp_media_disconnect()` → `bt_l2cap_chan_disconnect()` 由板子**主动**发 L2CAP 断开请求，这一步要从只有 1 个缓冲区的池里取包，取不到就崩。

**修复。** `prj.conf` 里一行：

```
CONFIG_BT_MAX_CONN=2
```

信令池变成 2 个缓冲区。

**验证（板子 SN 001050284305）。**

| 次序 | 音源 | 断开顺序 | 结果 |
|---|---|---|---|
| 修复前 | iPhone | `stream suspended` → `a2dp disconnected` →（没有 `stream released`） | MPU FAULT |
| 修复后 | iPhone | `stream suspended` → `a2dp disconnected` → `stream released` → `ACL disconnected (reason 0x13)` → `LM: baseband down (0)` | 正常，板子继续运行 |
| 修复后 | 电脑 48 kHz | `stream suspended` → `stream released` → `a2dp disconnected` → `ACL disconnected` | 正常 |
| 修复后 | 电脑 44.1 kHz | `stream released` → `a2dp disconnected` → `ACL disconnected` | 正常 |

电脑也会自己切到 44.1 kHz，所以不能按采样率区分音源，是 iPhone 还是电脑要看断开顺序。

**没有验证的部分。** 没有抓空口包，"iPhone 先断信令通道"是从串口日志里的事件顺序推断出来的；崩溃时也没有用 GDB 取完整调用栈，只确认了 PC、LR 和上面这条链路。不过修复后两种断开顺序都能通过，说明判断是对的。

**局限。** 这是调大缓冲池的规避办法，不是根治。SDK 里 `l2cap_br.c` 还有 9 处同样不判空的 `bt_l2cap_create_pdu(&br_sig_pool, 0)`（约在 1634、1819、2260、2454、3814、4426、4633、4820、5150 行），详见遗留问题第 13 条。SDK 文件这次没有被修改，只改了 `prj.conf`。

**调试方法（以后复用）。**

1. 用串口技能 `nordicsemi-uart-monitor` 的 `uart_server.py` 抓 COM3 并写日志文件。本机没有 `uv`，直接用 `python` 运行，**不要加 `-I`**（隔离模式找不到装在用户目录里的 `pyserial`）。
2. 复现死机，从日志里取出 `MPU FAULT` 的 PC、LR、MMFAR。
3. 对着**与烧录固件一致**的 `zephyr.elf` 做地址解析：

```powershell
arm-zephyr-eabi-addr2line.exe -f -i -p -e <build>\<应用名>\zephyr\zephyr.elf 0xc81a 0x1de48
```

   工具在 `C:\ncs\toolchains\4f5b6ad6dd\opt\zephyr-sdk\gnu\arm-zephyr-eabi\bin\`。LR 减 1 以落在调用指令上。
4. 构建（pristine，工具链用构建元数据里记录的 `4f5b6ad6dd`；应用构建目录是 sysbuild 布局，产物在 `build\a2dp_sink_nrf1M_sw_br\zephyr\`）：

```powershell
nrfutil sdk-manager toolchain launch --toolchain-bundle-id 4f5b6ad6dd --chdir C:\ncs\classic -- `
  west build -p -b nrf52840dk/nrf52840 -d <应用目录>\build <应用目录>
```

5. 烧录（`nrfutil` 运行器默认不整片擦除，只擦固件用到的区域，烧完自动复位）：

```powershell
nrfutil sdk-manager toolchain launch --toolchain-bundle-id 4f5b6ad6dd --chdir C:\ncs\classic -- `
  west flash --no-rebuild -d <应用目录>\build --dev-id 1050284305
```

**测试注意。** 烧录后旧的配对记录失效，iPhone 和电脑都要先删除旧设备再重新配对；为避免干扰，测一个音源时把另一个音源的蓝牙设备删掉，防止它自动回连。

---

## 8. nRF54L15 双平台移植与 P5/P6 稳定性收尾（2026-11-10 至 2026-11-26，已完成）

详细逐日记录见 `PORT_nRF54L15_PLAN.md`。以下汇总移植架构改造与稳定性修复的关键结论：

### 8.1 平台抽象与关键移植点

1. **硬件抽象层 `src/br_hw.h`**：将 RADIO 裸寄存器访问迁移为 `nrfx` HAL，PPI 统一改用 `nrfx_gppi`，定时器通过 `nrfx_timer` 抽象（52840 用 `TIMER4` 16 MHz / prescaler 4，54L15 用 `TIMER10` 32 MHz / prescaler 5，统一保持 1 MHz 计数），两块板共用全部 625 µs 时隙逻辑。
2. **时序常数零标定跑通**：54L15 直接采用 `TX_RAMP_US=40`、`RX_GUARD_US=40` 即与 52840 打平，无需额外 trim 扫描。
3. **软件 AES 在 54L15 上反而更快**：54L15（128 MHz Cortex-M33）跑纯软件 AES 单块约 6.4 µs、339 B CCM 约 322 µs、17 B CCM 约 49 µs，全面优于 52840 硬件 ECB（339 B `476 us`、17 B `71 us`），响应时间余量放大到约 42 µs（`resp max 529 us`）。
4. **修复 ISR 中调用 `sys_rand32_get()` 的平台陷阱**：54L15 熵源走 PSA CRACEN（需获取 `k_mutex`），在 RADIO ISR 中调用会破坏线程超时链表导致 MPU FAULT；已改为在 `br_ll_init()` 线程上下文取种子、ISR 内使用 `xorshift32`。
5. **54L15 芯片版本要求**：Rev1（QFAA-B00）存在音频时钟链路启动异常；换用 **Rev2（`id=1c rev=02`）** 后 I2S/codec 启动、提示音与长时播放全部正常。
6. **双板设备地址分离**：52840 保持 `A1:B2:47:3A:2B:1C`，54L15 使用 `A1:B2:47:3A:2B:54`，避免 Windows 按 BD_ADDR 合并缓存记录。

### 8.2 P5 / P6 长播稳定性核心修复（已合入共享源码）

1. **统计线程优先级降级为 10**（`stats: thread priority 10`）：避免每 2 秒串口打印与 `CHMISS%` 输出抢占优先级 9 的 SBC 解码线程。
2. **阻尼比例伺服 + 空闲偏置归零 + 缺口静音预留空间**：消除早期死区保持 `+1500 ppm` 导致的每 ~60 秒周期性抽干欠载，播放期和空闲期 `rate error` 均收敛稳定。
3. **`conn_arm_rx()` 防交替 `SKIP` 修复**：将 `ll.c.miss > 16` 的窗宽加成由 `400 us` 收紧至 `200 us`，消除长静默期的交替时隙跳过。
4. **SBC `max_bitpool` 调整为 `14`**：在保证可接受音质的同时为 1-slot DH1 留出抗微网调度抖动的带宽余量（48 kHz 122 kbps）。
5. **52840 codec PLL `R=1, J=21/22` 合规修复**：两块芯片统一满足 SLAS671C 小数模式 `R=1` 要求，`audio_out_servo()` 改为按 `j_nominal * 10000 + d_nominal` 动态缩放。

### 8.3 双平台正常版最终验收对比

两块板均使用完全同一份源码、关闭 `debug_assert.conf` 调试断言与 `LLTRACE` 诊断编译，以 Windows PC 48 kHz（`sbc 11 15 bitpool 2-14`、`122 kbps`）作音源实测：

| 指标 | nRF54L15 DK Rev2 (`001057771714`) | nRF52840 DK (`1050284305`) |
|---|---|---|
| 实测日期与日志 | 2026-11-24，`handoff/p6_54l15_release_20261124.log` | 2026-11-26，`handoff/p6_52840_release_20261126.log` |
| Flash / RAM | `215,740 B` (13.82%) / `132,080 B` (50.38%) | `211,204 B` (20.14%) / `133,832 B` (51.05%) |
| 单一连续流时长 | **11 分 25.6 秒**（`685,623 ms`） | **16 分 05.0 秒**（`965,026 ms`） |
| 媒体包 / 音频量 | `32,133 pkts` / `10.54 MB` | `45,233 pkts` / `14.84 MB` |
| `lost / underruns / qdrop / pcmdrop / decerr` | **全 0** | **全 0** |
| `late / micbad` | **全 0** | **全 0** |
| `dec_max` | `2907 us` | `7049 us` |
| `resp max / avg` | `529 us / 496 us` | `569 us / 535 us` |
| 播放期 `rate err` | `[-142, +137] ppm` | `[-143, +259] ppm` |
| 断连后 `audio idle` | `0 ~ +24 ppm` | `-30 ~ +30 ppm` |

---

## 9. nRF54L15 RX-only 三槽（DM3 / DH3）实验实现与 D1–D7 验证（2026-11-27 至 2026-12-22）

在分支 `feat/nrf54l15-dm3-dh3`（基线提交 `c56ea224b76d6264e678e238134247df3441b145`）上，按《[nRF54L15_DM3_DH3_综合实施方案.md](./nRF54L15_DM3_DH3_综合实施方案.md)》分阶段完成 **D1–D7** 全部研发与实机探索。所有修改严格限定于本应用目录，**SDK 零改动**，两块板继续共享同一份应用源码。

### 9.1 架构、模块与 Kconfig 隔离

1. **三层 Kconfig 隔离（`Kconfig`）**：
   - `CONFIG_BR_SW_3SLOT_RX_CAPABLE`：平台内部资格标志，仅在 `SOC_NRF54L15_CPUAPP` 默认启用，nRF52840 永远为 `n`。
   - `CONFIG_BR_SW_3SLOT_RX_EXP`（默认 `n`）：显式实验开关（由 `handoff/exp_3slot.conf` 开启），仅在启用时将空口 LMP/HCI Page 0 byte 0 从 `0x1C` 置为 `0x1D` 并允许下行三槽协商；普通构建与 `handoff/debug_assert.conf` 默认保持关闭。上行 TX 始终保持 1-slot（27 B）。
   - `CONFIG_BR_SW_SBC_MAX_BITPOOL`（依赖 `BR_SW_3SLOT_RX_EXP`，默认 `14`，范围 `14–53`）：仅用于 54L15 三槽实验构建的 SBC 最大 bitpool 配置；非实验构建与 52840 通过 `BUILD_ASSERT` 严格锁定为 `14`。
   - `CONFIG_BR_SW_DIAG`（`ASSERT=y` 时默认 `y`，否则 `n`）：将诊断与选择性跟踪与三槽实验通告解耦。
2. **基带、流水线 CCM、调度、LMP 与媒体容量模块**：
   - `src/br_bb.c/.h`：支持 1 B / 2 B 负载头解析（先以 16 bit 校验上限再缩窄，避免 `256` 截断为 `0`）、DM3/DH3 整包及分段（56 码字 / 70 B / bit 922 中点）2/3 FEC、白化与 CRC16 校验。
   - `src/br_sec.c/.h`：54L15 专用分段流式 AES-CCM 工作区（静态 12 块密钥流 `192 B` + 中点 CBC-MAC 衔接），保留全部 Core 5.4 Part G 规范向量自检（开机微基准：DM3 121 B `prep/mid/tail = 74/29/30 us`，DH3 183 B `101/57/30 us`）。
   - `src/br_sched.c/.h` 与 `src/br_ll.c/.h`：54L15 连接态长 RX 窗（`STATLEN=MAXLEN=208 B`），头/中/尾三段 BCMATCH + 短包 `112→114` 定时兜底 + 严格“每包仅 finalize 一次 / 仅提交一次”ARQ 与 `k+3`（`+1875 µs`）应答预约；`BR_ACL_RX_MAX` 54L15 为 `183 B`、52840 仍为 `27 B`；上行 `BR_ACL_TX_MAX` 双板固定 `27 B`。
   - `src/br_lmp_slot.c/.h` 与 `src/br_ctrl.c`：双向 `LMP_MAX_SLOT` / `LMP_MAX_SLOT_REQ` 校验、TID 保留、队列满重试与安全拒绝（不支持 5-slot）。
   - `src/br_media.c/.h` 与 `src/main.c`：仅 54L15 按 `BT_L2CAP_RX_MTU - 12` 派生 `PKT_MAX = 1005 B`（`1021 - 4 - 12`，容纳 bitpool 32 13 帧 `1002 B`），先验 `buf->len` 再读头，新增独立 `oversize` / `short_drop` 计数与实际 SBC 帧 bitpool/帧长解析，避免“收到 RTP”掩盖未送解码。52840 维持原 `PKT_MAX = 1000`。
3. **离线主机单元测试（`tests/` → `build_dm3/d7_host_test/`）**：
   - 共 5 套生产代码直连单元测试（`test_br_bb`、`test_br_ccm`、`test_br_sched`、`test_br_lmp_slot`、`test_br_media`），经 `ziglang cc` 以 `-O2` 与 `UBSan` 双配置运行，**10/10 全部 PASS（4,451 项检查 0 失败）**。

### 9.2 资源占用与双板构建对比（NCS v3.4.1 / 工具链 `4f5b6ad6dd`）

| 构建目录（`C:\ncs\classic\build_dm3\`） | 目标与配置 | Flash (B) | RAM (B) | 关键静态符号与验证状态 |
|---|---|---:|---:|---|
| `base_52840` | 52840 基线（`c56ea224`） | `211,196` | `133,833` | `rxbuf=52`, `_k_fifo_buf_ev_q=936`, `_k_fifo_buf_pkt_q=6048`, `m=1008`, ISR 栈 `2112`（P6 实测 16 分钟 0 错） |
| `d7_52840` | 52840 共享源码 D7 最终版 | `211,292` | `133,987` | 相对 `d5_52840` **+0 B / +0 B**；全部窗口/队列/`PKT_MAX=1000`/`bitpool=14` 与基线一致；**已上板实测回归通过（2026-12-22，10.9 min 单槽 DH1，详见 9.3(3)）** |
| `base_54l15` | 54L15 基线（`c56ea224`） | `215,732` | `132,082` | P6 实测 11.4 分钟 0 错 |
| `d7_54l15_noexp` | 54L15 默认构建（`EXP=n, BP=14`） | `231,232` | `139,640` | `rxbuf=216`, `_k_fifo_buf_ev_q=4680`, `_k_fifo_buf_pkt_q=6096`, `m=1016`, ISR 栈 `2048`（相对 D5 `+876 B Flash / +88 B RAM`，仅编译核验） |
| `d7_54l15_exp_bp16` / `bp24` / `bp32` | 54L15 release 实验档（`EXP=y, ASSERT=n`） | `231,232` | `139,640` | **均已上板实测**（`bp24` 完成双源 ≥10 分钟长播） |
| `d7_54l15_exp_assert` | 54L15 诊断断言版（`EXP=y, BP=14, ASSERT=y`） | `296,824` | `143,840` | 相对 `d5_54l15_exp_assert` `+892 B Flash / +88 B RAM`（仅编译核验；D5 同架构 assert 版已实测通过） |

### 9.3 实机验证汇总（nRF54L15 DK Rev2，`001057771714`，日志位于 `build_dm3/d5_logs`、`d6_logs`、`d7_logs`）

#### (1) D6 同码率 A/B 对照（`bitpool=14`，同板、同音源、无 debug assert）

| 场景与对比组 | 日志 | 时长 / 码率 | 主包型与空口分片 | `lost / underruns / qdrop / pcmdrop / decerr` | `late / micbad / min_slack` | 结论 |
|---|---|---|---:|---|---|---|
| Win 48k · A1 1-slot | `d6_a1_noexp_win_20261204.log` | `337.0 s` 正常段（`419.5 s` 全 RF）/ `122.98 kbps` | DH1 `255,582` 交付（`max 27`），`13.00/包` | 正常段全 `0`；`337–339 s` 偶发 1 次 I2S `blocks=89081` 停摆致后段无声（软复位恢复） | `0 / 0 / 79 us` | 正常段音频全 0 错 |
| Win 48k · B1 3-slot | `d6_b1_exp_win_20261204.log` | `291.0 s` / `122.98 kbps` | DM3 `40,916` 交付（`max 121`），`3.01/包` | **`0 / 0 / 0 / 0 / 0`** | **`0 / 0 / DM3 51 us`** | 分片降 `4.3×`，全 0 错持平 |
| iPhone 44.1k 共存 · A2 1-slot | `d6_a2_noexp_iphone_coex_20261204.log` | 等时长 `240.8 s`（全段 `316.8 s`）/ `110 kbps` | DH1 `172,205` 交付（`max 27`），`19.34/包` | 等时长 **`58 / 18 / 0 / 99 / 0`**（全段 `176 / 42 / 0 / 101 / 0`） | `0 / 0` | 主观明显卡顿 |
| iPhone 44.1k 共存 · B2 3-slot | `d6_b2_exp_iphone_coex_20261204.log` | `240.5 s` / `112.98 kbps` | DH3 `19,468`（`max 183`）+ DM3 `1,262`（`max 116`），`3.19/包` | **`0 / 0 / 4(首1.1s) / 0 / 0`** | **`0 / 0 / DH3 75 us, DM3 117 us`** | 分片降 `6.1×`，消除 RTP gap 与 underrun，无卡顿 |

*注：iPhone 共存场景为 Apple Watch 已连接 + Windows Dynamic Lock 开启的本地电影播放，结论严格表述为“在所测多链路共存场景下的相关性及 1-slot 分片供给缺口机制”，不将 Watch/Dynamic Lock 归因为唯一因果。iPhone 断 Watch 单连与在线音源未在 D6 单独覆盖。*

#### (2) D7 `bitpool` 16 → 24 → 32 逐档摸底与候选档（`bitpool=24`）≥ 10 分钟双源长播

| 轮次与场景 | 日志（`d7_logs/`） | 时长 / 实际码率 | 实际 SBC 帧 / `pktmax` | 音频指标 (`lost/und/qdrop/ov/pcmd/decerr`) | DM3 / DH3 新交付与 `min_slack`（`late/micbad`） | 备注与听感 |
|---|---|---|---:|---|---|---|
| bp16 摸底 · Win 48k | `d7_bp16_win_20261211.log` | `225.3 s` / `135.0 kbps` | `bp 16-16`, `flen 45`, `361/1005` | **`0 / 0 / 0 / 0 / 0 / 0`** | DM3 `31,973` (`max 121`, `51 us`), `0/0` | 全程流畅 |
| bp16 摸底 · iPhone 共存 | `d7_bp16_iphone_20261211.log` | `223.0 s` / `123.6 kbps` | `bp 16-16`, `flen 45`, `541/1005` | `21 / 7 / 3 / 0 / 110 / 0`（均在前 `56.7 s`，后 `166 s` 全 0） | DH3 `19,345` (`max 183`, `64 us`), `0/0` | 仅开播初卡顿 |
| bp24 摸底 · Win 48k | `d7_bp24_win_20261211.log` | `183.1 s` / `182.9 kbps` | `bp 24-24`, `flen 61`, `489/1005` | **`0 / 0 / 0 / 0 / 0 / 0`** | DM3 `34,326` (`max 121`, `51 us`), `0/0` | 全程流畅（超 1-slot 极限） |
| bp24 摸底 · iPhone 共存 | `d7_bp24_iphone_20261211.log` | `208.3 s` / `168.0 kbps` | `bp 24-24`, `flen 61`, `733/1005` | **`0`** `/ 1 / 4 / 0 / 3 / 0`（临断开 `t=204 s` 1 次 underrun） | DH3 `23,904` (`max 183`, `75 us`), `0/0` | 全程流畅无卡顿 |
| bp32 摸底 · Win 48k | `d7_bp32_win_20261211.log` | `163.8 s` / `230.8 kbps` | `bp 32-32`, `flen 77`, `617/1005` | `4 / 1 / 0 / 0 / 0 / 0`（`t=146.7 s`） | DM3 `44,709` (`max 121`, `51 us`), `0/0` | 临结束极轻卡顿（逼近 DM3 带宽边界） |
| bp32 摸底 · iPhone 共存 | `d7_bp32_iphone_20261211.log` | `152.2 s` / `212.0 kbps` | `bp 32-32`, `flen 77`, `925/1005` | `0 / 2 / 2 / 0 / 0 / 0`（`t=0.7 s` 与 `56.2 s`） | DH3 `21,839` (`max 183`, `71 us`), `0/0` | 1 次极轻微卡顿 |
| **bp24 长播 · Win 48k（12/12）** | `d7_bp24_long_win_20261212.log` | 主流 **`698.9 s`（11.6 min）** + 重连 `13.3 s` + `40.3 s` / `181.7 kbps` | `bp 24-24`, `flen 61`, `489/1005` | 主流 `224 / 5 / 0 / 0 / 0 / 0`（`t=361–481 s` 空口 `paybad` 飙至 `12.5%` 致 `195/224` 丢包；重连流恢复正常） | DM3 `140,698` (`max 121`, **`47 us`**), `0/0`；触发 1 次 `fb=1` 兜底零错 | 偶尔卡顿（空口物理层误码率突发恶化，疑似 2.4 GHz 同频干扰或链路衰落/遮挡，未用仪表定性），无 I2S 停摆 |
| **bp24 近距复测 · Win 48k（12/13）** | `d7_bp24_long_win_clean_20261213.log` | 初连 `25.5 s` + 重连主流 **`689.8 s`（11.5 min）** / `183.0 kbps` | `bp 24-24`, `flen 61`, `489/1005` | **`0 / 0 / 0 / 0 / 0 / 0`**（`dec_max=4137 us`，`blocks` 严格递增无停摆，断连回 `audio idle` 正常） | DM3 `134,500` (`max 121`, **`51 us`**), `0/0`；整场 `paybad 3.37%`（稳态每分钟 `2.70–4.09%`），`fb=0, skip=0, evqmax=2/24` | 距电脑约 40 cm 桌面无遮挡；上电提示音正常，未专门听感监听，指标全零错误 |
| **bp24 长播 · iPhone 共存** | `d7_bp24_long_iphone_20261212.log` | 主流 **`639.2 s`（10.6 min）** + 重连 `28.0 s` / `168.1 kbps` | `bp 24-24`, `flen 61`, `733/1005` | 主流 **`0`** `/ 2 / 4(首2.3s) / 0 / 17(前21.5s) / 0`（`t=21.5–634.9 s` 连续 **613 s 全 0 错**）；重连流全 `0` | DH3 `76,836` (`max 183`, **`72 us`**), `0/0`；空口 `paybad` 仅 `0.066%` | 仅疑似 1 次轻微卡顿，无 I2S 停摆，断开无崩 |

#### (3) D7 nRF52840DK（`1050284305`）共享源码实机回归（`d7_52840`，2026-12-22）

使用与 54L15 完全同一份应用源码构建的 `d7_52840`（`nrf52840dk/nrf52840`，无 debug assert，日志 `d7_logs/d7_52840_win_20261222.log`），经 `--dev-id 1050284305 --erase-mode ranges` 定向烧录后实测 Windows 48 kHz（`sbc 11 15 bitpool 2-14`）：

- **开机自检与硬件隔离**：`SECSELFTEST failures=0`（`CCM 339 B = 477 us / 17 B = 71 us`），`TIMER4 16 MHz / prescaler 4`，`BD_ADDR A1:B2:47:3A:2B:1C`，短线接 TLV320DAC3100 上电双声提示音正常、耳机听感清晰、BTN 音量调节正常；全程**无任何三槽 LMP 协商**，`LLTYPES null=192 poll=49 dm1=113 dh1=401272 other=0`（纯单槽 DH1/DM1，零三槽污染）。
- **播放与链路层指标**：单一连续流 **`653.30 s`（10.89 min）**，`30,570 pkts` / `244,560 frames` / `10.03 MB` / `122.79 kbps`；**`late=0, micbad=0, qdrop=0, decerr=0`**，`resp max=567 / avg=531 us`（与 P6 基线 `569 / 535 us` 持平），`dec_max=7690 us`，`blocks` 严格单调递增（`16,567 → 146,966`，无 I2S 停摆），整场 `paybad=2,315/401,626`（`0.58%`）；断连流程顺畅回归 `audio idle`（无崩溃）。
- **如实记录的单次波动**：`t=81.5–83.6 s` 期间出现 1 次主机侧瞬时停发（2 秒内 `bad` 增 `0`、`paybad` 仅增 `7`、`late=0`，但 `miss` 突增 `959`），产生 `lost=51 / underruns=1 / pcmdrop=27`；此后 **`t=87.68–653.30 s` 连续 `565.62 s`（9.43 min）全零新增错误**，未影响 52840 原行为零回归结论。

### 9.4 已知边界与未验证项

1. **RX-only 实验定位**：`CONFIG_BR_SW_3SLOT_RX_EXP=y` 仅实现下行 DM3/DH3 接收，上行仍为 1-slot，不等同于完整的 Bluetooth SIG 三槽双向合规实现；默认构建继续保持关闭。
2. **带宽与环境边界**：Windows（Intel 适配器）当前仅发送 DM3（理论 ACL 上限 `387.2 kbps`），在 `bitpool=24`（`183 kbps`）下近距洁净复测（2026-12-13，整场 `paybad=3.37%`）已达成 **11.5 分钟单一连续流全零错误**（`lost=underruns=qdrop=oversize=pcmdrop=decerr=late=micbad=0`），但在空口物理层误码率突发恶化（如 12/12 `paybad ≥ 12.5%`，疑似 2.4 GHz 同频干扰或链路衰落/遮挡，未用仪表定性）下仍会出现 RTP 丢包；`bitpool=32`（`231 kbps`）在 DM3 路径下余量偏紧。所有 54L15 D6/D7 实测均未复现 `oversize > 0`、`late > 0` 或 `micbad > 0`（D7 全部 9 组实测均未复现 D6 A1 的 I2S `blocks` 停摆）。
3. **尚未验证项（均属可选 P1 对照）**：iPhone 断 Apple Watch 单连（本地）与 Wi-Fi 在线流媒体对照、54L15 `d7_54l15_noexp` D7 默认构建实机冒烟尚未补测（`d7_54l15_noexp` 已完成 pristine 编译与 map 核验；同架构 D6 A1 `noexp` 此前已实测通过）。



