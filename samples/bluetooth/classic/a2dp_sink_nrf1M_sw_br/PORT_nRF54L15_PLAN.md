# a2dp_sink 双平台移植计划：nRF52840DK + nRF54L15DK

状态：已完成（2026-11-26，P0–P6 全部验收通过；双板共用同一份源码，正常版均已通过 11–16 分钟单一连续流全零错误回归）。
目标：让 `zephyr/samples/bluetooth/classic/a2dp_sink_nrf1M_sw_br`（原 `a2dp_sink_nrf52840`，P6 收尾已重命名）以**同一份源码**同时构建并运行于
`nrf52840dk/nrf52840` 与 `nrf54l15dk/nrf54l15/cpuapp`。

---

## 0. 结论先行（可行性）

**可行，无硬性阻塞项。** 已逐条核实本工程用到的全部硬件能力在 nRF54L15 上都存在：

| 能力 | nRF52840 | nRF54L15 | 结论 |
|---|---|---|---|
| RADIO `Nrf_1Mbit` 专有模式 | 有 | 有，`RADIO_MODE_MODE_Nrf_1Mbit=0x0`（`nrf54l15_types.h:27292`） | **关键能力在** |
| `PACKETPTR` 式 EasyDMA（非 EVDMA） | 有 | 有，`RADIO_PACKETPTR_ResetValue` 存在 | 数据通路不变 |
| `PCNF0/PCNF1` 字段布局（PLEN/BALEN/STATLEN/MAXLEN/ENDIAN/WHITEEN） | 有 | 有，位域位置完全一致 | 包格式配置可原样复用 |
| 5 字节地址（BASE0+PREFIX0，BALEN=4） | 有 | 有 | BR 同步字方案不变 |
| CRC 关闭（`CRCCNF=0`） | 有 | 有 | 不变 |
| Bit counter（`BCC`/`BCSTART`/`EVENTS_BCMATCH`） | 有 | 有，`EVENTS_BCMATCH @0x238`、`SHORTS.ADDRESS_BCSTART` bit6、`INTENSET00.BCMATCH` | **包头提前解码方案可保留** |
| 快速 ramp-up | `MODECNF0.RU` | `TIMING.RU`（`RADIO_TIMING_RU_Fast`） | 用 HAL `nrf_radio_fast_ramp_up_enable_set()` 统一 |
| `SHORTS.END_DISABLE` | 有 | **没有**，改用 `PHYEND_DISABLE`(bit19) | 需改，见 3.1 |
| `SHORTS.READY_START` / `END_START` | 有 | 有（bit0 / bit5） | 不变 |
| TX 功率 +8 dBm | 有 | 有，`TXPOWER_Pos8dBm=0x03F`（编码值不同） | 用 HAL 枚举 |
| 与 RADIO 同域的 32-bit TIMER | TIMER4 | **TIMER10**（32 MHz 基频、8 个 CC、32-bit、与 RADIO 同在 radio domain） | **无需跨域桥接**，条件更好 |
| PPI / DPPI | PPI CH0-2 | DPPIC10（24 通道，与 RADIO/TIMER10 同域） | 用 `nrfx_gppi` 统一，见 3.2 |
| AES 硬件 | `NRF_ECB`（`ECBDATAPTR`） | `NRF_ECB00`（KEY 寄存器 + IN/OUT EasyDMA job list），布局完全不同 | 需改，见 3.4 |
| I2S 从模式 | I2S0 | I2S20 | 可用 |
| I2S MCK（codec PLL 输入） | 4 MHz（`32MDIV8`） | **必须用 16 MHz（`32MDIV2`）** —— bap 在 54L15DK 上的实测结论，见 3.5 | 需改，但**用 codec 的 R 分频补偿后，PLLCLK / NDAC / MDAC / DOSR / D 值 / servo 增益全部不变** |
| SBC 编解码 | `CONFIG_LIBSBC` | 同（纯 C 源码模块，非预编译库） | **无架构限制** |
| HFXO 请求 API | `z_nrf_clock_control_get_onoff(CLOCK_CONTROL_NRF_SUBSYS_HF)` | 同（54L 仍是 `CLOCK_CONTROL_NRF`，不是 NRF2） | `audio_out.c` 的时钟代码不用改 |
| PSA / ECDH P-256（SSP） | CC310/Oberon | CRACEN/Oberon | 走 PSA API，无源码改动 |

CPU：nRF54L15 cpuapp 固定 128 MHz（`timer00` 挂 `hfpll`），是 nRF52840 的 2 倍，对 SBC 解码与
ISR 抖动都是净收益。SRAM 256 KB（与 52840 同），ring buffer 等内存占用无压力。

### 唯一的"硬"工作量不是移植，是**重新标定**

`br_ll.c` 顶部的 `RX_ADDR_OFS_US=53 / TX_RAMP_US=49 / RX_RAMP_US=41 / RX_GUARD_US=25`
是在 nRF52840 上实测标定的。nRF54L15 的 RADIO ramp-up 与 ADDRESS 事件延迟不同，**这四个常数
必须在 54L15 上重新测**，否则 page response 的 625 µs 槽对不齐、一个包都收不到。这是本次移植
最主要的现场调试工作，见第 5 节。

### nRF54L15 Errata 逐条核对（见第 10 节，已查完）

已对照 `nrf54l_erratas.h` 扫出 **58 条**对 nRF54L15 生效的 anomaly，并逐条比对本项目用法。
芯片已确认为 **QFAA-B00（Revision 1）**。结论：**需要自己动手的只有 2 条 —— 54L-20 和 54L-24**
（NCS 对这两条均未实现 workaround）；54L-39 由 NCS 自动处理但仍跟随 ESB 再调一次；
54L-41 无 workaround 但影响可接受；其余 54 条均不适用。

- **54L-20「CLOCK: RADIO payload is not transmitted」** —— 必须处理。
  `nrfx_power_constlat_mode_request()`。MDK 对 nRF54L15 的**所有** revision 都返回 true。
  **Constant Latency 还顺带消除了 54L-22/24/25 的共同前置条件**（"power domain is powered down"），
  是这几条的统一解药。
- **54L-39「CLOCK: Device can behave erratically after XOSTART」** —— 必须处理。
  `nrf_clock_task_trigger(NRF_CLOCK, NRF_CLOCK_TASK_PLLSTART)`。

这两条 ESB 在 `esb_clocks_start()` 里做，我们要在 `br_ll_init()` 的时钟启动路径里等价地做
（见 3.3b）。第 10 节列出其余 56 条的核对结果，其中 **54L-22/25/49 经核对均不适用**（条件不满足）。

---

## 1. 现有代码的硬件耦合清单

| 文件 | 行数 | 硬件耦合 | 移植影响 |
|---|---|---|---|
| `src/main.c` | 376 | 无（Zephyr BT host API + DK library） | **零改动** |
| `src/br_ctrl.c` | 874 | 无（纯 HCI 状态机） | **零改动** |
| `src/br_bb.c` | 489 | 无（纯算法：跳频、同步字、白化、FEC、HEC/CRC） | **零改动** |
| `src/br_sec.c` | 1279 | `NRF_ECB` 裸寄存器（1 处约 15 行）；其余走 PSA | 小改，3.4 |
| `src/audio_out.c` | 457 | `NRF_I2S0`、`nrfx_i2s`、**I2S MCK 频率**、HFXO onoff、`DT_ALIAS(i2s_node0)`、`DT_NODELABEL(tlv320)`、`DT_ALIAS(led3)` | 3 处宏 + codec 的 R 分频，3.5 |
| `src/br_ll.c` | **1335** | `NRF_RADIO`、`NRF_TIMER4`、`NRF_PPI`、`NRF_CLOCK`、`RADIO_IRQn`、`TIMER4_IRQn` | **主战场**，3.1–3.3 |
| `app.overlay` | 59 | 52840 专属引脚/节点 | 拆分到 `boards/`，第 4 节 |
| `prj.conf` | — | `CONFIG_NRFX_I2S` 等 | 拆分，第 4 节 |

**全部 5340 行源码中，真正需要动的不到 200 行，且集中在 `br_ll.c`。**

---

## 2. 参考实现（已验证可用，直接照抄模式）

| 参考 | 位置 | 给我们什么 |
|---|---|---|
| **ESB 子系统** | `nrf/subsys/esb/` | 裸 RADIO+TIMER+PPI/DPPI 的官方双平台抽象。`esb_peripherals.h` 是我们 `br_hw.h` 的模板；`esb_glue.c` 是时钟 + errata 的模板；`esb_dppi.c`/`esb_ppi.c` 是 PPI 抽象的模板 |
| **esb_prx / esb_ptx** | `nrf/samples/esb/` | 已在 nRF54L15DK 跑通，证明 54L15 的专有射频模式 + TIMER10 + DPPIC10 组合可用；且 sample 侧**零额外配置**（`CONFIG_ESB=y` 自动 `select NRFX_GPPI`） |
| **bap_broadcast_sink** | `nrf/samples/bluetooth/bap_broadcast_sink/` | 已在两块板跑通、都带外部 I2S codec。`src/main.c:55-63` 的 `#if defined(NRF54L15_XXAA)` 选 `NRF_I2S20` 是 `audio_out.c` 的现成答案；`boards/nrf54l15dk_nrf54l15_cpuapp.overlay` 是我们 overlay 的现成答案（I2S20 引脚、I2C21 引脚、console 切 uart30）；`gpio_pin_set_raw` 做 codec 复位的写法两边已对齐 |

---

## 3. 技术方案（逐项）

### 3.0 新增平台抽象头 `src/br_hw.h`

仿 `esb_peripherals.h`，把所有 SoC 差异收敛到一个头文件，`br_ll.c` 正文保持单一代码路径：

```c
#if defined(CONFIG_SOC_SERIES_NRF54L)
  #define BR_RADIO_IRQ        RADIO_0_IRQn        /* 138 */
  #define BR_TIMER_INST_NO    10                  /* TIMER10: 与 RADIO 同域, 32MHz, 8xCC */
  #define BR_DPPIC            NRF_DPPIC10
  /* 54L 没有 SHORTS.END_DISABLE；非编码 PHY 下 PHYEND == END */
  #define BR_RADIO_EVENT_END          NRF_RADIO_EVENT_PHYEND
  #define BR_RADIO_SHORT_END_DISABLE  NRF_RADIO_SHORT_PHYEND_DISABLE_MASK
  #define BR_RADIO_SHORT_END_START    NRF_RADIO_SHORT_PHYEND_START_MASK
  #define BR_RADIO_INT_END_MASK       NRF_RADIO_INT_PHYEND_MASK
#else
  #define BR_RADIO_IRQ        RADIO_IRQn
  #define BR_TIMER_INST_NO    4                   /* TIMER4, 16MHz */
  #define BR_RADIO_EVENT_END          NRF_RADIO_EVENT_END
  #define BR_RADIO_SHORT_END_DISABLE  NRF_RADIO_SHORT_END_DISABLE_MASK
  #define BR_RADIO_SHORT_END_START    NRF_RADIO_SHORT_END_START_MASK
  #define BR_RADIO_INT_END_MASK       NRF_RADIO_INT_END_MASK
#endif
#define BR_TIMER_IRQ  NRFX_CONCAT_3(TIMER, BR_TIMER_INST_NO, _IRQn)
#define BR_TMR        NRFX_CONCAT_2(NRF_TIMER, BR_TIMER_INST_NO)
```

同时在这里放**标定常数**，按 SoC 分组（第 5 节填入实测值）：

```c
#if defined(CONFIG_SOC_SERIES_NRF54L)
  #define RX_ADDR_OFS_US  /* TBD, 起点 53 */
  #define TX_RAMP_US      /* TBD, 起点 40 (ESB TX_FAST_RAMP_UP_TIME_US) */
  #define RX_RAMP_US      /* TBD, 起点 40 */
  #define RX_GUARD_US     40   /* 首版放宽, 收敛后再收紧 */
#else
  #define RX_ADDR_OFS_US 53
  #define TX_RAMP_US     49
  #define RX_RAMP_US     41
  #define RX_GUARD_US    25
#endif
```

### 3.1 `br_ll.c` RADIO 访问：裸寄存器 → nrfx HAL

把 `NRF_RADIO->XXX` 全部换成 `hal/nrf_radio.h` 的 inline 函数。这些 HAL 本身就吸收了 52/54L 的
寄存器差异（`INTENSET` vs `INTENSET00`、`MODECNF0` vs `TIMING`、TXPOWER 编码值）：

| 现在 | 换成 |
|---|---|
| `NRF_RADIO->MODE = RADIO_MODE_MODE_Nrf_1Mbit` | `nrf_radio_mode_set(NRF_RADIO, NRF_RADIO_MODE_NRF_1MBIT)` |
| `NRF_RADIO->MODECNF0 = RADIO_MODECNF0_RU_Fast` | `nrf_radio_fast_ramp_up_enable_set(NRF_RADIO, true)` |
| `NRF_RADIO->TXPOWER = ..._Pos8dBm` | `nrf_radio_txpower_set(NRF_RADIO, NRF_RADIO_TXPOWER_POS8DBM)` |
| `NRF_RADIO->SHORTS = READY_START \| END_DISABLE` | `nrf_radio_shorts_set(NRF_RADIO, NRF_RADIO_SHORT_READY_START_MASK \| BR_RADIO_SHORT_END_DISABLE)` |
| `NRF_RADIO->INTENSET = ..._END_Msk` | `nrf_radio_int_enable(NRF_RADIO, BR_RADIO_INT_END_MASK \| NRF_RADIO_INT_DISABLED_MASK)` |
| `NRF_RADIO->EVENTS_END` 读/清 | `nrf_radio_event_check/clear(NRF_RADIO, BR_RADIO_EVENT_END)` |
| `NRF_RADIO->BCC = x` | `nrf_radio_bcc_set(NRF_RADIO, x)` |
| `BASE0/PREFIX0/PCNF0/PCNF1/FREQUENCY/PACKETPTR/CRCCNF/STATE` | 对应 `nrf_radio_*_set/get`（位域一致，继续手写也可以） |

**注意点 A（END vs PHYEND）**：`radio_isr()` 里对 `EVENTS_END` 的判断有 5 处
（`br_ll.c:1011, 1032, 1058, 1075, 1093`），全部走 `BR_RADIO_EVENT_END` 宏。54L 上 END 事件
**仍然存在**，但 SHORTS 里只有 `PHYEND_DISABLE`；如果中断用 END 而 short 用 PHYEND，两者在
1 Mbit 非编码模式下同时触发、顺序不保证 —— 所以**中断和 short 必须统一用 PHYEND，不要混用**。

**注意点 B（scan 路径的 `END_START`）**：`br_ll.c:421` 用 `READY_START | END_START` 做连续接收。
54L 的 `SHORTS.END_START`(bit5) 虽然存在，但为与注意点 A 保持一致，54L 上用 `PHYEND_START`(bit20)。
ESB 的 `RADIO_SHORTS_MONITOR` 宏（`esb.c:102-110`）就是这么分的。

### 3.2 `br_ll.c` PPI → `nrfx_gppi`

现有 3 条连接（`br_ll.c:1161-1167`）：

| 通道 | 事件 | 任务 | 用途 |
|---|---|---|---|
| CH0 | `RADIO.EVENTS_ADDRESS` | `TIMER.TASKS_CAPTURE[CC_ADDR]` | 收包时刻捕获（常开） |
| CH1 | `TIMER.EVENTS_COMPARE[CC_TXEN]` | `RADIO.TASKS_TXEN` | 定时发射（按需开关） |
| CH2 | `TIMER.EVENTS_COMPARE[CC_RXEN]` | `RADIO.TASKS_RXEN` | 定时接收（按需开关） |

3 条全在**同一个域内**（RADIO @0x4008A000、TIMER10 @0x40085000、DPPIC10 @0x40082000 都在
radio domain），**不需要 PPIB 跨域桥接** —— 这是 54L15 上最幸运的一点。

改为 `nrfx_gppi`（52840 上编译成 PPI，54L15 上编译成 DPPI，单一代码）：

```c
static uint8_t ch_addr_capture, ch_txen, ch_rxen;
static uint32_t gppi_domain;

gppi_domain = nrfx_gppi_domain_id_get((uint32_t)NRF_RADIO);
ch_addr_capture = nrfx_gppi_channel_alloc(gppi_domain);
nrfx_gppi_ep_to_ch_attach(nrf_radio_event_address_get(NRF_RADIO, NRF_RADIO_EVENT_ADDRESS),
                          ch_addr_capture);
nrfx_gppi_ep_to_ch_attach(nrf_timer_task_address_get(BR_TMR, capture_task(CC_ADDR)),
                          ch_addr_capture);
nrfx_gppi_channels_enable(gppi_domain, BIT(ch_addr_capture));
/* ch_txen / ch_rxen 同理，enable/disable 在 arm_txen()/arm_rxen()/radio_stop() 里切换 */
```

`arm_txen()` / `arm_rxen()` / `radio_stop()` 里的 `NRF_PPI->CHENSET/CHENCLR` 换成
`nrfx_gppi_channels_enable/disable(gppi_domain, BIT(ch))`。

**风险点**：`nrfx_gppi_channels_enable()` 是函数调用而非单次寄存器写，而 `arm_txen()` 每槽都调。
128 MHz 的 54L15 有余量，但若实测抖动变大，退路是：init 时记下 DPPIC 的 `CHENSET/CHENCLR` 地址，
热路径直接写寄存器（DPPI 的 `CHENSET` 语义与 PPI 相同），`nrfx_gppi` 只用于通道分配。
**首版先用 nrfx_gppi，测到问题再优化。**

需要 `CONFIG_NRFX_GPPI=y`。注意 nrfx 有 GPPI v1/v2 两套 API（`CONFIG_NRFX_GPPI_V1`），
ESB 用的是带 `domain_id` 的新 API，我们跟随 ESB。

**errata 54L-24 的规避（低频但真实）**：该 anomaly 的条件是
"DPPI channel is using TIMER EVENTS_COMPARE as an event with **CC[n]=1**" —— 对照 54L-22 的措辞
"CC[n] **is** 1" 可知，这里指的是 **CC 寄存器的值等于 1**，不是 CC 通道的索引为 1。
（所以 `CC_TXEN = 1` 这个**通道号**本身没有问题。）

但我们的 TIMER 是 32-bit 自由运行、CC 写的是绝对时间戳，所以每 2^32 µs ≈ **71.6 分钟**
就会有一个槽的 CC 值恰好等于 1，那一槽的 TXEN/RXEN 会丢失。对 BR 来说只是触发一次 ARQ 重传，
不致命，但会在日志里留下一个无法解释的 `miss` —— 调试时极易误导。规避成本接近零：

```c
static inline uint32_t cc_guard(uint32_t t)   /* 1 µs 的偏差远小于标定精度 */
{
        return (t == 1u) ? 2u : t;
}
/* arm_txen() / arm_rxen() 里: TMR->CC[n] = cc_guard(t); */
```

另外注意：54L-24 的三个官方 workaround 里，"Use PPI and START and CLEAR tasks at the same time"
是 ESB 采用的路径（ESB 的 timer 每次由 EGU 经 PPI 启动）。**我们的 timer 自由运行、从不 stop，
所以走不了 ESB 那条路**，只能用第一个 workaround（不让 CC 取值 1）。
好在 Constant Latency（54L-20）会让 power domain 常开，而 "powered down" 是 22/24/25 的共同
前置条件 —— 所以 constlat 很可能已经把这几条全部消除，`cc_guard()` 只是廉价的双保险。

### 3.3 `br_ll.c` TIMER：TIMER4 → nrfx_timer

现在是裸写 `TMR->PRESCALER = 4`（16 MHz / 16 = 1 MHz）。**TIMER10 基频是 32 MHz**
（`nrf_timer.h` 的 `NRF_TIMER_IS_32MHZ_TIMER` 明确列出 `NRF_TIMER10`），同样的 prescaler 会得到
2 MHz，**整个 625 µs 槽时序会错一倍**。

方案：用 `nrfx_timer_init()` 配 `.frequency = NRFX_MHZ_TO_HZ(1)`，让 nrfx 按基频自动算 prescaler
（ESB 的 `sys_timer_init()` 就是这么做的，`esb.c:1383`）。CC 读写仍走 `nrf_timer_cc_set/get`，
或保留 `TMR->CC[n]` 直写（寄存器布局一致，热路径更快）。

> **已定（2026-11-10）：保持 1 MHz**，以便和 52840 共用全部时序常数和 trim 旋钮。
> TIMER10 的 32 MHz 基频允许选 2 MHz / 4 MHz 来提高槽对齐分辨率，但那是调通之后的优化，首版不动。

`CC_SCHED` 用的 `TIMER_INTENSET_COMPARE3_Msk` 两边位域一致，可保留；IRQ 号走 `BR_TIMER_IRQ`。
TIMER10 有 8 个 CC（TIMER4 有 6 个），我们只用 5 个，无压力。

### 3.3b `br_ll.c` 时钟启动：`hfclk_start()` 重写

现有实现裸写 `NRF_CLOCK->TASKS_HFCLKSTART`（`br_ll.c:208-220`）。nRF54L 的 CLOCK 外设布局不同，
`HFCLKSTAT` 字段不存在。重写为 ESB 同款：

```c
static int br_clocks_start(void)
{
    struct onoff_manager *mgr = z_nrf_clock_control_get_onoff(CLOCK_CONTROL_NRF_SUBSYS_HF);
    struct onoff_client cli;

    sys_notify_init_spinwait(&cli.notify);
    onoff_request(mgr, &cli);
    /* spin 等 sys_notify_fetch_result */

#if NRF_ERRATA_STATIC_CHECK(54L, 20)
    if (NRF_ERRATA_DYNAMIC_CHECK(54L, 20)) {
        (void)nrfx_power_constlat_mode_request();
    }
#endif
#if NRF_ERRATA_STATIC_CHECK(54L, 39)
    if (NRF_ERRATA_DYNAMIC_CHECK(54L, 39)) {
        nrf_clock_task_trigger(NRF_CLOCK, NRF_CLOCK_TASK_PLLSTART);
    }
#endif
    return 0;
}
```

这段在 52840 上与现有行为等价（`audio_out.c:152` 已经在用同一个 onoff manager，引用计数自然叠加），
在 54L15 上顺带把两条 errata 处理掉。需要 `CONFIG_NRFX_POWER=y`。

### 3.4 `br_sec.c` 的 AES 硬件路径

`NRF_ECB` 在 nRF54L15 上不存在（叫 `NRF_ECB00`），寄存器完全不同：没有 `ECBDATAPTR`，改为
`KEY` 寄存器组 + `IN.PTR`/`OUT.PTR` 两个 EasyDMA job list，事件也从 `ENDECB/ERRORECB` 变成
`END/ERROR`。

好消息：代码里**已经有纯软件 AES 后备路径**（`aes_block(ctx->rk, in, out)`），并且有
`br_aes128_use_hw(bool)` 开关（`br_sec.c:206-236`）。三个选项：

| 方案 | 工作量 | 代价 |
|---|---|---|
| **A（已定）**：54L15 上 `#if` 掉 ECB 路径，`aes_hw` 默认 false，走软件 AES | ~10 行 | 128 MHz CPU 跑软件 AES-128 单块约 2–3 µs；该路径不在 625 µs 热循环内，可接受 |
| B：用 `hal/nrf_ecb.h` 适配 ECB00 的 job list | ~40 行，需先确认 HAL 封装程度 | 省几微秒，收益有限 |
| C：改走 PSA `psa_cipher_*`（ECB-NoPadding） | 中等 | 54L15 上会进 CRACEN，单块有 session 建立开销，**可能比软件 AES 还慢** |

**已定选 A**（2026-11-10）。等整体跑通、确认 AES 真是瓶颈再考虑 B。
实施：`aes_block_ctx()` 用 `#if !defined(CONFIG_SOC_SERIES_NRF54L)` 保留 ECB 分支，
54L 分支直接调 `aes_block()`；并在 `br_sec` 初始化处对 54L 调 `br_aes128_use_hw(false)`。

### 3.5 `audio_out.c`

实例与 MCK（照抄 `bap_broadcast_sink/src/main.c:55-63`）：

```c
#if defined(NRF54L15_XXAA)
#define I2S_REG       NRF_I2S20
#define I2S_MCK_SETUP NRF_I2S_MCK_32MDIV2   /* 16 MHz */
#define CODEC_PLL_R   1
#else
#define I2S_REG       NRF_I2S0
#define I2S_MCK_SETUP NRF_I2S_MCK_32MDIV8   /* 4 MHz */
#define CODEC_PLL_R   4
#endif
static nrfx_i2s_t i2s_inst = NRFX_I2S_INSTANCE(I2S_REG);
```

#### MCK 必须改成 16 MHz（`32MDIV2`），不能沿用 4 MHz

这是 **bap_broadcast_sink 在 nRF54L15DK 上的实测结论**，优先于寄存器层面的推断。
（寄存器层面 `I2S_CONFIG_MCKFREQ_MCKFREQ_32MDIV8` 在 54L15 上确实存在，编码值与 52840 相同的
`0x20000000`；但 54L15 的所有 MCKFREQ 枚举都已标注 "Deprecated, use MCKFREQ equation"，
当前 codec 配置是 16-bit stereo、每帧 32 bit，48 kHz 时 SCK 实际为 1.536 MHz，
不是先前误写的 3.072 MHz，不能据此断言 4 MHz 的过采样余量不足。
**4 MHz 与 16 MHz 行为差异的确切机理待确认；54L15 上继续采用已验证的 16 MHz。**）

#### 好消息：用 codec 的 R 分频补偿，下游一切不变

TLV320 的 PLL：`PLLCLK = MCLK × R × J.D / P`。把 MCK 提高 4 倍、同时把 R 降低 4 倍，
PLLCLK 完全不变 —— 这正是 bap 的配置：

| | MCK | P | R | J.D (48 kHz) | PLLCLK |
|---|---|---|---|---|---|
| a2dp @52840（现状） | 4 MHz | 1 | **4** | 5.3760 (`D=0x0EB0`) | 86.016 MHz |
| bap @54L15（**已验证出声**） | 16 MHz | 1 | **1** | 5.3760 (`D=0x0EB0`) | 86.016 MHz |

44.1 kHz 同样成立：`16 MHz × 1 × 5.6448 (D=0x1930) = 90.3168 MHz`，与 `4 MHz × 4 × 5.6448` 相等。

所以 `codec_setup()` 里**只改一个寄存器字段** —— Page0 Reg 0x05 的 R（bits 3:0）从 4 改为 1：

```c
/* 原: err |= cw(0x05, (1 << 4) | 4);              P=1, R=4, PLL off */
/*     err |= cw(0x05, 0x80 | (1 << 4) | 4);       PLL on            */
err |= cw(0x05, (1 << 4) | CODEC_PLL_R);
err |= cw(0x05, 0x80 | (1 << 4) | CODEC_PLL_R);
```

**下游全部保持不变**，无需重算：
- `J = 5`（Reg 0x06）、`D` 的两个 44.1k/48k 取值（`0x1930` / `0x0EB0`）
- `NDAC`（8 / 7）、`MDAC = 2`、`DOSR = 128`、`BCLK_N = 4`
- **servo 的增益系数也不用改**：每 1 LSB 的 D 对 PLLCLK 的影响 = `MCLK × R / P / 10000`，
  52840 是 `4M × 4 / 10000 = 1600 Hz`，54L15 是 `16M × 1 / 10000 = 1600 Hz` —— **完全相同**。
  所以 `audio_out.c:446` 的 `(50000 + d_nominal) * 7 / 10000000` 和 `D_TRIM_MAX = 1200` 都原样保留。

> 注意 `CODEC_PLL_R` 要按 **SoC** 区分而不是按采样率 —— 它补偿的是 MCK，与 fs 无关。
> P 保持 1（phase detector 输入 = MCK/P = 16 MHz，仍在 TLV320 允许范围内；
> 若实测发现 16 MHz 超出该型号 PLL 输入上限，退路是 `P=4, R=4` —— 即 MCK/P 回到 4 MHz，
> 此时每 LSB 的影响变成 `16M × 4 / 4 / 10000`，同样是 1600 Hz，servo 依然不用改）。

`IRQ_CONNECT(DT_IRQN(I2S_NL), ...)`、`DT_IRQ(I2S_NL, priority)`、`PINCTRL_DT_DEFINE(I2S_NL)`
都走 `DT_ALIAS(i2s_node0)`，overlay 里把 alias 指向 `&i2s20` 即可，C 代码无需改。
`DT_NODELABEL(tlv320)`、`DT_ALIAS(led3)`、`gpio_pin_set_raw` 复位 —— 均已平台无关。

**待验证**：`audio_out_servo()` 用 `k_cycle_get_32()` + `sys_clock_hw_cycles_per_sec()` 做时基。
52840 上是 RTC1 @32768 Hz（LFXO）；54L15 上默认是 GRTC（1 MHz 量级）。代码本身用动态的
`sys_clock_hw_cycles_per_sec()`，所以**公式自适应**，但：

- 分辨率变好（1 MHz vs 32.768 kHz），servo 收敛更快，可能需要重调 `corr` 的增益系数
  （`audio_out.c:446` 的 `* 7 / 10000000`）或积分窗口（`:437` 的半秒门限）。
- 若 GRTC 时基与 I2S MCK **同源**（都由 HFXO 派生），servo 测的就纯粹是 codec PLL 的小数分频
  误差 —— 这正是它要修的东西（`:328` 注释说"每次锁定后偏差达 ~1%，且每次不同"），所以同源
  **反而更干净**。但需实测确认 GRTC 的实际时钟源与抖动。

### 3.6 `main.c` / `br_ctrl.c` / `br_bb.c`

零改动。`CONFIG_BT_DEVICE_NAME` 里的 "nRF52840" 字样建议改成中性名，
或按板子分别在 `boards/*.conf` 里覆盖。

---

## 4. 构建系统与板级文件

### 4.1 目录结构

```
a2dp_sink_nrf52840/              (目录名暂时保留，见下)
├── CMakeLists.txt               改：项目名
├── prj.conf                     改：只留平台无关配置
├── boards/
│   ├── nrf52840dk_nrf52840.overlay        新：由现 app.overlay 搬来
│   ├── nrf52840dk_nrf52840.conf           新
│   ├── nrf54l15dk_nrf54l15_cpuapp.overlay 新：照抄 bap 的 54L15 overlay + br_hci 节点
│   └── nrf54l15dk_nrf54l15_cpuapp.conf    新：NRFX_GPPI / NRFX_POWER 等
├── sample.yaml                  新（可选）：声明 platform_allow
└── src/
    ├── br_hw.h                  新：平台抽象 + 标定常数
    └── ... (其余同)
```

`app.overlay` 删除 —— 它对所有 board 生效，必须拆成 `boards/<board>.overlay`。

**关于目录名（已定，2026-11-10）**：`a2dp_sink_nrf52840` 这个名字会误导，但重命名会打断已有
build 目录、`BR_A2DP_实现总结.md` 里的路径引用、以及现有的烧录/日志脚本。
**决定：先不改名**，等双平台稳定后在 P6 一次性改成 `a2dp_sink_sw_br` 之类。

### 4.2 `boards/nrf54l15dk_nrf54l15_cpuapp.overlay`

直接以 `nrf/samples/bluetooth/bap_broadcast_sink/boards/nrf54l15dk_nrf54l15_cpuapp.overlay`
为基础（**已在 54L15DK 上验证过**），加上本 sample 的 `br_hci` 节点：

```dts
/ {
    aliases { i2s-node0 = &i2s20; };
    chosen {
        zephyr,bt-hci = &br_hci;
        zephyr,console = &uart30;      /* I2S20 占用了 uart20 的 P1.04-P1.07 */
        zephyr,shell-uart = &uart30;
    };
    br_hci: br-hci {
        compatible = "custom,br-sw-hci";
        status = "okay";
        bt-hci-name = "BR-SW";
        bt-hci-bus = "virtual";
        bt-hci-quirks = "no-auto-dle";
    };
};
&uart30 { status = "okay"; };
&uart20 { status = "disabled"; };
/* pinctrl: i2s20 = MCK P1.07, SCK_S P1.06, LRCK_S P1.05, SDOUT P1.04 */
/* i2c21   = SDA P1.11, SCL P1.12, 子节点 tlv320@18 */
```

> **console 已实测可用（2026-11-10）**：uart30 的日志能从 VCOM（COM5）看到，调试链路没有风险。
> 抄 bap 的 overlay 时注意**不要**把它 aliases 里的 `i2c-slave = &i2c22` 抄进来 ——
> 那是条指向未启用节点的无用遗留，本 sample 用 `DT_NODELABEL(tlv320)` 直接找节点，抄了只会误导。

**引脚约束说明**（54L15DK 上最紧的资源）：I2S20 在 "20" 外设域，只能映射到 **GPIO P1**
（17 个引脚）。P1 上 DK 已占用：`P1.04-07` = uart20/VCOM、`P1.08/09/13` = button1/2/0、
`P1.10` = led1、`P1.14` = led3；扩展排针只引出 `P1.04..P1.14`。
所以 bap 的方案是：**牺牲 uart20，把 I2S 放在 P1.04-07，console 改走 uart30（P0.00/P0.01）**，
I2C 用 P1.11/P1.12，codec 复位沿用 led3（P1.14）。这套组合已在 bap 上跑通，直接沿用。

### 4.3 `prj.conf` 拆分

共用 `prj.conf` 保留：BT / A2DP / AVDTP / SBC / 堆栈 / I2C / GPIO / NRFX_I2S / RING_BUFFER /
LIBSBC / DK_LIBRARY。`CONFIG_BT_DEVICE_NAME` 改中性或移到 board conf。

`boards/nrf54l15dk_nrf54l15_cpuapp.conf` 新增：

```
CONFIG_NRFX_GPPI=y
CONFIG_NRFX_POWER=y      # errata 54L-20 的 constlat 请求
CONFIG_NRFX_TIMER10=y    # 若改用 nrfx_timer
CONFIG_NRFX_I2S20=y      # 若 NRFX_I2S 不自动使能实例，实测确认
```

`boards/nrf52840dk_nrf52840.conf`：

```
CONFIG_NRFX_GPPI=y
CONFIG_NRFX_TIMER4=y
```

`CONFIG_BT_LL_SOFTDEVICE=n` / `BT_LL_SW_SPLIT=n` 留在共用 `prj.conf`。
**待验证**：54L15DK 的 board Kconfig.defconfig 里 `HAS_BT_CTLR default BT` 可能把 SDC 拉进来，
需确认我们的 `=n` 加自定义 `zephyr,bt-hci` 节点能正常覆盖。若 Kconfig 打架，用 board conf 单独处理。
（`BT_CLASSIC` 本身只 `depends on BT_HCI_HOST`，无 SoC 限制。）

---

## 5. 时序重标定方案（本次移植的核心工作）

目标：定出 54L15 的 `TX_RAMP_US` / `RX_RAMP_US` / `RX_ADDR_OFS_US`。

### 5.1 起点估算

- `TX_RAMP_US`：ESB 的 `TX_FAST_RAMP_UP_TIME_US = 40`（两平台通用常数）。52840 实测是 49
  （比标称 41 多 8）。54L15 起点取 **40**，预期落在 38–45。
- `RX_RAMP_US`：52840 是 41。54L15 起点同取 **40**。
- `RX_ADDR_OFS_US`：52840 是 53（包头起点到 ADDRESS 事件）。该值约等于 preamble(8 bit) +
  sync word 中进入硬件地址匹配的 32 bit + 解调器流水线延迟。ESB 的 `ADDR_EVENT_LATENCY_US = 13`
  两平台通用，暗示解调延迟相近。54L15 起点取 **53**，先按不变试。

### 5.2 关键洞察：三个常数不必分别标定，只有一个旋钮

看常数在代码里的实际用法（`br_ll.c:442, 457, 477, 525, 820, 972`）：

```c
t0      = t_addr - RX_ADDR_OFS_US;          /* 由 ADDRESS 事件反推包的空中起点 */
t_txen  = t0 + 625 - TX_RAMP_US;            /* 响应包要在 625 us 后上空中 */
arm_txen(t_air - TX_RAMP_US + ll.trim);
```

记真实硬件延迟为 `A`（包起点 → ADDRESS 事件）、`B`（TXEN → 第一个比特上空中），
配置值为 `a = RX_ADDR_OFS_US`、`b = TX_RAMP_US`，则我们发出的第一个比特落在：

```
t_txen + B = t_addr - a + 625 - b + B
```

而对端期望它落在 `(t_addr - A) + 625`。两者之差：

```
误差 = (A - a) + (B - b)
```

**也就是说，只有 `a + b` 相对真实 `A + B` 的总和有意义，怎么在两者之间分配完全无所谓。**
这把一个三维标定问题降成**一维**。而 `ll.trim`（`br_ll.c:442`）正是现成的那个"和"旋钮 ——
加 1 µs 的 trim 等价于把 `a + b` 减 1 µs。

> 读代码时注意：`ll.trim` 目前**只在 `br_ll.c:494` 被清零，没有任何地方更新它**，
> `ll.trim_n` 则是未使用的字段。所以它不是自适应环路，而是一个**预留的手动调试旋钮**
> （恒为 0）—— 正好适合拿来做本次标定，不用改常数、不用重编译。

剩下的 `RX_RAMP_US + RX_GUARD_US`（`br_ll.c:644`）是**另一个独立且不敏感的量**，
只决定提前多久打开接收窗口 —— 开早了只是多耗点电，开晚了才会丢包。先放宽，不参与标定。

### 5.3 测量方法（不需要示波器，也不需要第二块板）

**发射端就是对端 PC 本身。** PC 做 inquiry / page 时会周期性发 ID 包（每 1.25 ms 一个，
在跳频子序列上扫），这就是现成的、已知的激励源 —— 52840 版本当初就是这么标定出 53 / 49 的。
现有的 `CH0: RADIO.EVENTS_ADDRESS → TIMER.CAPTURE[CC_ADDR]` 已经在捕获每一个收到的包。

- **A. 一维扫 trim（主方法）**：把 `ll.trim` 做成运行时可调（按键步进或 shell），
  让 PC 反复 page，扫 trim 并观察 `stat` / `llog`：
  - trim 偏离太多 → `L_PAGE_ID` 有但永远等不到 `L_FHS_RX`（对端没认我们的响应）
  - trim 接近 → 偶尔收到 FHS
  - trim 正确 → 稳定建连，`stat.miss` 低
  找到窗口中心后，把它并进 `br_hw.h` 的 `TX_RAMP_US`（或 `RX_ADDR_OFS_US`，等价）。
- **B. TX ramp 单独自测（可选，用来佐证 A 的结果）**：让 RADIO 的 `EVENTS_READY` / `TXREADY`
  publish 到另一个 TIMER CAPTURE 通道，读 `CC[ready] - CC[txen]` 即 `B` 的实测值。
  DPPIC10 有 24 通道，临时多占一个无妨。有了 `B` 就能倒推 `A`，便于把常数分配得符合物理含义
  （虽然对功能无影响）。
- **C. 52840DK 的作用是"参照系"，不是发射端**：
  现有代码是 **slave only**（`br_ll.c:4` 注释、`br_ll.h` 无任何发起 inquiry/page 的 API），
  **52840DK 当不了发射端**，除非另写一个测试固件 —— 那不省事。
  它真正的用处是做 **A/B 对照**：同一份代码、同一台 PC、同样只开 inquiry scan，
  分别在两块板上记录 `CC_ADDR` 的读数分布，差值就是要补的量。
  因为只需要 inquiry scan，**两块板都不需要 codec**，可以快速来回烧录对比。

起手式：先把 `RX_GUARD_US` 放宽到 40–50 争取抓到第一个包（有包才有 `t_addr` 可读），
再按 A 扫 trim，最后收紧 guard。

### 5.4 验收判据

与 52840 版本对齐：连接建立后 `stat.miss / (rx_ok + miss) < 1%`，`t_resp_max` 稳定，
`pay_bad` / `mic_bad` 为 0。

---

## 6. 分阶段实施计划（每阶段独立可验收）

| 阶段 | 内容 | 验收标准 |
|---|---|---|
| **P0** | 建 `src/br_hw.h`；`br_ll.c` 裸寄存器 → nrfx HAL + `nrfx_gppi` + `nrfx_timer`（1 MHz）；**`hfclk_start()` 改走 onoff API**；**仅在 nRF52840DK 上** | **52840 上功能与 `stat` 指标和改动前完全一致**（回归基线，不碰 54L）。**外加 beep 验证**：确认射频与音频共享 HFXO 的引用计数仍正确（codec 此时就在 52840DK 上，无需动线） |
| **P1** | 拆 overlay/conf，加 `boards/`，`audio_out.c` I2S + MCK 宏，`br_sec.c` ECB `#if`，54L errata 分支（20/39 + `cc_guard`） | `west build -b nrf54l15dk/nrf54l15/cpuapp` **编译链接通过**；52840 仍通过 |
| **P2** | 54L15DK 上先验证**音频链路**：不开射频，跑 `audio_out_beep()` + codec I2C 初始化（**此阶段验证 16 MHz MCK + `R=1` 的 PLL 配置**，3.5） | 54L15DK + TLV320 能出 1 kHz 正弦、音高正确（音高不对 = PLLCLK 算错）；**44.1 kHz 与 48 kHz 两条分支都要单独测**；`audio_out_servo()` 收敛、ppm 误差报告合理 |
| **P3** | 54L15DK 上验证**射频最小闭环**：只开 inquiry scan（**codec 可留在板上闲置，此阶段用不到**） | **PC 的蓝牙设备列表里能看到设备名** —— 同时验证 RADIO 配置、跳频、ID 包响应、FHS 发送、TIMER/DPPI 时序。配合 PC 侧 HCI 抓包确认对端确实发了 inquiry |
| **P4** | 时序标定（第 5 节），page scan → 连接建立（**仍不需要 codec**） | 能被 PC 配对并建立 ACL；`stat.miss < 1%` |
| **P5** | 全链路：SSP 配对 → AVDTP → SBC → I2S 出声 | PC 播放音乐、54L15DK 出声且无卡顿；连续 10 分钟无断连。**注意 Windows 默认多用 44.1 kHz** |
| **P6** | 回归 52840；文档更新；（可选）目录改名 | 两块板都过 P5；`BR_A2DP_实现总结.md` 更新 |

**P3 是本次移植的真正里程碑**（一步验证整条射频 + 时序链路），而且**不需要 codec 板** —— 单块 codec 板的约束对它没有影响。

**P0 的重要性**：先在已知工作的 52840 上完成全部 API 抽象重构并证明零回归，再引入 54L15；
这样 P3/P4 出问题时能确定是"54L15 的时序差异"而不是"重构引入的 bug"。
**不要把重构和换平台混在一步做。**

**为什么 `hfclk_start()` 重写必须留在 P0**（而不是 P1）：它是**唯一一处动到射频与音频共享资源
的改动** —— `audio_out.c:152` 和 `br_ll.c` 都要请求 HFXO，改走 onoff API 后两者的引用计数必须
仍然正确。P1 的验收只有"编译通过"，没有运行时验证，这个改动若溜进 54L15 阶段，P2/P3 一旦出问题
就分不清是 hfclk 重构的锅还是平台差异的锅 —— 而这正是设 P0 要避免的事。
放在 P0 还有个顺带好处：codec 此时就在 52840DK 上（现状），beep 验证不需要动线。

### codec 板的换线时间点（只有一块板，全程 2 次）

| 阶段 | codec 接在 | 动作 |
|---|---|---|
| P0 | **52840DK**（现状） | 不动 —— P0 的 beep 验证正好用得上 |
| P1 | 52840DK | 不动（纯编译） |
| **P2 开始前** | → **L15DK** | **第 1 次换线**（7 根线，建议拍照记线序） |
| P3 / P4 | L15DK（闲置） | **不动** —— 纯射频阶段用不到，但也不必拆 |
| P5 | L15DK | 不动 |
| **P6** | → **52840DK** | **第 2 次换线** |

关键：**最可能卡住、最耗时的 P3 / P4 完全不需要 codec**（验收标准分别是"PC 能看到设备名"和
"能配对建 ACL"，都与音频无关），所以不会出现为了别的事反复拔插的情况。

---

## 7. 需要你确认 / 提供的（"还缺什么"）

### 硬件现状（已确认，2026-11-10）

1. **只有一块 TLV320 codec 板。** 影响比预想的小 —— **P3 / P4 是纯射频阶段，不需要 codec**，
   所以整个流程只需换 2 次线：
   - 接到 54L15DK → 做 P2（音频）；**接着不拆**，做 P3 / P4（射频，codec 闲置）；再做 P5（全链路）
   - 做完 P5 再换回 52840DK → 做 P6 回归
   - P4 若用双板对打定位时序，52840DK 只当射频对端，**不需要 codec** —— 不冲突
   唯一的代价：P0 的 52840 回归基线要在换线之前跑完（这本来就是 P0 排在最前的理由）。
2. **nRF54L15DK = PCA10156 v0.9.1。** 板卡版本不等于芯片 revision，**仍需读出芯片的 build code**
   才能确定对应 Engineering B / Revision 1 / Revision 2 —— 见第 10 节的读取方法。
   不过：**errata 54L-20 的 MDK 判定对所有 nRF54L15 revision 都返回 true**，
   所以 constlat 这条无论如何都会生效，这一点无需等待确认即可动工。
3. **对端是本机 PC 的蓝牙，不是手机。** 原计划第 3 条（"测试手机保持同一台"）作废。
   PC 作对端有两个实际影响，见下方"对端为 PC 的影响"。

### 已定的决策（2026-11-10 拍板，无待议项）

| # | 决策 | 结论 | 落实在 |
|---|---|---|---|
| 4 | 目录 / sample 改名 | **先不改**，保住现有 build 目录和脚本；P6 再一次性改 | 4.1 |
| 5 | 54L15DK 的 console | **沿用 bap 方案**：禁 uart20、console 走 uart30。**已实测 VCOM(COM5) 能看到日志** | 4.2 |
| 6 | 54L15 的 AES | **方案 A：走软件 AES**，`#if` 掉 ECB 路径 | 3.4 |
| 7 | TIMER 时基 | **保持 1 MHz**，复用 52840 的全部时序常数；32 MHz 基频的分辨率优化留到以后 | 3.3 |

**结论：设计决策已全部闭合，P0 可以开工。** 剩余未知项只有两个，且都不阻塞 P0：
芯片 build code（第 10 节）、errata 54L-41 的 workaround。

### 需要查的资料（我可以继续查，但需确认来源）

8. ~~nRF54L15 Errata 文档~~ —— **已全部查完并关闭，见第 10 节。**
   芯片确认为 `QFAA-B00`（Revision 1）；需自己动手的只有 **54L-20** 和 **54L-24** 两条
   （NCS 均未实现 workaround），**54L-41 无解但影响可接受**，其余均不适用。
9. **nRF54L15 Product Specification 的 RADIO ramp-up 时序表**（Nrf_1Mbit 模式下 fast RU 的
   TX/RX ramp-up 标称值、ADDRESS 事件延迟），给 5.1 节的起点估算加个锚。
10. **GRTC 作为 Zephyr system clock 在 54L15 上的实际频率与时钟源**（影响 3.5 节的 servo）。
    我可以从 `CONFIG_NRF_GRTC_TIMER` 相关代码确认，但实测打印一条 `sys_clock_hw_cycles_per_sec()`
    最快。

### 对端为 PC 的影响（替代原"测试手机"一条）

1. **可观测性大幅变好 —— 要用上。** PC 侧可以抓 HCI 日志（Windows 的 `btetlparse` / Wireshark
   的 BTSnoop，或换一个带 HCI 透传的 USB 蓝牙狗），这比 iPhone 的黑盒强太多。
   P3 / P4 卡住时，**先看对端有没有发出 ID / page，再怀疑自己的时序** —— 能省大量瞎猜。
   建议在 P3 之前就把 PC 侧抓包链路搭好。
2. **Windows 作 A2DP source 默认多用 44.1 kHz SBC** —— 这恰好命中 3.5 节指出的
   "44.1 kHz 分支在 54L15 上从未验证过"（bap 只跑过 48 kHz）。
   所以 P2 阶段**必须把 44.1 kHz 和 48 kHz 两条 PLL 分支都单独测一遍**，不能只测 48 kHz。
3. 记录实际用的 PC 蓝牙适配器（芯片/驱动版本）。不同 BT 控制器的 page / SSP 时序差异会被
   误判成移植问题；换过适配器就要重新建立基线。

### 我判断为**不缺**的（已核实，无需额外输入）

- SBC 库（源码编译，架构无关）
- PSA / ECDH（CRACEN 后端，PSA API 不变）
- I2S 从模式（54L15 的 MCK 须用 16 MHz，但 codec 侧 R 分频补偿后下游零改动，见 3.5）
- RADIO 专有 1 Mbit 模式 + bit counter + 5 字节地址（全部存在）
- TIMER / DPPI 与 RADIO 同域（无需 PPIB）
- 内存（256 KB SRAM 够用）、Flash（1524 KB RRAM 充裕）、CPU（128 MHz，2 倍余量）

---

## 8. 主要风险

| 风险 | 影响 | 缓解 |
|---|---|---|
| **54L15 射频时序与 52840 差异大于预期**，page response 窗口对不上 | P3/P4 卡住 | 第 5 节的三段式标定；先放宽 `RX_GUARD_US`；用 52840DK 当已知良好的对端做双板对打定位 |
| **ISR 抖动**（DPPI 通道开关的函数调用开销 + 54L 的时钟门控） | 槽同步失败、`late` 计数飙升 | 必须上 errata 54L-20 的 constlat；必要时热路径退回直写 DPPIC `CHENSET` |
| `PHYEND` 与 `END` 语义在某些包长下不等价 | 偶发丢包 | 中断和 SHORTS 统一用 PHYEND，不混用（3.1 注意点 A） |
| 54L15 上 `BT_LL_SOFTDEVICE=n` 与 board defconfig 的 `HAS_BT_CTLR` 打架 | 编译失败 | P1 阶段即暴露，用 `boards/*.conf` 覆盖 |
| P1 引脚不够，I2S + I2C + console 抢资源 | 板级方案受限 | 已有 bap 的验证方案（牺牲 uart20、console 走 uart30） |
| servo 增益在 1 MHz 时基下失配，音频慢漂 | P5 音质问题 | 按新时基重调 `audio_out.c:446` 的增益系数；servo 逻辑本身是自适应的。注意：**MCK 改 16 MHz 不影响 servo 增益**（R 分频补偿后每 LSB 仍是 1600 Hz），这条风险只来自 GRTC 时基 |
| 重构（P0）引入回归，与平台问题混淆 | 调试时间翻倍 | **P0 严格只在 52840 上验收后才进 P1** |
| **ISR 里调用了在 54L15 上不再 ISR 安全的驱动**（已实际踩到并修复，见第 11 节） | 内核超时链表被悄悄破坏，过一阵才在 `sys_clock_announce` 里 MPU FAULT | 中断路径上的每个内核/驱动调用都要在 54L15 上重新确认；调试阶段打开 `CONFIG_ASSERT` + `CONFIG_SPIN_VALIDATE` |
| **errata 54L-41**：BR 信道 30 / 62（2432 / 2464 MHz）灵敏度 −2 dB | 仅在边缘距离时这两个信道先丢包；近距离调试无感 | **无 workaround，接受**。注意别把 `ch_miss[30]` / `ch_miss[62]` 偏高当成 bug 去追（第 10 节） |
| 16 MHz MCK 超出该 TLV320 型号的 PLL 输入上限 | P2 出不了声 | 退路 `P=4, R=4`，MCK/P 回到 4 MHz；servo 增益仍不变（见 3.5） |

---

## 9. 改动文件汇总（预估规模）

| 文件 | 动作 | 规模 |
|---|---|---|
| `src/br_hw.h` | 新增 | ~60 行 |
| `src/br_ll.c` | 改：HAL 化 RADIO、gppi 化 PPI、nrfx_timer、重写 hfclk | ~150 行改动 / 1335 行 |
| `src/br_sec.c` | 改：ECB 分支 `#if` | ~10 行 |
| `src/audio_out.c` | 改：I2S 实例宏 + MCK 宏 + codec PLL 的 R 分频 | ~10 行 |
| `src/main.c`、`br_ctrl.c`、`br_bb.c` | 不动 | 0 |
| `app.overlay` | 删除，搬到 `boards/nrf52840dk_nrf52840.overlay` | 移动 |
| `boards/nrf54l15dk_nrf54l15_cpuapp.overlay` | 新增 | ~70 行 |
| `boards/*.conf` 两个 | 新增 | ~10 行 |
| `prj.conf` | 改：移出平台相关项 | 几行 |
| `CMakeLists.txt` | 改：项目名 | 1 行 |

---

## 10. nRF54L15 Errata 核对结果

方法：用 `nrf54l_erratas.h` 自动提取每条 anomaly 对 `NRF54L15_XXAA` 的判定，
得到 **58 条生效**（1, 6, 7, 8, 9, 10, 13, 15–28, 30, 31, 35, 37, 39, 41, 43–50, 54, 56, 58,
59, 60, 63, 68, 72, 73, 100–103, 105, 106, 109, 111, 112, 114, 115, 116, 120, 132），
再逐条对照本项目的实际用法筛选。

### 需要动手的

针对本机芯片 **QFAA-B00（Revision 1）**，并对照
[NCS 的 errata workaround 状态表](https://nrfconnectdocs.nordicsemi.com/ncs/latest/nrf/app_dev/device_guides/nrf54l/errata_nrf54l.html#errata-workaround-status-per-device)：

| ID | 模块 | 标题 | NCS 是否已自动处理 | 我们要做什么 |
|---|---|---|---|---|
| **20** | CLOCK | RADIO payload is not transmitted | **Not implemented** | **必须自己做**：`nrfx_power_constlat_mode_request()`（3.3b） |
| **24** | DPPI/TIMER | EVENT_COMPARE is not generated when using PPI | **Not implemented** | **必须自己做**：`cc_guard()`（3.2） |
| **39** | CLOCK | Device can behave erratically after XOSTART | **Enabled**（NCS 已处理） | 仍跟随 ESB 调一次 `NRF_CLOCK_TASK_PLLSTART`（3.3b）—— 重复触发无害，且 ESB 在 NCS 已 Enabled 的前提下依然这么做 |
| **41** | RADIO | Sensitivity degraded on n×32 MHz channels | 无 workaround（**硬件限制**） | **无需也无法处理，接受即可** —— 详见下方 |

#### errata 41 的定论：适用，但无需处理

`QFAA-B00` **在适用范围内**（文档明列 `QFAA-B00, CAAA-B00`）。但该条目**没有 Workaround 章节** ——
只有 Symptoms / Conditions / Consequences，是一条无解的硬件特性。具体影响：

- 受影响信道只有 **2432 MHz 和 2464 MHz** 两个（不是我先前写的"含 2496"）。
  对应本项目的 `NRF_RADIO->FREQUENCY = 2 + ch` → **BR 信道 30 和 62**。
- nRF1M 模式下灵敏度降 **约 2 dB**，79 个信道里占 2 个（2.5%）。

**对开发调试没有影响**（DK 与 PC 近距离，2 dB 完全无感），只在边缘距离时这两个信道会先丢包。

> **写给将来调试的自己**：做远距离测试时，`ch_ok[]` / `ch_miss[]` 统计里
> **ch30 和 ch62 的 miss 率略高是正常现象，不是 bug** —— 别去追这个。

### 经核对**不适用**的（重要，避免白做工）

| ID | 标题 | 不适用的理由 |
|---|---|---|
| **22** | TIMER: EVENTS_COMPARE[n] event is not generated | 条件要求 TIMER **先用过 counter mode 数到 1**。我们只用 timer mode，从不用 counter mode |
| **25** | TIMER: EVENT_COMPARE[n] is not generated | 条件要求 TIMER **被 stop 过且由 PPI 启动**。我们的 TIMER 自由运行、从不 stop、用 `TASKS_START` 直接启动 |
| **49** | RADIO: First bits of on-air packet are not correct | 条件要求 `PCNF0.S1LEN ≤ 4` **且** `PCNF0.S1INCL = 1`。我们的 PCNF0 只设了 `PLEN_8bit`，S1LEN 和 S1INCL **都是 0** → 条件不成立 |
| **26** | DPPI: PPIB between domains uses wrong security attribution | 我们的 3 条连接全在 radio domain 内，**不跨域、不用 PPIB**（3.2） |
| **30** | CLOCK/GRTC: GRTC operates incorrectly at low temperature | 低温条件；室内调试不涉及。但若将来做温度测试，会影响 servo 时基（3.5） |
| **44** | EASYDMA: DMA.RX.AMOUNT not updated after match event | 我们用 `PACKETPTR` + 静态长度（`STATLEN`），不依赖 RX.AMOUNT |
| 1, 102 | CCM 相关 | 不使用 CCM 外设（BR 的 E0/AES 走 ECB 或软件，3.4） |
| 7, 8, 21, 54 | UARTE / SPIM / SPIS | console 只做单向 printk；不使用 SPI |
| 105 | TWIM 在 clock stretching 时 disable 会卡死 | codec I2C 只在初始化和音量调整时用，不做运行时 disable。**但若 P2 出现 I2C 挂死，优先怀疑这条** |
| 其余 | VPR / KMU / RRAMC / SAADC / GPIO / RESET / COMP / SPU 等 | 本项目不涉及这些外设 |

### 芯片 revision：**QFAA-B00 = Revision 1**（2026-11-10 已确认）

**这条不确定性已关闭，且没有带来任何额外工作。** 确认结果：

| 原先担心的 | 结论 |
|---|---|
| 54L-38「CPU can malfunction after sleep」 | **不适用** —— EngB 独有，Revision 1 已修复 |
| 54L-32「Regulators have incorrect trims」 | **不适用** —— 同上 |
| 54L-40「Band edge transient power with range extender」 | **不适用** —— 同上 |
| 54L-33「RADIO: GPIOs can exhibit radiated emissions」 | **不适用** —— 文档明列仅 `CAAA-B00`，本机是 `QFAA`。**即便适用也只是 EMC 合规问题**（后果是"辐射发射可能超标"），不影响功能；且 workaround 是 PCB 级的，而我们的 I2C 跑 100 kHz，远低于它建议的 1 MHz 翻转上限 |
| 54L-31「Current consumption higher in sleep」 | 适用（Rev2 已修），但**与本项目无关** —— 我们不做低功耗 |

**一个值得记住的教训**：errata 的 build code 字段**不只区分 revision，还区分封装**
（`QFAA` vs `CAAA`）。errata 33 就只影响 `CAAA`。我先前只按 revision 维度分析，漏了这一维 ——
所以你把 build code 说准确（`QFAA-B00` 而非 "B0"）是有实际价值的，它直接排掉了 33。

预期 MDK 的 `var2`（`0x00FFC344`）会读到 **`0x01`**。仍建议在 P2 首次烧录时打印一次做个交叉确认：

```c
printk("54L id=%02x rev=%02x
", *(uint32_t *)0x00FFC340, *(uint32_t *)0x00FFC344);
```

读到 `id=1c rev=01` 即与 `QFAA-B00` 一致。（若不是 `0x01`，回头再查。）

#### 三个 revision 的 build code 对照

| Revision | build codes | 差异（对我们而言） |
|---|---|---|
| Engineering B | `QFAA-BB0`, `CAAA-BA0` | 多 **32**（Regulators have incorrect trims）、**38（CPU can malfunction after sleep）**、40 |
| Revision 1 | `QFAA-B00`, `CAAA-B00` | 32 / 38 / 40 已修复 |
| Revision 2 | `QFAA-C00`, `CAAA-C00`, `QDAA-C00`, `QGAA-C00` | 另修复 31、33、40 |

（`0x00FFC340` 读到 `0x1C` 即确认是 nRF54L15。）

---

## 11. 实施记录（2026-11-10）

### 阶段结果

| 阶段 | 结果 |
|---|---|
| P0 | 通过。52840 上 134 kbps、late 0、播放时 miss ~16%，与 10-29 基线一致 |
| P1 | 通过。两块板编译通过；54L15 上 MPSL / SDC 均未被拉入 |
| P3 | 通过。PC 能列出 "nRF54L15 经典蓝牙音箱"，**未改任何时序常数** |
| P4 | 通过。SSP（CRACEN）、认证、AES-CCM（软件 AES）、A2DP 全部正常；54 s 播放 2537 包 lost 0、134 kbps、late 0、micbad 0、resp max 533 µs、miss ~16% |
| P2 / P5 | 待 codec 换到 54L15DK |

### 计划外发现

1. **两块板共用一个 BD_ADDR**：Windows 按地址合并设备，导致分不清是哪块板。已改为按 SoC 区分：52840 `A1:B2:47:3A:2B:1C`（不变），54L15 `A1:B2:47:3A:2B:54`（`br_ctrl.c` 的 `DEV_LAP`）。
2. **ISR 里的 `sys_rand32_get()` 在 54L15 上不安全**（计划漏项）：52840 的熵源是 `ENTROPY_NRF5_RNG`（可在中断调用），54L15 是 `ENTROPY_PSA_CRYPTO_RNG`（CRACEN，要拿 `k_mutex`）。
   在 RADIO ISR 里算 inquiry 随机退避时调用它，破坏了 `ctrl_thread` 的超时节点，表现为 `ACL connected` 后在 `sys_clock_announce` 里 MPU FAULT（`MMFAR 0x0`）。
   靠 `CONFIG_ASSERT` 抓到 `ASSERTION FAIL [!arch_is_in_isr()] @ kernel/mutex.c:115`，IPSR = RADIO_0。
   修复：ISR 改用 xorshift32，种子在 `br_ll_init()`（线程上下文）里取一次 `sys_rand32_get()`。
3. **时序常数无需标定**：`TX_RAMP_US=40`、`RX_GUARD_US=40`（ESB 起点值）在 54L15 上直接与 52840 打平，第 5 节的 trim 扫描未用上。可选优化：把 guard 收紧回 25。
4. **软件 AES 比 52840 的硬件 ECB 更快**：6.4 µs/块 vs 19.7 µs/块；CCM 339 B 335 µs vs 485 µs。
5. **errata 41 实测无可见影响**：ch30 的 miss 率与其他信道无异。
6. 调试辅助（保留）：启动时打印 `BD_ADDR`、`TIMER<n> base … prescaler …`（52840 应为 4，54L15 应为 5），54L 上打印 `id/rev`（本机 `1c/01` = QFAA-B00）。

### 交接（2026-11-10）

后续由另一位同事接手。交接提示词见 `HANDOFF_PROMPT.md`，配套材料在 `handoff/` 目录：调试配置 `debug_assert.conf`、重构前的 52840 基线固件、两份播放成功的会话日志、串口抓取脚本 `uart_capture.py`。

### 52840 上 codec 失锁（2026-11-10 收工后发现，**52840 的既有问题，不是移植引入的**）

现象：52840 空闲约 842 秒后，`audio idle ... blocks=` 停止增长。用户用示波器确认：**MCLK（4 MHz）还在，WCLK 消失**。codec 是 I2S 主机，说明 TLV320 的 PLL 失锁了。停住前后没有任何日志异常（没有 I2C 错误、没有连接或建流事件）。

根因（有数据手册依据）：TLV320DAC3100 数据手册 SLAS671C 第 6.3.11.1 节原文规定，小数模式（D≠0000）必须满足 "80 MHz ≤ PLL_CLKIN × J.D. × R / P ≤ 110 MHz" 且 **"R = 1"**。
52840 当前配置为 P=1、**R=4**、J=5、D=3760/6448，**违反了 R=1**。这也解释了原代码注释里"每次锁定偏差不同、最多差 1%"的现象，以及空闲时 `rate error` ±1800 ppm 的抖动。
兄弟型号 AIC3104 的手册还要求 D≠0 时 10 MHz ≤ PLL_CLKIN/P ≤ 20 MHz、4 ≤ J ≤ 11。这一条**在 DAC3100 正文里没有找到**，只能作为佐证。

**54L15 的配置（MCK 16 MHz、P=1、R=1、J=5）是合规的，不受影响。**

52840 的修复方案（**尚未实施**，P6 处理）：52840 的 MCK 最高为 4 MHz（`32MDIV8`），所以改为 R=1，把倍数挪到 J 上：
- 48 kHz：P=1，R=1，J=21，D=5040 → PLLCLK 86.016 MHz（不变）
- 44.1 kHz：P=1，R=1，J=22，D=5792 → PLLCLK 90.3168 MHz（不变）
- NDAC、MDAC、DOSR、BCLK_N 不变；D 每个 LSB 对应 400 Hz（原来是 1600 Hz）
- **必须同时修改**：`codec_setup()` 里的寄存器 0x06（J）要按采样率和芯片设置；`audio_out_servo()` 中的 `(50000 + d_nominal)` 写死了 J=5，要改成 `(J * 10000 + d_nominal)`；`D_TRIM_MAX` 要重新评估。
- 验收：空闲时 `rate error` 接近 0 且稳定；长时间（≥ 1 小时）空闲加播放测试中，`blocks` 不再停住。如果仍然失锁，说明 AIC3104 那条 10 MHz 下限也适用于 DAC3100，52840 只能给 codec 外接 10–20 MHz 的 MCLK。

### P2 首次带 codec 启动（2026-11-12，未通过，待现场测量）

用户已确认 codec 接到 54L15DK。未修改应用源码、板级配置或射频时序；52840 未烧录。
更新本文前已备份为 `PORT_nRF54L15_PLAN.md.p2bak_20261112`，并核对 SHA256 一致。

- Nordic MCP 枚举确认：54L15 `001057741787`，VCOM0=COM5；52840 VCOM0=COM3。
- NCS v3.4.1 / 工具链 `4f5b6ad6dd`，对 `build_nrf54l15` 做 pristine sysbuild，
  目标 `nrf54l15dk/nrf54l15/cpuapp`，显式使用 `handoff/debug_assert.conf`。
  已替换旧临时目录的缓存路径。构建成功：FLASH 274560 B，RAM 132632 B。
- 最终配置确认：`CONFIG_ASSERT=y`、`CONFIG_SPIN_VALIDATE=y`、
  `CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC=1000000`、`CONFIG_NRF_GRTC_TIMER_SOURCE_LFXO=y`；
  `CONFIG_MPSL`、`CONFIG_BT_LL_SOFTDEVICE` 未启用。
  构建仍有现有源码告警（包括 deprecated API、数组越界和字符串截断告警），本轮未处理。
- COM5 在烧录前已打开，115200 baud、DTR/RTS=true。烧录命令明确指定
  `--dev-id 1057741787 --erase-mode ranges --no-rebuild`。
  runner 确认仅擦除固件涉及范围，编程、校验和复位成功；未 recover 或修改保护设置。

完整串口记录：`handoff/p2_54l15_20261112_boot.log`。文件开头包含烧录前旧固件的空闲输出；
本次验收只统计 `*** Booting nRF Connect SDK v3.4.1-b20f8619ba9a ***` 之后的内容。
UART 服务最终 `dropped=0`，未报告串口错误；本轮抓取已停止并释放 COM5。

| 检查项 | 结果 / 原始证据 |
|---|---|
| 芯片 | `54L id=1c rev=01` |
| 安全自测 | `SECSELFTEST failures=0` |
| 地址 | `BD_ADDR A1:B2:47:3A:2B:54` |
| TIMER | `br_ll: TIMER10 base 32000000 Hz prescaler 5` |
| 蓝牙初始化 | `BR/EDR set connectable and discoverable done` |
| codec I2C | 启动后未出现 `codec write ... failed` 或 `codec setup failed`；未做寄存器读回 |
| 断言 / 故障 | 抓取期间未见 `ASSERTION FAIL` 或 `FAULT` |
| 启动 servo 打印 | 六次均为 `audio: codec rate error 0 ppm (D trim 1200)`，**不能当作收敛** |
| 空闲首条 | `audio idle: t=9268 ms blocks=908 rate error -474541 ppm` |
| 空闲末条 | `audio idle: t=141610 ms blocks=14809 rate error -474664 ppm` |
| 稳定性 | 132342 ms 观察区间内 blocks 持续增长，但误差为 -475227 至 -474213 ppm，严重异常 |
| 实际听感、双采样率 | 未收到听音确认；未配对播放，无 `stream configured` 记录，48/44.1 kHz 均未验收 |

按每块 240 frames 和上述 blocks 增量推算，处理速率约 **25209 frames/s**，明显不符合
初始化目标 48000 Hz。此值是软件回调计数推算，**不是示波器测得的 WCLK**，尚不能据此
判定 MCLK 的实际频率或直接修改 PLL/servo 参数。

已核对 `audio_out.c` 与 bap 参考的关键配置一致：`NRF_I2S_MCK_32MDIV2`、
P=1/R=1/J=5、D=3760、NDAC=7、MDAC=2、DOSR=128。
另外，`decode_thread()` 在启动校准期间也会调用 `audio_out_servo()`；
后者在采样窗口不足半秒时返回 0，因此启动打印的 0 不足以证明频率正确。
该并发调用问题及音频时钟异常仍待定位，未作推测性修复。

下一步：确认两声提示音的听感，并在 codec 端实测 MCLK/WCLK/BCLK
（48 kHz 配置目标分别为 16 MHz / 48 kHz / 1.536 MHz；BCLK 初次记录误写为 3.072 MHz，
已根据下方 13:11 的实测和配置核对更正）。
然后根据实测区分时钟/PLL问题与回调计数/时基问题，再决定最小修复。
当前 **P2 未通过，P5/P6 未开始**；不可因 I2C 无报错或 blocks 增长而标记音频通过。

### P2 更换为 Revision 2 DK（2026-11-12，启动速率检查通过，听音与双采样率待验收）

替代板：J-Link `001057771714`（nrfutil 烧录输出省略前导零为 `1057771714`）。
用户提供 DK v0.9.3、芯片 QFAA-C00，并确认 codec 已接好、供电核对完成且已上电。
MCP 枚举 VCOM0=COM16、VCOM1=COM15；本 sample 的 uart30 控制台使用 **COM16**。
旧板 `1057741787` 不再是本次烧录目标，52840 未动。

#### 换板前的勘误复核

核对 Nordic 编写的 [Revision 2 Errata v1.1，2026-05-12（DigiKey 镜像）](https://mm.digikey.com/Volume0/opasdata/d220001/medias/docus/8938/NRF54L15-CAAA.pdf)
及本地 NCS v3.4.1 的 MDK / nrfx 源码：

- QFAA-C00 属于 Revision 2。20/24/39/41 仍存在，不移除已有 constlat、
  `br_cc_guard()` 和 PLLSTART 路径。nrfx 的 XO 启动函数在启动 XO 前执行 39 的 PLLSTART 规避。
- 官方 Fixed anomalies 表明确列出 31/33；不能仅凭软件判定宏把其他编号也当作相对 Rev1 新修复的条目。
- **修正第 10 节对 GPIO 的笼统归类：100/103 对 codec 接线有影响，并非“不涉及”。**
  100 的上电复位短暂引脚短接覆盖 P1.04-P1.07、P1.11、P1.12、P1.14。
  上电时不要保持 nRESET 有效；硬件必须能容忍 POR 期间的短暂短接。
  103 要求低于 VBOR.OFF 的掉电时间超过 50 ms；换线应全部断电并等待充分放电，
  不让独立供电的 codec 在 DK 未供电时主动驱动信号。
- 105 的 TWIM 时钟拉伸期间禁用问题仍存在。未在所查文档中发现 I2S/MCLK 频率减半的勘误，
  因而不能由换板决定反推旧板损坏或把此前音频异常归因于某项 erratum。

#### 构建、烧录与启动证据

应用源码、overlay、PLL 参数及射频时序均未修改。发现原构建产物在上午测试后于 11:35
重新生成过，因此本次使用 Nordic MCP 对现有 54L15 构建配置做 pristine 重建，
并重新核对断言启用、1 MHz GRTC、MPSL/SDC 未启用和目标无 `/ns`。
FLASH 274560 B / RAM 132632 B，与上午构建相同。
本次重建 HEX 的 SHA256 与 11:35 产物相同：

`A48E6FB44B76B68A49E572E4357EFDCED89DA757C2E8482B02AAE483EDC3CBC3`

上午旧板测试前未记录 HEX 哈希，故这里只能声称同一应用源码和核对过的调试配置，
不能声称与上午旧板固件已证明逐字节相同。
确认 COM16 已打开且 DTR/RTS=true 后，使用
`west flash --no-rebuild ... --dev-id 001057771714 --erase-mode ranges`；
固件范围擦除、编程、校验和复位均成功，未 recover 或改保护设置。

日志：`handoff/p2_54l15_rev2_1057771714_20261112_boot.log`。
第 204 行起是本次烧录后的启动；前面是新板烧录前已有固件的输出，不混入下表统计。

| 项目 | 旧板本轮首次 P2 | 新板烧录后 |
|---|---|---|
| 芯片识别 | `54L id=1c rev=01` | `54L id=1c rev=02`，与 QFAA-C00 一致 |
| 启动 D trim | 1200，饱和 | 0 → 1 → 2，随后保持 2（六条启动打印） |
| 空闲 rate error | -475227 至 -474213 ppm | **-32 至 +29 ppm** |
| 软件回调推算速率 | 25209 frames/s | **48000.74 frames/s** |
| blocks | 持续增长，但速率异常 | 130308 ms 内从 1725 增至 27787，持续增长 |
| codec I2C 失败日志 | 0 | 0 |
| ASSERT / FAULT | 0 | 0 |

原始证据：

```text
SECSELFTEST failures=0
audio: codec rate error 0 ppm (D trim 2)
BD_ADDR A1:B2:47:3A:2B:54
br_ll: TIMER10 base 32000000 Hz prescaler 5
BR/EDR set connectable and discoverable done
audio idle: t=9268 ms blocks=1725 rate error 8 ppm
audio idle: t=139576 ms blocks=27787 rate error 0 ppm
```

结论：**新板的默认 48 kHz 启动速率/servo 检查通过，旧板约 -47% 的异常未复现。**
回调计数不是示波器实测，启动 `0 ppm` 也不单独用作收敛证据。
未收到提示音听感确认，未开始 Windows 配对/播放，无 `stream configured` 记录；
**完整 P2（听音及 48/44.1 kHz）、P5、P6 仍待完成**。
下一步先确认两声提示音，再开始抓取后指导 Windows 删除旧设备记录、重新配对并播放，
按协商日志分别验收两种采样率。

本轮 UART 抓取无丢行（`dropped=0`）、无串口错误，已停止并释放 COM16。
更新本文前已备份为 `PORT_nRF54L15_PLAN.md.p2rev2bak_20261112` 并核对 SHA256。

### P2 提示音与时钟实测确认（2026-11-12 13:11）

用户确认新板 `001057771714` 的两声提示音均可听见，音高正常；
示波器实测 MCLK / WCLK / BCLK 分别为 **16 MHz / 48 kHz / 约 1.54 MHz**。
结合前述启动日志，**默认 48 kHz 的启动音频、时钟和 servo 子项通过**。
这不是 A2DP 播放验收，44.1 kHz 分支及 P5 长时间播放仍待实测。

纠正此前的 BCLK 目标：

| 配置 | WCLK | BCLK（16 bit × 2 channels） |
|---|---|---|
| 48 kHz | 48 kHz | **1.536 MHz**，与用户约 1.54 MHz 的测量一致 |
| 44.1 kHz | 44.1 kHz | **1.4112 MHz**，待测 |

`audio_out.c` 中 codec 为 I2S master，16-bit stereo，DOSR=128、BCLK_N=4；
`0x1D=0x01` 选择 DAC_MOD_CLK，BCLK 为 fs × 128 / 4 = fs × 32。
nRF I2S 为 slave；其 `.ratio = NRF_I2S_RATIO_64X` 是 MCK/LRCK 配置项，
不能解释成 codec 必须提供 64 个 BCLK/帧。**无需修改分频器、PLL 或源码。**

已为下一步 Windows 删除旧配对记录、重新配对及播放启动持久串口抓取：
COM16，115200 baud，DTR/RTS=true，UART HTTP 端口 8100。
日志为 `handoff/p2p5_54l15_rev2_20261112_playback.log`。
本次准备时已确认串口打开且收到空闲日志；尚无本轮播放验收结论。
服务会跨对话保持运行并独占 COM16，播放测试结束后需停止并释放端口。
后续以 `stream configured: ... Hz` 确认实际 A2DP 协商采样率，不由 Windows 默认格式推断。
更新本文前已备份为 `PORT_nRF54L15_PLAN.md.p2scopebak_20261112` 并核对 SHA256。

### P2 的 44.1 kHz 播放及 P5 首次长播（2026-11-12，P5 失败）

用户在 13:19 报告已开始播放、声音正常无卡顿，随后确认约 3 分钟开始明显卡顿。
本次 Windows 实际协商 **44100 Hz / 2 ch**，不是预期的 48 kHz：

```text
config request accepted: sbc 21 15 bitpool 2-16
stream configured: 44100 Hz, 2 ch
stream started
```

因此，结合 48 kHz 启动提示音及示波器结果，P2 的两个 codec 采样率分支都有了实际出声依据；
44.1 kHz 在首次约 191 秒播放期间 servo 和音频队列稳定。
**这不代表长时间全链路通过：P5 明确失败，不能进入“已完成”状态。**

最终日志：`handoff/p2p5_54l15_rev2_20261112_playback.log`，1158 行。
记录的实际播放时长为 **492348 ms（8 分 12 秒）**，未达到 10 分钟；
但在 193107 ms 已违反 underrun=0，此后 late 也不为 0，无需继续凑时长来判断本轮失败。
未修改源码、PLL、servo、时序或协议行为，未复位或断开 PC 蓝牙。
已结束本轮 UART 抓取并释放 COM16，服务最终报告 `dropped=0`、无串口错误；
停止串口抓取不等于停止 Windows 音乐，用户是否暂停播放需另行确认。

#### 分段指标

| 指标 | 52840 基线稳定段（48 kHz） | 新板正常段（至 191077 ms，44.1 kHz） | 新板本轮末尾（492348 ms） |
|---|---|---|---|
| SBC 码率 | 约 134 kbps | 约 123 kbps | 累计 90 kbps |
| A2DP lost | 0 | 0 | **3078** |
| LLSTAT late / micbad | 0 / 0 | 0 / 0 | **9 / 0** |
| resp max | 571 us | 544 us | **587 us** |
| audio underruns | 0 | 0 | **70** |
| audio fill | 约 4200-5800 / 9600 | 3360-5520 / 9600 | 5280 / 9600，但异常段剧烈波动，不能用末值判稳定 |
| qdrop / pcmdrop / decerr | 0 / 0 / 0 | **1 / 0 / 0** | **1 / 512 / 0** |
| 正常段 rate error | 基线抖动较大 | -105 至 +114 ppm | 1487 ppm |
| CHMISS | 约 16% | 完整稳定窗口的逐信道百分比均值约 **23.37%** | 包型改变后不能直接与正常段比较 |
| blocks | 增长 | 增长 | 始终增长，未出现先前旧板那种速率异常或计数停止 |
| 断连 / ASSERT / FAULT | 此处只取稳定段 | 未见 | 整份本轮日志未见 |

本轮每个 A2DP 包有 15 个 SBC frame，每个 frame 45 bytes；按 128 PCM samples/frame，
44.1 kHz 的 SBC 理论码率约 124.03 kbps，因此正常段的 123 kbps 不能机械地与 48 kHz
的 134 kbps 判为回归。`qdrop=1` 在第一条播放统计中已存在，此后未增长；不能宣称零队列丢包。
CHMISS 的定义是“该信道没有收到主机包的槽比例”，不是 A2DP 丢包率，且两次包化方式不同；
23.37% 与 16% 的差异仍需同采样率/同包化方式对照，不先改 RX_GUARD。

#### 可确认的异常顺序（不是根因定论）

1. 191077 ms 仍为 lost=0、underruns=0、late=0，DM1=74、DH1=116263。
2. **193107 ms**：首次 lost=5、underruns=1，rate error=-12 ppm；
   DM1 增至 858，DH1 增至 116882。此后 **DH1 停在 116882，DM1 持续增长**。
3. 197190 ms：首次 pcmdrop=8，lost=51、underruns=2；late 仍为 0。
4. **225687 ms** 才首次出现 late=1，resp max=586 us，比首个 underrun 晚约 32.6 秒。
5. 末尾 DM1=233733，DH1 仍为 116882，音频大量丢包和 underrun 持续增加。

关键原文（日志第 537 行起）：

```text
A2DP: 4426 pkts 66390 frames 2987550 bytes lost 5 over 193107 ms (123 kbps)
audio: fill 6720/9600 underruns 1 blocks 145819 qdrop 1 pcmdrop 0 decerr 0 dec_max 58496 us rate err -12 ppm
LLSTAT ok=120385 bad=187 miss=43471 late=0 tx=120385 paybad=1237 micbad=0 resp max=548 avg=505
LLTYPES null=2452 poll=200 dm1=858 dh1=116882 other=0
```

包型退为 DM1 与首个音频异常同一统计窗口出现，随后音频数据供应不足，
是下一步优先调查方向；现有日志不足以证明是谁、为何触发包型变化。
不应把后续 servo 偏差或 late 当成首发原因，也不应直接调增益、PLL 或时序。

旧 `handoff/log_52840_p0_playback.txt` 尾段同样有 DH1 停在 16740、DM1 增长、
lost/late 上涨的形态。这说明不能简单认定为 nRF54L15/44.1 kHz 独有问题，
但**相似形态不等于已证明同一根因**，也不符合“偶有几十个 lost 且 LL 正常即可接受”的条件。

源码核对：`br_ctrl.c` 当前忽略 `LMP_AUTO_RATE`、`LMP_PREFERRED_RATE`、`LMP_SET_AFH`，
`LM_TRACE=0`，所以本轮没有这些事件的时序证据。**不能宣称 AFH 已被确认是根因。**
建议下一轮仅添加少量、线程上下文的相关 LMP 收发诊断，不启用全量慢速 trace，
不在 ISR 中加打印或非 ISR 安全调用，不扩大到 AFH 功能实现。
已请求用户先停止播放并确认下一步；尚未收到该确认，未增加诊断代码或烧录新固件。
更新本文前已备份为 `PORT_nRF54L15_PLAN.md.p5failbak_20261112` 并核对 SHA256。

### 下一轮诊断 UART 改为 1 Mbaud（2026-11-12，已构建，尚未烧录）

用户建议下一轮提高串口波特率，以减少日志开销。采纳为 **54L15 诊断专用**配置，
不改两块板的常规 overlay，也不改变蓝牙、PLL、servo 或射频时序。
新增 `handoff/debug_uart_1m.overlay`，仅设置 `uart30.current-speed = <1000000>`。
理论 8N1 字符传输能力从 11520 bytes/s 提升至 100000 bytes/s（约 8.68 倍），
但这不是 DH1→DM1 问题的修复，也不能代替控制日志数量。

54L15 诊断版需要 pristine 构建，同时传入：

```text
-DEXTRA_CONF_FILE=<APP>\handoff\debug_assert.conf
-DEXTRA_DTC_OVERLAY_FILE=<APP>\handoff\debug_uart_1m.overlay
```

已使用原 NCS v3.4.1、原 cpuapp 目标及 `build_nrf54l15` 完成 pristine sysbuild。
FLASH 274560 B / RAM 132632 B。生成的 DTS 确认 console 仍是 uart30，
`current-speed = <0xf4240>`（1000000）；断言与 spin validation 保留，MPSL/SDC 未启用。
新 HEX SHA256：

`4D979D58D3DB49540C8F5F0F77719CC40A8C7BC9BC282E1B44C984C3916E7A57`

**尚未烧录或复位，板上仍是 115200 baud 固件。**
用户尚未确认暂停播放；现场 VCOM 的 1 Mbaud 接收稳定性要在下一轮启动抓取中验证，
不能由编译通过宣称已验证。后续先确认暂停，再以 COM16 / **1000000 / 8N1**
启动抓取并定向 ranges 烧录；只更改 PC 端波特率而不换固件会产生乱码。
使用 `uart_server.py serve` 或 `uart_capture.py` 时均须显式传入 `--baud 1000000`，
两者的默认值仍为 115200；同一时间只运行一个串口读取器。
切换波特率前先关闭旧的串口服务，不复用 baud 不匹配的服务。

恢复常规固件（包括 P6）时必须 pristine，并清除额外片段：
`-DEXTRA_CONF_FILE=`、`-DEXTRA_DTC_OVERLAY_FILE=`，或使用不带这些片段的新鲜配置；
随后串口恢复 115200。不要把此 uart30 片段用于 52840 构建。

重建前已保存本轮失败时的 115200 baud 固件为
`handoff/p5_rev2_115200_20261112.hex`，SHA256 为
`A48E6FB44B76B68A49E572E4357EFDCED89DA757C2E8482B02AAE483EDC3CBC3`，
用于需要时的可追溯对照；烧录它仍须指定目标序列号和 ranges 擦除。
本轮尚未加入 LMP 诊断代码。文档修改前已备份为
`PORT_nRF54L15_PLAN.md.uart1mbak_20261112` 并核对 SHA256。

### 1 Mbaud + 选择性 LMP 诊断已部署（2026-11-12，等待重新播放）

用户补充观察：PC 重启后通常选 48 kHz，多次删除/配对后倾向于 44.1 kHz。
这是尚未做控制变量验证的主机行为线索，不直接归因于 Windows 缓存或固件；
每轮继续以 `stream configured` 为准，不自动重启 PC 或切换蓝牙。
随后用户确认已经暂停播放，才进行本轮改动与烧录。

修改前，`src/br_ctrl.c`、`src/main.c` 和本文均备份为各自的
`.p5lmpbak_20261112` 文件，并核对 SHA256。

- `br_ctrl.c` 新增 `CONFIG_ASSERT` 门控的 `LMRATE` 诊断。仅记录功率请求、
  AUTO_RATE/PREFERRED_RATE、基本 features、QoS、MAX_SLOT、SET_AFH、
  扩展 packet-type-table 请求及上述相关 accepted/not-accepted 响应。
- RX 记录在 `ctrl_main()` 消费 LL 事件后的 LMP 处理路径中；TX 在 `br_ll_tx()` 返回后
  标记 `TXQ`（成功入队）或 `TXDROP`（入队失败），**不是空中发送确认**。
  `t` 为控制线程处理时的设备 uptime（ms），不是 RADIO 硬件捕获时刻。
- 每条最多输出 17 bytes PDU 的十六进制文本，超长显示 `...`；一次 `printk` 输出一条记录。
  不记录配对密钥/认证 PDU 或 ACL 音频内容，`LM_TRACE` 仍为 0。
- `main.c` 保留原有 `stream started` 行，在调试版额外输出
  `A2DPSTART t=<ms> ms`，其值与 `sink.t_start` 一致。
  这样能将 LMRATE 的绝对 uptime 与 A2DP 统计的相对播放时长对齐。
- 未修改任何 LMP 响应策略、AFH 行为、ISR、PLL、servo 或射频时序。
  这些日志用于确认是否有相关 LMP 事件，不能保证直接解释 PC 自主选择包型的内部原因。

两块板均通过 Nordic MCP 增量构建：

| 构建 | FLASH / RAM | 验证 |
|---|---|---|
| 54L15：assert + uart30 1M | 276052 B / 132632 B | HEX 包含 LMRATE/A2DPSTART，DTS 的 console=uart30、current-speed=1000000 |
| 52840：正常版 | 210792 B / 133832 B | CONFIG_ASSERT 未启用，HEX 中无 LMRATE/A2DPSTART 字符串；仅构建，未烧录 |

正常 52840 重建后的 HEX 并非与重建前逐字节相同，因此不以哈希宣称二进制零变化；
这里只验证构建及诊断门控，运行时回归仍属于 P6。
构建仅报告已有的 deprecated API / 注释告警，未新增编译错误。

54L15 诊断 HEX SHA256：
`7313F3CDEBFE5703441DF9ADB0368FF3A7ABBD3CCEA88A7DAD191994E5A690C3`。
确认 COM16 / 1000000 baud / DTR=true 抓取就绪后，定向
`--dev-id 001057771714 --erase-mode ranges --no-rebuild` 烧录，编程、校验、复位成功。

启动日志实测：

```text
54L id=1c rev=02
SECSELFTEST failures=0
LMRATE: selective ctrl-thread tracing enabled
br_ll: TIMER10 base 32000000 Hz prescaler 5
BR/EDR set connectable and discoverable done
```

1 Mbaud 下启动后文本正常，未见 UTF-8 替换字符、codec 写失败、ASSERT 或 FAULT；
启动 D trim 从 0 收敛到 2，随后观察到的空闲误差约 -26 至 +31 ppm。
这验证了 VCOM 的 1 Mbaud 启动接收，但长时间播放抓取能力和实际 LMP 事件尚待复测。

当前固件已是 **1 Mbaud 诊断版**。持久 UART 服务运行于 COM16 / HTTP 8100，
日志 `handoff/p5_lmp_1m_rev2_20261112.log`；首次烧录前可能有旧 115200 固件的乱码，
只分析本次 `*** Booting nRF Connect SDK ... ***` 之后的内容。
启动检查时服务 `dropped=0`、无串口错误，继续保持抓取以等待用户删除旧记录、重新配对并播放。
先维持当前 PC 状态复现，不用现在重启以争取 48 kHz；记录实际采样率。
P5 的原失败结论尚未改变，本轮诊断不是修复。

### 1 Mbaud 诊断复测结果（2026-11-12，48 kHz 也复现 DM1 回退，P5 仍失败）

用户从电影开头播放，与上一轮起播位置不同，记录为测试变量，不要求中途跳转。
本轮先遇到已知的无数据启动，再经用户手动恢复 PC 蓝牙后进入实际播放。
全过程未自动切换 PC 蓝牙、复位 DK 或再次修改固件。

#### 无数据启动与手动恢复

- 首次协商 `48000 Hz, 2 ch`，`A2DPSTART t=633640 ms`，但持续
  `0 pkts / 0 frames / 0 bytes / 0 kbps`、DH1=0，用户确认无声音。
- 按用户明确要求，提示其**手动关闭再开启 Windows 蓝牙**，并提醒 BLE 鼠标会暂时断连。
  以后同类情况也只提示用户操作，不擅自切换蓝牙。
- 此期间的 `stream released` / `ACL disconnected (reason 0x13)` 属于用户恢复过程，
  不混入恢复后的连续播放统计。
- 用户确认恢复声音。再次协商仍为 **48000 Hz, 2 ch**，
  新起点是 `A2DPSTART t=830380 ms`；首条非零数据为
  `70 pkts ... over 1523 ms (132 kbps)`，随后达到约 134 kbps。
  这也说明“PC 当前一定会选 44.1 kHz”不是固定规则。

#### 恢复后实际播放

完整记录在 `handoff/p5_lmp_1m_rev2_20261112.log`，共 1994 行。
恢复后的段落从第 719 行开始。首条到末条非零数据相隔 **668247 ms（11 分 8 秒）**，
已超过 10 分钟，但存在明确失败指标，不能按时长判通过。
用户最初反馈暂未听到卡顿，随后补充：只有开始的几十秒正常，之后持续明显卡顿，
持续约 4 分钟仍未自行恢复。听感记录以这次最新补充为准。
这与约 18-20 秒已有丢包/underrun 相符，早于约 202 秒的持续 DM1；
**不能把这轮最早的卡顿单独归因于后来的 DM1 回退。**

| 项目 | 恢复后的记录 |
|---|---|
| 实际采样率 | 48 kHz，双声道 |
| 首次 A2DP 丢包 | 17569 ms，lost=14 |
| 首次可完整解析的 underrun 非零行 | 19575 ms 附近，underruns=1、pcmdrop=21 |
| DM1 回退 | 202177 ms 的完整行已为 DM1=3786、DH1=130862；随后 DH1 不再增长 |
| 末尾 A2DP | 25049 pkts、200392 frames、9017640 bytes、**lost=6332**，over 669770 ms，累计 107 kbps |
| 末尾完整 audio 行 | **underruns=3、pcmdrop=61**，qdrop=0、decerr=0、blocks=299458 |
| 末尾完整 LLSTAT 行 | **late=17、resp max=592 us**，micbad=0 |
| 末尾完整 LLTYPES 行 | DM1=366568，DH1=130862 |
| 恢复后断连 / ASSERT / FAULT | 保存文本中未见；日志完整性限制见下方 |

末尾不同类型的“完整行”不一定属于同一个打印周期，不能伪装成同一瞬间的全量快照。
即使只用完整行，lost、underruns、late 和 resp max 也已违反 P5 验收。
**48 kHz 和 44.1 kHz 都观察到持续 DM1、DH1 停滞的形态，不能归为 44.1 kHz 独有问题。**

#### 1 Mbaud 日志完整性不合格

启动和空闲时的 1M 验证通过，**不等于播放负载下也能无损记录**。
恢复后的段落按完整格式检查得到：

| 前缀 | 完整行 | 以该前缀开始但格式残缺的行 |
|---|---|---|
| A2DP | 334 | 0 |
| audio | 131 | **203** |
| LLSTAT | 84 | **181** |
| LLTYPES | 115 | **107** |

还有部分行头完全丢失/拼接，不包含在上述“以该前缀开始”的计数中。
例如出现 `audio: ... qdrec_max ...`，或 audio 与 LLSTAT 文本拼在一起。
HTTP ring 中对应记录的 `partial=false`，不能解释为终端正常的半行提示符；
服务的 `dropped=0` 只证明 ring 未淘汰记录，**不能证明 UART/VCOM 端没有丢字节**。
因此没有把坏行当成零错误，也没有据此给 P5 通过结论。

保存文本仅有两次 FEATURES_REQ/FEATURES_RES 交换的四条 `LMRATE t=...`，
没有可辨认的包型回退附近的 AUTO_RATE/PREFERRED_RATE/SET_AFH 记录。
**由于日志残缺，不能从“没看见”推出这些事件没有发生，也不能确认 AFH 或 PC 自主策略是根因。**

已检查 printk/UARTE 和抓取器路径，但尚未确定丢字节位于哪一段。
`CONFIG_PRINTK_SYNC` 当前关闭；不要直接开启整条 printk 的 spinlock 同步来掩盖问题，
因为可能长时间屏蔽中断并破坏 625 us 链路时序。
下一轮建议先恢复已验证能完整抓取的 **115200 baud**，保留选择性 LMP 诊断，
取得可靠证据后再判断是否需要优化高波特率日志通路。

本轮抓取已停止，COM16 已释放；板上仍是 **1M LMP 诊断固件**，未回退波特率。
已请求用户暂停并确认下一轮方案，尚未收到新的暂停/回退确认。
文档更新前已备份为 `PORT_nRF54L15_PLAN.md.p5diagresultbak_20261112` 并核对 SHA256。

### 恢复 115200 的选择性诊断固件（2026-11-12，已烧录，等待播放）

用户在 14:18 确认“已暂停，同意 115200 复测”。本轮未修改 C 源码、协议、
PLL、servo 或射频时序，仅 pristine 重建 54L15：
保留 `EXTRA_CONF_FILE=handoff/debug_assert.conf`，显式清除 `EXTRA_DTC_OVERLAY_FILE`。
MCP 再次确认目标 `001057771714` / COM16；未操作 52840。

重建前已保存 1M 诊断 HEX 为 `handoff/p5_lmp_1m_rev2_20261112.hex`，
SHA256 `7313F3CDEBFE5703441DF9ADB0368FF3A7ABBD3CCEA88A7DAD191994E5A690C3`。
新 115200 HEX 的地址覆盖范围完全相同，仅 5 个编程字节变化：
`0x00040e44..0x00040e46`（1000000→115200）及 `0x00040e4a..0x00040e4b`
（对应 UARTE 波特率寄存器配置值）；诊断代码未改变。
新 HEX SHA256：
`B6D2E7BBD0D40C4FB57232FCB1AAC783E52E621CD32222763B6B8925B790F896`。

- 构建成功：FLASH 276052 B / RAM 132632 B。
- DTS 确认 console=uart30、current-speed=115200；assert/spin validation 仍开启，
  MPSL/SDC 未开启；HEX 保留 LMRATE/A2DPSTART。
- COM16 / 115200 / DTR=true 抓取就绪后，使用明确的
  `--dev-id 001057771714 --erase-mode ranges --no-rebuild` 烧录，编程及校验成功。
- 启动确认 `54L id=1c rev=02`、`SECSELFTEST failures=0`、
  `LMRATE: selective ctrl-thread tracing enabled`、TIMER10 prescaler 5 及 discoverable。
- 启动文本可读，无替换字符、codec 失败、ASSERT 或 FAULT；D trim 收敛到 2，
  初始空闲误差约 -33 至 +47 ppm。**播放负载下的日志完整性仍需本轮实测。**

当前板上固件已恢复 **115200 baud**，不是 1M。
持久抓取继续运行于 COM16 / HTTP 8100，日志为
`handoff/p5_lmp_115200_rev2_20261112.log`（本次启动从第 19 行起）。
启动检查时 `dropped=0`、无串口错误。
下一步按上一轮从电影开头播放，重点检查最初 30-60 秒的实际 SBC 数据、
丢包/underrun 和日志完整性，再观察后续 DH1/DM1 变化。
实际采样率及是否发生 0 kbps 后的主机恢复也要单独记录，不能仅凭固件只改波特率
就认定所有测试条件完全一致。
当前只完成日志配置回退，P5 的根因与失败尚未解决。
本文修改前已备份为 `PORT_nRF54L15_PLAN.md.p5uart115bak_20261112` 并核对 SHA256。

### 115200 复测与统计线程调度修正候选（2026-11-12，已部署，效果待播放验证）

#### 115200 复测：日志恢复完整，但仍卡顿

用户从电影开头播放，随后确认“没有多久就开始卡顿”。
本轮协商 48000 Hz / 2 ch，`A2DPSTART t=296088 ms`，无需用 1M 的残缺记录推测：

| 时点 / 指标 | 完整日志证据 |
|---|---|
| 1875 ms | 首条统计已 lost=1；underruns=0、late=0 |
| 12039 ms | lost=19、underruns=1；DM1=90、DH1=7711 |
| 14067 ms | lost=43、late=1；DM1=1257、DH1=8009 |
| 16096 ms | late=2，resp max=587 us；DH1 此后停在 8009 |
| 300963 ms 的末条播放统计 | 10280 pkts、lost=3820、累计 98 kbps |
| 末条 audio / LLSTAT | underruns=1、qdrop=0、pcmdrop=0、decerr=0；late=19、micbad=0、resp max=590 us |

`handoff/p5_lmp_115200_rev2_20261112.log` 共 1451 行。
有效播放段的 A2DP/audio/LLSTAT/LLTYPES 各 148 行，按完整格式检查均无坏行。
本段未出现选定的 LMRATE 事件；播放停止后出现的重新建链/FEATURES 交换不混入分析。
本轮 P5 仍失败，但已经确认回退到 115200 恢复了本次所需的日志完整性。
日志记录了 `stream suspended`，之后 `stream released`、断连及多次重新建链尝试；
不能把这些播放后的操作当作最早卡顿的原因。
本轮抓取结束时 ring dropped=0、无串口错误。

#### 找到并修正统计线程的优先级问题

实测构建配置中 `CONFIG_MAIN_THREAD_PRIORITY=0`，而 br_ctrl 为优先级 2、
HCI TX 为 7、BT RX 为 8、SBC 解码线程为 9；Zephyr 中数值较小的优先级更高。
main 在初始化之后仍以优先级 0 使用轮询 UART 打印全部周期统计，
会抢占上述处理线程，而 RADIO ISR 继续向只有 **24 项**的 `ev_q` 放事件。
队列满时，接收端发 NAK，并把这类错误与 CRC 等错误一起计入 `paybad`。

本轮第一批带 CHMISS 的统计共约 567 个 UART 字节（计入 CRLF）：
115200 / 8N1 的线上传输时间下限约 **49.22 ms**。
以正常 DH1 阶段约 650 包/s 估算，24 项队列仅覆盖约 **36.92 ms**。
这是明确的调度风险；UART 等待路径可能有让出 CPU 的情况，因此不是对已发生 qfull
次数的直接测量。**此前没有分类计数，不能声称已经实证它是所有卡顿的唯一根因。**

修正候选：

- `main.c` 在初始化后将统计线程降到解码线程以下，即 **优先级 10**；
  解码线程仍为 9。两板共用，初始化阶段原有优先级不变。
- A2DP 计数及 ring fill 使用短临界区快照；LLSTAT/LLTYPES 也先取一致快照。
  CHMISS 的各信道计数先短暂取值并清零，再在临界区外计算和输出。
  **UART 输出、格式化和除法不放在关中断区间内**，未开启 PRINTK_SYNC。
- 调试版增加低频 `LLQUAL`：
  `pdu`（DM1/DH1 载荷处理次数）、`lenbad`、`crcbad`、`llidbad`、
  `qfull`（LL 事件队列满导致 NAK）、`dup`（CRC 有效的重复包候选）。
  ISR 路径只新增 `CONFIG_ASSERT` 门控的整数计数，无打印或新驱动/内核调用。
- 保留选择性 LMP 日志和 115200；未调整 PLL、servo 增益、蓝牙协议或任何射频时序常数。

修改前，main.c、br_ll.c 和本文均备份为 `.p5sched_bak_20261112`，
原固件保存为 `handoff/p5_lmp_115200_before_sched_20261112.hex`
（SHA256 `B6D2E7BBD0D40C4FB57232FCB1AAC783E52E621CD32222763B6B8925B790F896`）。

两板构建均已验证成功。MCP 的构建操作句柄中途失效，未将此当作成功；
确认没有遗留构建进程后，分别用工具链环境中的增量 west build 再确认，
两者均返回 0、`ninja: no work to do`。
反汇编确认两板 main 均向 `k_thread_priority_set` 传入 10。
HEX 检查确认 LLQUAL 只出现在带断言的 54L15 镜像，正常 52840 镜像不含 LLQUAL。

| 构建 | SHA256 |
|---|---|
| 54L15 调试候选 | `9BD0A6FAE0F885DAAC7DF9E496ACB4B91E73C77D7D155BDC0CE954D2F4EB3CA9` |
| 52840 正常候选（未烧录） | `5ADBD90A5550A9D1D06DA3A87062419DF2BADC69D51A81285C803180C9105CC3` |

重新打开 COM16 后，实时日志连续为 `audio idle`，没有新的 stream started，
与此前记录的 stream suspended 一致，确认当前未播放才烧录候选。
定向 `--dev-id 001057771714 --erase-mode ranges --no-rebuild`，编程及校验成功；
未烧录 52840，也未切换 PC 蓝牙。

新日志为 `handoff/p5_sched_115200_rev2_20261112.log`，本次启动从第 60 行起：

```text
54L id=1c rev=02
SECSELFTEST failures=0
LMRATE: selective ctrl-thread tracing enabled
br_ll: TIMER10 base 32000000 Hz prescaler 5
BR/EDR set connectable and discoverable done
stats: thread priority 10
```

启动及约 1 分钟空闲日志可读，未见 codec 错误、ASSERT 或 FAULT；
D trim 收敛到 2，空闲误差约 -6 至 +30 ppm。
COM16 / 115200 抓取继续运行，启动检查时 dropped=0、无串口错误。
**这只验证候选已部署且优先级生效，尚未验证卡顿已修复。**
下一轮优先看前 30-60 秒的 lost/underruns 和 LLQUAL 的 qfull/crcbad，
再按 P5 原标准验证至少 10 分钟。若 qfull 为 0 但错误仍在，
必须继续区分接收校验、重复包/应答和主机行为，不能固守单一根因假设。

### 统计线程修正候选播放验证（2026-11-12，链路项改善，P5 音频项仍未通过）

用户在 15:17 报告从电影开头播放，目前无明显卡顿。
实际协商 **48000 Hz / 2 ch**，播放锚点为 `A2DPSTART t=1303242 ms`。
本轮未记录到“stream started 后持续 0 kbps”的恢复过程。
开播约 5 秒内有多次音量调整记录；这只是测试条件，不据此认定卡顿原因。
已询问电影为本地还是在线播放、Wi-Fi 频段及是否切换过网络，尚未收到这些信息，
因此不能假设网络条件与上一轮完全相同。

#### 10 分钟窗口与最终完整记录

以首条非零数据（1199 ms）到 604715 ms 为验收窗口，实际覆盖 **603516 ms**。
完整抓取最终延续至 1015389 ms（播放统计约 **16 分 55 秒**），期间没有新 stream start、
暂停、断连、ASSERT 或 FAULT 记录。日志为 `handoff/p5_sched_115200_rev2_20261112.log`，
共 3470 行，本轮播放从第 890 行开始。

| 指标 | 修正前 115200 复测末尾（约 5 分钟） | 本轮 10 分钟窗口末尾 | 本轮完整记录末尾 |
|---|---|---|---|
| A2DP 码率 | 累计 98 kbps | **134 kbps** | **134 kbps** |
| A2DP lost | 3820 | **31** | **31** |
| LLSTAT late / micbad | 19 / 0 | **0 / 0** | **0 / 0** |
| resp max | 590 us | **552 us** | **552 us** |
| DH1 | 停在 8009 | 持续增至 402672 | 持续增至 675786 |
| DM1 | 持续增至 226298 | 349 | 376，未出现持续取代 DH1 |
| LL 事件队列 qfull | 未分类，不能从旧 paybad 推算 | **0** | **0** |
| audio underruns | 1 | **4，未达标** | **4，未达标** |
| pcmdrop / qdrop / decerr | 0 / 0 / 0 | **6 / 0 / 0** | **6 / 0 / 0** |
| CHMISS | DM1 状态下不可直接比较 | 稳定完整窗口均值 **16.22%** | 未将播放末尾另行平均为新基线 |

计数分类与格式验证：本轮 A2DP、audio、LLSTAT、LLTYPES、LLQUAL 各 **495 个完整记录**，
没有以这些前缀开始的坏行。所有 495 组均满足：
`paybad = lenbad + crcbad + llidbad + qfull + micbad`，
`pdu = dm1 + dh1`，且包型计数之和等于 `LLSTAT ok`。
这验证了新增分类计数与快照的一致性，没有把坏行或缺字段当成零错误。

最终原文：

```text
A2DP: 47562 pkts 380496 frames 17122320 bytes lost 31 over 1015389 ms (134 kbps)
audio: fill 2448/9600 underruns 4 blocks 463650 qdrop 0 pcmdrop 6 decerr 0 dec_max 3330 us rate err -703 ppm
LLSTAT ok=678273 bad=1037 miss=142143 late=0 tx=678273 paybad=6739 micbad=0 resp max=552 avg=516
LLTYPES null=1888 poll=223 dm1=376 dh1=675786 other=0
LLQUAL pdu=676162 lenbad=42 crcbad=6697 llidbad=0 qfull=0 dup=3189
```

#### 剩余音频问题不能忽略

| 相对播放时间 | 现象 |
|---|---|
| 7332 ms | 第一次 underrun，fill=144；当时 lost 仍为 0，rate error=-5 ppm |
| 9377 ms | lost 从 0→11，underruns 从 1→2，fill 跳到 9008 |
| 327541 ms | lost 从 11→25，underruns 从 2→3 |
| 444587 ms | lost 从 25→31，underruns 从 3→4 |

10 分钟窗口内 fill 为 **144-9424 / 9600**，按分钟平均也明显起伏；
它没有持续单向下降，但不能称为稳定在 4200-5800 的基线范围。
播放时的 rate error 约在 ±1600 ppm 范围变化，需结合外层 ring-fill bias（限制 ±1500 ppm）
解释，不能直接当作 codec PLL 失锁证据。
本轮没有持续 DM1 回退，qfull 始终为 0；`paybad` 主要是 CRC 类错误而非事件队列满。

结论：统计线程调度修正保留，实测应答、包型和吞吐稳定性有明显改善；
**不能证明旧版所有异常都由队列满引起，也不能宣称整项 P5 通过。**
lost=31 属于原计划允许记录的偶发几十包量级，但 underruns=4、pcmdrop=6
及缓冲起伏仍需解决或由用户明确调整验收要求，不能自行放宽标准。
下一步优先澄清音源/网络条件及突发数据缺口、音频补偿的关系，
不直接扩大缓冲、修改 PLL、实现 AFH 或随意调 servo 增益。
用户仅在早期报告无明显卡顿，尚未收到本轮结束时的完整听感确认。

抓取已停止并释放 COM16，服务结束前 dropped=0、无串口错误。
板上仍是优先级 10 + LMRATE/LLQUAL 的 115200 调试固件，未作新的源码或烧录改动。
未替用户停止 Windows 音乐，也未切换 PC 蓝牙或 Wi-Fi。
本文更新前已备份为 `PORT_nRF54L15_PLAN.md.p5schedresult_bak_20261112` 并核对 SHA256。

### 16 分钟记录结束后的再次明显卡顿（2026-11-12，累计快照确认后期仍有问题）

用户随后确认电影为**在线播放**，并说明本项目是 demo，不追求产品级复杂自适应。
已讨论保留 DM1 的协议兼容、优先改用本地音源；未实施“拒收 DM1”或强制包型策略。
用户又报告：明显卡顿出现在前述日志停止之后，肯定晚于 16 分钟，现在已停止播放。
因此前节的稳定性结论**只适用于已记录窗口，不能外推到更长播放**。

在不复位、不烧录、不清零的前提下，通过 Nordic MCP attach 读取了累计状态。
先核对当前 ELF/HEX 对应上次烧录的 SHA256，再连接 `001057771714`。
调试连接将 CPU 暂停在 idle；读取下表后立即 continue 并退出调试。
数值取自恢复运行之前，因此不是这次恢复运行后新增的故障计数；
但调试暂停可能影响现有链路，之后的计数不能当作未受调试影响的连续测试。
完整快照保存为 `handoff/p5_sched_poststop_20261112.txt`。

| 指标 | 16m55s UART 末值 | 停止播放后的 GDB 快照 |
|---|---|---|
| DM1 | 376 | **132804** |
| DH1 | 675786 | 732128 |
| late | 0 | **12** |
| resp max | 552 us | **593 us** |
| A2DP lost | 31 | **2309** |
| audio underruns | 4 | **6** |
| pcmdrop | 6 | **18** |
| qdrop / decerr / micbad | 0 / 0 / 0 | 0 / 0 / 0 |
| LL 接收事件队列 qfull | 0 | **0** |
| lenbad / crcbad | 42 / 6697 | 59 / 7779 |

GDB 读取的 `sink.playing=false`，采样率仍为 48000，blocks=624974，
trim_off=0。包型之和、payloads 计数及错误分类之和相互一致。
GDB 有主机字符编码警告，但成功返回上述数值；未将该警告误记为固件故障。

可确认：日志结束之后出现了大量 DM1、更多丢包及应答过晚。
累计快照不能给出准确转折时刻，也不能确定某一时刻是否完全停止接收 DH1。
`qfull` 仍为 0，因此**不能把这次后期故障直接归因于已统计的 LL 接收事件队列溢出**。
统计线程的优先级修正保留，但它没有彻底解决长期问题；P5 仍未通过。

下一轮按已讨论的本地音源方案隔离在线播放因素，保持其他无线条件不变，
记录是否发生手动蓝牙恢复及实际采样率。抓取必须覆盖整个测试过程，
不能仅因达到 10/16 分钟就结束；建议覆盖至少 30 分钟或直到用户确认测试结束。
开始下一轮前再启动抓取并按需复位，以免把调试暂停后的状态混入新基线。
当前未修改源码或再次烧录，UART 抓取仍已停止，调试会话也已退出。
本文更新前已备份为 `PORT_nRF54L15_PLAN.md.p5poststop_bak_20261112` 并核对 SHA256。

### 用户补充的 DH1→DM1 连续片段（2026-11-12 17:27，离线分析）

用户粘贴了包含转折前后的一段日志，并表示“应该只是复位 DK 后重新配对”，
主观估计约 30 分钟后卡顿。此次仅分析粘贴内容，未访问设备或改固件。
片段没有启动标识、固件哈希、stream configured 或 A2DPSTART，
因此不能据此独立确认镜像身份、复位历史或墙钟时间。
以下时间均为日志 `over ... ms` 的**当前 stream 相对计时**，不与上午其他轮次合并。
日志格式与现有 LLQUAL 诊断一致；每包 8 个 SBC frame、每 frame 45 bytes，
退档前数据率与此前 48 kHz 配置相符，但采样率仍应由原始配置日志确认。

#### 转折时刻与先后关系

| 相对播放时间 | DM1 / DH1 | lost / underruns / late | 解释 |
|---|---|---|---|
| 17:12.642（1032642 ms） | 212 / 685983 | 43 / 5 / 0 | 片段内此前一段无新增 lost/underrun；这些累计值不是 0 |
| 17:14.690（1034690 ms） | 212 / 687339 | 44 / 6 / 0 | 在退档前已新增一次 lost 和 underrun |
| 17:43.433（1063433 ms） | 214 / 706272 | 57 / 6 / 0 | 上一统计区间仍由 DH1 承载 |
| 17:45.481（1065481 ms） | 1301 / 706659 | 78 / 6 / 0 | 混合转折窗口：DM1 +1087、DH1 +387 |
| 17:47.559（1067559 ms） | 2920 / 706659 | 106 / 6 / 0 | 此区间 DM1 +1619、DH1 +0 |
| 17:49.609（1069609 ms） | 4510 / 706659 | 133 / 7 / 0 | 退档后再新增 underrun |
| 18:03.974（1083974 ms） | 15696 / 706659 | 327 / 7 / 2 | 片段内 late 首次非零，晚于转折约 18.5 秒 |
| 28:07.920（1687920 ms） | 484698 / 706659 | 8466 / 7 / 37 | DH1 仍停在同一值，DM1 阶段持续 |

因此，可以将所见的持续包型转变界定在
**17:43.433-17:45.481 之间的约 2 秒窗口**，不能精确到其中某一毫秒。
不能直接把用户说的“约 30 分钟”写成当前 stream 的退档时刻；
墙钟时间可能还包含配对、等待或其他播放阶段，需原始记录核对。
`late` 在转折时为 0、resp max 仍为 555 us，
所以**本轮不能用“软件调度 late 先升高”解释最初退档**；
这不等于已经证明 PC 正确收到每次 ACK。

#### 用差分而不是累计 kbps 验证吞吐

已用 12 个选定检查点核对 `pdu=DM1+DH1`、`paybad=lenbad+crcbad`
以及 `bytes=pkts*360`，并计算以下区间数据：

| 窗口 | 时长 | 实际收到的 SBC kbps | 新增 DM1 / DH1 | 新增 RTP lost |
|---|---|---|---|---|
| 稳定 DH1：952558→1032642 ms | 80.084 s | **135.0022** | 5 / 53288 | 0 |
| 转折前：1032642→1063433 ms | 30.791 s | **133.4728** | 2 / 20289 | 14 |
| 混合窗口：1063433→1065481 ms | 2.048 s | **104.0625** | 1087 / 387 | 21 |
| 首个完整 DM1 区间：1065481→1067559 ms | 2.078 s | **97.0164** | 1619 / 0 | 28 |
| 持续 DM1：1067559→1687920 ms | 620.361 s | **96.1824** | 481778 / 0 | **8360** |

最后一个窗口：

```text
SBC bytes: 17974440 -> 25432920
RTP packets: 49929 -> 70647
RTP lost: 106 -> 8466
elapsed: 1067559 -> 1687920 ms
```

实际吞吐为 `(25432920-17974440)*8/(1687920-1067559)`，
即 96.1824 kbps。收到 20718 包、序号缺口新增 8360 包，
按本段每包 360 bytes 计算，补计缺失包后的源数据需求约 **134.9934 kbps**；
缺失包占接收包与缺口总数约 **28.75%**。
此处的序号缺口计算假设本片段未发生未记录的序号重置/重排，不能代替 PC 侧原始发送轨迹。

DM1 的有效接收事件速率约 **776.6 包/s**，接近单槽双向交替的 800 次/s 上限。
因此，“DM1 阶段承载不足，持续产生音频数据缺口”得到直接而强的量化支持，
不再只是由 108.8 kbps 理论上限作推测。
转折后仍打印的累计 134 kbps 包含之前 DH1 的高吞吐历史，
不代表 DM1 实际还能提供 134 kbps。
CHMISS 从约 16% 降至低个位数，与可用时隙接近用满相符，
**不是音频链路恢复的证据**。

#### 对触发原因能排查到哪一步

- 粘贴范围中 qfull/qdrop/pcmdrop/decerr/micbad 均为 0。
  没有证据支持本轮由已统计的本地队列溢出、SBC 解码错误或 MIC 失败先触发退档。
- 以各窗口的新增 CRC 错误除以新增 DM1/DH1 载荷处理次数：
  稳定 DH1 窗口约 **0.8162%**，紧邻转折前 30.791 秒约 **0.7787%**，
  持续 DM1 窗口约 **0.4050%**。没有看到这一统计粒度下的退档前 CRC 暴增；
  DM1 后 CRC 比例降低与 FEC 的作用相符，但不能由此推断 PC 的内部决策依据。
- 上述三个窗口的 CRC 有效重复包候选比例分别约
  0.5592%、0.7245%、0.6650%；不足以独立确定 ACK 丢失的来源。
- 本段未见 LMRATE，但尚无原始文件及完整采集方式信息，不能认定没有漏掉相关事件，
  更不能把 AFH 或某种 Windows 控制器策略定为已证实根因。
- 按现有源码，RTP 时间戳缺口会补静音，因此持续大量 lost 时，
  underruns 仍可能停在 7、I2S blocks 继续增长；这不代表声音已恢复正常。

结论：**退档后的带宽不足已被这段日志量化；触发退档的根因仍未定。**
下一步应保留原始日志，核对本轮固件/音源/网络条件，
再针对退档前的按包型/信道接收质量和应答时序补证据，
而不是因为累计 kbps 仍高于 108.8 就否定带宽不足，或直接修改 PLL/servo/AFH。
本文更新前已备份为 `PORT_nRF54L15_PLAN.md.user_transition_bak_20261112` 并核对 SHA256。

### 本地电影复测及 LL 事件快照候选（2026-11-13）

#### 本地音源复现

用户使用另一部合法下载的本地电影复测；没有要求或尝试获取之前在线播放的影片。
本轮仍是 48 kHz / 双声道、bitpool 协商范围 2-16，PC/Wi-Fi 状态未改变。
完整 UART 记录保存为 `handoff/p5_local_movie_20261113.log`，
SHA256 `467EFD6DB9EFFFDDCB4AFEB53B4C8A75DDA43E2B40FF6CDFD6DAB365425A28DE`。

- 第二次 `stream started` 后约 10 秒，DH1 持续增长、DM1 未增加，码率约 133-134 kbps。
- 约 12 秒首次观测到 RTP `lost` 增加；约 14-16 秒 DM1 开始增长，之后 DH1 停在 11105。
  这是约 2 秒统计粒度下的顺序，不能据此精确断言丢包和包型变化的先后毫秒。
- 用户因持续卡顿停止播放；采集又延续到 A2DP 统计 451569 ms。
  末尾约为 15460 个收到包、`lost=5796`、累计收到吞吐 98 kbps、
  DM1=343768、DH1=11105、`late=13`、resp max=590 us、
  qfull=0、decerr=0。停播后日志没有新的 `stream suspended`，
  且统计仍增加，故不能将文件末尾当成已确认的 A2DP idle。

结论：不同的本地影片同样复现问题，因此在线播放不是复现的必要条件；
但 SBC 负载仍约 134 kbps，且本轮没有改变 Wi-Fi 条件，不能排除射频干扰。
数据支持持续 DM1 承载不足，但初始 RTP 缺口在 DM1 增长前已出现，
故不能把 DM1 定为首个卡顿的触发原因。用户无需为达到 30 分钟而继续忍受卡顿。

#### 一次性低开销 LL 事件快照候选

为在下一轮定位首个 RTP 缺口附近的 LL 状态，已在共享源码中加入
`CONFIG_ASSERT` 专用内存滚动记录器；在主机接收线程发现首个合理的 RTP
序号缺口，或 A2DP 主机接收队列满时触发。每条 LL 连接事件记录信道、定时器时间、
主时钟、包型、FLOW/ARQN/SEQN、payload CRC/长度/重复/LLID/MIC/队列结果、
待确认的从机 payload 类型/SEQ，以及本次从机响应字段和响应延迟/是否按时 arm。
记录器覆盖触发前 32 条、触发所在条及之后 64 条事件；1 秒无后续 LL 事件时冻结部分快照。
由低优先级统计线程一次性打印，不在 RADIO/TIMER ISR 打印、锁、分配内存或调用内核 API。
快照使用 128 项固定环形缓冲，调试镜像约增加 3.6 KB RAM；常规版不包含记录器状态或日志字符串。

修改前备份：

| 文件 | 备份 | 原文件 SHA256 |
|---|---|---|
| `src/br_ll.c` | `src/br_ll.c.p5trace_bak_20261113` | `7555135694ABFB54EC61948757EB476740648ED372FA6F0B4D586F37DD4F343C` |
| `src/br_ll.h` | `src/br_ll.h.p5trace_bak_20261113` | `99ADB5DC07EF408F8A3923CA331B414E190967D9B42CBAFC23E1E5A6BF67002C` |
| `src/main.c` | `src/main.c.p5trace_bak_20261113` | `9F1A182DE65CBCB234733A910AA7F54BD6321D15A04CE378DC69E31343AD6BD6` |
| 本文 | `PORT_nRF54L15_PLAN.md.p5trace_bak_20261113` | `E2FF4DBE2FA6CDC04EDF84367775F4E7F9C9CF01AB0388E5C1213A82A37CBD18` |

54L15 调试版和 52840 常规版增量构建均成功。54L15 构建确认
`CONFIG_ASSERT=y`、`CONFIG_SPIN_VALIDATE=y`、`LLTRACE` 与选择性 `LMRATE` 字符串存在；
RAM 为 136272 B，FLASH 为 280116 B。52840 常规版无 `CONFIG_ASSERT`、
无 LLTRACE 字符串，RAM 仍为 133832 B，FLASH 为 211076 B。
54L15 HEX SHA256 `C497A0AB859E230ED64AA4A93DE1EC9CC9B2674465E1343FF767B757F262E2D7`；
52840 HEX SHA256 `AA93E946F12F426D076AC60A4205E5C1ABB6B79A6AF039812D6327AAEA6A6B83`。
构建仅报告 `br_ll.c` 原有嵌套注释告警。

**未烧录、未复位、未操作 PC 蓝牙。** 板上仍是上一轮已烧录的 115200 baud
调度修正 / `LMRATE` / `LLQUAL` 调试固件；新 LLTRACE 镜像只完成构建。
下一步须先由用户确认是否在确认停播后，将新镜像定向烧录到 Rev2
54L15DK（`001057771714`，`--erase-mode ranges`），并做短时抓取验证。
抓取确认 LLTRACE 完整且无 ASSERT/FAULT 后，再由用户决定是否继续更长测试。

### LLTRACE 调试固件部署与约 8 分钟播放复测（2026-11-13）

已按此前授权将 54L15 LLTRACE 调试镜像定向烧录到 Rev2 DK
（`001057771714`），使用 `--erase-mode ranges`；烧录及校验成功，之后复位。
启动日志确认 `54L id=1c rev=02`、`SECSELFTEST failures=0`、
`TIMER10 base 32000000 Hz prescaler 5`、`stats: thread priority 10`，
并完成 connectable/discoverable。未观察到 ASSERT 或 FAULT。

用户播放约 8 分钟后遇到卡顿并手动断开蓝牙。记录的 A2DP 活跃时长为
444110 ms（约 7 分 24 秒），末值为 17373 个已接收包、3437 个序号缺口、
累计约 112 kbps。首个已记录的丢包统计在 38964 ms：1815 包、lost=6。
断连前的末条统计为：

| 指标 | 末值 |
|---|---:|
| A2DP | 17373 包，lost=3437，444110 ms，112 kbps |
| audio | underruns=2，qdrop=0，pcmdrop=3，decerr=0 |
| LLSTAT | ok=326957，bad=533，miss=30055，late=12，paybad=1940，micbad=0，resp max=593 us |
| LLTYPES | DM1=205431，DH1=121361 |
| LLQUAL | pdu=326792，lenbad=23，crcbad=1917，llidbad=0，qfull=0，dup=2094 |

一次性记录器在首个 RTP gap 触发：`app_ms=149854`、`records=97`、
`trigger=33119`。窗口含 45 个有效 RX 事件和 52 个 MISS 事件；
没有 BADHDR、BADAM、BCAST 或 SKIP 事件。有效 RX 是 DH1，载荷长度为 26/27 字节；
触发附近从机响应延迟约 504–516 us，`tx_status=1`。这说明快照窗口内同时存在
成功收包与未收包时隙，但不足以证明射频干扰、时序或响应延迟中的哪一项是根因。
记录器是一次性的，因此没有在约 8 分钟卡顿时再次采集事件窗口；后续累计统计显示
丢包持续增加，但不能替代卡顿发生瞬间的 LL 快照。

完整启动至断连后的 UART 抓取保存在
`handoff/p5_lltrace_20261113.log`（SHA256
`71D3C6CD50B3B748C0CDB0EABF1DACC5C6339BED523F6249627E325D8BD52650`）。
P5 仍未通过。下一步先离线分析该日志及首个缺口快照，不应仅凭该窗口归因；
暂不要求用户立即重复长时间播放。

#### 播放日志离线分析（同日）

完整统计显示，初次 RTP 缺口不是持续恶化的起点：A2DP 活跃 38.964 s 时
`lost=6`，之后直到 181.294 s 仍仅 `lost=8`，吞吐保持 134 kbps。
更明显的转折发生在 A2DP 活跃约 183.34–185.42 s（约 3 分 03–05 秒）：

| A2DP 活跃时间 | RTP 包 / lost / kbps | DM1 / DH1 累计 | LL late / miss | audio underruns |
|---|---|---|---|---:|
| 181.294 s | 8487 / 8 / 134 | 82 / 120480 | 0 / 26365 | 1 |
| 183.340 s | 8573 / 14 / 134 | 652 / 121361 | 0 / 26550 | 2 |
| 185.417 s | 8642 / 42 / 134 | 2270 / 121361 | 0 / 26592 | 2 |
| 199.777 s | 9123 / 234 / 131 | 13505 / 121361 | 1 / 26825 | 2 |
| 444.110 s（断连前） | 17373 / 3437 / 112 | 205431 / 121361 | 12 / 30055 | 2 |

自约 185.4 s 起 DH1 计数保持不变，后续接收几乎全为 DM1；与此同时 RTP
缺失开始快速累积，平均接收吞吐从 134 kbps 逐渐降到 112 kbps。DM1 的最大
payload 小于 DH1，因此这是与带宽不足、持续丢包及最终卡顿相吻合的**链路退化机制**。
但日志没有记录 PC 主机为何改用 DM1，不能据此断言是射频干扰、链路自适应、
接收端时序或其他因素导致了包型变化。DH1 停止增长时 `late` 仍为 0，
`qfull=0`、`decerr=0`；`late` 首次变为 1 是在之后约 189.5 s。现有证据不支持把
事件队列满、SBC 解码错误或超时响应认定为这一转折的直接原因。

首个 RTP gap 的一次性 LL 窗口覆盖约 119.7 ms：45 个有效 DH1 payload RX、
52 个无 ADDRESS 的 MISS；RX payload 均通过校验、无长度/LLID/MIC/队列错误，
本机响应均按时 arm（504–516 us，`tx_status=1`），没有 BADHDR/BADAM/SKIP。
事件分布在多个跳频信道，短窗口内没有单一信道聚集迹象。这证明当时存在
“没有收到 ADDRESS”的时隙，但无法区别主机该时隙未发送与接收端未能检测到包；
这些 MISS 也不是 52 个已证实的 A2DP/RTP 丢包。

该环形快照已在首个 RTP gap 后冻结，所以没有覆盖约 183–185 s 的 DH1→DM1
转折。转折前后也没有记录到相关的 LMP 包型/速率控制消息；`LMRATE` 仅捕获到
FEATURES_REQ/RES。当前 P5 仍失败，尚未确定根因。

### 面向 DH1→DM1 转折的二次快照（2026-11-13）

已在 `CONFIG_ASSERT` 调试路径中加入第二种 LL 触发：连续收到 64 个 DM1 包头
（中间若有 DH1 即清零）时触发第二个 32 条前置 / 触发条 / 64 条后置窗口。
在 RADIO ISR 中只更新一个饱和计数并尝试标记；不打印、不分配内存，也不调用
内核时间 API。该阈值用于过滤零星 DM1，不意味着链路控制器一定发生了显式速率协商。
连续包计数在 ACL 断开时清零，防止跨连接累计。
ISR 触发使用 LL TIMER 时间，`app_ms=0` 表示该快照由 LL 事件而非主机线程触发。

每类原因（RTP gap、host qdrop、DM1 streak）至多记录一次；一份快照输出完成后
重新启用环形记录，以便稍后不同原因仍可采集。正在采集或输出时的新 DM1 标记会
等待后续 DM1 事件重试，避免覆盖当前快照元数据。控制线程的 `LMRATE` 过滤范围
扩展到 LMP switch、slot/timing、slot offset，以及扩展 power-control 请求/响应和
对应接受/拒绝消息；仍不打印全部 LMP 流量或任何 ACL 音频载荷。

修改前备份为 `src/br_ll.c.p5dm1trace_bak_20261113`、
`src/br_ll.h.p5dm1trace_bak_20261113`、`src/br_ctrl.c.p5dm1trace_bak_20261113`
及 `PORT_nRF54L15_PLAN.md.p5dm1trace_bak_20261113`。
54L15 调试版增量构建通过（FLASH 280556 B、RAM 136280 B），确认
`CONFIG_ASSERT=y` 且 ELF 含 `LLTRACE`、`DM1_STREAK`、`LMRATE` 诊断字符串；
52840 常规版增量构建通过（FLASH 211076 B、RAM 133832 B），确认没有
`LLTRACE` 或 `LMRATE` 输出字符串，RAM/FLASH 与之前常规版相同。
54L15 HEX SHA256 为
`F1AEC8C55FD70A1DE17CC7A0406A5EA0F781F4A769A3B9C75E3F96FBB3B59BD1`；
52840 HEX SHA256 为
`AA93E946F12F426D076AC60A4205E5C1ABB6B79A6AF039812D6327AAEA6A6B83`。
构建仅报告既有的嵌套注释与 Zephyr 弃用 API 告警。新镜像尚未烧录或复位，
板上仍为此前已烧录的 LLTRACE 镜像；下一轮应先定向烧录新 54L15 调试镜像，
确认启动无 ASSERT/FAULT 后，再做约 4 分钟以内的复测，卡顿即断开蓝牙。

#### 二次快照镜像烧录与启动检查（2026-11-13）

用户授权后，已对 Rev2 54L15DK（`001057771714`）执行
`west flash --no-rebuild ... --dev-id 001057771714 --erase-mode ranges`。
nrfutil 擦除固件覆盖的 ranges、编程、校验并自动复位，报告烧录成功；
未使用 recover 或全片擦除。烧录 HEX SHA256 与上节记录一致。

复位后 COM16 / 115200 启动日志确认 `54L id=1c rev=02`、
`SECSELFTEST failures=0`、`LMRATE: selective ctrl-thread tracing enabled`、
`TIMER10 base 32000000 Hz prescaler 5`、connectable/discoverable 完成以及统计线程
priority 10。观察到持续 `audio idle`，没有 ASSERT/FAULT。启动日志保存为
`handoff/p5_dm1trace_boot_20261113.log`（SHA256
`D2B8A7EC93B03F47EA5D5E32E2C93B67E53859A145FA9DEA0C818CA254A18246`）。
COM16 抓取已结束并释放；当前固件为已烧录的二次快照调试版，板子已启动且未播放。
当时安排下一步做一次约 4 分钟的短播放复测，卡顿即停止并断开蓝牙，以捕获
连续 DM1 触发窗口和相关 `LMRATE` 记录；复测结果见下节。

#### 二次快照镜像短时复测（2026-11-13）

用户报告停止播放前，连续 UART 分段日志中的 A2DP 活跃时长达到 271245 ms
（约 4 分 31 秒），越过上次日志中 DH1 停止增长、DM1 持续增长的约 183–185 秒
区间。最新播放统计为 6228 个包、93420 帧、`lost=0`、123 kbps；接收计数仍以
DH1 为主，DM1 约 126，`late=0`、`qfull=0`，未观察到卡顿。三个分段日志为
`handoff/p5_dm1trace_run2_20261113.log`、
`handoff/p5_dm1trace_run2b_20261113.log` 和
`handoff/p5_dm1trace_run2c_20261113.log`。

用户停止播放后，UART 抓取持续输出 `audio idle`，速率误差约在 ±27 ppm 内；
停止后的抓取没有新 A2DP 汇总，因此最后播放统计仍以上述 271245 ms 记录为准。
后续抓取记录到一次 `LM: baseband up`、LMP op 39/40 及 `LM: baseband down (0)`，
但不能仅凭该短事件断定它与用户主动断开操作的对应关系。日志中没有
`LLTRACE cause=DM1_STREAK`、ASSERT 或 FAULT。停止及后续串口日志分别为
`handoff/p5_dm1trace_stop_20261113.log` 和
`handoff/p5_dm1trace_disconnect_20261113.log`。

本次只证明播放稳定越过上次观察到的转折时点，不满足 P5 的连续 10 分钟验收；
长时间播放及 P6 回归仍待完成。

#### iPhone 44.1 kHz 播放观察与停止后抓取（2026-11-13）

用户报告 iPhone 播放时约 431954–450406 ms 的统计：A2DP `lost` 从 1925 增至
1957，吞吐约 104–105 kbps；音频 `fill` 曾低至 1200/9600，`underruns` 从 369
增至 378，`qdrop` 为 1、`pcmdrop=0`、`decerr=0`。LL 侧 `late=0`、`qfull=0`，
DH1 仍远多于 DM1；因此当前迹象是无线接收/供数不足导致音频缓冲不足，但不足以
确定根因，也未显示上次的持续 DM1 主导模式。

用户随后停止播放并断开蓝牙。COM16 的 20 秒停止后抓取只有 `audio idle` 行，
没有新的 A2DP 汇总或明确断连事件；`rate error` 维持约 -1477 至 -1517 ppm。
该停止后读数是在播放停止后采得，不能单独代表播放期间实际时钟偏差，也没有
出现 ASSERT/FAULT。日志保存为 `handoff/p5_iphone_stop_20261113.log`。
这次 iPhone 播放未达 10 分钟，P5 长时播放验收仍未通过。

### iPhone 飞行模式离线电影对照实验（2026-11-16，P5 仍未通过）

为排除在线视频期间 Wi-Fi/蜂窝抢占射频的影响，使用板上既有 `DM1_STREAK` 调试镜像
（未改代码或重刷），经 `uart_server.py`（COM16 / 115200 / HTTP 8100）后台持续采集并
先复位 `001057771714` 确认启动无异常后，由用户在 iPhone 开启飞行模式（仅开蓝牙）
播放已下载的离线电影；用户随后补充确认该 iPhone 当时同时连接着 Apple Watch，
与微网轮询发现一致。完整日志保存为 `handoff/p5_iphone_airplane_20261116.log`
（SHA256 `815133076E615C67397F0DD2C78808992EBAA3C2BBE8AF7E348369BAAF62CB7E`）。

- **结果证实并非单纯 Wi-Fi 共存问题**：即使在飞行模式且无 Wi-Fi 传输条件下，开播前
  约 40 秒仍严重卡顿（`CHMISS%` 约 40%–62%，`lost` 迅速升至 646、累计吞吐 47–54 kbps）；
  约 50 秒后逐步好转（`CHMISS%` 回落到约 20%–26%，`lost` 增速放缓至约 3 包/2 s）。
- 末条有效播放统计（338950 ms，约 5 分 39 秒）：`8624 pkts`、`lost=1097`、109 kbps、
  `underruns=198`、`qdrop=1`、`pcmdrop=3`、`decerr=0`、`rate err=-1504 ppm`；
  LL 侧 `ok=198038`、`bad=20`、`miss=71026`、`late=0`、`micbad=0`、`qfull=0`、
  `crcbad=352`（约 0.18%）、`dup=308`、`dm1=8906`、`dh1=188296`（DM1 主要为 557 B
  L2CAP 包的 17 B 尾片，未出现持续 DM1 接管）。
- **快照窗口关键新发现**：
  - `HOST_QDROP`（`app_ms=94566`）与 `RTP_GAP`（`app_ms=96330`）快照中均出现多条
    `ev=4 (BADAM)`（`rx_type=1` POLL），证明主机同时向同一微网内其他 `AM_ADDR` 发包并
    伴随连续 10–15 ms 空槽；仅靠 1-slot DH1（约 163 kbps 净上限）余量不足以吸收此类
    微网调度空隙。
  - 用户停播触发 `stream suspended` 时首次记录到 `LLTRACE cause=DM1_STREAK`（55 条
    `DM1 len=17`）；窗口尾部还暴露 `br_ll.c` 在 `ll.c.miss > 16` 时 `arm_sched(+550 us)`
    叠加 `early(580 us)` 导致每两个时隙出现一次 `SKIP`（`ev=6`）。
- 随后日志确认 `a2dp disconnected`、`stream released`、`ACL disconnected (reason 0x13)`
  及 `LM: baseband down (0)`，无 ASSERT/FAULT；由于停播前 `bias_ppm` 已达 `-1500`，
  `audio idle` 维持在约 `-1500 ppm`（与代码记忆行为一致）。

### 伺服复位、SKIP 修复与 bitpool=12 容量对照候选（2026-11-16）

已备份 `src/main.c.p5cap_bak_20261116` 与 `src/br_ll.c.p5cap_bak_20261116`，实施三项
最小修改：

1. `src/main.c`：在 `want_reset` 时将 `bias_ppm` 清零；在 `!sink.playing` 时每 200 ms 按
   15 ppm 向 0 衰减，防止上一轮偏置残留在空闲期和下一轮开播。
2. `src/main.c`：`decode_pkt()` 插入时间戳缺口静音时保留当前包所需环形缓冲空间
   （`nframes * 128`），避免静音填充挤满缓冲导致后续真实音频 `pcmdrop`。
3. `src/main.c` & `src/br_ll.c`：将 `sbc_sink_ep` 最大 `bitpool` 临时由 `16` 调低为
   `12` 做容量余量对照验证（44.1 kHz 约 102 kbps / 18 slots/pkt；48 kHz 约 110 kbps /
   12 slots/pkt）；同时将 `conn_arm_rx()` 中 `ll.c.miss > 16` 的窗宽加成从 `400 us`
   收紧至 `200 us`（`early <= 380 us`、`arm_sched <= +450 us`），消除长静默期交替 `SKIP`。

两板增量构建均通过且无新增告警：
- 54L15 调试版（`CONFIG_ASSERT=y`、`CONFIG_SPIN_VALIDATE=y`）：FLASH `280652 B`、
  RAM `136280 B`，HEX SHA256 `F8E80EED8E58A00AAFD7DF056EC9148560A17CE404A6FFE5E6E72A75A700FE6D`。
- 52840 常规版：FLASH `211156 B`、RAM `133832 B`，HEX SHA256 `825245204C8C6AA0A8F824167A3AFCF005447450800DEB25FD252D1DA866C785`。

已在启动 COM16 / 115200 后台持久抓取（`handoff/p5_bp12_20261116.log`）后，对
`001057771714` 执行 `--erase-mode ranges --no-rebuild` 定向烧录并校验成功。自动复位后
启动日志确认 `54L id=1c rev=02`、`SECSELFTEST failures=0`、`codec rate error 0 ppm (D trim 2)`、
`TIMER10 base 32000000 Hz prescaler 5`、`stats: thread priority 10`、`BR/EDR set connectable and discoverable done`，
以及 `audio idle` 稳定在 `7 ppm`，无 ASSERT/FAULT。

#### `bitpool=12` 连续 10 分 48 秒实测结果（2026-11-16）

iPhone（44.1 kHz、仍连着 Apple Watch）重新配对后连续播放至 **648471 ms（10 分 48 秒）**
无断连，完整日志为 `handoff/p5_bp12_20261116.log`（SHA256
`3921D890067F2BFBBEFCADFEC2BCC88A6DD67A9D9BDBE24652A9541944D421CC`）：

- **0 → 180.07 秒（前 3 分钟）**：`lost = 0`、`underruns = 0`、`pcmdrop = 0`。
- **180.07 → 197.25 秒**：受同微网 `BADAM` DH1 突发（`RTP_GAP` 快照捕获 4 条发给另一
  `AM_ADDR` 的 DH1）影响，出现唯一一段轻微丢包 `lost = 0 → 14`、`underruns = 0 → 7`。
- **197.25 → 644.35 秒（约 7 分半）**：**`lost` 纹丝不动停在 `14`（无线零丢包）**；
  最终停播前末值为 `18590 pkts`、`lost=21`（仅 0.11%）、`101 kbps`、`late=0`、`qfull=0`、
  `crcbad=46`（0.014%）、`dup=203`（0.06%）、未切 DM1（`dm1=18681`、`dh1=316566`）。
- 停播后 `rate error` 按预期从 `+1493 ppm` 平滑回落至 `0`（`-17 .. +19 ppm`）；`DM1_STREAK`
  末尾连续 `MISS` 期间 `SKIP` 次数为 **0**，两项修复均得到实测验证。
- **新发现的伺服死区自激**：197 秒缓冲回补时 `fill` 冲上 `9072`（`pcmdrop=107`）把
  `bias_ppm` 推到 `+1500 ppm`；随后 `fill` 回到 `[3/8, 5/8]` 死区时原代码不再调整
  `bias_ppm`，导致 codec 持续以 `+1500 ppm` 偏快每 ~60 秒抽干缓冲一次（`underruns`
  在无线零丢包期间仍从 `7` 增至 `17`）。

### 阻尼比例伺服修复与重新部署（2026-11-16）

已备份 `src/main.c.p5servo_bak_20261116`，修改 [src/main.c](C:/ncs/classic/zephyr/samples/bluetooth/classic/a2dp_sink_nrf52840/src/main.c) 中
`decode_thread()` 的伺服偏置计算：围绕 `cap/2` 设置 `±cap/16`（±600 帧）零偏置死区，
死区外给出按比例计算的 `target_bias`（上限 `±1500 ppm`），`bias_ppm` 每 200 ms 以不超过
`30 ppm` 平滑追随 `target_bias`（停播或回到死区即平滑归零），消除自激振荡。

两板增量构建通过（无新增告警）：
- 54L15 调试版：FLASH `280668 B`、RAM `136280 B`，HEX SHA256
  `CE33D0F6757A7326AD838B3FA0D257CF7BEA458206295DC6C32C5CE0A69715FB`。
- 52840 常规版：FLASH `211172 B`、RAM `133832 B`，HEX SHA256
  `8104E2685B05A16FACB54FCB55C0DAE568021CF6AEB858C9E649B5D6296E2B1E`。

已在开启 `COM16 / 115200` 后台记录（`handoff/p5_bp12_servo_20261116.log`）后将新调试镜像
定向烧录至 `001057771714`（`--erase-mode ranges --no-rebuild`）。启动日志确认
`54L id=1c rev=02`、`SECSELFTEST failures=0`、`codec rate error 0 ppm (D trim 1)`、
`TIMER10 base 32000000 Hz prescaler 5`、`stats: thread priority 10`、
`BR/EDR set connectable and discoverable done`，`audio idle` 约 `-10 ppm`，无 ASSERT/FAULT。

#### PC 48 kHz（同时连接 iPhone）10 分 46 秒零丢包实测（2026-11-16，P5 PC 达标）

在 PC 蓝牙同时连接着 iPhone 的情况下，使用 Windows PC 播放离线电影（实际协商
`sbc 11 15 bitpool 2-12`、`48000 Hz / 2 ch`、`110 kbps`），完整日志保存为
`handoff/p5_bp12_servo_20261116.log`（SHA256
`19118385954C47E7961E2A87B6A1D11857A86D6A609C52C99E1AD0A29A1DE7D8`）：

- **第一段**（`A2DPSTART t=263428 ms` 至 `stream suspended`）：`25714 pkts`、
  `205712 frames`、`7611344 bytes`、连续 **`548633 ms`**（9 分 08 秒），**`lost=0`**、
  `underruns=0`、`qdrop=0`、`pcmdrop=0`、`decerr=0`、`late=0`、`qfull=0`。
- **第二段**（无缝续播 `A2DPSTART t=813139 ms` 至停播断连）：`4562 pkts`、
  `36496 frames`、`1350352 bytes`、连续 **`97357 ms`**（1 分 37 秒），**`lost=0`**、
  `underruns=0`、`qdrop=0`、`pcmdrop=0`、`decerr=0`、`late=0`、`qfull=0`。
- **合计总播放时长 `645.99 秒`（10 分 46 秒），30276 包 / 8.96 MB SBC 音频**：
  - **`lost = 0`、`underruns = 0`、`qdrop = 0`、`pcmdrop = 0`、`decerr = 0`、`late = 0`、`qfull = 0`、`micbad = 0`**；
  - 播放期间未切 DM1（末值 `dm1=107`、`dh1=367167`，仅连线信令期触发一次无关的 `DM1_STREAK`）；
  - 新阻尼比例伺服将播放期 `rate err` 稳定控制在 `-24 ~ +173 ppm`（绝大多数时间 `-25 ~ +40 ppm`），停播断连后 `audio idle` 维持 `-30 ~ +13 ppm`，无 ASSERT/FAULT。

当前 54L15 在 `bitpool=12` 下已完成 iPhone 44.1 kHz（10 分 48 秒）与 PC 48 kHz（10 分 46 秒全零丢包）长播验证；
用户反馈 `bitpool=12` 可听出压缩音质损失，决定先试测 `bitpool=14` 对比音质与稳定性。

### `bitpool=14` 对比测试部署（2026-11-16）

已备份 `src/main.c.p5bp14_bak_20261116`，将 [src/main.c](C:/ncs/classic/zephyr/samples/bluetooth/classic/a2dp_sink_nrf52840/src/main.c) 中
`sbc_sink_ep` 最大 `bitpool` 由 `12U` 调为 `14U`（48 kHz 约 122 kbps、44.1 kHz 约 112 kbps）。
两板增量编译通过：
- 54L15 调试版：FLASH `280668 B`、RAM `136280 B`，HEX SHA256
  `225746FCA4F056D5945DBB611FE7DD83BA4EFF7597B67B68DC5D139AEF1DF580`。
- 52840 常规版：FLASH `211172 B`、RAM `133832 B`，HEX SHA256
  `08EB56B4CA1F30E752B111D53E18E806C03BFBC37D00E5988E5C710534E1E514`。

已在启动 COM16 / 115200 后台记录（`handoff/p5_bp14_20261116.log`）后将新镜像定向烧录至
`001057771714`（`--erase-mode ranges --no-rebuild`），启动日志确认 `54L id=1c rev=02`、
`SECSELFTEST failures=0`、`codec rate error 0 ppm (D trim 2)`、`TIMER10 prescaler 5`、
`BR/EDR set connectable and discoverable done`、`audio idle` 约 `3 ppm`，无 ASSERT/FAULT。

#### PC 48 kHz `bitpool=14` 12 分 46 秒全零丢包实测（2026-11-16，P5 调试版达标）

用户用 Windows PC 播放离线电影（实际协商 `sbc 11 15 bitpool 2-14`、`48000 Hz / 2 ch`、
`122 kbps`），完整日志保存为 `handoff/p5_bp14_20261116.log`（SHA256
`71E33AFE1D8A6822ACC57EF453DCCF16C4A307773BEEE0979C7C815AD3062192`）：

- **第一段**（`A2DPSTART t=129431 ms` 至 `stream suspended`）：`33082 pkts`、
  `264656 frames`、`10850896 bytes`（10.85 MB）、连续 **`705835 ms`**（11 分 46 秒），
  **`lost=0`、`underruns=0`、`qdrop=0`、`pcmdrop=0`、`decerr=0`、`late=0`、`qfull=0`**。
- **第二段**（`A2DPSTART t=837062 ms` 至 `stream released` / 断连）：`2799 pkts`、
  `22392 frames`、`918072 bytes`、连续 **`59748 ms`**（约 1 分钟），**`lost=0`、`underruns=0`**。
- **合计总播放时长 `765.58 秒`（12 分 46 秒），35881 包 / 11.77 MB SBC 音频**：
  - 全程 **`lost=0`、`underruns=0`、`qdrop=0`、`pcmdrop=0`、`decerr=0`、`late=0`、`qfull=0`、`micbad=0`**，
    `LLTRACE` 一次未触发；未切 DM1（末值 `dm1=117`、`dh1=472034`），`resp max=540 us`、`avg=510 us`。
  - 用户听感反馈：仅听到一次极短顿挫（对应日志第 1924–1925 行 `stream suspended`→`stream started`
    建流切换，无线与音频队列全程零错误），音质尚可，卡顿和音质总体均可接受。
- 断连后 `audio idle` 维持 `-29 ~ +29 ppm`，无 ASSERT/FAULT。

待用户确认是否继续用 iPhone 复测 `bitpool=14`，或直接进入 54L15 正常版构建验收与 P6
（52840 回归、52840 codec 失锁修复及 `BR_A2DP_实现总结.md` 更新）。

### P6：合入 52840 PLL 修复、双板正常版构建与 54L15 正常版烧录（2026-11-24）

用户确认直接编刷 54L15 正常版并进入 P6 收尾。为保证两块板最终使用**完全同一份源码**，
在构建双板正常版前，先将第 11 节规划的 52840 codec PLL 失锁修复合入 `src/audio_out.c`
（修改前已备份为 `src/audio_out.c.p6_bak_20261124` 与 `PORT_nRF54L15_PLAN.md.p6_bak_20261124`）：

- 两块芯片小数模式统一满足 TLV320DAC3100 SLAS671C 规定的 `R = 1`；
- **nRF54L15 分支保持不变**：16 MHz MCK、`J=5`、`D=3760/6448`、`D_TRIM_MAX=1200`；
- **nRF52840 分支**：4 MHz MCK、`R=1`、48 kHz `J=21, D=5040 (0x13B0)`、44.1 kHz
  `J=22, D=5792 (0x16A0)`、`D_TRIM_MAX=4000`（保证 `d_base + off` 严格落在 `[1040, 9792]`
  合法范围内）；
- `audio_out_servo()` 改为按 `(j_nominal * 10000 + d_nominal)` 动态缩放增益（54L15 仍为
  `50000 + d_nominal` 零变化，52840 自动匹配 400 Hz/LSB 比例增益）。

双板**正常版**（均不带 `handoff/debug_assert.conf`）构建验证全部通过，无 `audio_out.c` 告警：
- **nRF54L15 正常版**（`west build -p always -b nrf54l15dk/nrf54l15/cpuapp`）：
  FLASH `215740 B`（13.82%）、RAM `132080 B`（50.38%），HEX SHA256
  `3B566A0AD52EDAF7890CDC226CD03896A14B6F64754EF351A65BFE57A90550CE`。
  `.config` 确认 `CONFIG_ASSERT`、`CONFIG_SPIN_VALIDATE`、`CONFIG_MPSL`、`CONFIG_BT_LL_SOFTDEVICE`
  均未启用；ELF 确认不含 `LLTRACE`/`LLQUAL`/`LMRATE` 调试字符串。
- **nRF52840 正常版**（`build` 增量构建）：
  FLASH `211204 B`（20.14%）、RAM `133832 B`（51.05%），HEX SHA256
  `26340751D53F5C529A8A132D31151D79CD0D500515CE9556F9D8FAD2B5EE47ED`，同样不含调试字符串。

已先启动 COM16 / 115200 后台持续日志（`handoff/p6_54l15_release_20261124.log`），随后向
Rev2 54L15DK（`001057771714`）执行 `--no-rebuild --dev-id 001057771714 --erase-mode ranges`
烧录并校验通过。启动日志确认：
- `54L id=1c rev=02`、`SECSELFTEST failures=0`（CCM 339 B 降至 322 us、17 B 降至 49 us）
- 无任何 `codec write ... failed`，`audio: codec rate error 0 ppm (D trim 2)`
- `BD_ADDR A1:B2:47:3A:2B:54`、`br_ll: TIMER10 base 32000000 Hz prescaler 5`
- `BR/EDR set connectable and discoverable done`、`stats: thread priority 10`
- 不再输出 `LMRATE`/`LLQUAL`/`LLTRACE`，`audio idle` 稳定在 `8 ppm`。

#### nRF54L15 正常版 11 分 25 秒单一连续流全零错误验收通过（2026-11-24，**P5 正式通过**）

Windows 端首次重连遇到既有 Windows 音频栈 0 kbps 现象，用户关闭再重新打开 Windows
蓝牙后立即恢复出流（`config request accepted: sbc 11 15 bitpool 2-14`、`48000 Hz / 2 ch`、
`122 kbps`）。完整日志保存为 `handoff/p6_54l15_release_20261124.log`（终版 SHA256
`0D00FBF2CDC3CE747AA6EFDCBAA1B825D842FEF9E8E392B4244128AEC60320D4`）：

- **单一连续流时长**：**`685,623 ms`（11 分 25.6 秒）**，期间无 `stream suspended`、无断连。
- **业务与音频统计**：`32,133 pkts`、`257,064 frames`、`10,539,624 bytes`（10.54 MB SBC 音频），
  **`lost = 0`、`underruns = 0`、`qdrop = 0`、`pcmdrop = 0`、`decerr = 0`**，`dec_max = 2907 us`，
  全程 `rate err` 稳在 **`[-142, +137] ppm`**。
- **链路层统计**：`ok=422,959`、`bad=668`、`miss=126,299`、**`late = 0`**、**`micbad = 0`**，
  `resp max = 529 us`、`avg = 496 us`（均优于调试版 `540 / 510 us`）；未切 DM1
  （`dm1 = 106`、`dh1 = 422,632`）。
- **用户听感与收尾**：用户确认声音正常、无明显卡顿；主动停播断连后日志干净记录
  `stream released` → `a2dp disconnected` → `ACL disconnected (reason 0x13)`，
  空闲 `rate error` 维持 `0 ~ +24 ppm`，无异常。

下一步进入 **P6 52840 回归**：停止 COM16 串口服务、两板断电并将 TLV320 codec 换回
nRF52840DK（`1050284305` / `COM3`），烧录已编译好的 52840 正常版（含 `R=1, J=21/22`
PLL 修复）完成启动、空闲稳定性及播放回归验证，最后更新 `BR_A2DP_实现总结.md`。

### P6：nRF52840 正常版 16 分 05 秒全零错误回归验收与全任务收尾（2026-11-26，**P6 通过，移植全部完成**）

用户已将 TLV320DAC3100 codec 断电换接回 nRF52840DK（`1050284305` / `VCOM0=COM3`，
`MCK=P1.04, SCK=P1.03, LRCK=P1.02, SDOUT=P1.01, SDA=P0.26, SCL=P0.27, RESET=P0.16`）并上电。
先通过 `uart_server.py` 在本地端口 `8100` 开启 `COM3 / 115200` 持续记录，随后定向烧录已编好的
52840 正常版（`west flash --no-rebuild -d build --dev-id 1050284305 --erase-mode ranges`，
HEX SHA256 `26340751D53F5C529A8A132D31151D79CD0D500515CE9556F9D8FAD2B5EE47ED`）。
完整回归日志保存为 `handoff/p6_52840_release_20261126.log`（停串口后终版 `299,166 B`，SHA256
`EB41CB90886BAC4C6DED0EDBD3BD8B79D88F102D8B0C4528E4750A67DC4F533E`）。

#### 启动自检与新 PLL（`R=1, J=21/22`）实测表现

- **5 次重启启动自检**：全部 `SECSELFTEST failures=0`（CCM 339 B `476 us`、17 B `71 us`）、
  `BD_ADDR A1:B2:47:3A:2B:1C`、`br_ll: TIMER4 base 16000000 Hz prescaler 4`、
  `stats: thread priority 10`、`BR/EDR set connectable and discoverable done`，全程 **0 条**
  `codec write ... failed`、无 `ASSERT`/`FAULT`；用户确认多次重启后开机两声提示音音高正常。
- **频率精度与抖动大幅改善**：5 次开机 6 秒收敛期间 `codec rate error` 全程 `0 ppm`，`D trim`
  稳定落在 `-9 ~ -22` LSB（约 `-40 ~ -100 ppm` 正常晶振频差，彻底消除旧版 `R=4` 下每次随机偏离
  0.4%–1% 的异常）；正常空闲段 `audio idle` 的 `rate error` 紧贴 **`[-60, +61] ppm`**（断连后稳在
  `-30 ~ +30 ppm`，达到 32.768 kHz RTC 量化下限），相比旧版 `R=4` 时的 `±1800 ppm` 抖动显著收敛。
  第 2 次重启亦短时验证了 44.1 kHz 建流（`sbc 21 15 bitpool 2-14`），停播断连后空闲 `rate error`
  回归 `0 ppm` 且 `blocks` 持续增长。
- **客观遗留观察（低概率失锁未彻底根除）**：第 4 次重启后仅空闲 25 秒（`t=25830 ms`，恰逢一次
  `LM: baseband up` / `baseband down (0)`），出现一次 `blocks=4786` 停止增长并持续停走直至手动
  复位（`t=2008504 ms`），期间无任何 I2C 报错。这印证了第 11 节先前的预判：`R=1, J=21/22` 合规
  修复彻底改善了精度与抖动，但 nRF52840 最高仅 4 MHz 的 MCLK 仍低于 TI 同系列 codec 小数分频推荐的
  10–20 MHz 下限，偶发 PLL 失锁在 4 MHz MCLK 下未能 100% 根除；若需彻底消除，需给 52840 外接
  10–20 MHz MCLK 或增加 I2S 块停走检测与自动重配恢复。

#### Windows PC 48 kHz 单一连续流 16 分 05 秒全零错误回归通过

第 5 次重启后 Windows PC 重新配对连接（协商 `sbc 11 15 bitpool 2-14`、`48000 Hz / 2 ch`、
`122 kbps`），按键音量调节（`-55 → -35`）响应正常，单一连续流完整播放至用户主动停播断连：

- **单一连续流总时长**：**`965,026 ms`（16 分 05.0 秒）**，期间无 `stream suspended`、无断连。
- **业务与音频统计**：`45,233 pkts`、`361,864 frames`、`14,836,424 bytes`（14.84 MB SBC 音频），
  **`lost = 0`、`underruns = 0`、`qdrop = 0`、`pcmdrop = 0`、`decerr = 0`**，`dec_max = 7049 us`；
  缓冲水位 `fill` 稳定在 **`[3440, 5136] / 9600`**，全程 `rate err` 稳在 **`[-143, +259] ppm`**
  （绝大多数 `0 / ±28 ppm`），`blocks` 从 `29402` 连续递增至 `222328`（0 次停走）。
- **链路层统计**：`ok=594,673`、`bad=1,287`、`miss=180,392`、**`late = 0`**、**`micbad = 0`**，
  `resp max = 569 us`、`avg = 535 us`；未切 DM1（`dm1=203`、`dh1=594,036`）。
- **停播断连与空闲收尾**：干净执行 `stream released` → `a2dp disconnected` → `ACL disconnected (reason 0x13)`
  → `LM: baseband down (0)`，无 `FAULT`/`ASSERT`；断连后持续运行至停串口时刻 `t=1904816 ms`（整机连续运行
  **31 分 45 秒**），`blocks` 稳步增长至 `380740`（无停走），`audio idle` 的 `rate error` 维持 **`-30 ~ +30 ppm`**
  （绝大部分 `0 ppm`）。

#### 收尾文档与工作区清理

- 已同步更新 `BR_A2DP_实现总结.md`（纳入 nRF54L15 移植架构、双板引脚与构建、P5/P6 稳定性修复、
  52840 4 MHz MCLK 限制说明及最终双板 11–16 分钟全零错误对比数据）；
- 工作区内 37 个历史 `*bak*` 临时备份文件（21 个 `PORT_nRF54L15_PLAN.md.*bak*` 与 16 个 `src/*bak*`）已全部清理，
  核验剩余为 `0`（`handoff/` 精简保留 4 个高价值文件），COM3 串口采集服务已停止并释放；
- 已将应用目录与 `CMakeLists.txt` 工程名由 `a2dp_sink_nrf52840` 统一更名为 `a2dp_sink_nrf1M_sw_br`，并完成双板 pristine 重建验证。
- 至此，**P0、P1、P2、P3、P4、P5、P6 全部验收完成**。

