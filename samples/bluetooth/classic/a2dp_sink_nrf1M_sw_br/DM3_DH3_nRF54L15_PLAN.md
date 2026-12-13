# nRF54L15 DM3 / DH3（3-Slot）接收支持：技术核算与分阶段实施方案

- **状态**：待评估确认（只读方案阶段，尚未切换分支或修改源码）
- **基线分支**：`a2dp-sink-nrf1m-sw-br`（基线提交 `c56ea224b76d6264e678e238134247df3441b145`）
- **计划开发分支**：`feat/nrf54l15-dm3-dh3`（所有改动严格限定在 `zephyr/samples/bluetooth/classic/a2dp_sink_nrf1M_sw_br` 内，零 SDK 原生文件改动）
- **目标范围**：双平台继续共用同一份应用源码；**仅针对 `NRF54L15_XXAA` 开启 DM3 / DH3（3-slot）接收支持**，`nRF52840`（`NRF52840_XXAA`）保持现有 1-slot（`DM1 / DH1`）行为与资源占用完全不变。

---

## 0. 结论先行

1. **硬件 `MAXLEN = 255` 完全容纳 DH3 与 DM3，无任何截断**：
   - `NRF_RADIO->PCNF1.MAXLEN`（上限 `255 B`）仅统计硬件 40-bit 地址匹配（`EVENTS_ADDRESS`）之后的字节数；
   - **DH3** 满载明文 `183 B` + `4 B MIC` 占 `rxbuf` **`202 B`**（余量 `+53 B`）；
   - **DM3** 满载明文 `121 B` + `4 B MIC` 经 2/3 FEC（104 块）编码后占 `rxbuf` **`206 B`**（余量 `+49 B`；按规范 100 块上限 `117 B + 4 B MIC` 则为 **`198 B`**，余量 `+57 B`）。
2. **带宽容量提升 3.3×–3.4×，彻底解决多设备微网丢包并释放高 bitpool 空间**：
   - 1-slot `DH1` 理论上限 `172.8 kbps`（50% 空槽时仅剩 `86.4 kbps`，不足以支撑 `bitpool=16` 的 `124 kbps`）；
   - 3-slot `DH3` 理论上限达 **`572.8–585.6 kbps`**（即使 Apple Watch + Wi-Fi 抢走 50% 空中时间仍剩 **`286.4 kbps`**），`DM3` 含 2/3 FEC 纠错亦达 **`374.4 kbps`**。
3. **128 MHz Cortex-M33 流式 AES-CCM 可留出 `+67 ~ +131 µs` 硬实时应答余量**：
   - 满载加密 `DH3 (183 B)` / `DM3 (121 B)` 若在包尾一次性做 CCM 需 `~230 µs / ~177 µs`，超过包尾剩余窗口（`159 µs / 127 µs`），必然 `late`；
   - 通过 `BCMATCH` 在空口接收期间做 1–2 次 `64 B` 分块流式解密与尾部密钥流预生成，包尾仅剩 `1..4` 块 CBC-MAC（`~7–28 µs`），包尾总耗时压缩至 **`~60–64 µs`**，距 `k+3` 硬截止线稳定保有 **`+67 ~ +131 µs` 余量**，每段 ISR 均 `<= 86 µs`。
4. **代码审查提前排除了 4 个关键隐蔽陷阱**：
   - **陷阱 A（`STATLEN` 扩窗导致 1-slot/明文包超时）**：`RX_CONN_STATLEN` 从 `48` 扩到 `208` 后，`PHYEND` 推迟至 `t_start + 1717 µs`；若未加密建链期 LMP `DM1`、`POLL/NULL` 或重复包仍等 `PHYEND`，将错过 `625 µs` 应答窗 `1100+ µs`。必须在连接态**全程开启初始 `BCC = 112`**。
   - **陷阱 B（DM3 的 2 字节负载头跨 2/3 FEC 块）**：缩短汉明码 `(15, 10)` 第 0 块的 `bit 92..96` 是 5 位校验位而非第 2 字节负载头；`DM3` 的 16-bit 负载头跨越第 0、第 1 两个 FEC 块（共 `30` 空口 bit），初始 `BCC` 必须设为 `82 + 30 = 112` 并经 `br_fec23_get(..., 2)` 解码，不能直接 `br_bits_copy(..., 82, 16)`。
   - **陷阱 C（密文 CRC16 与原地流式解密冲突）**：蓝牙基带 `CRC16` 校验对象是**密文**（`Payload Header || Ciphertext || MIC`）而非明文；流式解密必须输出到独立明文缓冲 `rx_pt_buf`，保留密文缓冲 `rx_pl_buf` 供包尾校验 `CRC16`。
   - **陷阱 D（`main.c` 中 `PKT_MAX = 1000` 高 bitpool 静默丢包）**：`CONFIG_BT_BUF_ACL_RX_SIZE = 1021` 扣除 12 B RTP 头后，合法 SBC 媒体负载最高为 `1009 B`；`bitpool = 32`（`77 B/帧`）打包 13 帧时为 `1002 B > 1000`，原代码会静默丢弃且不计入 `qdrop/lost`。需将 `PKT_MAX` 调至 `1012`。

---

## 1. `NRF_RADIO` 255 字节 `MAXLEN` 边界与缓冲区核算

### 1.1 硬件寄存器约束核实

查验 MDK `nrf54l15_types.h` 与 [`src/br_ll.c`](./src/br_ll.c) 中 `radio_pcnf1()`：
- `RADIO_PCNF1_MAXLEN_Msk = 0xFF`、`RADIO_PCNF1_STATLEN_Msk = 0xFF`（上限均为 **255 字节 = 2040 bits**）；
- `BALEN = 4` + `PREFIX0`（共 **5 字节 = 40 bits**）由硬件地址相关器直接匹配并触发 `EVENTS_ADDRESS`，**不计入** `STATLEN / MAXLEN`，也不写入 `rxbuf`；
- `RADIO_BCC_BCC_Msk = 0xFFFFFFFF`（32 位比特计数器从 `EVENTS_ADDRESS` 起按空口比特计数，无 255 限制）。

### 1.2 空口比特流与字节数精确公式

`EVENTS_ADDRESS` 之后写入 `rxbuf` 的比特组成为：

1. **固定前缀（82 bits = 10 B + 2 bits）**：
   - 64-bit 同步字剩余部分：`64 - 40 = 24 bits`（`rxbuf[0..2]`）
   - Trailer：`4 bits`（`bit 24..27`）
   - 1/3 FEC 包头：`(10 bit header + 8 bit HEC) × 3 = 54 bits`（`bit 28..81`）
   - **合计前缀**：`24 + 4 + 54 = 82 bits`，负载段起始位置恒为 `spos = 82`。

2. **3-Slot 负载段（设 `L` 为 10-bit `LENGTH` 明文字节数，`M ∈ {0, 4}` 为 MIC 字节数）**：
   - 2 字节 Payload Header：`16 bits`
   - 明文 / 密文负载体：`8 × L bits`
   - AES-CCM MIC（加密开启时）：`8 × M bits`（`0` 或 `32 bits`，按规范不包含在 `LENGTH` 字段内）
   - CRC16：`16 bits`
   - **未编码负载总比特数**：
     $$U(L, M) = 8 \times (2 + L + M + 2) = 8(L + M + 4)\text{ bits}$$
   - **DH3（`TYPE = 0xB = 11`，无负载 FEC）**：
     $$N_{\text{rxbuf,DH3}}(L, M) = 82 + 8(L + M + 4)\text{ bits}, \quad B_{\text{rxbuf,DH3}}(L, M) = \left\lceil \frac{N_{\text{rxbuf,DH3}}}{8} \right\rceil = L + M + 15\text{ B}$$
   - **DM3（`TYPE = 0xA = 10`，2/3 缩短汉明码 `(15, 10)`，每 10 bit 补零对齐编码为 15 bit）**：
     $$N_{\text{blk}}(L, M) = \left\lceil \frac{8(L + M + 4)}{10} \right\rceil, \quad N_{\text{rxbuf,DM3}}(L, M) = 82 + 15 \times N_{\text{blk}}\text{ bits}, \quad B_{\text{rxbuf,DM3}}(L, M) = \left\lceil \frac{N_{\text{rxbuf,DM3}}}{8} \right\rceil\text{ B}$$

### 1.3 各包型边界核算表

| 包类型与工况 | 明文 `L` | `MIC` | 未编码负载 `U` | 2/3 FEC 块数 | 负载空口 bits | `rxbuf` 总 bits | **`rxbuf` 字节数** | 距 `255 B` 余量 | 整包空口时长（含 `4+40`b） |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `DM1` 加密满载（基线） | `17 B` | `4 B` | `192 b` | `20` | `300 b` | `382 b` | `48 B` | `+207 B` | `426 µs` |
| `DH1` 加密满载（基线） | `27 B` | `4 B` | `272 b` | — | `272 b` | `354 b` | `45 B` | `+210 B` | `398 µs` |
| **`DH3` 明文满载** | `183 B` | `0 B` | `1496 b` | — | `1496 b` | `1578 b` | **`198 B`** | **`+57 B`** | `1622 µs` |
| **`DH3` 加密（规范缩减）** | `179 B` | `4 B` | `1496 b` | — | `1496 b` | `1578 b` | **`198 B`** | **`+57 B`** | `1622 µs` |
| **`DH3` 加密（`183 B` + MIC）** | `183 B` | `4 B` | `1528 b` | — | `1528 b` | `1610 b` | **`202 B`** | **`+53 B`** | `1654 µs` |
| **`DM3` 明文满载** | `121 B` | `0 B` | `1000 b` | `100` | `1500 b` | `1582 b` | **`198 B`** | **`+57 B`** | `1626 µs` |
| **`DM3` 加密（规范 100 块）** | `117 B` | `4 B` | `1000 b` | `100` | `1500 b` | `1582 b` | **`198 B`** | **`+57 B`** | `1626 µs` |
| **`DM3` 加密（`121 B` + MIC）** | `121 B` | `4 B` | `1032 b` | `104` | `1560 b` | `1642 b` | **`206 B`** | **`+49 B`** | `1686 µs` |
| `MAXLEN = 255` 2/3 FEC 理论极限 | `154 B` | `4 B` | `1296 b` | `130` | `1950 b` | `2032 b` | `254 B` | `+1 B` | `2076 µs` |

> **说明**：蓝牙规范之所以将 DM3 明文上限定义为 `121 B`（而非 `183 B`），正是为了令 `(2 + 121 + 2) × 8 × 1.5 = 1500 bits` 与 DH3 的 `(2 + 183 + 2) × 8 = 1496 bits` 空口时长一致。因此 DM3 与 DH3 在 `NRF_RADIO` 中均只需 **`<= 206 B`**，将 `NRF54L15_XXAA` 连接态 `RX_CONN_STATLEN` 设为 **`208 B`** 即可同时完整覆盖明文/加密的全部合法 DM3 与 DH3 包，且硬件 `PHYEND` 兜底时刻为 `t_start + 53 + 208 × 8 = 1717 µs`（仍早于 `k+3` 应答发射触发点 `1835 µs` 达 `118 µs`）。

### 1.4 全链路缓冲区与内存增量核查

| 层级 / 缓冲区 | 位置 | 现状 | `NRF54L15_XXAA` 目标值 | `nRF52840` 值 | 说明 |
|---|---|---|---|---|---|
| 射频 DMA `rxbuf` | [`src/br_ll.c`](./src/br_ll.c) | `48 + 4 B` | **`216 + 8 B`**（`STATLEN=208`） | `48 + 4 B` | 尾部留 `+8 B` 满足 `ld32/st32` 4 字节对齐越界安全 |
| 基带解码工作缓冲 | [`src/br_ll.c`](./src/br_ll.c) | 栈变量 `pl[40], tmp[40], body[32]` | 静态 `rx_pl_buf[200]`, `rx_fec_buf[140]`, `rx_pt_buf[188]` | 保持原栈大小或同构小尺寸 | 避免占用宝贵的 ISR 栈（`RADIO_ISR` 与 `TIMER_ISR` 同优先级 `0` 不互抢占） |
| 发送最大包长 `BR_TX_ACL_MAX` | [`src/br_ll.h`](./src/br_ll.h) / [`src/br_ctrl.c`](./src/br_ctrl.c) | `BR_ACL_MAX = 27` | **`27`**（`HCI_ACL_MTU = 27`） | **`27`** | 从机 TX 保持 1-slot，`txq[16]` 零内存膨胀 |
| 接收最大包长 `BR_RX_ACL_MAX` | [`src/br_ll.h`](./src/br_ll.h) | `27` | **`183`** | **`27`** | `struct br_ll_ev` 中 `uint8_t len`（`0..183`）无需改类型 |
| 链路层事件队列 `ev_q` | [`src/br_ll.c`](./src/br_ll.c) | `24 × ~40 B ≈ 0.96 KB` | `24 × ~196 B ≈ 4.7 KB`（`+3.7 KB`） | `0.96 KB`（不变） | 54L15 剩余 ~130 KB RAM；24 槽可缓冲 ~6 个完整 A2DP 包 |
| Zephyr L2CAP 重组池 `acl_in_pool` | [`prj.conf`](./prj.conf) | `CONFIG_BT_BUF_ACL_RX_SIZE=1021` | **`1021`（不变）** | **`1021`（不变）** | `subsys/bluetooth/host/conn.c` 原生支持任意 `<= 1021 B` 的 `START/CONT` 分片重组 |
| SBC 媒体队列 `PKT_MAX` | [`src/main.c`](./src/main.c) | `1000` | **`1012`**（`+72 B`） | `1012`（或保持 `1000`） | 消除 `1021 - 12(RTP) = 1009 B` 在 `bitpool=32`（`1002 B`）下的静默丢包 |

---

## 2. LMP 与特性协商设计（仅 `NRF54L15_XXAA` 开启）

### 2.1 平台宏隔离

在 [`src/br_hw.h`](./src/br_hw.h) 统一定义多时隙能力开关（与 [`src/audio_out.c`](./src/audio_out.c) 已使用的芯片宏保持一致）：

```c
#if defined(NRF54L15_XXAA)
#define BR_FEAT_3SLOT 1
#else
#define BR_FEAT_3SLOT 0
#endif
```

### 2.2 `local_feat_air` 特性位声明

在 [`src/br_ctrl.c`](./src/br_ctrl.c) 的 `local_feat_air[8]`（LMP Feature Mask Page 0）：
- Byte 0 Bit 0（`0x01`）为 **3-slot packets**：
  - `NRF54L15_XXAA`：`0x01 | 0x04 | 0x08 | 0x10`（`0x1D`）；
  - `nRF52840`：保持 `0x04 | 0x08 | 0x10`（`0x1C`）。
- Byte 0 Bit 1（`5-slot packets`）以及 Byte 3/4/5 中所有 EDR（2M / 3M / 3-slot EDR / 5-slot EDR）位全部保持 **`0`**，确保对端主机只会向本机发送 BR 1M 调制的 `DM1 / DH1 / DM3 / DH3`，绝不会发送 `DH5` 或 `2-DH3 / 3-DH3`。
- `BT_HCI_OP_READ_LOCAL_FEATURES`、`cmd_read_local_ext_features(page=0)` 与空口 `LMP_FEATURES_REQ / RES` 均直接读取 `local_feat_air`，主机栈与空口对端视图完全一致。

### 2.3 `LMP_max_slot` 与 `LMP_max_slot_req` 严谨状态机

现有 [`src/br_ctrl.c`](./src/br_ctrl.c) 第 434–438 行对所有 `LMP_MAX_SLOT_REQ` 无条件回 `LMP_accepted`。开启 3-slot 后必须按 Core Spec Vol 2 Part C §4.1.8 严格区分方向与参数：

1. **`LMP_MAX_SLOT`（opcode 45，`len == 2`）**：
   - 语义：主机通知允许**从机发送方向（Slave → Master）**使用的最大时隙数 `p[1]`；
   - 处理：校验 `p[1] ∈ {1, 3, 5}`，记录 `lm.tx_max_slots = p[1]`（无需回 `LMP_accepted`）；本机从机 TX 固定只发 1-slot（`NULL / POLL / DM1 / DH1`），恒满足 `<= lm.tx_max_slots`。
2. **`LMP_MAX_SLOT_REQ`（opcode 46，`len == 2`）**：
   - 语义：主机请求允许**主机发送方向（Master → Slave）**使用最大时隙数 `p[1]`；
   - 处理：
     - 若 `len < 2` 或 `(p[1] != 1 && p[1] != 3 && p[1] != 5)` → 回 `lmp_not_accepted(tid, op, ERR_INVALID_LMP_PARAM /* 0x1E */)`；
     - 设本机最大可接收时隙 `local_max = BR_FEAT_3SLOT ? 3 : 1`；
     - 若 `p[1] <= local_max` → 记录 `lm.rx_max_slots = p[1]`，回 `lmp_accepted(tid, op)`；
     - 若 `p[1] > local_max`（例如对端探测请求 `5`）→ 回 `lmp_not_accepted(tid, op, 0x20 /* Unsupported LMP Parameter Value */)`，迫使对端降级请求 `3`。
3. **主动通告 `LMP_MAX_SLOT(3)` 兜底**：
   - 规范默认初始 `Max_Slots = 1`。在 `BR_FEAT_3SLOT == 1` 下，当 `lm_try_complete()` 完成建链且对端特性 `peer_feat[0] & 0x01` 支持 3-slot 时，若 `lm.rx_max_slots < 3`，从机可发送一条无需对端应答的 `LMP_MAX_SLOT(3)`（`{(LMP_MAX_SLOT << 1) | 1, 3}`），确保即便某些主机不主动发起 `LMP_MAX_SLOT_REQ(3)` 也能立即启用 `DH3 / DM3` 下行发送。

---

## 3. 基带编解码与 2 字节 Payload Header 路径

### 3.1 1-Slot 与 3-Slot Payload Header 格式对照

| 字段 | 1-Slot（`DM1=3, DH1=4`） | 3-Slot（`DM3=10, DH3=11`） |
|---|---|---|
| 头部字节数 `hdr_len` | `1 B`（8 bits） | `2 B`（16 bits，LSB first） |
| `LLID` | `pl[0] & 0x03`（bits `1..0`） | `pl[0] & 0x03`（bits `1..0`） |
| `FLOW`（L2CAP 流控位） | `(pl[0] >> 2) & 0x01`（bit `2`） | `(pl[0] >> 2) & 0x01`（bit `2`） |
| `LENGTH`（明文字节数，不含 MIC） | `pl[0] >> 3`（5 bits，`0..31`） | `((pl[0] >> 3) \| ((uint16_t)(pl[1] & 0x1f) << 5))`（10 bits，`0..1023`） |
| 保留未定义位 | 无 | `pl[1] >> 5`（bits `15..13`，按规范接收端忽略） |
| 合法长度上限 `maxl` | `DM1: 17`，`DH1: 27` | `DM3: 121`，`DH3: 183` |
| 负载体起始偏移 | `pl + 1` | `pl + 2` |
| 允许的 `LLID` | `1 (CONT), 2 (START), 3 (LMP, 仅 DM1 且 1..17B)` | `1 (CONT), 2 (START)`（`0` 与 `3` 均判非法） |

### 3.2 DM3 早期 2 字节负载头跨越 2/3 FEC 块的处理

缩短汉明码 `(15, 10)` 每个码字前 10 位为原始白化数据位、后 5 位为校验位：
- 第 0 块（空口 `bit 82..96`）：含负载比特 `0..9`（即 `pl[0]` 全部 8 位 + `pl[1]` 低 2 位）及校验位 `92..96`；
- 第 1 块（空口 `bit 97..111`）：含负载比特 `10..19`（即 `pl[1]` 剩余高 6 位 `LENGTH[9:4]` + 负载体前 4 位）及校验位 `107..111`。

因此早期 `BCMATCH` Stage 0 设在 **`BCC = 112` bits**（`28 + 54 + 30`，约 `t_start + 165 µs`）：
- 若为 `DM1 / DM3`：调用 `br_fec23_get(p0, rxbuf, 82, is_3slot ? 2 : 1)` 解出前 10 或 20 个纠错后的数据比特，再调用 `br_whiten(p0, 0, is_3slot ? 16 : 8, wh, 18)`；
- 若为 `DH1 / DH3`：调用 `br_bits_copy(p0, 0, rxbuf, 82, is_3slot ? 16 : 8)` 后 `br_whiten(p0, 0, is_3slot ? 16 : 8, wh, 18)`。

### 3.3 白化、2/3 FEC、CRC16 与 AES-CCM `B1` 兼容性核查

1. **白化 [`br_whiten()`](./src/br_bb.c)**：`wh_tab[128][32]` 预存 254 bits（2 个 127-bit LFSR 周期），循环每次最多处理 24 bits 并执行 `if (k >= 127) k -= 127;`，对 `1528+` bits 长包及任意字节对齐分段偏移 `off = 18 + 8 * byte_offset` 均完全精确（调用方保证目标缓冲末尾预留 `>= 4 B` 供 `st32` 读写即可）。
2. **CRC16 [`br_crc16()`](./src/br_bb.c)**：按字节查表支持任意比特数 `8 * (hdr_len + len + mic)`；对于分段流式接收，可在包尾一次性对 `rx_pl_buf` 前 `hdr_len + len + mic` 字节求 CRC（`189 B` 仅需 `~11 µs`），逻辑最简且零状态耦合。
3. **2/3 FEC [`br_fec23_get()`](./src/br_bb.c)**：支持从任意 `spos` 起连续解码 `nblocks` 块；若分两段解码 `DM3`，由于每 **4 个 FEC 块 = 60 空口 bits = 40 数据 bits = 整 5 字节**（`lcm(8, 10) = 40`），选 **56 个 FEC 块**（`840` 空口 bits = `560` 数据 bits = **整 `70 B` = `2 B` 头 + `68 B` 密文**，涵盖前 4 个 16 B AES 块 `64 B`！）作为分段边界时，空口位偏移（`82 + 840 = 922`）与解码输出字节偏移（`70 B`）**天然严格字节对齐**，第二段直接从 `rx_pl_buf + 70`、`spos = 922` 继续解码剩余 `nblocks - 56` 块即可，连临时拼接缓冲都不需要！
4. **AES-CCM 关联数据 `B1`**：[`src/br_sec.c`](./src/br_sec.c) 自检向量第 10、11 组（蓝牙核心规范 Part G 多时隙样例，`len = 367 B, hdr = 0x51`）已证实：多时隙包的 `B1` 同样只填入 `b1[1] = pkt_hdr_lsb & 0x7f` 与 `b1[2] = llid & 0x03`（`FLOW` 与 10-bit `LENGTH` 在 `B1` 中全掩码清零，长度由 `B0[14..15]` 大端 16 位承载），现有 `B0 / B1` 构造对 3-slot 包 100% 兼容。

---

## 4. 3-Slot 接收窗口、跳频与应答时序架构

### 4.1 时隙与时钟几何关系

设主机在偶数槽 $k$（主时钟 `clk = ll.c.cur_clk`，满足 `clk % 4 == 0`）起始发射，硬件捕获包起始时刻为 `t_start = t_addr - RX_ADDR_OFS_US`：

| 参数 | 1-Slot 包（`NULL / POLL / DM1 / DH1`） | 3-Slot 包（`DM3 / DH3`） |
|---|---|---|
| 主机发射占用时隙 | 槽 $k$（`[0, 625 µs)`） | 槽 $k, k+1, k+2$（`[0, 1875 µs)`，**同频不跳、白化不重置**） |
| 从机应答所在时隙 | 槽 $k+1$ | **槽 $k+3$**（无论 `LENGTH` 长短、无论 ACK 或 NAK） |
| 从机应答空口起始时刻 | `t_start + 625 µs` | **`t_start + 1875 µs`**（`t_start + 3 * 625`） |
| `TXEN` 硬件比较触发时刻 | `t_start + 625 - TX_RAMP_US`（`585 µs`） | **`t_start + 1875 - TX_RAMP_US`（`1835 µs`）** |
| 从机应答时钟 `rclk` | `(clk + 2) & 0x0fffffff` | **`(clk + 6) & 0x0fffffff`** |
| 从机应答跳频信道 | `br_hop_conn(&hop, clk + 2)`（`conn_arm_rx` 预计算） | **`br_hop_conn(&hop, clk + 6)`**（`BCC=112` 阶段预计算入 `ll.c.tx_ch3`） |
| 从机应答白化初态 | `br_wh_state_clk(clk + 2)` | **`br_wh_state_clk(clk + 6)`** |
| 时间同步更新 | `t_ref = t_start; clk_ref = clk; miss = 0;` | **`t_ref = t_start; clk_ref = clk; miss = 0;`**（完全相同） |
| 下一主发监听槽推进 | `conn_advance(4)`（槽 $k+2$，`t_start + 1250 µs`） | **`conn_advance(8)`**（槽 $k+4$，`t_start + 2500 µs`） |

### 4.2 全连接态 `BCMATCH` 状态机（解决 `STATLEN = 208` 下短包不触发早 `END` 问题）

在 `BR_FEAT_3SLOT == 1` 下，`conn_arm_rx()` 对每次连接态接收统一配置：
- `radio_cfg_rx(ch, ll.c.peer_sw, rxbuf, RX_CONN_STATLEN /* 208 */);`
- **无条件开启** `NRF_RADIO_SHORT_ADDRESS_BCSTART_MASK` 与 `NRF_RADIO_INT_BCMATCH_MASK`（不限是否已开加密），设初始 **`BCC = 112`**，设 `ll.c.rx_stage = RX_STAGE_HDR (0)`。

各分支流转：
1. **未收到同步字（空槽 `MISS`）**：`t + 150 µs`（加宽窗口时顺延）触发 `timer_isr`，见 `EVENTS_ADDRESS == 0`，记 `miss++`、`conn_advance(4)`，重装下一偶数槽（与现有一致）。
2. **`BCC = 112` 到达（`t ≈ t_start + 165 µs`）**：
   - 若同步字尾 24-bit 不匹配或 `hdr_decode()` HEC 失败，或 `h.am != ll.c.am && h.am != 0`：立即停收并按 `BADHDR / BADAM` 收尾推进 `conn_advance(4)`（比等待完整窗口更省电、抗伪同步更强）；
   - 若为 `BR_NULL / BR_POLL`：无负载体，当场直接转入 `conn_rx_done()`，预约 `t_start + 625 - TX_RAMP_US` 发射应答；
   - 若为 `DM1 / DH1 / DM3 / DH3`：
     - 若是 3-slot（`DM3 / DH3`）：预计算 `ll.c.tx_ch3 = br_hop_conn(&ll.c.hop, (clk + 6) & 0x0fffffff)`，并将 `arm_sched` 看门狗重设为 `t_start + 1800`（消除中途 `600 µs` 定时器空中断）；
     - 解码 1 B 或 2 B 负载头，得到 `llid` 与 `len`：
       - 若 `len > maxl`（负载头比特错）：已知必回 NAK，无需等待长包或仅对 1-slot 立即结束 / 对 3-slot 直接停收并预约 `t_start + 1875 - TX_RAMP_US` 在 `k+3` 回 NAK（射频在 `k+3` 之前保持关闭，绝不干扰主机正在发送的 `k+1, k+2` 槽！）；
       - 若 `len <= maxl`：计算精确包尾比特位 `bcc_end = ((nb + 7) / 8) * 8 + 2`。若 `bcc_end <= 112`（如 `len = 0` 的明文 `DH1`，仅 `106` bits），当场转入 `conn_rx_done()`；否则根据是否加密及 `len` 大小转入流式中间阶段（`RX_STAGE_MID1 / MID2`）或直接等待包尾阶段（`RX_STAGE_END`）。

---

## 5. AES-CCM 分段流式解密与微秒级时序预算

### 5.1 为什么必须流式分段（实机基准验证）

基于 nRF54L15 Rev2 实测日志（[`handoff/p6_54l15_release_20261124.log`](./handoff/p6_54l15_release_20261124.log)）：
- 纯软件 AES-128 单块：`6.27 µs`；CCM 含异或与搬运开销实测：**`6.85 µs / AES 块`**（`17 B` 7 块 = `49 µs`，`339 B` 47 块 = `322 µs`）。
- 3-slot 应答硬截止时刻：`t_deadline = 1875 - 40(TX_RAMP) - 5(guard) = 1830 µs`。
- 若不流式分段、在包尾一次性执行 CCM：
  - `DH3 (183 B + 4 B MIC)`：包尾 `1671 µs`，剩余 **`159 µs`**；12 块明文需 `3 + 24 = 27` 次 AES（`~185 µs`）+ 基带/入队（`~45 µs`）= **`~230 µs > 159 µs`（超时 `71 µs`）**；
  - `DM3 (121 B + 4 B MIC)`：包尾 `1703 µs`，剩余 **`127 µs`**；8 块明文需 `3 + 16 = 19` 次 AES（`~130 µs`）+ FEC/基带/入队（`~47 µs`）= **`~177 µs > 127 µs`（超时 `50 µs`）**。

### 5.2 字节对齐的流式 `BCMATCH` 流水线设计

利用第 3.3 节发现的 **`56 FEC 块 = 840 空口 bits = 整 70 字节（2 B 头 + 68 B 密文）`** 精确公倍数特性，令 `DM3` 与 `DH3` 共享完全干净的字节级分段边界：

1. **流式状态结构 `struct br_ccm_stream`（[`src/br_sec.h`](./src/br_sec.h)）**：
   - 保存当前 `CBC-MAC` 链状态 `y[4]`、`s0[4]`、13 字节 `nonce`、已处理块计数 `blk_done`（每块 16 B）、以及预生成的尾部密钥流 `tail_ks[4][4]`（最多缓存最后 4 个 AES 块 = `64 B`）。
2. **分段门限与各阶段动作（仅当 `enc_rx && !dup && llid != 0 && len <= maxl` 时启动）**：
   - **短包 / 中短包（`len <= 64 B`，`<= 4` 个 AES 块，涵盖所有 `DM1 / DH1` 及短 `DM3 / DH3`）**：
     - **Stage 0（`BCC = 112`）**：算 `B0, B1, S0` 并直接预生成全部 `ceil(len / 16)`（`0..4`）块密钥流 `tail_ks`（最多 `3 + 4 = 7` 次 AES ≈ `48 µs`），随后直接设 `BCC = bcc_end`；
     - **包尾 `conn_rx_done()`**：解完整负载 → 校验密文 `CRC16` → 异或现成 `tail_ks` 输出至 `rx_pt_buf` 并算 `0..4` 块 `CBC-MAC`（`<= 27 µs`）+ 比对 `MIC`。
   - **长 `DM3`（`65 <= len <= 121 B`，`5..8` 个 AES 块）—— 仅需 1 次中间 `BCMATCH`**：
     - **Stage 0（`BCC = 112`，`t = 165 µs`）**：仅算 `B0, B1, S0`（3 次 AES ≈ `20 µs`）；若 `len >= 80`（包尾 `>= 1217 µs`），设 **Stage 1a `BCC = 82 + 56 * 15 = 922` bits**（`t = 975 µs`，此时前 `70 B` = `2 B` 头 + `68 B` 密文已完整到齐！）；若 `65 <= len < 80`（包尾 `1037..1202 µs`，距 `1830 µs` 有 **`> 620 µs`** 富余！），无需中间中断，直接在包尾处理即可！
     - **Stage 1a（`BCC = 922`，`t = 975 µs`，仅 `len >= 80` 触发）**：
       1. 解码前 `56` 个 FEC 块（`840` 空口 bits → 整 `70 B` 写入 `rx_pl_buf[0..69]`）并反白化 `rx_pl_buf[2..65]`（前 `64 B` 密文，耗时 `~6 µs`）；
       2. 对 `rx_pl_buf[2..65]` 执行 `br_ccm_dec_stream_step(..., 4)`（4 块 `S_1..S_4` + 4 块 `CBC-MAC`，8 次 AES ≈ `55 µs`，明文写入 `rx_pt_buf[0..63]`，`rx_pl_buf` 密文保持原样）；
       3. 顺手预生成尾部剩余 `ceil((len - 64)/16)`（`1..4`）块密钥流 `tail_ks`（`<= 26 µs`）；
       4. 设最终 `BCC = bcc_end`（此时 `t ≈ 1062 µs`，而 `len >= 80` 的 `DM3` 包尾 `bcc_end >= 1162` 即 `t >= 1215 µs`，**保证留有 `>= 153 µs` 空口余量**！）；
     - **包尾 `conn_rx_done()`（`t <= 1703 µs`）**：仅解码剩余 `nblocks - 56`（`<= 48`）个 FEC 块写入 `rx_pl_buf + 70`，反白化 `rx_pl_buf[66 .. 2+len+4+2-1]`，校验整包密文 `CRC16`，异或 `tail_ks` 并完成最后 `1..4` 块 `CBC-MAC`（仅 `~7..27 µs`）！
   - **长 `DH3`（`65 <= len <= 183 B`，`5..12` 个 AES 块）—— 1 至 2 次中间 `BCMATCH`**：
     - `65 <= len < 96 B`（包尾 `<= 905 µs`，距 `1830 µs` 富余 **`> 925 µs`**）：无需中间分段，包尾直接完成（耗时 `~115 µs << 925 µs`）；
     - `96 <= len < 152 B`（`7..10` 块，包尾 `905..1423 µs`）：设 **1 次**中间 `BCMATCH` 于 `64 B` 密文处（`BCC = 82 + 66 * 8 = 610 → 616`，`t = 669 µs`），处理前 4 块 + 预生成剩余 `3..6` 块密钥流（耗时 `~96 µs`，于 `765 µs` 完成，早于 `905 µs` 达 `>= 140 µs`）；
     - `152 <= len <= 183 B`（`10..12` 块，包尾 `1423..1671 µs`）：
       - **Stage 1a（`BCC = 616`，`t = 669 µs`）**：拷贝反白化前 `64 B` 密文 + 处理块 `1..4`（`~57 µs`，于 `726 µs` 完成），设 **Stage 1b `BCC = 82 + 130 * 8 = 1122 → 1128`**（`t = 1181 µs`）；
       - **Stage 1b（`BCC = 1128`，`t = 1181 µs`）**：拷贝反白化第 `64..127 B` 密文 + 处理块 `5..8` + 预生成最后 `2..4` 块 `tail_ks`（`~82 µs`，于 `1263 µs` 完成，早于 `1423..1671 µs` 达 **`>= 160..408 µs`**），设最终 `BCC = bcc_end`；
       - **包尾 `conn_rx_done()`（`t <= 1671 µs`）**：拷贝反白化尾部 `<= 55 B + 4 B MIC + 2 B CRC`，校验整包密文 `CRC16`，异或 `tail_ks` 并算最后 `2..4` 块 `CBC-MAC`（`~14..27 µs`）！

### 5.3 端到端微秒级时序预算汇总表（nRF54L15 @ 128 MHz）

| 阶段 / 指标 | 加密 `DH1` (`27 B`) | 加密 `DM3` (`117 B` 规范上限) | 加密 `DM3` (`121 B` 极限) | 加密 `DH3` (`183 B` 极限) |
|---|---|---|---|---|
| `EVENTS_ADDRESS` | `53 µs` | `53 µs` | `53 µs` | `53 µs` |
| **Stage 0 (`BCC = 112`)** | `165 µs`（`~42 µs`） | `165 µs`（`~28 µs`） | `165 µs`（`~28 µs`） | `165 µs`（`~28 µs`） |
| **Stage 1a** | — | `975 µs`（`~86 µs`，完 `@1061`） | `975 µs`（`~86 µs`，完 `@1061`） | `669 µs`（`~57 µs`，完 `@726`） |
| **Stage 1b** | — | — | — | `1181 µs`（`~82 µs`，完 `@1263`） |
| **包尾 `bcc_end` 触发时刻** | `415 µs` | `1639 µs` | `1703 µs` | `1671 µs` |
| 包尾尾段 FEC/拷贝 + 反白化 | `~3 µs` | `~6 µs`（尾 44 块） | `~7 µs`（尾 48 块） | `~4 µs`（尾 61 B） |
| 整包密文 `CRC16` 校验 | `~2 µs` | `~8 µs`（`123 B`） | `~8 µs`（`127 B`） | `~11 µs`（`189 B`） |
| 包尾 `CBC-MAC` 收尾 + `MIC` 比对 | `~15 µs`（2 块） | `~27 µs`（4 块） | `~27 µs`（4 块） | `~27 µs`（4 块） |
| `ev_q` 入队 + `radio_cfg_tx` + `arm_txen` | `~18 µs` | `~18 µs` | `~18 µs` | `~20 µs` |
| **包尾总耗时（`bcc_end → arm_txen`）** | **`~38 µs`** | **`~59 µs`** | **`~60 µs`** | **`~62 µs`** |
| **`arm_txen` 完成时刻** | `453 µs` | `1698 µs`（槽内 `448 µs`） | `1763 µs`（槽内 `513 µs`） | `1733 µs`（槽内 `483 µs`） |
| **硬截止线 `t_deadline`** | `580 µs` | `1830 µs`（槽内 `580 µs`） | `1830 µs`（槽内 `580 µs`） | `1830 µs`（槽内 `580 µs`） |
| **硬实时安全余量（Slack）** | **`+127 µs`** | **`+132 µs`** | **`+67 µs`** | **`+97 µs`** |

---

## 6. SBC Bitpool 与空口带宽余量对照表（供 P3 选型评估）

以双声道 Joint Stereo、8 Subbands、16 Blocks（帧长 `13 + 2 × bitpool` 字节，每帧 128 采样点）计算：

| `bitpool` | 帧长 | 44.1 kHz 净码率 | 48 kHz 净码率 | 占 `DH1`（`172.8 kbps`）比例 | 占 `DH3`（`572.8 kbps`）比例 | 50% 空槽（微网/Wi-Fi 抢占，`286.4 kbps`）下余量 |
|---:|---:|---:|---:|---:|---:|---:|
| `14`（当前） | `41 B` | `113.0 kbps` | `123.0 kbps` | `71.2%`（微网易拥塞） | **`21.5%`** | **`+133%` 充裕** |
| `16` | `45 B` | `124.0 kbps` | `135.0 kbps` | `78.1%`（iPhone 曾卡顿） | **`23.6%`** | **`+112%` 充裕** |
| `24` | `61 B` | `168.1 kbps` | `183.0 kbps` | 超出 `DH1` 上限 | **`31.9%`** | **`+56%` 充裕** |
| `32` | `77 B` | `212.2 kbps` | `231.0 kbps` | 超出 `DH1` 上限 | **`40.3%`** | **`+24%` 充裕** |
| `38` | `89 B` | `245.3 kbps` | `267.0 kbps` | 超出 `DH1` 上限 | **`46.6%`** | **`+7%` 临界** |
| `53`（HQ） | `119 B` | `328.0 kbps` | `357.0 kbps` | 超出 `DH1` 上限 | **`62.3%`** | 需 `< 35%` 空槽 |

> **评估建议**：`bitpool = 32`（48 kHz `231 kbps` / 44.1 kHz `212 kbps`）兼具明显音质提升与高达 50% 微网空槽容忍度，非常适合作为 P3 的核心推荐档位；同时可在 PC 独占环境下探索 `38 / 53` 的极限表现。

---

## 7. 涉及修改的文件清单（全部在应用目录内）

1. [`src/br_hw.h`](./src/br_hw.h)：定义 `BR_FEAT_3SLOT`（`#if defined(NRF54L15_XXAA)` 为 `1`，否则 `0`）。
2. [`src/br_sec.h`](./src/br_sec.h) & [`src/br_sec.c`](./src/br_sec.c)：新增 `struct br_ccm_stream` 与 `br_ccm_dec_stream_{init,step,pregen_tail,final}`；扩展 `br_sec_selftest()` 覆盖 `0 / 17 / 27 / 64 / 80 / 121 / 183 / 367 B` 流式解密与篡改检测，并输出 `121 B / 183 B` 耗时基准。
3. [`src/br_bb.h`](./src/br_bb.h) & [`src/br_bb.c`](./src/br_bb.c)：扩展 `br_fec23_get_at()`（或支持目标位偏移/字节偏移分段写入）及 `br_bb_selftest()`（离线回环验证 2 字节负载头、DM3 104 块 2/3 FEC 含单比特差错纠正、DH3 `183 B + MIC` 白化与 CRC16）。
4. [`src/br_ll.h`](./src/br_ll.h) & [`src/br_ll.c`](./src/br_ll.c)：拆分 `BR_TX_ACL_MAX (27)` 与 `BR_RX_ACL_MAX (183 / 27)`；在 `BR_FEAT_3SLOT` 下实现 `RX_CONN_STATLEN = 208`、全连接态 `BCC = 112` 早期解析、DM3/DH3 流式分段 `BCMATCH`、`k+3 / clk+6 / conn_advance(8)` 应答调度、槽内归一化 `resp max/avg` 统计，以及 `LLTYPES` 增加 `dm3=%u dh3=%u` 输出。
5. [`src/br_ctrl.c`](./src/br_ctrl.c)：`BR_FEAT_3SLOT` 下置位 `local_feat_air[0] |= 0x01`；完善 `LMP_MAX_SLOT` / `LMP_MAX_SLOT_REQ` 参数校验、5-slot 拒绝回退及建链后 `LMP_MAX_SLOT(3)` 通告。
6. [`src/main.c`](./src/main.c)：调用 `br_bb_selftest()` 并打印 `BBSELFTEST failures=%d`；将 `PKT_MAX` 调至 `1012`；P3 阶段按 `BR_FEAT_3SLOT` 调整 `BT_A2DP_SBC_SINK_EP` 的 `max_bitpool`（`nRF52840` 固定保持 `14U`）。
7. [`BR_A2DP_实现总结.md`](./BR_A2DP_实现总结.md)：P3 实测验收完成后同步补充 54L15 DM3/DH3 实现章节与实测数据。

---

## 8. 分阶段实施与验证计划（P1 → P2 → P3）

### P1：离线单测 / 自检 + 双平台编译零回归
1. 从 `a2dp-sink-nrf1m-sw-br` 切出 `feat/nrf54l15-dm3-dh3`，完成上述模块编码（先保持 `max_bitpool = 14U` 以便 P2 同码率对照）；
2. 用工具链 `4f5b6ad6dd` 执行双目标 pristine 构建：
   - `nrf52840dk/nrf52840`（确认 `BR_FEAT_3SLOT == 0`、RAM/Flash 与 1-slot 逻辑零变化）；
   - `nrf54l15dk/nrf54l15/cpuapp`（分别验证叠加 `handoff/debug_assert.conf` 的调试版与不叠加的正常版）；
3. `git status` 核查确认 `zephyr` 树内除本 sample 目录外零改动。

### P2：nRF54L15DK Rev2 实机协议协商与硬实时指标验证
1. **硬件准备（开始前人工确认）**：
   - 两块开发板断电，将 TLV320DAC3100 codec 从 nRF52840DK 换回 **nRF54L15DK Rev2（`001057771714`）**：
     - `MCK = P1.07`、`SCK = P1.06`、`LRCK = P1.05`、`SDOUT = P1.04`
     - `SDA = P1.11`、`SCL = P1.12`、`RESET (led3) = P1.14`
   - 上电后运行 `nrfutil device list` 核实序列号 `001057771714` 与 VCOM0 端口号（通常 `COM16`）。
2. **烧录与自检核验**：
   - 使用 `python`（不加 `-I`）启动 `uart_server.py` 抓取串口日志；
   - 严格带 `--dev-id 001057771714 --erase-mode ranges` 烧录叠加 `handoff/debug_assert.conf` 的固件；
   - 核验启动输出：`54L id=1c rev=02`、`SECSELFTEST failures=0`、`BBSELFTEST failures=0`、开机双声提示音正常、流式 `CCM 121B / 183B` 耗时符合预算。
3. **空口 DM3 / DH3 收包验证**：
   - 删除主机旧配对记录后重新配对并播放音频；
   - 核验 `LMRATE` 中 `LMP_max_slot / LMP_max_slot_req` 协商为 3-slot；
   - 核验 `LLTYPES` 中真实 `dh3`（及弱信号/特定调度下的 `dm3`）计数持续增长；
   - **硬指标门槛**：`late = 0`、`micbad = 0`、无任何 `ASSERTION FAIL / FAULT`，归一化 `resp max <= 540 µs`（留有 `>= 40 µs` 余量）。

### P3：Windows PC（48 kHz）与 iPhone（44.1 kHz）长播及高 Bitpool 音质探索
1. **同码率基线对比（`max_bitpool = 14`）**：
   - 分别测试 Windows PC（48 kHz）与 iPhone（44.1 kHz，同时连接 Apple Watch 多设备微网）连续播放，对比 1-slot 基线的包率、空槽容忍度与 `lost / underruns`；
2. **分档提升 `NRF54L15_XXAA` 的 `max_bitpool`（`16 → 24 → 32`，视余量探索 `38`）**：
   - 每档删除旧配对重连（让 AVDTP 重新读取 Sink SEP 能力），记录协商后的 `bitpool`、实测码率（kbps）、`dec_max`、`fill` 水位、`resp max/avg`、`lost / underruns / qdrop / pcmdrop / decerr / late / micbad`；
3. **正常版长播验收与收尾**：
   - 选定最佳稳定 `max_bitpool` 后，切换为正常版（不带 `debug_assert.conf`）完成 `>= 10` 分钟连续播放全零错误验收，并再次编译 `nrf52840dk/nrf52840` 确认共享源码零回归，更新文档并提交分支。
