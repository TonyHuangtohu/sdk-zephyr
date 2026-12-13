# nRF54L15 DM3 / DH3（3-slot）接收支持：代码只读分析、字节/时序预算核算与分阶段实施方案

已完成对基线分支 `a2dp-sink-nrf1m-sw-br`（`c56ea224b76d6264e678e238134247df3441b145`）全部核心源码的只读审查，当前未修改任何文件。顺带核实了当前本机 `nrfutil device list` 输出为 `Found 0 supported devices`（开发板暂未上电/接入；进入 P2 实机阶段前会提醒你将 TLV320DAC3100 从 nRF52840DK 换回 nRF54L15DK Rev2）。

以下是针对 6 项核心技术问题的精确字节/时序核算、代码审查中发现的关键边界陷阱及分阶段实施方案：

---

### 一、`NRF_RADIO` 255 字节 `MAXLEN` 边界与缓冲区容量精确核算

#### 1. 硬件 `MAXLEN` 核实
查验 MDK [nrf54l15_types.h](../../../../../../modules/hal/nordic/nrfx/bsp/stable/mdk/nrf54l15_types.h) 与 [radio_pcnf1](./src/br_ll.c)：`RADIO_PCNF1_MAXLEN_Msk = 0xFF`，`BALEN = 4`（配合 `PREFIX0` 硬件匹配同步字前 **40 bit**），因此 `MAXLEN = 255`（`2040 bits`）仅统计 **`EVENTS_ADDRESS` 之后 DMA 写入 `rxbuf` 的比特数**，而 `RADIO_BCC_BCC_Msk = 0xFFFFFFFF`（32 位比特计数器无 255 字节溢出限制）。

#### 2. 逐位 / 逐字节空口总长度核算
- **公共前缀（写入 `rxbuf` 的前段）**：
  - 64-bit 同步字剩余位：`24 bits`（`rxbuf[0..2]`）
  - Trailer：`4 bits`
  - 1/3 FEC 包头：`(10 bit header + 8 bit HEC) × 3 = 54 bits`
  - **前缀合计**：`24 + 4 + 54 = 82 bits`（`10 B + 2 bits`，负载一律从 bit `82` 起始）。
- **负载段计算公式**（设 `L` 为 2 字节负载头中 10-bit `LENGTH` 明文长度，`M ∈ {0, 4}` 为 AES-CCM MIC 字节数；负载头 `2 B`、CRC16 `2 B`）：
  - 未编码负载总比特：`U(L, M) = 8 × (2 + L + M + 2) = 8(L + M + 4)` bits
  - **DH3（无负载 FEC）**：`N_rxbuf = 82 + 8(L + M + 4)` bits，`B_rxbuf = ceil(N_rxbuf / 8) = L + M + 15` B
  - **DM3（2/3 缩短汉明码 `(15, 10)`）**：`N_blk = ceil(8(L + M + 4) / 10)` 块，`N_rxbuf = 82 + 15 × N_blk` bits，`B_rxbuf = ceil(N_rxbuf / 8)` B

| 包类型与工况 | 明文 `L` | `MIC` | 未编码负载 `U` | 负载空口 bits | `rxbuf` 总 bits | **`rxbuf` 字节数** | 距 `MAXLEN=255` 余量 | 整包空口时长（含 `4+40`b） |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| **DH3 明文满载** | `183 B` | `0 B` | `1496 b` | `1496 b` | `1578 b` | **`198 B`** | `+57 B` | `1622 µs` |
| **DH3 加密（规范缩减上限）** | `179 B` | `4 B` | `1496 b` | `1496 b` | `1578 b` | **`198 B`** | `+57 B` | `1622 µs` |
| **DH3 加密（满载 + MIC）** | `183 B` | `4 B` | `1528 b` | `1528 b` | `1610 b` | **`202 B`** | **`+53 B`** | `1654 µs` |
| **DM3 明文满载** | `121 B` | `0 B` | `1000 b` (`100` 块) | `1500 b` | `1582 b` | **`198 B`** | `+57 B` | `1626 µs` |
| **DM3 加密（规范 `100` 块上限）** | `117 B` | `4 B` | `1000 b` (`100` 块) | `1500 b` | `1582 b` | **`198 B`** | `+57 B` | `1626 µs` |
| **DM3 加密（`121 B` + MIC 极限）** | `121 B` | `4 B` | `1032 b` (`104` 块) | `1560 b` | `1642 b` | **`206 B`** | **`+49 B`** | `1686 µs` |

> **核算结论**：**DH3 与 DM3（即便按 `L=121 B + 4 B MIC` 经 2/3 FEC 编码后的极限 `206 B` 计算）均 100% 完整容纳在 `PCNF1.MAXLEN = 255` 之内，至少留有 `49 B` 硬件余量**（`MAXLEN=255` 对应的 2/3 FEC 理论极限为 `130` 块 = `154 B` 加密明文，远高于规范 DM3 的 `121 B` 上限），无需对 DM3 做任何长度截断。

#### 3. 接收链与 L2CAP/AVDTP 重组缓冲核查（含一个隐藏陷阱）
1. **[br_ll.h](./src/br_ll.h) / [br_ll.c](./src/br_ll.c) 链路层缓冲**：
   - 将单方向的 `BR_ACL_MAX` 拆分为 `BR_TX_ACL_MAX = 27`（双板保持 1-slot 发送，`txq[16]` 零膨胀）和按宏切换的 `BR_RX_ACL_MAX`（`NRF54L15_XXAA` 为 `183`，`nRF52840` 仍为 `27`）；[br_ll_ev](./src/br_ll.h) 中 `uint8_t len`（`183 <= 255`）无需扩宽，`ev_q`（24 槽）在 54L15 上仅增加约 `+3.7 KB` RAM（当前剩余 `~130 KB`），且可缓存约 6 个完整 A2DP 媒体包（原 DH1 24 槽尚不足 1 个大媒体包）。
   - `NRF54L15_XXAA` 连接态 `RX_CONN_STATLEN` 设为 **`208`**（`>= 206 B` 且 `< 255`），`rxbuf` 设为 `216 + 8 B`；解码缓冲改用文件级静态工作缓冲 `rx_pl_buf[200]`、`rx_fec_buf[140]`、`rx_pt_buf[188]`（RADIO 与 TIMER 同为 0 号优先级不互相抢占），避免在 ISR 栈上分配 ~520 B。
2. **Zephyr Host L2CAP 重组路径（[br_ctrl.c](./src/br_ctrl.c)、[prj.conf](./prj.conf)、[conn.c](../../../../subsys/bluetooth/host/conn.c)）**：
   - `CONFIG_BT_BUF_ACL_RX_SIZE=1021` 使 `acl_in_pool` 每个 `net_buf` 具备 `1021 B` 数据空间；[bt_acl_recv](../../../../subsys/bluetooth/host/conn.c) 在 `BT_ACL_START` 挂载首包（`<= 183 B`），在 `BT_ACL_CONT` 追加后续分片并立即释放临时 `net_buf`，或单包即满足 `acl_total_len` 时直接上交 L2CAP，**无需修改任何 SDK 文件即可原生兼容 `0..183 B` 分片**。
   - [br_ctrl.c](./src/br_ctrl.c) 中 `HCI_ACL_MTU` 保持 `27`（仅约束 Host→Controller 发送方向分片）。
3. **审查发现的 P3 高 bitpool 静默丢包陷阱（[main.c](./src/main.c)）**：
   - `CONFIG_BT_BUF_ACL_RX_SIZE = 1021` 经扣除 12 B RTP 头后，AVDTP 回调 [sbc_stream_recv](./src/main.c) 合法的最大媒体负载为 **`1009 B`**，而当前 `PKT_MAX = 1000`！当 P3 测 `bitpool = 32`（Joint Stereo `77 B/帧`）时，音源可合法打包 `13` 帧 = `1 + 13 × 77 = 1002 B`（`<= 1009` 但 `> 1000`），会导致 `buf->len <= PKT_MAX` 静默丢弃整包且 `lost=0, qdrop=0`。方案中在 `NRF54L15_XXAA`（或统一）将 `PKT_MAX` 调至 **`1012`**（仅增加 `72 B` RAM）提前消除该隐患。

---

### 二、LMP 与特性协商方案（严格仅 `NRF54L15_XXAA` 开启）

1. **编译隔离宏**：
   - 在 [br_hw.h](./src/br_hw.h) 定义 `#if defined(NRF54L15_XXAA)` → `#define BR_FEAT_3SLOT 1`（否则 `0`），与 [audio_out.c](./src/audio_out.c) 既有板宏保持一致，确保 `nRF52840` 编译产物与行为 100% 保持 1-slot 不变。
2. **特性位声明（[local_feat_air](./src/br_ctrl.c)）**：
   - `BR_FEAT_3SLOT == 1` 时，`local_feat_air[0]` 增加 `0x01`（bit 0：`3-slot packets`），变为 `0x01 | 0x04 | 0x08 | 0x10`（`0x1D`）；bit 1（`5-slot packets`）及所有 EDR 2M/3M/3-slot EDR 位保持 `0`。
   - HCI `Read_Local_Features` / `Read_Local_Extended_Features` 与空口 `LMP_features_req/res` 均共享 `local_feat_air`，自动保持一致。
3. **`LMP_max_slot`（op 45）与 `LMP_max_slot_req`（op 46）合规处理（[lmp_rx](./src/br_ctrl.c)）**：
   - 注意当前 [br_ctrl.c](./src/br_ctrl.c) 对所有 `LMP_MAX_SLOT_REQ` 无条件回 `LMP_accepted`——一旦声明多时隙能力，若某主机先探测 `LMP_max_slot_req(5)` 将误放行 DH5（超出 255 B）。
   - 按 Core Spec Vol 2 Part C §4.1.8 修正：
     - `LMP_MAX_SLOT`（主机通知允许**我们发**的最大时隙数）：校验 `p[1] ∈ {1, 3, 5}`，记录 `lm.tx_max_slots = p[1]`；我们从机 TX 固定只发 1-slot（`NULL/POLL/DM1/DH1`），天然满足 `1 <= tx_max_slots`。
     - `LMP_MAX_SLOT_REQ`（主机请求允许**主机发给我们**的最大时隙数）：
       - 参数非 `{1, 3, 5}` 或长度不足 → 回 `LMP_not_accepted(tid, op, ERR_INVALID_LMP_PARAM /* 0x1E */)`；
       - `p[1] <= (BR_FEAT_3SLOT ? 3 : 1)` → 记录 `lm.rx_max_slots = p[1]` 并回 `LMP_accepted(tid, op)`；
       - `p[1] > (BR_FEAT_3SLOT ? 3 : 1)`（例如请求 `5`）→ 回 `LMP_not_accepted(tid, op, 0x20 /* Unsupported LMP Parameter Value */)`，引导主机回退请求 `3`。
     - 建链完成（[lm_try_complete](./src/br_ctrl.c)）且已知对端 `peer_feat[0] & 0x01` 支持 3-slot 时：若主机尚未发过 `LMP_max_slot_req(3)`，可主动发一条无需应答的 `LMP_max_slot(3)`（2 字节 PDU），确保 Windows / iPhone 均立即解锁 3-slot 下行包。

---

### 三、基带编解码、2 字节 Payload Header 与关键实现细节

1. **1-slot vs. 3-slot Payload Header 解析**：
   - `DM1 (3)` / `DH1 (4)`：1 字节头，`llid = p[0] & 3`，`len = p[0] >> 3`（上限 `17` / `27`）。
   - `DM3 (10)` / `DH3 (11)`：2 字节头（LSB first），`phdr = p[0] | (p[1] << 8)`，`llid = phdr & 3`，`len = (phdr >> 3) & 0x3ff`（上限 `121` / `183`），高 3 位 `phdr >> 13` 按规范接收端忽略；负载体起始于 `pl + 2`。
   - 逻辑信道校验：`llid == 0` 一律判无效；`llid == BR_LLID_LMP (3)` 按规范仅允许 `DM1` 且 `1 <= len <= 17`。
2. **代码审查发现的关键位偏移陷阱：DM3 在 `BCMATCH` 早期的 2 字节头解码**：
   - 现有 [conn_rx_early](./src/br_ll.c) 对 `DM1` 直接执行 `br_bits_copy(p0, 0, rxbuf, 82, 8)` 之所以碰巧成立，是因为缩短汉明码 `(15, 10)` 是系统码，前 10 bit（`82..91`）恰好原样包含 1 字节头（`0..7`），而 **`92..96` 是第 0 块的 5 个校验位**！
   - 对于 **2 字节头的 `DM3`**（16 bits），第 2 字节的高 6 位（即 `LENGTH[9:4]`）跨越到了第 1 个 FEC 块（`97..102`）！若直接 `br_bits_copy(..., 82, 16)` 会把第 0 块的 5 个校验位误读为长度！
   - **正解**：将初始 `BCC` 设为 **`112` bits**（`28 + 54 + 30`，即完整覆盖前 2 个 2/3 FEC 块，`t ≈ t_start + 165 µs`）：
     - `DM1` / `DM3`：调用 [br_fec23_get](./src/br_bb.c) 解码 `1` 或 `2` 个块再反白化（同时还给早期包头长度判断补上了 1-bit 纠错能力！）；
     - `DH1` / `DH3`：`br_bits_copy` 取 `8` 或 `16` bits 后反白化。
3. **长包白化、CRC16、2/3 FEC 与 AES-CCM `B1` 核查**：
   - [br_whiten](./src/br_bb.c)：`wh_tab` 存满两周期 `254` bits，内部按 24-bit 分块并对 `127` 取模回绕，天然支持任意长度（`1528+` bits）且支持任意起始偏移 `off = 18 + 8 * byte_off`。
   - [br_crc16](./src/br_bb.c) 与 [br_fec23_get](./src/br_bb.c)：均无单槽长度硬编码，按实际 `total_bits = 8 * (hdr_len + len + mic + 2)` 解码即可。
   - **AES-CCM `B1` 格式验证**：查验 [br_sec.c](./src/br_sec.c) 自检向量 `ccm_vecs[10..11]`（Core 5.4 Vol 2 Part G 规范多时隙样例，`len = 367 B`），多时隙包的 `B1` 同样屏蔽 `FLOW` 与 `LENGTH`，仅保留 `b1[2] = llid & 0x03`，现有 `B0 / B1` 构造无需改动即可直接用于 3-slot 包。

---

### 四、3-Slot 接收窗口、跳频与应答时序设计

1. **关键隐患排查：`STATLEN` 扩至 `208 B` 后，连接态必须全程启用 `BCMATCH`（含明文阶段与 `POLL/NULL`）**：
   - 原本 `RX_STATLEN = 48` 时，`PHYEND` 在 `t_start + 437 µs` 触发，早于 1-slot 应答截止 `580 µs`，故未加密时无需 `BCMATCH` 也能来得及回包。
   - 扩至 `RX_CONN_STATLEN = 208` 后，硬件 `PHYEND` 推迟至 **`t_start + 53 + 208 × 8 = 1717 µs`**！若 `POLL`、`NULL`、建链期未加密 LMP `DM1` 或重复 `DH1` 等待 `PHYEND`，将比 `625 µs` 晚 **1100+ µs** 导致建链和应答全面瘫痪！
   - **设计方案**：在 `BR_FEAT_3SLOT` 的 [conn_arm_rx](./src/br_ll.c) 中**无条件启用 `ADDRESS -> BCSTART` 与初始 `BCC = 112`**（`t ≈ t_start + 165 µs`）：
     - 若收到 `NULL` / `POLL` 或同步字尾/HEC 错或非本机 `AM_ADDR`：在 `165 µs` 立即转入 [conn_rx_done](./src/br_ll.c) 停机并预约 `625 µs` 应答（由于 `STATLEN = 208`，即便 `NULL/POLL` 在 `126 µs` 结束发射，射频仍继续采样 39 µs 底噪准时触发 `BCC = 112`）；
     - 若收到 `DM1/DH1/DM3/DH3`（无论是否加密、是否重传）：由负载头 `len` 算出精确包尾 `bcc_end = ((nb + 7) / 8) * 8 + 2`（若 `len == 0` 明文 `DH1` 总长 `106 <= 112` bits 则当场直接完成；若 `len > maxl` 非法则无需等满包或截断在 `RX_CONN_STATLEN`），到点立即收尾。
2. **跳频、时钟与窗口推进（主机发 3-slot 占 `k, k+1, k+2`，从机在 `k+3` 应答）**：
   - **接收频点与白化**：`k, k+1, k+2` 全程保持 `clk`（时隙 `k`）的同一频点 `br_hop_conn(&hop, clk)` 与同一白化初态 `br_wh_state_clk(clk)`。
   - **从机应答时刻与频点**：
     - 1-slot 包：`t_txen = t_start + 625 - TX_RAMP_US`，`rclk = (clk + 2) & 0x0fffffff`，应答信道 `tx_ch`（在 `conn_arm_rx` 预计算）；窗口推进 `conn_advance(4)`。
     - **3-slot 包（`h.type == BR_DM3 || h.type == BR_DH3`，含 CRC 错回 NAK 场景）**：
       - 应答在 `k+3`：**`t_txen = t_start + 1875 - TX_RAMP_US`**，`rclk = (clk + 6) & 0x0fffffff`；
       - 应答信道 `tx_ch3 = br_hop_conn(&hop, (clk + 6) & 0x0fffffff)` 在 `BCC = 112` 阶段趁空口接收顺手预计算（耗时 `~3 µs`，包尾零开销），同时将 `arm_sched` 看门狗推迟至 `t_start + 1800`，避免接收中途 [timer_isr](./src/br_ll.c) 每 `600 µs` 空转打断；
       - 同步基准仍用时隙 `k` 捕获的 `ll.c.t_ref = t_start; ll.c.clk_ref = clk;`，窗口推进 **`conn_advance(8)`**（下一主发监听槽为 `k+4 = clk + 8`，即 `t_start + 2500 µs`，从机 1-slot 应答在 `~2010..2300 µs` 结束后仍有 `200..490 µs` 充裕时间重装 RX，不会触发 `SKIP` 或污染 `miss`）。
   - **`resp max/avg` 统计口径**：将 `t_now - t_start` 归一化为相对于应答前最后时隙起点的耗时 `slot_resp = (t_now - t_start > (slots - 1) * 625) ? (t_now - t_start - (slots - 1) * 625) : 0`（无下溢风险，1-slot 与原口径完全一致，3-slot 同样以 `580 µs` 为硬截止线直观观察余量），并在调试统计中额外记录 `resp3_max`。

---

### 五、nRF54L15（128 MHz M33）软件 AES-CCM 流式分段时序预算

#### 1. 实机基准与一次性计算超时证明
根据 [p6_54l15_release_20261124.log](./handoff/p6_54l15_release_20261124.log) 实测：软件 AES 单块 `6.27 µs`，CCM 含循环开销约 **`6.85 µs / AES 块`**（`339 B` 47 块实测 `322 µs`，`17 B` 7 块实测 `49 µs`）。
- 3-slot 应答硬截止时刻：`t_deadline = t_start + 1875 - 40(TX_RAMP) - 5(guard) = t_start + 1830 µs`。
- 满载加密包尾到达时刻：
  - `DH3 (183 B + 4 B MIC)`：`t_rx_end = 53 + 1618 = 1671 µs`，**仅剩 `159 µs`**；而一次性解完 12 块 CCM（`27` 次 AES = `~185 µs`）+ CRC/拷贝/装填（`~45 µs`）共需 **`~230 µs > 159 µs`（超期 `71 µs`，必现 `late`）**！
  - `DM3 (121 B + 4 B MIC)`：`t_rx_end = 53 + 1650 = 1703 µs`，**仅剩 `127 µs`**；一次性解完 8 块 CCM（`19` 次 AES = `~130 µs`）+ FEC/CRC/装填（`~47 µs`）共需 **`~177 µs > 127 µs`（超期 `50 µs`）**！

#### 2. 多阶段 `BCMATCH` 流式解密设计（注意密文 CRC 顺序！）
> **关键规范约束**：BR 链路加密的 **CRC16 计算覆盖的是密文（`Payload Header || Ciphertext || MIC`）而非明文**！因此流式解密**绝不能**在 CRC 校验完成前原地覆盖 `rx_pl_buf` 里的密文，而是将解密明文输出到独立的静态缓冲 `rx_pt_buf[188]`，保留 `rx_pl_buf` 密文供包尾 `br_crc16` 校验，仅当 **CRC16 与 MIC 双重通过**后才提交 `ev_q` 并递增 `rx_ctr`。

在 [br_sec.h](./src/br_sec.h) / [br_sec.c](./src/br_sec.c) 新增轻量流式解密接口（不影响 52840 原有 `br_ccm_dec_prepare/finish`）：
- `br_ccm_dec_stream_init(ctx, params, len, &st)`：算 `B0 -> B1 -> y` 与 `S0`（3 次 AES，`~20 µs`）；
- `br_ccm_dec_stream_step(ctx, &st, ct_chunk, pt_chunk, nblocks)`：对已到齐的 `nblocks × 16 B` 密文逐块算 `S_i`、异或得明文并推进 `CBC-MAC y`（每块 2 次 AES，`4` 块 `64 B` 约 `55 µs`）；
- `br_ccm_dec_stream_pregen_tail(ctx, &st, tail_blocks)`：趁倒数第二阶段空闲窗口预先生成尾部剩余 `1..4` 块的密钥流 `tail_ks[0..3]`（每块 1 次 AES，`<= 26 µs`）；
- `br_ccm_dec_stream_final(ctx, &st, ct_tail, tail_len, pt_tail, mic4)`：包尾仅需异或现成 `tail_ks` 并做最后 `1..4` 块 `CBC-MAC` + `S0` 比对（**仅 `~7..28 µs`**！）。

**分段触发门限与防竞态保证**（确保每次重设 `BCC` 时距下一目标点至少留有 **`> 150 µs`** 空口余量，杜绝 `BCC` 写晚漏触发）：
- `len < 80 B`：包尾最早也在 `t <= 1130 µs`，距 `1830 µs` 留有 **`> 700 µs`** 富余，无需中间分段，Stage 0 直接预生成尾部密钥流并设 `bcc_end`；
- **`DM3`（`80 <= len <= 121 B`）**：仅设 **1 次**中间 `BCMATCH`（`64 B` 密文 = 第 53 个 FEC 块结束，`BCC = 880`，`t = 933 µs`），处理前 4 块 + 预生成尾部 `<= 4` 块密钥流（耗时 `~86 µs`，于 `1019 µs` 结束，早于包尾 `1703 µs` 达 `684 µs`）；
- **`DH3`（`80 <= len <= 183 B`）**：
  - `80 <= len < 152 B`：设 **1 次**中间 `BCMATCH`（`64 B`，`BCC = 616`，`t = 669 µs`），处理前 4 块 + 预生成尾部密钥流；
  - `152 <= len <= 183 B`：设 **2 次**中间 `BCMATCH`：`64 B`（`BCC = 616`，`t = 669 µs`）处理块 `1..4`，`128 B`（`BCC = 1128`，`t = 1181 µs`）处理块 `5..8` + 预生成最后 `<= 4` 块密钥流（于 `1263 µs` 结束，早于包尾 `>= 159..408 µs`）；
- 每次写 `nrf_radio_bcc_set()` 后附带时间戳与 `END` 事件双保险检查，防止极端中断延迟导致漏中断。

#### 3. 精确微秒预算汇总表（nRF54L15 128 MHz）

| 时序节点 / 耗时项 | 加密 `DH1 (27 B)` | 加密 `DM3 (121 B + MIC)` | 加密 `DH3 (183 B + MIC)` |
|---|---|---|---|
| `EVENTS_ADDRESS` | `53 µs` | `53 µs` | `53 µs` |
| **Stage 0 (`BCC=112`)** | `165 µs`（耗时 `~42 µs`） | `165 µs`（耗时 `~30 µs`） | `165 µs`（耗时 `~28 µs`） |
| **Stage 1a (`64 B`)** | — | `933 µs`（4 块 + 4 尾 `ks`，`~86 µs`） | `669 µs`（4 块，`~57 µs`） |
| **Stage 1b (`128 B`)** | — | — | `1181 µs`（4 块 + 4 尾 `ks`，`~82 µs`） |
| **包尾 `bcc_end` 到达** | `415 µs` | `1703 µs`（规范 `117 B` 为 `1639 µs`） | `1671 µs`（规范 `179 B` 为 `1639 µs`） |
| 包尾 `conn_rx_done`（尾段反白化/FEC + CRC16 + 尾段 CBC-MAC + 入队 + 预约 `TXEN`） | `~38 µs` | **`~60 µs`** | **`~64 µs`** |
| **`arm_txen` 完成时刻** | `~453 µs` | **`~1763 µs`**（槽内归一化 `513 µs`） | **`~1735 µs`**（槽内归一化 `485 µs`） |
| **硬截止 `t_deadline`** | `580 µs` | **`1830 µs`**（槽内归一化 `580 µs`） | **`1830 µs`**（槽内归一化 `580 µs`） |
| **硬实时安全余量** | **`+127 µs`** | **`+67 µs`**（`117 B` 时 **`+131 µs`**） | **`+95 µs`**（`179 B` 时 **`+127 µs`**） |

（注：每段 ISR 执行时长均控制在 `<= 86 µs`，远小于 I2S 5000 µs 双缓冲周期，不影响音频 DMA。）

---

### 六、分阶段实施与验证计划

#### 阶段 P1：切分支、代码实现、离线自检扩展与双板编译验证
1. 从 `a2dp-sink-nrf1m-sw-br` 切出新分支 `feat/nrf54l15-dm3-dh3`（严格只改 [a2dp_sink_nrf1M_sw_br](.) 目录内文件，零 SDK 改动）：
   - [br_hw.h](./src/br_hw.h)：新增 `BR_FEAT_3SLOT`（仅 `#if defined(NRF54L15_XXAA)` 为 `1`）；
   - [br_sec.h](./src/br_sec.h) / [br_sec.c](./src/br_sec.c)：实现流式 `br_ccm_dec_stream_*` API，并在 [br_sec_selftest](./src/br_sec.c) 中新增针对 `0 / 17 / 27 / 80 / 121 / 183 / 367 B` 的流式分段解密一致性校验、篡改拒绝校验及 `121 B / 183 B` 耗时基准打印；
   - [br_bb.h](./src/br_bb.h) / [br_bb.c](./src/br_bb.c)（或在 `br_ll.c` 自检辅助中）：新增基带回环自检 `br_bb_selftest()`，离线验证 2 字节负载头（`0..183 B`）、DM3 `121 B + 4 B MIC`（104 块 2/3 FEC 含单比特纠错）、DH3 `183 B + 4 B MIC` 白化 + CRC16 往返完全一致；
   - [br_ll.h](./src/br_ll.h) / [br_ll.c](./src/br_ll.c)：实现 `BR_FEAT_3SLOT` 下的 `RX_CONN_STATLEN=208`、全连接态 `BCC=112` 早期解析、DM3/DH3 流式 `BCMATCH`、3-slot `k+3 / clk+6 / conn_advance(8)` 应答调度，并将 [br_ll_stats](./src/br_ll.c) 中 `LLTYPES` 在 54L15 上扩展打印 `dm3=%u dh3=%u`；
   - [br_ctrl.c](./src/br_ctrl.c)：仅在 `BR_FEAT_3SLOT` 下开启 `local_feat_air[0] |= 0x01`，完善 `LMP_MAX_SLOT` / `LMP_MAX_SLOT_REQ` 校验与协商；
   - [main.c](./src/main.c)：将 `PKT_MAX` 提升至 `1012`（P1/P2 先保持 `max_bitpool = 14U` 做同码率 A/B 基线对照）。
2. 使用工具链 `4f5b6ad6dd` 分别执行 `nrf52840dk/nrf52840` 与 `nrf54l15dk/nrf54l15/cpuapp` 双目标 pristine 编译（含叠加 [debug_assert.conf](./handoff/debug_assert.conf) 验证），确认零警告、52840 零回归。

#### 阶段 P2：nRF54L15DK 实机收包与硬实时指标验证
1. **上板前硬件提醒**：断电将 TLV320DAC3100 换回 nRF54L15DK Rev2（`001057771714`）：`MCK=P1.07, SCK=P1.06, LRCK=P1.05, SDOUT=P1.04, SDA=P1.11, SCL=P1.12, RESET=P1.14`，接好后用 `nrfutil device list` 核实序列号与 VCOM0 端口（通常 `COM16`）。
2. 带 `--dev-id 001057771714 --erase-mode ranges` 烧录（初期叠加 [debug_assert.conf](./handoff/debug_assert.conf)），用 `python`（不加 `-I`）启动串口监控：
   - 核验开机 `SECSELFTEST failures=0`、`BBSELFTEST failures=0` 及实机 `CCM 121B / 183B` 耗时打印；
   - 删除主机旧配对后重新配对播放，确认 `LMRATE` 中 `LMP_max_slot` / `LMP_max_slot_req(3)` 协商成功，`LLTYPES` 出现持续增长的真实 `dh3` / `dm3` 计数，`late=0, micbad=0, ASSERT=0`，核查归一化 `resp max / avg` 余量。

#### 阶段 P3：Windows PC（48 kHz）与 iPhone（44.1 kHz + Apple Watch）长播与高 Bitpool 探索
1. 先在 `max_bitpool = 14` 下对比 Windows PC 与 iPhone（含多设备微网）长播表现，验证空口占空比显著下降、丢包消除；
2. 仅针对 `NRF54L15_XXAA` 分档提升 [main.c](./src/main.c) 中 `BT_A2DP_SBC_SINK_EP` 的 `max_bitpool`（`16 → 24 → 32`，视余量可测 `38`），在正常版（去掉 `debug_assert.conf`）下分别完成 Windows PC（48 kHz）与 iPhone（44.1 kHz）长时播放实测，选定兼顾音质与微网抗扰的最终 `max_bitpool`，最后同步更新 [BR_A2DP_实现总结.md](./BR_A2DP_实现总结.md)。
