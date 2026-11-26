# 交接提示词：a2dp_sink 移植到 nRF54L15DK（接续 P2 / P5 / P6）

> **给同事的使用说明**
> 把下面 `=====` 分隔线之间的全部内容，作为第一条消息粘贴给你的 AI 编程工具（Cursor、Copilot、Codex 等都可以）。
> 工具需要能读写本机文件、在本机运行命令。
> 本文件、`PORT_nRF54L15_PLAN.md` 和 `handoff/` 目录都在 sample 目录里，AI 可以直接读取。
> 凡是需要动手的步骤（换线、在 Windows 上配对和播放、听声音），AI 都会停下来请你操作。
> 交接日期：2026-11-10。前一阶段的工作由另一位同事和另一个 AI 工具完成。

=====

## 你的角色和目标

你是一名顶级的嵌入式工程师，还是一名 Nordic 顶级产品专家和顶级的经典蓝牙音频专家，正在接手一个进行到一半的移植任务。这个任务是：让一个**纯软件实现的经典蓝牙（BR/EDR）A2DP 接收端** sample，在 **nRF52840DK** 和 **nRF54L15DK** 上用**同一份源码**都能运行。

这个 sample 不用任何蓝牙控制器芯片或协议栈库，基带、链路控制和链路管理都是自己用裸 RADIO 外设（Nordic 专有 1 Mbit 模式）实现的，上面接的是 Zephyr 的经典蓝牙主机协议栈。音频经 SBC 解码后，通过 I2S 送到外接的 TLV320DAC3100 codec。

前面的阶段已经全部完成：在 52840 上做了重构、两块板都能编译、54L15 能被 PC 发现、54L15 配对加密并接收 A2DP 都已通过。**还剩下三件事：P2（54L15 出声）、P5（54L15 全链路长时间播放）、P6（回归收尾）。**

## 第一步：先读这些文件，再动手

sample 目录：`C:\ncs\classic\zephyr\samples\bluetooth\classic\a2dp_sink_nrf52840`（下文简称 `<APP>`）。

1. `<APP>\PORT_nRF54L15_PLAN.md`：完整的移植计划，**以它为准**。重点读第 0、3.5、4.2、6、10、11 节，其中第 11 节是实施记录。
2. `<APP>\src\br_hw.h`：两种芯片的所有差异都集中在这个文件里，包括 TIMER 实例、中断号、END 与 PHYEND 的区别、时序常数。
3. `<APP>\src\audio_out.c`：I2S 和 codec 驱动。注意开头的 `I2S_REG / I2S_MCK_SETUP / CODEC_PLL_R` 宏。
4. `<APP>\boards\`：两块板各自的 `.overlay` 和 `.conf` 文件。
5. `<APP>\handoff\`：调试配置、重构前的基线固件、两份播放成功的会话日志、串口抓取脚本。

读完后，先用几句话向同事复述你理解的当前状态和下一步，**得到确认后再开始**。

## 当前状态（2026-11-10 收工时）

| 阶段 | 状态 | 要点 |
|---|---|---|
| P0：在 52840 上重构 | ✅ | 改用 nrfx HAL、`nrfx_gppi`、按基频推算 TIMER 预分频、时钟改走 onoff API。指标与基线一致 |
| P1：两块板都能编译 | ✅ | 54L15 上没有拉入 MPSL 和 SoftDevice Controller |
| P3：PC 能发现 54L15 | ✅ | 没有改动任何时序常数 |
| P4：54L15 配对、加密、A2DP | ✅ | 播放 54 秒、2537 个包、lost 0、134 kbps、`late` 0、`micbad` 0 |
| **P2：54L15 出声** | ⏳ **下一步** | 需要先把 codec 换到 54L15DK |
| **P5：54L15 全链路** | ⏳ | |
| **P6：回归收尾** | ⏳ | |

**两块板上目前烧的固件：**
- nRF52840DK：P1 之后的**正常版**固件。codec 当前接在这块板上（如果同事已经拆了线，就不在了）。
- nRF54L15DK：**带内核断言的调试版**（`CONFIG_ASSERT` 和 `CONFIG_SPIN_VALIDATE`）。这是有意保留的，P2 和 P5 期间继续用它，到 P6 再换回正常版。

**源码不在 git 版本控制下。** 修改前请先备份要改的文件。重构前的 `br_ll.c` 备份在 `src\br_ll.c.p0bak`。

## 硬件

| | nRF52840DK | nRF54L15DK |
|---|---|---|
| J-Link 序列号 | `1050284305` | `1057741787` |
| 板卡 / 芯片 | PCA10056 | PCA10156 v0.9.1，芯片 QFAA-B00，即 **Revision 1** |
| 控制台 | **COM3**（uart0） | **COM5**（uart30，见下方说明） |
| 构建目标 | `nrf52840dk/nrf52840` | `nrf54l15dk/nrf54l15/cpuapp`（**不要**加 `/ns`） |
| BD_ADDR | `A1:B2:47:3A:2B:1C` | `A1:B2:47:3A:2B:54` |
| 蓝牙名称 | `nRF52840 经典蓝牙音箱` | `nRF54L15 经典蓝牙音箱` |

- COM 口编号是本机当前的枚举结果，插拔后可能会变。以 `nrfutil device list` 的输出为准：每块板列出两个 VCOM，52840 用第 0 个，54L15 用第 0 个（因为 console 改到了 uart30）。
- **只有一块 codec 板**（TLV320DAC3100），通过杜邦线连接。
- 音源是**本机的 Windows PC**，不是手机。

**54L15DK 的 codec 接线**（与已经验证过的 `nrf/samples/bluetooth/bap_broadcast_sink` 完全一致）：

| 信号 | nRF54L15DK | 对照：nRF52840DK |
|---|---|---|
| I2S MCK | P1.07 | P1.04 |
| I2S SCK（BCLK） | P1.06 | P1.03 |
| I2S LRCK（WCLK） | P1.05 | P1.02 |
| I2S SDOUT → codec DIN | P1.04 | P1.01 |
| I2C SDA | P1.11 | P0.26 |
| I2C SCL | P1.12 | P0.27 |
| codec RESET | P1.14（led3） | P0.16（led3） |

54L15 上的 I2S20 只能使用 P1 端口，所以占用了 uart20 默认的 P1.04–P1.07。因此 overlay 里**禁用了 uart20，console 改走 uart30**。这一点已经实测，COM5 上能看到日志。

**供电和电平要和跑 bap_broadcast_sink 时完全一样**，包括 Board Configurator 里的 VDD 设置。54L15DK 的 GPIO 电压是可配置的，codec 板的 IO 电平必须与之匹配。换线前先给两块板断电。

## 环境

- Windows 11，NCS **v3.4.1**，NCS 工作区根目录 `C:\ncs\classic`（也就是 west topdir），使用 sysbuild。
- 工具链：`C:\ncs\toolchains\4f5b6ad6dd`。nrfutil 版本 8.2.1，已在 PATH 中。
- `west`、`cmake`、`ninja` **必须在工具链环境里运行**：`nrfutil sdk-manager toolchain launch --ncs-version=v3.4.1 --chdir C:/ncs/classic -- <命令>`
- 工具链自带的 Python 已经装好 pyserial：`C:/ncs/toolchains/4f5b6ad6dd/opt/bin/python.exe`。本机**没有** `uv`。
- 构建目录：52840 用 `<APP>\build`，54L15 用 `<APP>\build_nrf54l15`。

### 构建

```bash
# 52840（正常版；只改了 .c 文件时用增量构建，改了 overlay、conf 或 prj.conf 时加 -p 做 pristine 构建）
nrfutil sdk-manager toolchain launch --ncs-version=v3.4.1 --chdir C:/ncs/classic -- west build -d C:/ncs/classic/zephyr/samples/bluetooth/classic/a2dp_sink_nrf52840/build

# 54L15（调试版）。第一次必须 pristine，并传入 handoff 里的调试配置
nrfutil sdk-manager toolchain launch --ncs-version=v3.4.1 --chdir C:/ncs/classic -- west build -p -b nrf54l15dk/nrf54l15/cpuapp -d C:/ncs/classic/zephyr/samples/bluetooth/classic/a2dp_sink_nrf52840/build_nrf54l15 C:/ncs/classic/zephyr/samples/bluetooth/classic/a2dp_sink_nrf52840 -- -DEXTRA_CONF_FILE=C:/ncs/classic/zephyr/samples/bluetooth/classic/a2dp_sink_nrf52840/handoff/debug_assert.conf

# 54L15（P6 用的正常版）：pristine 构建，不传 EXTRA_CONF_FILE
nrfutil sdk-manager toolchain launch --ncs-version=v3.4.1 --chdir C:/ncs/classic -- west build -p -b nrf54l15dk/nrf54l15/cpuapp -d C:/ncs/classic/zephyr/samples/bluetooth/classic/a2dp_sink_nrf52840/build_nrf54l15 C:/ncs/classic/zephyr/samples/bluetooth/classic/a2dp_sink_nrf52840
```

> ⚠️ **54L15 的第一次构建必须是 pristine（`-p`）。** `build_nrf54l15` 的 CMake 缓存里，`EXTRA_CONF_FILE` 指向前一个工具的临时目录，那个目录已经不存在了。直接做增量构建会报找不到文件。

构建输出很长，请重定向到文件，只查看结尾或 `error:` / `FAILED` 行。

### 烧录（只擦除固件覆盖的区段）

```bash
nrfutil sdk-manager toolchain launch --ncs-version=v3.4.1 --chdir C:/ncs/classic -- west flash --no-rebuild -d <构建目录> --dev-id <J-Link 序列号> --erase-mode ranges
```

**必须同时带上 `--dev-id` 和 `--erase-mode ranges`。** 以下操作**一律先征得同事同意**：`--erase-mode all`、`--recover`、`nrfutil device recover`、任何修改保护设置的操作。注意 nRF54L 的 UICR 只能写一次。

### 读日志

```bash
C:/ncs/toolchains/4f5b6ad6dd/opt/bin/python.exe -I <APP>/handoff/uart_capture.py --port COM5 --seconds 60 --out <APP>/handoff/p2.log
```

- 启动日志每次复位只打印一遍，所以要**先启动抓取，再复位或烧录**。可以把抓取放到后台运行，然后执行 `nrfutil device reset --serial-number <序列号>`。
- 一个 COM 口同一时间只能被一个程序占用。
- 板子断电再上电后，必须重新打开串口，否则读不到任何数据：DK 的 VCOM 要等终端重新拉一次 DTR 才会输出。

## 下一步任务

### P2：54L15 出声（先请同事把 codec 换到 54L15DK）

1. 请同事断电，按上面的接线表把 codec 换到 54L15DK，供电方式与 bap 相同，然后上电。
2. 按上文做 54L15 的**调试版 pristine 构建**，然后烧录到 `1057741787`。烧录前先开始抓取 COM5。
3. **验收标准（启动日志）：**
   - **没有**出现 `codec write ... failed` 或 `codec setup failed`。没接 codec 时会出现约 30 行这类错误，启动也会变慢约 25 秒。
   - 寄存器 0x05 的写入值是 `0x11` / `0x91`（即 P=1、R=1）。它只在写入失败时才会打印；如果想确认，可以临时加一行打印。
   - **同事能听到开机的两声提示音**（每声 150 ms、1 kHz），并且音高正常。音高不对，说明 PLLCLK 算错了，见计划 §3.5。
   - `audio: codec rate error ... (D trim ...)` 这几行在收敛。
   - `br_ll: TIMER10 base 32000000 Hz prescaler 5`、`BD_ADDR A1:B2:47:3A:2B:54`、`54L id=1c rev=01`、`BR/EDR set connectable and discoverable done`。
   - **没有任何** `ASSERTION FAIL` 或 `FAULT`。
4. **48 kHz 和 44.1 kHz 都要测。** codec 的 PLL 有两条独立分支（`codec_setup()` 里的 `NDAC=7/D=0x0EB0` 和 `NDAC=8/D=0x1930`）。参考实现 bap_broadcast_sink 只验证过 48 kHz，**44.1 kHz 在 54L15 上从来没有测过**。
   - 之前的记录显示，Windows 作为音源时协商的是 48 kHz，iPhone 是 44.1 kHz（每包 12 帧）。要测 44.1 kHz，最可靠的办法是请同事用 iPhone 当音源。也可以改 Windows 声音设备的默认格式，但这个方法未经验证。
   - 判断依据是日志里的 `stream configured: <fs> Hz` 和同事听到的声音。
5. **伺服环（servo）要专门看一下。** 52840 上 `k_cycle_get_32()` 的时基是 32768 Hz 的 RTC，54L15 上是 1 MHz 的 GRTC（`SYS_CLOCK_HW_CYCLES_PER_SEC=1000000`）。公式本身随时基自适应，但收敛速度、`audio idle ... rate error` 的抖动幅度可能和 52840 不一样，增益系数在 `audio_out.c` 的 `audio_out_servo()` 里。另外，`audio_out_init()` 里的注释说 4 MHz MCLK 低于 codec 推荐的 10–20 MHz；54L15 用的是 16 MHz，正好在推荐范围内，PLL 误差可能会更小。

### P5：54L15 全链路播放

1. 请同事在 Windows 里**删除**旧的 "nRF54L15 经典蓝牙音箱" 记录，重新配对，然后播放音乐**至少 10 分钟**。
2. 与基线对比。基线日志在 `handoff\log_52840_p0_playback.txt` 和 `handoff\log_54l15_p4_playback.txt`：

| 指标 | 基线 | 判定标准 |
|---|---|---|
| `A2DP: ... kbps` | ~134 | ≈134 |
| `A2DP: ... lost` | 0 | 0；长时间播放时偶有几十个可以接受（见下文已知问题） |
| `LLSTAT late` | 0 | **必须为 0** |
| `LLSTAT micbad` | 0 | **必须为 0** |
| `LLSTAT resp max` | 52840 为 571 µs，54L15 为 533 µs | 不超过 ~570 µs |
| 播放时的 `CHMISS%` | ~16% | ≈16% |
| `audio: underruns` | 0 | 0 |
| `audio: fill` | 52840 为 ~4200–5800（满量程 9600） | 保持稳定，不要持续下降 |
| `decerr` | 0 | 0 |
| 断连 | 无 | 10 分钟内不断连 |

### P6：回归和收尾

1. 把 codec 换回 52840DK（同事操作），重新构建并烧录 52840，再做一次长时间播放，验证没有回归。
2. 54L15 改为**正常版** pristine 构建，然后再做一次 P5。
3. 可选：54L15 的 `RX_GUARD_US` 现在是 40（在 `br_hw.h` 里），可以尝试收紧到 25，前提是 `late`、`miss` 不变差。
4. **修复 52840 上 codec 的 PLL 配置**（见已知的坑第 7 条和计划第 11 节）：改为 R=1、J=21/22、D=5040/5792，同时修正 servo 公式里写死的 J=5，然后做 ≥ 1 小时的长时间测试。
5. 可选（同事已同意在 P6 再做）：把目录从 `a2dp_sink_nrf52840` 改成一个中性的名字。注意：目录名、`CMakeLists.txt` 里的 `project()` 名、sysbuild 的 domain 名、`BR_A2DP_实现总结.md` 里的路径要一起改，改完要 pristine 构建。
6. 更新文档：在 `PORT_nRF54L15_PLAN.md` 第 11 节追加 P2、P5、P6 的结果，在 `BR_A2DP_实现总结.md` 补上对 54L15 的支持。
7. 清理：删除 `src\br_ll.c.p0bak`，或者至少确认它没有被编译进去（`CMakeLists.txt` 用 `src/*.c` 收集源文件，`.p0bak` 不会被包含，但不要把它改名成 `.c`）。

## 已知的坑（务必阅读）

1. **Windows 在刷完固件后的第一次配对经常无效**。表现为 `stream started`，之后 `A2DP: 0 pkts ... (0 kbps)`，`LLTYPES` 里只有 null 和 poll，没有 dh1。先请同事**在 Windows 里删除设备，再重新配对**。还不行的话，请同事重启 Windows。**不要**擅自开关 PC 的蓝牙，上面连着 BLE 鼠标。确认这两步都无效之后，才去怀疑固件回归。做 A/B 对比时，可以把重构前的固件 `handoff\baseline_52840_pre_refactor.hex` 烧回 52840 试一次：`nrfutil device program --firmware <该 hex> --serial-number 1050284305 --options chip_erase_mode=ERASE_RANGES_TOUCHED_BY_FIRMWARE`。**一定要带上 `chip_erase_mode`**，省略时默认是 `ERASE_ALL`，会全片擦除。
2. **中断安全**：52840 上能在中断里调用的函数，在 54L15 上未必可以。已经实际踩过的一个：`sys_rand32_get()`。54L15 的熵源是 PSA/CRACEN，内部要拿 `k_mutex`；在 RADIO 中断里调用它，会悄悄破坏内核超时链表，过一会儿才在 `sys_clock_announce` 里报 MPU FAULT（`MMFAR 0x0`）。已经改为在中断里使用 xorshift32（见 `br_ll.c` 的 `isr_rand32()`）。**凡是要在 `radio_isr()` 或 `timer_isr()` 的调用路径上新增内核或驱动调用，都要先确认它在 54L15 上是中断安全的。** 如果遇到只在 54L15 上出现、地址又指向内核超时或 dlist 代码的崩溃，第一步就是打开 `handoff\debug_assert.conf`。
3. **两块板必须使用不同的 BD_ADDR**。Windows 按地址合并设备，地址相同时会把两块板当成一台。现在按芯片在 `br_ctrl.c` 的 `DEV_LAP` 里区分。
4. **`prj.conf` 和 `boards\*.conf` 必须是不带 BOM 的 UTF-8**，因为设备名里有中文。PowerShell 5.1 的 `Set-Content -Encoding UTF8` 会加上 BOM，导致 Kconfig 解析出错。
5. **52840 的设备名不要改**：`nRF52840 经典蓝牙音箱`。同事在 PC 上的测试脚本靠名字里的 "nRF52840" 找音频端点。
6. **54L15 没接 codec 时启动很慢**（约 25 秒，I2C 逐条超时），但蓝牙仍然会起来，这是设计行为。
7. **52840 上 codec 的 PLL 会失锁（52840 的既有问题，不是移植引入的）**：空闲约 14 分钟后，`audio idle ... blocks=` 停止增长，示波器上 MCLK 还在、WCLK 消失。根因是 52840 的 codec 配置违反了 TLV320DAC3100 手册（SLAS671C 6.3.11.1）的规定：D≠0 时必须 R=1，而当前用的是 R=4。修复方案和验收标准见 `PORT_nRF54L15_PLAN.md` 第 11 节末尾"52840 上 codec 失锁"，**请在 P6 实施**。54L15 的配置（16 MHz、R=1）是合规的，不受影响；但 P5 做长时间播放时，仍要留意 `blocks` 是否一直在增长。
8. **已知的老问题，不是本次移植引入的**：长时间播放时偶尔出现几十个包的 `lost`，同时链路层指标正常。之前怀疑是没有处理 `LMP_SET_AFH`（`br_ctrl.c` 里 `case LMP_SET_AFH: break`）。这不是本次任务的范围，记录下来即可。
9. 开发板 VCOM 的 DTR：串口打开后没有任何输出时，先确认 DTR 已经拉起，再确认端口选对了。

## 工作方式

- 每完成一个阶段，向同事汇报：做了什么、日志里的哪几行证明它通过、与基线的对比表。没通过的就如实说明，并附上日志原文。
- 修改代码时，跟随现有的代码风格（Zephyr 风格：tab 缩进，注释用英文）。修改前先备份。
- 需要同事动手的事情（换线、配对、播放、听声音、iPhone 操作），说清楚具体步骤后停下来等待，不要假定已经完成。
- 不要升级 NCS 版本，不要更换板目标，不要使用 `/ns` 变体。
- 遇到不确定的地方，先问同事，不要猜。

=====
