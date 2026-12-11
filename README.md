# 4 通道共享单乘加单元（dot4_mac）

四个独立通道分时共享 **一个乘法器 + 一个累加器** 的定点点积引擎。每个通道有
自己的帧号（frame id）、输入队列、结果队列、饱和标志与状态计数器。取消请求
只撤销 **未确认** 的帧；已经产出结果的帧不会被撤销，结果保持可读。任一通道
输出阻塞时不会全局停顿 MAC。

本目录中的 RTL、测试平台、综合脚本与断言均已在本机实际运行通过；Windows
`.cmd` 脚本已按同样的流程编写，但本环境无法执行（见“未验证事项”）。

---

## 1. 目录结构

```
rtl/dot4_mac.v            顶层：4 通道切片、轮询仲裁、单乘法器/单加法器数据通路
rtl/d4_chan.v             单通道切片：输入 FIFO、结果 FIFO、帧状态、取消引擎、计数器
tb/dot4_mac_tb.v          自检测试平台（RTL 级，独立整数参考模型）
tb/gl/dot4_mac_gl_tb.v    门级自检测试平台（实例化综合后的扁平网表）
tb/dot4_mac.vcd           仿真波形（运行后生成）
sim/run_sim.sh            Linux：编译并运行 RTL 测试
sim/run_synth.sh          Linux：综合 + 结构断言
sim/run_gl.sh             Linux：门级仿真
sim/run_sim.cmd           Windows：编译并运行 RTL 测试
sim/run_synth.cmd         Windows：综合 + 结构断言
sim/run_gl.cmd            Windows：门级仿真
syn/synth.ys              yosys 综合流程与断言脚本
syn/dot4_mac_generic.v     综合生成的通用门级网表
syn/dot4_mac_stat.txt      单元统计
syn/synth.log              综合日志
sim/sim.log / sim/gl.log   仿真日志
```

## 2. 接口与协议

顶层参数（`rtl/dot4_mac.v`）：

| 参数 | 默认 | 说明 |
|------|------|------|
| `NCH` | 4 | 通道数 |
| `IN_W` | 16 | 输入分量位宽（有符号） |
| `OUT_W` | 40 | 结果位宽（有符号，含饱和边界） |
| `FRAME_W` | 8 | 帧号位宽 |
| `CNT_W` | 12 | 帧计数器位宽（自然回绕） |
| `Q_DEPTH` | 8 | 每通道输入项缓存深度（取消扫描要求为 8） |
| `R_DEPTH` | 2 | 每通道结果缓存深度 |

每通道端口（向量端口按通道拼接）：

- 输入：`in_valid / in_ready / in_a / in_b / in_frame / in_last`
- 结果：`out_ready / out_valid / out_data / out_frame / out_sat`
- 取消：`cancel`（单周期脉冲）+ `cancel_frame`，应答 `cancel_ack`、
  `cancel_ignored`
- 状态：`completed_cnt`、`cancelled_cnt`、`sat_sticky`

数据项 `{a, b, frame, last}`：同一帧的项必须 **按序、连续** 呈现，最后一项
`last=1`。结果 = `sum(a*b)`，按 `OUT_W` 有符号饱和；饱和时 `out_sat=1`，
且该通道 `sat_sticky` 置位。`in_valid & in_ready` 表示一项被接受；
`out_valid & out_ready` 表示一个结果被读出。

约束：在飞行的帧号在同一通道内唯一；`OUT_W >= 2*IN_W + log2(单帧最大项数)`。

## 3. 取消语义

- 帧处于 **未确认** 状态：正在累加（累加器开放），或仍有项排在输入队列中。
- 帧的 **确认点**：最后一项被累加、结果写入结果 FIFO 的那一拍。
- 取消命中未确认帧：丢弃其累加器贡献、丢弃队列中该帧的所有项（不经过
  MAC），不产生结果；丢弃完该帧最后一项时 `cancel_ack` 脉冲一拍，
  `cancelled_cnt` 加一。
- 取消命中已确认帧 / 不存在的帧 / 撤销排空期间的第二次取消：
  `cancel_ignored` 脉冲，无副作用，已完成的结果继续可读。
- 取消在同一拍优先于取数：若被撤销帧的项正好在队首，它被丢弃而不是被
  累加，因此不会产生“撤销前恰好完成”的结果。
- 生产者必须把被撤销帧的剩余项（直到 `last`）继续送入；DUT 逐项丢弃，
  不会提前结束撤销。

## 4. 仲裁与“无全局停顿”

- 轮询（round-robin）仲裁，每拍最多消费一项；无背压时每拍接受一项。
- 通道的 `in_ready` 只取决于自己的输入队列；结果 FIFO 满时只拦住该通道
  的帧尾项（帧中间项仍可继续累加），不会让其他通道停摆。
- 正在丢弃撤销帧的通道标记 `flush_busy`，只把自己排除在仲裁之外。
- 结果 FIFO 每通道独立，未被读出的结果只占住本通道。

## 5. 测试清单与实测结果

`tb/dot4_mac_tb.v` 用与 DUT 无关的 64 位整数参考模型逐帧计算期望值，逐拍
检查结果握手，并单独统计健康通道的接受/吞吐。

| 测试 | 内容 | 实测 |
|------|------|------|
| T1 | 四通道短帧交错，且安排某通道帧尾紧邻另一通道帧首 | 每通道 4 次取数，跨通道相邻取数 15 对（断言 > 0） |
| T2 | 上/下饱和：`32767*32767*32`、`-32768*32767*32` | 饱和结果与标志正确；精确边界 `8191*1024`、`-8192*1024` 不误判；饱和后小帧无残留 |
| T3 | 撤销未确认帧（队首整帧、帧中），撤销已确认帧 | 已读出结果保留；`cancelled_cnt`/ack 与忽略计数正确 |
| T3b | 帧尾已被消费后再撤销（帧仍开放） | 无结果产生，后续帧正常 |
| T4 | 通道 0 输出停住，健康通道 1/2/3 继续 | 18 项在 **24 拍** 完成（上限 30）；`in_ready[0]=0`，`in_ready[1]=1`；通道 0 仅被接受 12 项 |
| T5 | 最短帧（每帧 1 项）连续发送 | 96 项、96 结果，共 **98 拍**（上限 110，即约每拍 1 项） |
| T6 | 交错长帧 + 帧尾后的短帧 | 取数 96/100/100/100，四通道均被服务 |
| T7 | 随机流量、停顿、背压、饱和（种子 12345，1200 拍） | 314 帧 / 314 结果；饱和结果 48/47/53/48 |
| T8 | 随机撤销“正在接受中”的帧（种子 999，1500 拍） | 撤销 25/22/17/23 次，全部应答、无误忽略 |

汇总：**`PASS: 1009 checks, 0 errors`**（`sim/sim.log`）。

门级测试 `tb/gl/dot4_mac_gl_tb.v` 实例化综合网表，同样的独立参考模型：
随机交错流量与输出停顿，外加三个确定性取消用例（开放帧、队列内帧、已确认
帧）。汇总：**`GL PASS: 278 checks, 0 errors`**（`sim/gl.log`）。

## 6. 综合与结构断言

`syn/synth.ys` 是工艺无关的 yosys 流程，断言：

1. 粗映射前后 RTL 中恰有 **1 个 `$mul`**（防止地址运算/结果分发被推断成
   额外乘法器）；
2. ALUMACC 之后整个设计恰有 **1 个 `$macc`**（乘法器与加法器合并为一个
   乘加单元）；
3. 层次中 **无 `$dlatch` / `$latch`**（无锁存器）；
4. `check` 无未驱动/多驱动网络；最终不残留组合逻辑环。

实测（Yosys 0.23）：`Found and reported 0 problems`，无组合环，无锁存器；
网表共 **10072** 个单元（其中 `$_DFFE_PP_` 1704、`$_SDFFE_PN0P_` 394 等），
`syn/dot4_mac_stat.txt` 记录完整统计。

## 7. 运行命令

### Windows（CMD，在项目根目录执行）

```cmd
sim\run_sim.cmd       :: 编译 + 运行 RTL 自检，输出 PASS 时返回 0
sim\run_synth.cmd     :: 综合 + 结构断言，输出统计
sim\run_gl.cmd        :: 门级仿真（需先成功综合）
```

前置条件：`iverilog` / `vvp`、`yosys` 在 `PATH` 中。门级脚本需要 yosys 的
`simcells.v`（`run_gl.cmd` 默认从当前目录查找该文件，可用
`set SIMCELLS=<路径>` 指定）。脚本在工具缺失时返回 3，并明确打印
“... NOT verified on this machine”。

### Linux / 本环境实际执行的命令

```bash
bash sim/run_sim.sh      # PASS: 1009 checks, 0 errors
bash sim/run_synth.sh    # SYNTHESIS OK (no latches, one multiplier)
bash sim/run_gl.sh       # GL PASS: 278 checks, 0 errors
```

## 8. 未验证事项与环境说明

- **Windows 原生执行未验证**：本机为 Linux/WSL2 环境，按用户约束未调用
  Windows、未安装任何工具；`sim\run_sim.cmd`、`sim\run_synth.cmd`、
  `sim\run_gl.cmd` 与 Linux 脚本流程一致，但未在 Windows 上实际运行。
- **工具版本**：Icarus Verilog 11.0、Yosys 0.23、Python 3.11.2（流程脚本为
  bash/CMD，未依赖 Python）。本机没有 Verilator，也没有商业仿真器/综合器；
  因此未做 Verilator lint、未做商业工具的综合与时序/面积评估。
- **门级仿真**使用 yosys 通用单元模型（`simcells.v`），不是工艺库时序仿真；
  未做 STA、未做 FPGA 厂商流程映射。
- **无锁存器**由 yosys 结构断言保证；未做其他综合器的交叉验证。
- 约束遵守：仅使用本机已有工具，缺失项已注明，未临时安装，未调用 Docker
  或 WSL。

## 9. 设计取舍与已知限制

- 取消检测扫描固定 8 个队列项，因此 `Q_DEPTH` 必须为 8（RTL 注释已注明）。
  如需其他深度，需要同步修改扫描逻辑。
- 帧号在同一通道内必须在飞行期间唯一；帧号复用会导致取消/结果标签歧义。
- 被撤销帧的生产者必须继续送入直到 `last`，否则该通道的撤销状态无法结束。
- 每通道结果队列深度为 2；深队列会线性增加寄存器与选择逻辑。
