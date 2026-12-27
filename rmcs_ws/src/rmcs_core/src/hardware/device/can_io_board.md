# CanIoBoard V2 组件接入说明

`CanIoBoard` 是通用 CAN IO 扩展板（STM32F103C6T6）的上位机设备驱动，定位与 `DjiMotor` 同级：放在 `hardware/device/` 下，封装协议、配置事务、心跳、重连和引脚分配。业务代码只读写 RMCS 黑板接口，不需要了解 CAN 帧格式。不要把镖架任务流程写进这个类。

本文对应 **V2.0 协议**：

- Classic CAN 2.0A，11 位标准数据帧，1 Mbps，DLC=8，小端。
- 默认节点 `node_id=0`，CAN ID 为 `0x400 + 16*node_id + offset`（`0x400..0x40F`），支持 `node_id` 0..15。
- 它**不是**早期 `0x301/0x302` 的 V1 协议；V1 测试代码与旧版接线速查 PDF 仅供历史追溯。
- **协议与接线唯一依据是下位机固件仓库的 `README.md`（`CanIoBoard V2 · STM32F103C6T6 通用 CAN 下位机`，2026-12-24 版）**。本文是上位机侧接入摘要，两者有出入时以固件 README 为准。

## 1. 物理链路与实例所有权

扩展板通过 CAN 总线通信。台架联调时，电脑 USB 接 DJI C 板，C 板 CAN1/CAN2 接扩展板 `CN1`（1=CAN_L，2=CAN_H）。正式装车时，扩展板挂在哪块主控板的哪一路 CAN 上，就由哪个硬件组件持有它：

1. **一块物理扩展板只创建一个 `CanIoBoard` 实例**，`node_id` 与该板一致。
2. 宿主板卡的 CAN 接收回调里，**先过滤物理总线，并排除扩展帧和远程帧**，再把标准数据帧交给 `store_status()`：

   ```cpp
   void can_receive_callback(const Spec::Can& can, const View::Can& data) override {
       if (can != Spec::kCans.kCan1 || data.is_extended_can_id || data.is_remote_transmission)
           return;
       io_board_->store_status(data.can_id, data.can_data);
   }
   ```

   `store_status()` 自己只按 ID 区间和 8 字节长度过滤，看不到总线号和帧标志，所以总线/标准数据帧过滤必须由宿主完成。不属于本节点的帧可继续交给其他电机设备处理。

3. **线程约束**：`store_status()` 可以在 CAN 接收线程调用（内部使用无锁队列/原子量）；其他所有方法，包括 `request_*`、`update_status`、`step_tx`、`pwm_write`、`release_pin` 和弹队列，都只在 Executor 线程调用。
4. 宿主主组件在 `update()` 调 `io_board_->update_status()`；伴生 `command` 组件在 `update()` 调 `step_tx()`，把回调收到的 `(can_id, bytes)` 立即交给该总线的 builder。

## 2. 为什么必须使用分离的 status / command 组件

业务组件既要读扩展板的 DI/ADC，又要写它的 DO/PWM。如果把状态和命令接口都注册在同一个组件上，执行器依赖图会变成：

```text
硬件组件 ──DI──> 业务组件 ──PWM/DO──> 硬件组件   （Circular dependency）
```

因此构造函数要求两个不同组件，并给命令组件加了一个对 `<prefix>/ready` 的只读依赖来固定执行顺序：

```text
宿主状态组件 update()（io_board->update_status()）
    → 业务组件 update()（读 DI/ADC，写 DO/PWM 目标）
    → 命令 partner update()（io_board->step_tx()，本周期命令当周期发出）
```

`request_*` 返回 `false` 或抛出异常（预注册名称非法/重复时）代表配置不被接受。端口只能在组件构造阶段注册；**运行时不要注册新端口或改名**，只调用不带名称的 `request_*` 做引脚功能切换。重配会中断当前输出并递增配置版本 `ver`。

## 3. 最小接入示例

按现有 `DartNewLauncher` 的结构（外层 `Component + Node` 管主循环，内部结构体持有 librmcs 板卡，另有 `Command` partner 组件）：

① 在持有板卡和 `CanIoBoard` 的设备结构体里，按声明顺序先放命令组件再构造驱动（构造时传入 `status=*this`、`command=command_partner`）：

```cpp
using Board = device::CanIoBoard;
// status_owner 为注册状态输出的主组件，cmd_component 为伴生 Command 组件
board_ = std::make_unique<Board>(status_owner, cmd_component, "/dart/io", Board::Config{.node_id = 0});
if (!board_->request_digital_input(
        Board::Pin::kPb14, {.invert = true, .debounce_ms = 3, .period_ms = 10},
        "/dart/switch/front")
    || !board_->set_timer_frequency(Board::Timer::kTim2, 50)
    || !board_->request_pwm(
        Board::Pin::kPa0,
        {.unit = Board::PwmUnit::kMicrosecond, .min_limit = 1000, .max_limit = 2000},
        "/dart/servo/front_us"))
    throw std::runtime_error("Invalid CanIoBoard pin configuration");
```

② 主组件每周期更新状态，并在板卡 CAN 回调里路由：

```cpp
// 主组件 update()
board_->update_status();

// 宿主板卡 callback 的 can_receive_callback（与 DJI 电机解析并列）
if (can == Spec::kCans.kCan1 && !data.is_extended_can_id && !data.is_remote_transmission) {
    board_->store_status(data.can_id, data.can_data); // 内部只消费 0x400..0x40F
    // 这里不要 else return 掉同总线其他电机需要的帧；可按 ID 区间分流
}
```

③ 在 `Command` partner 的 `update()` 里发本周期指令（用宿主已有的 `librmcs` 板卡对象 `librmcs_board_`）：

```cpp
auto builder = librmcs_board_->start_transmit();
board_->step_tx(Board::steady_now_ns(), [&](std::uint32_t id, std::span<const std::byte> bytes) {
    builder.can_transmit(Spec::kCans.kCan1, {.can_id = id, .can_data = bytes});
});
```

参照 `CanTester` 里的 `Command`、`CBoardBridge` 与 `TerminalControl` 三个内部类即可看到完整可编译写法。

## 4. 黑板接口类型、单位和失效语义

### 板级状态（统一注册在 `prefix` 下，例如 `/dart/io`）

| 后缀 | C++ 类型 | 含义 |
|---|---|---|
| `/online` | `bool` | 最近 `online_timeout_ms` 内收到过 `408` 系统状态帧 |
| `/ready` | `bool` | 会话和配置版本匹配、未超时且状态同步完成；**只读状态下也会为 true** |
| `/enabled` | `bool` | `/ready` 且板端报告已使能 |
| `/needs_rearm` | `bool` | 故障、离线、配置切换或急停后锁存，需要显式重新使能 |
| `/error_mask` | `std::uint32_t` | 上位机 `ErrorCode` 位掩码（OFFLINE、BOARD_TIMEOUT、SESSION_MISMATCH、NEED_REARM 等） |
| `/last_error` | `std::uint8_t` | 板端 `408` 帧上报的“最近错误”字节（与上位机 `/error_mask` 不是同一套编码；`409` 配置应答的 `result` 错误码为：1 资源越界、2 不支持、3 冲突、4 参数非法、5 会话错误、6 版本错、7 硬件失败、8 状态错误、9 禁止、10 条目缺失/顺序错误；`last_error` 数值是否同表以固件 `protocol.c` 为准） |

### 引脚端口（注册时传入完整端口名）

| 类型 | 注册的接口 | 类型与规则 |
|---|---|---|
| DI | `request_digital_input(pin, cfg, name)` | `name` 为 `bool`（取反/消抖后的逻辑值），`name + "/valid"` 为 `bool` |
| DO | `request_digital_output(pin, cfg, name)` | `name` 为命令组件上的输入口 `bool`：`false` 表示主动拉低，不是释放引脚 |
| PWM | `request_pwm(pin, cfg, name)` | `name` 为命令组件上的输入口 `double`；`kMicrosecond` 单位是 µs，`kDuty` 是 0..65535 |
| ADC | `request_adc(pin, period_ms, name)` | `name` 为 `uint16_t`（0..4095，无效为 `0xFFFF`），`name + "/valid"` 为 `bool` |

输出侧关键规则：

- **DI 有效位**：微动应用必须同时检查 `name` 和 `name/valid`。输入失效时 `name` 强制写 `false`、`valid=false`；把失效的 `false` 当成“开关释放”会导致归零/限位保护误判。
- **按共享帧/分组过期**：固件 `40A` 是全部数字输入共享的快照，按**所有非零 `period_ms` 的最小值**反馈；`40C` 按每 3 个 ADC IN 通道一组（IN0–2、IN3–5、IN6–8、IN9）共享帧，同组也按非零周期最小值反馈。上位机据此计算实际组上报周期，超时时间为 `max(feedback_timeout_ms, 3 * 组最小周期)`（默认 floor 300ms）。只收到 `408` 或 `408` 正常但某组 `40A/40C` 停发，该组输入都会判失效；组内单引脚有效位仍以帧内 `valid` 掩码为准。驱动无法识别板端持续发送同一个旧采样值的情况。
- **事件队列与 `40B` 时间戳**：`40B` 事件始终带 `u32` µs 时间戳，但固件是 **1ms 轮询、非硬件定时器捕获**，不能用来给高速光电门测速。`InputConfig::capture_timestamp` 对应协议 bit3 保留位，默认保持 `false`（设为 true 也不会提高采样精度）。主机本地 `40B` 队列溢出会置 `kEventLost`；累计计数 `edge_overflows()` 保留，活动错误位会在新会话/重配清队列后复位。
- **DO 命名命令口**：没有生产者写入（`InputInterface` 未 ready）时保持不驱动。也可以用不带名称的 `request_digital_output` 或预注册后 `digital_write()` 走直接 API。业务如果要换接引脚，先用 `release_pin(pin)` 释放；释放后旧命令口里的残留值不会再驱动该引脚。
- **PWM 命名命令口**：NaN、无穷或超出 `min_limit..max_limit` / 当前周期允许范围的值，会清除该通道的 `pwm_valid` 驱动位（撤销驱动）。若同一通道绑定了命令口，业务每 tick 都要写目标；停止更新导致通信停发时由板端 PWM 超时保护接管。
- **直接 API 与命名口优先级**：已绑定且 ready 的命名命令口每周期在 `read_commands()` 中覆盖对应的直接 API 值，两者不要混用同一引脚。

### 重新使能语义

断线、板端超时、急停、会话失配或输出保护触发后，驱动进入只读 `READY`（或恢复链路时保持只读），不会自动重新驱动输出。恢复流程：

1. 确认总线在线，`/ready` 为 true，`/needs_rearm` 为 true 或 `/enabled` 为 false。
2. 先让业务组件确认当前写入的 DO/PWM 目标处于期望值（不会一使能就跳到危险目标）。
3. 显式调用 `set_arm_enabled(true)`；`arm_after_commit=false` 只读模式下也是通过它切回使能。若急停仍在（`set_estop(true)`），使能请求不会生效。

## 5. 引脚能力与定时器约束

`Pin` 枚举值就是 V2 掩码的 bit 编号（0..15）：

| Pin | 枚举 | 信号脚（H 编号以方焊盘复核） | PWM | ADC |
|---:|---|---|---|---|
| 0 | `kPa0` | H7.1 | TIM2_CH1 | IN0 |
| 1 | `kPa1` | H7.2 | TIM2_CH2 | IN1 |
| 2 | `kPa2` | H7.3 | TIM2_CH3 | IN2 |
| 3 | `kPa3` | H4.1 | TIM2_CH4 | IN3 |
| 4 | `kPa6` | H4.2 | TIM3_CH1 | IN6 |
| 5 | `kPa7` | H4.3 | TIM3_CH2 | IN7 |
| 6 | `kPb0` | H1.1 | TIM3_CH3 | IN8 |
| 7 | `kPb1` | H1.2 | TIM3_CH4 | IN9 |
| 8 | `kPb2` | H1.3（兼 BOOT1） | 不支持 | 不支持 |
| 9 | `kPb14` | H10.1 | — | — |
| 10 | `kPb15` | H10.2 | — | — |
| 11 | `kPb6` | H10.3 | — | — |
| 12 | `kPb13` | H10.4 | — | — |
| 13 | `kPb7` | H10.5 | — | — |
| 14 | `kPa4` | H10.6 | — | IN4 |
| 15 | `kPa5` | H10.7 | — | IN5 |

接线一律按**连接器脚号和方焊盘 1 脚丝印**定位，不要用“翻转后上排/下排最左最右”判断方向（USB/线端视角容易看反）。

| 信号排针（信号脚顺序） | 协议 Pin | 对应供电排针（同脚号） | 对应地排针（同脚号） |
|---|---|---|---|
| H7：PA0、PA1、PA2（1/2/3 脚） | 0、1、2 | H8（PO3）1/2/3 脚 | H9（GND）1/2/3 脚 |
| H4：PA3、PA6、PA7（1/2/3 脚） | 3、4、5 | H5（PO2）1/2/3 脚 | H6（GND）1/2/3 脚 |
| H1：PB0、PB1、PB2（1/2/3 脚） | 6、7、8 | H2（PO1）1/2/3 脚 | H3（GND）1/2/3 脚 |

H10 脚号与网络一一对应（H10 **无电源脚**）：

| H10 脚号 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 |
|---|---|---|---|---|---|---|---|---|
| 网络 | PB14 | PB15 | PB6 | PB13 | PB7 | PA4 | PA5 | GND |
| 协议 Pin | 9 | 10 | 11 | 12 | 13 | 14 | 15 | — |

- **供电排针与定时器分组是两回事**：`PO3` 对应 H7 的 PA0/1/2，`PO2` 对应 H4，`PO1` 对应 H1，但定时器 PWM 组是 TIM2（Pin 0..3，跨 H7/H4）和 TIM3（Pin 4..7，跨 H4/H1）。接负载前实测对应 `PO` 排针的电压和极性；若使用独立外部供电给外设供电，**只接信号脚与共地 GND，不要把外部电源和板上 `PO` 电源并接**。
- 70kg 大舵机走 PA0/PA1/PA2 时，信号在 H7、8.4V 动力电源在 H8（`PO3`，须实测确认已供 8.4V）、地在 H9，三者的**脚号一致**。供电功率是否够要实测带载，信号高阻/释放不等于切断舵机供电。
- CN1 CAN 的 1、2 脚为 **CAN_L、CAN_H**（两芯插头不含地线，确保与主控共地）。CN2 UART 为 1=GND、2=PA9 TX、3=PA10 RX（方向以扩展板本板为准，3.3V 逻辑）。
- PWM 通道只接受枚举值 0..7；`Timer::kTim2` 管 0..3，`Timer::kTim3` 管 4..7，同组共享频率（20..20000 Hz，默认 50 Hz），脉宽单位不能超过当前周期。
- PB2 只作数字输入，避免在复位期间强驱动（BOOT1）。除 PB2 外的引脚可作数字输入或数字输出（推挽/开漏）；同一引脚同时只能有一种功能，重新 `request_*` 会自动清除该引脚旧分配。
- 协议单会话配置上限 64 条；当前驱动每个引脚只保留一种模式，最大组合也远低于 64 条。

## 6. 当前实测边界（截至 2026-12-24）

不要把“驱动支持”直接等同于“所有引脚都上过实板”：

- **已在实板验收**：节点 0 / CAN1 通信与自动配置；PB14 DI（上拉取反、消抖、双边沿事件）；PA4 DO（3.3V 万用表测量、驱动掩码与释放）；PA4→PB14 GPIO 回环；PA5 ADC 高低端点（0 与满量程附近）；PA0/PA1/PA2 三路 8.4V 空载舵机 50Hz 1000..2000µs；PWM 控制帧单独超时释放；全通信超时释放与只读恢复、手动 `arm`；组件闭环模式下的多任务混合并发（`mixed` 20 次回环）。
- **尚未实板验收**：其余 4 路 H10 DI 在 V2 下的逐路验收；ADC 中间量程线性度；PA3 与 TIM3 组 PWM；PB2；UART 收发；`node_id != 0` 多节点与 CAN2 通道；示波器脉宽精度。正式接业务引脚前应对实际用到的引脚补一次现场点检。

## 7. 台架联调工具 `CanTester`（`set-robot can_test`）

启动前确认 `rmcs_core` 已构建、C 板 USB 已进容器并授权（本机可运行 `set-dart-usb`），不要在整车电机仍挂在同一 CAN 且会响应测试帧的情况下盲目切模式。

```bash
build-rmcs --packages-select rmcs_core rmcs_bringup
set-robot can_test
source ~/env_setup.bash
launch-rmcs
```

`can_test.yaml` 默认 `profile: "terminal"`。`terminal` 直接打开 `/dev/tty` 读规范模式行输入，所以要在**交互式终端前台直接运行 `launch-rmcs`**；若提示“没有可用的前台 /dev/tty”，它只会监测输入、不会执行终端命令。输入 `?` 看帮助：

- 接线参考（按 H10 脚号和方焊盘 1 脚）：`PB14 = H10.1`、`PA4 = H10.6`、`PA5 = H10.7`、`GND = H10.8`；换线前先 `off`，并确认 PB14 上没有残留接地线。
- `high` / `low` 驱动 PA4，`off` 释放信号（**不会切断舵机供电**）。
- `mixed`：要求 PA4 接 PB14（先移除 PB14 的接地线）+ PA2 接**空载**舵机；自动进行舵机 1250~1750µs 往复与 20 次 GPIO 回环，过程中校验 DI、边沿序号、ADC、诊断帧和驱动掩码，任意失败自动释放。这条路径走的是 `CanTester → TerminalControl → Command` 组件端口闭环，同时验证组件调用方式。
- 舵机手动：`pa0`/`pa1`/`pa2` 选一个 → `on`（1500µs）→ `+`/`-`（50µs 步进，限制在 1000..2000µs）或 `min`/`mid`/`max` → `off` 再切下一路。
- `pause` 停发全部帧 500ms 测通信超时；`pwm_pause` 只停发 PWM 控制帧 500ms、保留心跳，测 PWM 独立释放。

运行期参数（另开终端）：

```bash
ros2 param set /can_tester pause_once true       # 停发全部帧 500ms（恢复后只读 READY，需 rearm）
ros2 param set /can_tester pause_pwm_once true   # 仅停发 403/404/405 500ms（保持心跳）
ros2 param set /can_tester tx_enable false       # 手动停止调用 step_tx 发包（保持接收）
ros2 param set /can_tester tx_enable true
ros2 param set /can_tester rearm true            # 在线 READY 时明确重新使能
ros2 param set /can_tester estop true            # 急停；改回 false 后仍保持只读，需再 rearm
ros2 param set /can_tester reconfigure true      # 触发运行期重配（ver+1）
ros2 param set /can_tester trace_tx true         # 额外打印 402 PA4 / 403 PA2 指令变化日志
```

**profile 警告**：`pwm_demo` 会在启动后直接输出 PA0 50% 占空比 PWM；`dart_io` 会在 PA0 输出默认 2060µs（可由 `pwm_value` 指定，范围 500..2500µs）并配置 5 路 DI（Pin 9..13：`PB14/PB15/PB6/PB13/PB7`，10ms 周期、3ms 消抖）。切这两个 profile 前必须确认 PA0 舵机空载且允许立即动作。退出进程本身不会发“断电”指令，输出最终依靠扩展板的通信超时保护释放，因此下板前养成先 `off` / Ctrl+C 后确认驱动释放的习惯。

## 8. 自动化回归测试

在仓库根目录：

```bash
build-rmcs --packages-select rmcs_core rmcs_bringup
ctest --test-dir rmcs_ws/build/rmcs_core -R '^can_io_component$' --output-on-failure
```

测试不需要 USB、实板或固件源码，分两部分：
- 直接 API 协议语义检查：`40A` 组最小周期过期与恢复、`40C` 分组最小周期过期与恢复、本地 `40B` 溢出告警在新会话后清除、非急停离线 halt 发 `flags=0`、显式急停发 `flags=2`。
- 真实 `rmcs_executor` + 合成 CAN 收发：状态/命令组件拓扑顺序、同周期命令发送、未绑定 DO 不驱动、NaN/越界 PWM 撤销驱动、DI 与 ADC 独立过期与恢复、离线锁存、恢复后只读及手动 rearm。
