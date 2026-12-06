# AtomUart

AtomF3 2 Mbps UART IMU 接收模块：定长二进制帧解析、滑窗重同步与连续偏航角解卷绕 / AtomF3 2 Mbps UART IMU driver Module with fixed-packet parsing, sliding-window resynchronization and continuous yaw unwrapping

## 1. 模块作用 / Purpose

`AtomUart` 用于通过 2 Mbps 高速 UART 接收 AtomF3 IMU 发送的 64 字节定长二进制姿态报文，对姿态与角速度执行安装旋转对齐（对齐车体 FLU 坐标系）及连续偏航角解卷绕，并将对齐后的四元数、欧拉角与角速度以 `LibXR::Topic` 发布。模块同时在 `RamFS` 中注册 `atom_uart` 诊断命令，输出在线状态、包龄及各类校验错误计数。

`AtomUart` receives 64-byte fixed binary attitude packets from an AtomF3 IMU over a 2 Mbps UART link, applies mounting rotation alignment into the vehicle FLU frame with continuous yaw unwrapping, and publishes the aligned quaternion, Euler angles, and angular velocity via `LibXR::Topic`. It also registers the `atom_uart` diagnostic command in `RamFS` to inspect online status, packet age, and error counters.

## 2. 控制路径与约定 / Control Paths and Conventions

### 2.1 报文格式 / Wire Protocol

64 字节紧凑报文 `AtomUart::RawPacket` 布局如下：

| 偏移 | 长度 | 字段 | 说明 |
| --- | --- | --- | --- |
| `0` | `1 B` | `prefix` | 固定帧头 `0xA5` |
| `1..5` | `5 B` (`40 bit`) | `time` | 传感器时间戳 |
| `6..10` | `5 B` (`40 bit`) | `sync` | 同步帧计数字段 |
| `11..26` | `4 × float` | `q0, q1, q2, q3` | 单位四元数 (`0.81 <= \|\|q\|\|^2 <= 1.21`) |
| `27..38` | `3 × float` | `gx, gy, gz` | 三轴原始角速度 (rad/s) |
| `39..50` | `3 × float` | `ax, ay, az` | 三轴原始线加速度 (m/s^2) |
| `51..62` | `3 × float` | `rol, pit, yaw` | 原始欧拉角（输出欧拉角由对齐后四元数重构） |
| `63` | `1 B` | `crc8` | 前 63 B 的 `LibXR::CRC8` 校验（`INIT=0xFF`，多项式 `0x8C`） |

The 64-byte packed packet `AtomUart::RawPacket` uses the layout below:

| Offset | Size | Field | Notes |
| --- | --- | --- | --- |
| `0` | `1 B` | `prefix` | Fixed sync prefix `0xA5` |
| `1..5` | `5 B` (`40 bit`) | `time` | Sensor timestamp |
| `6..10` | `5 B` (`40 bit`) | `sync` | Sync counter field |
| `11..26` | `4 × float` | `q0, q1, q2, q3` | Unit quaternion (`0.81 <= \|\|q\|\|^2 <= 1.21`) |
| `27..38` | `3 × float` | `gx, gy, gz` | Raw angular velocity (rad/s) |
| `39..50` | `3 × float` | `ax, ay, az` | Raw linear acceleration (m/s^2) |
| `51..62` | `3 × float` | `rol, pit, yaw` | Raw Euler angles (published Euler angles are reconstructed from the aligned quaternion) |
| `63` | `1 B` | `crc8` | `LibXR::CRC8` over first 63 B (`INIT=0xFF`, polynomial `0x8C`) |

### 2.2 解析、对齐与离线路径 / Parsing, Alignment, and Offline Handling

流同步与校验路径：接收线程使用 512 B 滑窗流缓冲 `stream_buf_` 读取串口数据，按字节匹配 `0xA5` 帧头并通过 `LibXR::CRC8::Verify()` 校验整包；随后校验所有浮点字段有限、四元数模长平方在 `[0.81, 1.21]` 内且 40-bit 传感器时间戳单调递增（允许 40-bit 溢出回绕）。

姿态对齐与解卷绕路径：有效四元数归一化后与安装旋转 `rotation` 共轭相乘得到对齐四元数 `q_aligned = q_raw * (-rotation)`，原始角速度左乘 `rotation` 得到对齐角速度 `gyro_aligned`。随后由 `q_aligned` 转换 ZYX 欧拉角，并使用 `std::remainderf` 对 Z 轴偏航角作连续解卷绕输出 `yaw_total_`。当超过 `offline_timeout_ms` 未收到有效包时，模块在在线转离线边沿复位解卷绕与时间戳状态并发布零角速度矢量。

Stream synchronization and validation path: the RX thread fills a 512 B sliding buffer `stream_buf_`, aligns on `0xA5`, and verifies `LibXR::CRC8::Verify()`. Validated frames then check finite floating-point fields, quaternion norm squared within `[0.81, 1.21]`, and monotonic 40-bit sensor timestamps (allowing 40-bit wrap-around).

Alignment and unwrapping path: normalized quaternions are aligned via `q_aligned = q_raw * (-rotation)` and gyro vectors via `gyro_aligned = rotation * gyro_raw`. ZYX Euler angles are extracted from `q_aligned`, with continuous yaw unwrapping accumulated through `std::remainderf` into `yaw_total_`. When no valid packet arrives within `offline_timeout_ms`, the online-to-offline edge resets unwrapping and sensor timestamp state and publishes a zero angular-velocity vector.

## 3. 构造接口 / Constructor

```cpp
AtomUart(LibXR::UART& uart, LibXR::RamFS& ramfs, const Param& param = {})
```

依赖：

- `uart`：`LibXR::UART&`，支持可读端口的串口外设实例。
- `ramfs`：`LibXR::RamFS&`，用于注册 `atom_uart` 诊断文件。

配置参数（`AtomUart::Param`）：

- `baudrate`：`uint32_t`，串口波特率 (bps)，默认 `2000000U`。
- `rotation`：`LibXR::Quaternion<float>`，安装旋转四元数（对齐车体 FLU 坐标系），默认 `{1.0f, 0.0f, 0.0f, 0.0f}`。
- `offline_timeout_ms`：`uint32_t`，离线超时阈值 (ms)，默认 `50U`。
- `quat_topic_name`、`euler_topic_name`、`gyro_topic_name`：`const char*`，输出 Topic 名称，默认 `"big_yaw_quat"`、`"big_yaw_euler"`、`"big_yaw_gyro"`。
- `task_stack_depth`、`thread_priority`：接收线程栈大小（默认 `2048U`）与线程优先级（默认 `LibXR::Thread::Priority::HIGH`）。

Dependencies:

- `uart`: `LibXR::UART&`, readable UART peripheral instance.
- `ramfs`: `LibXR::RamFS&`, `RamFS` instance registering `atom_uart`.

Configuration parameters (`AtomUart::Param`):

- `baudrate`: `uint32_t`, UART baudrate in bps, default `2000000U`.
- `rotation`: `LibXR::Quaternion<float>`, mounting quaternion aligning to the vehicle FLU frame, default `{1.0f, 0.0f, 0.0f, 0.0f}`.
- `offline_timeout_ms`: `uint32_t`, offline timeout threshold (ms), default `50U`.
- `quat_topic_name`, `euler_topic_name`, `gyro_topic_name`: `const char*`, published Topic names, defaulting to `"big_yaw_quat"`, `"big_yaw_euler"`, and `"big_yaw_gyro"`.
- `task_stack_depth`, `thread_priority`: RX thread stack depth (default `2048U`) and priority (default `LibXR::Thread::Priority::HIGH`).

## 4. Topic

| 方向 | 默认名称 | 类型 | 说明 |
| --- | --- | --- | --- |
| 发布 | `big_yaw_quat` | `LibXR::Quaternion<float>` | 安装对齐后的姿态四元数 |
| 发布 | `big_yaw_euler` | `LibXR::EulerAngle<float>` | 对齐并连续解卷绕 yaw 的 ZYX 欧拉角 (rad) |
| 发布 | `big_yaw_gyro` | `Eigen::Matrix<float, 3, 1>` | 对齐后的三轴角速度 (rad/s)，离线边沿发布零矢量 |

| Direction | Default Name | Type | Description |
| --- | --- | --- | --- |
| Publish | `big_yaw_quat` | `LibXR::Quaternion<float>` | Mounting-aligned attitude quaternion |
| Publish | `big_yaw_euler` | `LibXR::EulerAngle<float>` | Aligned ZYX Euler angles with continuous yaw unwrapping (rad) |
| Publish | `big_yaw_gyro` | `Eigen::Matrix<float, 3, 1>` | Aligned angular velocity (rad/s), zeroed on offline transition |

## 5. 配置示例 / Configuration Example

```yaml
modules:
  - module: SCNU-Vanguard/AtomUart
    id: atom_uart
    args:
      - uart: uart7
      - ramfs: ramfs
      - param:
          baudrate: 2000000U
          rotation: '{1.0f, 0.0f, 0.0f, 0.0f}'
          offline_timeout_ms: 50U
          quat_topic_name: "big_yaw_quat"
          euler_topic_name: "big_yaw_euler"
          gyro_topic_name: "big_yaw_gyro"
```

## 6. 依赖与硬件 / Dependencies and Hardware

依赖模块：`LibXR`。

硬件与 BSP 要求：连接 AtomF3 IMU 的 2 Mbps 硬件 UART 外设（如 `uart7`），并配置满足高速 64 B 报文连续接收的 RX DMA 环形缓冲。

Module dependency: `LibXR`.

Hardware and BSP requirements: a 2 Mbps hardware UART peripheral connected to the AtomF3 IMU (for example `uart7`) with an RX DMA ring buffer sized for continuous 64 B binary packets.
