# AtomUart

## 1. 模块作用 / Purpose

`AtomUart` 是面向 AtomF3 IMU 的 2 Mbps 高速 UART 接收模块。模块采用 512 B 滑窗与 `0xA5` 帧头同步、`LibXR::CRC8` 校验、有限值与单位四元数范数检查及 40-bit 传感器时间戳单调去重，对四元数施加安装旋转 `rotation` 对齐车体坐标系（FLU），对 ZYX Yaw 角执行连续 `std::remainderf` 解卷绕后以 `LibXR::Topic` 发布，并注册 `atom_uart` RamFS 诊断命令。

`AtomUart` receives 64-byte binary frames at 2 Mbps from the AtomF3 IMU over UART. It performs sliding-window resynchronization on `0xA5`, `LibXR::CRC8` verification, finite/quaternion-norm validation, 40-bit timestamp monotonicity checks, mounting rotation alignment, continuous yaw unwrapping, and publishes `Quaternion`, `EulerAngle`, and `Vector3` topics along with an `atom_uart` RamFS diagnostic file.

## 2. 通信协议 / Wire Protocol

64 字节紧凑报文 `AtomUart::RawPacket`：

| 偏移 / Offset | 长度 / Size | 字段 / Field | 说明 / Notes |
| --- | --- | --- | --- |
| `0` | `1 B` | `prefix` | 固定帧头 `0xA5` |
| `1..5` | `5 B` (`40 bit`) | `time` | 传感器微秒/拍时间戳 |
| `6..10` | `5 B` (`40 bit`) | `sync` | 同步帧计数器 |
| `11..26` | `4 × float` | `q0, q1, q2, q3` | 单位四元数 (`0.81 <= ||q||^2 <= 1.21`) |
| `27..38` | `3 × float` | `gx, gy, gz` | 三轴角速度 (rad/s) |
| `39..50` | `3 × float` | `ax, ay, az` | 三轴线加速度 (m/s^2) |
| `51..62` | `3 × float` | `rol, pit, yaw` | 原始欧拉角（实际由 aligned 四元数重构） |
| `63` | `1 B` | `crc8` | 前 63 B 的 `LibXR::CRC8` (`INIT=0xFF`, `0x8C`) |

## 3. 构造接口 / Constructor

```cpp
AtomUart(LibXR::UART& uart, LibXR::RamFS& ramfs, const Param& param = {})
```

### 依赖参数 / Dependencies

- `uart` (`LibXR::UART&`)：支持 DMA/环形接收的可读串口外设。 / Readable UART peripheral reference.
- `ramfs` (`LibXR::RamFS&`)：用于注册 `atom_uart` 诊断命令行。 / RamFS for diagnostics output.

### 配置参数 / Configuration Parameters (`Param`)

- `baudrate` (`uint32_t`, 默认 `2000000U`)：串口波特率 (bps)。 / UART baudrate in bps.
- `rotation` (`LibXR::Quaternion<float>`, 默认 `{1, 0, 0, 0}`)：安装四元数偏置。 / Mounting quaternion alignment.
- `offline_timeout_ms` (`uint32_t`, 默认 `50U`)：离线超时阈值 (ms)；超时时置零角速度并发布零 gyro。 / Offline timeout (ms).
- `quat_topic_name` / `euler_topic_name` / `gyro_topic_name`：输出 Topic 名称。 / Output Topic names.
- `task_stack_depth` / `thread_priority`：接收线程栈与优先级。 / RX thread stack depth and priority.

## 4. Topic

| 方向 / Direction | 默认名称 / Default Name | 类型 / Type | 说明 / Description |
| --- | --- | --- | --- |
| Publish | `big_yaw_quat` | `LibXR::Quaternion<float>` | 对齐后的姿态四元数 |
| Publish | `big_yaw_euler` | `LibXR::EulerAngle<float>` | 对齐并连续解卷绕 yaw 的 ZYX 欧拉角 (rad) |
| Publish | `big_yaw_gyro` | `Eigen::Matrix<float, 3, 1>` | 对齐后的角速度矢量 (rad/s)；掉线边缘置零 |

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

- **模块依赖 / Module dependencies**：`LibXR`。
- **BSP 硬件要求 / BSP requirements**：连接 AtomF3 的 2 Mbps 硬件 UART（如 MC02 `uart7`），建议配备足够深度的 RX DMA 缓冲。
