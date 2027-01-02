#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: AtomF3 2 Mbps UART IMU 驱动模块（64B 定长包解析、CRC8 校验、滑窗重同步与连续 Yaw 解卷绕）/ AtomF3 2 Mbps UART IMU driver module
depends: []
=== END MANIFEST === */
// clang-format on

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>

#include "crc.hpp"
#include "libxr_def.hpp"
#include "libxr_type.hpp"
#include "make_sync.hpp"
#include "message.hpp"
#include "ramfs.hpp"
#include "stdio.hpp"
#include "thread.hpp"
#include "timebase.hpp"
#include "transform.hpp"
#include "uart.hpp"

/**
 * @brief AtomF3 UART IMU 接收参数配置。
 *        AtomF3 UART IMU receiver configuration parameters.
 */
struct AtomUartParam
{
  uint32_t baudrate = 2000000U;  ///< 串口波特率（bps） UART baudrate (bps)
  LibXR::Quaternion<float> rotation = {
      1.0f, 0.0f, 0.0f, 0.0f};  ///< 安装旋转四元数（对齐车体前左上 FLU 坐标系）
                                ///< Mounting quaternion aligning to the vehicle FLU frame
  uint32_t offline_timeout_ms =
      50U;  ///< 离线超时阈值（ms） Offline timeout threshold (ms)
  const char* quat_topic_name =
      "big_yaw_quat";  ///< 四元数发布 Topic 名称 Quaternion topic name
  const char* euler_topic_name =
      "big_yaw_euler";  ///< 解卷绕欧拉角发布 Topic 名称 Unwrapped Euler-angle topic name
  const char* gyro_topic_name =
      "big_yaw_gyro";  ///< 角速度发布 Topic 名称 Angular-velocity topic name
  uint32_t task_stack_depth = 2048U;  ///< 接收线程栈大小（words/bytes 依平台而定）
                                      ///< RX thread stack depth (words/bytes by platform)
  LibXR::Thread::Priority thread_priority =
      LibXR::Thread::Priority::HIGH;  ///< 接收线程优先级 RX thread priority
};

/**
 * @brief AtomF3 高速 UART IMU 接收与解卷绕模块：解析 64 字节定长报文，
 *        执行 CRC8 校验、滑窗重同步及连续偏航角解卷绕。
 *        High-speed AtomF3 UART IMU receiver and continuous yaw unwrapper that
 *        parses 64-byte fixed packets with CRC8 verification, sliding-window
 *        resynchronization, and continuous yaw unwrapping.
 */
class AtomUart
{
 public:
  static constexpr uint8_t PACKET_PREFIX =
      0xA5U;  ///< 帧头前导字节（0xA5） Packet sync prefix byte (0xA5)
  static constexpr size_t PACKET_BYTES =
      64U;  ///< 定长包总字节数（64 B） Fixed packet size in bytes (64 B)
  static constexpr size_t STREAM_BUF_BYTES =
      512U;  ///< 滑窗流缓冲字节数（512 B） Sliding stream buffer bytes (512 B)

  using Param = AtomUartParam;  ///< 参数配置结构体别名 Parameter struct alias

  LIBXR_PACKED_BEGIN
  /**
   * @brief AtomF3 64 字节 UART 原始二进制报文。
   *        AtomF3 64-byte raw binary UART packet.
   */
  struct LIBXR_PACKED RawPacket
  {
    uint8_t prefix;      ///< 帧头前导字节（固定 0xA5） Sync prefix byte (fixed 0xA5)
    uint64_t time : 40;  ///< 传感器时间戳（40 位无符号整数） Sensor timestamp (40-bit)
    uint64_t sync : 40;  ///< 同步计数或同步字段（40 位无符号整数） Sync field (40-bit)
    float q0;            ///< 四元数标量分量 w Quaternion scalar component w
    float q1;            ///< 四元数虚部 x 分量 Quaternion imaginary component x
    float q2;            ///< 四元数虚部 y 分量 Quaternion imaginary component y
    float q3;            ///< 四元数虚部 z 分量 Quaternion imaginary component z
    float gx;            ///< X 轴角速度原始值 Raw X-axis angular velocity
    float gy;            ///< Y 轴角速度原始值 Raw Y-axis angular velocity
    float gz;            ///< Z 轴角速度原始值 Raw Z-axis angular velocity
    float ax;            ///< X 轴加速度原始值 Raw X-axis acceleration
    float ay;            ///< Y 轴加速度原始值 Raw Y-axis acceleration
    float az;            ///< Z 轴加速度原始值 Raw Z-axis acceleration
    float rol;           ///< 原始横滚角 Raw roll angle
    float pit;           ///< 原始俯仰角 Raw pitch angle
    float yaw;           ///< 原始偏航角 Raw yaw angle
    uint8_t crc8;        ///< CRC8 校验字节（INIT=0xFF，多项式 0x8C）
                         ///< CRC8 checksum byte (INIT=0xFF, poly 0x8C)
  };
  LIBXR_PACKED_END
  static_assert(sizeof(RawPacket) == PACKET_BYTES);

  /**
   * @brief 构造 AtomUart 模块，配置串口参数、注册诊断命令并启动滑窗接收线程。
   *        Construct AtomUart, configure UART parameters, register the diagnostic
   *        command, and start the sliding-window RX parser thread.
   *
   * @param uart 绑定的串口外设引用。
   *             Bound UART peripheral reference.
   * @param ramfs RamFS 实例（用于注册 `atom_uart` 诊断命令）。
   *              RamFS instance for registering the `atom_uart` diagnostic command.
   * @param param 串口、安装旋转与 Topic 配置参数。
   *              UART, mounting rotation, and Topic configuration parameters.
   */
  AtomUart(LibXR::UART& uart, LibXR::RamFS& ramfs, const Param& param = {})
      : uart_(std::addressof(uart)),
        param_(param),
        sync_read_(LibXR::MakeSync(uart_->Read)),
        rotation_(param.rotation),
        topic_quat_(
            LibXR::Topic::CreateTopic<LibXR::Quaternion<float>>(param.quat_topic_name)),
        topic_euler_(
            LibXR::Topic::CreateTopic<LibXR::EulerAngle<float>>(param.euler_topic_name)),
        topic_gyro_(
            LibXR::Topic::CreateTopic<Eigen::Matrix<float, 3, 1>>(param.gyro_topic_name)),
        cmd_file_(LibXR::RamFS::CreateFile("atom_uart", CommandFunc, this))
  {
    ASSERT(uart_->Read.Port() != nullptr);
    ASSERT(uart_->Read->Readable());
    ASSERT(uart_->SetConfig({param_.baudrate, LibXR::UART::Parity::NO_PARITY, 8, 1}) ==
           LibXR::ErrorCode::OK);

    // 预热 LibXR CRC8 表（INIT=0xFF, 多项式 0x8C）
    static_cast<void>(LibXR::CRC8::Calculate(nullptr, 0U));

    ramfs.Add(cmd_file_);
    rx_thread_.Create<AtomUart*>(this, RxThread, "atom_uart", param_.task_stack_depth,
                                 param_.thread_priority);
  }

  AtomUart(const AtomUart&) = delete;
  AtomUart& operator=(const AtomUart&) = delete;

  /**
   * @brief 查询最近一次有效数据包是否在超时窗口内。
   *        Check whether the latest valid packet is within the offline timeout window.
   *
   * @return `true` 表示数据流在线，`false` 表示离线。
   *         `true` if the IMU stream is online, `false` otherwise.
   */
  bool IsOnline() const { return online_.load(std::memory_order_acquire) != 0U; }

  /**
   * @brief 获取距离最近一次有效包的毫秒数；从未收到有效包时返回 `UINT32_MAX`。
   *        Get the age in milliseconds since the last valid packet; returns `UINT32_MAX`
   *        if no valid packet has been received.
   *
   * @return 距离最近有效包的毫秒数，或 `UINT32_MAX`。
   *         Elapsed milliseconds since the last valid packet, or `UINT32_MAX`.
   */
  uint32_t GetLastValidAgeMs() const
  {
    if (has_valid_rx_.load(std::memory_order_acquire) == 0U)
    {
      return UINT32_MAX;
    }
    const uint32_t last_ms = last_valid_ms_.load(std::memory_order_acquire);
    return static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds()) - last_ms;
  }

  /**
   * @brief 监控周期空钩子，保留以适配统一模块接口。
   *        Empty periodic monitor hook kept for uniform module interface compatibility.
   */
  void OnMonitor() {}

 private:
  /**
   * @brief 检查原始报文中所有浮点字段是否均为有限值（非 NaN/Inf）。
   *        Check whether all floating-point fields in a raw packet are finite.
   *
   * @param pkt 待检查的原始报文。
   *            Raw packet to validate.
   * @return `true` 表示所有四元数、角速度、加速度及欧拉角字段均有限。
   *         `true` if all quaternion, gyro, accel, and Euler fields are finite.
   */
  static bool IsFinitePacket(const RawPacket& pkt)
  {
    return std::isfinite(pkt.q0) && std::isfinite(pkt.q1) && std::isfinite(pkt.q2) &&
           std::isfinite(pkt.q3) && std::isfinite(pkt.gx) && std::isfinite(pkt.gy) &&
           std::isfinite(pkt.gz) && std::isfinite(pkt.ax) && std::isfinite(pkt.ay) &&
           std::isfinite(pkt.az) && std::isfinite(pkt.rol) && std::isfinite(pkt.pit) &&
           std::isfinite(pkt.yaw);
  }

  /**
   * @brief 接收线程入口静态跳板，转发调用实例成员 `RunRxLoop()`。
   *        Static receive-thread entry trampoline that forwards to `RunRxLoop()`.
   *
   * @param self `AtomUart` 实例指针。
   *             Pointer to the `AtomUart` instance.
   */
  static void RxThread(AtomUart* self) { self->RunRxLoop(); }

  /**
   * @brief 处理接收超时离线事件：若此前在线，则复位解卷绕与时间戳状态并发布零角速度。
   *        Handle receive timeout: if previously online, reset unwrapping and sensor-time
   *        state and publish a zero angular-velocity vector.
   */
  void HandleOfflineTimeout()
  {
    const bool was_online = (online_.exchange(0U, std::memory_order_acq_rel) != 0U);
    if (was_online)
    {
      unwrap_init_ = false;
      has_sensor_time_ = false;
      Eigen::Matrix<float, 3, 1> zero_gyro = Eigen::Matrix<float, 3, 1>::Zero();
      topic_gyro_.Publish(zero_gyro);
    }
  }

  /**
   * @brief 校验、坐标系对齐、连续偏航解卷绕并发布单帧有效 IMU 报文。
   *        Validate, frame-align, continuously unwrap yaw, and publish one valid IMU
   * packet.
   *
   * @param pkt 通过帧头与 CRC8 校验的原始报文。
   *            Raw packet that passed prefix and CRC8 checks.
   * @param now_us 本次接收处理的主机微秒时间戳。
   *               Host microsecond timestamp for this reception.
   */
  void ProcessPacket(const RawPacket& pkt, LibXR::MicrosecondTimestamp now_us)
  {
    if (!IsFinitePacket(pkt))
    {
      bad_value_cnt_.fetch_add(1U, std::memory_order_relaxed);
      return;
    }

    const float q_norm_sq =
        pkt.q0 * pkt.q0 + pkt.q1 * pkt.q1 + pkt.q2 * pkt.q2 + pkt.q3 * pkt.q3;
    if ((q_norm_sq < 0.81f) || (q_norm_sq > 1.21f))
    {
      bad_value_cnt_.fetch_add(1U, std::memory_order_relaxed);
      return;
    }

    const uint64_t sensor_time = pkt.time;
    if (has_sensor_time_ && (sensor_time <= last_sensor_time_))
    {
      // 允许 40-bit 溢出回绕或传感器重启后由离线重新同步，同相期间单调检验拒收重复帧
      if ((last_sensor_time_ - sensor_time) < (1ULL << 39U))
      {
        bad_time_cnt_.fetch_add(1U, std::memory_order_relaxed);
        return;
      }
    }
    has_sensor_time_ = true;
    last_sensor_time_ = sensor_time;

    const float inv_norm = 1.0f / std::sqrt(q_norm_sq);
    LibXR::Quaternion<float> q_raw(pkt.q0 * inv_norm, pkt.q1 * inv_norm,
                                   pkt.q2 * inv_norm, pkt.q3 * inv_norm);
    LibXR::Quaternion<float> q_aligned = q_raw * (-rotation_);
    Eigen::Matrix<float, 3, 1> gyro_aligned =
        rotation_ * Eigen::Matrix<float, 3, 1>(pkt.gx, pkt.gy, pkt.gz);

    const Eigen::Matrix<float, 3, 1> zyx =
        LibXR::RotationMatrix<float>(q_aligned).ToEulerAngleZYX();
    const float wrapped_yaw = zyx.z();
    if (!unwrap_init_)
    {
      last_wrapped_yaw_ = wrapped_yaw;
      yaw_total_ = wrapped_yaw;
      unwrap_init_ = true;
    }
    else
    {
      const float dyaw = std::remainderf(wrapped_yaw - last_wrapped_yaw_,
                                         static_cast<float>(LibXR::TWO_PI));
      yaw_total_ += dyaw;
      last_wrapped_yaw_ = wrapped_yaw;
    }

    LibXR::EulerAngle<float> euler_out(zyx.x(), zyx.y(), yaw_total_);

    topic_quat_.Publish(q_aligned, now_us);
    topic_euler_.Publish(euler_out, now_us);
    topic_gyro_.Publish(gyro_aligned, now_us);

    const uint32_t now_ms = static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds());
    rx_packet_cnt_.fetch_add(1U, std::memory_order_relaxed);
    last_valid_ms_.store(now_ms, std::memory_order_release);
    has_valid_rx_.store(1U, std::memory_order_release);
    online_.store(1U, std::memory_order_release);
  }

  /**
   * @brief 在流缓冲区中按字节滑动搜索有效帧头与 CRC8，解析并消费完整报文。
   *        Slide through the stream buffer to match sync prefixes and CRC8, parse valid
   *        packets, and compact remaining bytes.
   *
   * @param now_us 本批流处理的主机微秒时间戳。
   *               Host microsecond timestamp for this stream batch.
   */
  void DrainStream(LibXR::MicrosecondTimestamp now_us)
  {
    size_t idx = 0U;
    while ((stream_len_ - idx) >= PACKET_BYTES)
    {
      if (stream_buf_[idx] != PACKET_PREFIX)
      {
        ++idx;
        resync_cnt_.fetch_add(1U, std::memory_order_relaxed);
        continue;
      }

      if (!LibXR::CRC8::Verify(&stream_buf_[idx], PACKET_BYTES))
      {
        ++idx;
        crc_err_cnt_.fetch_add(1U, std::memory_order_relaxed);
        continue;
      }

      RawPacket pkt{};
      std::memcpy(&pkt, &stream_buf_[idx], PACKET_BYTES);
      ProcessPacket(pkt, now_us);
      idx += PACKET_BYTES;
    }

    if (idx > 0U)
    {
      const size_t rem = stream_len_ - idx;
      if (rem > 0U)
      {
        std::memmove(stream_buf_, &stream_buf_[idx], rem);
      }
      stream_len_ = rem;
    }
  }

  /**
   * @brief
   * 串口接收线程主循环：等待串口数据或超时、批量读入流缓冲并触发滑窗解析与离线检测。 Main
   * RX thread loop: waits for UART data or timeout, reads chunks into the stream buffer,
   * drains valid packets, and checks offline timeouts.
   */
  LibXR::ErrorCode ReadUart(LibXR::RawData data, uint32_t timeout_ms)
  {
    return timeout_ms == UINT32_MAX
               ? sync_read_(data)
               : sync_read_.WithTimeout(std::chrono::milliseconds{timeout_ms}, data);
  }

  void RunRxLoop()
  {
    while (true)
    {
      size_t avail = uart_->Read->Size();
      if (avail == 0U)
      {
        const auto wait_err = ReadUart({nullptr, 0U}, param_.offline_timeout_ms);
        if ((wait_err != LibXR::ErrorCode::OK) ||
            (param_.offline_timeout_ms != UINT32_MAX &&
             GetLastValidAgeMs() > param_.offline_timeout_ms))
        {
          HandleOfflineTimeout();
        }
        continue;
      }

      while (avail > 0U)
      {
        if (stream_len_ >= STREAM_BUF_BYTES)
        {
          // 异常满缓冲保护：保留末尾不足 1 帧字节以继续滑窗
          std::memmove(stream_buf_, &stream_buf_[STREAM_BUF_BYTES - (PACKET_BYTES - 1U)],
                       PACKET_BYTES - 1U);
          stream_len_ = PACKET_BYTES - 1U;
        }
        const size_t space = STREAM_BUF_BYTES - stream_len_;
        const size_t to_read = LibXR::min(avail, space);
        if (to_read == 0U)
        {
          break;
        }
        if (sync_read_.WithTimeout(std::chrono::milliseconds{0},
                                   LibXR::RawData{&stream_buf_[stream_len_], to_read}) !=
            LibXR::ErrorCode::OK)
        {
          break;
        }
        stream_len_ += to_read;
        DrainStream(LibXR::Timebase::GetMicroseconds());
        avail = uart_->Read->Size();
      }

      if (param_.offline_timeout_ms != UINT32_MAX &&
          GetLastValidAgeMs() > param_.offline_timeout_ms)
      {
        HandleOfflineTimeout();
      }
    }
  }

  /**
   * @brief RamFS `atom_uart` 诊断命令回调，打印在线状态、包龄与各类错误计数。
   *        RamFS `atom_uart` diagnostic command callback printing online status, packet
   *        age, and error counters.
   *
   * @param self `AtomUart` 实例指针。
   *             Pointer to the `AtomUart` instance.
   * @param argc 参数个数（未使用）。
   *             Argument count (unused).
   * @param argv 参数列表（未使用）。
   *             Argument vector (unused).
   * @return 恒返回 `0`。
   *         Always returns `0`.
   */
  static int CommandFunc(AtomUart* self, int argc, char** argv)
  {
    UNUSED(argc);
    UNUSED(argv);
    LibXR::STDIO::Printf<
        "online=%d age_ms=%u rx=%u crc_err=%u bad_val=%u "
        "bad_ts=%u resync=%u\r\n">(
        self->IsOnline() ? 1 : 0, static_cast<unsigned int>(self->GetLastValidAgeMs()),
        static_cast<unsigned int>(self->rx_packet_cnt_.load()),
        static_cast<unsigned int>(self->crc_err_cnt_.load()),
        static_cast<unsigned int>(self->bad_value_cnt_.load()),
        static_cast<unsigned int>(self->bad_time_cnt_.load()),
        static_cast<unsigned int>(self->resync_cnt_.load()));
    return 0;
  }

  LibXR::UART* uart_;  ///< 绑定的串口外设指针 Bound UART peripheral pointer
  Param param_;        ///< 接收器配置参数副本 Copy of receiver parameters
  LibXR::Sync<&LibXR::UART::Read>
      sync_read_;  ///< 串口同步阻塞读取器 UART synchronous reader
  LibXR::Quaternion<float> rotation_;  ///< 安装旋转四元数 Mounting alignment quaternion

  LibXR::Topic topic_quat_;      ///< 对齐后的四元数发布 Topic Aligned quaternion Topic
  LibXR::Topic topic_euler_;     ///< 解卷绕欧拉角发布 Topic Unwrapped Euler-angle Topic
  LibXR::Topic topic_gyro_;      ///< 对齐后的角速度发布 Topic Aligned gyro Topic
  LibXR::RamFS::File cmd_file_;  ///< RamFS 诊断命令文件对象 RamFS diagnostic command file
  LibXR::Thread rx_thread_;      ///< 串口接收与解析线程 UART RX and parsing thread

  uint8_t stream_buf_[STREAM_BUF_BYTES]{};  ///< 滑窗流接收缓冲区 Sliding-window RX stream
                                            ///< buffer
  size_t stream_len_ = 0U;  ///< 当前缓冲区有效字节数 Current valid bytes in stream buffer
  bool unwrap_init_ =
      false;  ///< 连续偏航解卷绕是否已初始化 Whether yaw unwrapping is initialized
  float last_wrapped_yaw_ =
      0.0f;  ///< 上一帧包裹偏航角（rad） Previous wrapped yaw angle (rad)
  float yaw_total_ =
      0.0f;  ///< 连续累计偏航角（rad） Continuous unwrapped yaw angle (rad)
  bool has_sensor_time_ =
      false;  ///< 是否已收到首个传感器时间戳 Whether a sensor timestamp has been seen
  uint64_t last_sensor_time_ =
      0ULL;  ///< 上一有效帧 40 位传感器时间戳 Last valid 40-bit sensor timestamp

  std::atomic<uint32_t> online_{
      0U};  ///< IMU 当前是否在线 Whether IMU stream is currently online
  std::atomic<uint32_t> has_valid_rx_{
      0U};  ///< 是否至少收到过一帧有效包 Whether any valid packet was received
  std::atomic<uint32_t> last_valid_ms_{
      0U};  ///< 最近有效包的主机毫秒时间戳 Last valid packet timestamp (ms)
  std::atomic<uint32_t> rx_packet_cnt_{0U};  ///< 累计接收有效包计数 Valid packet counter
  std::atomic<uint32_t> crc_err_cnt_{
      0U};  ///< CRC8 校验失败次数 CRC8 verification failure counter
  std::atomic<uint32_t> bad_value_cnt_{
      0U};  ///< 非有限值或四元数模长异常丢弃计数 Non-finite or bad-norm drop counter
  std::atomic<uint32_t> bad_time_cnt_{
      0U};  ///< 传感器时间戳非单调丢弃计数 Non-monotonic timestamp drop counter
  std::atomic<uint32_t> resync_cnt_{
      0U};  ///< 帧头失步滑窗跳过字节计数 Prefix resynchronization skip counter
};
