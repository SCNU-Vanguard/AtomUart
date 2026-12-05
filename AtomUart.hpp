#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: AtomF3 2 Mbps UART IMU 驱动模块（64B 定长包解析、CRC8 校验、滑窗重同步与连续 Yaw 解卷绕）/ AtomF3 2 Mbps UART IMU driver module
depends: []
=== END MANIFEST === */
// clang-format on

#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <utility>

#include "libxr_def.hpp"
#include "libxr_rw.hpp"
#include "libxr_type.hpp"
#include "message.hpp"
#include "ramfs.hpp"
#include "semaphore.hpp"
#include "thread.hpp"
#include "timebase.hpp"
#include "transform.hpp"
#include "uart.hpp"

struct AtomUartParam
{
  uint32_t baudrate = 2000000U;
  LibXR::Quaternion<float> rotation = {1.0f, 0.0f, 0.0f, 0.0f};
  uint32_t offline_timeout_ms = 50U;
  const char* quat_topic_name = "big_yaw_quat";
  const char* euler_topic_name = "big_yaw_euler";
  const char* gyro_topic_name = "big_yaw_gyro";
  uint32_t task_stack_depth = 2048U;
  LibXR::Thread::Priority thread_priority = LibXR::Thread::Priority::HIGH;
};

/**
 * @brief AtomF3 高速 UART IMU 接收与解卷绕模块。
 *        High-speed AtomF3 UART IMU receiver and continuous yaw unwrapper.
 */
class AtomUart
{
 public:
  static constexpr uint8_t PACKET_PREFIX = 0xA5U;
  static constexpr size_t PACKET_BYTES = 64U;
  static constexpr size_t STREAM_BUF_BYTES = 512U;

  using Param = AtomUartParam;

  LIBXR_PACKED_BEGIN
  struct LIBXR_PACKED RawPacket
  {
    uint8_t prefix;
    uint64_t time : 40;
    uint64_t sync : 40;
    float q0;
    float q1;
    float q2;
    float q3;
    float gx;
    float gy;
    float gz;
    float ax;
    float ay;
    float az;
    float rol;
    float pit;
    float yaw;
    uint8_t crc8;
  };
  LIBXR_PACKED_END
  static_assert(sizeof(RawPacket) == PACKET_BYTES);

  AtomUart(LibXR::UART& uart, LibXR::RamFS& ramfs, const Param& param = {})
      : uart_(std::addressof(uart)),
        param_(param),
        rotation_(param.rotation),
        topic_quat_(LibXR::Topic::CreateTopic<LibXR::Quaternion<float>>(
            param.quat_topic_name)),
        topic_euler_(LibXR::Topic::CreateTopic<LibXR::EulerAngle<float>>(
            param.euler_topic_name)),
        topic_gyro_(LibXR::Topic::CreateTopic<Eigen::Matrix<float, 3, 1>>(
            param.gyro_topic_name)),
        cmd_file_(LibXR::RamFS::CreateFile("atom_uart", CommandFunc, this))
  {
    ASSERT(uart_->read_port_ != nullptr);
    ASSERT(uart_->read_port_->Readable());
    ASSERT(uart_->SetConfig({param_.baudrate, LibXR::UART::Parity::NO_PARITY, 8, 1}) ==
           LibXR::ErrorCode::OK);

    ramfs.Add(cmd_file_);
    rx_thread_.Create<AtomUart*>(this, RxThread, "atom_uart", param_.task_stack_depth,
                                 param_.thread_priority);
  }

  bool IsOnline() const { return online_.load(std::memory_order_acquire); }

  uint32_t GetLastValidAgeMs() const
  {
    if (!has_valid_rx_.load(std::memory_order_acquire))
    {
      return UINT32_MAX;
    }
    return static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds()) -
           last_valid_ms_.load(std::memory_order_acquire);
  }

  void OnMonitor() {}

 private:
  static uint8_t CalculateCrc8(const uint8_t* buf, size_t len, uint8_t crc)
  {
    static constexpr uint8_t CRC8_TAB[256] = {
        0x00, 0x5e, 0xbc, 0xe2, 0x61, 0x3f, 0xdd, 0x83, 0xc2, 0x9c, 0x7e, 0x20,
        0xa3, 0xfd, 0x1f, 0x41, 0x9d, 0xc3, 0x21, 0x7f, 0xfc, 0xa2, 0x40, 0x1e,
        0x5f, 0x01, 0xe3, 0xbd, 0x3e, 0x60, 0x82, 0xdc, 0x23, 0x7d, 0x9f, 0xc1,
        0x42, 0x1c, 0xfe, 0xa0, 0xe1, 0xbf, 0x5d, 0x03, 0x80, 0xde, 0x3c, 0x62,
        0xbe, 0xe0, 0x02, 0x5c, 0xdf, 0x81, 0x63, 0x3d, 0x7c, 0x22, 0xc0, 0x9e,
        0x1d, 0x43, 0xa1, 0xff, 0x46, 0x18, 0xfa, 0xa4, 0x27, 0x79, 0x9b, 0xc5,
        0x84, 0xda, 0x38, 0x66, 0xe5, 0xbb, 0x59, 0x07, 0xdb, 0x85, 0x67, 0x39,
        0xba, 0xe4, 0x06, 0x58, 0x19, 0x47, 0xa5, 0xfb, 0x78, 0x26, 0xc4, 0x9a,
        0x65, 0x3b, 0xd9, 0x87, 0x04, 0x5a, 0xb8, 0xe6, 0xa7, 0xf9, 0x1b, 0x45,
        0xc6, 0x98, 0x7a, 0x24, 0xf8, 0xa6, 0x44, 0x1a, 0x99, 0xc7, 0x25, 0x7b,
        0x3a, 0x64, 0x86, 0xd8, 0x5b, 0x05, 0xe7, 0xb9, 0x8c, 0xd2, 0x30, 0x6e,
        0xed, 0xb3, 0x51, 0x0f, 0x4e, 0x10, 0xf2, 0xac, 0x2f, 0x71, 0x93, 0xcd,
        0x11, 0x4f, 0xad, 0xf3, 0x70, 0x2e, 0xcc, 0x92, 0xd3, 0x8d, 0x6f, 0x31,
        0xb2, 0xec, 0x0e, 0x50, 0xaf, 0xf1, 0x13, 0x4d, 0xce, 0x90, 0x72, 0x2c,
        0x6d, 0x33, 0xd1, 0x8f, 0x0c, 0x52, 0xb0, 0xee, 0x32, 0x6c, 0x8e, 0xd0,
        0x53, 0x0d, 0xef, 0xb1, 0xf0, 0xae, 0x4c, 0x12, 0x91, 0xcf, 0x2d, 0x73,
        0xca, 0x94, 0x76, 0x28, 0xab, 0xf5, 0x17, 0x49, 0x08, 0x56, 0xb4, 0xea,
        0x69, 0x37, 0xd5, 0x8b, 0x57, 0x09, 0xeb, 0xb5, 0x36, 0x68, 0x8a, 0xd4,
        0x95, 0xcb, 0x29, 0x77, 0xf4, 0xaa, 0x48, 0x16, 0xe9, 0xb7, 0x55, 0x0b,
        0x88, 0xd6, 0x34, 0x6a, 0x2b, 0x75, 0x97, 0xc9, 0x4a, 0x14, 0xf6, 0xa8,
        0x74, 0x2a, 0xc8, 0x96, 0x15, 0x4b, 0xa9, 0xf7, 0xb6, 0xe8, 0x0a, 0x54,
        0xd7, 0x89, 0x6b, 0x35};
    while (len-- > 0U)
    {
      crc = CRC8_TAB[(crc ^ *buf++) & 0xFFU];
    }
    return crc;
  }

  static bool IsFinitePacket(const RawPacket& pkt)
  {
    return std::isfinite(pkt.q0) && std::isfinite(pkt.q1) && std::isfinite(pkt.q2) &&
           std::isfinite(pkt.q3) && std::isfinite(pkt.gx) && std::isfinite(pkt.gy) &&
           std::isfinite(pkt.gz) && std::isfinite(pkt.ax) && std::isfinite(pkt.ay) &&
           std::isfinite(pkt.az) && std::isfinite(pkt.rol) && std::isfinite(pkt.pit) &&
           std::isfinite(pkt.yaw);
  }

  static void RxThread(AtomUart* self) { self->RunRxLoop(); }

  void HandleOfflineTimeout(uint32_t now_ms)
  {
    const bool was_online = online_.exchange(false, std::memory_order_acq_rel);
    if (was_online)
    {
      unwrap_init_ = false;
      has_sensor_time_ = false;
      Eigen::Matrix<float, 3, 1> zero_gyro = Eigen::Matrix<float, 3, 1>::Zero();
      topic_gyro_.Publish(zero_gyro);
    }
    (void)now_ms;
  }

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
      const float dyaw =
          std::remainderf(wrapped_yaw - last_wrapped_yaw_, static_cast<float>(LibXR::TWO_PI));
      yaw_total_ += dyaw;
      last_wrapped_yaw_ = wrapped_yaw;
    }

    LibXR::EulerAngle<float> euler_out(zyx.x(), zyx.y(), yaw_total_);

    topic_quat_.Publish(q_aligned, now_us);
    topic_euler_.Publish(euler_out, now_us);
    topic_gyro_.Publish(gyro_aligned, now_us);

    const uint32_t now_ms =
        static_cast<uint32_t>(static_cast<uint64_t>(now_us) / 1000ULL);
    rx_packet_cnt_.fetch_add(1U, std::memory_order_relaxed);
    last_valid_ms_.store(now_ms, std::memory_order_release);
    has_valid_rx_.store(true, std::memory_order_release);
    online_.store(true, std::memory_order_release);
  }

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

      if (CalculateCrc8(&stream_buf_[idx], PACKET_BYTES - 1U, 0xFFU) !=
          stream_buf_[idx + PACKET_BYTES - 1U])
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

  void RunRxLoop()
  {
    LibXR::ReadOperation wait_op(rx_sem_, param_.offline_timeout_ms);
    LibXR::ReadOperation read_op;

    while (true)
    {
      const size_t avail = uart_->read_port_->Size();
      if (avail == 0U)
      {
        const auto wait_err = uart_->Read({nullptr, 0U}, wait_op);
        if ((wait_err != LibXR::ErrorCode::OK) ||
            (GetLastValidAgeMs() > param_.offline_timeout_ms))
        {
          HandleOfflineTimeout(static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds()));
        }
        continue;
      }

      while (uart_->read_port_->Size() > 0U)
      {
        if (stream_len_ >= STREAM_BUF_BYTES)
        {
          // 异常满缓冲保护：保留末尾不足 1 帧字节以继续滑窗
          std::memmove(stream_buf_, &stream_buf_[STREAM_BUF_BYTES - (PACKET_BYTES - 1U)],
                       PACKET_BYTES - 1U);
          stream_len_ = PACKET_BYTES - 1U;
        }
        const size_t space = STREAM_BUF_BYTES - stream_len_;
        const size_t to_read = LibXR::min(uart_->read_port_->Size(), space);
        if (to_read == 0U)
        {
          break;
        }
        if (uart_->Read(LibXR::RawData{&stream_buf_[stream_len_], to_read}, read_op) !=
            LibXR::ErrorCode::OK)
        {
          break;
        }
        stream_len_ += to_read;
        DrainStream(LibXR::Timebase::GetMicroseconds());
      }

      if (GetLastValidAgeMs() > param_.offline_timeout_ms)
      {
        HandleOfflineTimeout(static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds()));
      }
    }
  }

  static int CommandFunc(AtomUart* self, int argc, char** argv)
  {
    UNUSED(argc);
    UNUSED(argv);
    LibXR::STDIO::Printf<"online=%d age_ms=%lu rx=%lu crc_err=%lu bad_val=%lu "
                         "bad_ts=%lu resync=%lu\r\n">(
        self->IsOnline() ? 1 : 0,
        static_cast<unsigned long>(self->GetLastValidAgeMs()),
        static_cast<unsigned long>(self->rx_packet_cnt_.load()),
        static_cast<unsigned long>(self->crc_err_cnt_.load()),
        static_cast<unsigned long>(self->bad_value_cnt_.load()),
        static_cast<unsigned long>(self->bad_time_cnt_.load()),
        static_cast<unsigned long>(self->resync_cnt_.load()));
    return 0;
  }

  LibXR::UART* uart_;
  Param param_;
  LibXR::Quaternion<float> rotation_;

  LibXR::Topic topic_quat_;
  LibXR::Topic topic_euler_;
  LibXR::Topic topic_gyro_;
  LibXR::RamFS::File cmd_file_;
  LibXR::Semaphore rx_sem_;
  LibXR::Thread rx_thread_;

  uint8_t stream_buf_[STREAM_BUF_BYTES]{};
  size_t stream_len_ = 0U;
  bool unwrap_init_ = false;
  float last_wrapped_yaw_ = 0.0f;
  float yaw_total_ = 0.0f;
  bool has_sensor_time_ = false;
  uint64_t last_sensor_time_ = 0ULL;

  std::atomic<bool> online_{false};
  std::atomic<bool> has_valid_rx_{false};
  std::atomic<uint32_t> last_valid_ms_{0U};
  std::atomic<uint32_t> rx_packet_cnt_{0U};
  std::atomic<uint32_t> crc_err_cnt_{0U};
  std::atomic<uint32_t> bad_value_cnt_{0U};
  std::atomic<uint32_t> bad_time_cnt_{0U};
  std::atomic<uint32_t> resync_cnt_{0U};
};
