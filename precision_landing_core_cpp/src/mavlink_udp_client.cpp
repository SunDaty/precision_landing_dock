// [BƯỚC 6 — C++] Giao tiếp MAVLink v2 hướng sự kiện bằng Qt (QUdpSocket + QTimer) + MAVLink C headers.
// - Nhận UDP không chặn qua tín hiệu readyRead (lọc HEARTBEAT đúng để không bị GCS/companion đánh lừa).
// - Phát HEARTBEAT 1 Hz báo Pixhawk máy tính nhúng đang sống và gửi gói LANDING_TARGET khi hợp lệ.
// Xem chi tiết tại STUDY_GUIDE_REAL_SYSTEM.md (Bước 6).

#include "xb_precland/mavlink_udp_client.hpp"

#include <QDateTime>
#include <cstring>

namespace xb_precland {

MavlinkUdpClient::MavlinkUdpClient(std::uint16_t listen_port,
                                   std::uint8_t sysid,
                                   std::uint8_t compid,
                                   QObject *parent)
    : QObject(parent),
      listen_port_(listen_port),
      sysid_(sysid),
      compid_(compid),
      socket_(this),
      hb_timer_(this) {
  // Kết nối sự kiện Qt: có gói UDP đến -> gọi onReadyRead(); mỗi 1 giây -> phát nhịp tim companion.
  connect(&socket_, &QUdpSocket::readyRead, this, &MavlinkUdpClient::onReadyRead);
  connect(&hb_timer_, &QTimer::timeout, this, &MavlinkUdpClient::sendCompanionHeartbeat);
  hb_timer_.setInterval(1000);
}

MavlinkUdpClient::~MavlinkUdpClient() {
  close();
}

bool MavlinkUdpClient::bind() {
  close();
  const bool ok = socket_.bind(QHostAddress::AnyIPv4, listen_port_, QUdpSocket::ShareAddress | QUdpSocket::ReuseAddressHint);
  if (ok) {
    hb_timer_.start();
  }
  return ok;
}

void MavlinkUdpClient::close() {
  hb_timer_.stop();
  if (socket_.state() != QAbstractSocket::UnconnectedState) {
    socket_.close();
  }
  has_peer_ = false;
  state_.connected = false;
}

void MavlinkUdpClient::onReadyRead() {
  while (socket_.hasPendingDatagrams()) {
    QByteArray datagram;
    datagram.resize(static_cast<int>(socket_.pendingDatagramSize()));
    QHostAddress sender;
    quint16 sender_port = 0;
    const qint64 n = socket_.readDatagram(datagram.data(), datagram.size(), &sender, &sender_port);
    if (n <= 0) {
      continue;
    }

    // Đọc từng byte qua bộ phân tích trạng thái MAVLink v2 để tự ghép gói tin hoàn chỉnh.
    for (qint64 i = 0; i < n; ++i) {
      mavlink_message_t msg;
      if (mavlink_parse_char(MAVLINK_COMM_0, static_cast<uint8_t>(datagram.at(static_cast<int>(i))), &msg, &parse_status_)) {
        if (msg.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
          mavlink_heartbeat_t hb;
          mavlink_msg_heartbeat_decode(&msg, &hb);
          // Filter out GCS & non-autopilot heartbeats (per MAVLink Heartbeat Protocol / NotebookLM).
          if (hb.autopilot != MAV_AUTOPILOT_INVALID && hb.type != MAV_TYPE_GCS) {
            const bool first_connect = !has_peer_;
            peer_addr_ = sender;
            peer_port_ = sender_port;
            has_peer_ = true;
            state_.target_sysid = msg.sysid;
            state_.target_compid = msg.compid;
            state_.mav_type = hb.type;
            state_.custom_mode = hb.custom_mode;
            state_.armed = (hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
            state_.connected = true;
            state_.last_heartbeat_ms = static_cast<std::uint64_t>(QDateTime::currentMSecsSinceEpoch());
            if (first_connect) {
              requestDataStreams(50);
            }
            emit heartbeatReceived(state_);
          }
        } else {
          handleMessage(msg);
        }
      }
    }
  }
}

// Giải mã các gói telemetry phụ trợ từ Pixhawk: góc nghiêng, độ cao, tọa độ NED và kênh RC (ch7).
void MavlinkUdpClient::handleMessage(const mavlink_message_t &msg) {
  switch (msg.msgid) {
    case MAVLINK_MSG_ID_ATTITUDE: {
      mavlink_attitude_t att;
      mavlink_msg_attitude_decode(&msg, &att);
      state_.roll_rad = att.roll;
      state_.pitch_rad = att.pitch;
      state_.yaw_rad = att.yaw;
      state_.roll_speed_rads = att.rollspeed;
      state_.pitch_speed_rads = att.pitchspeed;
      state_.yaw_speed_rads = att.yawspeed;
      state_.last_attitude_ms = static_cast<std::uint64_t>(QDateTime::currentMSecsSinceEpoch());
      break;
    }
    case MAVLINK_MSG_ID_GLOBAL_POSITION_INT: {
      mavlink_global_position_int_t gp;
      mavlink_msg_global_position_int_decode(&msg, &gp);
      state_.rel_alt_m = static_cast<double>(gp.relative_alt) / 1000.0;
      break;
    }
    case MAVLINK_MSG_ID_LOCAL_POSITION_NED: {
      mavlink_local_position_ned_t lp;
      mavlink_msg_local_position_ned_decode(&msg, &lp);
      state_.pos_n_m = lp.x;
      state_.pos_e_m = lp.y;
      state_.pos_d_m = lp.z;
      state_.vel_n_ms = lp.vx;
      state_.vel_e_ms = lp.vy;
      state_.vel_d_ms = lp.vz;
      state_.last_local_pos_ms = static_cast<std::uint64_t>(QDateTime::currentMSecsSinceEpoch());
      break;
    }
    case MAVLINK_MSG_ID_RC_CHANNELS: {
      mavlink_rc_channels_t rc;
      mavlink_msg_rc_channels_decode(&msg, &rc);
      state_.rc_channels[1] = rc.chan1_raw;
      state_.rc_channels[2] = rc.chan2_raw;
      state_.rc_channels[3] = rc.chan3_raw;
      state_.rc_channels[4] = rc.chan4_raw;
      state_.rc_channels[5] = rc.chan5_raw;
      state_.rc_channels[6] = rc.chan6_raw;
      state_.rc_channels[7] = rc.chan7_raw;
      state_.rc_channels[8] = rc.chan8_raw;
      state_.rc_channels[9] = rc.chan9_raw;
      state_.rc_channels[10] = rc.chan10_raw;
      break;
    }
    default:
      break;
  }
}

bool MavlinkUdpClient::writeMessage(const mavlink_message_t &msg) {
  if (!has_peer_) {
    return false;
  }
  uint8_t buf[MAVLINK_MAX_PACKET_LEN];
  const uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
  return socket_.writeDatagram(reinterpret_cast<const char *>(buf), len, peer_addr_, peer_port_) == len;
}

// Gửi nhịp tim 1 Hz báo Pixhawk rằng máy tính nhúng (MAV_TYPE_ONBOARD_CONTROLLER) vẫn hoạt động bình thường.
void MavlinkUdpClient::sendCompanionHeartbeat() {
  if (!has_peer_) {
    return;
  }
  mavlink_message_t msg;
  mavlink_msg_heartbeat_pack(
      sysid_,
      compid_,
      &msg,
      MAV_TYPE_ONBOARD_CONTROLLER,
      MAV_AUTOPILOT_INVALID,
      0,
      0,
      MAV_STATE_ACTIVE);
  writeMessage(msg);
  if (state_.last_local_pos_ms == 0) {
    requestDataStreams(50);
  }
}

bool MavlinkUdpClient::requestDataStreams(std::uint16_t rate_hz) {
  if (!has_peer_) {
    return false;
  }
  const struct StreamReq {
    std::uint8_t id;
    std::uint16_t hz;
  } reqs[] = {
      {MAV_DATA_STREAM_POSITION, rate_hz},
      {MAV_DATA_STREAM_EXTRA1, rate_hz},
      {MAV_DATA_STREAM_EXTENDED_STATUS, 10},
      {MAV_DATA_STREAM_RC_CHANNELS, 10},
  };
  bool all_ok = true;
  for (const auto &r : reqs) {
    mavlink_message_t msg;
    mavlink_msg_request_data_stream_pack(
        sysid_,
        compid_,
        &msg,
        state_.target_sysid,
        state_.target_compid,
        r.id,
        r.hz,
        1);
    all_ok = writeMessage(msg) && all_ok;
  }
  return all_ok;
}

// Đóng gói & gửi MAVLink v2 LANDING_TARGET (MAV_FRAME_BODY_FRD, position_valid = 1) tới ArduPilot AC_PrecLand.
bool MavlinkUdpClient::sendLandingTarget(const LandingTargetMeasurement &meas, double timestamp_s) {
  if (!has_peer_) {
    return false;
  }
  const uint64_t ts_usec = static_cast<uint64_t>(timestamp_s * 1e6);
  const float q[4] = {1.0f, 0.0f, 0.0f, 0.0f};
  mavlink_message_t msg;
  mavlink_msg_landing_target_pack(
      sysid_,
      compid_,
      &msg,
      ts_usec,
      0,
      MAV_FRAME_BODY_FRD,
      static_cast<float>(meas.angle_x_rad),
      static_cast<float>(meas.angle_y_rad),
      static_cast<float>(meas.distance_m),
      0.0f,
      0.0f,
      static_cast<float>(meas.x_frd_m),
      static_cast<float>(meas.y_frd_m),
      static_cast<float>(meas.z_frd_m),
      q,
      LANDING_TARGET_TYPE_VISION_FIDUCIAL,
      1);
  return writeMessage(msg);
}

bool MavlinkUdpClient::sendVelocityNed(float vn, float ve, float vd, float yaw_rad) {
  if (!has_peer_) {
    return false;
  }
  // POS_IGNORE (0x0007) | ACC_IGNORE (0x01C0) | YAW_RATE_IGNORE (0x0800) = 0x09C7
  constexpr uint16_t kTypeMask = 0x09C7;
  mavlink_message_t msg;
  mavlink_msg_set_position_target_local_ned_pack(
      sysid_,
      compid_,
      &msg,
      0,
      state_.target_sysid,
      state_.target_compid,
      MAV_FRAME_LOCAL_NED,
      kTypeMask,
      0.0f, 0.0f, 0.0f,
      vn, ve, vd,
      0.0f, 0.0f, 0.0f,
      yaw_rad, 0.0f);
  return writeMessage(msg);
}

bool MavlinkUdpClient::sendVelAccelNed(
    float vn, float ve, float vd,
    float an, float ae, float ad,
    float yaw_rad) {
  if (!has_peer_) {
    return false;
  }
  // POS_IGNORE (0x0007) | YAW_RATE_IGNORE (0x0800) = 0x0807
  // (VEL_IGNORE=0, ACC_IGNORE=0, FORCE_SET=0, YAW_IGNORE=0 -> ModeGuided::set_vel_accel_NED_m)
  constexpr uint16_t kTypeMask = 0x0807;
  mavlink_message_t msg;
  mavlink_msg_set_position_target_local_ned_pack(
      sysid_,
      compid_,
      &msg,
      0,
      state_.target_sysid,
      state_.target_compid,
      MAV_FRAME_LOCAL_NED,
      kTypeMask,
      0.0f, 0.0f, 0.0f,
      vn, ve, vd,
      an, ae, ad,
      yaw_rad, 0.0f);
  return writeMessage(msg);
}

bool MavlinkUdpClient::sendPositionNed(float n, float e, float d, float yaw_rad) {
  if (!has_peer_) {
    return false;
  }
  constexpr uint16_t kTypeMask = 0x0DF8;  // position + yaw (ignore vel, acc, yaw_rate)
  mavlink_message_t msg;
  mavlink_msg_set_position_target_local_ned_pack(
      sysid_,
      compid_,
      &msg,
      0,
      state_.target_sysid,
      state_.target_compid,
      MAV_FRAME_LOCAL_NED,
      kTypeMask,
      n, e, d,
      0.0f, 0.0f, 0.0f,
      0.0f, 0.0f, 0.0f,
      yaw_rad, 0.0f);
  return writeMessage(msg);
}

bool MavlinkUdpClient::sendSetMode(std::uint32_t custom_mode) {
  if (!has_peer_) {
    return false;
  }
  mavlink_message_t msg;
  mavlink_msg_set_mode_pack(
      sysid_,
      compid_,
      &msg,
      state_.target_sysid,
      MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
      custom_mode);
  return writeMessage(msg);
}

bool MavlinkUdpClient::sendArmDisarm(bool arm, bool force) {
  if (!has_peer_) {
    return false;
  }
  mavlink_message_t msg;
  mavlink_msg_command_long_pack(
      sysid_,
      compid_,
      &msg,
      state_.target_sysid,
      state_.target_compid,
      MAV_CMD_COMPONENT_ARM_DISARM,
      0,
      arm ? 1.0f : 0.0f,
      force ? 21196.0f : 0.0f,
      0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
  return writeMessage(msg);
}

}  // namespace xb_precland
