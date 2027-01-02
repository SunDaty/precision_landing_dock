#pragma once

#include <QHostAddress>
#include <QObject>
#include <QTimer>
#include <QUdpSocket>

#include <cstdint>
#include <map>
#include <string>

#include <ardupilotmega/mavlink.h>

#include "xb_precland/transforms.hpp"

namespace xb_precland {

struct VehicleState {
  bool connected = false;
  bool armed = false;
  std::uint32_t custom_mode = 0;
  std::uint8_t mav_type = 0;
  std::uint8_t target_sysid = 1;
  std::uint8_t target_compid = 1;
  double roll_rad = 0.0;
  double pitch_rad = 0.0;
  double yaw_rad = 0.0;
  double rel_alt_m = 0.0;
  double pos_n_m = 0.0;
  double pos_e_m = 0.0;
  double pos_d_m = 0.0;
  double vel_n_ms = 0.0;
  double vel_e_ms = 0.0;
  double vel_d_ms = 0.0;
  double roll_speed_rads = 0.0;
  double pitch_speed_rads = 0.0;
  double yaw_speed_rads = 0.0;
  std::map<int, int> rc_channels;
  std::uint64_t last_heartbeat_ms = 0;
  std::uint64_t last_attitude_ms = 0;
  std::uint64_t last_local_pos_ms = 0;
};

class MavlinkUdpClient : public QObject {
  Q_OBJECT

 public:
  explicit MavlinkUdpClient(std::uint16_t listen_port = 14560,
                            std::uint8_t sysid = 245,
                            std::uint8_t compid = MAV_COMP_ID_ONBOARD_COMPUTER,
                            QObject *parent = nullptr);
  ~MavlinkUdpClient() override;

  bool bind();
  void close();

  const VehicleState &vehicleState() const { return state_; }
  bool isLandMode() const { return state_.connected && state_.custom_mode == 9; }    // ArduCopter LAND=9
  bool isGuidedMode() const { return state_.connected && state_.custom_mode == 4; }  // ArduCopter GUIDED=4

  bool sendLandingTarget(const LandingTargetMeasurement &meas, double timestamp_s);
  bool requestDataStreams(std::uint16_t rate_hz = 50);

  // GUIDED / full_offboard MAVLink v2 helpers
  bool sendVelocityNed(float vn, float ve, float vd, float yaw_rad);
  bool sendVelAccelNed(float vn, float ve, float vd, float an, float ae, float ad, float yaw_rad);
  bool sendPositionNed(float n, float e, float d, float yaw_rad);
  bool sendSetMode(std::uint32_t custom_mode);
  bool sendArmDisarm(bool arm, bool force = false);

 signals:
  void heartbeatReceived(const xb_precland::VehicleState &state);

 private slots:
  void onReadyRead();
  void sendCompanionHeartbeat();

 private:
  void handleMessage(const mavlink_message_t &msg);
  bool writeMessage(const mavlink_message_t &msg);

  std::uint16_t listen_port_;
  std::uint8_t sysid_;
  std::uint8_t compid_;
  QUdpSocket socket_;
  QTimer hb_timer_;
  QHostAddress peer_addr_;
  std::uint16_t peer_port_ = 0;
  bool has_peer_ = false;
  mavlink_status_t parse_status_{};
  VehicleState state_;
};

}  // namespace xb_precland
