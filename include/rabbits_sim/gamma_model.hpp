// gamma の偽ファーム: ファーム（gamma_turret_fw の Controller）がやる変換を rabcl の同じ部品で再現し、
// 関節角を返す。モータは指令に即応答（脚のランプだけが時間変化を作る）。
// IMU は、外から姿勢を渡されたときだけ使う（SetImu。bag の焼き込み用）。渡されなければ、無い前提で旋回速度を積分する。
// 定数は GammaConfig（値は config/gamma.yaml。gamma_turret_fw の src/robot.hpp と対で更新する）
#ifndef RABBITS_SIM__GAMMA_MODEL_HPP_
#define RABBITS_SIM__GAMMA_MODEL_HPP_

#include <cstdint>

#include <rabcl/controller/body_attitude.hpp>
#include <rabcl/controller/body_posture.hpp>
#include <rabcl/controller/command_watchdog.hpp>
#include <rabcl/controller/gimbal.hpp>
#include <rabcl/controller/leg_damper.hpp>
#include <rabcl/controller/omni_drive.hpp>

#include "rabbits_sim/robot_model.hpp"

namespace rabbits_sim
{

struct GammaConfig
{
  rabcl::BodyPostureConfig posture;  // 脚リンクの寸法と車高の範囲（rabbits_description の config/gamma_linkage.yaml）
  float leg_ramp_rate;      // [rad/s]
  double wheel_d;           // [m]
  double body_d;            // [m]
  float wheel_sign;         // 車輪の回転向き（ファームの WHEEL_SIGN）
  float wheel_vel_max;      // [rad/s] 車輪 1 つの指令の上限（ファームの WHEEL_VEL_MAX）。超えるときは並進分だけ縮める
  float chassis_vel_max;    // [m/s]
  float chassis_rot_max;    // [rad/s]
  float chassis_rot_sign;   // ミキサーに渡す旋回速度の符号（ファームの CHASSIS_ROT_SIGN）。胴体の向きの積分には掛けない
  float spin_speed;         // [rad/s] 無限回転
  float watchdog_s;         // [s] 途絶判定
  float pitch_min;          // [rad] 首 Pitch の可動角（ファームの PITCH_MIN / MAX。見上げ −15°、見下ろし +30°）
  float pitch_max;
};

class GammaModel : public RobotModel
{
public:
  // 関節番号（rabbits_bridge config/gamma.yaml の並び）
  enum Joint : uint8_t
  {
    YAW = 0,
    PITCH,
    ROLL,
    WHEEL_FR,
    WHEEL_FL,
    WHEEL_BR,
    WHEEL_BL,
    LEG_FR,
    LEG_FL,
    LEG_BR,
    LEG_BL,
    JOINT_COUNT
  };
  enum Mode : uint8_t
  {
    MODE_LOAD = 0,
    MODE_FIRE,
    MODE_SPEED,
    MODE_CHASSIS,
    MODE_STABILIZE,
    MODE_COUNT
  };

  explicit GammaModel(const GammaConfig & config);

  uint8_t joint_count() const override {return JOINT_COUNT;}
  const char * firmware_id() const override {return "gammasm";}  // 7 文字（INFO は 8 B、末尾 0 埋め）
  void SetChassisVel(const rabcl::protocol::ChassisVel & vel) override;
  void SetBodyPose(const rabcl::protocol::BodyPose & pose) override;
  void SetJointCmd(const rabcl::protocol::JointCmd & cmd) override;
  void SetMode(const rabcl::protocol::ModeCmd & mode) override;
  void OnCommandReceived(double now_s) override;
  void Update(double now_s, double dt) override;
  void GetJointStates(rabcl::protocol::JointState * out) const override;
  // 車輪は常に（velocity）、脚は BODY_POSE を受けてから（ランプ後の目標）、首 Yaw / Pitch はそれぞれの JOINT_CMD を
  // 受けてから（Pitch は可動角にクランプした目標）。Roll はモータが無いので入らない。effort は 0
  uint8_t GetMotorCommands(rabcl::protocol::MotorCommand * out) const override;
  uint32_t error_flags() const override;

  // IMU の姿勢と、その計測時刻の首の実角を渡す。次の Update() で 1 回だけ使う。
  // 渡している間は、実ファームと同じく、安定化モードが入っていれば胴体の向きを IMU から取る
  void SetImu(const rabcl::Attitude & attitude, const rabcl::NeckAngles & neck);
  // IMU が途絶えた。次に SetImu() を呼ぶまで、旋回速度の積分に戻る
  void ClearImu();

  float joint_angle(uint8_t id) const;
  bool command_lost() const {return lost_;}

private:
  static constexpr float MAX_DT_S = 0.05f;  // ファームと同じ上限
  static constexpr uint32_t ERROR_IMU_INVALID = 1u << 4;
  static constexpr uint32_t ERROR_CMD_LOST = 1u << 5;

  float ChassisWz() const;

  GammaConfig config_;
  rabcl::OmniDrive omni_;
  rabcl::BodyPosture posture_;
  rabcl::LegDamper legs_[4];
  rabcl::BodyAttitude attitude_;
  rabcl::Gimbal gimbal_;
  rabcl::CommandWatchdog watchdog_;

  rabcl::protocol::ChassisVel chassis_vel_ = {};
  rabcl::protocol::BodyPose body_pose_ = {};
  bool body_pose_present_ = false;
  float neck_cmd_[3] = {0.0f, 0.0f, 0.0f};  // yaw, pitch, roll の JOINT_CMD
  bool yaw_cmd_present_ = false;
  bool pitch_cmd_present_ = false;
  bool infinite_rotation_ = false;
  uint8_t stabilize_ = 1;       // 安定化モード。既定は入（ファームと同じ）
  rabcl::Attitude imu_attitude_ = {0.0f, 0.0f, 0.0f};
  rabcl::NeckAngles imu_neck_ = {0.0f, 0.0f, 0.0f};
  bool imu_present_ = false;    // SetImu() を受けていて、ClearImu() されていない
  bool imu_fresh_ = false;      // まだ Update() で使っていないサンプルがある
  bool imu_used_ = false;       // 前の Update() で IMU を使った
  bool lost_ = true;

  float angle_[JOINT_COUNT] = {};
  float velocity_[JOINT_COUNT] = {};
};

}  // namespace rabbits_sim

#endif  // RABBITS_SIM__GAMMA_MODEL_HPP_
