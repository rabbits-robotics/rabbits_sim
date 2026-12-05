#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>

#include <rabcl/controller/leg_linkage.hpp>
#include <rabcl/controller/omni_drive.hpp>
#include <rabcl/protocol/protocol.hpp>
#include <rabcl/utils/utils.hpp>

#include "rabbits_sim/gamma_model.hpp"

namespace rabbits_sim
{

namespace proto = rabcl::protocol;

// 関節番号（rabbits_bridge config/gamma.yaml の並び）
constexpr uint8_t YAW = 0;
constexpr uint8_t PITCH = 1;
constexpr uint8_t ROLL = 2;
constexpr uint8_t WHEEL_FR = 3;
constexpr uint8_t WHEEL_BL = 6;
constexpr uint8_t LEG_FR = 7;
constexpr uint8_t LEG_FL = 8;
constexpr uint8_t LEG_BR = 9;
constexpr uint8_t LEG_BL = 10;
constexpr uint8_t MODE_CHASSIS = 3;
constexpr uint8_t MODE_STABILIZE = 4;
constexpr float PI = static_cast<float>(M_PI);
constexpr uint32_t FLAG_IMU_INVALID = 1u << 4;
constexpr uint32_t FLAG_CMD_LOST = 1u << 5;

// gamma の寸法（rabbits_description config/gamma_linkage.yaml と同じ）
constexpr rabcl::LegLinkageConfig LINKAGE = {
  0.041f, 1.0471976f, 0.03975f, 0.060f, -0.026f, -0.049f, 0.0f, 0.0175f, 0.0383f, -0.044f,
  1.5707963f};
constexpr float DROP_MIN = 0.06906f;  // θ 0.15 rad
constexpr float DROP_MAX = 0.11527f;  // θ 1.42 rad

GammaConfig TestConfig()
{
  GammaConfig c = {};
  c.posture.linkage = LINKAGE;
  c.posture.drop_min = DROP_MIN;
  c.posture.drop_max = DROP_MAX;
  c.posture.tilt_radius = 0.164f;
  c.posture.leg_azimuth[0] = -PI / 4.0f;
  c.posture.leg_azimuth[1] = PI / 4.0f;
  c.posture.leg_azimuth[2] = -3.0f * PI / 4.0f;
  c.posture.leg_azimuth[3] = 3.0f * PI / 4.0f;
  c.leg_ramp_rate = 0.5f;
  c.wheel_d = 0.075;
  c.body_d = 0.328;
  c.wheel_sign = -1.0f;
  c.chassis_vel_max = 1.0f;
  c.chassis_rot_max = 3.0f;
  c.spin_speed = 5.0f;
  c.chassis_rot_sign = 1.0f;   // 既存のテストは符号なし・上限なしで見る。符号と上限は専用のテストで
  c.wheel_vel_max = 1000.0f;
  c.watchdog_s = 0.5f;
  c.pitch_min = -PI / 12.0f;
  c.pitch_max = PI / 6.0f;
  return c;
}

class GammaModelTest : public ::testing::Test
{
protected:
  static constexpr double DT = 0.01;

  void SendChassisVel(float vx, float vy, float wz)
  {
    model_.SetChassisVel({vx, vy, wz});
    model_.OnCommandReceived(now_);
  }
  void SendBodyPose(float h, float roll, float pitch)
  {
    model_.SetBodyPose({h, roll, pitch});
    model_.OnCommandReceived(now_);
  }
  void SendJointCmd(uint8_t id, float pos)
  {
    proto::JointCmd cmd = {};
    cmd.id = id;
    cmd.position = pos;
    model_.SetJointCmd(cmd);
    model_.OnCommandReceived(now_);
  }
  void SendMode(uint8_t id, uint8_t value)
  {
    model_.SetMode({id, value});
    model_.OnCommandReceived(now_);
  }
  // 指令を送り続けながら seconds 進める
  void StepAlive(double seconds)
  {
    const int n = static_cast<int>(std::lround(seconds / DT));
    for (int i = 0; i < n; ++i) {
      now_ += DT;
      model_.OnCommandReceived(now_);
      model_.Update(now_, DT);
    }
  }
  // 指令を止めて seconds 進める（途絶）
  void Step(double seconds)
  {
    const int n = static_cast<int>(std::lround(seconds / DT));
    for (int i = 0; i < n; ++i) {
      now_ += DT;
      model_.Update(now_, DT);
    }
  }
  float Angle(uint8_t id) const {return model_.joint_angle(id);}
  // 脚のモータ角を車輪の下がり [m] に戻す
  float Drop(uint8_t id) const
  {
    rabcl::LegLinkage link(LINKAGE);
    rabcl::LegPose p;
    EXPECT_TRUE(link.Forward(Angle(id), p));
    return p.wheel_drop;
  }
  float Velocity(uint8_t id) const
  {
    proto::JointState js[11];
    model_.GetJointStates(js);
    return js[id].velocity;
  }

  GammaModel model_{TestConfig()};
  double now_ = 0.0;
};

TEST_F(GammaModelTest, StartsAtLowestHeightAndZeroNeck)
{
  EXPECT_EQ(model_.joint_count(), 11);
  EXPECT_STREQ(model_.firmware_id(), "gammasm");
  EXPECT_LE(std::strlen(model_.firmware_id()), 7u);  // INFO の firmware_id[8] に NUL 終端で収まる
  for (uint8_t id = LEG_FR; id <= LEG_BL; ++id) {
    EXPECT_FLOAT_EQ(Angle(id), 0.0f);  // モータ原点（メカスト）= 実機と同じ
  }
  for (uint8_t id = YAW; id <= WHEEL_BL; ++id) {
    EXPECT_FLOAT_EQ(Angle(id), 0.0f);
  }
  proto::JointState js[11];
  model_.GetJointStates(js);
  EXPECT_EQ(js[10].id, 10);
  EXPECT_FLOAT_EQ(js[10].position, 0.0f);
}

TEST_F(GammaModelTest, StartsAtLowestHeightAndRampsToBodyPostureTarget)
{
  Step(0.1);  // BODY_POSE 無しでは動かない
  EXPECT_FLOAT_EQ(Angle(LEG_FR), 0.0f);
  SendBodyPose(0.0f, 0.0f, 0.0f);  // 車高 0 = θ 0.15 へ ramp_rate 0.5 rad/s で
  StepAlive(0.1);
  EXPECT_NEAR(Angle(LEG_FR), 0.05f, 1e-3f);
  StepAlive(1.0);
  EXPECT_NEAR(Angle(LEG_FR), 0.15f, 1e-3f);
}

TEST_F(GammaModelTest, BodyHeightRampsToBodyPostureTarget)
{
  SendBodyPose(1.0f, 0.0f, 0.0f);
  StepAlive(0.5);
  for (uint8_t id = LEG_FR; id <= LEG_BL; ++id) {
    EXPECT_GT(Angle(id), 0.0f);
    EXPECT_LT(Angle(id), 1.42f);
  }
  StepAlive(3.0);
  for (uint8_t id = LEG_FR; id <= LEG_BL; ++id) {
    EXPECT_NEAR(Angle(id), 1.42f, 1e-3f);
  }
  SendBodyPose(0.0f, 0.0f, 0.0f);
  StepAlive(3.0);
  for (uint8_t id = LEG_FR; id <= LEG_BL; ++id) {
    EXPECT_NEAR(Angle(id), 0.15f, 1e-3f);
  }
}

// 傾きは片側下げ（rabcl test_body_posture と同じ数値）: 車高 0.75 の下がり 0.103718 に高い側を置き、
// 下がる側だけ 2 × 0.011597 下げる
TEST_F(GammaModelTest, RollPositiveLowersRightLegs)
{
  SendBodyPose(0.75f, 0.1f, 0.0f);
  StepAlive(3.0);
  EXPECT_NEAR(Drop(LEG_FR), 0.080524f, 1e-4f);
  EXPECT_NEAR(Drop(LEG_FL), 0.103718f, 1e-4f);
  EXPECT_NEAR(Drop(LEG_BR), 0.080524f, 1e-4f);
  EXPECT_NEAR(Drop(LEG_BL), 0.103718f, 1e-4f);
}

TEST_F(GammaModelTest, PitchIsCameraFrameWhenYawIs90deg)
{
  SendJointCmd(YAW, PI / 2.0f);
  StepAlive(0.1);
  ASSERT_NEAR(Angle(YAW), PI / 2.0f, 1e-5f);
  SendBodyPose(0.75f, 0.0f, 0.1f);  // カメラの前下がり = 車体の左下がり
  StepAlive(3.0);
  EXPECT_NEAR(Drop(LEG_FR), 0.103718f, 1e-4f);
  EXPECT_NEAR(Drop(LEG_FL), 0.080524f, 1e-4f);
  EXPECT_NEAR(Drop(LEG_BR), 0.103718f, 1e-4f);
  EXPECT_NEAR(Drop(LEG_BL), 0.080524f, 1e-4f);
}

TEST_F(GammaModelTest, ForwardVelocitySpinsWheels)
{
  SendChassisVel(0.5f, 0.0f, 0.0f);
  StepAlive(1.0);
  rabcl::OmniDrive omni(0.075, 0.328);  // TestConfig と同じ
  double w[4];
  omni.CalcVel(0.5, 0.0, 0.0, w[0], w[1], w[2], w[3], 0.0);
  for (uint8_t i = 0; i < 4; ++i) {
    const float omega = -1.0f * static_cast<float>(w[i]);
    EXPECT_NEAR(Angle(WHEEL_FR + i), rabcl::Utils::WrapPi(omega * 1.0f), 1e-3f) << "wheel " << i;
    EXPECT_NEAR(Velocity(WHEEL_FR + i), omega, 1e-4f) << "wheel " << i;
    EXPECT_NE(omega, 0.0f);
  }
}

TEST_F(GammaModelTest, WheelAngleWrapsWithinPi)
{
  SendChassisVel(1.0f, 0.0f, 0.0f);
  StepAlive(10.0);
  for (uint8_t id = WHEEL_FR; id <= WHEEL_BL; ++id) {
    EXPECT_LE(std::fabs(Angle(id)), PI);
  }
}

TEST_F(GammaModelTest, InfiniteRotationSpinsWhenStopped)
{
  SendChassisVel(0.0f, 0.0f, 0.0f);
  SendMode(MODE_CHASSIS, 1);
  StepAlive(0.5);
  for (uint8_t id = WHEEL_FR; id <= WHEEL_BL; ++id) {
    EXPECT_GT(std::fabs(Velocity(id)), 1.0f);
  }
}

TEST_F(GammaModelTest, LossStopsWheelsAndFlags)
{
  SendChassisVel(1.0f, 0.0f, 0.0f);
  StepAlive(0.2);
  EXPECT_FALSE(model_.command_lost());
  EXPECT_EQ(model_.error_flags(), FLAG_IMU_INVALID);
  Step(0.6);
  EXPECT_TRUE(model_.command_lost());
  EXPECT_EQ(model_.error_flags(), FLAG_IMU_INVALID | FLAG_CMD_LOST);
  for (uint8_t id = WHEEL_FR; id <= WHEEL_BL; ++id) {
    EXPECT_FLOAT_EQ(Velocity(id), 0.0f);
  }
}

TEST_F(GammaModelTest, LossKeepsRampingToLastPoseAndResumes)
{
  SendBodyPose(1.0f, 0.0f, 0.0f);
  StepAlive(0.2);
  Step(3.0);  // 途絶中も最後の BODY_POSE へ進み切る
  EXPECT_TRUE(model_.command_lost());
  for (uint8_t id = LEG_FR; id <= LEG_BL; ++id) {
    EXPECT_NEAR(Angle(id), 1.42f, 1e-3f);
  }
  SendBodyPose(0.0f, 0.0f, 0.0f);
  StepAlive(0.1);
  EXPECT_FALSE(model_.command_lost());
  for (uint8_t id = LEG_FR; id <= LEG_BL; ++id) {
    EXPECT_LT(Angle(id), 1.42f);
  }
}

TEST_F(GammaModelTest, YawFollowsJointCmd)
{
  SendJointCmd(YAW, 0.5f);
  StepAlive(0.05);
  EXPECT_NEAR(Angle(YAW), 0.5f, 1e-5f);
}

TEST_F(GammaModelTest, YawCountersBodyRotation)
{
  SendJointCmd(YAW, 0.0f);
  SendMode(MODE_CHASSIS, 1);
  StepAlive(0.1);  // 胴体は spin_speed で 0.5 rad 回る → 首は −0.5
  EXPECT_NEAR(Angle(YAW), -0.5f, 1e-3f);
}

TEST_F(GammaModelTest, YawTurnsWithBodyOnNormalRotation)
{
  SendJointCmd(YAW, 0.3f);
  SendChassisVel(0.0f, 0.0f, 1.0f);  // L2 / R2 の旋回: 胴体は回るが首は胴体基準の目標のまま
  StepAlive(0.5);
  EXPECT_NEAR(Angle(YAW), 0.3f, 1e-5f);
}

TEST_F(GammaModelTest, YawCountersOnlyInfiniteRotationPart)
{
  SendJointCmd(YAW, 0.0f);
  SendChassisVel(0.0f, 0.0f, 1.0f);
  StepAlive(0.5);  // 普通の旋回: 首は 0 のまま
  EXPECT_NEAR(Angle(YAW), 0.0f, 1e-5f);
  SendMode(MODE_CHASSIS, 1);
  StepAlive(0.1);  // 無限回転中は (spin_speed + 1.0) × 0.1 だけ逆回り
  EXPECT_NEAR(Angle(YAW), -0.6f, 1e-3f);
  SendMode(MODE_CHASSIS, 0);
  StepAlive(0.5);  // 抜けたら据え置き
  EXPECT_NEAR(Angle(YAW), -0.6f, 1e-3f);
}

TEST_F(GammaModelTest, PitchFollowsJointCmdWithinLimitsAndRollStaysZero)
{
  StepAlive(DT);
  EXPECT_FLOAT_EQ(Angle(PITCH), 0.0f);  // JOINT_CMD が来るまで 0（ファームはトルクを出さない）

  SendJointCmd(PITCH, 0.3f);
  StepAlive(DT);
  EXPECT_FLOAT_EQ(Angle(PITCH), 0.3f);  // モータは即応答

  SendJointCmd(PITCH, 1.0f);
  StepAlive(DT);
  EXPECT_NEAR(Angle(PITCH), PI / 6.0f, 1e-6f);  // 見下ろし +30° で止まる（ファームのクランプと同じ）

  SendJointCmd(PITCH, -0.5f);
  StepAlive(DT);
  EXPECT_NEAR(Angle(PITCH), -PI / 12.0f, 1e-6f);  // 見上げ −15°

  SendJointCmd(ROLL, 0.2f);
  StepAlive(DT);
  EXPECT_FLOAT_EQ(Angle(ROLL), 0.0f);  // ロール軸は無い
}

TEST_F(GammaModelTest, JointCmdForNonNeckIsIgnored)
{
  SendJointCmd(LEG_FR, 1.0f);
  StepAlive(0.5);
  EXPECT_FLOAT_EQ(Angle(LEG_FR), 0.0f);
}

TEST_F(GammaModelTest, MotorCommandsExcludeLegsAndYawBeforeCommands)
{
  Step(DT);
  proto::MotorCommand cmds[proto::MAX_MOTOR_COMMANDS];
  const uint8_t n = model_.GetMotorCommands(cmds);
  for (uint8_t i = 0; i < n; ++i) {
    EXPECT_GE(cmds[i].id, WHEEL_FR);  // 脚は BODY_POSE 未受信、Yaw は JOINT_CMD 未受信なので入らない
    EXPECT_LE(cmds[i].id, WHEEL_BL);
  }
  EXPECT_EQ(n, 4);  // 車輪 4 つだけ
}

TEST_F(GammaModelTest, MotorCommandsCarryRampedLegTarget)
{
  SendBodyPose(1.0f, 0.0f, 0.0f);
  StepAlive(DT);  // ランプの 1 ステップ
  proto::MotorCommand cmds[proto::MAX_MOTOR_COMMANDS];
  const uint8_t n = model_.GetMotorCommands(cmds);
  bool found = false;
  for (uint8_t i = 0; i < n; ++i) {
    if (cmds[i].id == LEG_FR) {
      found = true;
      // 偽ファームのモータは即応答 = ランプ後の目標と関節角が同じ
      EXPECT_FLOAT_EQ(cmds[i].position, Angle(LEG_FR));
      EXPECT_GT(cmds[i].position, 0.0f);
      EXPECT_FLOAT_EQ(cmds[i].velocity, 0.0f);
      EXPECT_FLOAT_EQ(cmds[i].effort, 0.0f);
    }
  }
  EXPECT_TRUE(found);
  EXPECT_EQ(n, 8);  // 車輪 4 + 脚 4
}

TEST_F(GammaModelTest, MotorCommandsCarryWheelVelocity)
{
  SendChassisVel(0.5f, 0.0f, 0.0f);
  StepAlive(DT);
  proto::MotorCommand cmds[proto::MAX_MOTOR_COMMANDS];
  const uint8_t n = model_.GetMotorCommands(cmds);
  bool found = false;
  for (uint8_t i = 0; i < n; ++i) {
    if (cmds[i].id == WHEEL_FR) {
      found = true;
      EXPECT_FLOAT_EQ(cmds[i].position, 0.0f);
      EXPECT_FLOAT_EQ(cmds[i].velocity, Velocity(WHEEL_FR));
      EXPECT_NE(cmds[i].velocity, 0.0f);
    }
  }
  EXPECT_TRUE(found);
}

TEST_F(GammaModelTest, MotorCommandsCarryYawAfterJointCmd)
{
  SendJointCmd(YAW, 0.4f);
  StepAlive(DT);
  proto::MotorCommand cmds[proto::MAX_MOTOR_COMMANDS];
  const uint8_t n = model_.GetMotorCommands(cmds);
  bool found = false;
  for (uint8_t i = 0; i < n; ++i) {
    if (cmds[i].id == YAW) {
      found = true;
      EXPECT_FLOAT_EQ(cmds[i].position, 0.4f);
    }
    EXPECT_NE(cmds[i].id, PITCH);  // Pitch は JOINT_CMD 未受信なので入らない
    EXPECT_NE(cmds[i].id, ROLL);   // ロール軸は無いので常に入らない
  }
  EXPECT_TRUE(found);
}

TEST_F(GammaModelTest, MotorCommandsCarryClampedPitchAfterJointCmd)
{
  SendJointCmd(PITCH, 0.9f);
  StepAlive(DT);
  proto::MotorCommand cmds[proto::MAX_MOTOR_COMMANDS];
  const uint8_t n = model_.GetMotorCommands(cmds);
  bool found = false;
  for (uint8_t i = 0; i < n; ++i) {
    if (cmds[i].id == PITCH) {
      found = true;
      EXPECT_NEAR(cmds[i].position, PI / 6.0f, 1e-6f);  // モータへ送る目標 = クランプ後
      EXPECT_FLOAT_EQ(cmds[i].effort, 0.0f);
    }
    EXPECT_NE(cmds[i].id, ROLL);
  }
  EXPECT_TRUE(found);
}

// ---- 旋回の符号と車輪の上限（実ファームの BuildWheel と同じ決まり） ----

// 指令を入れて 1 ティック回し、4 輪（FR, FL, BR, BL）の速度を返す
std::array<float, 4> WheelVelocities(
  const GammaConfig & config, float vx, float wz, bool infinite_rotation)
{
  GammaModel model(config);
  model.SetChassisVel({vx, 0.0f, wz});
  if (infinite_rotation) {
    model.SetMode({MODE_CHASSIS, 1});
  }
  model.OnCommandReceived(0.01);
  model.Update(0.01, 0.01);
  proto::JointState js[11];
  model.GetJointStates(js);
  return {js[WHEEL_FR].velocity, js[WHEEL_FR + 1].velocity, js[WHEEL_FR + 2].velocity,
    js[WHEEL_FR + 3].velocity};
}

// 実ファームと同じ値（車輪の向きは +1 にして、符号を読みやすくする）
GammaConfig FirmwareLikeConfig()
{
  GammaConfig c = TestConfig();
  c.wheel_sign = 1.0f;
  c.spin_speed = 4.0f;
  c.chassis_rot_sign = -1.0f;
  c.wheel_vel_max = 24.0f;
  return c;
}

TEST(GammaModelWheelTest, RotSignFlipsWheelRotation)
{
  GammaConfig plus = TestConfig();
  GammaConfig minus = TestConfig();
  minus.chassis_rot_sign = -1.0f;
  const std::array<float, 4> p = WheelVelocities(plus, 0.0f, 1.0f, false);
  const std::array<float, 4> m = WheelVelocities(minus, 0.0f, 1.0f, false);
  for (size_t i = 0; i < 4; ++i) {
    EXPECT_NE(p[i], 0.0f) << "wheel " << i;
    EXPECT_NEAR(m[i], -p[i], 1e-4f) << "wheel " << i;
  }
}

TEST(GammaModelWheelTest, RotSignDoesNotFlipBodyIntegration)
{
  float yaw[2];
  const float signs[2] = {1.0f, -1.0f};
  for (size_t k = 0; k < 2; ++k) {
    GammaConfig config = TestConfig();
    config.chassis_rot_sign = signs[k];
    GammaModel model(config);
    model.SetMode({MODE_CHASSIS, 1});
    proto::JointCmd cmd = {};
    cmd.id = YAW;
    cmd.position = 0.0f;
    model.SetJointCmd(cmd);
    double now = 0.0;
    for (int i = 0; i < 100; ++i) {
      now += 0.01;
      model.OnCommandReceived(now);
      model.Update(now, 0.01);
    }
    yaw[k] = model.joint_angle(YAW);
  }
  EXPECT_NE(yaw[0], 0.0f);
  EXPECT_NEAR(yaw[1], yaw[0], 1e-5f);  // 胴体の向きの積分には符号を掛けない（ファームと同じ）
}

TEST(GammaModelWheelTest, TranslationShrinksWhenOverWheelLimit)
{
  const std::array<float, 4> w = WheelVelocities(FirmwareLikeConfig(), 1.0f, 0.0f, true);
  float sum = 0.0f;
  float peak = 0.0f;
  for (size_t i = 0; i < 4; ++i) {
    EXPECT_LE(std::fabs(w[i]), 24.0f + 1e-3f) << "wheel " << i;
    sum += w[i];
    peak = std::max(peak, std::fabs(w[i]));
  }
  // 旋回分（4 輪共通）は保つ: −1 × 4.0 × 0.328 / 0.075
  EXPECT_NEAR(sum / 4.0f, -17.493f, 1e-2f);
  EXPECT_NEAR(peak, 24.0f, 1e-3f);  // 並進分は上限いっぱいまで縮む
}

TEST(GammaModelWheelTest, RotationAloneIsClampedToWheelLimit)
{
  // 無限回転 4.0 + 手動 3.0 = 7.0 rad/s。旋回分は 30.6 rad/s で、単独で上限を超える
  const std::array<float, 4> w = WheelVelocities(FirmwareLikeConfig(), 0.0f, 3.0f, true);
  for (size_t i = 0; i < 4; ++i) {
    EXPECT_NEAR(w[i], -24.0f, 1e-3f) << "wheel " << i;
  }
}

TEST(GammaModelWheelTest, UnderWheelLimitIsUnchanged)
{
  GammaConfig unlimited = FirmwareLikeConfig();
  unlimited.wheel_vel_max = 1000.0f;
  const std::array<float, 4> limited = WheelVelocities(FirmwareLikeConfig(), 0.6f, 0.0f, false);
  const std::array<float, 4> free = WheelVelocities(unlimited, 0.6f, 0.0f, false);
  for (size_t i = 0; i < 4; ++i) {
    EXPECT_NE(limited[i], 0.0f) << "wheel " << i;
    EXPECT_NEAR(limited[i], free[i], 1e-5f) << "wheel " << i;
  }
}

// ---- IMU の姿勢を受ける口（実ファームの「胴体の向き」と同じ分岐） ----

class GammaModelImuTest : public ::testing::Test
{
protected:
  static constexpr double DT = 0.01;

  void Tick()
  {
    now_ += DT;
    model_.OnCommandReceived(now_);
    model_.Update(now_, DT);
  }
  void SetNeckCmd(uint8_t id, float position)
  {
    proto::JointCmd cmd = {};
    cmd.id = id;
    cmd.position = position;
    model_.SetJointCmd(cmd);
  }
  // 無限回転 + 首 Yaw の指令 0 にして、IMU のヨーを rate [rad/s] で増やしながら seconds 回す
  void SpinWithImu(float rate, double seconds)
  {
    const int n = static_cast<int>(std::lround(seconds / DT));
    for (int i = 0; i < n; ++i) {
      imu_yaw_ += rate * static_cast<float>(DT);
      model_.SetImu({imu_yaw_, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f});
      Tick();
    }
  }
  float Yaw() const {return model_.joint_angle(YAW);}
  // 角度の差（−π〜π）
  static float Diff(float a, float b) {return rabcl::Utils::WrapPi(a - b);}

  GammaModel model_{FirmwareLikeConfig()};  // 無限回転 4.0 rad/s
  double now_ = 0.0;
  float imu_yaw_ = 0.0f;
};

TEST_F(GammaModelImuTest, ImuDrivesBodyYawDuringInfiniteRotation)
{
  model_.SetMode({MODE_CHASSIS, 1});
  SetNeckCmd(YAW, 0.0f);
  SpinWithImu(3.0f, 1.0);
  // 首は実測の胴体の向き（3.0 rad）を打ち消す。積分の値（4.0 rad）ではない
  EXPECT_NEAR(Diff(Yaw(), -3.0f), 0.0f, 0.05f);
  EXPECT_GT(std::fabs(Diff(Yaw(), -4.0f)), 0.5f);
}

TEST_F(GammaModelImuTest, ImuStartDoesNotJumpNeck)
{
  model_.SetMode({MODE_CHASSIS, 1});
  SetNeckCmd(YAW, 0.0f);
  for (int i = 0; i < 50; ++i) {
    Tick();
  }
  const float before = Yaw();
  EXPECT_NEAR(Diff(before, -2.0f), 0.0f, 0.01f);  // 積分で 2.0 rad 回っている
  model_.SetImu({-1.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f});
  Tick();
  EXPECT_LT(std::fabs(Diff(Yaw(), before)), 0.01f);
}

TEST_F(GammaModelImuTest, StabilizeOffIgnoresImu)
{
  model_.SetMode({MODE_CHASSIS, 1});
  model_.SetMode({MODE_STABILIZE, 0});
  SetNeckCmd(YAW, 0.0f);
  SpinWithImu(3.0f, 1.0);
  EXPECT_NEAR(Diff(Yaw(), -4.0f), 0.0f, 0.05f);  // 積分の値
}

TEST_F(GammaModelImuTest, ImuPitchIsSubtractedFromNeckPitch)
{
  SetNeckCmd(PITCH, 0.10f);
  model_.SetImu({0.0f, 0.05f, 0.0f}, {0.0f, 0.02f, 0.0f});  // 胴体のピッチ = 0.05 − 0.02
  Tick();
  EXPECT_NEAR(model_.joint_angle(PITCH), 0.07f, 1e-5f);
}

TEST_F(GammaModelImuTest, ClearImuFallsBackToIntegration)
{
  model_.SetMode({MODE_CHASSIS, 1});
  SetNeckCmd(YAW, 0.0f);
  SpinWithImu(3.0f, 0.5);
  const float with_imu = Yaw();
  model_.ClearImu();
  Tick();
  const float first = Yaw();
  EXPECT_LT(std::fabs(Diff(first, with_imu)), 0.05f);  // 切り替えで跳ばない
  Tick();
  EXPECT_NEAR(Diff(Yaw(), first), -0.04f, 1e-3f);  // 4.0 rad/s × 10 ms ずつ
}

TEST_F(GammaModelImuTest, ImuIsUsedOncePerSample)
{
  model_.SetMode({MODE_CHASSIS, 1});
  SetNeckCmd(YAW, 0.0f);
  model_.SetImu({0.5f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f});
  Tick();
  const float first = Yaw();
  for (int i = 0; i < 9; ++i) {
    Tick();
  }
  EXPECT_NEAR(Diff(Yaw(), first), 0.0f, 1e-6f);  // 積分に戻らず、同じサンプルも使い直さない
}

TEST_F(GammaModelImuTest, ImuDoesNotMoveYawOnNormalRotation)
{
  model_.SetChassisVel({0.0f, 0.0f, 1.0f});
  SetNeckCmd(YAW, 0.3f);
  SpinWithImu(1.0f, 1.0);
  EXPECT_NEAR(Yaw(), 0.3f, 1e-5f);  // 普通の旋回では、首は胴体と一緒に回る
}

TEST_F(GammaModelImuTest, ErrorFlagFollowsImu)
{
  Tick();
  EXPECT_NE(model_.error_flags() & FLAG_IMU_INVALID, 0u);
  model_.SetImu({0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f});
  Tick();
  EXPECT_EQ(model_.error_flags() & FLAG_IMU_INVALID, 0u);
  model_.ClearImu();
  Tick();
  EXPECT_NE(model_.error_flags() & FLAG_IMU_INVALID, 0u);
}

}  // namespace rabbits_sim

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
