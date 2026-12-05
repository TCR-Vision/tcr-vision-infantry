#include "zju_system.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <stdexcept>
#include "tools/math_tools.hpp"
#include "tools/trajectory.hpp"
#include "tools/yaml.hpp"

namespace auto_buff {
namespace {
// 与原 Solver 相同：标定文件中的相机坐标是右/下/前。
const Eigen::Matrix3d cv2flu = (Eigen::Matrix3d() << 0,0,1, -1,0,0, 0,-1,0).finished();
std::string resolve_path(const std::string& value, const std::string& config_path) {
  if (std::filesystem::exists(value)) return value;
  const auto config_dir = std::filesystem::absolute(config_path).parent_path();
  for (const auto& base : {config_dir, config_dir.parent_path()}) {
    const auto candidate = base / value;
    if (std::filesystem::exists(candidate)) return candidate.string();
  }
  throw std::runtime_error("ZJU buff file not found: " + value);
}
}

ZjuSystem::ZjuSystem(const std::string& config_path) {
  const auto yaml = tools::load(config_path);
  model_path_ = resolve_path(yaml["zju_model"].as<std::string>("assets/zju_buff.onnx"), config_path);
  detector_config_.confidence_threshold = yaml["zju_confidence"].as<float>(0.5f);
  detector_config_.nms_threshold = yaml["zju_nms"].as<float>(0.45f);
  const auto tracker_path = resolve_path(
    yaml["zju_tracker_config"].as<std::string>("configs/zju_buff/tracker/tracker.yaml"), config_path);
  cv::FileStorage tracker_config(tracker_path, cv::FileStorage::READ);
  if (!tracker_config.isOpened() || tracker_config["buff_tracker"].empty())
    throw std::runtime_error("Invalid ZJU tracker config: " + tracker_path);
  tracker_ = std::make_unique<buff_algo::BuffTracker>(tracker_config["buff_tracker"]);

  const auto matrix = [&](const char* key) -> Eigen::Matrix3d {
    const auto values = yaml[key].as<std::vector<double>>();
    if (values.size() != 9) throw std::runtime_error(std::string(key) + " requires 9 values");
    return Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>>(values.data());
  };
  R_gimbal2imubody_ = matrix("R_gimbal2imubody");
  R_camera2gimbal_ = matrix("R_camera2gimbal");
  const auto translation = yaml["t_camera2gimbal"].as<std::vector<double>>();
  const auto distortion = yaml["distort_coeffs"].as<std::vector<double>>();
  if (translation.size() != 3 || distortion.size() != 5)
    throw std::runtime_error("ZJU buff: invalid extrinsic translation or distortion");
  t_camera2gimbal_ = Eigen::Map<const Eigen::Vector3d>(translation.data());
  cv::Mat intrinsic, dist;
  cv::eigen2cv(matrix("camera_matrix"), intrinsic);
  cv::eigen2cv(Eigen::Matrix<double,1,5>(distortion.data()), dist);
  selector_.set_camera_matrix(intrinsic, dist);
  solver_.set_camera_matrix(intrinsic, dist);
  // 能量机关打我方颜色，不能直接沿用自瞄 enemy_color。
  const std::string enemy = yaml["enemy_color"].as<std::string>("red");
  const std::string color = yaml["buff_color"].as<std::string>(enemy == "red" ? "blue" : "red");
  if (color != "blue" && color != "red") throw std::runtime_error("buff_color must be blue or red");
  selector_.update_color(color == "blue" ? 0 : 1);
  yaw_offset_ = yaml["buff_yaw_offset"].as<double>(yaml["yaw_offset"].as<double>(0)) * CV_PI / 180;
  pitch_offset_ = yaml["buff_pitch_offset"].as<double>(yaml["pitch_offset"].as<double>(0)) * CV_PI / 180;
  delay_ = yaml["predict_time"].as<double>(0.12);
  fire_gap_ = yaml["fire_gap_time"].as<double>(0.7);
  fire_tolerance_ = yaml["buff_fire_tolerance"].as<double>(1.0) * CV_PI / 180;
  auto_fire_ = yaml["auto_fire"].as<bool>(true);
  if (!std::isfinite(yaw_offset_) || !std::isfinite(pitch_offset_) ||
      !std::isfinite(delay_) || !std::isfinite(fire_gap_) || !std::isfinite(fire_tolerance_) ||
      !R_gimbal2imubody_.allFinite() || !R_camera2gimbal_.allFinite() ||
      !t_camera2gimbal_.allFinite() || !matrix("camera_matrix").allFinite() ||
      !std::all_of(distortion.begin(), distortion.end(), [](double v) { return std::isfinite(v); }) ||
      delay_ < 0 || fire_gap_ < 0 || !(fire_tolerance_ > 0) ||
      !(detector_config_.confidence_threshold > 0 && detector_config_.confidence_threshold <= 1) ||
      !(detector_config_.nms_threshold > 0 && detector_config_.nms_threshold <= 1))
    throw std::runtime_error("ZJU buff: invalid delay/fire/detector parameters");
}

void ZjuSystem::reset() {
  tracker_->reset();
  solver_.solve_pnp({}); // 清除上一帧 PnP 候选连续性
  selected_.clear();
  has_tracking_frame_ = false;
  previous_timestamp_.reset();
  aim_point_.setZero();
  last_fire_.reset();
  previous_bullet_count_.reset();
  speed_error_samples_ = 0;
  speed_absolute_error_sum_ = 0;
  speed_squared_error_sum_ = 0;
}

auto_aim::Plan ZjuSystem::process(const cv::Mat& image, Clock::time_point timestamp,
    const Eigen::Quaterniond& q, const io::GimbalState& gs, io::GimbalMode mode, bool to_now) {
  if (mode != io::GimbalMode::SMALL_BUFF && mode != io::GimbalMode::BIG_BUFF)
    return process_detections({}, timestamp, q, gs, mode, to_now);
  if (!detector_) detector_ = std::make_unique<buff_algo::BuffDetector>(model_path_, detector_config_);
  return process_detections(detector_->detect(image), timestamp, q, gs, mode, to_now);
}

auto_aim::Plan ZjuSystem::process_detections(
    const std::vector<buff_algo::BuffDetection>& detections, Clock::time_point timestamp,
    const Eigen::Quaterniond& q, const io::GimbalState& gs, io::GimbalMode mode, bool to_now) {
  auto_aim::Plan plan{};
  if (mode != mode_) { reset(); mode_ = mode; }
  if (mode != io::GimbalMode::SMALL_BUFF && mode != io::GimbalMode::BIG_BUFF) return plan;
  const auto now = Clock::now();
  // 回放使用录制时间，开火间隔不随回放处理速度或暂停时长变化。
  const auto decision_time = to_now ? now : timestamp;
  if (to_now && (timestamp > now || std::chrono::duration<double>(now-timestamp).count() > 0.5)) {
    reset();
    return plan;
  }
  if (!q.coeffs().allFinite() || q.norm() < 1e-6) { reset(); return plan; }
  if (previous_timestamp_ && (timestamp <= *previous_timestamp_ ||
      std::chrono::duration<double>(timestamp - *previous_timestamp_).count() > 0.5)) reset();
  previous_timestamp_ = timestamp;
  if (!last_fire_) last_fire_ = decision_time;
  tracker_->set_mode(mode == io::GimbalMode::SMALL_BUFF ?
    buff_algo::BuffMode::SMALL_BUFF : buff_algo::BuffMode::BIG_BUFF);
  selected_.clear();
  selector_.select_buffs(detections, selected_);
  const auto poses = solver_.solve_pnp(selected_);
  const Eigen::Matrix3d R_gimbal2world =
    R_gimbal2imubody_.transpose() * q.normalized().toRotationMatrix() * R_gimbal2imubody_;
  for (const auto& pose : poses) {
    // 浙大 PnP 已将相机右/下/前转为前/左/上，先还原再使用本机外参。
    const Eigen::Matrix3d R_buff2world =
      R_gimbal2world * R_camera2gimbal_ * cv2flu.transpose() * pose.rotation.cast<double>().toRotationMatrix();
    const Eigen::Vector3d p_world = R_gimbal2world *
      (R_camera2gimbal_ * cv2flu.transpose() * pose.translation.cast<double>() + t_camera2gimbal_);
    if (!p_world.allFinite() || !R_buff2world.allFinite()) continue;
    if (!has_tracking_frame_) {
      // 浙大预测器以固定 YZ 平面描述转动。建立固定平面坐标，避免云台转动
      // 被当成符的运动，也让符平面相对世界的朝向不受 yaw=0 假设限制。
      const Eigen::Vector3d normal = R_buff2world.col(0).normalized();
      Eigen::Vector3d up = Eigen::Vector3d::UnitZ() - normal * normal.z();
      if (up.norm() < 0.1) continue;
      up.normalize();
      R_tracking2world_.col(0) = normal;
      R_tracking2world_.col(1) = up.cross(normal).normalized();
      R_tracking2world_.col(2) = up;
      has_tracking_frame_ = true;
    }
    buff_algo::Pose3f local;
    local.translation = (R_tracking2world_.transpose() * p_world).cast<float>();
    local.rotation = Eigen::Quaternionf((R_tracking2world_.transpose() * R_buff2world).cast<float>());
    tracker_->push(buff_algo::Buff(local));
  }
  const double seconds = std::chrono::duration<double>(timestamp.time_since_epoch()).count();
  tracker_->update(seconds);
  const auto status = tracker_->status();
  const auto motion = tracker_->get_state();
  if (status == buff_algo::StatusType::LOST) {
    speed_error_samples_ = 0;
    speed_absolute_error_sum_ = speed_squared_error_sum_ = 0;
  } else if (motion.observed_velocity_valid && motion.fitted_interval_velocity_valid) {
    const double error = motion.observed_roll_velocity - motion.fitted_interval_roll_velocity;
    ++speed_error_samples_;
    speed_absolute_error_sum_ += std::abs(error);
    speed_squared_error_sum_ += error * error;
  }
  if (status == buff_algo::StatusType::LOST) { has_tracking_frame_ = false; last_fire_ = decision_time; return plan; }
  // 收敛和短暂丢失阶段均不下发控制/开火，保留内部跟踪状态供恢复。
  if (status != buff_algo::StatusType::TRACKING || poses.empty()) { last_fire_ = decision_time; return plan; }
  const double age = to_now ? std::max(0.0, std::chrono::duration<double>(now - timestamp).count()) : 0.0;
  predictor_.set_state(tracker_->get_state(), seconds, seconds + age);
  const double speed = std::isfinite(gs.bullet_speed) && gs.bullet_speed >= 10 ? gs.bullet_speed : 24;
  double yaw, pitch, yaw_before, pitch_before, yaw_after, pitch_after;
  constexpr double dt = 0.01;
  if (!solve_angles(delay_, speed, yaw, pitch) ||
      !solve_angles(delay_ + dt, speed, yaw_after, pitch_after) ||
      !solve_angles(std::max(0.0, delay_ - dt), speed, yaw_before, pitch_before)) return plan;
  const double step = delay_ >= dt ? dt : 0; // 禁止非对称差分产生错误加速度
  plan.control = true;
  plan.yaw = plan.target_yaw = yaw;
  plan.pitch = plan.target_pitch = pitch;
  if (step > 0) {
    plan.yaw_vel = tools::limit_rad(yaw_after - yaw_before) / (2 * step);
    plan.pitch_vel = (pitch_after - pitch_before) / (2 * step);
    plan.yaw_acc = (tools::limit_rad(yaw_after - yaw) - tools::limit_rad(yaw - yaw_before)) / (step * step);
    plan.pitch_acc = (pitch_after - 2 * pitch + pitch_before) / (step * step);
  }
  const bool aligned = std::isfinite(gs.yaw) && std::isfinite(gs.pitch) &&
    std::abs(tools::limit_rad(yaw - gs.yaw)) < fire_tolerance_ && std::abs(pitch - gs.pitch) < fire_tolerance_;
  const bool model_ready = mode != io::GimbalMode::BIG_BUFF || motion.ransac_ready;
  if (auto_fire_ && model_ready && aligned &&
      std::chrono::duration<double>(decision_time - *last_fire_).count() >= fire_gap_) {
    plan.fire = true;
    last_fire_ = decision_time;
  }
  solve_angles(delay_, speed, yaw, pitch);
  return plan;
}

nlohmann::json ZjuSystem::telemetry() const {
  const auto motion = tracker_->get_state();
  const auto status = tracker_->status();
  const bool has_observation = status == buff_algo::StatusType::CONVERGING ||
                               status == buff_algo::StatusType::TRACKING;
  const bool observed_valid = has_observation && motion.observed_velocity_valid;
  const bool compare_valid = observed_valid && motion.fitted_interval_velocity_valid;
  nlohmann::json data = {
    {"status", static_cast<int>(status)}, {"roll", motion.roll}, {"speed", motion.roll_velocity},
    {"a", motion.a}, {"w", motion.w}, {"phi", motion.phi}, {"b", motion.b},
    {"fit_ready", has_observation && motion.ransac_ready},
    {"speed_observed_valid", observed_valid}, {"speed_compare_valid", compare_valid},
    {"speed_sample_accepted", observed_valid && motion.speed_sample_accepted},
    {"speed_observed", nullptr}, {"speed_fitted", nullptr}, {"speed_error", nullptr},
    {"speed_mae", nullptr}, {"speed_rmse", nullptr}, {"speed_samples", speed_error_samples_}};
  if (observed_valid) data["speed_observed"] = motion.observed_roll_velocity;
  if (compare_valid) {
    data["speed_fitted"] = motion.fitted_interval_roll_velocity;
    data["speed_error"] = motion.observed_roll_velocity - motion.fitted_interval_roll_velocity;
  }
  if (speed_error_samples_ > 0) {
    data["speed_mae"] = speed_absolute_error_sum_ / speed_error_samples_;
    data["speed_rmse"] = std::sqrt(speed_squared_error_sum_ / speed_error_samples_);
  }
  return data;
}

nlohmann::json ZjuSystem::telemetry(
    const auto_aim::Plan& plan, const std::optional<io::GimbalState>& feedback) {
  auto data = telemetry();
  data.update({
    {"control", plan.control ? 1 : 0}, {"fire", plan.control && plan.fire ? 1 : 0},
    {"target_yaw", plan.target_yaw}, {"target_pitch", plan.target_pitch},
    {"plan_yaw", plan.yaw}, {"plan_yaw_vel", plan.yaw_vel}, {"plan_yaw_acc", plan.yaw_acc},
    {"plan_pitch", plan.pitch}, {"plan_pitch_vel", plan.pitch_vel}, {"plan_pitch_acc", plan.pitch_acc},
    {"fired", nullptr}, {"fired_available", feedback ? 1 : 0},
    {"gimbal_yaw", nullptr}, {"gimbal_yaw_vel", nullptr},
    {"gimbal_pitch", nullptr}, {"gimbal_pitch_vel", nullptr},
    {"yaw_error", nullptr}, {"pitch_error", nullptr},
    {"bullet_count", nullptr}, {"bullet_speed", nullptr}});
  if (feedback) {
    const auto& gs = *feedback;
    const auto delta = previous_bullet_count_ ?
      static_cast<uint16_t>(gs.bullet_count - *previous_bullet_count_) : uint16_t{0};
    // 接收第一帧只建立基准；处理 uint16 回绕，计数器复位不伪造发弹。
    data["fired"] = delta > 0 && delta < 0x8000 ? 1 : 0;
    previous_bullet_count_ = gs.bullet_count;
    data.update({{"gimbal_yaw", gs.yaw}, {"gimbal_yaw_vel", gs.yaw_vel},
      {"gimbal_pitch", gs.pitch}, {"gimbal_pitch_vel", gs.pitch_vel},
      {"bullet_count", gs.bullet_count}, {"bullet_speed", gs.bullet_speed}});
    if (plan.control && std::isfinite(gs.yaw) && std::isfinite(gs.pitch)) {
      data["yaw_error"] = tools::limit_rad(plan.yaw - gs.yaw);
      data["pitch_error"] = plan.pitch - gs.pitch;
    }
  } else {
    previous_bullet_count_.reset();
  }
  return data;
}

bool ZjuSystem::solve_angles(double horizon, double speed, double& yaw, double& pitch) {
  double flight = 0;
  for (int iteration = 0; iteration < 8; ++iteration) {
    const Eigen::Vector3d point = R_tracking2world_ *
      predictor_.predict_position(static_cast<float>(horizon + flight)).cast<double>();
    const double distance = std::hypot(point.x(), point.y());
    if (!point.allFinite() || distance < 1e-3) return false;
    tools::Trajectory trajectory(speed, distance, point.z());
    if (trajectory.unsolvable || !std::isfinite(trajectory.fly_time) || !std::isfinite(trajectory.pitch)) return false;
    if (std::abs(trajectory.fly_time - flight) < 0.001) {
      yaw = tools::limit_rad(std::atan2(point.y(), point.x()) + yaw_offset_);
      pitch = -(trajectory.pitch + pitch_offset_); // 沿用当前串口：抬头为负
      aim_point_ = point;
      return true;
    }
    flight = trajectory.fly_time;
  }
  return false;
}
} // namespace auto_buff
