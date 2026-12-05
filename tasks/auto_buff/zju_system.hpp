#pragma once

#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <vector>
#include <nlohmann/json.hpp>
#include <Eigen/Geometry>
#include "buff_algo/detector/buff_detector.hpp"
#include "buff_algo/locate/buff_pnp_solver.hpp"
#include "buff_algo/predictor/buff_predictor.hpp"
#include "buff_algo/selector/buff_selector.hpp"
#include "buff_algo/tracker/buff_tracker.hpp"
#include "io/gimbal/gimbal.hpp"
#include "tasks/auto_aim/planner/planner.hpp"

namespace auto_buff {
// 浙大完整打符链路适配现有相机标定、IMU、弹道和串口 Plan。
class ZjuSystem {
public:
  using Clock = std::chrono::steady_clock;
  explicit ZjuSystem(const std::string& config_path);
  void reset();
  auto_aim::Plan process(const cv::Mat& image, Clock::time_point timestamp,
                        const Eigen::Quaterniond& q, const io::GimbalState& gs,
                        io::GimbalMode mode, bool to_now = true);
  // 离线回放/验证入口：输入模型解码结果，不访问相机或串口。
  auto_aim::Plan process_detections(const std::vector<buff_algo::BuffDetection>& detections,
                                  Clock::time_point timestamp, const Eigen::Quaterniond& q,
                                  const io::GimbalState& gs, io::GimbalMode mode,
                                  bool to_now = true);
  buff_algo::StatusType status() const { return tracker_->status(); }
  buff_algo::BuffState state() const { return tracker_->get_state(); }
  nlohmann::json telemetry() const;
  // 有电控反馈时记录 fired；回放没有弹数反馈，fired 为 null。
  nlohmann::json telemetry(
    const auto_aim::Plan& plan, const std::optional<io::GimbalState>& feedback = std::nullopt);
  const std::vector<buff_algo::BuffDetection>& selected() const { return selected_; }
  Eigen::Vector3d aim_point() const { return aim_point_; }

private:
  std::string model_path_;
  buff_algo::BuffDetectorConfig detector_config_;
  std::unique_ptr<buff_algo::BuffDetector> detector_; // 自瞄模式无需加载打符模型
  buff_algo::BuffSelector selector_{0};
  buff_algo::BuffPnPSolver solver_;
  std::unique_ptr<buff_algo::BuffTracker> tracker_;
  buff_algo::BuffPredictor predictor_{cv::FileNode{}};
  Eigen::Matrix3d R_gimbal2imubody_, R_camera2gimbal_;
  Eigen::Vector3d t_camera2gimbal_;
  Eigen::Matrix3d R_tracking2world_ = Eigen::Matrix3d::Identity();
  bool has_tracking_frame_ = false;
  std::vector<buff_algo::BuffDetection> selected_;
  Eigen::Vector3d aim_point_ = Eigen::Vector3d::Zero();
  io::GimbalMode mode_ = io::GimbalMode::IDLE;
  std::optional<Clock::time_point> previous_timestamp_;
  std::optional<Clock::time_point> last_fire_;
  std::optional<uint16_t> previous_bullet_count_;
  double yaw_offset_, pitch_offset_, delay_, fire_gap_, fire_tolerance_;
  bool auto_fire_;
  std::size_t speed_error_samples_ = 0;
  double speed_absolute_error_sum_ = 0;
  double speed_squared_error_sum_ = 0;
  bool solve_angles(double horizon, double speed, double& yaw, double& pitch);
};
} // namespace auto_buff
