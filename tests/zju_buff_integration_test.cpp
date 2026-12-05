#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <filesystem>
#include <fstream>
#include <iterator>
#include "tasks/auto_buff/zju_system.hpp"
#include "tools/trajectory.hpp"
#include "tools/plotter.hpp"
#include "tools/yaml.hpp"

void check(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

void check_ransac_window() {
  buff_algo::RansacSineFitter fitter(200,0.02,1.94,1.94,0.8,1.0);
  for (int i=0;i<300;++i) {
    const double t=i*0.02;
    fitter.add_data(t,0.9*std::sin(1.94*t)+1.2);
  }
  fitter.fit();
  check(fitter.best_result_.inliers == 300,"first RANSAC window must fit exact sine samples");
  for (int i=300;i<600;++i) {
    const double t=i*0.02;
    fitter.add_data(t,0.9*std::sin(1.94*t)-1.2);
  }
  fitter.fit();
  check(fitter.best_result_.inliers == 300 && std::abs(fitter.best_result_.C+1.2) < 1e-6,
    "sliding-window fit must replace a stale historical 300-inlier model");
  fitter.add_data(20,1.0);
  check(fitter.best_result_.inliers == 0 && fitter.relative_time(20) == 0,
    "long data gap must clear model readiness and restart relative time");
  fitter.fit();
  check(fitter.best_result_.inliers == 0,"one new sample must not revive an old model");
}

void check_fire_feedback(auto_buff::ZjuSystem& system) {
  auto_aim::Plan command{};
  command.control = command.fire = true;
  io::GimbalState feedback{};
  feedback.bullet_count = 42;
  auto data = system.telemetry(command,feedback);
  check(data["fire"].is_number_integer() && data["fire"] == 1 && data["control"] == 1 &&
    data["fired"] == 0 && data["fired_available"] == 1,
    "first fire feedback must emit numeric command flags without inventing a shot");
  ++feedback.bullet_count;
  check(system.telemetry(command,feedback)["fired"] == 1,"bullet counter increment must report fired");
  check(system.telemetry(command,feedback)["fired"] == 0,"unchanged bullet counter must not repeat fired");
  feedback.bullet_count = 0;
  check(system.telemetry(command,feedback)["fired"] == 0,"counter reset must not invent a shot");
  feedback.bullet_count = 65535;
  system.telemetry(command,feedback);
  feedback.bullet_count = 0;
  check(system.telemetry(command,feedback)["fired"] == 1,"uint16 counter wrap must report fired");
  data = system.telemetry(command);
  check(data["fired"].is_null() && data["fired_available"] == 0,
    "offline replay must mark shot feedback unavailable");
  command.control = false;
  check(system.telemetry(command)["fire"] == 0,"no-control command must not display an active fire request");
  system.reset();
}

struct TemporaryConfigs {
  std::filesystem::path directory;
  YAML::Node base;
  explicit TemporaryConfigs(const YAML::Node& yaml) : base(YAML::Clone(yaml)) {
    directory = std::filesystem::temp_directory_path() /
      ("sp-buff-fire-test-" + std::to_string(auto_buff::ZjuSystem::Clock::now().time_since_epoch().count()));
    std::filesystem::create_directory(directory);
    base["zju_model"] = std::filesystem::absolute(yaml["zju_model"].as<std::string>()).string();
    base["zju_tracker_config"] = std::filesystem::absolute(yaml["zju_tracker_config"].as<std::string>()).string();
  }
  std::string write(const std::string& name, const YAML::Node& node) const {
    const auto path = directory/name;
    std::ofstream(path) << node;
    return path.string();
  }
  ~TemporaryConfigs() {
    std::error_code ignored;
    std::filesystem::remove_all(directory,ignored);
  }
};

void check_observed_speed(const YAML::Node& yaml) {
  cv::FileStorage config(yaml["zju_tracker_config"].as<std::string>(), cv::FileStorage::READ);
  buff_algo::BigBuffObserver observer(config["buff_tracker"]["big_buff_observer"]);
  const auto observation = [](double roll) {
    buff_algo::Pose3f pose;
    pose.rotation = Eigen::AngleAxisf(CV_PI/2-roll, Eigen::Vector3f::UnitX());
    pose.translation = Eigen::Vector3f(7,0,0) + pose.rotation * Eigen::Vector3f(0,0,0.7);
    return buff_algo::Buff(pose);
  };
  observer.initialize({observation(3.12)});
  observer.predict(0.02,1.02);
  observer.update({observation(3.13)},1.02);
  check(!observer.get_state().observed_velocity_valid,"first observation has no speed sample");
  observer.predict(0.02,1.04);
  observer.update({observation(3.15)},1.04);
  auto state = observer.get_state();
  check(state.observed_velocity_valid && state.speed_sample_accepted &&
    std::abs(state.observed_roll_velocity-1.0) < 0.001,
    "observed speed must unwrap roll across pi");
  check(!state.ransac_ready && !state.fitted_interval_velocity_valid,
    "unfitted model must not expose a fitted comparison");
  observer.predict(0.001,1.041);
  observer.update({observation(3.16)},1.041);
  state = observer.get_state();
  check(state.observed_velocity_valid && !state.speed_sample_accepted &&
    state.observed_roll_velocity > 9,
    "overspeed observation must remain visible while rejected from fitting");
  observer.predict(0.01,1.051);
  observer.update({observation(2.0)},1.051);
  check(!observer.get_state().observed_velocity_valid,"blade jump must invalidate observed speed");
  observer.predict(0.01,1.061);
  observer.update({observation(CV_PI/2)},1.061);
  check(!observer.get_state().observed_velocity_valid,"singularity must invalidate observed speed");
  observer.predict(0.01,1.071);
  observer.update({observation(1.3)},1.071);
  check(!observer.get_state().observed_velocity_valid,"sample after singularity needs a fresh valid baseline");
  observer.reset();
  check(!observer.get_state().observed_velocity_valid,"reset must clear speed sample");
}

int main(int argc, char** argv) {
  try {
    const std::string config = argc > 1 ? argv[1] : "configs/standard3.yaml";
    auto_buff::ZjuSystem system(config);
    const auto yaml = tools::load(config);
    std::unique_ptr<tools::Plotter> plotter;
    if (argc > 2 && std::string(argv[2]) == "--emit-telemetry") plotter = std::make_unique<tools::Plotter>();
    TemporaryConfigs temporary(yaml);
    auto invalid = YAML::Clone(temporary.base);
    invalid["buff_fire_tolerance"] = std::numeric_limits<double>::infinity();
    bool rejected_invalid_config = false;
    try { auto_buff::ZjuSystem rejected(temporary.write("invalid.yaml",invalid)); }
    catch (const std::runtime_error&) { rejected_invalid_config = true; }
    check(rejected_invalid_config,"infinite fire tolerance must not enable unconditional fire");
    check_ransac_window();
    check_fire_feedback(system);
    check_observed_speed(yaml);
    const auto matrix = [&](const char* key) -> Eigen::Matrix3d {
      auto data = yaml[key].as<std::vector<double>>();
      return Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>>(data.data());
    };
    const auto R_cg = matrix("R_camera2gimbal");
    const auto R_gi = matrix("R_gimbal2imubody");
    const auto values = yaml["t_camera2gimbal"].as<std::vector<double>>();
    const Eigen::Vector3d t_cg = Eigen::Map<const Eigen::Vector3d>(values.data());
    cv::Mat K, distortion;
    cv::eigen2cv(matrix("camera_matrix"), K);
    auto dist_values = yaml["distort_coeffs"].as<std::vector<double>>();
    cv::eigen2cv(Eigen::Matrix<double,1,5>(dist_values.data()), distortion);
    const Eigen::Vector3d center(7,0.4,0.8);
    const Eigen::Matrix3d plane = Eigen::AngleAxisd(0.15, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const auto start = auto_buff::ZjuSystem::Clock::now();
    io::GimbalState gs{};
    gs.bullet_speed = 24;
    auto timestamp = start;
    Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
    const auto make_detection = [&](double t, double angle) {
      q = Eigen::AngleAxisd(0.08 * std::sin(t), Eigen::Vector3d::UnitZ());
      const Eigen::Matrix3d R_gw = R_gi.transpose() * q.toRotationMatrix() * R_gi;
      const Eigen::Matrix3d plate = plane * Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitX()).toRotationMatrix();
      const Eigen::Vector3d target = center + plate * Eigen::Vector3d(0,0,0.7);
      const Eigen::Matrix3d R_oc = R_cg.transpose() * R_gw.transpose() * plate;
      const Eigen::Vector3d t_oc = R_cg.transpose() * (R_gw.transpose() * target - t_cg);
      cv::Mat R, rvec;
      cv::eigen2cv(R_oc, R); cv::Rodrigues(R, rvec);
      std::vector<cv::Point3f> object;
      for (const auto& p : buff_algo::consts::BUFF_POINTS) object.emplace_back(p.x(),p.y(),p.z());
      std::vector<cv::Point2f> image;
      cv::projectPoints(object, rvec, cv::Vec3d(t_oc.x(),t_oc.y(),t_oc.z()), K, distortion, image);
      buff_algo::BuffDetection detection;
      detection.color = yaml["buff_color"].as<std::string>("blue") == "blue" ? 0 : 1;
      detection.label = 0; detection.confidence = 0.99;
      detection.t = {image[0].x,image[0].y}; detection.l = {image[1].x,image[1].y};
      detection.b = {image[2].x,image[2].y}; detection.r = {image[3].x,image[3].y};
      timestamp = start + std::chrono::microseconds(static_cast<long long>(t*1e6));
      return detection;
    };
    auto_aim::Plan plan{};
    for (int i=0; i<100; ++i) {
      auto detection = make_detection(i*0.01, -0.4-i*0.01*CV_PI/3);
      plan = system.process_detections({detection}, timestamp, q, gs, io::GimbalMode::SMALL_BUFF, false);
      if (i == 0) check(!plan.control && !plan.fire, "initial convergence must not control/fire");
    }
    check(plan.control && std::isfinite(plan.yaw) && std::isfinite(plan.pitch) &&
      std::isfinite(plan.yaw_vel) && std::isfinite(plan.pitch_acc), "small buff must produce finite plan");
    check(!plan.fire, "misaligned gimbal must not fire");
    const double expected_yaw = std::atan2(center.y(),center.x());
    check(std::abs(plan.yaw - expected_yaw) < 0.13, "camera/world transform is inconsistent");
    const Eigen::Vector3d recovered_center = plane * system.state().r_center.cast<double>();
    check((recovered_center-center).norm() < 0.12, "IMU motion must not move stationary R center");
    check(std::abs(system.state().roll_velocity - CV_PI/3) < 0.3, "small buff velocity estimate incorrect");
    const auto predicted = system.aim_point();
    tools::Trajectory flight(gs.bullet_speed, std::hypot(predicted.x(), predicted.y()), predicted.z());
    const double impact_time = 0.99 + yaml["predict_time"].as<double>(0.12) + flight.fly_time;
    const Eigen::Vector3d expected_point = center + plane *
      Eigen::AngleAxisd(-0.4 - impact_time * CV_PI/3, Eigen::Vector3d::UnitX()) *
      Eigen::Vector3d(0,0,0.7);
    check((predicted - expected_point).norm() < 0.08,
      "small buff impact point must include signed motion, delay and flight time");
    timestamp += std::chrono::milliseconds(10);
    plan = system.process_detections({},timestamp,q,gs,io::GimbalMode::SMALL_BUFF,false);
    check(!plan.control && !plan.fire && system.status() == buff_algo::StatusType::TEMP_LOST,
      "missing detection must stop control/fire");
    for (int i=0; i<25; ++i) {
      timestamp += std::chrono::milliseconds(10);
      system.process_detections({},timestamp,q,gs,io::GimbalMode::SMALL_BUFF,false);
    }
    check(system.status() == buff_algo::StatusType::LOST,"prolonged missing detections must become LOST");
    auto detection = make_detection(2, -0.7);
    plan=system.process_detections({detection},timestamp,q,gs,io::GimbalMode::BIG_BUFF,false);
    check(!plan.control && !plan.fire && system.state().mode == 2,"mode switch must reset observer");
    auto diagnostics = system.telemetry();
    check(!diagnostics["fit_ready"].get<bool>() && diagnostics["speed_observed"].is_null() &&
      diagnostics["speed_fitted"].is_null() && diagnostics["speed_samples"] == 0,
      "new big-buff track must not plot invented zero-speed observations");
    // 大符正弦速度的合成轨迹，覆盖 RANSAC 拟合和预测接入。
    int compared_samples = 0;
    double sum_absolute_error = 0, sum_squared_error = 0;
    for (int i=1;i<340;++i) {
      const double t=i*0.01;
      const double integrated=1.2*t+0.9/1.94*(1-std::cos(1.94*t));
      detection=make_detection(2+t,-0.7-integrated);
      plan=system.process_detections({detection},timestamp,q,gs,io::GimbalMode::BIG_BUFF,false);
      diagnostics = system.telemetry();
      if (diagnostics["speed_observed_valid"].get<bool>()) {
        const double previous = t-0.01;
        const double true_average = 1.2 + 0.9/1.94/0.01 *
          (std::cos(1.94*previous)-std::cos(1.94*t));
        check(std::abs(diagnostics["speed_observed"].get<double>()-true_average) < 0.15,
          "observed diagnostic must follow the true interval-average speed");
      }
      if (diagnostics["speed_compare_valid"].get<bool>()) {
        ++compared_samples;
        const double error = diagnostics["speed_observed"].get<double>() -
          diagnostics["speed_fitted"].get<double>();
        check(std::abs(diagnostics["speed_error"].get<double>()-error) < 1e-6,
          "speed error must compare observation and interval-aligned fit");
        sum_absolute_error += std::abs(error);
        sum_squared_error += error*error;
      }
    }
    check(system.status()==buff_algo::StatusType::TRACKING && plan.control,"big buff must reach TRACKING");
    check(system.state().w > 1.8f && system.state().a > 0.7f,"big buff must fit sine model");
    check(compared_samples > 0 && diagnostics["speed_samples"] == compared_samples &&
      std::abs(diagnostics["speed_mae"].get<double>()-sum_absolute_error/compared_samples) < 1e-6 &&
      std::abs(diagnostics["speed_rmse"].get<double>()-std::sqrt(sum_squared_error/compared_samples)) < 1e-6,
      "speed metrics must include exactly the valid comparison samples");
    // 按录制时间快放两秒，不等待电脑时间，验证真正出现 fire=1 且间隔正确。
    std::optional<auto_buff::ZjuSystem::Clock::time_point> last_fire;
    int fire_count = 0;
    bool expected_fired = false;
    const double fire_gap = yaml["fire_gap_time"].as<double>(0.7);
    for (int i=340;i<540;++i) {
      gs.yaw = plan.yaw;
      gs.pitch = plan.pitch;
      if (expected_fired) ++gs.bullet_count;
      const double t=i*0.01;
      const double integrated=1.2*t+0.9/1.94*(1-std::cos(1.94*t));
      detection=make_detection(2+t,-0.7-integrated);
      plan=system.process_detections({detection},timestamp,q,gs,io::GimbalMode::BIG_BUFF,false);
      auto packet = system.telemetry(plan,gs);
      packet["t"] = 2+t;
      if (plotter) plotter->plot(packet);
      check(packet["fire"].is_number_integer() && packet["fire"] == (plan.fire ? 1 : 0) &&
        packet["fired"] == (expected_fired ? 1 : 0),
        "fire telemetry must match commands and independent counter feedback");
      expected_fired = plan.fire;
      if (plan.fire) {
        check(plan.control && system.state().ransac_ready,"big-buff fire requires a ready sine model");
        if (last_fire) check(std::chrono::duration<double>(timestamp-*last_fire).count() >= fire_gap-1e-5,
          "offline fire gap must follow frame timestamps");
        last_fire=timestamp;
        ++fire_count;
      }
    }
    check(fire_count >= 2,"aligned big buff must produce observable fire pulses during fast replay");
    if (plotter) plotter->plot(system.telemetry(auto_aim::Plan{},gs));
    std::cout << "Fire telemetry OK: " << fire_count << " timed pulses, counter feedback and replay clock\n";
    gs.yaw = std::numeric_limits<float>::quiet_NaN();
    detection=make_detection(7.4,-0.7-1.2*5.4-0.9/1.94*(1-std::cos(1.94*5.4)));
    plan=system.process_detections({detection},timestamp,q,gs,io::GimbalMode::BIG_BUFF,false);
    check(!plan.fire,"invalid gimbal angle must block fire");
    gs.yaw = gs.pitch = 0;
    compared_samples = system.telemetry()["speed_samples"].get<int>();
    timestamp += std::chrono::milliseconds(10);
    system.process_detections({},timestamp,q,gs,io::GimbalMode::BIG_BUFF,false);
    diagnostics = system.telemetry();
    check(!diagnostics["speed_compare_valid"].get<bool>() && diagnostics["speed_observed"].is_null() &&
      diagnostics["speed_fitted"].is_null() && diagnostics["speed_samples"] == compared_samples,
      "temporary loss must not reuse a stale speed observation");
    plan=system.process_detections({detection},timestamp,q,gs,io::GimbalMode::IDLE,false);
    check(!plan.control && !plan.fire && system.status()==buff_algo::StatusType::LOST,"IDLE must reset tracking");
    check(system.telemetry()["speed_samples"] == 0,"mode change must reset error statistics");
    // 反向旋转跨越角度周期，方向不能被固定成正向。
    for (int i=0; i<150; ++i) {
      detection=make_detection(6+i*0.01, 0.5+i*0.01*CV_PI/3);
      plan=system.process_detections({detection},timestamp,q,gs,io::GimbalMode::SMALL_BUFF,false);
    }
    check(plan.control && system.state().roll_velocity < -0.8,
      "reverse small buff must track negative angular velocity across angle wrap");
    plan=system.process_detections({detection},timestamp,q,gs,io::GimbalMode::SMALL_BUFF,false);
    check(!plan.control && !plan.fire,"duplicate timestamps must reset tracking");
    timestamp += std::chrono::seconds(1);
    plan=system.process_detections({detection},timestamp,q,gs,io::GimbalMode::SMALL_BUFF,false);
    check(!plan.control && !plan.fire,"long frame gaps must reset tracking");
    timestamp += std::chrono::milliseconds(10);
    plan=system.process_detections({detection},timestamp,Eigen::Quaterniond(0,0,0,0),gs,
      io::GimbalMode::SMALL_BUFF,false);
    check(!plan.control && !plan.fire && system.status()==buff_algo::StatusType::LOST,
      "invalid IMU quaternion must reset tracking");
    // 非法关键点应作为漏检处理，不得产生 NaN 串口数据。
    detection.t.setConstant(std::numeric_limits<float>::quiet_NaN());
    plan=system.process_detections({detection},timestamp,q,gs,io::GimbalMode::SMALL_BUFF,false);
    check(!plan.control && !plan.fire,"invalid keypoints must not control/fire");
    // 真正的 ONNX 模型推理；黑图没有目标时必须输出空 Plan。
    timestamp=auto_buff::ZjuSystem::Clock::now();
    plan=system.process(cv::Mat::zeros(768,1280,CV_8UC3),timestamp,Eigen::Quaterniond::Identity(),
                        gs,io::GimbalMode::SMALL_BUFF,false);
    check(!plan.control && !plan.fire,"blank model inference must not control/fire");

    // 即使 300 帧兜底进入 TRACKING，大符未拟合成功也不能发出 fire。
    std::ifstream tracker_input(temporary.base["zju_tracker_config"].as<std::string>());
    std::string tracker_text((std::istreambuf_iterator<char>(tracker_input)),{});
    const auto replace = [&](const std::string& from, const std::string& to) {
      const auto at = tracker_text.find(from);
      check(at != std::string::npos,"test tracker config field not found");
      tracker_text.replace(at,from.size(),to);
    };
    replace("max_iterations: 200","max_iterations: 1");
    replace("min_inliers: 100","min_inliers: 300");
    replace("threshold: 0.5","threshold: 1e-12");
    const auto tracker_path = temporary.directory/"unfitted_tracker.yaml";
    { std::ofstream file(tracker_path); file << tracker_text; }
    auto nofit_config = YAML::Clone(temporary.base);
    nofit_config["zju_tracker_config"] = tracker_path.string();
    nofit_config["buff_fire_tolerance"] = 180;
    nofit_config["fire_gap_time"] = 0;
    nofit_config["auto_fire"] = true;
    auto_buff::ZjuSystem nofit(temporary.write("unfitted.yaml",nofit_config));
    gs = io::GimbalState{};
    gs.bullet_speed = 24;
    bool fallback_control = false;
    for (int i=0;i<360;++i) {
      const double t=i*0.01;
      detection=make_detection(10+t,-0.7-1.2*t-0.9/1.94*(1-std::cos(1.94*t)));
      plan=nofit.process_detections({detection},timestamp,q,gs,io::GimbalMode::BIG_BUFF,false);
      fallback_control |= plan.control;
      check(!plan.fire,"unfitted big buff must never fire even after TRACKING fallback");
    }
    check(fallback_control && !nofit.state().ransac_ready && nofit.status()==buff_algo::StatusType::TRACKING,
      "unfitted-fire regression must exercise the TRACKING fallback");
    auto disabled_config = YAML::Clone(temporary.base);
    disabled_config["auto_fire"] = false;
    disabled_config["buff_fire_tolerance"] = 180;
    disabled_config["fire_gap_time"] = 0;
    auto_buff::ZjuSystem disabled(temporary.write("disabled.yaml",disabled_config));
    for (int i=0;i<360;++i) {
      const double t=i*0.01;
      detection=make_detection(20+t,-0.7-1.2*t-0.9/1.94*(1-std::cos(1.94*t)));
      plan=disabled.process_detections({detection},timestamp,q,gs,io::GimbalMode::BIG_BUFF,false);
      check(!plan.fire,"auto_fire=false must suppress fire with a valid tracked target");
    }
    check(plan.control && disabled.state().ransac_ready,"disabled-fire regression must reach a fitted model");
    timestamp = auto_buff::ZjuSystem::Clock::now()-std::chrono::seconds(1);
    plan=disabled.process_detections({detection},timestamp,q,gs,io::GimbalMode::BIG_BUFF,true);
    check(!plan.control && !plan.fire && disabled.status()==buff_algo::StatusType::LOST,
      "stale live frame must reset tracking and suppress commands");
    std::cout << "ZJU integration OK: OpenVINO, PnP/world/IMU, small/big tracking, sine fit, loss and mode reset\n";
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n'; return 1;
  }
}
