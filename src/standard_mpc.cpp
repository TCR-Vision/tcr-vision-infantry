#include <chrono>
#include <memory>
#include <mutex>
#include <opencv2/opencv.hpp>
#include <thread>

#include "io/camera.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_buff/zju_system.hpp"
#include "tools/exiter.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/plotter.hpp"
#include "tools/recorder.hpp"

const std::string keys =
  "{help h usage ? | | 输出命令行参数说明}"
  "{@config-path   | configs/standard3.yaml| yaml配置文件路径 }";

using namespace std::chrono_literals;

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  auto config_path = cli.get<std::string>("@config-path");
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  if (!cli.check()) { cli.printErrors(); return 1; }

  tools::Exiter exiter;
  tools::Plotter plotter;
  tools::Recorder recorder;

  io::Gimbal gimbal(config_path);
  io::Camera camera(config_path);

  auto_aim::YOLO yolo(config_path, true);
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);
  auto_aim::Planner planner(config_path);

  tools::ThreadSafeQueue<std::optional<auto_aim::Target>, true> target_queue(1);
  target_queue.push(std::nullopt);

  // 进入打符模式后才读取其模型/跟踪配置，自瞄启动不依赖这些资源。
  std::unique_ptr<auto_buff::ZjuSystem> buff_system;

  cv::Mat img;
  std::chrono::steady_clock::time_point t;

  std::atomic<bool> quit = false;
  std::atomic<int> exit_code{0};
  std::mutex control_mutex;

  std::atomic<io::GimbalMode> mode{io::GimbalMode::IDLE};
  std::atomic<uint64_t> mode_generation{0};
  const auto publish_buff = [&](const auto_aim::Plan& plan, const io::GimbalState& gs) {
    auto data = buff_system ? buff_system->telemetry(plan, gs) :
      nlohmann::json{{"control", 0}, {"fire", 0}, {"fired", nullptr}, {"fired_available", 0}};
    data["mode"] = static_cast<int>(mode.load());
    plotter.plot(data);
  };

  auto plan_thread = std::thread([&]() {
    try {
      while (!quit) {
        if (!target_queue.empty() && mode == io::GimbalMode::AUTO_AIM) {
          const auto generation = mode_generation.load();
          auto target = target_queue.front();
          auto gs = gimbal.state();
          auto plan = planner.plan(target, gs.bullet_speed);

          {
            std::lock_guard<std::mutex> lock(control_mutex);
            if (generation == mode_generation && mode == io::GimbalMode::AUTO_AIM &&
                gimbal.mode() == io::GimbalMode::AUTO_AIM)
              gimbal.send(plan.control, plan.fire, plan.yaw, plan.yaw_vel, plan.yaw_acc,
                          plan.pitch, plan.pitch_vel, plan.pitch_acc);
          }

          std::this_thread::sleep_for(10ms);
        } else
          std::this_thread::sleep_for(200ms);
      }
    } catch (const std::exception& error) {
      tools::logger()->error("Planning stopped: {}", error.what());
      exit_code = 1;
      quit = true;
      std::lock_guard<std::mutex> lock(control_mutex);
      gimbal.send(false, false, 0, 0, 0, 0, 0, 0);
      plotter.plot({{"control", 0}, {"fire", 0}, {"fired", nullptr}});
    }
  });

  try {
    while (!exiter.exit() && !quit) {
      {
        std::lock_guard<std::mutex> lock(control_mutex);
        const auto next_mode = gimbal.mode();
        if (next_mode != mode) {
          ++mode_generation;
          target_queue.push(std::nullopt);
          mode = next_mode;
          if (buff_system) buff_system->reset();
          gimbal.send(false, false, 0, 0, 0, 0, 0, 0);
          publish_buff(auto_aim::Plan{}, gimbal.state());
          tools::logger()->info("Switch to {}", gimbal.str(next_mode));
        }
      }

      camera.read(img, t);
      if (quit) break;
      if (img.empty()) {
        if (buff_system) buff_system->reset();
        std::lock_guard<std::mutex> lock(control_mutex);
        ++mode_generation;
        target_queue.push(std::nullopt);
        gimbal.send(false, false, 0, 0, 0, 0, 0, 0);
        publish_buff(auto_aim::Plan{}, gimbal.state());
        continue;
      }
      auto q = gimbal.q(t);
      auto gs = gimbal.state();
      recorder.record(img, q, t);
      solver.set_R_gimbal2world(q);

      /// 自瞄
      if (mode.load() == io::GimbalMode::AUTO_AIM) {
        auto armors = yolo.detect(img);
        auto targets = tracker.track(armors, t);
        if (!targets.empty())
          target_queue.push(targets.front());
        else
          target_queue.push(std::nullopt);
      }

      /// 打符
      else if (mode.load() == io::GimbalMode::SMALL_BUFF || mode.load() == io::GimbalMode::BIG_BUFF) {
        if (!buff_system) buff_system = std::make_unique<auto_buff::ZjuSystem>(config_path);
        const auto buff_plan = buff_system->process(img, t, q, gs, mode.load());
        std::lock_guard<std::mutex> lock(control_mutex);
        if (quit || gimbal.mode() != mode.load()) {
          gimbal.send(false, false, 0, 0, 0, 0, 0, 0);
          buff_system->reset();
          publish_buff(auto_aim::Plan{}, gs);
          continue;
        }
        gimbal.send(
          buff_plan.control, buff_plan.fire, buff_plan.yaw, buff_plan.yaw_vel, buff_plan.yaw_acc,
          buff_plan.pitch, buff_plan.pitch_vel, buff_plan.pitch_acc);
        publish_buff(buff_plan, gs);

      } else {
        std::lock_guard<std::mutex> lock(control_mutex);
        gimbal.send(false, false, 0, 0, 0, 0, 0, 0);
        publish_buff(auto_aim::Plan{}, gs);
      }
    }

  } catch (const std::exception& error) {
    tools::logger()->error("Vision pipeline stopped: {}", error.what());
    exit_code = 1;
  }
  quit = true;
  if (plan_thread.joinable()) plan_thread.join();
  gimbal.send(false, false, 0, 0, 0, 0, 0, 0);
  publish_buff(auto_aim::Plan{}, gimbal.state());

  return exit_code.load();
}
