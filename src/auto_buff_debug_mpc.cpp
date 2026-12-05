#include <iostream>
#include <opencv2/opencv.hpp>
#include "io/camera.hpp"
#include "tasks/auto_buff/zju_system.hpp"
#include "tools/exiter.hpp"
#include "tools/plotter.hpp"

int main(int argc, char* argv[]) {
  cv::CommandLineParser cli(argc, argv,
    "{help h usage ? | | 输出参数说明}"
    "{@config-path | configs/standard3.yaml | 配置文件}"
    "{mode | auto | auto 跟随电控，small/big 强制调试指定模式}");
  if (cli.has("help")) { cli.printMessage(); return 0; }
  const auto config = cli.get<std::string>(0);
  const auto requested = cli.get<std::string>("mode");
  if (!cli.check() || (requested != "auto" && requested != "small" && requested != "big")) {
    cli.printErrors();
    std::cerr << "mode must be auto, small or big\n"; return 1;
  }
  auto_buff::ZjuSystem system(config);
  tools::Exiter exiter;
  tools::Plotter plotter;
  io::Gimbal gimbal(config);
  io::Camera camera(config);
  cv::Mat image;
  std::chrono::steady_clock::time_point timestamp;
  int exit_code = 0;
  try {
    while (!exiter.exit()) {
      camera.read(image, timestamp);
      if (image.empty()) {
        system.reset();
        gimbal.send(false,false,0,0,0,0,0,0);
        plotter.plot(system.telemetry(auto_aim::Plan{}, gimbal.state()));
        continue;
      }
      const auto mode = requested == "small" ? io::GimbalMode::SMALL_BUFF :
        requested == "big" ? io::GimbalMode::BIG_BUFF : gimbal.mode();
      const auto gs = gimbal.state();
      const auto plan = system.process(image, timestamp, gimbal.q(timestamp), gs, mode);
      if (requested == "auto" && gimbal.mode() != mode) {
        system.reset();
        gimbal.send(false,false,0,0,0,0,0,0);
        plotter.plot(system.telemetry(auto_aim::Plan{}, gs));
        continue;
      }
      gimbal.send(plan.control, plan.fire, plan.yaw, plan.yaw_vel, plan.yaw_acc,
                  plan.pitch, plan.pitch_vel, plan.pitch_acc);
      for (const auto& item : system.selected()) {
        for (const auto& point : {item.t, item.l, item.b, item.r})
          cv::circle(image, {cvRound(point.x()), cvRound(point.y())}, 4, {0,255,0}, -1);
      }
      auto data = system.telemetry(plan, gs);
      data["mode"] = static_cast<int>(mode);
      plotter.plot(data);
      cv::putText(image, "ZJU status=" + std::to_string(static_cast<int>(system.status())) +
        " control=" + std::to_string(plan.control) + " fire=" + std::to_string(plan.fire),
        {20,30}, cv::FONT_HERSHEY_SIMPLEX, 0.6, {0,255,0}, 2);
      cv::resize(image, image, {}, 0.5, 0.5);
      cv::imshow("ZJU buff", image);
      const int key = cv::waitKey(1);
      if (key == 'q' || key == 27) break;
    }
  } catch (const std::exception& error) {
    std::cerr << "ZJU buff stopped: " << error.what() << '\n';
    exit_code = 1;
  }
  gimbal.send(false,false,0,0,0,0,0,0);
  plotter.plot(system.telemetry(auto_aim::Plan{}, gimbal.state()));
  cv::destroyAllWindows();
  return exit_code;
}
