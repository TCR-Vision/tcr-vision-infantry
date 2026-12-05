#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <opencv2/opencv.hpp>

#include "tasks/auto_buff/zju_system.hpp"
#include "tools/exiter.hpp"
#include "tools/math_tools.hpp"
#include "tools/plotter.hpp"

const std::string keys =
  "{help h usage ? | | 输出命令行参数说明}"
  "{config-path c | configs/standard3.yaml | yaml配置文件路径}"
  "{start-index s | 0 | 视频起始帧下标}"
  "{end-index e | 0 | 视频结束帧下标，0 为视频末尾}"
  "{mode | big | small/big，回放大小符模式}"
  "{bullet-speed | 24 | 弹速，m/s}"
  "{no-gui | false | 无窗口回放}"
  "{@input-path | | avi和txt文件的路径前缀}";

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) { cli.printMessage(); return 0; }
  const auto input = cli.get<std::string>(0);
  const auto config = cli.get<std::string>("config-path");
  const int start = cli.get<int>("start-index");
  const int end = cli.get<int>("end-index");
  const auto requested = cli.get<std::string>("mode");
  const double speed = cli.get<double>("bullet-speed");
  const bool no_gui = cli.get<bool>("no-gui");
  if (!cli.check() || input.empty() || start < 0 || (end > 0 && end < start) ||
      (requested != "small" && requested != "big") || !std::isfinite(speed) || speed < 10) {
    cli.printErrors();
    std::cerr << "请指定视频路径前缀、有效帧范围、small/big 模式和不低于 10 m/s 的弹速\n";
    return 1;
  }

  try {
    cv::VideoCapture video(input + ".avi");
    std::ifstream metadata(input + ".txt");
    if (!video.isOpened() || !metadata.is_open())
      throw std::runtime_error("无法打开回放视频或时间戳文件: " + input);
    auto_buff::ZjuSystem system(config);
    tools::Exiter exiter;
    tools::Plotter plotter;
    const auto mode = requested == "small" ? io::GimbalMode::SMALL_BUFF : io::GimbalMode::BIG_BUFF;
    const auto origin = auto_buff::ZjuSystem::Clock::now();
    io::GimbalState gs{};
    gs.bullet_speed = speed;
    cv::Mat image;
    int processed = 0;
    for (int frame = 0; !exiter.exit() && (end <= 0 || frame <= end); ++frame) {
      if (!video.read(image)) break;
      double seconds, w, x, y, z;
      if (!(metadata >> seconds >> w >> x >> y >> z) || !std::isfinite(seconds) || seconds < 0)
        throw std::runtime_error("回放时间戳文件无效或帧数不足，帧: " + std::to_string(frame));
      if (frame < start) continue;
      const Eigen::Quaterniond q(w, x, y, z);
      if (!q.coeffs().allFinite() || q.norm() < 1e-6)
        throw std::runtime_error("回放四元数无效，帧: " + std::to_string(frame));
      const auto timestamp = origin + std::chrono::duration_cast<auto_buff::ZjuSystem::Clock::duration>(
        std::chrono::duration<double>(seconds));
      // 回放采用录制时间，避免把回放处理速度当成感知延迟。
      const auto plan = system.process(image, timestamp, q, gs, mode, false);
      auto data = system.telemetry(plan);
      data.update({{"t", seconds}, {"mode", static_cast<int>(mode)}});
      plotter.plot(data);
      ++processed;
      if (no_gui) continue;
      for (const auto& item : system.selected())
        for (const auto& point : {item.t, item.l, item.b, item.r})
          cv::circle(image, {cvRound(point.x()), cvRound(point.y())}, 4, {0,255,0}, -1);
      cv::putText(image, "ZJU " + requested + " frame=" + std::to_string(frame) +
        " status=" + std::to_string(static_cast<int>(system.status())) +
        " control=" + std::to_string(plan.control), {20,30},
        cv::FONT_HERSHEY_SIMPLEX, 0.6, {0,255,0}, 2);
      cv::imshow("ZJU buff replay", image);
      int key = cv::waitKey(1);
      if (key == ' ') key = cv::waitKey(0);
      if (key == 'q' || key == 27) break;
    }
    if (!no_gui) cv::destroyAllWindows();
    if (processed == 0) throw std::runtime_error("指定帧范围内没有可回放的图像");
    std::cout << "ZJU buff replay: " << processed << " frames\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
