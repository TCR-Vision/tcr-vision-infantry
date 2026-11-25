# 步兵自瞄视觉框架

> 基于同济大学 SuperPower 战队开源作品 **[sp_vision_25（济瞄）](https://github.com/TongjiSuperPower/sp_vision_25)** 二次开发。

<img width="2400" height="600" alt="步兵自瞄视觉框架" src="https://github.com/user-attachments/assets/e142d66f-7240-4849-9a96-8b8919c09dfe" />

面向 RoboMaster 步兵的自动瞄准与自动火控视觉代码。框架负责从相机取图、识别装甲板、估计整车运动状态，到规划云台轨迹并判断开火时机，最终通过串口把「期望轨迹 + 速度/加速度前馈」交给下位机执行。

## 特性

- **无 ROS 依赖**：纯 C++17 + OpenCV + OpenVINO，不需要学习 ROS 即可上手。
- **双线程结构**：视觉主循环负责感知，独立的规划线程以 10 ms 周期输出指令，两者通过容量为 1 的队列交接目标。
- **轨迹规划器**：用 TinyMPC 求解带加速度约束的二次规划，替代基于经验的分段决策，同时输出位置、速度与加速度。
- **整车估计**：11 维扩展卡尔曼滤波估计旋转中心、速度、yaw 角速度、装甲板半径与高度差，可推演任意时刻的全部装甲板位置。
- **双路径识别**：神经网络四点检测为主路径，传统图像处理负责角点细化与兜底，两路输出统一的 `Armor` 结构。
- **可回放调试**：录制「视频 + 时间戳 + 四元数」，配合 PlotJuggler 曲线复盘，实现赛前排查、赛后重现。
- **完整标定链**：相机内参、手眼标定与数据采集程序齐备。

## 目录

- [1 快速开始](#1-快速开始)
- [2 软件架构](#2-软件架构)
- [3 核心模块](#3-核心模块)
- [4 标定](#4-标定)
- [5 测试程序](#5-测试程序)
- [6 目录结构](#6-目录结构)
- [7 主要变更](#7-主要变更)

---

## 1 快速开始

### 1.1 参考环境

| 项目 | 参考配置 |
| --- | --- |
| 操作系统 | Ubuntu 22.04（x86_64） |
| 相机 | 海康 MV-CS 系列工业相机（USB3.0） |
| 下位机 | 搭载STM32H723VGT6  |
| IMU | 外置六轴双IMU模块 - BMI088+BMI270 |
| 推理 | OpenVINO 2024.6，CPU 或 Intel GPU |
| 调试 | PlotJuggler（曲线）、NoMachine（远程桌面） |

### 1.2 安装依赖

- [HikRobot SDK](https://www.hikrobotics.com/cn2/source/support/software/MVS_STD_GML_V2.1.2_231116.zip)
- [OpenVINO](https://docs.openvino.ai/2024/get-started/install-openvino/install-openvino-archive-linux.html)
- [Ceres](http://ceres-solver.org/installation.html)
- 其余：
```bash
sudo apt install -y \
        git \
        g++ \
        cmake \
        can-utils \
        libopencv-dev \
        libfmt-dev \
        libeigen3-dev \
        libspdlog-dev \
        libyaml-cpp-dev \
        libusb-1.0-0-dev \
        nlohmann-json3-dev \
        openssh-server \
        screen
```

另外需要：

- **OpenVINO**：`CMakeLists.txt` 中写死了 `OpenVINO_DIR=/opt/intel/openvino_2024.6.0/runtime/cmake/`，安装路径不同请自行修改。
- **海康相机 SDK**：仓库已内置头文件与 `amd64` / `arm64` 预编译库（`io/hikrobot/`，CMake 按架构自动链接）；系统侧需保证 USB 相机可被当前用户访问（必要时按海康文档安装 udev 规则）。换成其它相机时，只需在 `io/camera.cpp` 的工厂分支中增加实现。
- **模型资产**：`assets/0526.onnx`（四点检测）、`assets/tiny_resnet.onnx`（图案分类）、`assets/yolo11_buff_int8.xml/.bin`（能量机关）。

### 1.3 编译

```bash
cmake -B build
cmake --build build -j"$(nproc)"
```

### 1.4 demo测试
   ```bash
   ./build/auto_aim_test
   ```
### 1.5 运行

```bash
# 步兵主程序（YAML 为位置参数）
./build/standard_mpc configs/standard3.yaml
 
# 查看任意程序的命令行参数
./build/standard_mpc --help
```

> 运行前请确认：串口设备存在（`/dev/gimbal` 或 `/dev/ttyACM0`，见 [1.6](#16-串口与-udev)）、相机可被当前用户访问、YAML 中的内参/手眼矩阵与实车一致。

### 1.6 串口与 udev

授予串口权限，将当前用户加入 `dialout` 组：

```bash
sudo usermod -a -G dialout $USER
```

获取串口 ID（`serial`、`idVendor`、`idProduct`），把 `/dev/ttyACM0` 换成实际设备名：

```bash
udevadm info -a -n /dev/ttyACM0 | grep -E '({serial}|{idVendor}|{idProduct})'
```

创建 udev 规则文件：

```bash
sudo touch /etc/udev/rules.d/99-usb-serial.rules
```

把查到的 ID 写入该文件，`SYMLINK` 是规则生效后的固定串口名：

```
SUBSYSTEM=="tty", ATTRS{idVendor}=="0483", ATTRS{idProduct}=="5740", ATTRS{serial}=="3879354E3034", SYMLINK+="gimbal"
```

重新加载规则并确认设备链接：

```bash
sudo udevadm control --reload-rules
sudo udevadm trigger
ls -l /dev/gimbal
```

期望输出示例：`/dev/gimbal -> ttyACM0`。

### 1.7 注册自启

确保已安装 `screen`：

```bash
sudo apt install screen
```

创建 `.desktop` 文件：

```bash
mkdir ~/.config/autostart/
touch ~/.config/autostart/sp_vision.desktop
```

写入以下内容，`Exec` 必须为当前项目目录下 `autostart.sh` 的绝对路径：

```ini
[Desktop Entry]
Type=Application
Exec=/home/rm/Desktop/sp_vision_25/autostart.sh
Name=sp_vision
```

字段说明见 [Desktop Entry 规范](https://specifications.freedesktop.org/desktop-entry-spec/desktop-entry-spec-latest.html)。

赋予 `autostart.sh` 可执行权限：

```bash
chmod +x autostart.sh
```

---

## 2 软件架构

<img width="2400" height="2000" alt="软件架构总览" src="https://github.com/user-attachments/assets/d7709d79-5e75-42ee-83e9-87c5d0964950" />

框架按四层解耦，应用层只负责编排，每一层都可以单独替换：

| 层 | 目录 | 职责 |
| --- | --- | --- |
| 应用层 | `src/` | 各程序的 `main`：步兵主程序、自瞄调试、打符调试 |
| 任务层 | `tasks/` | `auto_aim` 自瞄功能组、`auto_buff` 打符功能组 |
| 工具层 | `tools/` | YAML、日志、绘图、录制、EKF、弹道、数学、队列、CRC 等 |
| 硬件抽象层 | `io/` | 相机、云台串口、指令结构、跨平台串口库 |



---

## 3 核心模块

### 3.1 感知与决策链路

<img width="2400" height="760" alt="感知与决策链路" src="https://github.com/user-attachments/assets/08115752-b384-459d-a7c3-cb53e7d5947d" />

自瞄链路由四段组成：装甲板识别器输出四点像素与图案类别；`Solver` 结合相机内外参、手眼矩阵与云台四元数解算世界坐标；`Tracker` / `Target` 用状态机与 11 维 EKF 估计整车运动状态；`Planner` 在此基础上推演轨迹并决策开火。

### 3.2 轨迹规划器

<img width="2400" height="1840" alt="轨迹规划器" src="https://github.com/user-attachments/assets/05bbd8ee-215e-4dc7-bf87-26a5d5c7bdb4" />

`Planner` 先把目标按子弹飞行时间预测到命中时刻，生成未来 `HORIZON = 100` 步（`DT = 10 ms`）的目标轨迹；再用 TinyMPC 在加速度约束下（`max_yaw_acc` / `max_pitch_acc`）求解云台可跟随的轨迹，取 `t + 0.5 s` 处的角度、角速度与加速度作为前馈下发；最后比较规划轨迹与目标轨迹在未来时刻的偏差，小于 `fire_thresh` 时开火。

目标轨迹在装甲板切换处不连续，规划器提前减速，把跳变转化为云台追得上的过渡段；开火判定放在未来时刻，用于补偿「发指令 → 子弹出膛」的延迟。

### 3.3 打符（auto_buff）

打符与自瞄共用同一条串口与同一套规划输出：

1. `Buff_Detector`（YOLO11 INT8）检测能量机关扇叶；
2. `Buff_Solver` 用 `solvePnP`（IPPE）解算扇叶位姿，再经相机 → 云台 → 世界系的坐标变换得到扇叶三维坐标；
3. `SmallTarget` / `BigTarget` 分别用 EKF 预测，大符额外用 RANSAC 正弦拟合转速，`Voter` 判断旋转方向；
4. `Aimer::mpc_aim` 做预测时间补偿并调用 MPC 生成轨迹，最终由 `Gimbal::send` 下发。

---

## 4 标定

```bash
# 1) 采集标定板图像与对应四元数
./build/capture configs/calibration.yaml

# 2) 相机内参
./build/calibrate_camera configs/calibration.yaml

# 3) 手眼标定（相机 → 云台）
./build/calibrate_handeye configs/calibration.yaml

```

标定结果回填到对应 `configs/*.yaml` 的 `camera_matrix`、`distort_coeffs`、`R_camera2gimbal`、`t_camera2gimbal`。`capture` 需要连接下位机以同步四元数。

---

## 5 测试程序

| 程序 | 用途 |
| --- | --- |
| `standard_mpc` | 步兵主程序：自瞄 + 打符，双线程 |
| `auto_aim_debug_mpc` | 自瞄实车调试，输出曲线到 PlotJuggler |
| `auto_buff_debug_mpc` | 打符实车调试 |
| `auto_aim_test` | 回放录制视频，验证识别/估计/瞄准链路（决策使用 `Aimer`，无需硬件） |
| `auto_buff_test` | 回放打符视频 |
| `detector_video_test` | 仅识别器（视频输入） |
| `camera_test` / `camera_detect_test` | 相机取流测试 / 相机 + 识别器 |
| `gimbal_test` | 云台串口通信测试 |
| `fire_test` | 发弹链路测试 |
| `handeye_test` | 手眼标定结果验证 |
| `planner_test` | 规划器实车测试（可指定目标距离与角速度） |
| `planner_test_offline` | 规划器离线测试 |

录制数据格式为「avi + txt」：视频逐帧对应一行时间戳与四元数，回放程序据此还原完整感知链路。调试时把 `data` 打包为 JSON 发往 `127.0.0.1:9870`，在 PlotJuggler 中订阅即可。

---

## 6 目录结构

```text
tcr_vision_infantry
├── assets/
├── calibration/
│   ├── capture.cpp                 # 标定数据采集（图像 + 四元数）
│   ├── calibrate_camera.cpp        # 相机内参标定
│   ├── calibrate_handeye.cpp       # 手眼标定
│   └── split_video.cpp             # 录制视频切分
├── configs/
├── io/
├── src/
│   ├── standard_mpc.cpp
│   ├── auto_aim_debug_mpc.cpp
│   └── auto_buff_debug_mpc.cpp
├── tasks/
│   ├── auto_aim/                   # 自瞄相关算法实现
│   └── auto_buff/                  # 打符相关算法实现
├── tests/                          # 独立测试程序
├── tools/                          # 工具层
├── CMakeLists.txt
├── LICENSE
└── autostart.sh
```

---

## 7 主要变更

本版本相对上游的主要调整（均为结构层面）：

- **聚焦步兵与打符**：移除哨兵 / 无人机 / 全向感知 / ROS2 / 多线程旧入口，代码量与依赖显著收敛。
- **主程序统一为双线程 MPC 方案**：`standard_mpc` 采用「视觉主循环 + 10 ms 规划线程」，队列容量为 1。
- **通信统一为串口 SP 协议**：定长结构体 + CRC16，控制帧携带速度与加速度前馈；移除 CAN 与 USB 相机分支。
- **识别与打符模型精简**：检测统一为 YOLOv5 风格 OpenVINO 模型，打符使用 YOLO11 INT8。
- **配置与资产清理**：YAML 精简为当前实际使用的字段；清理未使用的模型与代码。
