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

- **OpenVINO**：默认兼容 `/opt/intel/openvino_2024.6.0/runtime/cmake/`，其他安装路径通过 CMake 的 `OpenVINO_DIR` 指定。
- **海康相机 SDK**：仓库已内置头文件与 `amd64` / `arm64` 预编译库（`io/hikrobot/`，CMake 按架构自动链接）；系统侧需保证 USB 相机可被当前用户访问（必要时按海康文档安装 udev 规则）。换成其它相机时，只需在 `io/camera.cpp` 的工厂分支中增加实现。
- **模型资产**：`assets/0526.onnx`（四点检测）、`assets/tiny_resnet.onnx`（图案分类）、`assets/zju_buff.onnx`（浙大打符九关键点模型）。旧 YOLO11 打符模型不用于当前运行链路。
- **编译器**：主工程为 C++17，浙大算法库内部使用 C++20，需 GCC 10 或以上等支持 C++20 的编译器。

### 1.3 编译

```bash
cmake -B build
cmake --build build -j"$(nproc)"
```

OpenVINO 安装在其他位置时，可通过 `cmake -B build -DOpenVINO_DIR=/实际路径/runtime/cmake` 指定。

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

`standard_mpc`、`auto_buff_debug_mpc` 和 `auto_buff_test` 统一使用浙大完整打符链路，由 `auto_buff::ZjuSystem` 对接本工程的标定、IMU、弹道与串口：

1. `BuffDetector` 用 OpenVINO CPU 推理九关键点 ONNX 模型，无需 TensorRT/CUDA；
2. `BuffSelector` 筛选指定颜色的未激活扇叶，`BuffPnPSolver` 使用 IPPE 并处理双解；
3. 位姿经过相机 → 云台 → 世界坐标变换，再进入固定符平面坐标系，消除云台运动的影响；
4. `BuffTracker` 跟踪大小符，大符用 RANSAC 拟合正弦角速度，`BuffPredictor` 积分预测未来位置；
5. 迭代补偿处理延迟和弹丸飞行时间，输出 `auto_aim::Plan`，携带角度及差分速度、加速度前馈，经现有 SP 串口发送。打符沿用原控制接口，不经过自瞄 TinyMPC 求解器。

只有跟踪状态为 `TRACKING`、当前帧有有效观测、弹道解算成功、云台对准且发弹间隔到期时才允许开火；大符还要求 RANSAC 模型拟合成功。切换模式、时间戳回退或连续帧间隔超过 0.5 秒会重置跟踪，实车模式中超过 0.5 秒的过期图像不下发控制。主程序进入打符模式时才初始化打符系统，自瞄启动无需读取打符模型与跟踪配置。

配置见 `configs/standard3.yaml` 的“浙大打符完整链路”，跟踪参数见 `configs/zju_buff/tracker/tracker.yaml`。`buff_color` 明确指定要打的能量机关颜色，当前为 `blue`；`buff_yaw_offset` / `buff_pitch_offset` 单位为度，`predict_time` / `fire_gap_time` 单位为秒，`buff_fire_tolerance` 单位为度。请按实车颜色与标定调整。

```bash
# 实车调试：默认跟随电控，可用 --mode=small 或 --mode=big 强制模式
./build/auto_buff_debug_mpc configs/standard3.yaml
# 离线回放：输入路径不带 .avi/.txt 后缀，需配套录制数据
./build/auto_buff_test records/buff --mode=big --config-path=configs/standard3.yaml
# 无窗口回放，也可指定 --start-index / --end-index
./build/auto_buff_test records/buff --mode=small --no-gui=true
# 无硬件集成测试：含真实模型推理、合成 PnP/IMU 和大小符运动轨迹
ctest --test-dir build --output-on-failure
```

算法源码和许可证在 `tasks/auto_buff/zju/`，来源与适配说明见该目录的 `README.md`。模型与配置均在本仓库内，运行不依赖工程外的“浙大”目录。原 `buff_*` / `yolo11_buff` 类保留兼容，但上述三个入口均已切换为新实现。

---

大符速度与火控比较可加载 `zju_buff_layout.xml`，在 PlotJuggler 的 UDP Server 中接收本机 `9870` 端口的 JSON。
`standard_mpc` 的打符分支、`auto_buff_debug_mpc` 和 `auto_buff_test` 均发送以下诊断字段：

| 字段 | 含义 |
| --- | --- |
| `speed_observed` | 相邻有效观测的角差 / 时间差，处理 ±π 跨越，单位 rad/s |
| `speed_fitted` | RANSAC 模型在同一观测时间段的平均角速度，单位 rad/s，用于与差分观测对齐 |
| `speed_error` | `speed_observed - speed_fitted`，单位 rad/s |
| `speed_mae` / `speed_rmse` | 本次连续跟踪期间有效比较样本的平均绝对误差 / 均方根误差，单位 rad/s |
| `speed_samples` | 纳入统计的有效比较样本数 |
| `fit_ready` / `speed_compare_valid` | 模型是否已拟合成功 / 本帧是否可比较；比较时查看两者为 1 的区段 |
| `speed_sample_accepted` | 观测样本是否通过转速上限并被送入 RANSAC；超速异常观测保留显示及误差统计，便于发现离群点 |

原 `speed` 字段保留原有行为：大符拟合成功后是当前时刻的瞬时拟合速度，拟合前是差分速度；小符是卡尔曼速度。
切叶、奇异位置、缺少差分所需的前帧或丢失目标时，不发送有效的观测/比较数值（JSON 中为 `null`），避免把缺测画成零速度。
误差统计在模式切换、跟踪重置或完全丢失后清零。`b` 为正弦模型常数项，现也随 `a`、`w`、`phi` 一同发送。

这些误差衡量拟合与带噪观测的一致性；当前样本可能参与模型拟合，因此不能据此给出绝对准确率。
测量真实精度需使用编码器等独立真值；验证预测能力可用未参与拟合的后续帧，并检查实际打击提前量下的角度/位置误差。

布局默认打开 `Fire` 页签，火控字段与装甲板调试约定一致：

| 字段 | 含义 |
| --- | --- |
| `fire` | 本帧下发的开火请求，数值 0/1；未控制云台时为 0 |
| `fired` | 电控 `bullet_count` 相比上一反馈增加的事件，数值 0/1；第一帧只建立基准，支持 16 位计数回绕并排除计数复位造成的假事件 |
| `control` | 本帧是否控制云台，数值 0/1 |
| `fired_available` | 是否有电控弹数反馈；实车为 1，当前回放格式没有弹数反馈，因此为 0 且 `fired=null` |
| `gimbal_yaw` / `gimbal_pitch` | 电控反馈角度，rad；`Aim` 页中与 `plan_yaw` / `plan_pitch` 叠加显示 |
| `yaw_error` / `pitch_error` | 控制有效时，指令角度与反馈角度的差值，rad |
| `bullet_count` / `bullet_speed` | 电控累计发弹数 / 弹速（m/s） |

`fire=1` 表示请求，不代表已经发弹；是否收到弹数递增反馈应查看 `fired`。
实车程序遇到空帧、切换模式或退出时会发送停止指令并输出 `fire=0`。
离线回放的冷却间隔按录制时间推进；当前 avi/txt 格式只记录时间戳和四元数，没有电控 yaw/pitch、弹速和弹数，
所以回放中的开火判断基于传入的仿真状态（默认 yaw/pitch 为 0），不能还原当时的实际开火事件。

本次代码审查修复了 RANSAC 历史内点评分导致滑窗模型停止更新、数据间断后旧模型未清除、
奇异位置差分基准被重新启用、离线开火间隔误用电脑时间、大符未拟合成功仍可能开火，以及模式切换后旧自瞄规划可能下发等问题。
主程序的串口输出统一用互斥锁保护，规划线程异常会发送停止指令并以错误状态退出。
编译及集成测试已通过；本地 UDP 验证捕获 201 条合成数据，含三次间隔 0.7 秒的开火请求及独立模拟弹数反馈。
验证记录在 `build/buff_fire_review.json`，曲线数据在 `build/buff_fire_trace.csv`；本机未安装 PlotJuggler，未进行界面或硬件实测。

```bash
# 用合成轨迹向 PlotJuggler 发送含 fire=1 的数据，无需相机或串口。
# fired 在这个测试中来自模拟弹数反馈。
./build/zju_buff_integration_test configs/standard3.yaml --emit-telemetry
```

### 3.4 深大模型库（下载与验证）

[SZURPVision/26_NNDeployment_Lib_and_Detection_Models](https://github.com/SZURPVision/26_NNDeployment_Lib_and_Detection_Models)
已独立克隆到 `assets/26_NNDeployment_Lib_and_Detection_Models/`，模型文件在其 `所有模型/` 目录。
检出的版本为 `ccb5dfe09696edeea445ffb8f99adaa7c383ec3a`。采用按需克隆，只检出模型、源码、说明和示例图片，排除了所有视频素材。
该独立 checkout 已由主工程 `.gitignore` 排除，其他机器可按以下步骤获取：

```bash
git clone --depth 1 --filter=blob:none --no-checkout \
  https://github.com/SZURPVision/26_NNDeployment_Lib_and_Detection_Models.git \
  assets/26_NNDeployment_Lib_and_Detection_Models
git -C assets/26_NNDeployment_Lib_and_Detection_Models sparse-checkout set --no-cone \
  '/.gitignore' '/CMakeLists.txt' '/LICENSE' '/README.md' '/src/' '/所有模型/' '/resource/images/'
git -C assets/26_NNDeployment_Lib_and_Detection_Models checkout main
```

2026-12-05 本机使用 OpenVINO 2024.6.0、OpenCV 4.10.0、CPU 验证结果：

| 模型 | 推理与解码检查 | 与当前工程的兼容性 |
| --- | --- | --- |
| Infantry V5 | OpenVINO IR 加载、推理通过；本地录像抽帧检出目标；现有 `YOLOV5` 类在开启及关闭传统角点细化时均通过检查 | 输入 `[1,3,640,640]`、输出 `[1,25200,22]`，可由当前 V5 检测接口读取 |
| Infantry V8 | OpenVINO IR 与 ONNX 均加载、推理通过；上游部署库在本地录像抽帧上检出目标，四关键点有效 | 输入 `[1,3,480,640]`、输出 `[1,21,6300]`，需适配预处理和解码 |
| Rune V8 | OpenVINO IR 与 ONNX 均加载、推理通过，输出有限值；两张上游带标注的展示图片在 0.5 阈值下均无检出，尚未确认检测效果 | 输出 `[1,18,6300]`，是五关键点、三类别协议，不能直接接到浙大九关键点、颜色与激活状态组合分类协议 |

V5、V8 使用上游部署库时，空白图返回空结果，空输入会被拒绝。验证记录在本地 `build/szurpv_validation/report.json`，预览图片也在该目录。
这次仅下载与检查，`configs/standard3.yaml` 中当前自瞄和打符的模型路径均未改动；上述小样本检查不代表实车识别精度或稳定性验证。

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
| `zju_buff_integration_test` | 无硬件验证浙大打符模型、位姿变换、跟踪与预测 |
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
