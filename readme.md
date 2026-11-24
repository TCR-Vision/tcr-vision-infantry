# 步兵自瞄视觉框架

> 基于同济大学 SuperPower 战队开源作品 **[sp_vision_25（济瞄）](https://github.com/TongjiSuperPower/sp_vision_25)** 二次开发。

<img width="2800" height="640" alt="步兵自瞄视觉框架" src="https://github.com/user-attachments/assets/aa6f9f95-2700-4903-9937-6bb3635ebb63" />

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
- [4 配置说明](#4-配置说明)
- [5 标定与部署](#5-标定与部署)
- [6 测试程序](#6-测试程序)
- [7 目录结构](#7-目录结构)
- [8 自瞄轨迹理论](#8-自瞄轨迹理论)
- [9 主要变更](#9-主要变更)
- [10 致谢](#10-致谢)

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

> 运行前请确认：串口设备存在（`/dev/gimbal` 或 `/dev/ttyACM0`，见 [5.2](#52-串口与-udev)）、相机可被当前用户访问、YAML 中的内参/手眼矩阵与实车一致。

---

## 2 软件架构

<img width="2800" height="2020" alt="软件架构总览" src="https://github.com/user-attachments/assets/45a70b47-5143-41b8-a7c7-2a261f548cd2" />

框架按四层解耦，应用层只负责编排，每一层都可以单独替换：

| 层 | 目录 | 职责 |
| --- | --- | --- |
| 应用层 | `src/` | 各程序的 `main`：步兵主程序、自瞄调试、打符调试 |
| 任务层 | `tasks/` | `auto_aim` 自瞄功能组、`auto_buff` 打符功能组 |
| 工具层 | `tools/` | YAML、日志、绘图、录制、EKF、弹道、数学、队列、CRC 等 |
| 硬件抽象层 | `io/` | 相机、云台串口、指令结构、跨平台串口库 |

为什么要分层：步兵同时需要自瞄与打符，而**相机只能被一个进程打开**。因此把功能拆成「功能组」而不是独立程序，由唯一的 `main` 根据下位机发来的模式切换执行分支；新增兵种只需要写新的 `main`。

### 2.1 数据流

<img width="2800" height="2080" alt="自瞄数据流与双线程主循环" src="https://github.com/user-attachments/assets/2ad17a67-9192-4b27-9029-7fe980e6b7b3" />

`standard_mpc` 的运行结构：

1. **串口线程**（`io::Gimbal`）持续读取下位机帧，校验 CRC16，把四元数与接收时刻写入队列，同时更新模式、弹速与弹丸计数。
2. **视觉主循环**：取图 → `gimbal.q(t)` 做四元数插值对齐 → 按模式分发。
   - `AUTO_AIM`：YOLO 检测 → Solver 解算（在 Tracker 内部调用）→ EKF 更新 → 推入目标队列。
   - `SMALL_BUFF` / `BIG_BUFF`：Buff 检测 → 解算 → 目标建模 → MPC 瞄准。
3. **规划线程**：从队列取出最新目标，调用 `Planner::plan` 得到轨迹与开火标志，通过串口下发；周期 10 ms。

目标队列容量为 1 且「丢旧留新」，保证规划使用的永远是最新状态，同时不给感知线程引入阻塞。

---

## 3 核心模块

### 3.1 识别器

<img width="2800" height="2000" alt="装甲板识别器" src="https://github.com/user-attachments/assets/4807aefd-9e2b-40aa-828d-65086fe1c450" />

主路径基于 OpenVINO 推理的四点检测模型（YOLOv5 风格输出：`xywh + 4 keypoints + conf + color(4) + cls(9)`），后接置信度过滤、NMS、`Armor` 构建与合法性校验；随后可选用传统方法对四个角点做 PCA 二次矫正，提升 PnP 精度。

传统处理路径保留为兜底：二值化 → 灯条轮廓 → 几何约束 → 灯条配对 → ResNet 图案分类 → 同色配对与去重。两条路径输出同一种 `Armor` 结构，下游无感知。

### 3.2 位姿解算（Solver）

`Solver::solve` 把像素坐标与相机内外参、手眼矩阵、云台四元数串联起来，解算装甲板在世界坐标系下的位置与姿态，并对 yaw 做重投影误差优化；`set_R_gimbal2world` 每帧更新云台姿态，保证「图像时间戳 ↔ 四元数时间戳」一致。

### 3.3 整车估计器

<img width="2800" height="1800" alt="整车状态估计器" src="https://github.com/user-attachments/assets/534a91d4-3032-4cea-a773-80a0ed504599" />

`Tracker` 用状态机管理目标生命周期（`lost → detecting → tracking → temp_lost`），`Target` 内部维护 11 维 EKF：

```
x = [x, vx, y, vy, z, vz, θ, ω, r, l, h]
```

- `predict`：匀速模型 + 匀角速度外推，过程噪声按分段白噪声模型设计。
- `update`：把观测到的装甲板位姿与滤波预测的候选板按角度/距离匹配，取残差最小者更新。
- **装甲板跳变检测**：id 变化即 `jumped = true`，供决策器判断当前是否处于小陀螺换板阶段。
- **健康检查**：`dt > 0.1 s`、协方差发散、滑动窗口 NIS 失败占比过高时，直接重置为 `lost`，避免把错误状态喂给规划器。

### 3.4 轨迹规划器

<img width="2800" height="1960" alt="轨迹规划器" src="https://github.com/user-attachments/assets/d7527ccb-5815-42e8-9dbf-2b0681cc9851" />

`Planner::plan` 的流程：

1. 依据距离与弹速解算飞行时间，把目标预测到子弹到达时刻。
2. 选取水平距离最近的装甲板作为瞄准目标，生成未来 `HORIZON = 100` 步（`DT = 10 ms`）的目标轨迹（yaw / pitch 及其角速度）。
3. 用 TinyMPC 分别对 yaw、pitch 求解二次规划：

   ```
   min  Σ (x_k - x_ref,k)ᵀ Q (x_k - x_ref,k) + u_kᵀ R u_k
   s.t. x_{k+1} = A x_k + B u_k
        |u_k| ≤ max_acc（yaw 与 pitch 分别配置）
   ```

4. 取 `t + 0.5 s` 处的状态与输入，作为目标角度、速度、加速度前馈下发。
5. 比较「目标轨迹」与「规划轨迹」在未来时刻的偏差，小于 `fire_thresh` 时置 `fire = true`。

设计要点：目标轨迹在装甲板切换处不连续，直接跟踪必然超调；规划器提前减速，把跳变转化为云台追得上的过渡段。开火判定放在未来时刻，补偿「发指令 → 子弹出膛」的延迟。

### 3.5 打符（auto_buff）

打符与自瞄共用同一条串口与同一套规划输出：

1. `Buff_Detector`（YOLO11 INT8）检测能量机关扇叶；
2. `Buff_Solver` 用 `solvePnP`（IPPE）解算扇叶位姿，再经相机 → 云台 → 世界系的坐标变换得到扇叶三维坐标；
3. `SmallTarget` / `BigTarget` 分别用 EKF 预测，大符额外用 RANSAC 正弦拟合转速，`Voter` 判断旋转方向；
4. `Aimer::mpc_aim` 做预测时间补偿并调用 MPC 生成轨迹，最终由 `Gimbal::send` 下发。

### 3.6 通信协议

<img width="2800" height="1720" alt="串口通信协议" src="https://github.com/user-attachments/assets/f47b312e-5d6d-449b-a665-07a68dd2cabf" />

视觉与下位机之间只有两种定长帧，结构体以 `__attribute__((packed))` 打包并带 CRC16：

| 帧 | 方向 | 大小 | 关键字段 |
| --- | --- | --- | --- |
| `GimbalToVision` | 下位机 → 视觉 | 43 B | 模式、四元数、yaw/pitch 及角速度、弹速、弹丸计数 |
| `VisionToGimbal` | 视觉 → 下位机 | 29 B | 控制模式、yaw/pitch 及速度/加速度前馈 |

`VisionToGimbal.mode`：`0` 不控制，`1` 控制云台不开火，`2` 控制云台并开火。视觉侧只输出「期望轨迹 + 前馈」，控制律与执行机构留在下位机。

---

## 4 配置说明

所有参数集中在 `configs/*.yaml`，程序通过位置参数指定。`configs/standard3.yaml` 为步兵配置，`configs/demo.yaml` 为 demo 配置，`configs/example.yaml` 可作为字段模板。关键字段：

| 分组 | 字段 | 说明 |
| --- | --- | --- |
| 识别 | `enemy_color` | 敌方颜色（红/蓝） |
| 识别 | `yolo_name`、`yolov5_model_path` | 检测模型与权重 |
| 识别 | `use_roi`、`roi` | 是否启用 ROI 裁剪 |
| 传统法 | `threshold`、`max_angle_error` 等 | 灯条与装甲板几何阈值 |
| 估计 | `min_detect_count` | 进入 tracking 所需的连续命中帧数 |
| 估计 | `max_temp_lost_count` | 普通目标允许的短时丢失帧数 |
| 估计 | `outpost_max_temp_lost_count` | 前哨站单独放宽的阈值 |
| 决策 | `decision_speed` | 高/低速分档阈值（rad/s） |
| 决策 | `high_speed_delay_time`、`low_speed_delay_time` | 图像-执行链路延迟补偿 |
| 相机 | `camera_name`、`exposure_ms`、`gain`、`vid_pid` | 工业相机参数 |
| 标定 | `camera_matrix`、`distort_coeffs` | 相机内参与畸变 |
| 标定 | `R_camera2gimbal`、`t_camera2gimbal` | 手眼外参 |
| 通信 | `com_port` | 串口设备（如 `/dev/gimbal`） |
| 规划 | `max_yaw_acc`、`max_pitch_acc` | 云台可行加速度（能力上界） |
| 规划 | `Q_yaw`、`R_yaw`、`Q_pitch`、`R_pitch` | MPC 权重 |
| 规划 | `fire_thresh` | 开火判定的轨迹误差阈值 |
| 打符 | `model`、`fire_gap_time`、`predict_time` | 打符模型与时序参数 |

调参建议：先确认标定精度（重投影误差 < 0.5 px），再调 `yaw_offset` / `pitch_offset`；`max_*_acc` 应按实车辨识结果填写，过大等于放弃约束，过小会让轨迹跟不上目标。

---

## 5 标定与部署

### 5.1 标定流程

```bash
# 1) 采集标定板图像与对应四元数
./build/capture configs/calibration.yaml

# 2) 相机内参
./build/calibrate_camera configs/calibration.yaml

# 3) 手眼标定（相机 → 云台）
./build/calibrate_handeye configs/calibration.yaml

```

标定结果回填到对应 `configs/*.yaml` 的 `camera_matrix`、`distort_coeffs`、`R_camera2gimbal`、`t_camera2gimbal`。`capture` 需要连接下位机以同步四元数。

### 5.2 串口与 udev
1. 授予权限,获取端口 ID（serial, idVendor, idProduct）
   ```bash
   sudo usermod -a -G dialout $USER
   udevadm info -a -n /dev/ttyACM0 | grep -E '({serial}|{idVendor}|{idProduct})'
   ```
   将 /dev/ttyACM0 替换为实际设备名。
2. 创建 udev 规则文件
   ```
   sudo touch /etc/udev/rules.d/99-usb-serial.rules
   ```
   然后在文件中写入如下内容（用真实 ID 替换示例，SYMLINK 是规则应用后固定的串口名）：
   ```
   SUBSYSTEM=="tty", ATTRS{idVendor}=="0483", ATTRS{idProduct}=="5740", ATTRS{serial}=="3879354E3034", SYMLINK+="gimbal"
   ```
3. 重新加载 udev 规则
   ```
   sudo udevadm control --reload-rules
   sudo udevadm trigger
   ```
1. 检查结果
   ```
   ls -l /dev/gimbal
   # Expected output (example):
   # lrwxrwxrwx 1 root root 7 Jul 21 10:00 /dev/gimbal -> ttyACM0
   ```

### 5.3 注册自启

   1. 确保已安装 `screen` :
      ```
      sudo apt install screen
      ```
   2. 创建 `.desktop` 文件:
      ```
      mkdir ~/.config/autostart/
      touch ~/.config/autostart/sp_vision.desktop
      ```
   3. 在该文件中写入:
      ```
      [Desktop Entry]
      Type=Application
      Exec=/home/rm/Desktop/sp_vision_25/autostart.sh
      Name=sp_vision
      ```
      注: [Exec](https://specifications.freedesktop.org/desktop-entry-spec/desktop-entry-spec-latest.html)必须为当前项目目录下autostart.sh的绝对路径.
   4. 确保 `autostart.sh` 有可执行权限:
      ```
      chmod +x autostart.sh
      ```

---

## 6 测试程序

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

## 7 目录结构

```text
tcr_vision_infantry
├── assets/                 # 模型权重、demo 素材、README 配图
├── calibration/            # 标定与素材处理
│   ├── capture.cpp             # 标定数据采集（图像 + 四元数）
│   ├── calibrate_camera.cpp    # 相机内参标定
│   ├── calibrate_handeye.cpp   # 手眼标定
│   └── split_video.cpp         # 录制视频切分
├── configs/                # 各场景的 YAML
├── io/                     # 硬件抽象层
│   ├── camera.*                # 相机工厂
│   ├── gimbal/                 # 云台串口 + SP 协议 + 四元数队列
│   ├── hikrobot/               # 海康 SDK 头文件与预编译库
│   ├── serial/                 # 跨平台串口库
│   └── command.hpp             # 跨层指令结构
├── src/                    # 应用层
│   ├── standard_mpc.cpp        # 步兵主程序
│   ├── auto_aim_debug_mpc.cpp  # 自瞄调试
│   └── auto_buff_debug_mpc.cpp # 打符调试
├── tasks/                  # 功能层
│   ├── auto_aim/               # 检测 / 解算 / 估计 / 规划
│   │   └── planner/tinympc/    # 内置 TinyMPC 求解器
│   └── auto_buff/              # 打符检测 / 解算 / 预测 / 瞄准
├── tests/                  # 各模块独立测试程序
├── tools/                  # 工具层（YAML、日志、绘图、录制、EKF…）
├── CMakeLists.txt
├── LICENSE
└── autostart.sh
```

---

## 8 自瞄轨迹理论

传统决策器按「平移 / 低速小陀螺 / 高速小陀螺」分段实现，参数多、维护成本高。本框架换一个视角：**把自瞄看成「让云台轨迹与射击轨迹重合」的轨迹规划问题**。

### 8.1 基本概念

- **目标轨迹** `yaw_target(t)`：已知目标运动状态，任意时刻各装甲板位置中距云台最近者的方位角。
- **射击轨迹** `yaw_shoot(t) = yaw_target(t + t_fly)`：子弹飞行 `t_fly` 后的落点所对应的角度。
- **云台轨迹** `yaw_gimbal(t)`：云台实际（或规划）转过的角度。

二者重合时，任意时刻发射的子弹都能命中——「子弹发射如水流」。

### 8.2 评价指标

击杀时间由 DPS 决定：

```math
T_{kill} = \frac{HP}{DPS}, \qquad DPS = \eta \cdot f \cdot d
```

其中 `η` 为单位时间内射击窗口占比，`f` 为射频，`d` 为单发伤害。射击窗口占比越高，击杀时间越短。命中率的上界同样由轨迹重合度决定：

```math
Hit \le \frac{L_{overlap}}{L_{overlap} + L_{dev}}
```

`L_overlap` 为云台轨迹与射击轨迹重合的累计时长，`L_dev` 为偏离时长——这也是「偏离时应停止开火」的依据。

云台能产生的最大加速度决定跟随能力，而加速度上限由电机扭矩与云台惯量决定——这就是规划器里 `max_yaw_acc` / `max_pitch_acc` 的物理含义。

### 8.3 规划器的两个关键处理

1. **提前减速**：装甲板切换会让目标轨迹突变，直接跟踪必然超调。规划器以「加速度不超过云台能力」为约束，提前开始过渡，把跳变变成平滑段。
2. **提前开火判定**：从发指令到子弹出膛存在 `t_fire` 延迟，只比较当前误差并不严谨。规划器生成未来一段轨迹序列，查询 `t_fire` 时刻的偏差再决定是否开火。

### 8.4 预测时间偏移

射击轨迹需要提前于目标轨迹的时间，除子弹飞行时间外还包括：

- 图像传输延迟（时间戳取的是接收完成时刻）
- 图像处理延迟（推理耗时）
- 下位机通信延迟
- 下位机控制延迟

除可直接测量的图像处理耗时外，其余延迟合并为一个调试参数，通过慢动作视频校准（参考量级 15–30 ms），对应 YAML 中的 `high_speed_delay_time` / `low_speed_delay_time`。

---

## 9 主要变更

本版本相对上游的主要调整（均为结构层面）：

- **聚焦步兵与打符**：移除哨兵 / 无人机 / 全向感知 / ROS2 / 多线程旧入口，代码量与依赖显著收敛。
- **主程序统一为双线程 MPC 方案**：`standard_mpc` 采用「视觉主循环 + 10 ms 规划线程」，队列容量为 1。
- **通信统一为串口 SP 协议**：定长结构体 + CRC16，控制帧携带速度与加速度前馈；移除 CAN 与 USB 相机分支。
- **识别与打符模型精简**：检测统一为 YOLOv5 风格 OpenVINO 模型，打符使用 YOLO11 INT8。
- **配置与资产清理**：YAML 精简为当前实际使用的字段；清理未使用的模型与代码。

---

## 10 致谢

本项目的架构、轨迹规划思路与大量工程实现来自同济大学 SuperPower 战队开源的步兵自瞄项目 [sp_vision_25](https://github.com/TongjiSuperPower/sp_vision_25)，其上游承接了 [sp_vision_23](https://github.com/TongjiSuperPower/sp_vision_23)、[sp_vision_24](https://github.com/TongjiSuperPower/sp_vision_24) 的积累；轨迹规划参考了 TinyMPC 与相关公开资料。机器人视觉识别模型使用了深圳大学机器人俱乐部的开源模型[RobotDetectionMode_0526](https://github.com/broalantaps/RobotDetectionModel)。感谢原作者与所有贡献者的开源分享。

