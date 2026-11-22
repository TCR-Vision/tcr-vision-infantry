# tcr-vision-infantry 精简版架构与文件说明

更新日期：2026-11-22。本文说明工作区中的 `tcr-vision-infantry简化/`，下文代码路径均相对该目录；本说明文件仍保留在原位置。

精简版保留步兵装甲板自瞄、大小能量机关、海康工业相机、串口云台通信及 MPC 相关接口。以下内容依据当前源码和 CMake 整理，仅列出当前构建和使用所需的模块，不代表已经通过实车验证。同名 `.hpp` / `.cpp` 分别负责接口声明和实现。

## 1. 工程结构

```text
tcr-vision-infantry简化/
├── src/                    三个 MPC 应用入口
├── tasks/
│   ├── auto_aim/           装甲板检测、解算、跟踪和 MPC 规划
│   │   ├── yolos/          YOLOv5、YOLOv8、YOLO11
│   │   └── planner/       Planner 与 TinyMPC
│   └── auto_buff/          大小符检测、解算、预测和瞄准
├── io/                     相机、云台和串口库
├── tools/                  EKF、弹道、数学、日志和调试工具
├── configs/                运行、回放及标定参数
├── assets/                 模型、图片和回放数据
├── calibration/            图像采集与标定程序
├── tests/                  独立调试和验证程序
└── CMakeLists.txt          依赖、模块和可执行目标
```

工程分为四层：`src/` 组织运行流程，`tasks/` 实现业务算法，`io/` 访问硬件，`tools/` 提供公共能力。每个应用入口对应一个独立程序，运行时选择其中一个。

```mermaid
flowchart TD
    CAM[海康相机] --> FRAME[图像与采集时间]
    GIM[Gimbal 串口云台] --> POSE[按采集时间对齐的姿态]
    FRAME --> DET[装甲板检测]
    DET --> TRACK[Tracker 关联与状态机]
    POSE --> SOLVER[Solver 位姿与坐标变换]
    TRACK <--> SOLVER
    TRACK --> TARGET[Target 整车 EKF]
    TARGET --> PLAN[Planner / TinyMPC]
    PLAN --> GIM
    FRAME --> BUFF[打符检测与解算]
    POSE --> BUFF
    BUFF --> BT[SmallTarget / BigTarget]
    BT --> BA[打符 Aimer]
    BA --> GIM
```

## 2. src：三个应用入口

| 文件 | 职责 |
|---|---|
| `src/auto_aim_debug_mpc.cpp` | 装甲板自瞄调试。主线程完成视觉跟踪，独立线程运行 Planner 并下发指令，显示重投影和发送调试曲线 |
| `src/standard_mpc.cpp` | 综合步兵入口。根据电控反馈模式切换装甲板自瞄、小符和大符，并录制图像与姿态 |
| `src/auto_buff_debug_mpc.cpp` | 独立打符调试。当前使用 `SmallTarget`，`BigTarget` 的实例化被注释；不会根据模式自动切换大小符 |

`standard_mpc` 的串口模式为：`0` 空闲、`1` 装甲板自瞄、`2` 小符、`3` 大符。`auto_aim_debug_mpc` 没有该模式分流。

### 2.1 装甲板自瞄的数据流

以 `auto_aim_debug_mpc.cpp` 为例，默认读取 `configs/standard3.yaml`。

```text
主线程：
Camera::read(img, t)              读取图像和采集时间
Gimbal::q(t)                     获取对应时刻姿态
Solver::set_R_gimbal2world(q)     更新坐标变换
YOLO::detect(img)                检测装甲板
Tracker::track(armors, t)        位姿解算、匹配、状态机和 EKF 更新
target_queue.push(...)          发布最新目标副本或 nullopt
重投影与 imshow                 显示调试画面

规划线程：
target_queue.front()            读取最新目标，不弹出
Gimbal::state()                 获取弹速和云台状态
Planner::plan(...)              预测、弹道补偿和 MPC 规划
Gimbal::send(...)               发送控制、开火、两轴角度/速度/加速度
Plotter::plot(...)              发送调试数据
sleep_for(10ms)                 等待下个周期
```

目标缓存容量为 1，满时覆盖旧目标，初始化为 `nullopt`。目标以副本跨线程传递，Planner 的预测不会直接推进 Tracker 内部状态。休眠时间加上计算耗时构成周期，不保证严格 100Hz。

Tracker 内部调用 Solver，所以主线程没有单独调用 `solver.solve()` 仍然会执行位姿解算。相机采集和串口接收另有后台线程；图像必须与对应时间的姿态配对。

绿色重投影框来自当前估计的装甲板；红色框来自 `planner.debug_xyza`，不能直接当作最终输出时刻的瞄准点。该调试变量由规划线程写入、主线程读取，当前没有同步保护。

### 2.2 打符的数据流

```text
图像与对应时刻姿态
    → Buff_Detector::detect
    → buff Solver::solve
    → SmallTarget / BigTarget::get_target
    → 复制目标
    → buff Aimer::mpc_aim
    → Gimbal::send
```

装甲板自瞄的 `Planner` 使用 TinyMPC；打符的 `mpc_aim()` 生成兼容的 Plan 输出，两者不是同一个求解流程。

## 3. tasks/auto_aim：装甲板自瞄

| 文件（相对 `tasks/auto_aim/`） | 职责 |
|---|---|
| `armor.hpp` / `armor.cpp` | 颜色、编号、大小、优先级、灯条和装甲板类型，保存像素角点及解算结果 |
| `yolo.hpp` / `yolo.cpp` | 根据 `yolo_name` 创建后端，提供统一检测和后处理接口 |
| `yolos/yolov5.hpp` / `yolos/yolov5.cpp` | YOLOv5 的 OpenVINO 推理、解码和筛选；当前 standard3 配置使用该后端 |
| `yolos/yolov8.hpp` / `yolos/yolov8.cpp` | YOLOv8 检测实现，包含图案分类调用 |
| `yolos/yolo11.hpp` / `yolos/yolo11.cpp` | YOLO11 装甲板检测实现 |
| `detector.hpp` / `detector.cpp` | 传统灯条检测、配对、图案截取和角点修正 |
| `classifier.hpp` / `classifier.cpp` | 图案编号分类，加载 `tiny_resnet.onnx` |
| `solver.hpp` / `solver.cpp` | 内参与畸变、PnP、相机/云台/世界坐标变换、yaw 优化和重投影 |
| `tracker.hpp` / `tracker.cpp` | 目标筛选、初始化、关联及跟踪状态机，组织 Solver 和 Target 的调用 |
| `target.hpp` / `target.cpp` | 整车几何模型、EKF 预测更新、装甲板切换、收敛和发散判断，保留前哨站相关处理 |
| `CMakeLists.txt` | 创建 `auto_aim` OBJECT 库，编入三个检测后端和 Planner |

Tracker 管理“跟踪谁、是否继续跟踪”；Target 估计目标运动；Solver 将图像观测转成三维量。

Target 的 11 维状态为：

```text
[x, vx, y, vy, z, vz, a, w, r, l, h]
x/y/z：旋转中心位置       vx/vy/vz：中心速度
a：目标 yaw              w：自转角速度
r：一组装甲板半径         l：两组半径差 r2-r1
h：两组装甲板高度差 z2-z1
```

当前三个 YOLO 后端都参与编译。YOLOv5 构造时建立 Detector，Detector 又建立 Classifier，因此 `tiny_resnet.onnx` 仍是当前默认路线的初始化依赖，不能仅凭 `use_traditional` 开关判断是否需要该模型。

### 3.1 planner：MPC 规划

| 文件（相对 `tasks/auto_aim/planner/`） | 职责 |
|---|---|
| `planner.hpp` / `planner.cpp` | Plan 类型、延迟和飞行时间补偿、参考轨迹采样、yaw/pitch MPC 及开火判断 |
| `tinympc/tiny_api.hpp` / `tinympc/tiny_api.cpp` | 求解器建立、初值、约束和参数设置 |
| `tinympc/admm.hpp` / `tinympc/admm.cpp` | ADMM 迭代、约束投影、残差和求解过程 |
| `tinympc/types.hpp` | 矩阵、求解器、工作区、缓存、设置和解的结构 |
| `tinympc/tiny_api_constants.hpp` | 默认设置与常量 |
| `tinympc/rho_benchmark.hpp` / `tinympc/rho_benchmark.cpp` | rho 相关残差、矩阵更新和评估；属于当前求解器构建 |
| `tinympc/CMakeLists.txt` | 构建 `tinympcstatic` 静态库 |

轨迹采样间隔 `DT=0.01s`，共 100 个采样点，窗口中点索引为 50。输出包括角度、角速度和角加速度，电控协议需与这些字段匹配。

Planner 的开火判断比较规划轨迹与理想参考轨迹误差，`plan()` 输入不含云台实际角度，因此该判断本身不等于实际云台已经对准。

## 4. tasks/auto_buff：大小能量机关

| 文件（相对 `tasks/auto_buff/`） | 职责 |
|---|---|
| `buff_type.hpp` / `buff_type.cpp` | FanBlade、PowerRune 等数据类型及几何辅助逻辑 |
| `yolo11_buff.hpp` / `yolo11_buff.cpp` | 打符专用 OpenVINO CPU 推理；当前为六关键点输出解析 |
| `buff_detector.hpp` / `buff_detector.cpp` | 组织检测结果、估计 R 标中心、处理扇叶和丢失状态，输出可选 PowerRune |
| `buff_solver.hpp` / `buff_solver.cpp` | 位姿解算、坐标变换和重投影 |
| `buff_target.hpp` / `buff_target.cpp` | Target 基类、SmallTarget 和 BigTarget，包含转向投票、EKF、正弦转速拟合和预测 |
| `buff_aimer.hpp` / `buff_aimer.cpp` | 提前量、弹道和开火逻辑，提供 Command 和 Plan 输出 |
| `CMakeLists.txt` | 创建 `auto_buff` OBJECT 库，链接 auto_aim、tools 和 OpenVINO |

当前主路径 `detect()` 取最高置信度的单个候选，R 标中心通过几何外推与轮廓搜索确定。它尚未采用九关键点模型或五槽位选板。当前入口使用 `buff_target` 实现大小符运动估计，未使用的旧预测器已删除。

## 5. io：海康相机与串口云台

| 文件 | 职责 |
|---|---|
| `io/camera.hpp` / `io/camera.cpp` | CameraBase 与 Camera 包装器；当前工厂仅支持 `camera_name: hikrobot` |
| `io/hikrobot/hikrobot.hpp` / `io/hikrobot/hikrobot.cpp` | 海康设备打开、参数设置、后台采集、图像/时间戳队列及异常恢复 |
| `io/gimbal/gimbal.hpp` / `io/gimbal/gimbal.cpp` | 串口协议、CRC、后台接收、模式、弹速、姿态时间对齐、重连与控制发送 |
| `io/command.hpp` | control、shoot、yaw、pitch 等共享数据结构，仍被打符接口使用 |
| `io/CMakeLists.txt` | 构建 io STATIC 库，链接海康 SDK、libusb、yaml-cpp 和 serial |

Gimbal 从 `com_port` 读取串口路径；可用 `serial_baudrate` 指定波特率，缺省沿用串口库默认值。启动时会等待有效姿态，图像循环通过 `q(t)` 获取时间对齐的四元数。

### 5.1 海康 SDK

`io/hikrobot/include/` 保存 `MvCameraControl.h`、`CameraParams.h`、像素格式、错误码和兼容接口头文件。SDK 动态库按平台选择：

| 架构 | 文件 |
|---|---|
| x86_64 | `io/hikrobot/lib/amd64/libMvCameraControl.so` |
| aarch64 | `io/hikrobot/lib/arm64/libMvCameraControl.so` |

### 5.2 serial 串口库

| 文件（相对 `io/serial/`） | 职责 |
|---|---|
| `include/serial/serial.h` | 对外串口 API |
| `include/serial/v8stdint.h` | 整数类型兼容定义 |
| `include/serial/impl/unix.h` | Unix 后端声明 |
| `src/serial.cc` | 通用串口接口实现 |
| `src/impl/unix.cc` | Linux 串口读写后端 |
| `CMakeLists.txt` | 仅构建 Linux 后端，链接 rt 和 pthread |

## 6. tools：公共工具

| 文件（相对 `tools/`） | 职责 |
|---|---|
| `extended_kalman_filter.hpp` / `extended_kalman_filter.cpp` | 通用 EKF 预测、更新及一致性数据 |
| `math_tools.hpp` / `math_tools.cpp` | 角度、旋转、四元数、坐标转换和时间差 |
| `trajectory.hpp` / `trajectory.cpp` | 不考虑空气阻力的弹道解算，计算俯仰角和飞行时间 |
| `ransac_sine_fitter.hpp` / `ransac_sine_fitter.cpp` | 正弦转速模型的鲁棒拟合，用于大符 |
| `img_tools.hpp` / `img_tools.cpp` | 图像处理、标注和重投影绘制辅助 |
| `thread_safe_queue.hpp` | 带锁、条件变量及容量策略的队列 |
| `yaml.hpp` | 配置加载和字段读取 |
| `logger.hpp` / `logger.cpp` | spdlog 日志封装 |
| `exiter.hpp` / `exiter.cpp` | 退出信号检测 |
| `crc.hpp` / `crc.cpp` | 串口协议 CRC 计算与验证 |
| `plotter.hpp` / `plotter.cpp` | 通过 UDP 发送 JSON 调试数据，供 PlotJuggler 等显示 |
| `recorder.hpp` / `recorder.cpp` | 后台保存视频及配套时间戳、姿态，供离线复现 |
| `CMakeLists.txt` | 创建 tools OBJECT 库并声明公共依赖 |

## 7. 配置和模型

当前主要使用以下配置：

| 文件 | 用途 |
|---|---|
| `configs/standard3.yaml` | 三个 MPC 入口的主要运行配置，含 YOLOv5、CPU、海康、串口、标定、MPC 和打符参数 |
| `configs/demo.yaml` | 自瞄和大符离线回放共用；`auto_aim` / `auto_buff` 分组保存各自参数和标定 |
| `configs/camera.yaml` | 海康基础取图参数 |
| `configs/calibration.yaml` | 标定板、图像采集和相机参数 |

两个回放测试默认读取 `configs/demo.yaml`：自瞄模块选择 `auto_aim` 分组，打符模块选择 `auto_buff` 分组。运行配置 `standard3.yaml` 仍使用平铺字段，加载器保持兼容。回放的两套内外参分别保留原标定；大符原配置缺少的模型、发射间隔和预测时间从 standard3 补齐，需要按实际素材核对。回放配置已移除相机取图、串口、CAN 和旧检测器等不用的字段。

| 模型或数据 | 用途 |
|---|---|
| `assets/yolov5.xml` + `assets/yolov5.bin` | 默认装甲板检测模型 |
| `assets/yolov8.xml` + `assets/yolov8.bin` | YOLOv8 装甲板检测模型 |
| `assets/yolo11.xml` + `assets/yolo11.bin` | YOLO11 装甲板检测模型 |
| `assets/tiny_resnet.onnx` | 图案编号分类器 |
| `assets/yolo11_buff_int8.xml` + `assets/yolo11_buff_int8.bin` | 当前六关键点打符模型 |
| `assets/demo/demo.avi` + `assets/demo/demo.txt` | 回放视频及逐帧时间、四元数 |
| `assets/img1/` | 图片与标签素材 |

OpenVINO 的 `.xml` 结构文件与对应 `.bin` 权重需配套。模型输出布局必须与对应后处理实现一致。

## 8. 标定与验证程序

### 8.1 calibration

| 文件 | 职责 |
|---|---|
| `calibration/capture.cpp` | 采集标定图像及对应姿态 |
| `calibration/calibrate_camera.cpp` | 相机内参与畸变标定 |
| `calibration/calibrate_handeye.cpp` | 相机与云台手眼关系标定 |
| `calibration/split_video.cpp` | 从视频提取图像 |

### 8.2 当前 CMake 构建的 tests

这些大多是人工调试或硬件集成程序，不是自动断言型单元测试。

| 文件 | 验证内容 |
|---|---|
| `tests/auto_aim_test.cpp` | 视频和姿态回放，串联检测、解算、跟踪与 Planner；按录制时间及配置延迟预测 |
| `tests/auto_buff_test.cpp` | 打符视频和姿态回放，当前使用 BigTarget |
| `tests/camera_test.cpp` | 海康基本取图 |
| `tests/camera_detect_test.cpp` | 相机实时检测 |
| `tests/gimbal_test.cpp` | 串口云台状态与协议收发 |
| `tests/fire_test.cpp` | 开火指令验证 |

## 9. 构建与运行

当前构建使用 C++17，默认 Release。依赖包括 OpenCV、Eigen3、fmt、spdlog、yaml-cpp、nlohmann_json、OpenVINO Runtime、libusb、pthread 和海康 SDK。

OpenVINO 默认配置路径为 `/opt/intel/openvino_2024.6.0/runtime/cmake`，可以通过 `-DOpenVINO_DIR=实际路径` 覆盖。SDK 应与系统 OpenCV、yaml-cpp、fmt 等库的 C++ ABI 兼容。

从精简版根目录执行：

```bash
cd "/home/cyz/vs code/tcr-vision-infantry简化"
cmake -S . -B build
cmake --build build -j2

# 按用途选择一个入口运行：
./build/auto_aim_debug_mpc configs/standard3.yaml
./build/standard_mpc configs/standard3.yaml
./build/auto_buff_debug_mpc configs/standard3.yaml
```

三个应用都链接 auto_buff，所以即使选择装甲板调试入口，当前构建仍包含打符模块。根 CMake 同时加入上述标定和验证目标，尚未通过选项分组。

运行前需要确认模型路径、海康 SDK 动态库、相机内外参、`/dev/gimbal` 映射、串口权限及电控持续发送的有效姿态。三个入口应分别运行，避免争用同一相机和串口。

## 10. 根目录辅助文件

| 文件 | 用途 |
|---|---|
| `CMakeLists.txt` | 全局依赖、模块及当前可执行目标 |
| `readme.md` | 项目背景和使用资料；运行行为以当前源码为准 |
| `mpc_layout.xml` | PlotJuggler 自瞄 MPC 曲线布局 |
| `buff_layout.xml` | PlotJuggler 打符曲线布局 |
| `.clang-format` | C++ 格式规则 |
| `.gitignore` | 构建、日志和录制等忽略规则 |
| `LICENSE` | 许可证 |

2026-11-22 清理：删除无调用的旧打符预测器、异步检测器和装甲板计票器，以及非空目录中的 `.gitkeep`；清理对应构建项、include、friend 声明和未使用的 ROS 包探测。后续删除相机并行检测实验及其独占配置 `configs/ascento.yaml`、工具 `tools/thread_pool.hpp`，同步移除构建项和文件清单。

未引用的示例配置、另一套设备配置、备用 ONNX 模型、历史检查文档和旧自启动脚本已删除，异步检测器留下的空目录也已移除。YOLOv5/v8/11 模型、海康两种架构 SDK、回放素材及 PlotJuggler 布局仍保留，用于现有可选功能和调试。

当前仓库不提供开机自启动脚本，部署时需按实际目录和入口另行配置。2026-11-22 尝试 CMake 配置时停在缺少 nlohmann_json 开发包，未完成全量编译、链接或硬件验证。
