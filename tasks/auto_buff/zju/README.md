# 浙大打符算法适配

原始来源：<https://github.com/IC-Alan/HWauto_buff2026>，本机“浙大”源码版本为
`b499247e8dea4d10baee6825518287430d6e8f96`，MIT 许可证见 `LICENSE`。

本目录复用此前 `tcr-vision-infantry简化` 的融合版本，保留原检测解码、目标筛选、
IPPE 双解选择、大小符跟踪和正弦积分预测。检测后端已由 TensorRT 改为 OpenVINO CPU，
输入为 float32 `[1,3,384,640]`，输出为 float32 `[1,5040,26]`。
模型是工程内的 `assets/zju_buff.onnx`，与旧 YOLO11 模型的输出协议不同。

外层 `../zju_system.cpp` 对接本机相机内外参、云台四元数和 SP 串口角度约定，
将观测转换到固定符平面后跟踪，并补偿感知延迟、发弹延迟和弹丸飞行时间。
位置、速度、加速度通过 `auto_aim::Plan` 返回；此适配层没有调用 TinyMPC。

跟踪配置使用 OpenCV FileStorage 格式，见 `configs/zju_buff/tracker/tracker.yaml`。
算法 target 内部使用 C++20，接口调用端继续使用 C++17。

第三方 termcolor 的 BSD 3-Clause 许可见 `THIRD_PARTY_NOTICES.md`。
