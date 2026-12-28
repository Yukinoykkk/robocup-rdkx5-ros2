# RoboCup 1:12 智能车 · RDK X5 / ROS 2

**2026 RoboCup 智能车挑战赛 1:12 车型组　全国三等奖**

以一次右转为例。车道节点从相机画面中计算车辆相对车道中心的偏差，控制器据此修正转向。YOLO 节点独立识别路标。控制器在指定画面区域连续确认右转标志后，把 `right` 动作加入队列。路径节点按时间回放事先录制的车速和舵机指令，结束后交还巡线控制权。车型、赛道或相机安装位置改变时，需要重新标定参数和动作。

### 数据流

```mermaid
flowchart LR
    cam["相机 /image"] --> lane["OpenCV 透视变换<br/>C++ 扫线、NumPy 拟合"]
    cam --> signs["YOLO11 / ONNX Runtime<br/>绿灯与交通标志"]
    lane -->|带时间戳的转向误差| ctrl["C++ 控制器<br/>PD 转向、弯道降速、动作队列"]
    signs -->|检测框与类别| ctrl
    ctrl -->|选择动作| replay["路径记录与回放"]
    replay -->|回放指令| ctrl
    ctrl -->|串口| board["STM32 底盘"]
    board -->|轮速反馈| ctrl
    ctrl -->|实测速度| odo["轮速里程计"]
```

### 从代码看三个问题

**车道边线断开时，如何继续估计车道中心？**

[视觉处理](src/carbot_vision/carbot_vision/vision_utils.py)将梯形道路区域映射为俯视图，以 HSV 和 Lab 颜色阈值分割白线。[C++ 扫线扩展](src/carbot_vision/carbot_vision/lane_scan_core.cpp)逐行提取边界，Python 用二次多项式拟合左右车道线。单边缺失时根据历史车道宽度估计另一侧，双边短暂丢失时有限帧保留历史结果。控制器使用多行加权中心偏差。

**如何让每个标志只触发预期动作？**

[检测节点](src/carbot_vision/carbot_vision/yolo_node.py)发布类别、位置和面积。[控制节点](src/carbot_control_cpp/src/carbot_control_node.cpp)的 `OnYoloDetections` 先筛选目标区域，再按类别连续计数。随附[参数](src/carbot_launch/config/visual_steering.yaml)中交通标志默认需要连续 3 帧。可设置等标志消失后再执行。巡线期间，`DynamicVisionSpeedLocked` 按横向偏差大小在目标车速和最低车速之间调节。

**怎样衔接巡线、转向、绕障和泊车？**

[动作回放](src/carbot_control_cpp/src/inertial_path_node.cpp)提供直行、左转、右转、掉头、泊车、绕障六种定时动作。每段保存车速、舵机指令和持续时间。节点也包含基于航向与轮速的路径逻辑，六项比赛动作采用定时回放。切换控制权时，[视觉延时状态机](src/carbot_control_cpp/src/vision_delay.hpp)按会话编号区分新旧样本，避免把上一段残留的视觉指令用在下一段。

### 车道扫描在 RDK X5 上耗时多少？

车道边界的逐行搜索是这次优化的重点。Python 负责图像处理、曲线拟合和状态管理，C++ 扩展每帧接收一次掩膜和历史边界，返回左右采样点。用[同一组输入对照两种实现](src/carbot_vision/test/test_lane_native.py)，再用[合成掩膜基准脚本](tools/benchmark_lane_scan.py)测量扫描开销。

| RDK X5 板端记录 | 单次扫描中位耗时 | 第 95 百分位耗时 |
| --- | ---: | ---: |
| Python | 65.928 ms | 67.078 ms |
| C++ / pybind11 | 1.573 ms | 1.649 ms |

数据来自比赛期间的板端测试。合成掩膜宽 640 像素，逐帧扫描 130 行，计时包含跨语言调用和结果转换。相机采集、透视变换、曲线拟合与目标检测均在计时范围之外。完成下方离线构建后，可在仓库根目录运行同一脚本。不同硬件的绝对耗时会有差异。

```bash
PYTHONPATH=src/carbot_vision python tools/benchmark_lane_scan.py --frames 200
```

### 运行条件

| 组件 | 代码与约定 |
| --- | --- |
| 视觉与控制 | RDK X5，Linux，ROS 2 / TROS Humble，Python 3，C++17。[启动入口](src/carbot_launch/launch/total_car.launch.py)使用 C++ 车控节点，Python 转向实现用于单独调试。 |
| 相机 | [车道参数](src/carbot_launch/config/road_vision.yaml)默认订阅 `/image` 压缩图像。相机和 YOLO 在启动文件中默认关闭。 |
| 检测 | 使用 ONNX Runtime CPU 推理。需自备带 `task=detect` 和连续类别编号 `names` 的 ONNX 模型，输入为固定尺寸 float32 NCHW，输出为 `[1, 4 + 类别数, N]`。[类别与阈值](src/carbot_launch/config/yolo.yaml) |
| 底盘 | 默认串口 `/dev/ttyACM0`，115200 波特。[控制与串口](src/carbot_control_cpp/src/carbot_control_node.cpp)和[协议工具](src/carbot_vision/carbot_vision/stm32_protocol.py)可用于核对板端接口。 |
| 惯导 | [姿态节点](src/carbot_control_cpp/src/imu_attitude_node.cpp)和[轮速里程计](src/carbot_control_cpp/src/wheel_odometry_node.cpp)。构建 C++ 包前需提供板端 IMU 库，`RDK_IMU_ROOT` 下应有 `include/rdk_imu_module.h` 和 `lib/librdk_imu_module_data.a`。 |

### 离线验证

在仓库根目录运行。需要 Python 开发头文件与 C++17 编译器。以下测试使用合成图像、构造的消息或本地适配器，无需连接车辆。

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install setuptools pybind11 numpy opencv-python-headless pyyaml
(
  cd src/carbot_vision
  python setup.py build_ext --inplace
  python -m unittest discover -s test -v
)
c++ -std=c++17 src/carbot_control_cpp/test/test_vision_delay.cpp -o /tmp/test_vision_delay
/tmp/test_vision_delay
python tools/test_control_delay_integration.py
```

本次发布前在 Windows 上使用 Python 3.13、MSVC 2022 与重新构建的 pybind11 扩展完成以下验证。上面的命令以 Linux 为例。

| 验证项目 | 本次结果 |
| --- | --- |
| [Python 单元测试](src/carbot_vision/test) | 35 项通过，覆盖扫描实现对照、短时丢线、转向与串口协议等。 |
| [视觉延时状态机](src/carbot_control_cpp/test/test_vision_delay.cpp) | 通过时序、故障和限频检查。 |
| [车控回调离线测试](tools/test_control_delay_integration.py) | 提取实际 C++ 回调，替换硬件及 ROS 接口，验证起停、手动切换与弯道降速。新增右转用例验证漏检打断计数、连续三帧触发和动作去重。 |

### 板端部署前

在已配置 ROS 2 的工作区中，安装对应版本的 OpenCV、NumPy、pybind11、ONNX Runtime 和 ROS 依赖，参考[构建文件](src/carbot_control_cpp/CMakeLists.txt)指定 IMU 库目录。可用 `colcon build --packages-up-to carbot_launch --cmake-args -DRDK_IMU_ROOT=/path/to/rdk_imu_library` 构建，随后加载 `install/setup.bash`。

> **调试提醒**　默认启动配置会尝试打开底盘串口，并在所有网络接口上提供 8081 调参页面。页面可以发送控制指令，仅限隔离的调试网络。先断开驱动力并确认独立急停可用。视觉输入中断时控制器可能保持上一条目标，不能依赖画面断流自动停车。

本仓库提供上位机源码、配置与离线测试。未提供检测权重、底盘厂商固件、IMU 二进制库、实车录制路径或相机素材。离线测试不覆盖板端 ROS 2 编译、检测模型精度或实车比赛成绩。

### 来源与许可

本项目基于 [WSJ261126/RDK-X5-YOLO-Robot](https://github.com/WSJ261126/RDK-X5-YOLO-Robot) 的工作区开展二次开发。保留上游 [MIT 许可和原作者署名](LICENSE)。原工程三个包的 `package.xml` 均声明 MIT，`carbot_launch/setup.py` 则标注 Apache License 2.0。发布时保留这些声明。本版本的车道处理、标志判定、控制与动作回放以仓库源码为准。上游演示中的机械臂和 BPU 推理不属于本仓库的运行流程。
