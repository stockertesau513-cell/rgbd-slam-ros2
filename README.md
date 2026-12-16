# 基于 ROS 2 的 RGB-D 视觉 SLAM 与三维建图系统

RGB-D Visual SLAM and 3D Mapping Based on ROS 2

## 1. 项目简介

基于 C++17、OpenCV、ROS 2 Jazzy 和 RTAB-Map，
实现从 RGB-D 数据集解析、时间戳关联、三维点云生成、
传感器消息发布到视觉里程计、SLAM 建图和轨迹精度评价的完整流程。

使用 TUM RGB-D freiburg1_xyz 数据集开展实验，
通过 DDS QoS 对照实验及位姿图优化前后对照实验，
评价系统通信性能与轨迹估计精度。

## 2. 技术栈

- C++17 / Python
- Ubuntu 24.04 LTS
- ROS 2 Jazzy
- OpenCV
- CMake / colcon
- DDS / QoS
- TF2 / RViz2
- RTAB-Map
- evo
- Git / GitHub

具体环境版本见 results/environment.txt。

## 3. 系统架构

TUM RGB-D Dataset
→ Timestamp Association
→ RGB-D Image Processing
→ 3D Point Cloud Generation
→ ROS 2 RGB-D Replay
→ RGB-D Exact Synchronization
→ Visual Odometry
→ RTAB-Map SLAM
→ Pose Graph Optimization
→ 3D Mapping
→ ATE / RPE Evaluation

## 4. 核心功能

### 4.1 RGB-D 数据处理

- 实现 C++ 数据集时间戳解析。
- 使用全局贪心算法进行一对一图像关联。
- 设置最大时间关联阈值为20 ms。
- 读取16位深度图像并转换为米制深度。
- 基于针孔相机模型实现三维反投影。
- 生成 XYZRGB 彩色点云及 PLY 文件。

![RGB-D Processing](results/rgbd_comparison.jpg)

### 4.2 ROS 2 自定义数据回放

- 开发 C++ RGB-D 数据集回放节点。
- 使用 cv_bridge 实现 OpenCV 与 ROS 2 消息转换。
- 发布 RGB、Depth 和 CameraInfo 三类消息。
- 将原始深度数据转换为32FC1格式。
- 使用统一的配对时间戳实现精确同步。
- 以5 Hz频率进行离线数据回放。

### 4.3 DDS QoS 性能分析

开发 C++ 消息接收性能监测节点，
对比 Reliable 和 Best Effort QoS 下的图像接收性能。

| 测试方式 | RGB (Hz) | Depth (Hz) | CameraInfo (Hz) |
|---|---:|---:|---:|
| Python CLI | 约1.8 | 约2.1 | 5.0 |
| C++ Reliable | 5.000 | 5.000 | 5.000 |
| C++ Best Effort | 2.375 | 3.700 | 4.975 |

Reliable模式连续90秒统计接收1350条消息，
达到预期接收数量。

Best Effort结果取前四个完整的10秒统计窗口。

### 4.4 TF2 与 RViz2

建立以下坐标系关系：

map → odom → camera_link → camera_optical_frame

实现相机光学坐标系与机体坐标系的静态变换，
使用 RViz2 显示 RGB-D 彩色点云。

### 4.5 RTAB-Map SLAM

- 集成 RGB-D 精确同步节点。
- 集成视觉里程计与 SLAM 后端。
- 调整离线数据处理策略。
- 实现三维彩色点云地图构建。
- 保存 SLAM 数据库。
- 导出原始里程计轨迹与优化后相机轨迹。
- 导出全局 PLY 点云地图。

## 5. 实验结果

### 5.1 数据处理及 SLAM 运行结果

| 指标 | 实验结果 |
|---|---:|
| 原始RGB图像 | 798 |
| 原始Depth图像 | 798 |
| RGB-D有效配对 | 792 |
| 时间戳关联成功率 | 99.25% |
| 图像回放频率 | 5 Hz |
| 视觉里程计更新日志数 | 775 |
| 主动丢帧警告数 | 0 |
| 导出地图节点位姿 | 20 |
| 轨迹时间关联成功数 | 20/20 |
| 估计轨迹时长 | 23.504 s |
| 优化后轨迹长度 | 5.453 m |

### 5.2 位姿图优化对照实验

使用同一数据库中时间戳完全一致的20个地图节点位姿，
对比原始视觉里程计轨迹与优化后轨迹。

采用 evo 进行时间戳关联及 SE(3) 刚体对齐，
不进行尺度修正。

| 评价指标 | 优化前 | 优化后 | 降幅 |
|---|---:|---:|---:|
| ATE RMSE | 0.045056 m | 0.014245 m | 68.38% |
| RPE Translation RMSE | 0.020645 m | 0.019645 m | 4.84% |
| RPE Rotation RMSE | 1.058857 deg | 0.937908 deg | 11.42% |

### 5.3 优化前后轨迹对比

![Trajectory Comparison](results/evaluation/optimization_comparison_trajectories.png)

![XYZ Comparison](results/evaluation/optimization_comparison_xyz.png)

### 5.4 ATE 误差评价

![APE Distribution](results/evaluation/ape_raw.png)

![APE Map](results/evaluation/ape_map.png)

### 5.5 RPE 误差评价

![RPE Translation](results/evaluation/rpe_translation_raw.png)

![RPE Rotation](results/evaluation/rpe_rotation_raw.png)

## 6. 工程结构

```text
rgbd_slam/
├── associate.cpp
├── generate_pointcloud.cpp
├── CMakeLists.txt
├── ros2_ws/
│   └── src/
│       └── rgbd_replay/
│           ├── package.xml
│           ├── CMakeLists.txt
│           └── src/
│               ├── rgbd_replay_node.cpp
│               └── rgbd_monitor.cpp
└── results/
    ├── associations.txt
    ├── association_errors.csv
    ├── association_summary.txt
    ├── pointcloud_summary.txt
    ├── rgbd_comparison.jpg
    ├── environment.txt
    ├── slam/
    │   └── export/
    │       ├── fr1_xyz_camera_poses.txt
    │       ├── fr1_xyz_raw_camera_poses.txt
    │       └── fr1_xyz_cloud.ply
    └── evaluation/
        ├── optimization_summary.csv
        ├── ATE evaluation results
        ├── RPE evaluation results
        └── Trajectory comparison figures
```

## 7. 环境配置

使用 Ubuntu 24.04，并预先安装 ROS 2 Jazzy。

```bash
sudo apt update
sudo apt install build-essential cmake libopencv-dev \
    python3-venv python3-colcon-common-extensions \
    ros-jazzy-cv-bridge \
    ros-jazzy-tf2-ros \
    ros-jazzy-rviz2 \
    ros-jazzy-depth-image-proc \
    ros-jazzy-rtabmap-ros
```

## 8. 数据集准备

下载 TUM RGB-D freiburg1_xyz：

```bash
mkdir -p data results/slam
cd data

wget -c https://cvg.cit.tum.de/rgbd/dataset/freiburg1/rgbd_dataset_freiburg1_xyz.tgz

tar -xzf rgbd_dataset_freiburg1_xyz.tgz

cd ..
```

## 9. 编译与运行

### 9.1 RGB-D 数据处理

```bash
cmake -S . -B build-linux
cmake --build build-linux

./build-linux/associate
./build-linux/generate_pointcloud
```

### 9.2 编译 ROS 2 功能包

```bash
source /opt/ros/jazzy/setup.bash

cd ros2_ws
colcon build --packages-select rgbd_replay
source install/setup.bash
```

### 9.3 启动静态 TF

在独立终端运行：

```bash
source /opt/ros/jazzy/setup.bash

ros2 run tf2_ros static_transform_publisher \
    --x 0 --y 0 --z 0 \
    --roll -1.57079632679 \
    --pitch 0 \
    --yaw -1.57079632679 \
    --frame-id camera_link \
    --child-frame-id camera_optical_frame
```

### 9.4 启动 RTAB-Map

从项目根目录运行：

```bash
source /opt/ros/jazzy/setup.bash

ros2 launch rtabmap_launch rtabmap.launch.py \
    frame_id:=camera_link \
    rgb_topic:=/rgbd/rgb/image \
    depth_topic:=/rgbd/depth/image \
    camera_info_topic:=/rgbd/camera_info \
    rgbd_sync:=true \
    approx_rgbd_sync:=false \
    approx_sync:=false \
    qos:=1 \
    visual_odometry:=true \
    odom_always_process_most_recent_frame:=false \
    use_sim_time:=false \
    rtabmap_viz:=false \
    rviz:=false \
    database_path:="$(pwd)/results/slam/fr1_xyz_full_$(date +%Y%m%d_%H%M%S).db" \
    2>&1 | tee results/slam/full_run.log
```

### 9.5 启动 RGB-D 回放

在另一个终端从项目根目录运行：

```bash
ROOT=$(pwd)

source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash

ros2 run rgbd_replay rgbd_replay_node --ros-args \
    -p dataset_dir:=$ROOT/data/rgbd_dataset_freiburg1_xyz \
    -p association_file:=$ROOT/results/associations.txt
```

数据回放结束后，正常停止 RTAB-Map 以保存数据库。

### 9.6 地图及轨迹导出

在项目根目录运行：

```bash
DB=$(ls -t results/slam/fr1_xyz_full_*.db | head -n 1)

mkdir -p results/slam/export

rtabmap-export --cloud --poses_camera \
    --poses_format 10 --opt 2 \
    --output fr1_xyz \
    --output_dir results/slam/export "$DB"

rtabmap-export --poses_camera \
    --poses_format 10 --opt 3 \
    --output fr1_xyz_raw \
    --output_dir results/slam/export "$DB"
```

### 9.7 轨迹精度评价

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install evo

GT=data/rgbd_dataset_freiburg1_xyz/groundtruth.txt
EST=results/slam/export/fr1_xyz_camera_poses.txt

evo_ape tum "$GT" "$EST" \
    --align --pose_relation trans_part \
    --t_max_diff 0.02

evo_rpe tum "$GT" "$EST" \
    --align --pose_relation trans_part \
    --delta 1 --delta_unit f --t_max_diff 0.02

evo_rpe tum "$GT" "$EST" \
    --align --pose_relation angle_deg \
    --delta 1 --delta_unit f --t_max_diff 0.02
```

将 EST 替换为原始里程计轨迹文件即可评价优化前结果。

## 10. 实验局限性

- 使用单个室内公开数据集，尚未进行真实硬件测试。
- 使用默认针孔相机参数，未重新标定实体相机。
- 5 Hz离线回放不代表原始采集频率下的实时性能。
- 数据集原始时间戳与系统时钟存在时间基准差异。
- QoS实验仅统计接收频率，未逐帧验证数据完整性。
- 775条里程计日志不等同于775帧成功跟踪。
- 轨迹评价仅针对20个稀疏地图节点，而非完整逐帧轨迹。
- 未单独评价回环检测对位姿优化的贡献。
- 未进行多场景及动态环境下的泛化实验。

## 11. 数据来源与参考项目

- TUM RGB-D Dataset:
  https://cvg.cit.tum.de/data/datasets/rgbd-dataset
- RTAB-Map:
  https://github.com/introlab/rtabmap
- RTAB-Map ROS:
  https://github.com/introlab/rtabmap_ros
- evo:
  https://github.com/MichaelGrupp/evo
- ROS 2 Jazzy:
  https://docs.ros.org/en/jazzy/

本项目为基于公开数据集和开源 SLAM 系统的学习及工程复现实验。
