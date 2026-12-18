# VINS-Fusion · Jetson / ROS 2 Jazzy

基于 [cannnnxu 的 Jazzy 移植版](https://github.com/cannnnxu/VINS-Fusion-ROS2-jazzy/tree/7529ae191f30771eedc9047556278377d89084dd)，保留上游授权和原始说明。本分支用于 Ubuntu 24.04 单目 + IMU 地面验证。

已包含 C++17、`cv_bridge.hpp`、IMU `BEST_EFFORT`、初始化窗口、边缘化内存释放、退出清理和可选诊断。不需要再改源码或重复打补丁。

> `codex/dcw2-depth-guard` 是[深度保护实验分支](jetson/DEPTH_GUARD.md)，默认关闭。下方安装命令仍指向正式分支。

## 1. 获取修补版

```bash
mkdir -p "$HOME/vins_jetson_ws/src" &&
git clone --branch codex/jetson-jazzy --single-branch \
  https://github.com/TodayCG/VINS-Fusion-ROS2-jazzy.git \
  "$HOME/vins_jetson_ws/src/VINS-Fusion-ROS2-jazzy"
```

## 2. 准备依赖

```bash
sudo apt update && sudo apt install -y \
  build-essential cmake git python3-colcon-common-extensions \
  libeigen3-dev libopencv-dev libgoogle-glog-dev libgflags-dev \
  libsuitesparse-dev libatlas-base-dev libboost-filesystem-dev \
  libboost-program-options-dev libboost-system-dev ros-jazzy-cv-bridge \
  ros-jazzy-image-transport ros-jazzy-tf2-ros ros-jazzy-rmw-fastrtps-cpp
```

已有 Ceres 2.1.0 时跳过下面这段。非默认位置可用 `Ceres_DIR` 指向 `CeresConfig.cmake` 所在目录。

```bash
src="$HOME/vins_deps/src/ceres-solver-2.1.0"
mkdir -p "$HOME/vins_deps/src" &&
git clone --depth 1 --branch 2.1.0 https://github.com/ceres-solver/ceres-solver.git "$src" &&
cmake -S "$src" -B "$src/build" -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="$HOME/vins_deps/ceres-2.1.0" -DCMAKE_INSTALL_LIBDIR=lib \
  -DCUDA=OFF -DSUITESPARSE=OFF -DCXSPARSE=OFF -DEIGENSPARSE=ON \
  -DBUILD_TESTING=OFF -DBUILD_EXAMPLES=OFF -DBUILD_BENCHMARKS=OFF &&
cmake --build "$src/build" --parallel 2 && cmake --install "$src/build"
```

## 3. 编译并检查

新开 Bash 终端。仅编译 `camera_models` 和 `vins`。如果已有 `~/vins_cv_ws` 的 cv_bridge 覆盖层，脚本会自动加载它。

```bash
bash "$HOME/vins_jetson_ws/src/VINS-Fusion-ROS2-jazzy/jetson/build.bash"
```

## 4. 使用验证配置

所有终端使用相同的 ROS 域。以下配置只影响当前终端随后启动的进程，不改系统默认值。MAVROS 沿用原通信配置。

**相机、录包/回放、VINS**：

```bash
source /opt/ros/jazzy/setup.bash
source "$HOME/vins_jetson_ws/src/VINS-Fusion-ROS2-jazzy/jetson/env.bash"
```

**状态查询、静态坐标变换、位姿转发**：每个新终端改用仅 UDP 配置，不要给图像链路加载它。

```bash
source /opt/ros/jazzy/setup.bash &&
source "$HOME/vins_jetson_ws/src/VINS-Fusion-ROS2-jazzy/jetson/env_udp.bash" &&
echo "$FASTDDS_DEFAULT_PROFILES_FILE"
```

预期路径以 `/jetson/fastdds_udp.xml` 结尾。若加载失败，不启动转发。切换配置不会改变已经运行的节点。

只在 VINS 终端继续执行：

```bash
if [[ -f "$HOME/vins_cv_ws/install/local_setup.bash" ]]; then
  source "$HOME/vins_cv_ws/install/local_setup.bash"
fi
source "$HOME/vins_jetson_ws/install/local_setup.bash"
ros2 pkg prefix vins
ldd "$(ros2 pkg prefix vins)/lib/vins/vins_node" | grep -E 'cv_bridge|opencv|not found'
# 确认依赖齐全、没有混用 OpenCV 版本，再用自己的标定和输出目录运行：
# ros2 run vins vins_node /absolute/path/to/mono_imu.yaml
```

`env.bash` 使用 64 MiB Fast DDS 共享内存配置，打开 `VINS_HOLD_WEAK_DEPTH=1` 和 `VINS_REBUILD_GRAVITY=1`。不加载时这两个实验开关默认关闭。要复现实机诊断日志，在启动 VINS 前额外执行：

```bash
export VINS_STATE_LOG=1 VINS_COST_LOG=1 VINS_DEPTH_LOG=1 VINS_GRAVITY_LOG=1
```

诊断日志会增加开销和磁盘占用。`/path` 只显示最近一段轨迹，完整位置记录见 `vio.csv`。三次地面软件冷启动均成功，但最初几条消息仍有延迟，不能认定此前偶发的启动越界已根治。

## 5. 离线自检

编译完成后执行。第一项使用默认的 Unix Makefiles 构建产物，直接检查重力计算，列出开关、输入扰动、重力误差、尺度误差。第二项检查静置判定逻辑。都不需要接入设备。

```bash
checks="$HOME/vins_jetson_ws/src/VINS-Fusion-ROS2-jazzy/jetson"
bash "$checks/check_gravity.bash" && python3 -B -m unittest discover -s "$checks"
```

`check_stationary.py` 只读日志。实时模式在读完日志时判断最新位姿年龄，不计入后续间距计算时间。用 `python3 "$checks/check_stationary.py" --help` 查看实时和回放两种检查方式。

下方保留原项目的历史说明，不是本分支的安装步骤。

---

# ORIGINAL README

# VINS-Fusion
## An optimization-based multi-sensor state estimator

<img src="https://github.com/HKUST-Aerial-Robotics/VINS-Fusion/blob/master/support_files/image/vins_logo.png" width = 55% height = 55% div align=left />
<img src="https://github.com/HKUST-Aerial-Robotics/VINS-Fusion/blob/master/support_files/image/kitti.png" width = 34% height = 34% div align=center />

VINS-Fusion is an optimization-based multi-sensor state estimator, which achieves accurate self-localization for autonomous applications (drones, cars, and AR/VR). VINS-Fusion is an extension of [VINS-Mono](https://github.com/HKUST-Aerial-Robotics/VINS-Mono), which supports multiple visual-inertial sensor types (mono camera + IMU, stereo cameras + IMU, even stereo cameras only). We also show a toy example of fusing VINS with GPS. 
**Features:**
- multiple sensors support (stereo cameras / mono camera+IMU / stereo cameras+IMU)
- online spatial calibration (transformation between camera and IMU)
- online temporal calibration (time offset between camera and IMU)
- visual loop closure

<img src="https://github.com/HKUST-Aerial-Robotics/VINS-Fusion/blob/master/support_files/image/kitti_rank.png" width = 80% height = 80% />

We are the **top** open-sourced stereo algorithm on [KITTI Odometry Benchmark](http://www.cvlibs.net/datasets/kitti/eval_odometry.php) (12.Jan.2019).

**Authors:** [Tong Qin](http://www.qintonguav.com), Shaozu Cao, Jie Pan, [Peiliang Li](https://peiliangli.github.io/), and [Shaojie Shen](http://www.ece.ust.hk/ece.php/profile/facultydetail/eeshaojie) from the [Aerial Robotics Group](http://uav.ust.hk/), [HKUST](https://www.ust.hk/)

**Videos:**

<a href="https://www.youtube.com/embed/1qye82aW7nI" target="_blank"><img src="http://img.youtube.com/vi/1qye82aW7nI/0.jpg" 
alt="VINS" width="320" height="240" border="10" /></a>


**Related Paper:** (paper is not exactly same with code)

* **Online Temporal Calibration for Monocular Visual-Inertial Systems**, Tong Qin, Shaojie Shen, IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS, 2018), **best student paper award** [pdf](https://ieeexplore.ieee.org/abstract/document/8593603)

* **VINS-Mono: A Robust and Versatile Monocular Visual-Inertial State Estimator**, Tong Qin, Peiliang Li, Shaojie Shen, IEEE Transactions on Robotics [pdf](https://ieeexplore.ieee.org/document/8421746/?arnumber=8421746&source=authoralert) 


*If you use VINS-Fusion for your academic research, please cite our related papers. [bib](https://github.com/HKUST-Aerial-Robotics/VINS-Fusion/blob/master/support_files/paper_bib.txt)*

## 1. Prerequisites
### 1.1 **Ubuntu** and **ROS**
Ubuntu 64-bit 16.04 or 18.04.
ROS Kinetic or Melodic. [ROS Installation](http://wiki.ros.org/ROS/Installation)


### 1.2. **Ceres Solver**
Follow [Ceres Installation](http://ceres-solver.org/installation.html).


## 2. Build VINS-Fusion
Clone the repository and catkin_make:
```
    cd ~/catkin_ws/src
    git clone https://github.com/HKUST-Aerial-Robotics/VINS-Fusion.git
    cd ../
    catkin_make
    source ~/catkin_ws/devel/setup.bash
```
(if you fail in this step, try to find another computer with clean system or reinstall Ubuntu and ROS)

## 3. EuRoC Example
Download [EuRoC MAV Dataset](http://projects.asl.ethz.ch/datasets/doku.php?id=kmavvisualinertialdatasets) to YOUR_DATASET_FOLDER. Take MH_01 for example, you can run VINS-Fusion with three sensor types (monocular camera + IMU, stereo cameras + IMU and stereo cameras). 
Open four terminals, run vins odometry, visual loop closure(optional), rviz and play the bag file respectively. 
Green path is VIO odometry; red path is odometry under visual loop closure.

### 3.1 Monocualr camera + IMU

```
    roslaunch vins vins_rviz.launch
    rosrun vins vins_node ~/catkin_ws/src/VINS-Fusion/config/euroc/euroc_mono_imu_config.yaml 
    (optional) rosrun loop_fusion loop_fusion_node ~/catkin_ws/src/VINS-Fusion/config/euroc/euroc_mono_imu_config.yaml 
    rosbag play YOUR_DATASET_FOLDER/MH_01_easy.bag
```

### 3.2 Stereo cameras + IMU

```
    roslaunch vins vins_rviz.launch
    rosrun vins vins_node ~/catkin_ws/src/VINS-Fusion/config/euroc/euroc_stereo_imu_config.yaml 
    (optional) rosrun loop_fusion loop_fusion_node ~/catkin_ws/src/VINS-Fusion/config/euroc/euroc_stereo_imu_config.yaml 
    rosbag play YOUR_DATASET_FOLDER/MH_01_easy.bag
```

### 3.3 Stereo cameras

```
    roslaunch vins vins_rviz.launch
    rosrun vins vins_node ~/catkin_ws/src/VINS-Fusion/config/euroc/euroc_stereo_config.yaml 
    (optional) rosrun loop_fusion loop_fusion_node ~/catkin_ws/src/VINS-Fusion/config/euroc/euroc_stereo_config.yaml 
    rosbag play YOUR_DATASET_FOLDER/MH_01_easy.bag
```

<img src="https://github.com/HKUST-Aerial-Robotics/VINS-Fusion/blob/master/support_files/image/euroc.gif" width = 430 height = 240 />


## 4. KITTI Example
### 4.1 KITTI Odometry (Stereo)
Download [KITTI Odometry dataset](http://www.cvlibs.net/datasets/kitti/eval_odometry.php) to YOUR_DATASET_FOLDER. Take sequences 00 for example,
Open two terminals, run vins and rviz respectively. 
(We evaluated odometry on KITTI benchmark without loop closure funtion)
```
    roslaunch vins vins_rviz.launch
    (optional) rosrun loop_fusion loop_fusion_node ~/catkin_ws/src/VINS-Fusion/config/kitti_odom/kitti_config00-02.yaml
    rosrun vins kitti_odom_test ~/catkin_ws/src/VINS-Fusion/config/kitti_odom/kitti_config00-02.yaml YOUR_DATASET_FOLDER/sequences/00/ 
```
### 4.2 KITTI GPS Fusion (Stereo + GPS)
Download [KITTI raw dataset](http://www.cvlibs.net/datasets/kitti/raw_data.php) to YOUR_DATASET_FOLDER. Take [2011_10_03_drive_0027_synced](https://s3.eu-central-1.amazonaws.com/avg-kitti/raw_data/2011_10_03_drive_0027/2011_10_03_drive_0027_sync.zip) for example.
Open three terminals, run vins, global fusion and rviz respectively. 
Green path is VIO odometry; blue path is odometry under GPS global fusion.
```
    roslaunch vins vins_rviz.launch
    rosrun vins kitti_gps_test ~/catkin_ws/src/VINS-Fusion/config/kitti_raw/kitti_10_03_config.yaml YOUR_DATASET_FOLDER/2011_10_03_drive_0027_sync/ 
    rosrun global_fusion global_fusion_node
```

<img src="https://github.com/HKUST-Aerial-Robotics/VINS-Fusion/blob/master/support_files/image/kitti.gif" width = 430 height = 240 />

## 5. VINS-Fusion on car demonstration
Download [car bag](https://drive.google.com/open?id=10t9H1u8pMGDOI6Q2w2uezEq5Ib-Z8tLz) to YOUR_DATASET_FOLDER.
Open four terminals, run vins odometry, visual loop closure(optional), rviz and play the bag file respectively. 
Green path is VIO odometry; red path is odometry under visual loop closure.
```
    roslaunch vins vins_rviz.launch
    rosrun vins vins_node ~/catkin_ws/src/VINS-Fusion/config/vi_car/vi_car.yaml 
    (optional) rosrun loop_fusion loop_fusion_node ~/catkin_ws/src/VINS-Fusion/config/vi_car/vi_car.yaml 
    rosbag play YOUR_DATASET_FOLDER/car.bag
```

<img src="https://github.com/HKUST-Aerial-Robotics/VINS-Fusion/blob/master/support_files/image/car_gif.gif" width = 430 height = 240  />


## 6. Run with your devices 
VIO is not only a software algorithm, it heavily relies on hardware quality. For beginners, we recommend you to run VIO with professional equipment, which contains global shutter cameras and hardware synchronization.

### 6.1 Configuration file
Write a config file for your device. You can take config files of EuRoC and KITTI as the example. 

### 6.2 Camera calibration
VINS-Fusion support several camera models (pinhole, mei, equidistant). You can use [camera model](https://github.com/hengli/camodocal) to calibrate your cameras. We put some example data under /camera_models/calibrationdata to tell you how to calibrate.
```
cd ~/catkin_ws/src/VINS-Fusion/camera_models/camera_calib_example/
rosrun camera_models Calibrations -w 12 -h 8 -s 80 -i calibrationdata --camera-model pinhole
```

## 7. Docker Support
To further facilitate the building process, we add docker in our code. Docker environment is like a sandbox, thus makes our code environment-independent. To run with docker, first make sure [ros](http://wiki.ros.org/ROS/Installation) and [docker](https://docs.docker.com/install/linux/docker-ce/ubuntu/) are installed on your machine. Then add your account to `docker` group by `sudo usermod -aG docker $YOUR_USER_NAME`. **Relaunch the terminal or logout and re-login if you get `Permission denied` error**, type:
```
cd ~/catkin_ws/src/VINS-Fusion/docker
make build
```
Note that the docker building process may take a while depends on your network and machine. After VINS-Fusion successfully built, you can run vins estimator with script `run.sh`.
Script `run.sh` can take several flags and arguments. Flag `-k` means KITTI, `-l` represents loop fusion, and `-g` stands for global fusion. You can get the usage details by `./run.sh -h`. Here are some examples with this script:
```
# Euroc Monocualr camera + IMU
./run.sh ~/catkin_ws/src/VINS-Fusion/config/euroc/euroc_mono_imu_config.yaml

# Euroc Stereo cameras + IMU with loop fusion
./run.sh -l ~/catkin_ws/src/VINS-Fusion/config/euroc/euroc_mono_imu_config.yaml

# KITTI Odometry (Stereo)
./run.sh -k ~/catkin_ws/src/VINS-Fusion/config/kitti_odom/kitti_config00-02.yaml YOUR_DATASET_FOLDER/sequences/00/

# KITTI Odometry (Stereo) with loop fusion
./run.sh -kl ~/catkin_ws/src/VINS-Fusion/config/kitti_odom/kitti_config00-02.yaml YOUR_DATASET_FOLDER/sequences/00/

#  KITTI GPS Fusion (Stereo + GPS)
./run.sh -kg ~/catkin_ws/src/VINS-Fusion/config/kitti_raw/kitti_10_03_config.yaml YOUR_DATASET_FOLDER/2011_10_03_drive_0027_sync/

```
In Euroc cases, you need open another terminal and play your bag file. If you need modify the code, simply re-run `./run.sh` with proper auguments after your changes.


## 8. Acknowledgements
We use [ceres solver](http://ceres-solver.org/) for non-linear optimization and [DBoW2](https://github.com/dorian3d/DBoW2) for loop detection, a generic [camera model](https://github.com/hengli/camodocal) and [GeographicLib](https://geographiclib.sourceforge.io/).

## 9. License
The source code is released under [GPLv3](http://www.gnu.org/licenses/) license.

We are still working on improving the code reliability. For any technical issues, please contact Tong Qin <qintonguavATgmail.com>.

For commercial inquiries, please contact Shaojie Shen <eeshaojieATust.hk>.
