## 售后支持请添加微信

微信号：ShiYuan_Seeker

需要技术支持麻烦添加下客服微信，淘宝等平台不允许提供第三方联系方式，请不要再淘宝问技术支持相关问题，一律不回也不做任何技术支持

![](https://img.shields.io/badge/ROS2-Jazzy-brightgreen)  
![](https://img.shields.io/badge/LICENSE-MIT-green.svg)

深圳市视元智能科技有限公司 seeker系列产品ROS2 SDK

为Seeker系列摄像头设计的开发套件，支持ROS2环境（已在Jazzy上测试）下的多模态数据获取与处理。

## 📦 安装指南

### 环境要求

+ **Ubuntu 24.04**
+ **ROS2 Jazzy** ([安装教程](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html))
+ sudo apt install libusb-1.0-0-dev libyaml-cpp-dev ros-$ROS_DISTRO-stereo-image-proc
+ pip3 install pyusb numpy ruamel.yaml

### 安装步骤

1. **创建工作空间**：

```bash
mkdir -p ~/ros2_ws/src
```

2. **克隆项目仓库**：

```bash
cd ~/ros2_ws/src && git clone http://gitee.com/nochain/seeker1.git
```

3. **编译项目**：

```bash
cd ~/ros2_ws && colcon build --packages-select seeker --cmake-args -DCMAKE_BUILD_TYPE=Release
```

4. **设置环境变量**

```bash
source ~/ros2_ws/install/setup.bash
```

或者：echo "source ~/ros2_ws/install/setup.bash" >> ~/.bashrc

## 🔌 硬件连接

1. 使用USB3.0 Type-C线连接设备
2. 设置设备权限 sudo vim /etc/udev/rules.d/99-seeker.rules，增加udev规则

```plain
SUBSYSTEM=="usb", ATTR{idVendor}=="2207", ATTR{idProduct}=="0000", MODE="0666"
```

‌**重新加载udev规则**‌

```bash
sudo udevadm control --reload && sudo udevadm trigger
```

**然后拔插一下设备**

## 🚀 快速开始

基础数据流（鱼眼图像+IMU+视差图）

```bash
ros2 launch seeker 1seeker.launch.py
```

## 其他例程运行前准备：（标定参数读取）

确保模块可以正常使用，usb访问没有权限问题，执行以下命令，从模块读取标定参数并生成配置文件：

```bash
python3 ~/ros2_ws/src/seeker1/script/1get_kalibr_info.py
```

+ ‌**输出文件路径**：生成的标定参数文件默认保存至`/tmp/kalibr_cam_chain.yaml`

### 配置文件部署‌

将生成的标定文件复制到目标配置目录，然后重新编译（launch文件读取的是install目录下的副本）：

```bash
cp /tmp/kalibr_cam_chain.yaml ~/ros2_ws/src/seeker1/config/seeker_omni_depth/
```

也可以给任意launch文件传入 `calib_file:=/path/to/kalibr_cam_chain.yaml`。

+ ‌**依赖关系**：后续拼接、解畸变等流程需基于此文件进行参数初始化‌。

## 📂 Launch文件说明

| Launch | 输出 |
| --- | --- |
| `ros2 launch seeker 1seeker.launch.py` | `/fisheye/*/image_raw`, `/*/disparity`, `/imu_data_raw` |
| `ros2 launch seeker 2concat.launch.py concat_method:=3` | `/concat_undistort_node/image` |
| `ros2 launch seeker 3undistort.launch.py` | `/{front,right,back,left}/{left,right}/image_raw` + `camera_info`（640×480，与视差图对齐）；`/{side}/{left,right}/hires/image_raw` + `camera_info`（1280×960） |
| `ros2 launch seeker 4depth_image.launch.py` | `/{front,right,back,left}/depth/image_raw`（32FC1，单位米） |
| `ros2 launch seeker 5point_cloud.launch.py` | `/{front,right,back,left}/points2` |

### 图像查看

```bash
# 启动基础数据流（鱼眼图像 + 视差图 + IMU）
ros2 launch seeker 1seeker.launch.py
```

**rqt_gui 导入**

`ros2 run rqt_gui rqt_gui`，然后在perspectives里面点击import一个一个导入 ~/ros2_ws/src/seeker1/gui的全部gui文件。然后perspectives选择seeker。查看原始图像和视差图。

![img](doc/img/image0.jpg)

### 全景拼接

**运行**

```plain
ros2 launch seeker 2concat.launch.py concat_method:=3
注意，开启后需要隔一会（几秒钟）才会出图
话题为 /concat_undistort_node/image
可以用rqt_image_view进行查看
```

**效果**

concat_method:=0

简单拼接的360全景图

![img](doc/img/concat_360.jpeg)

concat_method:=1 融合拼接BEV图

(blend_weight) 融合权重值，从0（平均，有重影）到1（硬接缝）(bev_ground_height)地面相对于模块的高度（米），例如(-1.0米)设置为(-1.0)(bev_fx) 虚拟摄像头焦距

![img](doc/img/concat_bev.jpeg)

concat_method:=2融合拼接360全景图

![img](doc/img/concat_3602.jpeg) 

(blend_weight) 融合权重值 (pano_radius) 融合距离（厘米），设为场景的典型距离可减少重影

concat_method:=3融合拼接720全景图

![img](doc/img/concat_720.jpeg) 

(blend_weight) 融合权重值 (pano_radius) 融合距离（厘米）


### 图像解畸变

**运行**

```bash
ros2 launch seeker 3undistort.launch.py
```

640×480的解畸变图像与设备输出的视差图逐像素对齐。另外会在 `/<side>/{left,right}/hires/` 下发布一组1280×960、坐标系与视场角相同的高分辨率解畸变图像；用 `publish_hires:=false` 关闭（尺寸参数：`hires_width`、`hires_height`、`hires_fx`）。

**rqt_gui查看**

`ros2 run rqt_gui rqt_gui`，然后perspectives选择undistort。查看解畸变后的图。

**效果**![img](doc/img/undistort.jpeg)

### 深度图

```plain
ros2 launch seeker 4depth_image.launch.py
```

然后可以查看下面四个话题（32FC1，单位米；`depth_encoding:=16UC1` 输出毫米）：

| /front/depth/image_raw |
| --- |
| /right/depth/image_raw |
| /back/depth/image_raw |
| /left/depth/image_raw |


![img](doc/img/depth.jpeg)

### 点云

```plain
ros2 launch seeker 5point_cloud.launch.py
```

用rviz2进行查看：

若要查看话题/front/points2，Fixed Frame调整为depth0

若要查看话题/right/points2，Fixed Frame调整为depth1

若要查看话题/back/points2，Fixed Frame调整为depth2

若要查看话题/left/points2，Fixed Frame调整为depth3

系统会发布静态TF `imu -> camN` 和 `imu -> depthN`，因此也可以把Fixed Frame设为 `imu`，同时显示四个点云。

![img](doc/img/pointcloud.jpeg)

## 注意事项

* 所有节点都作为组件运行在同一个 `component_container_mt`（`seeker_container`）中并启用进程内通信，4×1088×1280 的图像在节点之间不会被拷贝。launch文件2–5会包含 `1seeker.launch.py` 并加载到该容器中。
* `time_sync:=true`（默认）将设备时钟同步到主机；`time_sync:=false` 保留设备时间戳。
* 图像数据量很大。使用CycloneDDS和Linux默认socket缓冲区（`net.core.rmem_max` = 1 MB）时，其他进程（rqt、rviz2、`ros2 topic hz`）可能收不到图像；可以增大缓冲区（`sudo sysctl -w net.core.rmem_max=2147483647` 并在 `CYCLONEDDS_URI` 中设置更大的 `SocketReceiveBufferSize`），或者使用 `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`。

> _@深圳市视元智能科技有限公司_
>

## 售后支持请添加微信

微信号：ShiYuan_Seeker

