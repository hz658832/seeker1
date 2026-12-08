## 售后支持请添加微信

微信号：ShiYuan_Seeker

![](https://img.shields.io/badge/ROS2-Jazzy-brightgreen)  
![](https://img.shields.io/badge/LICENSE-MIT-green.svg)

深圳市视元智能科技有限公司 Seeker Series ROS2 SDK

A development kit designed for Seeker series cameras, supporting multimodal data acquisition and processing in ROS2 (tested on Jazzy).

## 📦 installation guide

### Environmental requirements

+ **Ubuntu 24.04**
+ **ROS2 Jazzy** ([Installation Tutorial](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html))
+ sudo apt install libusb-1.0-0-dev libyaml-cpp-dev ros-$ROS_DISTRO-stereo-image-proc
+ pip3 install pyusb numpy ruamel.yaml

### Installation steps

1. **Create workspace**：

```bash
mkdir -p ~/ros2_ws/src
```

2. **Clone Project Warehouse**：

```bash
cd ~/ros2_ws/src && git clone http://gitee.com/nochain/seeker1.git
```

3. **Compile Project**：

```bash
cd ~/ros2_ws && colcon build --packages-select seeker --cmake-args -DCMAKE_BUILD_TYPE=Release
```

4. **Set environment variables**

```bash
source ~/ros2_ws/install/setup.bash
```

Or: echo "source ~/ros2_ws/install/setup.bash" >> ~/.bashrc

## 🔌 Hardware connection

1. Connect the device using a USB 3.0 Type-C cable
2. Set device permissions to sudo vim /etc/udev/rules.d/99-seeker.rules, add udev rules

```plain
SUBSYSTEM=="usb", ATTR{idVendor}=="2207", ATTR{idProduct}=="0000", MODE="0666"
```

‌**Reload udev rules**‌

```bash
sudo udevadm control --reload && sudo udevadm trigger
```

**Then plug and unplug the device**

## 🚀 Quick start

Basic data stream (fisheye image+IMU+disparity map)

```bash
ros2 launch seeker 1seeker.launch.py
```

## Preparation before running other routines: (reading calibration parameters)

Ensure that the module can be used normally and there are no issues with USB access permissions. Execute the following command to read calibration parameters from the module and generate a configuration file:

```bash
python3 ~/ros2_ws/src/seeker1/script/1get_kalibr_info.py
```

+ ‌**Output file path**：The generated calibration parameter file is saved by default to `/tmp/kalibr_cam_chain.yaml`

### Configuration file deployment

Copy the generated calibration file to the target configuration directory, then rebuild (the launch files read the installed copy):

```bash
cp /tmp/kalibr_cam_chain.yaml ~/ros2_ws/src/seeker1/config/seeker_omni_depth/
```

Alternatively pass `calib_file:=/path/to/kalibr_cam_chain.yaml` to any launch file.

+ ‌**Dependency Relationship**：Subsequent splicing, distortion resolution, and other processes need to be initialized with parameters based on this file.

## 📂 Launch file description

| Launch | Output |
| --- | --- |
| `ros2 launch seeker 1seeker.launch.py` | `/fisheye/*/image_raw`, `/*/disparity`, `/imu_data_raw` |
| `ros2 launch seeker 2concat.launch.py concat_method:=3` | `/concat_undistort_node/image` |
| `ros2 launch seeker 3undistort.launch.py` | `/{front,right,back,left}/{left,right}/image_raw` + `camera_info` (640×480, aligned with disparity); `/{side}/{left,right}/hires/image_raw` + `camera_info` (1280×960) |
| `ros2 launch seeker 4depth_image.launch.py` | `/{front,right,back,left}/depth/image_raw` (32FC1, metres) |
| `ros2 launch seeker 5point_cloud.launch.py` | `/{front,right,back,left}/points2` |

### Image viewing

```bash
#Start the basic data stream (fisheye image+disparity map+IMU)
ros2 launch seeker 1seeker.launch.py
```

**rqt_gui import**

Run `ros2 run rqt_gui rqt_gui`, then click import in perspectives to import all gui files of ~/ros2_ws/src/seeker1/gui one by one. Then perspectives selects the seeker. View the original image and disparity map.

![img](doc/img/image0.jpg)

### Panoramic stitching

**Run**

```plain
ros2 launch seeker 2concat.launch.py concat_method:=3
Note that the image will only appear after a few seconds of activation
The topic is /concat_undistort_node/image
You can use rqt_image_view to view it
```

**Effect**

concat_method:=0

A 360 degree panoramic image with simple stitching

![img](doc/img/concat_360.jpeg)

concat_method:= 1 Fusion Splicing BEV Diagram

(blend_weight) Fusion weight values, from 0 (average, ghosting) to 1 (hard seams) (bev_ground_height) The height of the ground relative to the module in metres, for example (-1.0 meters) set to (-1.0) (bev_fx) virtual camera focal length
![img](doc/img/concat_bev.jpeg)

concat_method:= 2 Fusion Splicing 360 Panorama Images

![img](doc/img/concat_3602.jpeg) 

(blend_weight) Fusion weight values (pano_radius) distance (cm) at which the cameras are fused — set it to the typical scene distance to reduce ghosting
concat_method:= 3 Fusion Splicing 720 Panoramic View

![img](doc/img/concat_720.jpeg) 

(blend_weight) Fusion weight values (pano_radius) distance (cm) at which the cameras are fused

### Image undistortion

**Run**

```bash
ros2 launch seeker 3undistort.launch.py
```

The 640×480 rectified images are pixel-aligned with the on-device disparity. A second 1280×960 rectification with the same frames and field of view is published under `/<side>/{left,right}/hires/`; disable it with `publish_hires:=false` (size: `hires_width`, `hires_height`, `hires_fx`).

**View rqt_gui**

Run `ros2 run rqt_gui rqt_gui` and then perspectives select undistort. View the undistorted image.

**Effect**![img](doc/img/undistort.jpeg)

### Depth map

```plain
ros2 launch seeker 4depth_image.launch.py
```

Then you can view the following four topics (32FC1 metres; `depth_encoding:=16UC1` for millimetres):

| /front/depth/image_raw |
| --- |
| /right/depth/image_raw |
| /back/depth/image_raw |
| /left/depth/image_raw |


![img](doc/img/depth.jpeg)

### Point Cloud

```plain
ros2 launch seeker 5point_cloud.launch.py
```

View with rviz2:

To view the topic /front/points2, adjust the Fixed Frame to depth0

To view the topic /right/points2, adjust the Fixed Frame to depth1

To view the topic /back/points2, adjust the Fixed Frame to depth2

To view the topic /left/points2, adjust the Fixed Frame to depth3

Static TFs `imu -> camN` and `imu -> depthN` are published, so you can also set the Fixed Frame to `imu` and show all four point clouds at once.

![img](doc/img/pointcloud.jpeg)

## Notes

* Every node runs as a component in one `component_container_mt`
  (`seeker_container`) with intra-process communication, so the 4×1088×1280
  images are not copied between nodes. Launch files 2–5 include
  `1seeker.launch.py` and load into that container.
* All image topics are published through `image_transport`: next to every raw
  `.../image_raw` there is `.../image_raw/compressed` (JPEG; PNG for depth),
  `/compressedDepth`, `/zstd` and `/theora`. They are only encoded while
  something subscribes, so record e.g. `/fisheye/left/image_raw/compressed`
  with `ros2 bag` to save bandwidth. `/all/compressed` is the device's own
  MJPEG frame (all four cameras stacked), passed through without re-encoding.
* `time_sync:=true` (default) syncs the device clock to the host;
  `time_sync:=false` keeps device timestamps.
* The images are large. With CycloneDDS and the default Linux socket buffers
  (`net.core.rmem_max` = 1 MB) other processes (rqt, rviz2, `ros2 topic hz`)
  may not receive them; either raise the buffers
  (`sudo sysctl -w net.core.rmem_max=2147483647` plus a `CYCLONEDDS_URI` with a
  larger `SocketReceiveBufferSize`) or use `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`.

> _@深圳市视元智能科技有限公司_
>

## 售后支持请添加微信

微信号：ShiYuan_Seeker

