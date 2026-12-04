# Real-Time Event-Based Optical Flow — ROS2

ROS2 implementation based on the work of Vincent Brebion, Julien Moreau and Franck Davoine at Heudiasyc. The four processing stages are event accumulation, denoising and filling, distance transform, and optical flow computation.

## Requirements

Ubuntu 24.04, ROS2 Jazzy, NVIDIA CUDA Toolkit 12.6, OpenCV, HDF5 and [Optical-flow-filter](https://github.com/jadarve/optical-flow-filter).

```bash
sudo apt install ros-jazzy-cv-bridge ros-jazzy-rqt-image-view ros-jazzy-event-camera-msgs ros-jazzy-event-camera-codecs ros-jazzy-metavision-driver libopencv-dev libhdf5-dev hdf5-filter-plugin-blosc-serial
```

Build Optical-flow-filter separately following its installation instructions.

## Installation

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/rt_of_ws/src
cd ~/rt_of_ws/src
git clone -b ros2 https://github.com/heudiasyc/rt_of_low_high_res_event_cameras.git
cd ~/rt_of_ws
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_CUDA_COMPILER=/usr/local/cuda-12.6/bin/nvcc -DCUDAToolkit_ROOT=/usr/local/cuda-12.6 -DFLOWFILTER_ROOT=/path/to/optical-flow-filter
source install/setup.bash
```

Adjust the dependency paths and CUDA architecture (default 75) to your system.

## Prophesee EVK4 live

```bash
ros2 launch rt_of_ros2 prophesee_gen4_live.launch.py accumulation_window_ms:=13 enable_visualization:=true visualization_fps:=30.0 visualization_scale:=0.5
```

## DSEC replay

```bash
ros2 launch rt_of_ros2 dsec_replay.launch.py input_file:=/path/to/events.h5 enable_visualization:=true
```

An optional rectification file can be supplied using `calibration_file`.

## Visualization

In another terminal, source the workspace and run:

```bash
source ~/rt_of_ws/install/setup.bash
ros2 run rqt_image_view rqt_image_view
```

Select `/optical_flow_visualization`. Raw optical flow is available as a `32FC2` image on `/optical_flow`.

## Validation status

EVK4 live operation was validated before the package restructuring (`ros2-evk4-realtime-validated`). Live regression testing of the shared event accumulator is pending.

## Reference

Brebion, V., Moreau, J., and Davoine, F. Real-Time Optical Flow for Vehicular Perception With Low- and High-Resolution Event Cameras. IEEE Transactions on Intelligent Transportation Systems, 23(9), 15066–15078, 2022.
