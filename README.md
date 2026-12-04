# Real-Time Event-Based Optical Flow — ROS2

This project extends the work of Vincent Brebion, Julien Moreau and Franck Davoine at the Heudiasyc laboratory. It migrates the original event-based optical flow pipeline to ROS2 and supports live event cameras and DSEC dataset replay.

## Requirements

Tested with Ubuntu 24.04, ROS2 Jazzy and CUDA 12.6.

Install ROS2 Jazzy and the NVIDIA CUDA Toolkit, then install the additional dependencies:

```bash
sudo apt install ros-jazzy-cv-bridge ros-jazzy-rqt-image-view \
  ros-jazzy-event-camera-msgs ros-jazzy-event-camera-codecs \
  ros-jazzy-metavision-driver libopencv-dev libhdf5-dev \
  hdf5-filter-plugin-blosc-serial
```

Build [Optical-flow-filter](https://github.com/jadarve/optical-flow-filter) separately according to its installation instructions.

## Installation

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/rt_of_ws/src
cd ~/rt_of_ws/src
git clone -b ros2 https://github.com/heudiasyc/rt_of_low_high_res_event_cameras.git
cd ~/rt_of_ws

export CUDA_HOME=/usr/local/cuda-12.6
export PATH="$CUDA_HOME/bin:$PATH"
export LD_LIBRARY_PATH="$CUDA_HOME/lib64:${LD_LIBRARY_PATH:-}"

colcon build --symlink-install --cmake-args \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_CUDA_COMPILER="$CUDA_HOME/bin/nvcc" \
  -DCUDAToolkit_ROOT="$CUDA_HOME" \
  -DFLOWFILTER_ROOT=/path/to/optical-flow-filter
```

Adjust the CUDA and FlowFilter paths to your installation. The default CUDA architecture is 75; use `-DCMAKE_CUDA_ARCHITECTURES` for other GPUs.

## Usage

Source the workspace in each terminal:

```bash
source ~/rt_of_ws/install/setup.bash
```

### Prophesee live

```bash
ros2 launch rt_of_ros2 evk4_live.launch.py enable_visualization:=true
```

### DSEC replay

```bash
ros2 launch rt_of_ros2 dsec_replay.launch.py \
  input_file:=/path/to/events.h5 enable_visualization:=true
```

Optional rectification is available through the `calibration_file` parameter.

### DAVIS live

With `libcaer_driver` installed, run the following in separate terminals:

```bash
ros2 launch libcaer_driver driver_node.launch.py device_type:=davis
ros2 run davis_event_adapter davis_event_adapter_node
ros2 launch rt_of_ros2 full_pipeline.launch.py enable_visualization:=true
```

### Visualization

```bash
ros2 run rqt_image_view rqt_image_view
```

Select `/optical_flow_visualization`. Raw optical flow is available on `/optical_flow` as a `32FC2` image.

The `optical_flow.launch.py` entry point also allows processing directly from accumulated edge images. Use `--show-args` to inspect the available launch parameters.

## Architecture

The original four-stage pipeline is preserved: event accumulation, denoising and filling, distance surface computation, and optical flow computation. The last three modules are shared across input sources.

- `ros2/rt_of_ros2`: processing nodes, CUDA implementations and launch files.
- `ros2/rt_of_event_msgs`: event message definitions.
- `ros2/davis_event_adapter`: DAVIS event message conversion.

## Branches

- `master`: original ROS1 implementation.
- `ros2`: ROS2 implementation.
- `standalone`: ROS-independent implementation.

## Reference

```bibtex
@article{Brebion2022RealTimeOF,
  title={Real-Time Optical Flow for Vehicular Perception With Low- and High-Resolution Event Cameras},
  author={Vincent Brebion and Julien Moreau and Franck Davoine},
  journal={IEEE Transactions on Intelligent Transportation Systems},
  year={2022},
  volume={23},
  number={9},
  pages={15066-15078}
}
```
