# Real-Time Optical Flow for Vehicular Perception with Low- and High-Resolution Event Cameras — ROS2

![Original processing pipeline](https://vbrebion.github.io/resources/publication_teasers_github/rtef.svg)

This branch provides a ROS2 implementation of the method developed by Vincent Brebion, Julien Moreau and Franck Davoine at Heudiasyc. For the original ROS1 implementation and algorithm description, see the [master branch](https://github.com/heudiasyc/rt_of_low_high_res_event_cameras/tree/master).

If you use this code in your research, please cite the original article:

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

## Overview

See [LICENSE](LICENSE) for distribution terms.

The ROS2 implementation retains the original four-stage processing pipeline based on the inverse exponential distance surface. It supports live event acquisition from a Prophesee EVK4 camera and offline replay of DSEC event data in HDF5 format.

The migration includes ROS2 message interfaces and QoS configuration, a shared event accumulation module, GPU processing, integrated optical flow visualization and runtime performance monitoring.

## Installing and compiling the code

### Requirements

The development environment is Ubuntu 24.04, ROS2 Jazzy and CUDA Toolkit 12.6, with an NVIDIA GPU. Install [ROS2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html) and the appropriate [CUDA Toolkit](https://developer.nvidia.com/cuda-downloads) before proceeding.

### Installing dependencies

```bash
sudo apt update
sudo apt install python3-colcon-common-extensions \
  ros-jazzy-cv-bridge ros-jazzy-rqt-image-view \
  ros-jazzy-event-camera-msgs ros-jazzy-event-camera-codecs \
  ros-jazzy-metavision-driver libopencv-dev libhdf5-dev \
  hdf5-filter-plugin-blosc-serial
```

The GPU optical flow computation requires [Optical-flow-filter](https://github.com/jadarve/optical-flow-filter). Build this library separately following its installation instructions. The CMake configuration expects its headers under `include/` and `libflowfilter_gpu.so` under `build/lib/` in the library's source directory.

### Building the code

```bash
source /opt/ros/jazzy/setup.bash

export CUDA_HOME=/usr/local/cuda-12.6
export PATH="$CUDA_HOME/bin:$PATH"
export LD_LIBRARY_PATH="$CUDA_HOME/lib64:${LD_LIBRARY_PATH:-}"

mkdir -p ~/rt_of_ws/src
cd ~/rt_of_ws/src
git clone -b ros2 https://github.com/heudiasyc/rt_of_low_high_res_event_cameras.git

cd ~/rt_of_ws
colcon build --packages-select rt_of_ros2 --cmake-args \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_CUDA_ARCHITECTURES=75 \
  -DCMAKE_CUDA_COMPILER="$CUDA_HOME/bin/nvcc" \
  -DCUDAToolkit_ROOT="$CUDA_HOME" \
  -DFLOWFILTER_ROOT=/path/to/optical-flow-filter \
  -DENABLE_EVK4=ON \
  -DENABLE_HDF5=ON

source install/setup.bash
```

Replace `/path/to/optical-flow-filter` with the actual library directory and adjust the CUDA architecture to match your GPU (75 for Turing GPUs). Both input modes are enabled by default. Set `ENABLE_EVK4` or `ENABLE_HDF5` to `OFF` at build time if the corresponding input mode is not needed. If HDF5 is not found, the replay executable is not built.

## Testing

Two launch files are provided:

- `prophesee_gen4_live.launch.py`: live optical flow computation with a Prophesee EVK4 camera.
- `dsec_replay.launch.py`: optical flow computation from DSEC HDF5 event recordings.

### Prophesee Gen4 (EVK4) live

Connect the camera via USB and ensure that the current user has permission to access the device. The launch file starts the Metavision ROS2 driver together with the processing pipeline.

```bash
ros2 launch rt_of_ros2 prophesee_gen4_live.launch.py \
  accumulation_window_ms:=13 \
  enable_visualization:=true \
  visualization_fps:=30.0 \
  visualization_scale:=0.5
```

The default accumulation window is 15 ms; the example above uses 13 ms. The camera input topic defaults to `/event_camera/events`.

### DSEC replay

Download an event recording from the [DSEC dataset](https://dsec.ifi.uzh.ch/). Extract the archive and specify the path to the `events.h5` file for the selected camera.

```bash
ros2 launch rt_of_ros2 dsec_replay.launch.py \
  input_file:=/path/to/events.h5 \
  accumulation_window_ms:=13 \
  enable_visualization:=true
```

The replay uses a 640 × 480 event image and a 25 ms accumulation window by default. Optional launch arguments include:

| Argument | Default | Description |
| --- | --- | --- |
| `calibration_file` | Empty | Path to the HDF5 rectification map containing `/rectify_map`. |
| `accumulation_window_ms` | `25` | Event accumulation window in milliseconds. |
| `replay_rate` | `1.0` | Playback speed relative to the recorded timestamps. |
| `max_duration_sec` | `0.0` | Maximum recording duration to process; zero means no limit. |

### Visualization

In another terminal, source the ROS2 environment and workspace, then open the image viewer:

```bash
source /opt/ros/jazzy/setup.bash
source ~/rt_of_ws/install/setup.bash
ros2 run rqt_image_view rqt_image_view
```

Select `/optical_flow_visualization` to display the color-coded optical flow field. The `visualization_fps` and `visualization_scale` arguments control the visualization rate and image size independently of the flow computation rate. Visualization is disabled by default and must be enabled explicitly.

The raw optical flow field is available on `/optical_flow` as a `sensor_msgs/msg/Image` with `32FC2` encoding. Raw flow images are published when a subscriber is present.

## Measuring the performance of the code

Runtime statistics are reported automatically in the terminal without recompiling the code. The shared performance monitor reports statistics at intervals of approximately five seconds while processing data.

The log prefixes identify the corresponding stages:

| Prefix | Stage |
| --- | --- |
| `[PERF_EDGES]` | Live event accumulation |
| `[PERF_DENOISE]` | Denoising and filling |
| `[PERF_DIST]` | Distance surface computation |
| `[PERF_FLOW]` | Optical flow computation |
| `[PERF_VIS]` | Optical flow visualization, when active |

To record the performance statistics, for example during live operation:

```bash
ros2 launch rt_of_ros2 prophesee_gen4_live.launch.py \
  accumulation_window_ms:=13 2>&1 | tee performance.log
```

The `fps` field gives the number of monitored outputs per second, while `avg_ms` and `std_ms` give the mean and standard deviation of the measured processing times in milliseconds. The `received`, `published` and `skipped` fields provide cumulative counters as supplied by each node. In particular, `published` in `[PERF_FLOW]` counts computed flow frames, not necessarily transmitted ROS messages.

These measurements are stage-specific and should not be interpreted as end-to-end latency. The live accumulation statistics do not apply to the HDF5 replay node, which reports its own replay progress and frame counts.

## Code details

The original modular processing architecture is retained. The main implementation changes specific to ROS2 are:

- `edges_node_live.cpp` receives ROS2 `EventPacket` messages and decodes the event stream using `event_camera_codecs`.
- `edges_node_replay.cpp` reads DSEC events in chunks, controls playback using recorded timestamps and optionally applies a rectification map.
- `event_accumulator.hpp` provides the shared event accumulation logic for both input modes, preserving their respective timestamp units.
- `optical_flow_node.cpp` integrates color-coded visualization with GPU optical flow computation. Visualization is rate-limited and generated only when a subscriber is present.
- `performance_monitor.hpp` provides reusable runtime statistics for the monitored processing stages.

For details of the original algorithm and common module design, refer to the [original documentation](https://github.com/heudiasyc/rt_of_low_high_res_event_cameras/tree/master#readme).

The code is distributed under the original [CeCILL 2.1 license](LICENSE).

## Source layout and troubleshooting

`src/` contains the accumulation, denoising/filling, distance and GPU flow
nodes; `include/` holds shared timestamp and image utilities; `launch/`
configures the two input routes. On another terminal, with the same
overlay sourced, use `ros2 topic list` to check the running graph.
In headless replay use `enable_visualization:=false`; subscribe to
`/optical_flow` to receive the 32FC2 image. For compressed HDF5 data,
check that `HDF5_PLUGIN_PATH` includes the installed filter directory.
Verify CUDA visibility and `FLOWFILTER_ROOT` if the GPU node fails.
