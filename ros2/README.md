# ROS2 Jazzy — Installation and Usage

## 1. Requirements

Tested environment:

- Ubuntu / Xubuntu 24.04
- ROS2 Jazzy
- NVIDIA Quadro RTX 5000
- CUDA Toolkit 12.6
- OpenCV
- External optical-flow-filter GPU library

The default CUDA architecture is 75. Adjust
`CMAKE_CUDA_ARCHITECTURES` for other NVIDIA GPUs if necessary.

### ROS2 dependencies

```bash
sudo apt install \
  ros-jazzy-cv-bridge \
  ros-jazzy-rqt-image-view \
  python3-opencv \
  python3-numpy
```

For Prophesee EVK4 support:

```bash
sudo apt install \
  ros-jazzy-metavision-driver \
  ros-jazzy-event-camera-msgs \
  ros-jazzy-event-camera-codecs
```

For DSEC HDF5 replay:

```bash
sudo apt install \
  libhdf5-dev \
  hdf5-tools \
  hdf5-filter-plugin-blosc-serial
```

DAVIS live operation additionally requires `libcaer_driver`.

### External GPU library

Build the `optical-flow-filter` library separately.

Its location can be specified through:

```bash
-DFLOWFILTER_ROOT=/absolute/path/to/optical-flow-filter
```

## 2. Build

Configure CUDA:

```bash
export CUDA_HOME=/usr/local/cuda-12.6
export PATH="$CUDA_HOME/bin:$PATH"
export LD_LIBRARY_PATH="$CUDA_HOME/lib64:${LD_LIBRARY_PATH:-}"
export CUDACXX="$CUDA_HOME/bin/nvcc"

source /opt/ros/jazzy/setup.bash
```

From the repository root, create a ROS2 workspace:

```bash
REPO="$(pwd)"

mkdir -p ~/rt_of_jazzy_ws/src

for pkg in rt_of_event_msgs davis_event_adapter rt_of_ros2; do
  ln -s "$REPO/ros2/$pkg" ~/rt_of_jazzy_ws/src/
done
```

Build the packages:

```bash
cd ~/rt_of_jazzy_ws

colcon build --symlink-install \
  --packages-select rt_of_event_msgs davis_event_adapter rt_of_ros2 \
  --cmake-args \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_CUDA_COMPILER="$CUDA_HOME/bin/nvcc" \
  -DCUDAToolkit_ROOT="$CUDA_HOME" \
  -DFLOWFILTER_ROOT=/absolute/path/to/optical-flow-filter \
  -DENABLE_HDF5=ON \
  -DENABLE_EVK4=ON
```

Replace `FLOWFILTER_ROOT` with the actual library location.

Optional build features:

| CMake option | Description |
|---|---|
| `ENABLE_HDF5` | Native DSEC HDF5 replay |
| `ENABLE_EVK4` | Prophesee EVK4 event-packet support |

Set either option to `OFF` when the corresponding feature
and dependencies are not required.

Source the environment in each new terminal:

```bash
source /opt/ros/jazzy/setup.bash
source ~/rt_of_jazzy_ws/install/setup.bash
```

## 3. Prophesee EVK4 HD Live

Connect the camera and ensure that the current user has USB
device access.

Start the complete pipeline:

```bash
ros2 launch rt_of_ros2 evk4_live.launch.py \
  accumulation_window_ms:=13 \
  enable_visualization:=true \
  visualization_fps:=30.0 \
  visualization_scale:=0.5
```

In another terminal:

```bash
ros2 run rqt_image_view rqt_image_view
```

Select `/optical_flow_visualization`.

The integrated C++ visualization does not require the Python
visualization script.

### Launch parameters

| Parameter | Default | Description |
|---|---:|---|
| `accumulation_window_ms` | 15 | Event accumulation window |
| `input_topic` | `/event_camera/events` | Input event packets |
| `enable_visualization` | false | Enable integrated visualization |
| `visualization_fps` | 30.0 | Target visualization frequency |
| `visualization_scale` | 0.5 | Visualization resolution scale |

The optical flow computation retains the original camera
resolution regardless of the visualization scale.

### Output topics

| Topic | Encoding |
|---|---|
| `/edge_image` | mono8 |
| `/denoised_filled_edge_image` | mono8 |
| `/distance_surface_original` | mono8 |
| `/optical_flow` | 32FC2 |
| `/optical_flow_visualization` | bgr8 |

Full-resolution optical flow messages are generated when a
subscriber is connected. Visualization is also subscriber-aware.

The performance monitor reports processing rates and execution
times for the pipeline stages.

- [EVK4 HD live demonstration](../docs/ROS2_Prophesee_EVK4HD.mp4)
- [Experimental results](../docs/ROS2_MIGRATION_REPORT.md)

## 4. DSEC Dataset Replay

Download event data from the official
[DSEC dataset website](https://dsec.ifi.uzh.ch/).

Expected dataset structure:

```text
interlaken_00_b/
└── events/
    └── left/
        ├── events.h5
        └── rectify_map.h5
```

Build with `ENABLE_HDF5=ON`, then run:

```bash
ros2 launch rt_of_ros2 dsec_replay.launch.py \
  input_file:=/path/to/events.h5
```

### Optional rectification

```bash
ros2 launch rt_of_ros2 dsec_replay.launch.py \
  input_file:=/path/to/events.h5 \
  calibration_file:=/path/to/rectify_map.h5
```

### Replay parameters

| Parameter | Default |
|---|---|
| `input_file` | Required |
| `calibration_file` | Empty |
| `accumulation_window_ms` | 25 |
| `replay_rate` | 1.0 |
| `max_duration_sec` | 0.0 (complete sequence) |

The optimized replay architecture reads and accumulates events
directly from HDF5. The alternative EventArray-based architecture
is available through `dsec_replay_eventarray.launch.py`.

Use the visualization procedure in Section 7.

[DSEC demonstration video](../docs/DSEC_25ms_ROS2_demo.mp4)

## 5. Checkerboard ROS2 Bag Replay

Start the pipeline:

```bash
ros2 launch rt_of_ros2 full_pipeline.launch.py
```

In another terminal:

```bash
ros2 bag play /path/to/checkerboard_ros2 --rate 1.0
```

The converted ROS2 bag is not included in the repository.

Use the visualization procedure in Section 7.

## 6. DAVIS240C Live

Run the following commands in separate terminals:

```bash
ros2 launch libcaer_driver driver_node.launch.py device_type:=davis
```

```bash
ros2 run davis_event_adapter davis_event_adapter_node
```

```bash
ros2 launch rt_of_ros2 full_pipeline.launch.py
```

Use the visualization procedure below.

## 7. Python Visualization

For checkerboard, DSEC and DAVIS input, start the visualization
script from the repository root:

```bash
python3 ros2/tools/visualize_optical_flow.py
```

In another terminal:

```bash
ros2 run rqt_image_view rqt_image_view
```

Select `/optical_flow_visualization`.

Color represents optical flow direction, while brightness
represents motion magnitude.

For diagnostic purposes, the raw output frequency can be
monitored with:

```bash
ros2 topic hz /optical_flow
```

This additional subscriber may affect runtime performance.

## 8. Documentation

- [Project overview](../README.md)
- [Architecture and experimental results](../docs/ROS2_MIGRATION_REPORT.md)
- [Standalone implementation](https://github.com/heudiasyc/rt_of_low_high_res_event_cameras/tree/standalone)
- [Original ROS1 implementation](https://github.com/heudiasyc/rt_of_low_high_res_event_cameras/tree/master)
