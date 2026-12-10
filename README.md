# Real-Time Optical Flow for Vehicular Perception with Low- and High-Resolution Event Cameras — Standalone

![Original processing pipeline](https://vbrebion.github.io/resources/publication_teasers_github/rtef.svg)

This branch provides a standalone implementation of the method developed by Vincent Brebion, Julien Moreau and Franck Davoine at Heudiasyc. For the original ROS1 implementation and algorithm description, see the [master branch](https://github.com/heudiasyc/rt_of_low_high_res_event_cameras/tree/master).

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

The original four stages convert events to binary edges, filter edges,
construct the inverse exponential distance surface and compute optical
flow with FlowFilter GPU. In-process workers exchange frames through
bounded queues. The display and offline file writer consume the output.

## Build

The tested host is Ubuntu 24.04 with CUDA 12.6 and an NVIDIA GPU. Install a
C++17 compiler, CMake, OpenCV development libraries (core, imgproc, highgui,
video), HDF5 C++ development libraries and CUDA Toolkit. For EVK4, also
install OpenEB/Metavision SDK with the stream and camera plugin components.
ROS packages and ROS setup are not required by the source or CMake.
Build [Optical-flow-filter](https://github.com/jadarve/optical-flow-filter)
separately. Set the following variables to the corresponding install/build
locations on your machine, and choose the CUDA architecture for your GPU.

```bash
export FLOWFILTER_ROOT=/path/to/optical-flow-filter
export SDK_PREFIX=/path/to/metavision-sdk-prefix

cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DFLOWFILTER_ROOT="$FLOWFILTER_ROOT" \
  -DCMAKE_PREFIX_PATH="$SDK_PREFIX" -DCMAKE_CUDA_ARCHITECTURES=75
cmake --build build -j4
ctest --test-dir build --output-on-failure
```

Set `-DENABLE_METAVISION=OFF` for HDF5-only builds, or
`-DENABLE_HDF5=OFF` for camera-only builds. GPU tests require a visible
CUDA device. `FLOWFILTER_ROOT` should contain the headers under
`include/` and the GPU shared library under `build/lib/`.

## Run

Connect a supported EVK4 camera and allow your user to access it:

```bash
./build/rt_of_live 13
```

Use a [DSEC](https://dsec.ifi.uzh.ch/) `events.h5` recording for offline
replay. Set dimensions to the source sensor; the example uses the DSEC
640 × 480 format.

```bash
./build/rt_of_standalone /path/to/events.h5 13 --width=640 --height=480
./build/rt_of_standalone /path/to/events.h5 13 --width=640 --height=480 --headless --duration=2
```

Both programs open a color flow window by default. Press Q or Escape to
exit. Use `--headless` to process without a display and `--help` for all
options. Replay also accepts `--flow-dir` pointing to an existing directory
for timestamped Middlebury flow files.

## Layout and troubleshooting

- `src/` contains the SDK camera adapter, HDF5 replay, stage workers and pipeline.
- `include/` contains the frame, queue, accumulator and FlowFilter interfaces.
- `cuda/` implements edge filtering and distance-surface construction.
- `tests/` includes the queue, flow and stream regression.

If the live input fails, check USB device permissions and installed camera
plugins. If a compressed HDF5 file fails to open, install its filter
and point `HDF5_PLUGIN_PATH` at the plugin directory. Check `nvidia-smi`
and FlowFilter linkage if GPU initialization fails. See [LICENSE](LICENSE).
