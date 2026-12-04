# ROS2 Migration and Performance Evaluation

## 1. Overview

This work migrates the original real-time event-based optical flow
pipeline to ROS2 Jazzy while preserving its four-stage processing
architecture and GPU-based optical flow algorithm.

The original method was developed by Vincent Brebion,
Julien Moreau and Franck Davoine in:

*Real-Time Optical Flow for Vehicular Perception With Low-
and High-Resolution Event Cameras*, IEEE Transactions on
Intelligent Transportation Systems, 2022.

The migrated implementation extends the supported input sources
and introduces communication, memory management and visualization
optimizations.

### Development environment

| Component | Configuration |
|---|---|
| Operating system | Xubuntu 24.04 |
| ROS distribution | ROS2 Jazzy |
| CPU | Intel Core i9-9880H |
| GPU | NVIDIA Quadro RTX 5000, 16 GB |
| CUDA Toolkit | 12.6 |
| Build configuration | Release |

## 2. System Architecture

### 2.1 Processing pipeline

The original four processing stages are preserved:

```text
Event input
    |
    v
Events Accumulation
    |
    | /edge_image
    v
Denoising & Filling
    |
    | /denoised_filled_edge_image
    v
Distance Transform
    |
    | /distance_surface_original
    v
GPU Optical Flow
    |
    +--> /optical_flow
    |
    +--> Optional C++ visualization
```

The processing stages communicate through ROS2 image messages.

| Stage | ROS2 implementation |
|---|---|
| Events accumulation | Input-specific accumulation node |
| Denoising and filling | denoising_filling_node |
| Distance transform | distance_surface_original_node |
| Optical flow | optical_flow_gpu_node |

The optical flow module uses the external `optical-flow-filter`
GPU library. The distance transform supports the exponential
distance surface formulation used by the original method.

### 2.2 Input interfaces

| Input source | Processing interface |
|---|---|
| Checkerboard ROS2 bag | Custom EventArray messages |
| DAVIS240C | DAVIS event adapter |
| DSEC HDF5 | Direct HDF5 reading and accumulation |
| Prophesee EVK4 HD | EVT3 event-packet decoding and accumulation |

The input-specific modules generate a common binary edge image,
allowing the downstream processing stages to be reused.

### 2.3 ROS2 packages

- `rt_of_event_msgs`: custom Event and EventArray definitions.
- `davis_event_adapter`: DAVIS message adaptation.
- `rt_of_ros2`: processing nodes, CUDA modules and launch files.

## 3. Implementation and Optimization

### 3.1 ROS2 migration

The migration replaces ROS1 communication and build interfaces
with ROS2 publishers, subscribers, parameters, launch files and
ament-based build configuration.

CUDA and the external optical flow library are configured
through CMake.

The three ROS2 packages were successfully rebuilt and tested
in an independent workspace.

### 3.2 Optimized DSEC replay

The initial HDF5 replay architecture transmitted raw events
through ROS2 EventArray messages.

For high-density sequences, HDF5 reading and event accumulation
were integrated into `events_h5_edges_node` to reduce
serialization and communication overhead.

```text
HDF5 event file
    |
    v
Chunked event reading
    |
    v
Optional coordinate rectification
    |
    v
Direct binary edge accumulation
    |
    v
ROS2 image-processing pipeline
```

The implementation reads up to eight million events per chunk.
Only coordinates and timestamps are required for binary edge
generation.

Reusable components include:

- `event_accumulator.hpp`
- `rectification_h5.hpp`

HDF5 support can be disabled through `ENABLE_HDF5`.
A build with HDF5 replay disabled was successfully verified
on the development system.

### 3.3 EVK4 HD integration

The Prophesee EVK4 HD camera is supported through the Metavision
ROS2 driver and the `event_camera_codecs` library.

The `evk4_edges_node` decodes EVT3 packets, converts event
timestamps to nanoseconds and accumulates events into binary
edge images.

The downstream processing resolution is 1280 x 720.

The final live configuration uses:

| Parameter | Value |
|---|---|
| Accumulation window | 13 ms |
| Denoising threshold | 2 |
| Filling threshold | 3 |
| Distance surface | Exponential |
| Denoising and distance processing | GPU |
| Optical flow pyramid levels | 3 |
| Maximum flow parameter | 15 |
| Gamma | 500, 500, 500 |
| Smoothing iterations | 20, 20, 20 |

### 3.4 Communication and memory optimization

The initial ROS2 live implementation exhibited visible latency
and reduced throughput.

The following changes were introduced:

- Reduced image-topic queue depths to limit frame backlog.
- Evaluated queue depths to balance latency and throughput.
- Enabled multithreading in the Metavision driver.
- Reused optical flow and masking buffers.
- Removed redundant GPU synchronization.
- Used shared image access where applicable.
- Avoided constructing full-resolution raw optical flow
  messages when no subscriber is connected.

The final EVK4 configuration uses reliable image communication
with shallow queues. The optical flow subscriber uses a queue
depth of four.

### 3.5 Integrated C++ visualization

The original Python visualization subscribes to full-resolution
floating-point optical flow messages and converts them into
color-coded images.

At 1280 x 720, a two-channel float32 optical flow image contains
approximately 7.37 MB of pixel data.

To reduce communication and processing overhead, visualization
was integrated directly into the C++ optical flow node.

The visualization supports:

- Configurable target publication frequency.
- Configurable output resolution.
- Reusable image buffers.
- Subscriber-aware processing.
- Best-effort communication with queue depth one.

The validated configuration uses 640 x 360 visualization
images at approximately 30 FPS while retaining full-resolution
optical flow computation.

### 3.6 Performance monitoring

A reusable `PerformanceMonitor` records processing counts,
execution times, standard deviations and processing frequencies.

Statistics are reported at approximately five-second intervals.

The measured execution times are stage-local processing times.
They do not include all communication, queueing or sensor
acquisition delays.

For event accumulation, the reported processing time excludes
the accumulation window and event decoding before image
publication.

For optical flow, the reported time includes callback processing
and enabled visualization work.

## 4. Experimental Evaluation

### 4.1 Checkerboard dataset

The converted ROS2 bag was replayed at 1.0x speed with a
resolution of 1280 x 720.

| Metric | Result |
|---|---:|
| Subscriber-measured optical flow frequency | 57.56 FPS |
| Mean GPU processing time, five selected frames | 7.98 ms |

The GPU timing is based on a small consecutive sample rather
than the complete sequence.

### 4.2 DAVIS240C live validation

Live DAVIS240C events were processed successfully through
the DAVIS event adapter and the ROS2 pipeline.

The color-coded optical flow visualization distinguished
upward and downward hand movements.

This experiment provides qualitative functional validation.

See the [project overview](../README.md) for demonstration images.

### 4.3 DSEC accumulation window evaluation

The first 20 seconds of `interlaken_00_b` were processed at
640 x 480 using three accumulation windows.

Each experiment processed 538,654,788 events with no invalid
raw event coordinates.

| Accumulation window | 100 ms | 50 ms | 25 ms |
|---|---:|---:|---:|
| Theoretical frequency (Hz) | 10 | 20 | 40 |
| Edge image frequency (Hz) | 9.265 | 17.469 | 33.012 |
| Distance surface frequency (Hz) | 9.408 | 17.514 | 33.755 |
| Subscriber-measured flow frequency (Hz) | 7.370 | 12.015 | 14.688 |
| Flow frames published | 199 | 399 | 799 |

The 100 ms window produced thick and overlapping boundaries
in high-density scenes.

Reducing the window to 25 ms improved visual continuity
and boundary discrimination. Consequently, 25 ms was selected
as the default DSEC configuration.

These visual observations do not establish quantitative
optical flow accuracy.

### 4.4 Complete DSEC sequence

The complete `interlaken_00_b` sequence was processed without
event rectification.

| Metric | Result |
|---|---:|
| Resolution | 640 x 480 |
| Accumulation window | 25 ms |
| Configured replay rate | 1.0x |
| Processed events | 1,546,817,686 |
| Invalid raw coordinates | 0 |
| Edge images | 3,231 |
| Denoised and filled images | 3,231 |
| Distance surfaces | 3,231 |
| Optical flow frames | 3,231 |
| Events in final incomplete window | 278,709 |

Matching frame counts indicate that no frame-count loss
was observed between the processing stages in this experiment.

[Demonstration video](DSEC_25ms_ROS2_demo.mp4)

### 4.5 Optional event rectification

Two five-second DSEC experiments were conducted using a
25 ms accumulation window.

| Metric | Without rectification | With rectification |
|---|---:|---:|
| Optical flow frames | 199 | 199 |
| Events rejected by rectification | 0 | 11,680,837 |
| Final edge image nonzero pixels | 178,239 | 167,823 |
| Final distance surface nonzero pixels | 128,961 | 139,377 |

Both configurations generated optical flow successfully.

Rectification is disabled by default and can be enabled
through the `calibration_file` launch parameter.

### 4.6 EVK4 queue-depth evaluation

The EVK4 pipeline was evaluated with a 13 ms accumulation
window and a processing resolution of 1280 x 720.

| Configuration | Flow computation rate (FPS) |
|---|---:|
| Image queues: depth 1 | 61.6 |
| Image queues: depth 2 | 71.4 |
| Upstream depth 2, flow subscriber depth 3 | 74.2 |
| Upstream depth 2, flow subscriber depth 4 | 74.7 |

Increasing queue depth improved the observed throughput
under the tested live conditions.

The experiments used separate physical camera runs rather
than identical recorded event input. The results therefore
represent practical tuning observations, not a controlled
single-variable benchmark.

### 4.7 Visualization performance

| Configuration | Flow computation rate (FPS) |
|---|---:|
| Queue-depth optimized, without visualization | 74.7 |
| External Python visualization | 54.8 |
| Integrated C++ visualization | 74.7 |

The integrated visualization reduces the need to transmit
full-resolution floating-point optical flow images to a
separate visualization process.

The C++ configuration also avoids raw message construction
when no raw optical flow subscriber is connected.

Because the input and publication conditions differ between
runs, the results should not be interpreted as an isolated
measurement of visualization overhead.

### 4.8 Final EVK4 HD performance

The final configuration was evaluated with continuous physical
camera motion and integrated C++ visualization.

The startup interval was excluded, leaving approximately
55 seconds of stable measurements.

| Metric | Result |
|---|---:|
| Processing resolution | 1280 x 720 |
| Accumulation window | 13 ms |
| Theoretical accumulation frequency | 76.92 Hz |
| Average flow computation rate | 74.7 FPS |
| Minimum five-second flow rate | 73.24 FPS |
| Maximum five-second flow rate | 76.56 FPS |
| Mean flow processing time | 11.3 ms |
| Visualization resolution | 640 x 360 |
| Visualization publication rate | 29.9 FPS |
| Mean visualization processing time | 1.7 ms |

The original publication reports a high-resolution processing
frequency of approximately 77 Hz with a 13 ms accumulation
window.

The migrated implementation achieves a comparable computation
frequency under the reported experimental conditions.

The comparison is not a controlled hardware-equivalent
benchmark.

The flow rate represents completed optical flow computations.
No additional subscriber to the full-resolution raw flow
topic was connected during the final test.

The visualization rate represents image publications rather
than measured screen refresh frequency.

- [EVK4 live demonstration](ROS2_Prophesee_EVK4HD.mp4)
- [Raw performance log](benchmarks/EVK4_ROS2_13ms_performance.log)

## 5. Validation Summary and Limitations

| Capability | Validation |
|---|---|
| Independent ROS2 workspace build | Verified |
| Checkerboard ROS2 bag replay | Verified |
| DAVIS240C live processing | Verified |
| DSEC HDF5 replay | Verified |
| Optional event rectification | Verified |
| EVK4 HD live processing | Verified |
| Integrated C++ visualization | Verified |
| Ground-truth optical flow accuracy | Not yet evaluated |
| End-to-end latency | Not yet measured |
| Complete ROS1 feature equivalence | Not established |

The migration preserves the original processing architecture
and supports real-time optical flow computation with multiple
event-camera input sources.

The next research stages include polarity-aware processing,
alternative optical flow computation methods and quantitative
benchmark evaluation.

A separate standalone implementation is available on the
[standalone branch](https://github.com/heudiasyc/rt_of_low_high_res_event_cameras/tree/standalone).

## 6. Related Documentation

- [Project overview](../README.md)
- [Installation and usage](../ros2/README.md)
- [Original ROS1 implementation](https://github.com/heudiasyc/rt_of_low_high_res_event_cameras/tree/master)
