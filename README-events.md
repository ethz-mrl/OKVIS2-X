# Event-based SLAM in OKVIS2-X (AERO-VIS)

This document covers everything specific to **event cameras**. For the rest of OKVIS2-X — the
estimator, submapping, dataset format, output files — see the main
[README](README.md); only the deltas are described here.

[**AERO-VIS** (*Asynchronous Event-based Real-time Onboard Visual-Inertial SLAM*)](https://ethz-mrl.github.io/AERO-VIS/) is the
event-camera front end of OKVIS2-X. Event cameras can be used on their own (event-inertial SLAM),
together with frame cameras, and together with LiDAR submapping.

---

## Table of contents

1. [How it works](#how-it-works)
2. [Building](#building)
4. [Configuration](#configuration)
3. [Running](#running)
   * [Dataset playback (`okvis2x_app_synchronous`)](#dataset-playback-okvis2x_app_synchronous)
   * [Real time, standalone (`aero_vis_app`)](#real-time-standalone-aero_vis_app)
   * [Real time, ROS 2 (`aero_vis_node`)](#real-time-ros-2-aero_vis_node)
4. [Dataset layout](#dataset-layout)
   * [Preparing a dataset for real-time replay](#preparing-a-dataset-for-real-time-replay)
5. [What is and is not supported](#what-is-and-is-not-supported)
6. [Hardware setup and time synchronisation](#hardware-setup-and-time-synchronisation)
7. [Troubleshooting](#troubleshooting)

---

## How it works

Events are never turned into images that the normal pipeline consumes. Instead:

1. A source — `okvis::EventStreamer` (live cameras / `.raw` playback) or `okvis::XDatasetReader`
   (recorded datasets) — pushes raw events straight into a **shared time surface generator**
   (`superevent::TSGenerator`), obtained from the estimator via
   `ThreadedSlam::getTsGeneratorRef()`. No event ever travels through a ROS topic or a copy of the
   frame buffers.
2. The generator maintains a **multi-channel time surface** (MCTS) per camera. The event stream is
   *sliced* at a fixed rate (`camera_parameters.event_slicing_frequency`); each slice plays the role
   that one image frame plays in the frame-based pipeline.
3. On every slice the front end runs **SuperEvent**, a learned detector + descriptor, in a single
   batched inference over all event cameras
   (`Frontend::detectAndDescribeEventStreamBatched`). It returns keypoints and dense descriptors —
   256-D float, or 64-D `int8` when built with SuperLitE (TensorRT).
4. From there on the estimator is unchanged: the same matching, keyframing, IMU pre-integration,
   marginalisation and loop closure code runs, only with SuperEvent descriptors and a **cosine**
   distance instead of BRISK descriptors and a Hamming distance.
5. Place recognition uses a **second DBoW2 database** built on SuperEvent descriptors
   (`DBoW2::FSuperEvent`). Rigs that mix frame and event cameras keep both databases and merge the
   query results.

Frames and events are distinguished per camera by `Frame::FrameType` (`Image` vs. `Events`), which
is derived from `camera_type: event` in the configuration.

---

## Building

Event support is **off by default** and can be enabled with the cmake flag `-DBUILD_EVENT_SUPPORT=ON`.
It adds the
[`superevent-runtime`](external/superevent-runtime) submodule, so make sure submodules are
initialised before the cmake step:

```bash
git submodule update --init --recursive
```

### Dependencies

| Dependency | Required for | CMake flag |
|---|---|---|
| **LibTorch 2.8.0** | SuperEvent inference. Mandatory — event detection is learned. | `-DUSE_NN=ON` |
| **CUDA GPU** | Realistic throughput. CPU inference works but is far too slow for real time. | `-DUSE_GPU=ON` |
| **TensorRT 10.11** | *SuperLitE*: quantised `int8` inference, by far the fastest path. | `-DUSE_SUPERLITE=ON` |
| **OpenEB (SoA fork)** | Live Prophesee cameras **and** `.raw` recordings. See [yannickBurkhardt/openeb-soa](https://github.com/yannickBurkhardt/openeb-soa). | `-DHAVE_OPENEB=ON` |
| **H5CPP** | `.h5` / `.hdf5` event sequences. | `-DHAVE_H5CPP=ON` |

`.csv` / `.txt` event sequences need no optional dependency.

### Presets

```bash
cmake --preset event          # full: GPU + SuperLitE + OpenEB + HDF5
cmake --build --preset event
```

| Preset | What it gives you |
|---|---|
| `event` | The recommended configuration: `USE_GPU`, `USE_SUPERLITE`, `HAVE_OPENEB`, `HAVE_H5CPP`. |
| `event-minimal` | No GPU, no TensorRT, no OpenEB, no HDF5 — CPU-only, `.csv` input. Useful to check that things compile; **too slow for real use**, and it cannot run most of the shipped configs (see [resolution constraints](#resolution-constraints)). |
| `event-ros2` | `event` plus `-DBUILD_ROS2=ON`, required for `aero_vis_node`. |

### Docker

`docker/Dockerfile.dev` builds the whole event stack, so none of the dependencies above have to be
installed by hand:

```bash
docker compose -f docker/compose.dev.yaml up okvis2-x-dev-event-gpu
```

| Build arg | Default | Meaning |
|---|---|---|
| `EVENT_BASE` | `dev-full` | Which stage the event layer sits on. `dev-full` carries ROS 2 and realsense, needed for `aero_vis_node`; `dev-torch` is lean and enough for `aero_vis_app`. |
| `BUILD_JOBS` | `8` | Parallelism of the from-source builds. Budget ~2 GB of RAM per job — an unbounded `--parallel` exhausts a 32 GB machine on librealsense. |
| `BASE_IMAGE` | CUDA 12.8.1 / Ubuntu 24.04 | See the driver note below. |

Two throwaway stages, `openeb-builder` and `h5cpp-builder`, compile the OpenEB SoA fork and
[ess-dmsc/h5cpp](https://github.com/ess-dmsc/h5cpp); only their install trees (`/opt/openeb`,
`/opt/h5cpp`) are carried into `dev-event`, which adds TensorRT on top. Keeping them off
`/usr/local` also means the build fails if a dependency is ever found by accident rather than
declared.

**The host driver has to support the base image's CUDA version.** `nvidia-smi` prints the maximum it
supports; CUDA 12.8 needs driver ≥ 570. A mismatch shows up as
`Error 804: forward compatibility was attempted on non supported HW`, and cannot be worked around
from inside the container — either update the driver or lower `BASE_IMAGE` (note that CUDA 12.4
images are Ubuntu 22.04 / Python 3.10, so the hardcoded `python3.12` paths and the `cu128` wheel
index need changing with it).

Nothing is copied from the build context, so the `docker/` directory on its own is enough to rebuild
on another machine.

### Interactions with other options

* `-DBUILD_EVENT_SUPPORT=ON` requires `-DUSE_NN=ON`.
* `-DUSE_COLIDMAP` is **forced off**: mesh colouring has no colour source on an event rig.
* Without `-DUSE_GPU=ON`, SuperLitE is disabled automatically.
* `-DSUPEREVENT_TIMING=OKVIS` routes the runtime's internal timers into the OKVIS timing output;
  leave it off for performance measurements.

### SuperEvent model files

The network is loaded from `external/superevent-runtime/model_zoo/`, resolved relative to the
*source* tree (not the install prefix):

* **Without SuperLitE**: `model_zoo/torch/superevent_d256_fp32.pt`, shipped in the submodule.
* **With SuperLitE**: a TensorRT engine `model_zoo/trt/superevent_<H>x<W>_d64_quant.trt`. Engines
  are machine-specific and must be generated once:

  ```bash
  cd external/superevent-runtime/model_zoo/trt
  bash create_trt_models.sh
  ```

  If no engine matching your exact resolution exists, a dynamic-shape engine is used with a warning
  and a performance penalty.

### DBoW2 vocabularies

Two pre-trained SuperEvent vocabularies live in [`resources/`](resources/) and are copied next to
the executables at build time:

| File | Used when |
|---|---|
| `se_fp32_small_voc.yml.gz` | float (256-D) descriptors, i.e. built **without** SuperLitE |
| `se_int8_small_voc.yml.gz` | `int8` (64-D) descriptors, i.e. built **with** SuperLitE |

The right one is picked automatically from the compile-time descriptor type. A missing file is only
a warning at startup but will fail later when loop closures are enabled.

---

## Configuration

Please check our [Wiki](../../wiki/OKVIS2‐X-config) for a full documentation of all okvis config parameters.
In the following, we introduce the most relevant settings for event processing.

### Key parameters

| Parameter | Meaning |
|---|---|
| `camera_type: event` | Marks the camera as an event camera. There is no `cam<i>/data.csv` for it; the events come from `cam<i>/data.{raw,h5,csv}` or from a live camera. |
| `event_slicing_frequency` | How often the event stream is cut into slices. One slice ≈ one frame. Higher means lower latency and more keypoint-detection work per second. For real-time processing, this must be tuned depending on the event stream resolution and compute device. |
| `superevent.detection_threshold` | Threshold on the detector heatmap. Typical range 0.01–0.05. |
| `superevent.matching_threshold` | Maximum cosine distance for a descriptor match (~0.25). |
| `superevent.max_num_keypoints` | Cap per camera per slice. Start with ~500 for real time, ~2000 for offline accuracy. |
| `do_outlier_rejection.ransac` / `.reprojection` | Both default to `true`. For events, we usually deactivate `.ransac`. For real-time processing on compute-restricted devices, e.g., Jetson Orin, consider also deactivating `.reprojection` but that might impact accuracy. |

### Downsampling

`downsample_event_stream_resolution_to: [W, H]` reduces the resolution SuperEvent runs at, which is
usually the single most effective real-time knob. When it is set:

* `image_dimension` keeps the **sensor** resolution and `[W, H]` becomes the *processing*
  resolution;
* `focal_length` and `principal_point` are rescaled automatically, so **keep the calibration at
  full sensor resolution** in the config;
* upsampling is rejected, and downsampling is only allowed on event cameras;
* all event cameras in one rig must use the **same** downsampling.

How the reduction happens depends on the source:

| Source | Mechanism |
|---|---|
| Live Prophesee camera | Hardware ROI (`I_ROI`) — events outside the sampling grid are never transmitted. |
| `.csv` / `.h5` dataset | The loader drops events outside the grid while reading. |
| **`.raw` recording** | **Not supported.** The raw loader cannot mask, and warns. Pre-process instead: convert to `.h5`, or decimate at conversion time with [evt2-dataset-converter](https://github.com/yannickBurkhardt/evt2-dataset-converter). |

### Resolution constraints

The processing resolution must be **evenly divisible by the network's input divisor**, or
construction throws:

| Build | Divisor | Example valid resolutions |
|---|---|---|
| With SuperLitE (`int8`) | **8** | 240×176, 320×240, 424×240, 640×480, 1280×720 |
| Without SuperLitE (`fp32`) | **40** | 240×160, 320×240, 400×240, 640×480, 1280×720 |

Practical consequence: the 424×240 real-time configs (`prophesee_evk4.yaml`, `tumvieA_rt.yaml`,
`tumvieB_rt.yaml`) and `rpg_stereo_rt.yaml` (240×176) **require a SuperLitE build**. They will throw
at startup under the `event-minimal` preset.

### Event buffer size (`OPENEB_MAX_RESERVATION_SIZE`)

For live streaming with event cameras and `.raw` processing: Every event buffer (`Metavision::EventsSoA`) reserves room for a fixed number of events up front,
read once at startup from `OPENEB_MAX_RESERVATION_SIZE`. Our OpenEB fork defaults it to
**50,000,000**.  
The reservation size needs to be larger than `peak event rate / event_slicing_frequency` to avoid vector reallocation and copying which can fail real-time processing.  
However, on a memory-limited device such as a Jetson Orin, it might need to be reduced as far as
your event rate allows. In our drone experiments, we used:

```bash
export OPENEB_MAX_RESERVATION_SIZE=1000000
```

---

## Running

### Dataset playback (`okvis2x_app_synchronous`)

Recorded event datasets go through the normal synchronous app. The mapping config is now optional
and is detected by its `.yaml` extension:

```bash
# Event-inertial only
./okvis2x_app_synchronous ../config/events/tumvieA.yaml /path/to/dataset/ /path/to/output/

# Event-inertial + LiDAR submapping (needs the se2 config)
./okvis2x_app_synchronous ../config/events/vector_large/okvis2x-event-lidar.yaml \
                          ../config/events/vector_large/se2-lidar.yaml \
                          /path/to/vector/sequence/ /path/to/output/
```

Events are read by `XDatasetReader`, which slices them at `event_slicing_frequency` and streams all
other modalities (IMU, LiDAR, GNSS, and frames of any frame cameras) interleaved in timestamp order.
Frames of synchronised frame cameras that fall inside a slice interval are delivered together with
that slice.

### Real time, standalone (`aero_vis_app`)

Built only with `-DBUILD_EVENT_SUPPORT=ON -DHAVE_OPENEB=ON`. This is the low-latency path: events
are pulled from the cameras and handed to the generator by `okvis::EventStreamer`, with no dataset
reader in between.

```bash
# Live stereo rig, by camera serial number
./aero_vis_app ../config/events/aero-vis/prophesee_evk4.yaml 00051953 00051954

# ... and record the session while running
./aero_vis_app ../config/events/aero-vis/prophesee_evk4.yaml 00051953 00051954 -r

# Replay a recording: one .raw per camera, IMU csv last
./aero_vis_app ../config/events/aero-vis/tumvieA_rt.yaml /data/cam0/data.raw /data/cam1/data.raw /data/imu0/data.csv

# Replay a dataset directory (expanded to cam0/data.raw, cam1/data.raw, imu0/data.csv)
./aero_vis_app ../config/events/aero-vis/tumvieA_rt.yaml /data/
```

* **Output** goes to `<executable-dir>/../aero-vis_output/<YYYY-MM-DD_HH-MM-SS>/`, containing
  `okvis2-log.txt` (stdout and stderr are redirected there), the trajectory CSVs, a copy of the
  config as `config.txt`, and a per-slice processing-frequency CSV.
* `-r` additionally records the raw event streams and, with a locally read IMU,
  `recording_imu.csv`, into `<output>/recording/`. Recording only makes sense with live cameras.
* `Ctrl+C` shuts down cleanly and still writes the final (loop-closed) trajectory.

### Real time, ROS 2 (`aero_vis_node`)

The ROS 2 counterpart of `aero_vis_app`, built with the `event-ros2` preset. The event cameras are
still driven **locally** by `EventStreamer` — the time surfaces reach the front end through the
shared `TSGenerator` and never pass through a topic — while every other sensor is subscribed from
ROS.

```bash
# Live stereo EVK4 rig
ros2 launch okvis aero_vis_node.launch.xml \
    config_filename:=<path-to>/config/events/aero-vis/prophesee_evk4.yaml \
    event_sources:="00051953 00051954"

# Replay: one .raw per camera with the IMU csv last, or a single dataset directory
ros2 launch okvis aero_vis_node.launch.xml config_filename:=<path-to>/okvis2.yaml \
    event_sources:="/data/cam0/data.raw /data/cam1/data.raw /data/imu0/data.csv"
```

| Parameter | Meaning |
|---|---|
| `event_sources` | The positional sources of `aero_vis_app`, space-separated: serial numbers, one `.raw` per camera (optionally followed by an IMU csv), or one dataset directory. Serial numbers and paths cannot be mixed. |
| `event_recording_dir` | Record a live session here — the `-r` flag of `aero_vis_app`. |
| `imu_source` | `local` (default): IMU read by `EventStreamer`, hardware-synced through the trigger input. `ros`: subscribed as `sensor_msgs/Imu` instead — convenient, but it gives up the sub-millisecond event/IMU sync. |
| `ros_to_event_offset` | `t_ros - t_event` [s], see *Clocks* below. Unset by default. |
| `imu_rate`, `trigger_long_pulse_threshold_us` | IMU sync settings; `imu_rate` (default 800 Hz) sets `SyncParams::imuHalfPeriodSec`. |
| `event_bias_diff_on`, `event_bias_diff_off`, `event_max_rate_erc` | Live-camera biases and event-rate cap, defaults tuned for the EVK4. |

**Topics.** Subscribed: `imu0` (only with `imu_source:=ros`), `lidar` (`sensor_msgs/PointCloud2`,
only with `enable_submapping`), and `gps` — `sensor_msgs/NavSatFix` for a geodetic `gps.type`,
`geometry_msgs/PoseWithCovarianceStamped` for `cartesian`. Published: the standard
`okvis::Publisher` fan-out (odometry, path, tf, pose graph, submap meshes). There is no depth
topic — submapping is fed from LiDAR only, so `enable_submapping: true` needs a `lidar` section.

**Clocks.** The estimator runs on the *event* clock while ROS messages carry ROS stamps. For a
**live** rig the node latches `t_ros - t_event` on the first time surface and applies it at both
ends, so everything it publishes lines up with the rest of the system in RViz; IMU arriving before
that anchor is buffered, LiDAR and GNSS are dropped. For **`.raw` playback** the offset stays at
zero, which is only right if the recorder wrote `t_offset_us` into the RAW header — otherwise the
node warns, and you should pass `ros_to_event_offset` yourself. It deliberately does not anchor to
`now()` there, since a bag replayed alongside the recording carries the original capture stamps.
The trajectory CSV is never shifted: it stays on the event clock, like `aero_vis_app`'s.

---

## Dataset layout

The extended EuRoC layout of the main README applies, with the event cameras replacing their
`data.csv` + image folder by a single event file:

```
sequence/
├── cam0/
│   └── data.raw            # or data.h5 / data.hdf5 / data.csv / data.txt
├── cam1/
│   └── data.raw
├── imu0/
│   └── data.csv
└── lidar0/                 # optional
    └── data.csv
```

Extensions are probed in the order `.raw`, `.hdf5`/`.h5`, `.csv`/`.txt`. Rules:

* **`.raw`** (Prophesee) is only supported as a **synchronised stereo pair**: exactly two `.raw`
  files, read as one unit by a master/slave loader pair. Any other count is rejected. Requires
  OpenEB.
* **`.h5`** requires H5CPP; **`.csv`** always works.
* Encodings may differ between cameras, subject to the `.raw` pairing rule above.
* A camera with `slam_use: none` is not read at all.
* `camera_parameters.sync_cameras` must list every **frame** camera used for SLAM. Event cameras may
  be listed too and are simply ignored there — they are synchronised through the event slices
  instead of the frame sync buffer.

### Preparing a dataset for real-time replay

[**evt2-dataset-converter**](https://github.com/yannickBurkhardt/evt2-dataset-converter) converts
MVSEC, VECtor, TUM-VIE and RPG DAVIS sequences into Prophesee EVT2 `.raw`, so they replay through
the Metavision SDK as if they came from a live camera — which is what `aero_vis_app` and
`aero_vis_node` need. It emits exactly the layout above (`cam0/data.raw`, `cam1/data.raw`,
`imu0/data.csv`):

```bash
./convert_tumvie.sh <tumvie_dir> <out_dir> [WxH]   # also convert_mvsec / _vector / _rpg
```

Two things it takes care of that would otherwise bite:

* **Clocks.** Event times are written absolutely, with `% t_offset_us` in the `.raw` header, and
  `imu0/data.csv` is on the same absolute microsecond clock — convention 2 of
  [Hardware setup and time synchronisation](#hardware-setup-and-time-synchronisation), so the app
  will not hang waiting for events.
* **Downsampling.** The optional `WxH` decimates and crops at conversion time, which is the
  pre-processing that `.raw` playback otherwise cannot do (see [Downsampling](#downsampling)).
  Coordinates are *not* remapped and the header keeps the native sensor geometry, so the config
  still carries the full sensor resolution in `image_dimension` with
  `downsample_event_stream_resolution_to: [W, H]` set to the same `WxH` you converted with. This emulates an event stream with deactivated rows and columns which is what we practically do for efficient downsampling.

---

## What is and is not supported

### Supported

* **Stereo event-inertial SLAM**, with loop closures and full-graph optimisation.
* **Event + LiDAR** with volumetric submapping (`enable_submapping: true` plus a `lidar` section). WARNING: This is rarely tested, use with caution and open an issue if you encounter problems.
* **Mixed rigs** with both event and frame cameras: BRISK runs on the frame cameras, SuperEvent on
  the event cameras, and place recognition queries both DBoW2 databases.
* **Live streaming** from Prophesee cameras (hardware-synchronised stereo, hardware ROI
  downsampling, bias and event-rate-controller settings), with optional recording.
* **Playback** of `.raw`, `.h5` and `.csv` recordings.
* **ROS 2** via `aero_vis_node`, with ROS-side IMU, LiDAR and GNSS.
* **Event stream downsampling** with automatic intrinsics adjustment (live cameras, `.csv`, `.h5`).

### Not supported

| | Why |
|---|---|
| **Mono or more than two event cameras** | The SuperEvent batch size is fixed at 2, and the shipped ONNX/TensorRT engines are exported for batch size 2. |
| **Per-camera downsampling** | All event cameras in a rig must share one resolution; this is asserted at config parse time. |
| **`.raw` + downsampling** | The raw loader cannot mask out-of-grid events. Only a warning is emitted; [pre-process the recording](#preparing-a-dataset-for-real-time-replay) instead. |
| **Upsampling** | Asserted against. |
| **Downsampling on frame cameras** | `downsample_event_stream_resolution_to` is rejected on non-event cameras. |
| **`.raw` mono / mixed with other encodings** | `.raw` is only read as a synchronised stereo pair. |
| **Depth images on an event rig** | `aero_vis_node` deliberately subscribes no depth; submapping is fed from LiDAR only. |
| **Mesh colouring / FindAnything (`USE_COLIDMAP`)** | Forced off — there is no colour image on an event rig. |
| **The CNN dynamic-content filter (`use_cnn`)** | Operates on intensity images; it does nothing for event frames. |
| **`okvis_app_synchronous`** | Event support was deliberately removed; use `okvis2x_app_synchronous`. |
| **Multi-session SLAM with event components** | Not supported — untested and currently not safe. |
| **CPU-only real time** | Possible to build (`event-minimal`), but nowhere near real time, and incompatible with the 424×240 / 240×176 configs. |

---

## Hardware setup and time synchronisation

For a live rig, `EventStreamer` synchronises the IMU to the cameras **in hardware**:

* One camera is the **master** and drives the other over the sync cable; the Metavision
  `SyncedCameraStreamsSlicer` hands out one slice per camera.
* The IMU raises the cameras' **external trigger** input on every reading. `EventStreamer` pairs
  each trigger with the corresponding IMU packet, so IMU measurements carry *camera* timestamps.
* A periodic **long pulse** (~1 s) lets the two clocks be aligned initially and re-aligned if a
  trigger or a reading is missed.
* `SyncParams::imuHalfPeriodSec` (from `imu_rate`, default 800 Hz) and
  `triggerLongPulseThresholdUs` (default 15 µs) describe that pulse train. The IMU is read from
  `/dev/ttyACM0` at 921600 baud.
* We use the integrated IMU of a [DFRobot CurieNano](https://www.dfrobot.com/product-1537.html)
  (same components as Genuino 101) to provide triggers via Pin D3 and IMU measurements via USB
  with the following code:
  <details>
    <summary>stream_imu.ino (click to expand)</summary>

    ```
    #include <CurieIMU.h>

    static unsigned long microsPerReading, microsPrevious, microsPerLongPulse, microsLongPulsePrevious;
    static int pulse_width_us{10};
    static int long_pulse_width_us{20};
    float long_pulse_rate{1.0};
    unsigned int syncPin = 3;

    // IMU config
    float rate{800.0};
    float acc_range{16}; // g
    float gyr_range{2000};  // deg/s

    #pragma pack(push, 1)
    struct ImuMeasurement {
      uint8_t long_pulse;
      uint32_t t;
      int16_t g[3];
      int16_t a[3];
    };
    #pragma pack(pop)

    ImuMeasurement imu_packet;

    void setup() {
      Serial.begin(9600);  // baud rate is ignored
      pinMode(syncPin, OUTPUT);

      while (!Serial) {
        ; // Wait for host to open port
      }
      digitalWrite(LED_BUILTIN, HIGH);

      // start the IMU and filter
      CurieIMU.begin();
      CurieIMU.setGyroRate(rate);
      CurieIMU.setAccelerometerRate(rate);

      // Set the accelerometer range
      CurieIMU.setAccelerometerRange(acc_range);
      // Set the gyroscope range
      CurieIMU.setGyroRange(gyr_range);

      // Widest bandwidth = minimum latency
      CurieIMU.setAccelDLPFMode(0);
      CurieIMU.setGyroDLPFMode(0);

      // initialize variables to pace updates to correct rate
      microsPerReading = 1000000.0 / rate;
      microsPerLongPulse = 1000000.0 / long_pulse_rate;
      microsPrevious = micros();
      microsLongPulsePrevious = micros();
    }

    void loop() {
      // float aix, aiy, aiz;
      // float gix, giy, giz;
      unsigned long microsNow;

      // check if it's time to read data and update the filter
      microsNow = micros();
      if (microsNow - microsPrevious >= microsPerReading) {

        // read raw data from CurieIMU
        imu_packet.t = microsNow;
        int ax, ay, az;
        int gx, gy, gz;

        CurieIMU.readMotionSensor(ax, ay, az, gx, gy, gz);

        imu_packet.a[0] = static_cast<int16_t>(ax);
        imu_packet.a[1] = static_cast<int16_t>(ay);
        imu_packet.a[2] = static_cast<int16_t>(az);

        imu_packet.g[0] = static_cast<int16_t>(gx);
        imu_packet.g[1] = static_cast<int16_t>(gy);
        imu_packet.g[2] = static_cast<int16_t>(gz);

        // Check for long pulse for sync stability
        imu_packet.long_pulse = microsNow - microsLongPulsePrevious >= microsPerLongPulse;

        // Send pulse to register trigger in event camera
        if (imu_packet.long_pulse) {
          digitalWrite(syncPin, HIGH);
          delayMicroseconds(long_pulse_width_us);
          digitalWrite(syncPin, LOW);
          microsLongPulsePrevious += microsPerLongPulse;
        } else {
          digitalWrite(syncPin, HIGH);
          delayMicroseconds(pulse_width_us);
          digitalWrite(syncPin, LOW);
        }

        // Write packet
        sendPacket();

        // increment previous time, so we keep proper pace
        microsPrevious += microsPerReading;
      }
    }

    inline void sendPacket() {
      // Use first 7 bits of boolean as header
      imu_packet.long_pulse = 0xA4 | (imu_packet.long_pulse & 0x01);

      Serial.write((uint8_t*)&imu_packet, sizeof(imu_packet));
    }
    ```

  </details>

For **playback**, the IMU comes from a CSV instead, and the two clock conventions that work are:

1. IMU timestamps **relative to the start of the event recording** (both streams start near zero);
2. IMU timestamps on an **absolute clock**, with the RAW header carrying a `t_offset_us` field that
   bridges the two.

With neither, the app will wait forever for events that are "late" relative to the IMU clock. The
CSV's delimiter, header lines and timestamp unit are auto-detected.

---

## Troubleshooting

**Hangs at "Waiting for events to process" / never starts.** The IMU CSV and the event recording are
on incompatible clocks — see above. Either re-timestamp the IMU relative to the recording start, or
make sure the RAW header carries `t_offset_us`.

**`Given MCTS shape [...] is not evenly divisible by ...`.** The processing resolution violates the
[divisor constraint](#resolution-constraints). Either pick a compatible
`downsample_event_stream_resolution_to`, or build with SuperLitE (divisor 8 instead of 40).

**`Upsampling is not supported`.** `downsample_event_stream_resolution_to` is larger than
`image_dimension` in at least one dimension.

**Warning about downsampling a `.raw` file.** Expected: the raw path cannot mask events, so results
will be wrong. [Pre-process the recording](#preparing-a-dataset-for-real-time-replay) or drop the
downsampling.

**TensorRT engine warning about dynamic shapes.** No static engine exists for your resolution; run
`create_trt_models.sh` for the resolution you actually use.

**Out of memory, or a much larger resident set than expected.** A high
[`OPENEB_MAX_RESERVATION_SIZE`](#event-buffer-size-openeb_max_reservation_size) costs hundreds of MB per buffer, with several live at once. Lower it to what your event rate actually needs.

**System delay at high event rates**. Too many events are received at the same
time. The event buffer filled before the slice period elapsed: raise
[`OPENEB_MAX_RESERVATION_SIZE`](#event-buffer-size-openeb_max_reservation_size) (watch the memory consumption).

**Very low processing rate.** In order of impact: enable `USE_GPU` and `USE_SUPERLITE`; lower the
processing resolution; lower `event_slicing_frequency`; lower `superevent.max_num_keypoints`; turn
off `output_parameters.display_matches` (visualising time surfaces is expensive and the apps warn
about it); make sure `OMP_NUM_THREADS` is set to 2.

**Not enough keypoints / no initialisation.** Lower `superevent.detection_threshold`, raise
`max_num_keypoints`, or reduce the downsampling. With a live camera also check `bias_diff_on` /
`bias_diff_off` and whether the event-rate controller (`event_max_rate_erc`) is clipping the stream.