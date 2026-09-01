<div align="center">
<h1>OKVIS2-X: Open Keyframe-based Visual-Inertial SLAM Configurable with Dense Depth or LiDAR, and GNSS</h1>
<a href="https://ieeexplore.ieee.org/abstract/document/11196039?casa_token=CCIXQf90ensAAAAA:0lXDqeqgngNWTe0dEMIxEji3vIF2W97xq0vSeLxLBEfmC3YfDb6PSiFTQuxZ9NMGkh2saUTF"><img src="https://img.shields.io/badge/TRO-Paper-brightgreen?style=flat"></a>
<a href="https://arxiv.org/abs/2510.04612"><img src="https://img.shields.io/badge/arXiv-2510.04612-blue?style=flat"></a>
<a href="https://www.youtube.com/watch?v=K8oZvbI7I58"><img src="https://img.shields.io/badge/YouTube-red?style=flat"></a>
<a href="LICENSE"><img src="https://img.shields.io/badge/License-BSD3-yellow?style=flat"></a>
<br>
<strong>
<a href="https://srl.cit.tum.de/members/boche">Simon Boche<sup>*1</sup></a> &nbsp;&nbsp;
<a href="https://lastflowers.github.io">Jaehyung Jung<sup>*1</sup></a> &nbsp;&nbsp;
<a href="https://srl.cit.tum.de/members/barba">Sebastián Barbas Laina<sup>*1</sup></a> &nbsp;&nbsp;
<a href="https://mrl.ethz.ch/the-group/people/lab-members/stefan-leutenegger.html">Stefan Leutenegger<sup>2</sup></a>
<br>
<sup>*</sup> Equal contribution &nbsp;&nbsp;
<sup>1</sup> Technical University of Munich &nbsp;&nbsp;
<sup>2</sup> ETH Zurich
</strong>
</div>

<div align="center">
<h1>FindAnything: Open-Vocabulary and Object-Centric Mapping for Robot Exploration in Any Environment</h1>
<h2> 🏆 ICRA 2026 Best Paper Award in Robot Perception</h2>
<a href="https://arxiv.org/abs/2504.08603"><img src="https://img.shields.io/badge/arXiv-2504.08603-blue?style=flat"></a>
<a href="https://www.youtube.com/watch?v=ovmWyqGhA1o"><img src="https://img.shields.io/badge/YouTube-red?style=flat"></a>
<a href="LICENSE"><img src="https://img.shields.io/badge/License-BSD3-yellow?style=flat"></a>
<br>
<strong>
<a href="https://srl.cit.tum.de/members/barba">Sebastián Barbas Laina<sup>*1</sup></a> &nbsp;&nbsp;
<a href="https://srl.cit.tum.de/members/boche">Simon Boche<sup>*1</sup></a> &nbsp;&nbsp;
<a href="https://sotiris.papatheodorou.xyz/">Sotiris Papatheodorou<sup>*2</sup></a> &nbsp;&nbsp;
<a href="https://srl.cit.tum.de/members/schaefer">Simon Schaefer<sup>1</sup></a> &nbsp;&nbsp;
<a href="https://lastflowers.github.io">Jaehyung Jung<sup>1</sup></a> &nbsp;&nbsp;
<a href="https://helenol.com/research/">Helen Oleynikova<sup>3</sup></a> &nbsp;&nbsp;
<a href="https://mrl.ethz.ch/the-group/people/lab-members/stefan-leutenegger.html">Stefan Leutenegger<sup>3</sup></a>
<br>
<sup>*</sup> Equal contribution &nbsp;&nbsp;
<sup>1</sup> Technical University of Munich &nbsp;&nbsp;
<sup>2</sup> University of Patras &nbsp;&nbsp;
<sup>3</sup> ETH Zurich
</strong>
</div>

### Overview (OKVIS2-X)
OKVIS2-X is a multi-sensor SLAM system based on a factor graph, and is a non-trivial extension of the sparse, landmark-based [OKVIS2](https://github.com/ethz-mrl/okvis2). OKVIS2-X supports fusing multiple cameras and an IMU, with optional integration of a GNSS receiver and LiDAR or depth images (from a depth network or depth sensor). For map representation, OKVIS2-X uses submap-based volumetric occupancy to seamlessly support robot exploration and navigation.

<div align="center">
  <img src="resources/readme/okvis2x-showcase.gif" alt="Demo">
</div>

### Overview (FindAnything)
FindAnything is an open-world mapping framework that incorporates vision-language information into dense volumetric submaps. Thanks to the use of vision-language features, FindAnything combines pure geometric and open-vocabulary semantic information for a higher level of understanding. It proposes an efficient storage of open-vocabulary information through the aggregation of features at the object level. Pixelwise vision-language features are aggregated based on eSAM segments, which are in turn integrated into object-centric volumetric submaps, providing a mapping from open-vocabulary queries to 3D geometry that is scalable also in terms of memory usage.

<div align="center">
  <a href="https://www.youtube.com/watch?v=ovmWyqGhA1o">
    <img src="resources/readme/findanything-topfigure.png" alt="FindAnything Demo">
  </a>
</div>

---

### Related Papers
<details>
  <summary>Click to expand</summary>

  [1] [OKVIS2-X: Open Keyframe-based Visual-Inertial SLAM Configurable with Dense Depth or LiDAR, and GNSS (IEEE T-RO 2025 - Special Issue Visual SLAM)](https://arxiv.org/abs/2510.04612)

  [2] [FindAnything: Open-Vocabulary and Object-Centric Mapping for Robot Exploration in Any Environment (ICRA 2026)](https://arxiv.org/abs/2504.08603) 
  
  [3] [OKVIS2: Realtime Scalable Visual-Inertial SLAM with Loop Closure (arXiv 2022)](https://arxiv.org/abs/2202.09199)

  [4] [Tightly-coupled LiDAR-visual-inertial SLAM and large-scale volumetric occupancy mapping (ICRA 2024)](https://arxiv.org/abs/2403.02280)

  [5] [Uncertainty-Aware Visual-Inertial SLAM with Volumetric Occupancy Mapping (ICRA 2025)](https://arxiv.org/abs/2409.12051)

  [6] [Visual-Inertial SLAM with Tightly-Coupled Dropout-Tolerant GPS Fusion (IROS 2022)](https://arxiv.org/abs/2208.00709)

  [7] [Multi-Resolution 3D Mapping with Explicit Free Space Representation for Fast and Accurate Mobile Robot Motion Planning (RA-L 2021)](https://arxiv.org/abs/2010.07929)

  This is the implementation of [1]&[2]. It is further based on the work presented in [3-7].

  If you publish work that relates to this software, please cite at least [1] or [2].
</details>

```tex
@article{boche2025okvis2x,
  author={Boche, Simon and Jung, Jaehyung and Laina, Sebastián Barbas and Leutenegger, Stefan},
  journal={IEEE Transactions on Robotics}, 
  title={OKVIS2-X: Open Keyframe-Based Visual-Inertial SLAM Configurable With Dense Depth or LiDAR, and GNSS}, 
  year={2025},
  volume={41},
  number={},
  pages={6064-6083},
  doi={10.1109/TRO.2025.3619051}}

```

```tex
@article{laina2025findanything,
  title={FindAnything: Open-Vocabulary and Object-Centric Mapping for Robot Exploration in Any Environment},
  author={Laina, Sebasti{\'a}n Barbas and Boche, Simon and Papatheodorou, Sotiris and Schaefer, Simon and Jung, Jaehyung and Oleynikova, Helen and Leutenegger, Stefan},
  journal={arXiv preprint arXiv:2504.08603},
  year={2025}
}
```
---

### License ###

The 3-clause BSD license (see file LICENSE) applies.

--- 

### Overview
1. [Setup](#how-do-i-get-set-up)
1. [Building the project](#building-the-project-no-ros2)
1. [Running the apps](#running-the-synchronous-applications-for-dataset-processing)
1. [Supported Dataset Formats](#dataset-format)
1. [Configuration](#configuration)
1. [Output](#outputs-and-frames)
1. [ROS2](#building-the-project-with-ros2)
1. [Contact](#contribution-guidelines)

---

### How do I get set up? ###

You can build and run OKVIS2-X either natively or inside the provided Docker container.

#### Ubuntu (native) ####

OKVIS2-X and FindAnything have both been tested on Ubuntu 20.04, 22.04, and 24.04.

This is a pure cmake project.
You will need to install the following dependencies,

* CMake,

        sudo apt install cmake

  In Ubuntu 20.04, please upgrade your cmake &ge; 3.17 or checkout to v2.1.0 in `external/ceres-solver`.

* google-glog + gflags,

        sudo apt install libgoogle-glog-dev

* BLAS & LAPACK,

        sudo apt install libatlas-base-dev

* Eigen3,

        sudo apt install libeigen3-dev

* SuiteSparse and CXSparse,

        sudo apt install libsuitesparse-dev

* Boost,

        sudo apt install libboost-dev libboost-filesystem-dev

* OpenCV 2.4-4: follow the instructions on http://opencv.org/ or install
  via

        sudo apt install libopencv-dev

* GeographicLIB in **Ubuntu 20 and Ubuntu 22**

        sudo apt-get install libgeographic-dev
    
* GeographicLIB in **Ubuntu 24**

        sudo apt-get install libgeographiclib-dev

* PCL

        sudo apt-get install libpcl-dev
  
* LibTorch: If you want to run **FindAnything** or if you want to run depth networks (stereo network and multi-view stereo network) or segmentation CNN to remove Sky points etc, install with instructions from the link below. Get the C++ version with C++11 ABI with or without CUDA
  (depending on availability on your machine):

    https://pytorch.org/get-started/locally/

    Also, depending on where you downloaded it to, you may want to tell cmake in your `~.bashrc`:

        export Torch_DIR=/path/to/libtorch

    Furthermore, you can turn on the NVIDIA GPU to be used for inference, if you have one, with
    `USE_GPU=ON`.

    In case you absolutely do not want to use `LibTorch`, you may disable with `USE_NN=OFF`.

* Optional: you can use this package with a Realsense D435i or D455.
Follow the instructions on:
https://github.com/IntelRealSense/librealsense/blob/master/doc/distribution_linux.md

* Optional: if you need to use openBLAS library, please use the openMP version of it:

        sudo apt-get install libopenblas-openmp-dev

* Optional: you can use this package as part of a ROS2 workspace. In this case set `BUILD_ROS2=ON`.
  Assuming you are running Ubuntu 24.04, follow the steps here:
  https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debians.html

#### Docker container ####

The supplied Docker container provides a fully setup development environment for OKVIS2-X.

Make sure to configure `docker/.env` before building the container image.

To launch a minimal environment with only the core dependencies of OKVIS2-X (e.g. for processing datasets), use

    docker compose -f docker/compose.dev.yaml up okvis2-x-dev-minimal

 Alternatively, call

    docker compose -f docker/compose.dev.yaml up okvis2-x-dev-full

for a full environment with torch, realsense and ROS2 support.

To enable GPU support, use the respective GPU variants.

    docker compose -f docker/compose.dev.yaml up okvis2-x-dev-minimal-gpu
    docker compose -f docker/compose.dev.yaml up okvis2-x-dev-full-gpu

#### RealSense FindAnything bring-up (deployment) ####

`okvis2-x-deploy` (in `docker/compose.deploy.yaml`) is a self-contained service: the whole ROS 2 workspace is built into the image (nothing mounted from the host), and the container launches the RealSense component pipeline in FindAnything (`vision_language`) mode on start-up. The OKVIS2-X sources are copied from your currently checked-out working tree, so
make sure the submodules are initialised first:

    git submodule update --init --recursive

The remaining ROS packages are cloned from GitHub when building:

    docker compose -f docker/compose.deploy.yaml build
    docker compose -f docker/compose.deploy.yaml up

Requires a RealSense D455 attached and an X display (for the query GUI). The service runs as
root, which the RealSense HID IMU needs.

### Building the project (no ROS2) ###

Clone the OKVIS2-X repository:

    git clone --recurse-submodules git@github.com:ethz-mrl/OKVIS2-X.git

If you forgot the `--recurse-submodules` flag when cloning run the following
command in the repository root:

    git submodule update --init --recursive

To build the project, use the following two commands.

    cmake --preset <preset-name>
    cmake --build --preset <preset-name>

The following presets are pre-defined in `CMakePresets.json`.

- `release`: default release configuration
- `gpu`: release with GPU support
- `no-torch`: release without dependency on torch (use if torch is not installed)
- `no-realsense`: release with no dependency on librealsense (use if no realsense camera available) 
- `lidar`: release with disabled color and ID mapping (mandatory for **FindAnything**)
- `minimal`: minimal release configuration with no optional dependencies

To define a new custom preset, simply add a `CMakeUserPresets.json` file, e.g.

    {
      "version": 6,
      "configurePresets": [
        {
          "name": "my-config",
          "inherits": "gpu",
          "cacheVariables": {
            "HAVE_LIBREALSENSE": "OFF",
            "USE_NN": "OFF"
          }
        }
      ]
    }

Multi-session SLAM uses [KISS-Matcher](https://github.com/MIT-SPARK/KISS-Matcher) for global alignment followed by GICP in pcl. To build this:

    cmake -DCMAKE_BUILD_TYPE=Release -DBUILD_MULTISESSION=ON ..

### Running the synchronous applications for dataset processing ###
To run a synchronous processing of datasets (as used for the paper results), there are the following apps:
* `okvis_app_synchronous`: Visual(-Inertial) Mode with optional Fusion of GNSS
* `okvis2x_app_synchronous`: Runs OKVIS2-X with dense mapping either based on provided depth images or LiDAR measurements
* `okvis2x_app_snetwork_synchronous`: Runs OKVIS2-X with dense mapping based on Depth Prediction from the Stereo Network
* `okvis2x_app_depthfusion_synchronous`: Runs OKVIS2-X with dense mapping based on Depth Fusion (adding MVS network)
* `okvis2x_app_language_synchronous`: FindAnything (see [here](eval/findanything/replica/) for evaluation details)
* `okvis2x_app_multisession_synchronous`: Runs OKVIS2-X with LiDAR submap-based multi-session SLAM

The apps can be run as follows:
```bash
./okvis2x_app_[*]_synchronous [okvis2-config] [se2-config] /path/to/dataset/ /path/to/output/directory/

# Example 1) Visual-Inertial-LiDAR configuration
./okvis2x_app_synchronous ../config/vbr/okvis2-lidar-driving.yaml ../config/vbr/se2-lidar-driving.yaml /path/to/vbr/campus0/ /path/to/output/directory/ 

# Example 2) Visual-Inetial-StereoDepth configuration
./okvis2x_app_snework_synchronous ../config/euroc/okvis2.yaml ../config/euroc/se2.yaml /path/to/euroc/mav0/ /path/to/output/directory/

# Example 3) Visual-Inetial-DepthFusion configuration
./okvis2x_app_depthfusion_synchronous ../config/euroc/okvis2.yaml ../config/euroc/se2.yaml /path/to/euroc/mav0/ /path/to/output/directory/

# Example 4) FindAnything
./okvis2x_app_language_synchronous ../config/replica/okvis2.yaml ../config/replica/se2.yaml /path/to/replica/dataset/ /path/to/output/directory/

# Example 5) Visual-Inertial-LiDAR multi-session configuration
./okvis2x_app_multisession_synchronous ../config/vbr/okvis2-lidar-handheld.yaml ../config/vbr/se2-lidar-handheld.yaml /path/to/vbr/colosseum/ /path/to/output/directory/
```
* `okvis2-config`: parameter file for state-estimation related parameters
* `se2-config`: parameter file for mapping related parameters

You find examples for the datasets used in the paper in the respective subfolders in `./config`.

### Output Files
<details>
  <summary>Click to expand</summary>
  In general, the apps will produce the following output files:


  * Estiamted Trajectories as `*.csv` files:
    * `okvis2-[slam/vio]_trajectory.csv` : causal trajectory
    * `okvis2-[slam/vio]-final_trajectory.csv` : non-causal (loop-closed) trajectory
    * `okvis2-[slam/vio]-final-ba_trajectory.csv` : after final Bundle Adjustment (BA, if specified in config file)
    * `okvis2-[slam/vio]-multisession_trajectory.csv` : causal trajectory referenced at the map frame.
    * `okvis2-[slam/vio]-final-multisession_trajectory.csv` : non-causal (loop-closed) trajectory referenced at the map frame.
    * `okvis2-[slam/vio]-final-ba-multisession_trajectory.csv` : after final Bundle Adjustment referenced at the map frame.
  * (with dense mapping enabled): Meshes of submaps (*.ply format); can be viewed e.g. in ParaView or MeshLab
  * Additional FindAnything outputs:
    * Mesh Faces colored according to Object ID
    * `objectMap[submapId].csv`: Export of Object/Segment Informatio (ID, #vertices, centroid, bounding box, feature vector)
    * `activationMesh_[keyframeId].ply`: Mesh with coloring according to feature similarity (right now, the feature is hard-coded in the Non-ROS setup)

  The result directory can be specified via the command line when running the application.
</details>

### Dataset Format ###
<details>
  <summary>Click to expand</summary>

  The demo examples assume datasets in an extended [Euroc format](https://ethz-asl.github.io/datasets/euroc-mav/) (ASL/ETH format).

  ```md
  [dataset_folder]
  ├── cam0
  │   ├── data
  │   │   ├── *.png
  │   └── data.csv
  ├── ...
  ├── camn
  │   ├── data
  │   │   ├── *.png
  │   └── data.csv
  ├── imu0
  │   └── data.csv
  ├── depth0
  │   ├── data
  │   │   ├── *.tiff
  │   └── data.csv
  ├── lidar0
  │   └── data.csv
  └── gps0
     └── [data.csv | data-raw.csv]
  ```
  where camera and imu follow the standard EuRoC format.

  For the `depth0` subfoler, it has the same format as in `cam`. Our framework assumes metric depth. If you are using png for the depth images, scale should be accounted in the reader. For example, you need a scale facor of 5000 (TUM format) when reading the depth images. This can be specified in the `se2-config` with the following parameter, else it will be assumed that depth is metric.
  ```yaml
  general:
    depth_scaling_factor:       0.0002
  ```

  LiDAR assumes the LiDAR points to be stored in a csv file with the following format (Intensity currently not used)
  ```
  timestamp [ns], x, y, z, Intensity
  ```
  You find scripts to convert bag files (as from the HILTI22 SLAM challenge: https://hilti-challenge.com/dataset-2022.html or the VBR dataset: https://rvp-group.net/slam-dataset.html) in `tools/[hilti/vbr]_bag2mrl.py` which will extract the required data from the bag file. It is used as follows:
  ```bash
  python3 [hilti/bag]_bag2mrl.py [BAG1.bag BAG2.bag ... BAGN.bag]
  
  # will create folders BAG1 ... BAGN with the required data format
  ```

  For fusion of GPS / global position measurements, the following formats are supported:
  * `cartesian`: file `[dataset_path]/gps0/data.csv`
  ```
  timestamp, x, y, z, hErr1, hErr2, vErr
  ```
  * `geodetic`: file `[dataset_path]/gps0/data_raw.csv`
  ```
  timestamp, latitude, longitude, altitude, horizontal_error, vertical_error, n_sat
  ```
  * `geodetic-leica`: file `[dataset_path]/gnss.csv` (a lot of the fields are not used)
  ```csv
  TS,DATE,TIME,FIX,RTK,NUM_SV,LAT,LON,HEIGHT,HMSL,H_ACC,V_ACC,VEL_N,VEL_E,VEL_D,VEL_ACC,HEAD_MOT,HEAD_ACC,P_DOP
  ```
</details>

### Configuration
<details>
  <summary>Click to expand</summary>
  The config folder contains example configuration files. Please read the documentation of the
  individual parameters in the yaml file carefully. You have various options to trade-off accuracy and
  computational expense as well as to enable online calibration.

  #### V(I) 
  In case you want to run Visual(-Inertial) only, only `okvis2x_app_synchronous` and only the state estimator config is needed. Disabling the inertial part can be done by setting `imu_parameters.use` to `false` in the `okvis2-config`

  #### GNSS
  If you want to fuse global position measurements (e.g. from GNSS), you can do so by adding a `gps_parameters` block to the config file. It should contain the following parameters: 
  ```yaml
  gps_parameters:
    data_type: cartesian # cartesian or geodetic
    r_SA: [0.04943289490451834, 0.014787790366790175, 0.6079887122447304] # Antenna {A} offset in IMU {S} frame
    yaw_error_threshold: 0.1 # Threshold on yaw observability to freeze the optimization of the extrinsics (to enable the global alignment strategies mentioned in the paper)
    robust_gps_init: false # Use a robustified version of the Initialization (might be needed for low-grade GPS sensor measurements)
  ```
  If this block is specified in the config file, it will try to fuse GNSS measurements. Otherwise not.

  Note: The `DatasetReaderBase` class defines a variable `GNSS_LEAP_NANOSECONDS` which is used in the dataset readers to account for GNSS Leap seconds if needed (Offset of GNSS (usually atomic) clock to UTC). It is by default set to 0 but in case you need to consider them in your dataset, set it to the correct value (currently 18e+9).

  #### Submapping (Depth, Stereo Depth, Depth Fusion or LiDAR)
  You can enable the fusion of submap alignment factors by enabling `use_map_to_map_factors` or `use_map_to_live_factors` in the mapping config file.  

  When running OKVIS2-X with LiDAR and submap alignment, you also have to add a lidar block in the estimator config. This can look as follows:
  ```yaml
  # Please have a look examples in the HILTI and VBR config files.
  lidar:
    elevation_resolution_angle: 1.0 
    azimuth_resolution_angle:   0.18
    # Extrinsics IMU {S} <-> LiDAR {L}
    T_SL: [ 0.0, -1.0, 0., -0.0007,
          -1.0, 0.0, 0.0, -0.0086,
            0.0, 0.0, -1.0, 0.0550,
            0.0, 0.0, 0.0, 1.0]
  ```

  When running OKVIS2-X with depth network and submap alignment, please set corresponding parameters in `okvis2-config` file. 
  ```yaml
  # Please have a look examples in the EuRoC, HILTI, and VBR config files.
  cameras:
      - ...
          mapping: true,
          mapping_rectification: true,
        ...
  camera_parameters:
      ...
      deep_stereo_indices: [0,1]
      fov_scale: 1.0
  ```

  When running **FindAnything**, you have to ensure that there is a camera defined to have RGB data and a camera that has depth information. Please check our wiki for more information! 

  #### LiDAR submap-based Multi-session SLAM
  To run multi-session SLAM, you need to add multisession field in `okvis2-config`. Please note that our multi-session currently only supports LiDAR-based submaps. Make sure that you have set following fields.
  ```yaml
  multisession:
    map: <path-to-pointcloud.pcd>
    stdev_translation: 0.06 # [m]
    stdev_rotation: 0.06 # [rad]
    global_matcher_resolution: 0.5 # voxel downsampling resolution in KISS-Matcher [m]
    local_matcher_resolution: 0.5 # voxel downsampling resolution in ICP [m]
  lidar: 
    ...
  output_parameters:
    enable_submapping: true
  ```

  #### Pretrained models for depth networks
  We provide pretrained models, which predict both depth and its pixel-wise uncertainty, for the stereo network based on [Unimatch](https://github.com/autonomousvision/unimatch) and multi-view stereo network based on [SimpleRecon](https://github.com/nianticlabs/simplerecon). Please note that we provide two versions of the stereo network: `stereo-indoor-sigma.pt` and `stereo-mix-sigma.pt`. Please specify which model you would use in the top-level CMakeLists.txt. We used `stereo-indoor-sigma.pt` for the EuRoC and Hilti-Oxford dataset and `stereo-mix-sigma.pt` for the VBR dataset in the paper's evaluation.

  ```bash
    # Please set your desiered stereo depth model (DEPTH_FAST_FILE or DEPTH_ACCURACY_FILE) here.
    file(RENAME ${DEPTH_FAST_FILE} ${DEPTH_FILE})
  ```

  #### Pretrained models for open-vocabulary mapping
  We provide pretrained models for **FindAnything**. These are [eSAM](https://github.com/yformer/EfficientSAM) for mask proposals, and Mask-CLIP, based on the implementation from [f3rm](https://github.com/f3rm/f3rm). It is important to note that these can be exchanged for any model desired by the user as long as the format is the same as for the networks that we provide. 

  #### Online Calibration of Camera-IMU extrinsics
  You can enable online calibration of the Camera-IMU extrinsics by setting the respective parameters of the `online_calibration` parameters block in the `okvis-config`.
</details>

### Outputs and frames
<details>
  <summary>Click to expand</summary>
  **Fundamentally, the library is meant to be used in a way that you maintain an `okvis::Trajectory`
  object in your client code via two callbacks that you need to implement (and where it is your
  responsibility to ensure threadsafe access and modification):**

  1. Implement the callback that is called by the estimator whenever there are updates. The updates
    may involve many states, especially upon loop closure. Register it with
    `okvis::ViInterface::setOptimisedGraphCallback` and let it trigger the update to the
    `okvis::Trajectory` via `okvis::Trajectory::update`.
  2. If you would like to have the high-rate, most up-to-date states available via prediction with the
    newest IMU measurements, then also register an IMU callback (last) to
    `okvis::ViSensorBase::setImuCallback` and let it trigger the update to the
    `okvis::Trajectory` via `okvis::Trajectory::addImuMeasurement`.

  This mechanism allows availability of a consistent trajectory, `okvis::Trajectory`, on which you can
  query states for any time (at estimated, image timestamps, or otherwise).

  In terms of coordinate frames and notation,

  * `W` denotes the OKVIS World frame $`\underrightarrow{\mathcal{F}}_W`$ (z up)
  * `C_i` denotes the i-th camera frame $`\underrightarrow{\mathcal{F}}_{C_i}`$
  * `S` denotes the IMU sensor frame $`\underrightarrow{\mathcal{F}}_S`$
  * `B` denotes a (user-specified / robot) body frame $`\underrightarrow{\mathcal{F}}_B`$

  States contain the pose `T_WS` ($`\boldsymbol{T}_{WS}`$) as a position `r_WS`
  ($`_W\mathbf{r}_{S}`$) and quaternion `q_WS` ($`\mathbf{q}_{WS}`$), followed by the velocity
  in World frame `v_W` ($`_{W}\mathbf{v}`$) and gyro biases `b_g` ($`\mathbf{b}_g`$) as well as
  accelerometer biases `b_a` ($`\mathbf{b}_a`$).

  **See the example applications to understand how to use the estimator, sensor, callbacks, etc!**

  Furthermore, for every created submap a mesh file is exported (*.ply format; can be viewed e.g. in ParaView). The result directory can be specified via the command line when running the application.
</details>

### Building the project with ROS2 ###
<details>
  <summary>Click to expand</summary>
  The full ROS 2 setup is clone these repos → install dependencies → build → launch.

  **1) Create a workspace and clone the repos.**

      mkdir -p ~/okvis_ws/src
      cd ~/okvis_ws/src

      # OKVIS2-X itself (with submodules)
      git clone --recurse-submodules git@github.com:ethz-mrl/OKVIS2-X.git

      # Message packages (required to build the OKVIS2-X nodes)
      git clone git@github.com:ethz-mrl/okvis_msgs.git

      # FindAnything text-query node (only needed for the vision_language mode)
      git clone git@github.com:ethz-mrl/language_feature_node.git

      # RealSense image splitter (only needed for the RealSense launch, see below)
      git clone git@github.com:ethz-mrl/mrl-realsense-splitter.git

  | Package | Purpose | When needed |
  |---|---|---|
  | [`OKVIS2-X`](https://github.com/ethz-mrl/OKVIS2-X) | The estimator, mapping and ROS 2 nodes/components | always |
  | [`okvis_msgs`](https://github.com/ethz-mrl/okvis_msgs) | OKVIS state / pose-graph messages | always |
  | [`language_feature_node`](https://github.com/ethz-mrl/language_feature_node) | Turn text queries into CLIP embeddings | FindAnything (`vision_language`) |
  | [`mrl-realsense-splitter`](https://github.com/ethz-mrl/mrl-realsense-splitter) | Splits the RealSense emitter-on/-off image streams | RealSense launch |

  **2) Install dependencies with rosdep.** From the workspace root this installs everything
  declared in the `package.xml` files (e.g. `realsense2_camera` for the RealSense
  launch); the workspace-local packages above are detected automatically.

      cd ~/okvis_ws
      rosdep install --from-paths src --ignore-src -r -y

  **3) Build:**

      cd ~/okvis_ws
      colcon build

  Make sure to turn on the ROS2 specific build: it's on by default, but you may add
  `--cmake-args -DBUILD_ROS2=ON` to force it.

  For depth network, you need `--cmake-args -DUSE_NN=ON`, which is already turned on as default. If you use depth or lidar you can set `--cmake-args -DUSE_NN=OFF`.

  If you don't need color fusion, you can set `--cmake-args -DUSE_COLIDMAP=OFF`, which is `ON` as default. For example,

      # With depth sensor with color fusion
      colcon build --cmake-args -DUSE_NN=OFF -DUSE_COLIDMAP=ON
      
      # With depth network without color fusion
      colcon build --cmake-args -DUSE_NN=ON -DUSE_COLIDMAP=OFF

      # With networks (eSAM and CLIP) and color fusion, a requirement for FindAnything
      colcon build --cmake-args -DUSE_NN=ON -DUSE_COLIDMAP=ON

      # With depth sensor or lidar without color fusion
      colcon build --cmake-args -DUSE_NN=OFF -DUSE_COLIDMAP=OFF

  Currently, the lidar nodes only support `-DUSE_COLIDMAP=OFF` (colour fusion is not implemented).

  For the multi-session, please set `-DBUILD_MULTISESSION=ON`.

  #### Running ROS2 nodes ####

  In this repository, the *pure OKVIS* nodes can be run by running the OKVIS2-X nodes in V(I)-only mode by setting parameters in the config file (i.e. **parameters.output.enable_submapping = false** or additionally **parameters.imu.use=false** for Vision Only).

  We kept the realsense publisher which only publishes realsense sensor streams as ros2 topics:

      ros2 launch okvis okvis_node_realsense_publisher.launch.xml config_filename:=<config.yaml>

  Note that you may use `okvis_node_realsense_publisher` to record a
  bag, minimally with

      ros2 bag record /okvis/imu0 /okvis/cam0/image_raw /okvis/cam1/image_raw

  #### OKVIS2-X ROS2 nodes ####

  There are two launch families:

  1. **Subscriber nodes** (`okvis2x_node_subscriber.launch.xml`) — OKVIS2-X runs as a plain
     ROS 2 **node** (a standalone process) and subscribes to image/IMU topics published by
     another source (a bag, a sensor driver, …).
  2. **RealSense components** (`okvis2x_node_realsense.launch.xml`) — the standard
     `realsense2_camera` driver, the image splitter and OKVIS2-X are composed as ROS 2
     **components** in a single container for zero-copy data transfer (see
     [*OKVIS2-X with RealSense as ROS 2 components*](#okvis2-x-with-realsense-as-ros-2-components-zero-copy)
     below).

  For the **subscriber nodes**, there are 5 different modes: `lidar`, `depth_image` (ros2 topic providing depth images), `stereo_network` (Stereo Depth Prediction), `depth_fusion` (MVS Depth Fusion), `vision_language` (FindAnything)

  ```bash
  ros2 launch okvis okvis2x_node_subscriber.launch.xml config_filename:=[config] se_config_filename:=[se2_config] \ 
      [lidar/depth_image/stereo_network/depth_fusion/vision_language]:=true
  ```

  For the **RealSense components**, there are 4 different modes: `depth_image` (ros2 topic providing depth images), `stereo_network` (Stereo Depth Prediction), `depth_fusion` (MVS Depth Fusion), `vision_language` (FindAnything)
  ```bash
  ros2 launch okvis okvis2x_node_realsense.launch.xml config_filename:=[config] se_config_filename:=[se2_config] \ 
      [depth_image/stereo_network/depth_fusion/vision_language]:=true
  ```

  ##### OKVIS2-X with RealSense as ROS 2 components (zero-copy) #####

  `okvis2x_node_realsense.launch.xml` is the recommended way to run OKVIS2-X live
  on a RealSense. Instead of OKVIS2-X opening the camera itself, it composes three components
  inside one multi-threaded container (`component_container_mt`):

  1. **`realsense2_camera`** — the standard Intel RealSense ROS 2 driver, publishing the raw
     infra1 / infra2 / depth / color / IMU streams.
  2. **[`mrl_realsense_splitter`](https://github.com/ethz-mrl/mrl-realsense-splitter)** — the
     D455 strobes its dot projector (`emitter_on_off`) so that depth frames have the emitter
     **on** (good depth) while infrared frames have it **off** (clean images for VIO). The
     splitter demultiplexes the interleaved streams by reading each frame's emitter metadata
     and republishes clean `*_clean` topics.
  3. **OKVIS2-X** — the subscriber component (`Okvis2xNode` and the network variants) consuming
     the split infrared, the color image and the IMU.

  Because all three run in the same process with `use_intra_process_comms`, images are handed over by pointer (no serialization, no copy). This single launch file **brings up the camera for you**: the `realsense2_camera` driver is started as one of the composed components, so you do **not** run a separate `realsense2_camera` node alongside it.

  **Example (RealSense D455, depth-image mode):**

  ```bash
  ros2 launch okvis okvis2x_node_realsense.launch.xml \
      depth_image:=true \
      config_filename:=<path-to>/okvis2.yaml \
      se_config_filename:=<path-to>/se2.yaml
  ```

  Replace `<path-to>` with the location of your OKVIS estimator config (`okvis2.yaml`) and
  submapping config (`se2.yaml`). Ready-made D455 configs ship with the package; after building,
  they are installed at `install/okvis/share/okvis/config/rsD455/{okvis2,se2}.yaml`, so e.g.:

  ```bash
  ros2 launch okvis okvis2x_node_realsense.launch.xml \
      depth_image:=true \
      config_filename:=install/okvis/share/okvis/config/rsD455/okvis2.yaml \
      se_config_filename:=install/okvis/share/okvis/config/rsD455/se2.yaml
  ```

  **Pick exactly one mode** by setting it to `true` (it replaces `depth_image:=true` above):

  | Mode | Meaning |
  |---|---|
  | `depth_image:=true` | Use the RealSense depth stream directly (default depth sensor). |
  | `stereo_network:=true` | Stereo depth prediction from the infrared pair (needs `-DUSE_NN=ON`). |
  | `depth_fusion:=true` | Multi-view stereo depth fusion (needs `-DUSE_NN=ON`). |
  | `vision_language:=true` | FindAnything open-vocabulary mapping (needs `-DUSE_NN=ON -DUSE_COLIDMAP=ON` and the `language_feature_node`). |

  > **Network modes (`stereo_network`, `depth_fusion`, `vision_language`) need an NN build.**
  > These nodes (`Okvis2xStereoNetworkNode`, `Okvis2xDepthfusionNetworkNode`,
  > `Okvis2xLanguageNetworkNode`) are only compiled when okvis is built with `-DUSE_NN=ON`
  > (see the LibTorch dependency above; add `-DUSE_GPU=ON` for CUDA). A non-NN build does **not**
  > register them, so the launch fails with *"Failed to find class …"* followed by an
  > `InvalidHandle: cannot use Destroyable` traceback (the latter is just the launch tearing down —
  > the real error is the missing class). CMake auto-downloads the required models.
  >
  > **`vision_language` additionally needs the `language_feature_node` package** (the
  > text-query → CLIP-embedding GUI node, `query_to_tensor`): clone
  > [`ethz-mrl/language_feature_node`](https://github.com/ethz-mrl/language_feature_node) into your
  > workspace `src/` and build it. It is an `ament_python` package whose Python runtime deps are
  > **not** in `package.xml` — install them with pip: `einops ftfy regex tqdm PyQt5` (plus `torch`,
  > `torchvision`). On first run it downloads the CLIP `ViT-L/14@336px` weights (~890 MB) to
  > `~/.cache/clip` and opens a small query window (needs a display).

  Other useful arguments: `rviz:=false` (don't start RViz), `save_submap_meshes:=true`,
  `csv_path:=<dir>` (trajectory output), `container_name:=<name>`,
  `rs_config_filename:=<realsense.yaml>` (RealSense stream configuration).

  This requires the `mrl-realsense-splitter` package in your workspace and the
  `realsense2_camera` driver installed (`rosdep install --from-paths src --ignore-src -r -y`,
  see step 2 above). The launch brings the camera up under the fixed name `d455`; the RealSense
  streams are configured via `config/rsD455/realsense.yaml`. Because the driver cannot enable
  `emitter_on_off` at launch time, the launch file sets it via `ros2 param set` a few seconds
  after start-up.

  > **Tune the exposure for your scene.** The depth-module exposure strongly affects VIO quality:
  > auto-exposure reacts to the strobing emitter and to scene changes, which makes the infrared
  > image brightness (and thus feature tracking) jump frame-to-frame. For VIO you usually want a
  > **fixed exposure** tuned to your environment. In `config/rsD455/realsense.yaml` set
  > `depth_module.enable_auto_exposure: false` and pick a `depth_module.exposure` (in
  > microseconds) that gives well-exposed, low-motion-blur infrared images for *your* lighting —
  > brighter rooms need a smaller value, darker rooms a larger one (but keep it below the frame
  > period, e.g. < ~33000 µs at 30 fps, or you cap the frame rate). Verify with
  > `ros2 run rqt_image_view rqt_image_view /d455/infra1/image_rect_raw` and adjust live via
  > `ros2 param set /d455 depth_module.exposure <µs>`. If you prefer auto-exposure, leave
  > `enable_auto_exposure: true` and optionally raise its target with `depth_module.exposure`
  > limits — but a tuned fixed exposure is recommended for repeatable VIO.

  > **Troubleshooting — no `*_clean` topics:** The splitter only emits a `*_clean` stream when
  > it reads a matching per-frame `frame_emitter_mode` from that stream's `.../metadata` topic.
  >
  > * **No `*_clean` at all (no depth, no infra):** your **librealsense/kernel does not expose
  >   RealSense frame metadata**, so the metadata carries no `frame_emitter_mode` (the splitter
  >   logs a throttled warning). Check with `ros2 topic echo --once /d455/depth/metadata` and
  >   look for `frame_emitter_mode` in `json_data`; if missing, install/build a librealsense with
  >   metadata support. See the
  >   [mrl-realsense-splitter README](https://github.com/ethz-mrl/mrl-realsense-splitter#requirement-realsense-frame-metadata-read-this-first-if-you-get-no-output).
  > * **`depth_clean` works but no `infra*_clean` (or vice-versa):** the emitter is **not
  >   strobing** — it is stuck always-on, so every frame reports `emitter_mode=1` (depth matches,
  >   infra does not). The launch sets `depth_module.emitter_on_off=true` ~6 s after start-up and
  >   prints the result (`[okvis] resulting emitter_on_off setting: ...`). Confirm it says
  >   `True`. Verify the modes actually alternate:
  >   `ros2 topic echo /d455/infra1/metadata | grep -m4 frame_emitter_mode` should show both `0`
  >   and `1`. If it is always `1`, `emitter_on_off` did not take effect (often because DDS
  >   discovery was broken — see the SHM/inotify note below — so `ros2 param set` could not reach
  >   the driver). Set it manually to test:
  >   `ros2 param set /d455 depth_module.emitter_on_off true`.
  >
  > **Depth stream times out (`XXX Hardware Notification: Frames didn't arrive within 5 seconds`
  > / `Depth stream start failure`) while the infrared streams work:** the camera's **depth
  > stream intermittently fails to start**. This is a flaky-start symptom that appears when the
  > camera firmware is **newer than the version the installed librealsense recommends** (e.g. FW
  > `5.17.3.10` with librealsense `2.56.5`, whose recommended FW is `5.17.0.10` — check with
  > `rs-enumerate-devices | grep -i firmware`). The driver config `config/rsD455/realsense.yaml`
  > sets **`initial_reset: true`**, which hardware-resets the camera on start-up and clears the
  > flaky state (measured: depth failed ~all cold starts without it, 0 failures across 8+ starts
  > with it; it adds a few seconds to start-up). If depth still times out, **align firmware and
  > librealsense versions** — either downgrade firmware to the recommended version with
  > `rs-fw-update -f <recommended>.bin` (download from
  > [Intel's D400 firmware releases](https://dev.intelrealsense.com/docs/firmware-releases-d400)),
  > or upgrade librealsense to one that supports your firmware. As an out-of-band recovery you can
  > also power-cycle the camera (unplug/replug, or `rs-enumerate-devices` after a `hardware_reset`).
  >
  > **`[RTPS_TRANSPORT_SHM Error] Failed init_port ... open_and_lock_file failed` / "No space
  > left on device":** Fast-DDS leaks `/dev/shm/fastrtps_*` lock files when nodes are killed
  > uncleanly, and its shared-memory transport consumes inotify instances; both accumulate over
  > many runs and eventually break discovery and `inotify_add_watch`. This launch file already
  > disables the SHM transport (via `config/fastdds_no_shm.xml`, set with `set_env`), so its own
  > nodes are clean. To silence it for the `ros2` CLI too and recover a wedged system:
  >
  > ```bash
  > # 1) Kill leftover nodes and clear stale shared memory
  > pkill -f component_container_mt; pkill -f okvis_submap_republisher
  > rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*
  > # 2) Use the no-SHM profile for your shell's ros2 commands, and restart the daemon
  > export FASTRTPS_DEFAULT_PROFILES_FILE=$(ros2 pkg prefix okvis)/share/okvis/config/fastdds_no_shm.xml
  > export FASTDDS_DEFAULT_PROFILES_FILE=$FASTRTPS_DEFAULT_PROFILES_FILE
  > ros2 daemon stop   # it restarts automatically under the new profile
  > ```
  > Add the two `export` lines to your `~/.bashrc` for a permanent fix. If you hit
  > "No space left on device" (the inotify-instances limit, default 128), the cause is usually
  > leftover nodes — kill them as above; to raise the ceiling: `sudo sysctl fs.inotify.max_user_instances=1024`.

  For the VI-only mode (OKVIS2-X without submapping), please set `enable_submapping=false` in `[config]` and launch with `depth_image:=true`. This will fall back to OKVIS2.
  ```bash
  ros2 launch okvis okvis2x_node_subscriber.launch.xml config_filename:=[config] se_config_filename:=[se2_config] \
      depth_image:=true
  ```

  For the LiDAR submap-based multi-session SLAM, you need `multisession` field in `config` (please see Configuration section for more details.),
  ```bash
  ros2 launch okvis okvis2x_node_subscriber.launch.xml config_filename:=[config] se_config_filename:=[se2_config] \
      lidar:=true
  ```

  #### AERO-VIS ROS2 node ####

  `aero_vis_node` is the ROS 2 counterpart of the standalone [`aero_vis_app`](#running-the-synchronous-applications-for-dataset-processing):
  the event cameras are driven **locally** by `okvis::EventStreamer` (live Prophesee cameras by
  serial number, or `.raw` recordings), because the time surfaces are handed to the frontend
  through the shared `TSGenerator` and never pass through a ROS topic. Every *other* sensor is
  subscribed from ROS.

  It is only built with `-DBUILD_EVENT_SUPPORT=ON -DHAVE_OPENEB=ON` (see
  [Building the project (no ROS2)](#building-the-project-no-ros2) for the event-support
  prerequisites); the `event-ros2` CMake preset combines those with `-DBUILD_ROS2=ON`.

  ```bash
  # Live stereo EVK4 rig, IMU hardware-synced through the cameras' trigger input
  ros2 launch okvis aero_vis_node.launch.xml \
      config_filename:=<path-to>/config/events/aero-vis/prophesee_evk4.yaml \
      event_sources:="['00051953','00051954']"

  # Replay a recording: one .raw per event camera, optionally an IMU csv last
  ros2 launch okvis aero_vis_node.launch.xml \
      config_filename:=<path-to>/okvis2.yaml \
      event_sources:="['/data/cam0/data.raw','/data/cam1/data.raw','/data/imu0/data.csv']"

  # A single directory is expanded into cam<i>/data.raw plus imu0/data.csv
  ros2 launch okvis aero_vis_node.launch.xml \
      config_filename:=<path-to>/okvis2.yaml event_sources:="['/data']"
  ```

  | Parameter | Meaning |
  |---|---|
  | `event_sources` | One camera serial number per event camera (live), one `.raw` per event camera (playback, optionally followed by an IMU csv), or a single dataset directory. Serial numbers and file paths cannot be mixed. |
  | `event_recording_dir` | Record a live session to this directory (the `-r` flag of `aero_vis_app`). |
  | `imu_source` | `local` (default): IMU read by `EventStreamer`, hardware-synced to the cameras via the trigger input, exactly as in `aero_vis_app`. `ros`: IMU subscribed as `sensor_msgs/Imu` on `imu0` instead — convenient, but it gives up the sub-millisecond event/IMU sync AERO-VIS relies on. |
  | `ros_to_event_offset` | `t_ros - t_event` [s], see *Clocks* below. Unset by default. |
  | `imu_rate`, `trigger_long_pulse_threshold_us` | IMU sync settings; `imu_rate` (default 800 Hz) sets `SyncParams::imuHalfPeriodSec`. |
  | `event_bias_diff_on`, `event_bias_diff_off`, `event_max_rate_erc` | Live-camera biases and event-rate cap, defaults tuned for the EVK4 (these were hard-coded in `aero_vis_app`). |

  Subscribed: `imu0` (`sensor_msgs/Imu`, only with `imu_source:=ros`), `lidar`
  (`sensor_msgs/PointCloud2`, only with `enable_submapping`), and `gps` — as
  `sensor_msgs/NavSatFix` for `gps.type` `geodetic`/`geodetic-leica`, or
  `geometry_msgs/PoseWithCovarianceStamped` for `cartesian`. Published: the standard
  `okvis::Publisher` fan-out (odometry, path, tf, pose graph, submap meshes).

  **Depth images are deliberately not supported.** Submapping is fed from LiDAR only, so
  `enable_submapping: true` requires a `lidar` section in the config.

  **Clocks.** `EventStreamer` timestamps the time surfaces on the *event* clock, and the estimator
  runs on it. A **live** rig counts from the start of streaming, so the node latches
  `t_ros - t_event` on the first time surface and applies it at both ends: incoming ROS stamps are
  shifted *into* the event clock, and everything published is shifted *back onto* the ROS clock
  (`okvis::Publisher::setTimeOffset()`), so odometry, tf, paths and submap clouds line up with the
  rest of the system in RViz. IMU received before the anchor is buffered, LiDAR and GNSS are
  dropped.

  For **`.raw` playback** the offset stays at zero, and whether that is right depends on the
  recording: only if the recorder wrote `t_offset_us` into the RAW header does `EventStreamer`
  report the time surfaces on an absolute clock (`readRawTOffsetMicrosec()`). Without that field a
  recording counts from its own start, exactly like a live rig — the node detects this and warns
  when ROS sensors are subscribed anyway. It deliberately does *not* anchor to `now()` here, since a
  bag replayed alongside the recording carries the original capture stamps rather than the wall
  clock of the replay; set `ros_to_event_offset` explicitly instead.

  The trajectory CSV is *not* shifted — it stays on the event clock, matching what `aero_vis_app`
  and `ThreadedSlam::writeFinalTrajectoryCsv()` write.

  **Notes:**

  * **IMPORTANT**: never forget to set `<set_env name="OMP_NUM_THREADS" value="2"/>`  (in the launch file ideally), otherwise depth integration might be horribly slow in SE2
  * There are additional options to configure saving of meshes at the end or the final trajectory (`save_submap_meshes`, `csv_path`,...). This can be triggered by calling the following ROS2 Service:
  ```bash
  ros2 service call /okvis/shutdown std_srvs/srv/SetBool
  ```
  * To run the **FindAnything** nodes you need additionally the `language_feature_node` (for text queries) in your workspace: https://github.com/ethz-mrl/language_feature_node.
  * To run the **RealSense** launch (`okvis2x_node_realsense.launch.xml`) you need the [`mrl-realsense-splitter`](https://github.com/ethz-mrl/mrl-realsense-splitter) package in your workspace and the `realsense2_camera` driver installed via rosdep. See [*OKVIS2-X with RealSense as ROS 2 components*](#okvis2-x-with-realsense-as-ros-2-components-zero-copy) above.
</details>


### HEALTH WARNING: calibration ###
<details>
  <summary>Click to expand</summary>
  If you would like to run the software/library on your own hardware setup, be aware that good results
  (or results at all) may only be obtained with appropriate calibration of the

  * camera intrinsics,
  * camera extrinsics (poses relative to the IMU),
  * knowledge about the IMU noise parameters,
  * and ACCURATE TIME SYNCHRONISATION OF ALL SENSORS.

  To perform a calibration yourself, we recommend using [kalibr](https://github.com/ethz-asl/kalibr).
</details>


### Contribution guidelines ###

* Contact one of the main authors (simon.boche@tum.de, jaehyung.jung@tum.de or sebastian.barbas@tum.de) to request access to the github repository.

* Programming guidelines: please follow
  https://github.com/ethz-asl/programming_guidelines/wiki/Cpp-Coding-Style-Guidelines.

* Writing tests: please write unit tests (gtest).

* Code review: please create a pull request for all changes proposed. The pull request will be
  reviewed by an admin before merging.

### Support ###

The developpers will be happy to assist you or to consider bug reports / feature requests. Please use the Issues section of the repository. In case of bug reports, please consider also providing config files or dataset details that allow us to reproduce the issue.
