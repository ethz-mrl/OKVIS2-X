---
venue: ICRA
year: 2026
repo: ethz-mrl__OKVIS2-X
url: https://github.com/ethz-mrl/OKVIS2-X
commit: a246c7a
paper: "FindAnything: Open-Vocabulary and Object-Centric Mapping for Robot Exploration in Any Environment"
languages: C++, CUDA, Python, CMake
ros: "optional ROS 2 wrapper (not used)"
upstream_docker: "no at the tested commit; since 23 December 2026 docker/ has development and RealSense images"
replication_files: Dockerfile, docker/Dockerfile.data, docker/fetch_replica.py, docker/make_stereo.py, docker/fetch_groundtruth.py, docker/make_groundtruth.py, docker/run_demo.py, docker/per_class.py
base_image: nvidia/cuda:12.6.3-base-ubuntu22.04
gpu_required: "yes (the network code uses torch::kCUDA)"
data: "public: iMAP Replica sequences from the NICE-SLAM server (12 GB); right images and ground truth clouds are stand-ins, left images are the iMAP files (see Limitations)"
demo: "FindAnything (okvis2x_app_language_synchronous, unchanged config/replica) on the 8 Replica scenes, 2000 frames each, then the authors' replica_eval_sem.py: open-vocabulary 3D semantic accuracy"
run_command: "docker run --rm --gpus all --user $(id -u):$(id -g) -v <data>:/data okvis2x"
result: partial
result_detail: "FindAnything, all 8 Replica scenes, authors' app, config and evaluator: mAcc 47.67 / f-mIoU 62.03 vs 48.80 / 62.91 in Table I (SLAM poses); criterion written before (at most 5 points below) met. Partial because two inputs are stand-ins: right images re-rendered from the scene meshes and ground truth clouds rebuilt from the Semantic-NeRF renderings (Google Drive archive of the authors: quota exceeded)"
fixes: "submodule supereight2 over HTTPS (SSH URL in .gitmodules); networks fetched before CMake (its downloads stop after 60-500 s); CUDA headers and libraries of the pip wheels made visible to CMake, PyTorch and chamferdist; scipy and pandas added for the evaluation; scene folder names linked for the evaluation (office_0 -> office0)"
image_size: 11.8 GB (plus 1.97 GB for the data image)
build_minutes: 30
work_minutes: 500
date: "2026-12-26"
---

## Summary

The repository contains OKVIS2-X (visual-inertial SLAM with dense submaps) and, on top of it, FindAnything, the
system of the ICRA 2026 paper: eSAM segments every image, a CLIP model gives each segment a vision-language
feature, and the features are kept per object in volumetric submaps. This replication is about the ICRA paper, not
about the T-RO paper on OKVIS2-X.

I built the code in Docker, ran the authors' app with the unchanged Replica configuration on all 8 scenes (2000 frames
each), and evaluated the maps with the authors' unchanged evaluation script. Target: Table I, row "FindAnything" with
SLAM poses.

| all 8 Replica scenes | paper | ours |
|---|---|---|
| mAcc [%] | 48.80 | 47.67 |
| f-mIoU [%] | 62.91 | 62.03 |

The numbers agree within about one point, and the pass criterion that I wrote before the first run is met. The result is
nevertheless **partial**, because two inputs are stand-ins that I made: the right camera images and the labelled ground
truth clouds. The clouds of the authors could not be downloaded (Google Drive: quota exceeded).

## Repository

- `okvis_*`: estimator, frontend, network code (`okvis_deep_learning`), submap interface (`okvis_mapping`).
- `supereight2`, `external/*`: submodules (dense octree maps, Ceres, BRISK, DBoW2, OpenGV).
- `okvis_apps/src/okvis2x_app_network_synchronous.cpp`: source of `okvis2x_app_language_synchronous` (FindAnything).
- `config/replica/{okvis2,se2}.yaml`: the configuration of the paper's Replica runs (submaps, 5 cm voxels).
- `tools/replica-imap-stereo.py`: makes stereo sequences from the iMAP version of Replica.
- `eval/findanything`: `replica_eval_sem.py`, text queries (CLIP embeddings of the class names) and a README.
- `CMakeLists.txt` lines 87-203 download six TorchScript networks from cvg.cit.tum.de. No account is needed.
- There was no Dockerfile at the tested commit. Issue 9 (dead model links) is resolved: all six files came down with the right hash.

## Steps

1. **Submodules.** `.gitmodules` line 18 has an SSH address for supereight2. Without a GitHub key the clone fails; git's
   `insteadOf` rule changes it to HTTPS.
2. **Build.** CUDA 12.6, LibTorch 2.7.1+cu126 from the pip wheel (same C++11 ABI), CMake flags
   `-DBUILD_ROS2=OFF -DHAVE_LIBREALSENSE=OFF -DUSE_NN=ON -DUSE_GPU=ON -DUSE_COLIDMAP=ON`. The CMake downloads have limits of
   60 to 500 s, too short here, so the Dockerfile fetches the networks before with their hashes; CMake then accepts
   them. The compilation takes about 30 min with 2 jobs.
3. **Evaluation packages.** `chamferdist` did not compile (`cusparse.h` missing) and then did not link (undefined
   references in `libnvJitLink`). Cause: my CUDA libraries come from the pip wheels. I made their headers and libraries
   visible. `requirements.txt` does not list scipy and pandas, which the evaluation imports. (plotly comes with
   open3d; it is named in the Dockerfile only to fix its version.)
4. **Left images, depth, poses.** The authors use the iMAP sequences (`Replica.zip` of NICE-SLAM). `fetch_replica.py`
   reads the 8 scenes from the zip and checks every CRC. The text of the paper and the evaluation README speak of one
   additional image, but `tools/replica-imap-stereo.py` writes both images, left and right, from its own renderer. So the
   left images of the paper may differ from ours; the features of the map come from the left images.
5. **Right images: stand-in.** The authors' script renders "a synthetic color image 6 cm to the right" with Habitat-Sim
   from the textured Replica release (31.6 GB in one split archive, not downloaded).
   `make_stereo.py` uses the scene meshes in `Replica.zip` instead: Habitat-Sim 0.2.2 (the authors' version) renders the
   *depth* of the right camera from the mesh, and the colours come from the original left image through this geometry.
   96 to 98 % of the right pixels come from the left image; the hidden rest gets the vertex colours of the mesh. Layout,
   time stamps and calibration are written by the authors' own `Scene` class.
   Check: the same transfer between two *original* images 5 frames apart gives mean differences of 0.5 to 1.5 grey
   levels and correlations of 0.997 to 0.999 (all 8 scenes).
6. **Ground truth clouds: stand-in.** The README links the clouds of ConceptGraphs on Google Drive. I tried from
   17:29 on 25 December to 02:23 on 26 December: always "Quota exceeded". I found no mirror.
   ConceptGraphs made these clouds from the public Semantic-NeRF renderings of Replica (concept-graphs issue 18), so
   `make_groundtruth.py` rebuilds them from the same renderings: the class images of `Sequence_1` are fused by majority
   vote in 2 cm voxels (ConceptGraphs used GradSLAM). The 101 class numbers and names of the renderings agree with
   `REPLICA_CLASSES`.
   Check: the median distance between our maps and these clouds is 1.0 to 1.2 cm. With 1 cm voxels and more frames the
   total changes by at most 0.1 points (CPU cross-check below).
7. **Criterion**, written before the first run of the app: all 8 scenes finish, mAcc >= 43.80 and f-mIoU >= 57.91 (at
   most 5 points below the paper); evaluator with its default `n_exclude=6`, entry "all" (pooled confusion matrix).
   The idea to rebuild the clouds came later, after the first scene had run; criterion and script settings were not
   changed after seeing numbers.
8. **Runs.** One run per scene, all with exit code 0. RTX 3090 (shared), 2 CPUs, at most 67 °C; the app alone uses 7.7 GB
   of GPU memory. The app opens a window, so it runs under `xvfb-run`.
9. **Evaluation.** The README expects scene folders `office0`, the stereo script writes `office_0`: `run_demo.py` makes
   links. The script prints "No Embedding" for the class "other"; this is harmless, "other" is among the excluded
   classes.

## Result

Output of `docker/run_demo.py` (`logs/eval.log`):

```
[demo] ground truth: /data/gt_rebuilt (rebuilt stand-in, not the archive of the authors)
[demo] scene     mAcc  f-mIoU  trajectory RMSE
[demo] office0  44.98  50.88   0.0088 m (1997 states, first frame 2)
[demo] office1  41.13  24.11   0.0088 m (1997 states, first frame 2)
[demo] office2  48.22  70.15   0.0416 m (1997 states, first frame 2)
[demo] office3  41.12  63.46   0.0188 m (1997 states, first frame 2)
[demo] office4  37.79  62.67   0.0253 m (1997 states, first frame 2)
[demo] room0  49.93  73.80   0.0132 m (1997 states, first frame 2)
[demo] room1  46.12  59.46   0.0088 m (1997 states, first frame 2)
[demo] room2  51.50  75.72   0.0062 m (1997 states, first frame 2)
[demo] all      47.67  62.03
[demo] paper    48.80  62.91   (Table I, FindAnything, SLAM poses, 8 scenes)
[demo] RESULT: PASS (needs all 8 scenes, mAcc >= 43.80 and f-mIoU >= 57.91)
```

| Table I, Replica, 8 scenes, SLAM poses | mAcc [%] | f-mIoU [%] | source |
|---|---|---|---|
| paper, FindAnything | 48.80 | 62.91 | Table I, page 5 |
| ours, authors' evaluator | 47.67 | 62.03 | `logs/eval.log` |
| ours, own CPU evaluator (KD-tree, same maps) | 47.67 | 62.03 | `logs/preeval_cpu.log`, last line |
| ours, same, clouds with 1 cm voxels and every 4th frame | 47.77 | 62.06 | `logs/preeval_cpu_fine.log`, last line |

The paper gives no numbers per scene, so only the total can be compared. The low value of office1 is explained below. For orientation, other rows of the paper: ground
truth poses 48.87 / 62.71, one single map 47.57 / 61.37, every 10th frame 44.48 / 62.01. Our numbers are closer to the
single-map row than to the target row, so this run does not confirm the small differences between these variants.

Trajectory (no number in the paper; it says that the difference between SLAM and ground truth poses is negligible):
RMSE 0.6 to 4.2 cm after rigid alignment.

Time per scene: 805 to 1147 s, against a mean of 5 min 24 s in Table II (RTX 4500, full computer). Ours is not a speed
test: 2 CPUs on a shared machine.

### Why office1 is low (`docker/per_class.py`, made after the runs, only in the branch of the pull request)

The script repeats the evaluation on the CPU for each class and gives the same numbers as the authors' script for all
scenes. It also computes an upper limit: the f-mIoU if every mapped object had the class that most of its points have.

| scene | evaluated points | f-mIoU | upper limit |
|---|---|---|---|
| office0 | 172369 | 50.88 | 92.11 |
| office1 | 61606 | 24.11 | 92.93 |
| office2 | 148508 | 70.15 | 85.67 |
| office3 | 109125 | 63.46 | 83.41 |
| office4 | 69343 | 62.67 | 92.10 |
| room0 | 233954 | 73.80 | 88.43 |
| room1 | 188422 | 59.46 | 90.74 |
| room2 | 110317 | 75.72 | 85.87 |
| together | 1093644 | 62.03 | 88.62 |

The largest classes of office1:

| class | points | recall | IoU | taken as |
|---|---|---|---|---|
| blinds | 18953 (30.8 %) | 1.5 | 1.5 | desk 97 % |
| pillow | 15267 (24.8 %) | 83.3 | 55.9 | pillow 83 %, chair 11 % |
| blanket | 8314 (13.5 %) | 0.0 | 0.0 | pillow 79 %, tissue-paper 14 % |
| pillar | 6319 (10.3 %) | 0.7 | 0.7 | tissue-paper 51 %, desk 46 % |
| chair | 6035 (9.8 %) | 47.8 | 36.8 | chair 48 %, desk 38 % |

- Blinds, blanket and pillar have 55 % of the points and almost no correct one. They cost 54 of the 76 missing points of
  f-mIoU.
- **The wrong step is the choice of the class**, not the segments or the geometry: with the right class for each object,
  the same map would have 92.9. The points lie 1.0 cm (median) from the ground truth (blanket: 3.4 cm), and the trajectory error is 0.9 cm.
- The blinds and the pillar are almost black in the images (mean values of about 7 to 17 of 255 in five frames). The two
  large blinds objects have nearly the same similarity to "desk" and "blinds" (0.128 and 0.120; 0.136 and 0.121), while
  the three largest pillow objects have 0.27 to 0.31 for "pillow". In the five other scenes with blinds, their recall is 61 to
  100 %.
- **Our right images are not the direct cause**: the segments and the features come from camera 2 (`rgb2`, a link to the left
  images) and the depth from the iMAP files. The right images are used only by the SLAM part (camera poses and
  start of the submaps).
- **Our ground truth clouds are an unlikely cause**: with 1 cm voxels office1 has 24.13. The points labelled as blinds and
  pillar lie on one flat dark surface and one column in the images. The clouds of the authors were not compared.
- Not known: if office1 is also low in the paper, and if left images rendered by the authors' script (maybe with another
  brightness) would change it.
- office1 has only 5.6 % of all evaluated points, so its effect on the total is small.

## How to reproduce

An NVIDIA GPU with 8 GB, about 80 GB of disk.

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ethz-mrl__OKVIS2-X.git
cd ethz-mrl__OKVIS2-X
git -c url.https://github.com/.insteadOf=git@github.com: submodule update --init --recursive
docker build -t okvis2x .
docker build -t okvis2x-data -f docker/Dockerfile.data .

# inputs: iMAP Replica sequences (12 GB), then the stereo sequences (35 GB)
python3 docker/fetch_replica.py <data>/replica_src
docker run --rm --user $(id -u):$(id -g) -v <data>:/data okvis2x-data

# ground truth of the authors, if Google Drive allows it
docker run --rm --user $(id -u):$(id -g) -v <data>:/data okvis2x python3 docker/fetch_groundtruth.py /data/gt
# otherwise: download the archive linked in the Semantic-NeRF README (6.8 GB) as <data>/sem.zip and run
docker run --rm --user $(id -u):$(id -g) -v <data>:/data okvis2x \
    python3 docker/make_groundtruth.py /data/sem.zip /data/gt_rebuilt

# all 8 scenes and the evaluation; finished scenes are not repeated
docker run --rm --gpus all --user $(id -u):$(id -g) -v <data>:/data okvis2x
```

With `-e SCENES=office1 -e STAGES=run` one scene runs alone. With the clouds of the authors in `<data>/gt`, the last
command evaluates the finished maps again with them.

## Limitations / notes

- **Stand-in right images** and **stand-in ground truth clouds** (steps 5 and 6). The method, configuration and evaluation
  code are the authors'; these inputs are not. When Google Drive allows the download, the evaluation can be repeated in
  a few minutes without new runs. The archive of the authors was not compared with the rebuilt clouds.
- One run per scene. The paper mentions minor randomness; I did not measure it.
- Not tested: the "GT poses", "single map" and "every 10th frame" rows, the exploration experiments, the real drone
  experiments, SemanticKITTI, and the EuRoC and other results of the T-RO paper.
- The final version of `docker/run_demo.py` was copied onto the image that the complete Dockerfile had built (only
  this folder changed after that build).
- Possible small improvements for the authors: HTTPS addresses for the submodules, longer download limits in CMake, the two
  missing Python packages, one spelling of the scene names, and a mirror of the ground truth clouds. The evaluation README
  names `replica-imap-stereo.sh`; the file is `.py`. It does not say that the option `-c` (copy depth) is needed.
- The numbers above are for commit a246c7a. The default branch has changed much since then, see below.

## Test of this branch

26 December 2026, on 612af35 (default branch of 23 December, with a new supereight2, a new dataset reader and changes in
the estimator), with these Docker files, 3 CPUs, 24 GB of memory and an RTX 3090:

- The image builds without changes (about 30 minutes with 3 jobs, everything downloaded again). Then the branch was
  cloned to a new folder and built again; the compiled layers came from the cache of the first build.
- One scene, office1, once: exit code 0, 3 submaps, 506 s, trajectory RMSE 0.92 cm, mAcc 41.30, f-mIoU 23.43 (tested
  commit: 41.13 and 24.11). The demo ends with FAIL, as always with fewer than 8 scenes. **The other seven scenes were not
  run with this version**, so there is no total for it.
- **The alignment in the evaluation does not fit this version.** `replica_eval_sem.py` moves the ground truth into the
  camera frame of image 2 (`gt_poses2[2]`). At a246c7a this is right: the first state of all 8 trajectories belongs to
  image 2. At 612af35 the first state belongs to image 0. The median distance between map and ground truth of office1
  grows from 1.0 cm to 3.3 cm. With image 0 it is 1.1 cm, and the result is mAcc 40.83, f-mIoU 23.88.
  - In office1 the effect is small. To estimate it for all scenes, the 8 finished maps of a246c7a were evaluated on the CPU
    with a wrong image, two images later (4 instead of 2): 46.06 / 60.40 instead of 47.67 / 62.03. The camera moves 1 to
    7 cm between images 0 and 2.
  - A possible change takes the image from the first time stamp of the trajectory:
    ```python
    trajectory = os.path.join(args.results_path, scene_id, 'okvis2-slam-final_trajectory.csv')
    first_stamp = np.genfromtxt(trajectory, delimiter=',', skip_header=True)[0, 0]
    gt_alignment = gt_poses2[round(first_stamp / 1e8)].inverse()  # 10 Hz, stamps in ns
    ```
    With it, the authors' script gives 40.83 / 23.88 for the new map of office1, and unchanged values (47.67 / 62.03) for the 8 maps of a246c7a.
    The image does not contain this change. `docker/per_class.py` has the variable `ALIGN_FRAME` for it.
- Networks: a second run of `cmake` downloads `stereo-indoor-sigma.pt` and `esam-model-original.pt` again, because
  `file(RENAME ...)` has moved them. Without a network connection the run stops, and `depth-model.pt` and `esam-model.pt`
  have 0 bytes afterwards. With `configure_file(... COPYONLY)` instead, two more runs worked offline.
- `requirements.txt` without torch in a clean Python 3.10: plotly is installed (with open3d), scipy and pandas are not.
- `docker/make_stereo.py` was only started without data (a comment changed), and `docker/fetch_replica.py` and
  `docker/make_groundtruth.py` were not run again. The stereo sequences and the clouds of the first runs were used.

## Reviewer note (2026-12-26)

- The eight run logs, the evaluation output (`results.json`) and the separate CPU evaluator were compared: each scene was run to the end once, and both evaluators give 47.67 / 62.03. The paper's values (48.80 / 62.91) were read again in the text of Table I. The criterion file is older than the first run, and no tracked file of the repository is changed.
- The largest gap in the evidence is the ground truth: it was rebuilt here, not compared with the authors' clouds. office1 (f-mIoU 24.1) is far below the other scenes; the paper gives no value per scene, so it is not known whether that is normal.
- The result stays **partial**: two inputs are stand-ins and one row of Table I was tested.
