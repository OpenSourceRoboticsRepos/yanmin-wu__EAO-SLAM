# CLAUDE.md

## What this is

EAO-SLAM (Wu et al., IROS 2020): monocular object SLAM built on ORB-SLAM2 plus the
semi-dense mapping / line reconstruction of *semidense-lines*. 2D object detections (YOLO,
supplied offline in `data/yolo_txts.tar.gz`) are associated with map objects by an ensemble
of parametric (t-test on object centroids) and non-parametric (Wilcoxon on object points)
tests; object points are cleaned with an isolation forest, and each object gets a cuboid
(size + yaw, the yaw refined by line alignment) or a quadric. The released code only
supports the TUM RGB-D sequence `fr3_long_office_household`.

## Build (native, as upstream)

Ubuntu 16.04-era stack: OpenCV 3.x, Eigen 3.2, Pangolin, CGAL, Boost, LAPACK/BLAS, OpenMP.
`build.sh` builds `Thirdparty/DBoW2`, `Thirdparty/g2o`, `Thirdparty/Line3Dpp`, untars the
YOLO detections and builds `lib/libORB_SLAM2.so` plus `Examples/Monocular/mono_tum`.
`Thirdparty/EDLines` and `Thirdparty/EDTest` are prebuilt static libraries (OpenCV C API).
The vocabulary `Vocabulary/ORBvoc.bin` is in the repository.

## Run

Run from the repository root (paths `./data/...`, `Vocabulary/...` are relative):

    ./Examples/Monocular/mono_tum <mode> <path to rgbd_dataset_freiburg3_long_office_household>

Modes: `LineAndiForest`, `iForest`, `None` (object size/orientation experiments),
`NA`, `IoU`, `NP`, `EAO` (data association experiments) use the 405-frame subset
`data/rgb_seq_pose.txt`; `Full` uses `data/rgb_full_demo.txt` (2582 frames).
The ground-truth pose of the first frame (`data/groundtruth.txt`) fixes the ground plane.
`Examples/Monocular/TUM3.yaml` holds the camera intrinsics.

## Architecture

- `src/System.cc`, `Tracking.cc`, `LocalMapping.cc`, `LoopClosing.cc`, ...: ORB-SLAM2.
- `src/Tracking.cc`: reads `data/yolo_txts/<timestamp>.txt` per frame, builds `Object_2D`,
  runs data association and object creation (`Object.cc`).
- `src/Object.cc`: `Object_2D`, `Object_Map` (data association IoU / NP / t-test / ensemble,
  isolation forest, cuboid fitting, yaw by line alignment, object merging).
- `src/detect_3d_cuboid`, `src/line_detect`: from CubeSLAM (cuboid proposals, LSD lines).
- `src/ProbabilityMapping.cc`, `LineDetector.cc`, `Modeler.cc`, `src/CARV`: semi-dense
  mapping, Line3D++ line reconstruction and surface modelling from semidense-lines;
  run after the sequence ends (`ProbabilityMapping::Run`).
- `src/Viewer.cc`, `MapDrawer.cc`, `FrameDrawer.cc`: Pangolin + OpenCV windows.
- `eval/*.m`: MATLAB scripts for the point-cloud accuracy evaluation (needs external data).

## Docker (replication)

- `Dockerfile`: Ubuntu 18.04 (OpenCV 3.2, Eigen 3.3, CGAL 4.11), Pangolin v0.5 from source.
  Build fixes applied only inside the image:
  - `docker/compat-launcher.sh` (CMake compiler launcher): force-includes `<iostream>`/`<numeric>`,
    replaces `-march=native` by generic x86-64 and caps Eigen alignment at 16 bytes
    (Eigen 3.3 + AVX alignment otherwise crashes in `Frame::operator=` / g2o BA / Line3D++).
  - `-DCGAL_DONT_OVERRIDE_CMAKE_FLAGS=ON` so CGAL does not wipe the project's compile flags.
  - `docker/patches/demo-fixes.patch`: `System::Shutdown()` also stops the viewer thread
    (upstream commented it out, so the program never returned); `System::GetMap()`;
    `LocalMapping`'s object functions take `Map::mMutexMapUpdate`, which Tracking holds while
    it edits the objects (data race, crashed in `Object_Map::WhetherMergeTwoMapObjs`);
    the initial-frame ground-truth lookup falls back to the nearest pose (exact 1/100 s match
    failed for some frames, then `cv::gemm` aborted, e.g. in `Full` mode);
    `EAO_SKIP_LINE3DPP=1` skips the final Line3D++ 3D-line reconstruction (and the timing
    summary that reads it), which aborts with heap corruption in `get3DlineFromCluster`.
- `docker/demo/eao_demo.cc`: same loop as `mono_tum`, writes `KeyFrameTrajectory.txt`,
  `objects.txt` (objects that pass the viewer's filter) to `$EAO_OUT_DIR`.
- `docker/demo/run_demo.sh [mode]`: runs `eao_demo` inside Xvfb, then
  `docker/demo/evaluate.py` (keyframe ATE after Sim3 alignment vs TUM ground truth, object
  list with COCO class names) and prints `[demo] RESULT: PASS|FAIL`.

      docker build -t eao-slam .
      docker run --rm -v <data>:/data:ro eao-slam                         # Full demo
      docker run --rm -v <data>:/data:ro eao-slam ./docker/demo/run_demo.sh EAO

  `<data>` must contain the extracted `rgbd_dataset_freiburg3_long_office_household/`.
