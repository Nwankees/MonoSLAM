# MonoSLAM

C++17 visual-odometry experiments based on calibrated image correspondences.

**Status:** Two-frame odometry and an experimental sequential trajectory estimator. This is **not yet full SLAM**.

## Build

Install CMake 3.16+, a C++17 compiler, and OpenCV 4 with its C++ headers and libraries.

```bash
cmake -S . -B build
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
```

## Run

Estimate relative pose between two images:

```bash
./build/mono_vo frame_001.jpg frame_002.jpg 700 700 320 240
```

Process a folder of sequential, lexicographically sorted image frames:

```bash
./build/mono_sequence frames/ trajectory.csv 700 700 320 240
```

On Windows, the executables may be under `build/Release/`.

All camera intrinsics shown here are examples, **not calibrated values**.

## Current implementation

- ORB feature detection and ratio-test matching.
- Essential matrix estimation with RANSAC.
- Relative rotation and translation direction recovery.
- Frame-by-frame relative transform composition into a CSV trajectory.
- RANSAC-based PnP camera localization from known 3D landmarks and matched 2D observations.
- Synthetic relative pose regression test.
