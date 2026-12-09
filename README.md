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

## Known limitations

Monocular camera motion has unknown metric translation scale. The sequence experiment assumes a unit step at each pair, which creates an arbitrary and generally inconsistent trajectory. Low-parallax scenes, moving objects and feature-poor frames can fail. There is no persistent map, relocalization, PnP, loop closure or global optimization.

This code has not yet been compiled in the authoring environment because OpenCV C++ development libraries are unavailable there. Run CMake/CTest before relying on it.

## Next milestones

1. Validate with real calibrated image sequences.
2. Implement persistent landmarks and frame-to-map tracking.
3. Add keyframe selection, triangulation and PnP.
4. Implement local bundle adjustment and quantitative benchmark evaluation.

## Interview notes

Study epipolar geometry, RANSAC, essential-matrix decomposition, monocular scale ambiguity, landmark triangulation and drift.
