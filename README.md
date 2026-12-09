# MonoSLAM

**Status: C++ two-frame visual odometry baseline; not yet a full SLAM system.**

## Build and test
Requires C++17, CMake 3.16+, and OpenCV 4 **C++ development libraries**.

```bash
cmake -S . -B build
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
# Linux single-config builds:
./build/mono_vo first.jpg second.jpg 700 700 320 240
```
Use measured camera intrinsics, not the example placeholder values.

## Implemented
- ORB feature matching and ratio filtering.
- Essential matrix estimation with RANSAC.
- Relative rotation and translation-direction estimation from correspondences.
- Synthetic two-view geometric consistency test.

## Not implemented
Continuous frame tracking, map maintenance, triangulated landmark persistence, keyframes, PnP localization, bundle adjustment, loop closure and drift evaluation. Monocular translation magnitude cannot be recovered without additional scale constraints.

## Verification
Python project tests were run locally for the companion repositories. **This C++ project has not yet been compiled in the authoring environment** because OpenCV C++ headers/libraries are not installed there; run CMake/CTest on a machine with OpenCV development dependencies.

## Next milestones
Sequential tracking, triangulation and parallax checks, persistent landmarks and PnP, keyframes, pose optimization, KITTI/TUM evaluations.

## Interview study
Explain monocular scale ambiguity, essential-matrix pose decomposition, RANSAC failure modes, PnP vs essential-matrix estimation, and why two-frame VO is not SLAM.
