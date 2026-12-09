# Visual odometry and localization

## Two-frame pose estimation

ORB identifies keypoints and binary descriptors. Hamming-distance matching and a nearest/second-nearest ratio test filter candidate correspondences. RANSAC estimates the calibrated essential matrix, after which OpenCV recovers relative rotation and translation direction.

The relative transform maps points from the first camera coordinate system into the second. Translation magnitude cannot be determined from monocular two-view observations.

## Sequential transform composition

The experimental sequence command composes world-to-camera transforms:

`R_new = R_relative R_previous`

`t_new = R_relative t_previous + t_relative`

The camera center in world coordinates is `C = -R^T t`.

The exported coordinates are not metric because the implementation assumes a unit baseline for every relative translation. Error compounds across successive frames.

## PnP localization

Given known world landmarks `X_i`, pixel observations `u_i`, and camera intrinsics `K`, PnP estimates `R, t` such that the projected landmarks match observed pixels. RANSAC rejects incorrect 3D-to-2D associations.

Unlike two-view essential-matrix motion, PnP can inherit the map's established scale, provided the 3D landmarks are consistent. This module is implemented but not yet integrated into a persistent tracking map.

## What is required for SLAM?

A full visual SLAM system needs more than repeated pose estimates: persistent landmark identities, stable tracking, keyframe management, mapping, optimization, relocalization, and often loop closure.

Current code demonstrates two-view odometry, naive sequential composition, and a separately tested PnP building block. Do not interpret it as a finished SLAM implementation.

## Failure conditions

- Almost pure camera rotation: insufficient parallax for stable triangulation.
- Planar or repeated texture: ambiguous matches and degeneracy.
- Moving objects: correspondences violate rigid-scene assumptions.
- Low illumination or motion blur: few reliable ORB features.
- Long sequences: uncorrected drift and accumulating scale errors.
