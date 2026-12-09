#pragma once

#include <opencv2/core.hpp>

#include <vector>


// Camera pose mapping 3D world coordinates to 2D image observations.
struct PnPResult {
    cv::Mat rotation;
    cv::Mat translation;
    int inlierCount = 0;
    int observationCount = 0;
};


// Estimate a calibrated camera pose with RANSAC.
// Returned transform maps world coordinates into camera coordinates.
PnPResult estimateCameraPose(
    const std::vector<cv::Point3f>& worldPoints,
    const std::vector<cv::Point2f>& imagePoints,
    const cv::Mat& intrinsics,
    double reprojectionThreshold = 3.0
);
