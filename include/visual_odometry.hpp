#pragma once

#include <opencv2/core.hpp>

#include <vector>


// Relative pose from two calibrated views.
// Translation magnitude cannot be estimated without additional scale cues.
struct PoseEstimate {
    cv::Mat R;
    cv::Mat t;

    int correspondences = 0;
    int inliers = 0;
};


PoseEstimate estimateRelativePose(
    const std::vector<cv::Point2f>& firstPoints,
    const std::vector<cv::Point2f>& secondPoints,
    const cv::Mat& intrinsics,
    double thresholdPixels = 1.5
);


PoseEstimate estimateFromImages(
    const cv::Mat& firstImage,
    const cv::Mat& secondImage,
    const cv::Mat& intrinsics
);
