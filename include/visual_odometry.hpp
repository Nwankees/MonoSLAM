#pragma once
#include <opencv2/core.hpp>
#include <vector>
struct PoseEstimate {
    cv::Mat R; // relative rotation
    cv::Mat t; // translation direction, scale unknown
    int correspondences=0;
    int inliers=0;
};
PoseEstimate estimateRelativePose(const std::vector<cv::Point2f>& a,
                                  const std::vector<cv::Point2f>& b,
                                  const cv::Mat& K,double threshold_px=1.5);
PoseEstimate estimateFromImages(const cv::Mat& a,const cv::Mat& b,const cv::Mat& K);
