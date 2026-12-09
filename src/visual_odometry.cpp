#include "visual_odometry.hpp"

#include <opencv2/calib3d.hpp>
#include <opencv2/features2d.hpp>
#include <opencv2/imgproc.hpp>

#include <stdexcept>
#include <vector>


PoseEstimate estimateRelativePose(
    const std::vector<cv::Point2f>& firstPoints,
    const std::vector<cv::Point2f>& secondPoints,
    const cv::Mat& intrinsics,
    double thresholdPixels
) {
    if (firstPoints.size() != secondPoints.size() || firstPoints.size() < 8) {
        throw std::invalid_argument("At least eight paired points are required.");
    }

    if (intrinsics.rows != 3 || intrinsics.cols != 3 ||
        intrinsics.type() != CV_64F) {
        throw std::invalid_argument("Intrinsics must be a 3x3 CV_64F matrix.");
    }

    cv::Mat inlierMask;

    const cv::Mat essential = cv::findEssentialMat(
        firstPoints,
        secondPoints,
        intrinsics,
        cv::RANSAC,
        0.999,
        thresholdPixels,
        inlierMask
    );

    if (essential.empty()) {
        throw std::runtime_error("Could not estimate the essential matrix.");
    }

    PoseEstimate estimate;
    estimate.correspondences = static_cast<int>(firstPoints.size());

    estimate.inliers = cv::recoverPose(
        essential,
        firstPoints,
        secondPoints,
        intrinsics,
        estimate.R,
        estimate.t,
        inlierMask
    );

    if (estimate.inliers < 8) {
        throw std::runtime_error("Too few inliers to recover camera pose.");
    }

    return estimate;
}


PoseEstimate estimateFromImages(
    const cv::Mat& firstImage,
    const cv::Mat& secondImage,
    const cv::Mat& intrinsics
) {
    if (firstImage.empty() || secondImage.empty()) {
        throw std::invalid_argument("Could not load input images.");
    }

    cv::Mat firstGray;
    cv::Mat secondGray;

    if (firstImage.channels() == 3) {
        cv::cvtColor(firstImage, firstGray, cv::COLOR_BGR2GRAY);
    } else {
        firstGray = firstImage;
    }

    if (secondImage.channels() == 3) {
        cv::cvtColor(secondImage, secondGray, cv::COLOR_BGR2GRAY);
    } else {
        secondGray = secondImage;
    }

    const auto detector = cv::ORB::create(3500);

    std::vector<cv::KeyPoint> firstKeypoints;
    std::vector<cv::KeyPoint> secondKeypoints;
    cv::Mat firstDescriptors;
    cv::Mat secondDescriptors;

    detector->detectAndCompute(
        firstGray, cv::noArray(), firstKeypoints, firstDescriptors
    );
    detector->detectAndCompute(
        secondGray, cv::noArray(), secondKeypoints, secondDescriptors
    );

    if (firstDescriptors.empty() || secondDescriptors.empty()) {
        throw std::runtime_error("Not enough ORB features to match images.");
    }

    cv::BFMatcher matcher(cv::NORM_HAMMING);
    std::vector<std::vector<cv::DMatch>> matchCandidates;

    matcher.knnMatch(firstDescriptors, secondDescriptors, matchCandidates, 2);

    std::vector<cv::Point2f> firstPoints;
    std::vector<cv::Point2f> secondPoints;

    for (const auto& pair : matchCandidates) {
        if (pair.size() != 2) {
            continue;
        }

        const auto& best = pair[0];
        const auto& alternative = pair[1];

        if (best.distance >= 0.75f * alternative.distance) {
            continue;
        }

        firstPoints.push_back(firstKeypoints[best.queryIdx].pt);
        secondPoints.push_back(secondKeypoints[best.trainIdx].pt);
    }

    return estimateRelativePose(firstPoints, secondPoints, intrinsics);
}
