#include "pnp.hpp"

#include <opencv2/calib3d.hpp>

#include <stdexcept>


PnPResult estimateCameraPose(
    const std::vector<cv::Point3f>& worldPoints,
    const std::vector<cv::Point2f>& imagePoints,
    const cv::Mat& intrinsics,
    double reprojectionThreshold
) {
    if (worldPoints.size() != imagePoints.size() || worldPoints.size() < 6) {
        throw std::invalid_argument("PnP requires at least six paired landmarks.");
    }

    if (intrinsics.rows != 3 || intrinsics.cols != 3 ||
        intrinsics.type() != CV_64F) {
        throw std::invalid_argument("Intrinsics must be a 3x3 CV_64F matrix.");
    }

    if (reprojectionThreshold <= 0.0) {
        throw std::invalid_argument("Reprojection threshold must be positive.");
    }

    cv::Mat rotationVector;
    cv::Mat translation;
    cv::Mat inlierIndices;

    const bool solved = cv::solvePnPRansac(
        worldPoints,
        imagePoints,
        intrinsics,
        cv::noArray(),
        rotationVector,
        translation,
        false,
        100,
        static_cast<float>(reprojectionThreshold),
        0.99,
        inlierIndices,
        cv::SOLVEPNP_ITERATIVE
    );

    if (!solved || inlierIndices.rows < 6) {
        throw std::runtime_error("Not enough reliable 3D-to-2D correspondences.");
    }

    PnPResult result;
    cv::Rodrigues(rotationVector, result.rotation);
    result.translation = translation;
    result.inlierCount = inlierIndices.rows;
    result.observationCount = static_cast<int>(worldPoints.size());

    return result;
}
