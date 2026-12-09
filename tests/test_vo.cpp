#include "visual_odometry.hpp"

#include <opencv2/calib3d.hpp>

#include <iostream>
#include <random>
#include <vector>


int main() {
    const cv::Mat intrinsics = (
        cv::Mat_<double>(3, 3) <<
        700.0, 0.0, 320.0,
        0.0, 700.0, 240.0,
        0.0, 0.0, 1.0
    );

    const cv::Mat rotationVector = (
        cv::Mat_<double>(3, 1) << 0.01, -0.06, 0.02
    );
    const cv::Mat translation = (
        cv::Mat_<double>(3, 1) << 0.5, 0.01, 0.02
    );

    cv::Mat rotation;
    cv::Rodrigues(rotationVector, rotation);

    std::mt19937 generator(19);
    std::uniform_real_distribution<double> xy(-1.0, 1.0);
    std::uniform_real_distribution<double> depth(3.0, 7.0);

    std::vector<cv::Point2f> firstPixels;
    std::vector<cv::Point2f> secondPixels;

    for (int i = 0; i < 160; ++i) {
        const cv::Mat point = (
            cv::Mat_<double>(3, 1) <<
            xy(generator), xy(generator), depth(generator)
        );

        const cv::Mat movedPoint = rotation * point + translation;
        const cv::Mat projectedFirst = intrinsics * point;
        const cv::Mat projectedSecond = intrinsics * movedPoint;

        firstPixels.emplace_back(
            projectedFirst.at<double>(0) / projectedFirst.at<double>(2),
            projectedFirst.at<double>(1) / projectedFirst.at<double>(2)
        );
        secondPixels.emplace_back(
            projectedSecond.at<double>(0) / projectedSecond.at<double>(2),
            projectedSecond.at<double>(1) / projectedSecond.at<double>(2)
        );
    }

    try {
        const PoseEstimate estimate = estimateRelativePose(
            firstPixels,
            secondPixels,
            intrinsics,
            0.5
        );

        const double directionSimilarity =
            estimate.t.dot(translation) / cv::norm(translation);

        if (estimate.inliers < 130 || directionSimilarity < 0.9) {
            std::cerr << "Pose regression failed. Inliers: "
                      << estimate.inliers << ", direction similarity: "
                      << directionSimilarity << "\n";
            return 1;
        }
    } catch (const std::exception& error) {
        std::cerr << "Pose regression failed: " << error.what() << "\n";
        return 1;
    }

    std::cout << "Synthetic relative-pose test passed.\n";
    return 0;
}
