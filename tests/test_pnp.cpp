#include "pnp.hpp"

#include <opencv2/calib3d.hpp>

#include <cmath>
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
        cv::Mat_<double>(3, 1) << 0.03, -0.04, 0.02
    );
    const cv::Mat translation = (
        cv::Mat_<double>(3, 1) << 0.3, -0.15, 0.1
    );

    cv::Mat expectedRotation;
    cv::Rodrigues(rotationVector, expectedRotation);

    std::mt19937 generator(42);
    std::uniform_real_distribution<float> xy(-1.0f, 1.0f);
    std::uniform_real_distribution<float> z(3.0f, 7.0f);

    std::vector<cv::Point3f> worldPoints;
    std::vector<cv::Point2f> imagePoints;

    for (int i = 0; i < 100; ++i) {
        const cv::Point3f point(xy(generator), xy(generator), z(generator));
        const cv::Mat world = (
            cv::Mat_<double>(3, 1) << point.x, point.y, point.z
        );
        const cv::Mat camera = expectedRotation * world + translation;
        const cv::Mat projected = intrinsics * camera;

        cv::Point2f pixel(
            projected.at<double>(0) / projected.at<double>(2),
            projected.at<double>(1) / projected.at<double>(2)
        );

        // Deliberately corrupt a few matches to exercise RANSAC.
        if (i % 13 == 0) {
            pixel.x += 100.0f;
            pixel.y -= 75.0f;
        }

        worldPoints.push_back(point);
        imagePoints.push_back(pixel);
    }

    try {
        const PnPResult result = estimateCameraPose(
            worldPoints,
            imagePoints,
            intrinsics
        );

        const double rotationError = cv::norm(
            result.rotation, expectedRotation, cv::NORM_L2
        );
        const double translationError = cv::norm(
            result.translation, translation, cv::NORM_L2
        );

        if (result.inlierCount < 85 ||
            rotationError > 0.01 ||
            translationError > 0.05) {
            std::cerr << "PnP regression failed. Inliers: "
                      << result.inlierCount << "\n";
            return 1;
        }
    } catch (const std::exception& error) {
        std::cerr << "PnP test failed: " << error.what() << "\n";
        return 1;
    }

    std::cout << "Synthetic PnP localization test passed.\n";
    return 0;
}
