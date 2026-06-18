#include "visual_odometry.hpp"

#include <opencv2/imgcodecs.hpp>

#include <exception>
#include <iostream>
#include <stdexcept>
#include <string>


int main(int argc, char** argv) {
    if (argc != 7) {
        std::cerr
            << "Usage: mono_vo first.jpg second.jpg fx fy cx cy\n";
        return 2;
    }

    try {
        const double focalX = std::stod(argv[3]);
        const double focalY = std::stod(argv[4]);
        const double centerX = std::stod(argv[5]);
        const double centerY = std::stod(argv[6]);

        if (focalX <= 0.0 || focalY <= 0.0) {
            throw std::invalid_argument("Focal lengths must be positive.");
        }

        const cv::Mat intrinsics = (
            cv::Mat_<double>(3, 3) <<
            focalX, 0.0, centerX,
            0.0, focalY, centerY,
            0.0, 0.0, 1.0
        );

        const cv::Mat firstImage = cv::imread(argv[1]);
        const cv::Mat secondImage = cv::imread(argv[2]);

        const PoseEstimate pose = estimateFromImages(
            firstImage,
            secondImage,
            intrinsics
        );

        std::cout << "Inliers: "
                  << pose.inliers << "/" << pose.correspondences << "\n";
        std::cout << "Relative rotation: " << pose.R << "\n";
        std::cout << "Translation direction: " << pose.t << "\n";
        std::cout << "Translation magnitude cannot be recovered "
                  << "from two monocular views.\n";

        return 0;
    } catch (const std::exception& error) {
        std::cerr << "Error: " << error.what() << "\n";
        return 1;
    }
}
