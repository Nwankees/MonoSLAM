#include "visual_odometry.hpp"

#include <opencv2/imgcodecs.hpp>

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>


// This is sequential two-view visual odometry, not full SLAM.
// Every relative translation has an arbitrary unit baseline.
// The resulting trajectory has NO metric scale and drifts over time.
int main(int argc, char** argv) {
    if (argc != 7) {
        std::cerr
            << "Usage: mono_sequence image_dir output.csv fx fy cx cy\n";
        return 2;
    }

    try {
        const std::filesystem::path inputDirectory(argv[1]);
        const std::string outputPath = argv[2];

        if (!std::filesystem::is_directory(inputDirectory)) {
            throw std::invalid_argument("Input must be a directory of images.");
        }

        const double fx = std::stod(argv[3]);
        const double fy = std::stod(argv[4]);
        const double cx = std::stod(argv[5]);
        const double cy = std::stod(argv[6]);

        if (fx <= 0.0 || fy <= 0.0) {
            throw std::invalid_argument("Camera focal lengths must be positive.");
        }

        const cv::Mat intrinsics = (
            cv::Mat_<double>(3, 3) <<
            fx, 0.0, cx,
            0.0, fy, cy,
            0.0, 0.0, 1.0
        );

        std::vector<std::filesystem::path> imageFiles;
        for (const auto& entry : std::filesystem::directory_iterator(inputDirectory)) {
            if (!entry.is_regular_file()) {
                continue;
            }

            std::string extension = entry.path().extension().string();
            std::transform(
                extension.begin(), extension.end(), extension.begin(),
                [](unsigned char letter) { return static_cast<char>(std::tolower(letter)); }
            );

            if (extension == ".jpg" || extension == ".jpeg" ||
                extension == ".png" || extension == ".bmp") {
                imageFiles.push_back(entry.path());
            }
        }

        std::sort(imageFiles.begin(), imageFiles.end());
        if (imageFiles.size() < 2) {
            throw std::invalid_argument("At least two images are needed.");
        }

        std::ofstream output(outputPath);
        if (!output) {
            throw std::runtime_error("Could not create trajectory CSV.");
        }
        output << "frame,x,y,z,inliers\n";
        output << "0,0,0,0,0\n";

        cv::Mat worldToCameraRotation = cv::Mat::eye(3, 3, CV_64F);
        cv::Mat worldToCameraTranslation = cv::Mat::zeros(3, 1, CV_64F);
        cv::Mat previousImage = cv::imread(imageFiles.front().string());

        if (previousImage.empty()) {
            throw std::runtime_error("Could not read first frame.");
        }

        for (size_t frameIndex = 1; frameIndex < imageFiles.size(); ++frameIndex) {
            cv::Mat currentImage = cv::imread(imageFiles[frameIndex].string());
            if (currentImage.empty()) {
                throw std::runtime_error(
                    "Could not read frame: " + imageFiles[frameIndex].string()
                );
            }

            const PoseEstimate relativePose = estimateFromImages(
                previousImage,
                currentImage,
                intrinsics
            );

            // Composition of transforms from world coordinates to camera coordinates.
            worldToCameraTranslation =
                relativePose.R * worldToCameraTranslation + relativePose.t;
            worldToCameraRotation = relativePose.R * worldToCameraRotation;

            // Convert the world-to-camera transform into the camera center in world space.
            const cv::Mat cameraCenter =
                -worldToCameraRotation.t() * worldToCameraTranslation;

            output << frameIndex << ","
                   << cameraCenter.at<double>(0) << ","
                   << cameraCenter.at<double>(1) << ","
                   << cameraCenter.at<double>(2) << ","
                   << relativePose.inliers << "\n";

            previousImage = currentImage;
        }

        std::cout << "Wrote " << imageFiles.size() << " poses to " << outputPath << "\n";
        std::cout << "Warning: each frame uses an arbitrary translation scale.\n";
        std::cout << "This trajectory is not suitable for metric accuracy evaluation.\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "Error: " << error.what() << "\n";
        return 1;
    }
}
