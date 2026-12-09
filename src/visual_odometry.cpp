#include "visual_odometry.hpp"
#include <opencv2/calib3d.hpp>
#include <opencv2/features2d.hpp>
#include <opencv2/imgproc.hpp>
#include <stdexcept>
PoseEstimate estimateRelativePose(const std::vector<cv::Point2f>& a,
                                  const std::vector<cv::Point2f>& b,
                                  const cv::Mat& K,double threshold_px) {
    if (a.size()!=b.size()||a.size()<8)
        throw std::invalid_argument("Need >=8 paired pixel observations");
    if (K.rows!=3||K.cols!=3||K.type()!=CV_64F)
        throw std::invalid_argument("K must be 3x3 CV_64F");
    cv::Mat mask;
    auto E=cv::findEssentialMat(a,b,K,cv::RANSAC,.999,threshold_px,mask);
    if(E.empty())throw std::runtime_error("Essential matrix estimation failed");
    PoseEstimate result;
    result.correspondences=static_cast<int>(a.size());
    result.inliers=cv::recoverPose(E,a,b,K,result.R,result.t,mask);
    if(result.inliers<8)throw std::runtime_error("Too few pose inliers");
    return result;
}
PoseEstimate estimateFromImages(const cv::Mat& a,const cv::Mat& b,const cv::Mat& K) {
    if(a.empty()||b.empty())throw std::invalid_argument("Unreadable image");
    cv::Mat g0,g1;
    if(a.channels()==3)cv::cvtColor(a,g0,cv::COLOR_BGR2GRAY);else g0=a;
    if(b.channels()==3)cv::cvtColor(b,g1,cv::COLOR_BGR2GRAY);else g1=b;
    auto orb=cv::ORB::create(3500);
    std::vector<cv::KeyPoint> k0,k1;cv::Mat d0,d1;
    orb->detectAndCompute(g0,cv::noArray(),k0,d0);
    orb->detectAndCompute(g1,cv::noArray(),k1,d1);
    if(d0.empty()||d1.empty())throw std::runtime_error("Insufficient features");
    cv::BFMatcher matcher(cv::NORM_HAMMING);
    std::vector<std::vector<cv::DMatch>> pairs;
    matcher.knnMatch(d0,d1,pairs,2);
    std::vector<cv::Point2f> x,y;
    for(auto& pair:pairs)
        if(pair.size()==2&&pair[0].distance<.75f*pair[1].distance) {
            x.push_back(k0[pair[0].queryIdx].pt);
            y.push_back(k1[pair[0].trainIdx].pt);
        }
    return estimateRelativePose(x,y,K);
}
