#include "visual_odometry.hpp"
#include <opencv2/calib3d.hpp>
#include <iostream>
#include <random>
int main() {
    cv::Mat K=(cv::Mat_<double>(3,3)<<700.,0.,320.,0.,700.,240.,0.,0.,1.);
    cv::Mat R;
    cv::Rodrigues((cv::Mat_<double>(3,1)<<.01,-.06,.02),R);
    cv::Mat t=(cv::Mat_<double>(3,1)<<.5,.01,.02);
    std::mt19937 random(19);
    std::uniform_real_distribution<double> xy(-1.,1.),z(3.,7.);
    std::vector<cv::Point2f> a,b;
    for(int i=0;i<160;i++){
        cv::Mat X=(cv::Mat_<double>(3,1)<<xy(random),xy(random),z(random));
        cv::Mat X2=R*X+t, q0=K*X,q1=K*X2;
        a.emplace_back(q0.at<double>(0)/q0.at<double>(2),q0.at<double>(1)/q0.at<double>(2));
        b.emplace_back(q1.at<double>(0)/q1.at<double>(2),q1.at<double>(1)/q1.at<double>(2));
    }
    try {
        auto result=estimateRelativePose(a,b,K,.5);
        auto cosine=result.t.dot(t)/cv::norm(t);
        if(result.inliers<130||cosine<.9){
            std::cerr<<"Inliers "<<result.inliers<<", alignment "<<cosine<<"\n";
            return 1;
        }
    }catch(const std::exception& e){
        std::cerr<<e.what()<<"\n";return 1;
    }
    return 0;
}
