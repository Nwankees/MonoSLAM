#include "visual_odometry.hpp"
#include <opencv2/imgcodecs.hpp>
#include <iostream>
#include <stdexcept>
int main(int argc,char** argv) {
    if(argc!=7) {
        std::cerr<<"Usage: mono_vo first.jpg second.jpg fx fy cx cy\n";
        return 2;
    }
    try {
        const double fx=std::stod(argv[3]),fy=std::stod(argv[4]);
        const double cx=std::stod(argv[5]),cy=std::stod(argv[6]);
        if(fx<=0||fy<=0)throw std::invalid_argument("Invalid focal lengths");
        cv::Mat K=(cv::Mat_<double>(3,3)<<fx,0.,cx,0.,fy,cy,0.,0.,1.);
        const auto p=estimateFromImages(cv::imread(argv[1]),cv::imread(argv[2]),K);
        std::cout<<"Inliers: "<<p.inliers<<"/"<<p.correspondences<<"\n";
        std::cout<<"Rotation: "<<p.R<<"\nTranslation direction: "<<p.t<<"\n";
        std::cout<<"Warning: translation scale is not determined by two-view geometry.\n";
        return 0;
    }catch(const std::exception& e) {
        std::cerr<<"Error: "<<e.what()<<"\n";return 1;
    }
}
