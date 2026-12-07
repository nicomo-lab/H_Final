#pragma once
#include "lane_vision.hpp"
#include <string>

namespace dtlane {
// GroundProjector performs H*[normalized_x,normalized_y,1]. The point
// rectification below implements the five-coefficient pinhole distortion model.
class GroundProjector {
    cv::Matx33d homography_=cv::Matx33d::eye();
    cv::Matx33d intrinsics_=cv::Matx33d::eye();
    cv::Vec<double,5> distortion_{};
    bool normalized_=false;
    double lane_width_=1;
public:
    void approximate(cv::Matx33d pixel_homography) {
        homography_=pixel_homography;normalized_=false;lane_width_=1;
    }
    void load(const std::string& filename) {
        cv::FileStorage storage(filename,cv::FileStorage::READ);
        if(!storage.isOpened())throw std::runtime_error("Cannot open lane camera calibration");
        int width=0,height=0;storage["image_width"]>>width;storage["image_height"]>>height;
        if(width!=384||height!=216)throw std::runtime_error("Calibration must describe 384x216 frames");
        cv::Mat h,k,d;double lane_width=0;
        storage["H"]>>h;storage["K"]>>k;storage["D"]>>d;storage["lane_width"]>>lane_width;
        if(h.rows!=3||h.cols!=3||k.rows!=3||k.cols!=3||d.total()!=5||lane_width<=0)
            throw std::runtime_error("Calibration requires H, K, five D coefficients and lane_width");
        h.convertTo(h,CV_64F);k.convertTo(k,CV_64F);d=d.reshape(1,1);d.convertTo(d,CV_64F);
        if(!cv::checkRange(h)||!cv::checkRange(k)||!cv::checkRange(d)||
           std::abs(cv::determinant(h))<1e-12||k.at<double>(0,0)<=0||k.at<double>(1,1)<=0)
            throw std::runtime_error("Invalid camera calibration values");
        homography_=h;intrinsics_=k;
        for(int i=0;i<5;++i)distortion_[i]=d.at<double>(0,i);
        lane_width_=lane_width;normalized_=true;
    }
    bool measured()const{return normalized_;}
    void write_state(FILE* file)const {
        std::fprintf(file,"{\"normalized\":%s,\"lane_width\":%.12g,\"H\":[",normalized_?"true":"false",lane_width_);
        for(int i=0;i<9;++i)std::fprintf(file,"%s%.12g",i?",":"",homography_.val[i]);
        std::fputs("],\"K\":[",file);
        for(int i=0;i<9;++i)std::fprintf(file,"%s%.12g",i?",":"",intrinsics_.val[i]);
        std::fputs("],\"D\":[",file);
        for(int i=0;i<5;++i)std::fprintf(file,"%s%.12g",i?",":"",distortion_[i]);
        std::fputs("]}",file);
    }
    bool project(cv::Point2d pixel,cv::Point2d& ground)const {
        cv::Point2d p=pixel;
        if(normalized_){
            const double x0=(pixel.x-intrinsics_(0,2))/intrinsics_(0,0);
            const double y0=(pixel.y-intrinsics_(1,2))/intrinsics_(1,1);
            double x=x0,y=y0;
            for(int iteration=0;iteration<8;++iteration){
                double r2=x*x+y*y;
                double radial=1+distortion_[0]*r2+distortion_[1]*r2*r2+distortion_[4]*r2*r2*r2;
                if(std::abs(radial)<1e-12)return false;
                double dx=2*distortion_[2]*x*y+distortion_[3]*(r2+2*x*x);
                double dy=distortion_[2]*(r2+2*y*y)+2*distortion_[3]*x*y;
                x=(x0-dx)/radial;y=(y0-dy)/radial;
            }
            p={x,y};
        }
        auto point=homography_*cv::Vec3d(p.x,p.y,1);
        if(std::abs(point[2])<1e-10)return false;
        ground={point[0]/point[2]/lane_width_,point[1]/point[2]/lane_width_};
        return std::isfinite(ground.x)&&std::isfinite(ground.y);
    }
    bool image(cv::Point2d ground,cv::Point& pixel)const {
        auto point=homography_.inv()*cv::Vec3d(ground.x*lane_width_,ground.y*lane_width_,1);
        if(std::abs(point[2])<1e-10)return false;
        double x=point[0]/point[2],y=point[1]/point[2];
        if(normalized_){
            double r2=x*x+y*y,radial=1+distortion_[0]*r2+distortion_[1]*r2*r2+distortion_[4]*r2*r2*r2;
            double xx=x*radial+2*distortion_[2]*x*y+distortion_[3]*(r2+2*x*x);
            double yy=y*radial+distortion_[2]*(r2+2*y*y)+2*distortion_[3]*x*y;
            x=intrinsics_(0,0)*xx+intrinsics_(0,2);y=intrinsics_(1,1)*yy+intrinsics_(1,2);
        }
        if(!std::isfinite(x)||!std::isfinite(y)||std::abs(x)>2000||std::abs(y)>2000)return false;
        pixel={int(std::lround(x)),int(std::lround(y))};return true;
    }
};
}
