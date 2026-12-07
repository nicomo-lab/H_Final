#pragma once
#include "lane_vision.hpp"

// C++ transcription of lib-dt-computer-vision LineDetector.detect,
// color_filter, hough_line and find_normal at 9a7eb2f53241bb2e4424e853fe3967d693790e23.
// Coordinates remain full-image pixels. Ground projection is a separate stage.
namespace dtlane {
enum class Color { White, Yellow };
struct Segment {
    Color color;
    cv::Point2d pixel0,pixel1,normal;
    cv::Point2d ground0,ground1;
};
struct DetectorParams {
    int top_cutoff=0;
    int canny_low=80,canny_high=200;
    int dilation_size=3,hough_threshold=2;
    double minimum_length=3,maximum_gap=1;
    cv::Scalar white_low{0,0,150},white_high{180,100,255};
    cv::Scalar yellow_low{15,65,65},yellow_high{42,255,255};
};
inline void color_masks(const cv::Mat& hsv,const DetectorParams& params,cv::Mat& white,cv::Mat& yellow){
    cv::inRange(hsv,params.white_low,params.white_high,white);
    cv::inRange(hsv,params.yellow_low,params.yellow_high,yellow);
    const auto kernel=cv::getStructuringElement(cv::MORPH_ELLIPSE,
        {params.dilation_size,params.dilation_size});
    cv::dilate(white,white,kernel);cv::dilate(yellow,yellow,kernel);
    // Low-saturation yellow can satisfy both HSV ranges after lighting changes.
    // Reserve its full detection footprint for yellow, including dilation edges.
    white.setTo(0,yellow);
}
inline std::vector<Segment> detect(const cv::Mat& image,const DetectorParams& params={}) {
    std::vector<Segment> result;
    if(image.empty()||image.type()!=CV_8UC3)return result;
    if(params.top_cutoff<0||params.top_cutoff>=image.rows)return result;
    const auto cropped=image.rowRange(params.top_cutoff,image.rows);
    cv::Mat hsv,edges;
    cv::cvtColor(cropped,hsv,cv::COLOR_BGR2HSV);
    cv::Canny(cropped,edges,params.canny_low,params.canny_high,3);
    cv::Mat white_mask,yellow_mask;color_masks(hsv,params,white_mask,yellow_mask);
    for(auto color:{Color::White,Color::Yellow}) {
        cv::Mat mask,color_edges;
        mask=color==Color::White?white_mask:yellow_mask;
        cv::bitwise_and(mask,edges,color_edges);
        std::vector<cv::Vec4i> lines;
        cv::HoughLinesP(color_edges,lines,1,CV_PI/180,params.hough_threshold,
            params.minimum_length,params.maximum_gap);
        for(const auto& line:lines) {
            cv::Point2d p0(line[0],line[1]),p1(line[2],line[3]);
            const double length=cv::norm(p1-p0);
            if(length<=0)continue;
            cv::Point2d normal((p1.y-p0.y)/length,(p0.x-p1.x)/length);
            const auto center=(p0+p1)*.5;
            auto sample=[&](double sign) {
                int x=std::clamp(int(center.x+sign*3*normal.x),0,mask.cols-1);
                int y=std::clamp(int(center.y+sign*3*normal.y),0,mask.rows-1);
                return mask.at<unsigned char>(y,x)>0;
            };
            if(!(sample(-1)&&!sample(1)))normal*=-1;
            p0.y+=params.top_cutoff;p1.y+=params.top_cutoff;
            result.push_back({color,p0,p1,normal,{},{}});
        }
    }
    return result;
}
}
