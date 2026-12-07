#pragma once
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <vector>
#include <stdexcept>
#include <cstdio>
#include <camera/camera_api.h>

namespace lanevision {
inline cv::Mat color_frame(const camera_buffer_t* buffer) {
    if (!buffer || !buffer->framebuf || buffer->frametype != CAMERA_FRAMETYPE_NV12) return {};
    const auto& frame = buffer->framedesc.nv12;
    if (frame.width < 2 || frame.height < 2 || frame.stride < frame.width ||
        frame.uv_stride < frame.width || frame.uv_offset <= 0) return {};
    const auto* data = static_cast<const unsigned char*>(buffer->framebuf);
    cv::Mat y,uv;
    cv::Mat full_y(frame.height,frame.width,CV_8UC1,
        const_cast<unsigned char*>(data),frame.stride);
    cv::Mat full_uv(frame.height/2,frame.width/2,CV_8UC2,
        const_cast<unsigned char*>(data+frame.uv_offset),frame.uv_stride);
    cv::resize(full_y,y,{384,216},0,0,cv::INTER_AREA);
    cv::resize(full_uv,uv,{192,108},0,0,cv::INTER_AREA);
    cv::Mat bgr;
    cv::cvtColorTwoPlane(y,uv,bgr,cv::COLOR_YUV2BGR_NV12);
    return bgr;
}
struct Result {
    bool valid = false;
    bool inferred = false;
    bool curve_recovery=false;
    bool curve_ahead=false;
    double turn_hint=0;
    double image_curvature=0;
    const char* reason="NO_BOUNDARIES";
    int edge_matches=0;
    double pair_age_ms=-1,edge_age_ms=-1;
    double width_near=0,width_far=0,expected_width=0;
    double near_center = 192;
    double far_center = 192;
    int pairs = 0;
    double near_y=.80,far_y=.50;
};
struct Curve {
    double min_y=1,max_y=0;
    cv::Vec3d coefficients{};
    bool valid = false;
    double at(double y) const { return coefficients[0]*y*y + coefficients[1]*y + coefficients[2]; }
};
inline Curve fit(const std::vector<cv::Point2f>& points) {
    if (points.size() < 4) return {};
    cv::Mat a(static_cast<int>(points.size()),3,CV_64F),b(a.rows,1,CV_64F),solution;
    for (int i=0;i<a.rows;++i) {
        double y=points[i].y/216.0;
        a.at<double>(i,0)=y*y; a.at<double>(i,1)=y; a.at<double>(i,2)=1;
        b.at<double>(i)=points[i].x;
    }
    if (!cv::solve(a,b,solution,cv::DECOMP_SVD)) return {};
    Curve curve;
    curve.min_y=curve.max_y=points.front().y/216.0;
    curve.coefficients={solution.at<double>(0),solution.at<double>(1),solution.at<double>(2)};
    curve.valid=true;
    for(const auto& point:points) {
        curve.min_y=std::min(curve.min_y,point.y/216.0);
        curve.max_y=std::max(curve.max_y,point.y/216.0);
    }
    double residual=0;
    for (const auto& p:points) residual+=std::abs(curve.at(p.y/216.0)-p.x);
    curve.valid=residual/points.size()<8 && curve.max_y-curve.min_y>=0.15;
    if(points.size()>=7 && residual/points.size()>=4) {
        std::vector<cv::Point2f> inliers;
        for(const auto& point:points) {
            if(std::abs(curve.at(point.y/216.0)-point.x)<=8) inliers.push_back(point);
        }
        if(inliers.size()>=4 && inliers.size()<points.size()) return fit(inliers);
    }
    return curve;
}

struct WindowTrace {
    std::vector<cv::Point2f> points;
    std::vector<cv::Rect> windows;
    bool horizontal=false;
    Curve curve;
    double curvature=0;
};
inline WindowTrace sliding_windows(const cv::Mat& mask,const std::vector<cv::Point2f>& previous={},std::vector<WindowTrace>* hypotheses=nullptr) {
    cv::Mat search=mask.clone();
    search.rowRange(0,16).setTo(0);
    cv::morphologyEx(search,search,cv::MORPH_CLOSE,
        cv::getStructuringElement(cv::MORPH_RECT,{5,3}));
    cv::Mat labels,stats,centroids;
    const int count=cv::connectedComponentsWithStats(search,labels,stats,centroids,8);
    WindowTrace best;
    std::vector<WindowTrace> fragments;
    double best_score=0;
    for(int id=1;id<count;++id) {
        const int w=stats.at<int>(id,cv::CC_STAT_WIDTH),h=stats.at<int>(id,cv::CC_STAT_HEIGHT);
        if(std::max(w,h)<55 || stats.at<int>(id,cv::CC_STAT_AREA)<60) continue;
        for(int variant=0;variant<4;++variant) {
        WindowTrace trace;
        trace.horizontal=variant<2;
        const bool reverse=variant%2;
        const int major=trace.horizontal?384:216,minor=trace.horizontal?216:384;
        double center=minor/2.0,slope=0;
        int gaps=0;
        // Try both image axes and both traversal directions.
        for(int step=0;step<major;step+=8) {
            const int axis=reverse?major-1-step:step;
            if(!trace.horizontal && axis<16) continue;
            std::vector<double> choices;
            for(int n=trace.horizontal?16:0;n<minor;) {
                auto is_set=[&](int k) {
                    const int x=trace.horizontal?axis:k,y=trace.horizontal?k:axis;
                    return labels.at<int>(y,x)==id;
                };
                if(!is_set(n)){++n;continue;}
                const int start=n;
                while(n<minor && is_set(n))++n;
                if(n-start>=1 && n-start<=24) choices.push_back((start+n-1)/2.0);
            }
            const double prediction=center+slope*8;
            double selected=-1,score=1e9;
            for(double c:choices) {
                const double d=std::abs(c-(trace.points.empty()?minor/2.0:prediction));
                if(!trace.points.empty() && d>24) continue;
                if(d<score){score=d;selected=c;}
            }
            if(selected<0){
                if(!trace.points.empty() && ++gaps>=3)break;
                continue;
            }
            const int x=trace.horizontal?axis-4:static_cast<int>(selected)-18;
            const int y=trace.horizontal?static_cast<int>(selected)-18:axis-4;
            cv::Rect box(x,y,trace.horizontal?9:37,trace.horizontal?37:9);
            box&=cv::Rect(0,16,384,200);
            // Pixel centroid inside the moving window refines the run center.
            double sum=0;int pixels=0;
            for(int yy=box.y;yy<box.y+box.height;++yy)
                for(int xx=box.x;xx<box.x+box.width;++xx)
                    if(labels.at<int>(yy,xx)==id && std::abs((trace.horizontal?yy:xx)-selected)<=4) {
                        sum+=trace.horizontal?yy:xx;++pixels;
                    }
            const double refined=pixels?sum/pixels:selected;
            if(!trace.points.empty()) {
                const double delta=(refined-center)/8.0;
                slope=.5*slope+.5*std::clamp(delta,-2.0,2.0);
            }
            center=refined;gaps=0;
            trace.points.push_back(trace.horizontal?cv::Point2f(axis,refined):cv::Point2f(refined,axis));
            trace.windows.push_back(box);
        }
        if(trace.points.size()<5)continue;
        std::vector<cv::Point2f> fitting;
        for(const auto& p:trace.points)fitting.push_back(trace.horizontal?cv::Point2f(p.y,p.x):p);
        trace.curve=fit(fitting);
        if(!trace.curve.valid)continue;
        double total_error=0,largest_error=0;
        for(const auto& p:fitting) {
            double e=std::abs(trace.curve.at(p.y/216.0)-p.x);
            total_error+=e;largest_error=std::max(largest_error,e);
        }
        if(total_error/fitting.size()>2.5 || largest_error>6)continue;
        const double u=(trace.curve.min_y+trace.curve.max_y)/2;
        const double first=(2*trace.curve.coefficients[0]*u+trace.curve.coefficients[1])/216.0;
        const double second=2*trace.curve.coefficients[0]/(216.0*216.0);
        trace.curvature=second/std::pow(1+first*first,1.5); // image pixels^-1, not ground metres^-1
        fragments.push_back(trace);
        int matched=0;
        if(!previous.empty()) {
            for(const auto& p:trace.points) {
                double nearest=1e20;
                for(const auto& q:previous)nearest=std::min(nearest,static_cast<double>(cv::norm(p-q)));
                if(nearest<=20)++matched;
            }
            if(matched<std::max(4,static_cast<int>(std::min(trace.points.size(),previous.size())*.25)))continue;
        }
        const double score=previous.empty()?trace.points.size()*8:matched*12+trace.points.size()*2;
        if(score>best_score){best_score=score;best=trace;}
        }
    }
    // Motion blur can split a thin boundary into separate observed fragments.
    // Join only disjoint fragments whose combined quadratic fits the measured pixels.
    for(int pass=0;pass<3;++pass) {
        bool joined=false;
        for(const auto& f:fragments) {
            if(best.points.empty() || best.horizontal!=f.horizontal)continue;
            const double lo=std::max(best.curve.min_y,f.curve.min_y);
            const double hi=std::min(best.curve.max_y,f.curve.max_y);
            if(hi>=lo-.02 || (lo-hi)*216>160)continue;
            WindowTrace candidate=best;
            candidate.points.insert(candidate.points.end(),f.points.begin(),f.points.end());
            std::vector<cv::Point2f> fitting;
            for(auto p:candidate.points)fitting.push_back(candidate.horizontal?cv::Point2f(p.y,p.x):p);
            auto curve=fit(fitting);if(!curve.valid)continue;
            double error=0,worst=0;
            for(auto p:fitting) {
                double e=std::abs(curve.at(p.y/216.0)-p.x);
                error+=e;worst=std::max(worst,e);
            }
            if(error/fitting.size()>2.5 || worst>6)continue;
            candidate.curve=curve;
            candidate.windows.insert(candidate.windows.end(),f.windows.begin(),f.windows.end());
            const double u=(curve.min_y+curve.max_y)/2;
            const double slope=(2*curve.coefficients[0]*u+curve.coefficients[1])/216;
            candidate.curvature=(2*curve.coefficients[0]/(216*216))/
                std::pow(1+slope*slope,1.5);
            best=candidate;joined=true;
        }
        if(!joined)break;
    }
    if(hypotheses) {
        *hypotheses=fragments;
        if(best.curve.valid)hypotheses->push_back(best);
    }
    return best;
}

inline int matching_points(const std::vector<cv::Point2f>& current,
                           const std::vector<cv::Point2f>& previous) {
    int matched=0;
    for(const auto& p:current) {
        double nearest=1e20;
        for(const auto& q:previous)nearest=std::min(nearest,static_cast<double>(cv::norm(p-q)));
        if(nearest<=20)++matched;
    }
    return matched;
}

inline std::vector<WindowTrace> longitudinal_traces(const cv::Mat& mask) {
    std::vector<cv::Vec4i> lines;
    cv::HoughLinesP(mask,lines,1,CV_PI/180,16,34,12);
    const auto vertical_span=[](const cv::Vec4i& line){return std::abs(line[3]-line[1]);};
    std::sort(lines.begin(),lines.end(),[&](const auto& a,const auto& b){
        return vertical_span(a)>vertical_span(b);
    });
    std::vector<WindowTrace> traces;
    for(size_t i=0;i<std::min<size_t>(lines.size(),10);++i){
        auto line=lines[i];
        if(line[1]>line[3]){std::swap(line[0],line[2]);std::swap(line[1],line[3]);}
        const int dy=line[3]-line[1];
        if(dy<29||std::abs(line[2]-line[0])>2.6*dy)continue;
        WindowTrace trace;
        for(int y=std::max(32,line[1]-10);y<=std::min(194,line[3]+10);y+=4){
            const double expected=line[0]+double(y-line[1])*(line[2]-line[0])/dy;
            const auto* pixels=mask.ptr<unsigned char>(y);
            double closest=7;
            double point=-1;
            for(int x=std::clamp(int(expected)-7,0,383);x<=std::clamp(int(expected)+7,0,383);){
                if(!pixels[x]){++x;continue;}
                int left=x;
                while(left>0&&pixels[left-1])--left;
                while(x<384&&pixels[x])++x;
                if(x-left>19)continue;
                const double middle=(left+x-1)*.5;
                if(std::abs(middle-expected)<closest){closest=std::abs(middle-expected);point=middle;}
            }
            if(point>=0){
                trace.points.emplace_back(point,y);
                trace.windows.emplace_back(std::max(0,int(point)-5),y-2,10,5);
            }
        }
        if(trace.points.size()<10)continue;
        trace.curve=fit(trace.points);
        if(trace.curve.valid)traces.push_back(std::move(trace));
    }
    return traces;
}

inline cv::Mat white_boundary_mask(const cv::Mat& hsv,double minimum_contrast=8,
                                  double maximum_saturation=110) {
    cv::Mat soft,value,local,contrast;

    cv::inRange(hsv,cv::Scalar(0,0,60),cv::Scalar(179,maximum_saturation,255),soft);
    cv::extractChannel(hsv,value,2);
    cv::GaussianBlur(value,local,{15,15},0);
    cv::subtract(value,local,contrast);
    cv::threshold(contrast,contrast,minimum_contrast,255,cv::THRESH_BINARY);
    cv::Mat white=soft&contrast;
    // Preserve narrow distant boundaries; opening erased the thin forward segment.
    cv::morphologyEx(white,white,cv::MORPH_CLOSE,cv::getStructuringElement(cv::MORPH_RECT,{3,3}));
    return white;
}

} // namespace lanevision
