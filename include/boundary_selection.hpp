#pragma once
#include "dt_control.hpp"
#include <numeric>

namespace dtlane {
inline double point_segment_distance(cv::Point2d p,cv::Point2d a,cv::Point2d b){
    auto d=b-a;double t=d.dot(d)>1e-9?std::clamp((p-a).dot(d)/d.dot(d),0.0,1.0):0;
    return cv::norm(p-a-t*d);
}
inline double segment_distance(const Segment& a,const Segment& b){
    return std::min({point_segment_distance(a.pixel0,b.pixel0,b.pixel1),
        point_segment_distance(a.pixel1,b.pixel0,b.pixel1),
        point_segment_distance(b.pixel0,a.pixel0,a.pixel1),
        point_segment_distance(b.pixel1,a.pixel0,a.pixel1)});
}
struct BoundarySelection {
    std::vector<Segment> segments;
    bool ambiguous=false;
};
// Associate observed line fragments in image space. This stage does not alter H,
// extrapolate an unobserved boundary, or issue a command from stored observations.
class BoundarySelector {
    struct Track {
        std::vector<Segment> previous;
        std::chrono::steady_clock::time_point seen{};
    } white_,yellow_;
    static double distance(cv::Point2d p,const std::vector<Segment>& line){
        double best=1e9;
        for(const auto& s:line)best=std::min(best,point_segment_distance(p,s.pixel0,s.pixel1));
        return best;
    }
    static BoundarySelection select(const std::vector<Segment>& all,Color color,
        const std::vector<Segment>& anchors,Track& track,
        std::chrono::steady_clock::time_point now,const cv::Mat& mask,
        const cv::Mat& luminance,double road_limit){
        const double age=track.seen==std::chrono::steady_clock::time_point{}?1e9:
            std::chrono::duration<double>(now-track.seen).count();
        const bool temporal=age>=0&&age<=.3&&!track.previous.empty();
        std::vector<Segment> lines;
        for(const auto& s:all)if(s.color==color){
            if(color==Color::White){
                const auto center=(s.pixel0+s.pixel1)*.5;
                auto tangent=s.pixel1-s.pixel0;
                const double length=cv::norm(tangent);
                if(length<1e-8)continue;
                const cv::Point2d normal(-tangent.y/length,tangent.x/length);
                auto painted=[&](int offset){
                    auto p=center+normal*offset;int x=cvRound(p.x),y=cvRound(p.y);
                    return x>=0&&y>=0&&x<mask.cols&&y<mask.rows&&mask.at<unsigned char>(y,x)>0;
                };
                int middle=99;
                for(int n=0;n<=3&&middle==99;++n){if(painted(n))middle=n;else if(painted(-n))middle=-n;}
                if(middle==99)continue;
                int first=middle,last=middle;
                while(first>-16&&painted(first-1))--first;
                while(last<16&&painted(last+1))++last;
                // A floor patch is not a thin tape boundary. Treat clipped scans
                // as unknown width, rather than accepting an arbitrarily broad region.
                if(first<=-16||last>=16||last-first+1>20)continue;
                auto road_side=[&](int offset){
                    auto p=center+normal*offset;int x=cvRound(p.x),y=cvRound(p.y);
                    return x>=0&&y>=0&&x<mask.cols&&y<mask.rows&&
                        luminance.at<unsigned char>(y,x)<=road_limit;
                };
                // Tape lies on the dark mat on both sides. A shiny floor edge
                // can be narrow and white, but is not surrounded by that road.
                // Require semantic evidence to acquire/reacquire a boundary.
                // A fresh track can follow its paint through illumination changes;
                // applying a global brightness cutoff there erased valid curves.
                if(!temporal&&(!road_side(first-3)||!road_side(last+3)))continue;
            }
            lines.push_back(s);
        }
        if(lines.empty()||lines.size()>800)return {};
        std::vector<int> parent(lines.size());std::iota(parent.begin(),parent.end(),0);
        auto root=[&](int x){while(parent[x]!=x){parent[x]=parent[parent[x]];x=parent[x];}return x;};
        for(size_t i=0;i<lines.size();++i)for(size_t j=0;j<i;++j){
            auto a=lines[i].pixel1-lines[i].pixel0,b=lines[j].pixel1-lines[j].pixel0;
            double denom=cv::norm(a)*cv::norm(b);
            // Join neighboring pieces through a bend, not perpendicular marking edges.
            if(denom<=1e-8||std::abs(a.dot(b))/denom<.5)continue;
            double gap=segment_distance(lines[i],lines[j]);
            bool bridge=gap<=6;
            if(!bridge&&gap<=20){
                cv::Point2d from,to;double closest=1e9;
                for(auto p:{lines[i].pixel0,lines[i].pixel1})
                    for(auto q:{lines[j].pixel0,lines[j].pixel1})
                        if(cv::norm(p-q)<closest){closest=cv::norm(p-q);from=p;to=q;}
                if(closest<=20){
                    int hit=0,total=0;
                    cv::LineIterator samples(mask,from,to);
                    for(int n=0;n<samples.count;++n,++samples){hit+=**samples>0;++total;}
                    bridge=total>0&&hit>=.7*total;
                }
            }
            if(bridge)parent[root(int(i))]=root(int(j));
        }
        std::vector<std::vector<Segment>> groups(lines.size());
        for(size_t i=0;i<lines.size();++i)groups[root(int(i))].push_back(lines[i]);
        const bool cold=track.previous.empty();
        std::vector<Segment> reference;
        if(temporal)reference=track.previous;
        else for(const auto& s:anchors)if(s.color==color)reference.push_back(s);
        if(reference.empty()&&!cold)return {};
        const double gate=temporal?16+100*std::min(age,.1):3;
        double best_score=0,second_score=0;int best=-1;
        for(size_t k=0;k<groups.size();++k){
            const auto& group=groups[k];if(group.size()<2)continue;
            double supported=0,total=0;
            double x0=1e9,y0=1e9,x1=-1e9,y1=-1e9;
            for(const auto& s:group){
                const double length=cv::norm(s.pixel1-s.pixel0);total+=length;
                for(auto p:{s.pixel0,(s.pixel0+s.pixel1)*.5,s.pixel1}){
                    if(cold||distance(p,reference)<=gate)supported+=length/3;
                    x0=std::min(x0,p.x);y0=std::min(y0,p.y);x1=std::max(x1,p.x);y1=std::max(y1,p.y);
                }
            }
            if(supported<8||supported/total<.25||std::hypot(x1-x0,y1-y0)<12)continue;
            if(cold&&(total<45||std::hypot(x1-x0,y1-y0)<55))continue;
            // Length rewards a continuous boundary only after temporal/pose support.
            double score=supported+std::min(total,200.0)*.1;
            if(score>best_score){second_score=best_score;best_score=score;best=int(k);}
            else second_score=std::max(second_score,score);
        }
        if(best<0)return {};
        if(second_score>best_score*(cold?.5:.8))return {{},true};
        track.previous=groups[best];track.seen=now;
        return {groups[best],false};
    }
public:
    void reset(){white_={};yellow_={};}
    void seed(const std::vector<cv::Point2f>& white,const std::vector<cv::Point2f>& yellow,
              std::chrono::steady_clock::time_point now){
        auto init=[&](const auto& points,Color color,Track& track){
            track.previous.clear();
            for(size_t i=1;i<points.size();++i)
                track.previous.push_back({color,points[i-1],points[i],{},{},{}});
            track.seen=now;
        };
        init(white,Color::White,white_);init(yellow,Color::Yellow,yellow_);
    }
    BoundarySelection update(const std::vector<Segment>& observed,
        const std::vector<Segment>& pose_inliers,std::chrono::steady_clock::time_point now,
        const cv::Mat& image,const DetectorParams& params){
        cv::Mat hsv,wm,ym,luminance;cv::cvtColor(image,hsv,cv::COLOR_BGR2HSV);
        cv::cvtColor(image,luminance,cv::COLOR_BGR2GRAY);
        std::vector<int> road;
        for(int y:{140,160,180,200})for(int x:{96,144,192,240,288})
            road.push_back(luminance.at<unsigned char>(y,x));
        std::sort(road.begin(),road.end());
        const double road_limit=std::clamp(road[road.size()/2]+25,60,165);
        color_masks(hsv,params,wm,ym);
        auto white=select(observed,Color::White,pose_inliers,white_,now,wm,luminance,road_limit);
        auto yellow=select(observed,Color::Yellow,pose_inliers,yellow_,now,ym,luminance,road_limit);
        white.segments.insert(white.segments.end(),yellow.segments.begin(),yellow.segments.end());
        white.ambiguous=white.ambiguous||yellow.ambiguous;
        return white;
    }
};
}
