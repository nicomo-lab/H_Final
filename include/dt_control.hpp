#pragma once
#include "dt_segments.hpp"
#include <deque>

// Ground coordinates follow Duckietown: x forward, y left.
// Vote/update equations follow lib-dt-state-estimation e4f4a70.
// Path/target/gearbox equations follow pp-navigation 239608d9.
namespace dtlane {
struct Vote { double d=0,phi=0; };
struct FilterParams {
    double lane_width=1,white_width=.05/.23,yellow_width=.025/.23;
    double d_min=-.15/.23,d_max=.3/.23,delta_d=.02/.23;
    double phi_min=-1.5,phi_max=1.5,delta_phi=.1;
    double variance_d=.1/(.23*.23),variance_phi=.1;
    double inlier_alpha=4;
};
inline Vote vote(const Segment& segment,const FilterParams& p) {
    auto a=segment.ground0,b=segment.ground1;
    auto tangent=(b-a)*(1/cv::norm(b-a));
    cv::Point2d normal(-tangent.y,tangent.x);
    double d=.5*(normal.dot(a)+normal.dot(b));
    double phi=std::asin(std::clamp(tangent.y,-1.0,1.0));
    if(segment.color==Color::White) {
        if(a.x>b.x)d-=p.white_width;
        else {d=-d;phi=-phi;}
        d-=p.lane_width/2;
    } else {
        if(b.x>a.x){d-=p.yellow_width;phi=-phi;}
        else d=-d;
        d=p.lane_width/2-d;
    }
    return {d,phi};
}
struct Estimate {
    bool observed=false;
    double d=0,phi=0,maximum=0;
    std::vector<Segment> inliers;
};
class HistogramFilter {
    FilterParams params_;
    cv::Mat belief_;
public:
    explicit HistogramFilter(FilterParams params={}):params_(params) {
        const int rows=int(std::ceil((params_.d_max-params_.d_min)/params_.delta_d));
        const int cols=int(std::ceil((params_.phi_max-params_.phi_min)/params_.delta_phi));
        belief_=cv::Mat(rows,cols,CV_64F);
        for(int r=0;r<rows;++r)for(int c=0;c<cols;++c){
            double d=params_.d_min+r*params_.delta_d;
            double phi=params_.phi_min+c*params_.delta_phi;
            belief_.at<double>(r,c)=std::exp(-.5*(d*d/params_.variance_d+phi*phi/params_.variance_phi));
        }
        belief_/=cv::sum(belief_)[0];
    }
    // Matches the source's velocity prediction. The caller must supply measured
    // or calibrated velocities. Zero velocities still permit time-scaled diffusion.
    void predict(double dt,double velocity=0,double omega=0) {
        cv::Mat propagated=cv::Mat::zeros(belief_.size(),CV_64F);
        for(int r=0;r<belief_.rows;++r)for(int c=0;c<belief_.cols;++c){
            double phi=params_.phi_min+c*params_.delta_phi;
            double d=params_.d_min+r*params_.delta_d+velocity*dt*std::sin(phi);
            phi+=omega*dt;
            int rr=int(std::floor((d-params_.d_min)/params_.delta_d));
            int cc=int(std::floor((phi-params_.phi_min)/params_.delta_phi));
            if(rr>=0&&rr<belief_.rows&&cc>=0&&cc<belief_.cols)
                propagated.at<double>(rr,cc)+=belief_.at<double>(r,c);
        }
        if(dt>0) {
            // scipy gaussian_filter order is row sigma, column sigma.
            cv::GaussianBlur(propagated,propagated,{0,0},2*dt*30,dt*30,cv::BORDER_CONSTANT);
        }
        const double sum=cv::sum(propagated)[0];
        if(sum>0)belief_=propagated/sum;
    }
    Estimate update(const std::vector<Segment>& segments) {
        cv::Mat likelihood=cv::Mat::zeros(belief_.size(),CV_64F);
        for(const auto& segment:segments){
            if(segment.ground0.x<0||segment.ground1.x<0)continue;
            auto v=vote(segment,params_);
            int r=int(std::floor((v.d-params_.d_min)/params_.delta_d));
            int c=int(std::floor((v.phi-params_.phi_min)/params_.delta_phi));
            if(r>=0&&r<belief_.rows&&c>=0&&c<belief_.cols)likelihood.at<double>(r,c)+=1;
        }
        Estimate result;
        const double sum=cv::sum(likelihood)[0];
        if(sum<=0)return result;
        likelihood/=sum;
        cv::Mat posterior=belief_.mul(likelihood);
        const double total=cv::sum(posterior)[0];
        belief_=total>0?posterior/total:likelihood;
        cv::Point peak;
        cv::minMaxLoc(belief_,nullptr,&result.maximum,nullptr,&peak);
        result.d=params_.d_min+(peak.y+.5)*params_.delta_d;
        result.phi=params_.phi_min+(peak.x+.5)*params_.delta_phi;
        result.observed=true;
        for(const auto& segment:segments){
            auto v=vote(segment,params_);
            if(std::abs(v.d-result.d)<params_.inlier_alpha*params_.delta_d&&
               std::abs(v.phi-result.phi)<params_.inlier_alpha*params_.delta_phi)
                result.inliers.push_back(segment);
        }
        return result;
    }
};

struct PathPoints {
    std::vector<cv::Point2d> points;
    cv::Point2d direction;
    size_t segments=0;
};
inline double observed_span(const PathPoints& input){
    if(input.points.empty())return 0;
    double xmin=1e9,xmax=-1e9,ymin=1e9,ymax=-1e9;
    for(auto p:input.points){xmin=std::min(xmin,p.x);xmax=std::max(xmax,p.x);ymin=std::min(ymin,p.y);ymax=std::max(ymax,p.y);}
    return std::hypot(xmax-xmin,ymax-ymin);
}
inline PathPoints preprocess(const std::vector<Segment>& segments,Color color,double range=.7/.23) {
    PathPoints result;
    std::vector<const Segment*> all,near;
    for(const auto& segment:segments)if(segment.color==color){
        all.push_back(&segment);
        if(cv::norm(segment.ground0)<range)near.push_back(&segment);
    }
    if(all.size()<=1)return result;
    const auto& selected=near.empty()?all:near;
    for(const auto* segment:selected){
        auto delta=segment->ground1-segment->ground0;
        const double length=cv::norm(delta);
        if(length<1e-8)continue;
        result.points.push_back(segment->ground0);
        result.points.push_back(segment->ground1);
        result.direction+=cv::Point2d(std::abs(delta.x),std::abs(delta.y))*(1/length);
        ++result.segments;
    }
    if(result.segments)result.direction*=1.0/result.segments;
    return result;
}
inline std::vector<cv::Point2d> path_points(const PathPoints& input,Color color,
                                          double lane_width=1,double correction=.5) {
    if(input.segments<=1)return {};
    const double length=cv::norm(input.direction);
    if(length<1e-8)return {};
    const auto direction=input.direction*(1/length);
    const double side=color==Color::White?1:-1;
    const cv::Point2d offset(-direction.y*correction*.5*lane_width,side*.5*lane_width);
    auto path=input.points;
    for(auto& point:path)point+=offset;
    return path;
}
inline cv::Point2d mean(const std::vector<cv::Point2d>& points) {
    cv::Point2d sum;
    for(const auto& point:points)sum+=point;
    return points.empty()?sum:sum*(1.0/points.size());
}
enum class Lane { Outer,Inner };
struct Target {
    bool valid=false;
    Color color=Color::White;
    cv::Point2d point;
};
inline Target target(const std::vector<cv::Point2d>& white,
                     const std::vector<cv::Point2d>& yellow,Lane lane,double lookahead) {
    // Supported lane: yellow centerline left, white boundary right.
    // Reference controller prioritises observed, filtered yellow.
    // Fall back to observed white; never reuse a previous target.
    (void)lane;
    const bool use_white=yellow.empty();
    const auto& selected=use_white?white:yellow;
    if(selected.empty())return {};
    auto point=mean(selected);
    double norm=cv::norm(point);
    if(norm<1e-8||point.x<=0)return {};
    point*=lookahead/norm;
    return {true,use_white?Color::White:Color::Yellow,point};
}
inline double curvature(cv::Point2d target,double gain=1) {
    // Source omega/v = gain*2*sin(alpha)/lookahead. Output is left-positive.
    return gain*2*target.y/target.dot(target);
}
enum class Turn { Straight,Left,Right };
class Gearbox {
    double input_speed_=0,input_gain_=1;
    std::deque<double> white_history_,yellow_history_;
    static void push(std::deque<double>& history,double value) {
        history.push_back(value);
        if(history.size()>5)history.pop_front();
    }
    static double average(const std::deque<double>& values) {
        double sum=0;for(double value:values)sum+=value;
        return values.empty()?0:sum/values.size();
    }
    static double deviation_ratio(const std::vector<cv::Point2d>& points) {
        const auto center=mean(points);
        double x=0,y=0;
        for(auto point:points){x+=(point.x-center.x)*(point.x-center.x);y+=(point.y-center.y)*(point.y-center.y);}
        return y>1e-12?std::sqrt(x/y):1e20;
    }
public:
    Turn turn=Turn::Straight;
    double speed_fraction=0,gain=2.6;
    void update(const PathPoints& white,const PathPoints& yellow,double dt) {
        turn=Turn::Straight;
        if(white.segments>1){
            push(white_history_,mean(white.points).y);
            if(average(white_history_)>-.17/.23&&deviation_ratio(white.points)<1.5)turn=Turn::Left;
        } else if(!white_history_.empty())white_history_.pop_front();
        if(yellow.segments>1){
            push(yellow_history_,mean(yellow.points).y);
            if(average(yellow_history_)<.2/.23&&deviation_ratio(yellow.points)<1.3)turn=Turn::Right;
        } else if(!yellow_history_.empty())yellow_history_.pop_front();
        // Source increments v by +.03 or -.25 in the .2.. .5 range per update.
        // Scale to a 30Hz clock so dropped frames do not change acceleration.
        double steps=std::clamp(dt*30,0.0,6.0);
        double change=turn==Turn::Straight?.03:-.25;
        if(turn==Turn::Right)change*=3;
        input_speed_=std::clamp(input_speed_+change/.3*steps,0.0,1.0);
        input_gain_=1-input_speed_;
        speed_fraction=input_speed_*input_speed_;
        gain=.62+input_gain_*input_gain_*(2.6-.62);
        if(turn==Turn::Right&&input_gain_==1)gain*=1.05;
    }
};
}
