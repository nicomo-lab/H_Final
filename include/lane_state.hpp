#pragma once
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <cmath>
#include <vector>
#include <algorithm>

namespace curve {
struct LaneObservation {
    double d=0,phi=0,weight=0;
};
struct LaneEstimate {
    bool valid=false;
    double d=0,phi=0,confidence=0;
};
class LaneState {
    cv::Mat belief_;
    static constexpr int rows=81,cols=81;
    static double position(int row){return (row-40)*.05;}
    static double angle(int col){return (col-40)*.08;}
public:
    static LaneObservation observe(const std::vector<cv::Point2d>& path) {
        if(path.size()<3)return {};
        size_t end=1;
        double length=0;
        for(;end<path.size();++end){
            length+=cv::norm(path[end]-path[end-1]);
            if(length>=.3)break;
        }
        end=std::min(end,path.size()-1);
        const auto delta=path[end]-path.front();
        if(cv::norm(delta)<.04)return {};
        const double phi=std::atan2(delta.x,delta.y);
        const double d=path.front().x*std::cos(phi)-path.front().y*std::sin(phi);
        return {d,phi,std::min(1.0,length/.3)};
    }
    double compatibility(const LaneObservation& o)const {
        if(o.weight<=0)return 0;
        if(belief_.empty())return o.weight;
        double score=0;
        for(int r=0;r<rows;++r)for(int c=0;c<cols;++c){
            const double d=(position(r)-o.d)/.25,p=(angle(c)-o.phi)/.6;
            score+=belief_.at<double>(r,c)*std::exp(-.5*(d*d+p*p));
        }
        return score*o.weight;
    }
    LaneEstimate update(const std::vector<LaneObservation>& observations,double dt) {
        if(observations.empty())return {};
        cv::Mat prior;
        if(belief_.empty())prior=cv::Mat(rows,cols,CV_64F,cv::Scalar(1.0/(rows*cols)));
        else {
            // No wheel odometry is available. Broaden the prior with elapsed time.
            cv::GaussianBlur(belief_,prior,{0,0},1+std::clamp(dt,0.0,.3)*12,1+std::clamp(dt,0.0,.3)*8);
            prior=prior*.98+.02/(rows*cols);
        }
        cv::Mat posterior(rows,cols,CV_64F,cv::Scalar(0));
        for(int r=0;r<rows;++r)for(int c=0;c<cols;++c){
            double likelihood=0;
            for(const auto& o:observations){
                const double d=(position(r)-o.d)/.10,p=(angle(c)-o.phi)/.20;
                likelihood+=o.weight*std::exp(-.5*(d*d+p*p));
            }
            posterior.at<double>(r,c)=prior.at<double>(r,c)*likelihood;
        }
        const double total=cv::sum(posterior)[0];
        if(total<1e-20)return {};
        posterior/=total;
        cv::Point peak;
        double maximum;
        cv::minMaxLoc(posterior,nullptr,&maximum,nullptr,&peak);
        // Report the selected peak, preserving distinct competing hypotheses.
        double mass=0;
        for(int r=std::max(0,peak.y-6);r<=std::min(rows-1,peak.y+6);++r)
            for(int c=std::max(0,peak.x-6);c<=std::min(cols-1,peak.x+6);++c)
                mass+=posterior.at<double>(r,c);
        if(mass<.65)return {};
        belief_=posterior;
        return {true,position(peak.y),angle(peak.x),mass};
    }
};
}
