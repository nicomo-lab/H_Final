#pragma once
#include "lane_vision.hpp"
#include "dt_control.hpp"
#include "dt_projection.hpp"
#include "boundary_selection.hpp"
#include <cstdlib>
#include <algorithm>
#include <deque>
#include <map>
#include <utility>
#include <limits>

namespace curve {
using Point=cv::Point2d;
struct Params {
    double focal_px=320,principal_y=108;
    double lookahead=1.0,max_range=6.0;
    int calibration_frames=5;
    double history_seconds=.3;
    dtlane::Lane lane=dtlane::Lane::Outer;
    // Share of the gap between fitted path curvature and pure-pursuit curvature
    // that is added when the fit asks for a stronger turn in the same direction.
    // 0 disables the curve feed-forward. Lengths are in lane widths.
    double curve_feedforward=.6;
    // Path samples beyond this many lookaheads are left out of the curve fit.
    // 2.75 reproduces the earlier behaviour (all samples).
    double curve_fit_range=1.6;
    double curve_min_reach=1.3,curve_max_rms=.10,curve_kappa_limit=3.0;
    // The feed-forward may also override a pure-pursuit aim pointing the other way
    // when that aim is nearly straight ahead (lateral offset at most this many lane
    // widths) and the fit is at least curve_override_min. Larger opposite aims are
    // genuine corrections away from a boundary and are left alone.
    double curve_override_lateral=.12,curve_override_min=.3;
    // 2026-12-07: wider limit used only when the white line alone is followed and no
    // yellow is seen. At white-only left-curve entries the aim drifts right
    // (+0.13..+0.46) and the 0.12 limit switched the feed-forward off, so the car
    // steered right (lane_run_2183185: 19 of 29 right-steer turn frames). With yellow
    // in view a right aim is a real correction away from it, so the normal limit stays.
    // Open-loop replay with 0.30 and ff_hold 1 s: 2183185 right 29 -> 15, weak 70 -> 50.
    // LANE_CURVE_OVERRIDE_WHITE (percent, 0..50); 12 restores the old rule.
    double curve_override_lateral_white=.30;
    // Pure-pursuit gain from the gearbox is kept at or above gain_min and changes by
    // at most gain_rate per second, so it no longer jumps between 0.62 and 2.6.
    // gain_min=0.62 and a very large gain_rate reproduce the original gearbox.
    double gain_min=1.0,gain_rate=4.0;
    // Upper limit for the pure-pursuit gain. Gain 1 follows the arc through the aim
    // point; the gearbox raises it to 2.6 in turns, which cuts inside the bend once
    // the aim lies on the correct centre path. 2.6 reproduces the original.
    double gain_max=1.3;
    // Straight-section steering trim. Pure pursuit only steers when there is an aim
    // offset, so a vehicle that needs a constant wheel difference to run straight
    // (motor imbalance, chassis pull) settles off the lane centre. On straights the
    // pure-pursuit curvature is integrated with this time constant into a trim that
    // is added to every command; the trim is frozen in curves. 0 disables it.
    // Learning needs both boundaries (paired path): with one boundary the centre is
    // a half-lane offset under the approximate projection, and a biased centre was
    // learned into the trim (car ran left, onto the yellow line). Earlier: limit .4,
    // learning with any boundary.
    double trim_tau=2.0,trim_limit=.4,trim_straight_kappa=.2;  // 2026-12-07: back to the 31 s run (was .25)
    bool trim_paired_only=false;  // 2026-12-07: off, as in the 31 s run
    // 2026-12-07 (lane_run_4194321): at curve exits the gearbox already reports
    // Straight while pure pursuit still turns hard (k -0.6..-1.0), and the trim wound
    // up to the limit, which pushed the car onto the yellow on the next straight.
    // Learning now also needs |pure-pursuit curvature| below trim_kappa_gate and
    // trim_hold seconds of straight road since the last turn. gate 100 (LANE_TRIM_GATE)
    // with hold 0 (LANE_TRIM_HOLD_MS) is close to the earlier behaviour.
    double trim_kappa_gate=.3,trim_hold=1.0;
    // 2026-12-07: steady-state learning gate (LANE_TRIM_STEADY, default 1; 0 = the
    // gate above). The old timer restarted whenever the noisy fit exceeded
    // trim_straight_kappa, so in 7 of 8 recorded runs the trim never learned while the
    // car sat steadily left of centre (lane_run_2224145: aim +0.05 with k +0.13 on the
    // first straight). Now the timer restarts only on a gearbox turn, and a frame
    // learns when both lines are seen, the fit (if any) is nearly straight, |pure
    // pursuit| < trim_kappa_gate, |aim| <= trim_steady_aim and the aim moved less than
    // trim_steady_change over trim_steady_window (not still returning from a curve).
    // Open-loop replay on 8 runs: 1.0-3.4 s of learning per run, mean command there
    // +0.00..+0.22, the same sign in every run; never within 1 s of a turn.
    bool trim_steady=true;
    double trim_steady_aim=.12,trim_steady_change=.02,trim_steady_window=.3;
    // Curve feed-forward hold. In a bend the centre-path fit is often rejected for
    // single frames (lane_run_4194321: valid in 37 of 257 white-only turn frames), so
    // the steering flipped between the fit's left turn and a slight right aim. While
    // the gearbox reports a turn and the fit is missing, the last valid fit curvature
    // is used, fading linearly to zero over ff_hold seconds. It only bridges gaps
    // within the current run; nothing is stored about the course. 0 disables it.
    // 2026-12-07: 0.4 -> 1.0 s. The fit is often missing for longer than 0.4 s in the
    // middle of a curve, and the steering then fell to about 0 (lane_run_2183185
    // frames 799-812, before the car was lost). LANE_FF_HOLD_MS=400 restores it.
    double ff_hold=1.0;
    // 2026-12-07: hold also before the gearbox reports the turn. Curves are often
    // entered while the gearbox still says Straight (speed 1.0); the fit already sees
    // the curve (-0.4..-1.2) and then drops out, and without a hold the steering fell
    // to about 0 or turned right (lane_run_2265105 frames 108-116 and 238-249, lost in
    // curve 2). On Straight only a fit of at least ff_hold_straight_min is held.
    // Open-loop replay on 7 runs: right steer in the 0.6 s before a turn 27->13,
    // 21->12, 13->3, 9->0; other straight frames changed in at most 1 frame per run.
    // LANE_FF_HOLD_STRAIGHT=0 restores holding only inside a turn.
    bool ff_hold_straight=true;
    double ff_hold_straight_min=.3;
    // 2026-12-07: early slow-down before a curve. The gearbox detects turns late, so
    // curves were entered at full speed (lane_run_2719761: fit saw the curve at frame
    // 442, gearbox turn only at 461, 0.6 s at PWM 80). A fit of at least this size
    // while the gearbox says Straight sets the speed to the turn speed (PWM pwm-20)
    // at once. Replay on 10 runs at 0.5: starts 0.1-0.9 s before the gearbox turn,
    // 0-3 triggers per run not followed by a turn within 1 s (a short dip on a
    // straight). LANE_EARLY_SLOW (percent, 0..300); 0 disables it.
    double early_slow_min=.5;
    // Seconds the early slow-down keeps the turn speed after its last trigger before
    // it starts to recover. lane_run_3424300 lost curve 2 when the cap recovered
    // 0.33 s after the last trigger and the gearbox turned 0.63 s after it
    // (3428396: 0.40 s). LANE_EARLY_HOLD_MS (0..2000); 0 recovers at once.
    double early_hold=.8;
    // 2026-12-07: full feed-forward against an opposite aim. In white-only left
    // curves the aim often sits right of the car while the fit sees a strong left
    // bend; the 60 % blend then left about half the fit (3977260: command/fit 0.49)
    // and the car drifted to the outer white. When pure pursuit and the fit point
    // opposite ways and |fit| is at least this, the command is the fit itself,
    // whatever the aim's lateral offset. Not for path-curvature fits. Replay
    // (tools/replay_ff_share.py) on the runs since path FF went off: only left fits
    // changed, none right, 0-2 full-speed frames per run. LANE_FF_FULL (x100,
    // 0..300); 0 disables it.
    // 2026-12-11: off by default. It fired while the aim was still straight ahead
    // at curve entries (lane_run_1617937 / 1769489: fit -1.0..-2.3, PWM 31/89 for
    // 0.5-0.7 s), so the car turned early, stepped on the yellow and then steered
    // right again (right-steer frames in curves 21/15/8). With it off (8 runs,
    // lane_run_2813969..4743185) right-steer frames were 0-3 and the user saw no
    // yellow stepping. LANE_FF_FULL=100 restores the 2026-12-07 behaviour.
    double ff_full_min=0;
    // Single-boundary centre path built along the boundary itself (ordered by arc
    // length) instead of as lateral offsets at forward stations, so a boundary that
    // crosses in front of the car in a bend still yields an aim on the inner side.
    bool boundary_path=true;
    double boundary_cell=.06,boundary_gap=.3;
    // 2026-12-07 (lane_run_4448273): the chain stepped between both tape edges and
    // stray points, so the inward normals flipped and the centre path zigzagged.
    // Chain points are averaged over +-boundary_smooth neighbours before the normals
    // are taken. 0 restores the unsmoothed chain (LANE_BOUNDARY_SMOOTH).
    int boundary_smooth=2;
    // 2026-12-11 (simulator, sim_bridge/): when the car itself was outside the white
    // line, the car-side test below put the white-only centre path outside the tape
    // too, so the car followed the floor beside the track and never came back.
    // false: the centre always goes to the lane side of the chain, which is ordered
    // from its point nearest the car (LANE_BOUNDARY_SIDE_FLIP=0). true: old test.
    bool boundary_side_flip=true;
    // When the quadratic centre fit is rejected with a single boundary, the curve
    // feed-forward uses the heading change per arc length of the smoothed centre
    // path between path_curve_near and curve_fit_range lookaheads from the car.
    // Both halves of that stretch must turn the same way. Off: LANE_PATH_CURVE=0.
    // 2026-12-07: off by default. lane_run_2043921: wrong sign (right turn) in 73 of
    // 135 turn frames; open-loop replay without it: right-steer turn frames 29 -> 10.
    bool path_curvature=false;
    double path_curve_near=.5,path_curve_min_arc=.6;
    // An aim from the white boundary path that lies beyond a white tape (the line of
    // sight from the car to the aim crosses a white piece) usually comes from the
    // wall/floor edge outside the track. Such an aim is replaced by the previous aim
    // for up to aim_reject_hold seconds; after that it is accepted (for example when
    // the car itself is already outside the white line). 0 disables (LANE_AIM_REJECT_MS).
    double aim_reject_hold=.2,aim_reject_min_length=.12;
    // Lane width learned from paired frames (white-to-yellow distance in projected
    // units). A single boundary is shifted by half of it instead of a fixed 0.5, so
    // a white-only centre is not pulled toward yellow when the approximate projection
    // makes the lane look narrower or wider than 1. Clamped like the paired check.
    bool learn_lane_width=false;  // 2026-12-07: off, as in the 31 s run
    double lane_width_tau=2.0,lane_width_min=.65,lane_width_max=1.55;
    // Yellow keep-out: lateral clearance from the car centre to the yellow line is
    // measured close ahead (in lane widths). Below yellow_guard the left part of the
    // steering is scaled down and a right turn of guard_gain per lane width of
    // intrusion is added. 0 disables it. Car half width is about 0.25 lane widths.
    // The approximate projection puts the bottom image row about 0.45 lane widths
    // ahead, so the band starts there.
    double yellow_guard=0,guard_gain=4.0  /* 2026-12-07: off (try 35) */,guard_near=.45,guard_far=.9;
};
struct Calibration {
    bool valid=false;
    double a=0,horizon=0;
    int white_side=1;
    double white_width=.03,yellow_width=.03;
};
struct Command {
    bool ok=false,ready=false,predicted=false;
    size_t observed_points=0;
    int mode=0,calibration_count=0,matches=0;
    const char* reason="WAIT_PAIR";
    double speed_fraction=0,steering_gain=1;
    double confidence=0,d=0,phi=0;
    double white_span=0,yellow_span=0;
    double kappa=0;
    // Fitted centre-path curvature, same sign convention as kappa; 0 when no fit.
    double kappa_ff=0;
    // Learned straight-section trim included in kappa, same sign convention.
    double kappa_trim=0;
    bool curve_fit=false;
    // kappa_ff is the held value of an earlier fit (see Params::ff_hold).
    bool ff_held=false;
    // kappa_ff came from the centre-path heading change, not the quadratic fit.
    bool ff_path=false;
    // The white-path aim lay beyond a white tape and the previous aim was used.
    bool aim_rejected=false;
    // speed_fraction was lowered by the early slow-down, not by the gearbox.
    bool early_slow=false;
    // The command is the fit itself (Params::ff_full_min).
    bool ff_full=false;
    // 2026-12-07 diagnostics only (steering unchanged): the white boundary centre
    // path of boundary_target. Printed like target (x: + = right, then forward).
    //  bp_chain/bp_points: chained grid points / all grid points of the white;
    //  bp_arc: length of the centre path; bp_end: its last point;
    //  bp_alt: point lookahead further ALONG the centre path from its point nearest
    //    the car (candidate downstream aim);
    //  bp_last: LAST outward crossing of the lookahead distance (current aim = first).
    int bp_chain=0,bp_points=0;
    double bp_arc=0;
    cv::Point2d bp_end{0,0},bp_alt{0,0},bp_last{0,0};
    // The aim came from the centre path built along a single boundary.
    bool boundary_path=false;
    // Learned lane width (projected units), nearest yellow clearance in lane widths
    // (-1 when yellow is not seen close ahead) and the keep-out curvature added
    // (same sign convention as kappa; 0 when inactive).
    double lane_width=1,yellow_clearance=-1,kappa_guard=0;
    Point target;
    Calibration model;
    std::vector<Point> path;
    // Fitted centre path in Follower ground coordinates (x forward, y left), for the preview overlay.
    std::vector<Point> fit_path;
};
class CalibrationBootstrap {
    Params params_;
    double white_saturation_=110;
    Calibration model_,pending_;
    int stable_=0;
    std::vector<cv::Point2f> previous_white_;
    std::vector<cv::Point2f> initial_yellow_;
    bool pair_model(const lanevision::WindowTrace& yellow,const lanevision::WindowTrace& white,
                    Calibration& out)const {
        if(!yellow.curve.valid||!white.curve.valid)return false;
        auto bounds=[](const lanevision::WindowTrace& trace) {
            double low=216,high=0;
            for(auto p:trace.points){low=std::min(low,double(p.y));high=std::max(high,double(p.y));}
            return std::make_pair(low,high);
        };
        auto yy=bounds(yellow),ww=bounds(white);
        const int first=int(std::ceil(std::max({yy.first,ww.first,32.0})));
        const int last=int(std::floor(std::min({yy.second,ww.second,194.0})));
        if(last-first<36)return false;
        auto row_x=[](const lanevision::WindowTrace& trace,int row,int side,double& answer){
            auto points=trace.points;
            std::sort(points.begin(),points.end(),[&](auto a,auto b){return trace.horizontal?a.x<b.x:a.y<b.y;});
            bool found=false;double best=side>0?-1e20:1e20;
            for(size_t i=1;i<points.size();++i){
                auto a=points[i-1],b=points[i];
                if(row<std::min(a.y,b.y)||row>std::max(a.y,b.y)||std::abs(a.y-b.y)<.01)continue;
                double x=a.x+(row-a.y)*(b.x-a.x)/(b.y-a.y);
                if((side>0&&x>best)||(side<0&&x<best)){best=x;found=true;}
            }
            answer=best;return found;
        };
        double mean_yellow=0;for(auto p:yellow.points)mean_yellow+=p.x;
        const int yellow_side=mean_yellow/yellow.points.size()<192?-1:1;
        std::vector<Point> samples;
        int side=0;
        for(int row=first;row<=last;row+=4){
            double a,b;
            if(!row_x(yellow,row,yellow_side,a)||!row_x(white,row,-yellow_side,b))continue;
            const double width=b-a;
            if(std::min(a,b)<2||std::max(a,b)>382||std::abs(width)<45||std::abs(width)>365)continue;
            if((a-192)*(b-192)>0)continue;
            const int current=width>0?1:-1;if(side&&side!=current)return false;side=current;
            samples.emplace_back(row,std::abs(width));
        }
        if(samples.size()<9)return false;
        double sx=0,sy=0,sxx=0,sxy=0;
        for(auto p:samples){sx+=p.x;sy+=p.y;sxx+=p.x*p.x;sxy+=p.x*p.y;}
        const double n=samples.size(),den=n*sxx-sx*sx;
        if(den<1)return false;
        const double a=(n*sxy-sx*sy)/den,b=(sy-a*sx)/n;
        if(a<.08||a>8)return false;
        const double horizon=-b/a;
        if(horizon>=first-8||horizon< -432)return false;
        double error=0;
        for(auto p:samples)error+=std::abs(p.y-a*(p.x-horizon));
        if(error/n>6)return false;
        if(side!=1)return false;
        out={true,a,horizon,side};return true;
    }

public:
    void set_white_saturation(double saturation){white_saturation_=saturation;}
    explicit CalibrationBootstrap(Params params={}):params_(params){}
    const Calibration& calibration()const{return model_;}
    const std::vector<cv::Point2f>& white_seed()const{return previous_white_;}
    const std::vector<cv::Point2f>& yellow_seed()const{return initial_yellow_;}
    bool restore(Calibration model){
        if(!model.valid||!std::isfinite(model.a)||model.a<.08||model.a>8||
           !std::isfinite(model.horizon)||model.horizon< -432||model.horizon>180||
           model.white_side!=1||!std::isfinite(model.white_width)||
           !std::isfinite(model.yellow_width)||model.white_width<=0||model.yellow_width<=0)return false;
        model_=model;stable_=params_.calibration_frames;return true;
    }
    Command update(const cv::Mat& bgr,cv::Mat* view,
                   std::chrono::steady_clock::time_point){
        Command command;command.reason="WAIT_STABLE_PAIR";
        cv::Mat hsv,yellow_mask;
        cv::cvtColor(bgr,hsv,cv::COLOR_BGR2HSV);
        cv::Mat luminance;cv::cvtColor(bgr,luminance,cv::COLOR_BGR2GRAY);
        int dark=0;
        for(int row:{140,160,180,200})for(int col:{96,144,192,240,288}){
            if(luminance.at<unsigned char>(row,col)<=165)++dark;
        }
        lanevision::WindowTrace white;
        if(dark>=12){
            cv::inRange(hsv,cv::Scalar(15,65,65),cv::Scalar(42,255,255),yellow_mask);
            cv::morphologyEx(yellow_mask,yellow_mask,cv::MORPH_OPEN,
                cv::getStructuringElement(cv::MORPH_RECT,{3,3}));
            auto yellow=lanevision::sliding_windows(yellow_mask);
            auto mask=lanevision::white_boundary_mask(hsv,8,white_saturation_);
            std::vector<lanevision::WindowTrace> candidates;
            lanevision::sliding_windows(mask,previous_white_,&candidates);
            auto near_mask=mask.clone();
            near_mask.rowRange(0,mask.rows/3).setTo(0);
            std::vector<lanevision::WindowTrace> near;
            lanevision::sliding_windows(near_mask,previous_white_,&near);
            candidates.insert(candidates.end(),near.begin(),near.end());
            Calibration selected;
            auto agrees_with_pending=[&](const Calibration& model){
                return !stable_||(model.white_side==pending_.white_side&&
                    std::abs(model.a-pending_.a)<=.25*pending_.a&&
                    std::abs(model.horizon-pending_.horizon)<=20);
            };
            lanevision::WindowTrace selected_yellow;
            auto consider=[&](const lanevision::WindowTrace& yellow_trace,
                              const std::vector<lanevision::WindowTrace>& whites) {
                for(const auto& candidate:whites){
                    Calibration model;
                    if(!pair_model(yellow_trace,candidate,model))continue;
                    if(!previous_white_.empty()&&lanevision::matching_points(candidate.points,previous_white_)<4)continue;
                    if(selected.valid){
                        const bool consistent=agrees_with_pending(model);
                        const bool selected_consistent=agrees_with_pending(selected);
                        if(consistent!=selected_consistent){if(!consistent)continue;}
                        else if(candidate.points.size()<=white.points.size())continue;
                    }
                    white=candidate;selected=model;selected_yellow=yellow_trace;
                }
            };
            consider(yellow,candidates);
            if(!selected.valid||!agrees_with_pending(selected)){
                // A transverse marking can connect to the actual longitudinal white edge.
                cv::Mat across,clean;
                cv::morphologyEx(mask,across,cv::MORPH_OPEN,
                    cv::getStructuringElement(cv::MORPH_RECT,{25,1}));
                cv::subtract(mask,across,clean);
                std::vector<lanevision::WindowTrace> cleaned;
                lanevision::sliding_windows(clean,previous_white_,&cleaned);
                consider(yellow,cleaned);
                if(!selected.valid||!agrees_with_pending(selected)){
                    // Bright orange pixels next to the yellow tape can be a warm colour shift.
                    cv::Mat warm,value,local,contrast;
                    cv::inRange(hsv,cv::Scalar(11,100,95),cv::Scalar(14,255,255),warm);
                    cv::extractChannel(hsv,value,2);
                    cv::GaussianBlur(value,local,{15,15},0);
                    cv::subtract(value,local,contrast);
                    cv::threshold(contrast,contrast,12,255,cv::THRESH_BINARY);
                    warm=yellow_mask|(warm&contrast);
                    cv::morphologyEx(warm,warm,cv::MORPH_CLOSE,
                        cv::getStructuringElement(cv::MORPH_RECT,{3,3}));
                    const auto warm_yellow=lanevision::sliding_windows(warm);
                    consider(warm_yellow,candidates);
                    if(!selected.valid||!agrees_with_pending(selected))consider(warm_yellow,cleaned);
                    if(!selected.valid||!agrees_with_pending(selected)){
                        // Recover a thin edge split by a broad marking using only observed rows.
                        const auto white_lines=lanevision::longitudinal_traces(clean);
                        consider(yellow,white_lines);
                        consider(warm_yellow,white_lines);
                        if(!selected.valid||!agrees_with_pending(selected)){
                            for(const auto& yellow_line:lanevision::longitudinal_traces(warm)){
                                consider(yellow_line,candidates);
                                consider(yellow_line,white_lines);
                            }
                        }
                    }
                }
            }
            if(selected.valid){
                if(!agrees_with_pending(selected))stable_=0;
                pending_=selected;++stable_;previous_white_=white.points;
                command.reason="CALIBRATING_PAIR";
                if(stable_>=params_.calibration_frames){model_=selected;initial_yellow_=selected_yellow.points;}
            } else {stable_=0;previous_white_.clear();}
        } else {stable_=0;previous_white_.clear();command.reason="DARK_ROAD_NOT_CONFIRMED";}
        command.model=model_;command.calibration_count=stable_;command.ready=model_.valid;
        if(view){
            *view=bgr.clone();
            for(auto window:white.windows)cv::rectangle(*view,window,{0,255,0},1);
            cv::putText(*view,command.reason,{4,16},cv::FONT_HERSHEY_SIMPLEX,.4,{0,165,255},1);
            char detail[80];std::snprintf(detail,sizeof(detail),"road luma %d/20, need 12; pair %d/5",dark,stable_);
            cv::putText(*view,detail,{4,32},cv::FONT_HERSHEY_SIMPLEX,.35,{0,255,255},1);
        }
        return command;
    }
};
}

namespace curve {
class Follower {
    Params params_;
    CalibrationBootstrap bootstrap_;
    Calibration model_;
    dtlane::HistogramFilter filter_;
    dtlane::Gearbox gearbox_;
    dtlane::DetectorParams detector_;
    dtlane::BoundarySelector selector_;
    std::chrono::steady_clock::time_point previous_{},last_valid_{};
    double last_bearing_=0;
    double gain_=0,trim_=0,lane_width_=1;
    // Seconds of straight road since the last turn (trim learning hold).
    double straight_time_=0;
    double turn_free_time_=0;
    std::deque<std::pair<std::chrono::steady_clock::time_point,double>> aim_history_;
    // Last valid fit curvature during a turn and its age in seconds (ff hold).
    double held_ff_=0,held_ff_age_=1e9;
    double early_speed_=1,early_age_=1e9;
    bool held_ff_path_=false;
    // Filled by boundary_target for the CSV (Command::bp_*); not used for steering.
    struct BoundaryInfo { int chain=0,points=0; double arc=0; cv::Point2d end{0,0},alt{0,0},last{0,0}; };
    mutable BoundaryInfo boundary_info_;  // held_ff_ came from the path curvature, not the fit
    // Seconds the white-path aim has been rejected in a row.
    double aim_reject_time_=0;
    bool target_was_valid_=false;
    cv::Matx33d homography_=cv::Matx33d::eye();
    dtlane::GroundProjector projector_;
    std::string camera_config_;
    dtlane::FilterParams filter_params_;
    bool estimate_white_width_=true,estimate_yellow_width_=true;
    bool project(cv::Point2d pixel,cv::Point2d& ground)const {
        if(!projector_.project(pixel,ground))return false;
        ground.y*=model_.white_side;
        return ground.x>.05&&cv::norm(ground)<=params_.max_range;
    }
    bool target_visible(cv::Point2d point)const {
        cv::Point pixel;
        return projector_.image({point.x,point.y*model_.white_side},pixel)
            && cv::Rect(0,0,384,216).contains(pixel);
    }
    dtlane::Target paired_center_target(const std::vector<dtlane::Segment>& segments,
                                        std::vector<cv::Point2d>& path,bool use_history,
                                        std::vector<double>* widths=nullptr)const {
        dtlane::Target best;
        double score_best=std::numeric_limits<double>::infinity();
        std::vector<double> white, yellow;
        auto median=[](std::vector<double>& values) {
            std::sort(values.begin(),values.end());
            return (values[(values.size()-1)/2]+values[values.size()/2])*.5;
        };
        // Compare both boundaries at the same forward station in lane-width units.
        // Median intersections limit the effect of duplicate edges and stray fragments.
        for(int station=12;station<=38;++station) {
            const double x=station*.05*params_.lookahead;
            white.clear();
            yellow.clear();
            for(const auto& segment:segments) {
                const auto delta=segment.ground1-segment.ground0;
                if(std::abs(delta.x)<.02||std::abs(delta.x)<.30*cv::norm(delta))continue;
                const double t=(x-segment.ground0.x)/delta.x;
                if(t<0||t>1)continue;
                auto& samples=segment.color==dtlane::Color::White?white:yellow;
                samples.push_back(segment.ground0.y+t*delta.y);
            }
            if(white.empty()||yellow.empty())continue;
            const double right=median(white),left=median(yellow);
            if(left-right<.65||left-right>1.55)continue;
            if(widths)widths->push_back(left-right);
            const cv::Point2d point(x,(left+right)*.5);
            if(!target_visible(point))continue;
            path.push_back(point);
            const double bearing=std::atan2(point.y,point.x);
            const double score=std::abs(cv::norm(point)/params_.lookahead-1)
                +(use_history?.20*std::abs(bearing-last_bearing_):0);
            if(score<score_best){score_best=score;best={true,dtlane::Color::Yellow,point};}
        }
        return best;
    }
    using CenterLine=std::pair<cv::Point2d,cv::Point2d>;
    // Shift each observed boundary piece half a lane toward the lane centre along
    // its own normal. White is the right boundary, so the lane lies to its left;
    // yellow is the left boundary, so the lane lies to its right.
    static std::vector<CenterLine> center_lines(const std::vector<dtlane::Segment>& segments,
                                                dtlane::Color color,double half=.5) {
        std::vector<CenterLine> lines;
        for(const auto& segment:segments) {
            if(segment.color!=color)continue;
            auto near=segment.ground0,far=segment.ground1;
            if(near.x>far.x)std::swap(near,far);
            const auto tangent=far-near;
            const double length=cv::norm(tangent);
            if(length<.04||tangent.x<.12*length)continue;
            const cv::Point2d left(-tangent.y,tangent.x);
            const auto offset=left*((color==dtlane::Color::White?half:-half)/length);
            lines.emplace_back(near+offset,far+offset);
        }
        return lines;
    }
    // Median centre-line position at evenly spaced forward stations.
    std::vector<cv::Point2d> center_samples(const std::vector<CenterLine>& lines)const {
        std::vector<cv::Point2d> samples;
        std::vector<double> values;
        for(int station=1;station<=55;++station) {
            const double x=station*params_.lookahead*.05;
            values.clear();
            for(const auto& [near,far]:lines) {
                if(x<near.x||x>far.x)continue;
                const double fraction=(x-near.x)/(far.x-near.x);
                values.push_back(near.y+fraction*(far.y-near.y));
            }
            if(values.empty())continue;
            std::sort(values.begin(),values.end());
            const cv::Point2d point(x,(values[(values.size()-1)/2]+values[values.size()/2])*.5);
            if(cv::norm(point)>2.75*params_.lookahead)continue;
            samples.push_back(point);
        }
        return samples;
    }
    dtlane::Target curve_target(const std::vector<cv::Point2d>& samples,dtlane::Color color,
                                std::vector<cv::Point2d>& path,bool target_was_valid)const {
        dtlane::Target best;
        double error=std::numeric_limits<double>::infinity();
        for(const auto& point:samples) {
            const double distance=cv::norm(point);
            if(distance<.45*params_.lookahead)continue;
            path.push_back(point);
            // A supported aim point can fall just outside the camera during a tight turn.
            const double bearing=std::atan2(point.y,point.x);
            const double heading_penalty=target_was_valid?std::abs(bearing-last_bearing_)*.25:0;
            const double score=std::abs(distance/params_.lookahead-1)+heading_penalty
                +(target_visible(point)?0:.22);
            if(score<error){error=score;best={true,color,point};}
        }
        return best;
    }
    // Centre path along one observed boundary:
    //  1. sample the boundary segments and merge points on a small grid, which also
    //     joins the two edges of one tape;
    //  2. chain points from the one nearest ahead of the car, always stepping to the
    //     closest unused point within boundary_gap (unconnected fragments are left out);
    //  3. shift each chained point half a lane inward along the boundary's local
    //     normal (white: to its left, yellow: to its right);
    //  4. aim at the first centre point at lookahead distance from the car.
    // Returns an invalid target when the chain is too short to reach the lookahead.
    dtlane::Target boundary_target(const std::vector<dtlane::Segment>& segments,dtlane::Color color,
                                   std::vector<cv::Point2d>& path)const {
        const double cell=params_.boundary_cell;
        std::map<std::pair<int,int>,std::pair<cv::Point2d,int>> grid;
        for(const auto& segment:segments){
            if(segment.color!=color)continue;
            const auto delta=segment.ground1-segment.ground0;
            const int steps=std::max(1,int(std::ceil(cv::norm(delta)/(cell*.5))));
            for(int i=0;i<=steps;++i){
                const auto point=segment.ground0+delta*(double(i)/steps);
                auto& entry=grid[{int(std::lround(point.x/cell)),int(std::lround(point.y/cell))}];
                entry.first+=point;++entry.second;
            }
        }
        std::vector<cv::Point2d> points;
        points.reserve(grid.size());
        for(const auto& [key,entry]:grid)points.push_back(entry.first*(1.0/entry.second));
        if(points.size()<4)return {};
        std::vector<bool> used(points.size(),false);
        size_t current=0;
        for(size_t i=1;i<points.size();++i)if(points[i].x<points[current].x)current=i;
        std::vector<cv::Point2d> chain{points[current]};
        used[current]=true;
        for(;;){
            size_t best=points.size();
            double best_distance=params_.boundary_gap;
            for(size_t i=0;i<points.size();++i){
                if(used[i])continue;
                const double distance=cv::norm(points[i]-chain.back());
                if(distance<best_distance){best_distance=distance;best=i;}
            }
            if(best==points.size())break;
            used[best]=true;chain.push_back(points[best]);
        }
        boundary_info_.chain=int(chain.size());boundary_info_.points=int(points.size());
        if(chain.size()<4)return {};
        if(params_.boundary_smooth>0){
            // Moving average along the chain; ends use the neighbours that exist.
            const int n=int(chain.size()),w=params_.boundary_smooth;
            std::vector<cv::Point2d> smooth(chain.size());
            for(int i=0;i<n;++i){
                cv::Point2d sum(0,0);int count=0;
                for(int j=std::max(0,i-w);j<=std::min(n-1,i+w);++j){sum+=chain[j];++count;}
                smooth[i]=sum*(1.0/count);
            }
            chain=std::move(smooth);
        }
        const double half=.5*lane_width_;
        double side=color==dtlane::Color::White?half:-half;
        // The car must lie on the lane side of its boundary. If the chain runs the
        // other way (for example a boundary seen end-on after a large heading error),
        // the nominal inward side would put the centre beyond the tape, which would
        // keep the car turning toward it; place the centre on the car's side instead.
        if(params_.boundary_side_flip){
            const auto tangent=chain[std::min<size_t>(3,chain.size()-1)]-chain[0];
            const auto to_car=-chain[0];
            const double car_side=tangent.x*to_car.y-tangent.y*to_car.x;  // >0: car on the left
            if(car_side*side<0)side=-side;
        }
        std::vector<cv::Point2d> centre;
        centre.reserve(chain.size());
        for(size_t i=0;i<chain.size();++i){
            const auto tangent=chain[std::min(chain.size()-1,i+3)]-chain[i<3?0:i-3];
            const double length=cv::norm(tangent);
            if(length<1e-6)continue;
            centre.push_back(chain[i]+cv::Point2d(-tangent.y,tangent.x)*(side/length));
        }
        const double lookahead=params_.lookahead;
        if(!centre.empty()){
            // Diagnostics only (see Command::bp_*).
            auto& info=boundary_info_;
            info.end=centre.back();
            size_t nearest=0;
            for(size_t i=1;i<centre.size();++i)if(cv::norm(centre[i])<cv::norm(centre[nearest]))nearest=i;
            double arc=0,along=0;
            for(size_t i=1;i<centre.size();++i){
                const double step=cv::norm(centre[i]-centre[i-1]);
                arc+=step;
                if(i>nearest&&along<lookahead&&along+step>=lookahead&&step>0)
                    info.alt=centre[i-1]+(centre[i]-centre[i-1])*((lookahead-along)/step);
                if(i>nearest)along+=step;
                const double near=cv::norm(centre[i-1]),far=cv::norm(centre[i]);
                if(near<lookahead&&far>=lookahead&&centre[i].x>.05)
                    info.last=centre[i-1]+(centre[i]-centre[i-1])*((lookahead-near)/(far-near));
            }
            info.arc=arc;
        }
        for(size_t i=1;i<centre.size();++i){
            const double near=cv::norm(centre[i-1]),far=cv::norm(centre[i]);
            if(near<lookahead&&far>=lookahead&&centre[i].x>.05){
                const double t=(lookahead-near)/(far-near);
                path=centre;
                return {true,color,centre[i-1]+(centre[i]-centre[i-1])*t};
            }
        }
        return {};
    }
    // Smallest lateral distance (lane widths, left positive) from the car's centre
    // line to the yellow tape between guard_near and guard_far ahead. Uses every
    // yellow piece the selector kept, including short ones below the span gate.
    // Returns NaN when yellow is not seen at two or more of those stations.
    double yellow_clearance(const std::vector<dtlane::Segment>& segments)const {
        double nearest=std::numeric_limits<double>::infinity();
        int stations=0;
        std::vector<double> values;
        for(double x=params_.guard_near;x<=params_.guard_far+1e-9;x+=.05){
            values.clear();
            for(const auto& segment:segments){
                if(segment.color!=dtlane::Color::Yellow)continue;
                const auto delta=segment.ground1-segment.ground0;
                if(std::abs(delta.x)<.02||std::abs(delta.x)<.30*cv::norm(delta))continue;
                const double t=(x-segment.ground0.x)/delta.x;
                if(t<0||t>1)continue;
                values.push_back(segment.ground0.y+t*delta.y);
            }
            if(values.empty())continue;
            std::sort(values.begin(),values.end());
            nearest=std::min(nearest,values[values.size()/2]);
            ++stations;
        }
        return stations>=2?nearest/lane_width_:std::numeric_limits<double>::quiet_NaN();
    }
    struct CurveFit { bool valid=false; double c0=0,c1=0,c2=0,kappa=0,reach=0; };
    // Curvature of an ordered centre path (first point nearest the car) from the
    // heading change per arc length between path_curve_near and curve_fit_range
    // lookaheads from the car. Unlike the y(x) quadratic it also works when the path
    // crosses in front of the car. Both halves must turn the same way (or one be
    // nearly straight), otherwise the path is treated as unreliable.
    CurveFit path_curve(const std::vector<cv::Point2d>& path)const {
        CurveFit fit;
        const double near=params_.path_curve_near*params_.lookahead;
        const double far=params_.curve_fit_range*params_.lookahead;
        std::vector<cv::Point2d> points;
        for(const auto& point:path){
            const double distance=cv::norm(point);
            if(distance>=near&&distance<=far)points.push_back(point);
            else if(!points.empty()&&distance>far)break;
        }
        if(points.size()<7)return fit;
        std::vector<double> arc(points.size(),0);
        for(size_t i=1;i<points.size();++i)arc[i]=arc[i-1]+cv::norm(points[i]-points[i-1]);
        if(arc.back()<params_.path_curve_min_arc*params_.lookahead)return fit;
        auto heading=[&](size_t i){
            const auto d=points[std::min(points.size()-1,i+2)]-points[i<2?0:i-2];
            return std::atan2(d.y,d.x);
        };
        auto wrap=[](double a){return std::remainder(a,2*CV_PI);};
        const size_t mid=points.size()/2;
        const double first=wrap(heading(mid)-heading(0)),second=wrap(heading(points.size()-1)-heading(mid));
        // Opposite turns larger than about 6 degrees mean a mixed or noisy path.
        if(first*second<0&&std::min(std::abs(first),std::abs(second))>.1)return fit;
        fit.kappa=std::clamp((first+second)/arc.back(),-params_.curve_kappa_limit,params_.curve_kappa_limit);
        fit.valid=std::isfinite(fit.kappa);
        fit.reach=0;  // no quadratic to draw
        return fit;
    }
    // True when the line of sight from the car to point crosses a white piece of at
    // least aim_reject_min_length, i.e. the point lies beyond a white tape.
    bool beyond_white(const std::vector<dtlane::Segment>& segments,cv::Point2d point)const {
        for(const auto& segment:segments){
            if(segment.color!=dtlane::Color::White)continue;
            const auto a=segment.ground0,b=segment.ground1;
            const auto e=b-a;
            if(cv::norm(e)<params_.aim_reject_min_length)continue;
            const double denom=point.x*e.y-point.y*e.x;
            if(std::abs(denom)<1e-9)continue;
            // point*t = a + e*u
            const double t=(a.x*e.y-a.y*e.x)/denom;
            const double u=(a.x*point.y-a.y*point.x)/denom;
            if(t>.05&&t<.95&&u>=0&&u<=1)return true;
        }
        return false;
    }
    // Least-squares y=c0+c1*x+c2*x^2 over the centre samples. Its curvature at the
    // aim distance includes bends seen beyond that distance, which the single
    // pure-pursuit aim point does not yet reflect at a curve entry.
    CurveFit fit_center(std::vector<cv::Point2d> samples)const {
        CurveFit fit;
        // Ignore the far part of the path: a bend 2 lookaheads ahead would otherwise
        // start the turn while the car is still on the straight.
        const double range=params_.curve_fit_range*params_.lookahead;
        samples.erase(std::remove_if(samples.begin(),samples.end(),
            [range](const cv::Point2d& point){return point.x>range;}),samples.end());
        if(samples.size()<6)return fit;
        double low=std::numeric_limits<double>::infinity(),high=-low;
        for(const auto& point:samples){low=std::min(low,point.x);high=std::max(high,point.x);}
        const double lookahead=params_.lookahead;
        if(high<params_.curve_min_reach*lookahead||high-low<.6*lookahead)return fit;
        cv::Mat normal=cv::Mat::zeros(3,3,CV_64F),right=cv::Mat::zeros(3,1,CV_64F),c;
        for(const auto& point:samples){
            const double basis[3]={1,point.x,point.x*point.x};
            for(int i=0;i<3;++i){
                right.at<double>(i)+=basis[i]*point.y;
                for(int j=0;j<3;++j)normal.at<double>(i,j)+=basis[i]*basis[j];
            }
        }
        if(!cv::solve(normal,right,c,cv::DECOMP_CHOLESKY))return fit;
        fit.c0=c.at<double>(0);fit.c1=c.at<double>(1);fit.c2=c.at<double>(2);
        double squared=0;
        for(const auto& point:samples){
            const double residual=point.y-(fit.c0+fit.c1*point.x+fit.c2*point.x*point.x);
            squared+=residual*residual;
        }
        // A poor fit usually means fragments from different tapes were mixed.
        if(std::sqrt(squared/samples.size())>params_.curve_max_rms)return fit;
        const double slope=fit.c1+2*fit.c2*lookahead;
        fit.kappa=2*fit.c2/std::pow(1+slope*slope,1.5);
        fit.reach=high;
        fit.valid=std::isfinite(fit.kappa);
        if(fit.valid)fit.kappa=std::clamp(fit.kappa,-params_.curve_kappa_limit,params_.curve_kappa_limit);
        return fit;
    }
    void approximate_projection() {
        const double pitch=std::atan((params_.principal_y-model_.horizon)/params_.focal_px);
        double sn=std::sin(pitch),cs=std::cos(pitch);
        homography_={0,-sn,sn*model_.horizon+params_.focal_px/cs,
                    -1,0,192,0,model_.a,-model_.a*model_.horizon};
        projector_.approximate(homography_);
        if(!camera_config_.empty())projector_.load(camera_config_);
    }
    double stripe_width(const cv::Mat& image,dtlane::Color color)const {
        cv::Mat hsv,mask;
        cv::cvtColor(image,hsv,cv::COLOR_BGR2HSV);
        cv::inRange(hsv,color==dtlane::Color::White?detector_.white_low:detector_.yellow_low,
            color==dtlane::Color::White?detector_.white_high:detector_.yellow_high,mask);
        std::vector<double> widths;
        for(const auto& segment:dtlane::detect(image,detector_)){
            if(segment.color!=color)continue;
            const auto center=(segment.pixel0+segment.pixel1)*.5;
            int first=100,last=-100;
            for(int step=-12;step<=12;++step){
                auto pixel=center+segment.normal*step;
                int x=int(pixel.x),y=int(pixel.y);
                if(x<0||x>=mask.cols||y<0||y>=mask.rows)continue;
                if(mask.at<unsigned char>(y,x)){first=std::min(first,step);last=std::max(last,step);}
            }
            if(first<=-12||last>=12||last<first)continue;
            cv::Point2d a,b;
            if(!project(center+segment.normal*first,a)||!project(center+segment.normal*(last+1),b))continue;
            const double width=cv::norm(a-b);
            if(width>.003&&width<.2)widths.push_back(width);
        }
        if(widths.size()<3)return 0;
        std::sort(widths.begin(),widths.end());
        return widths[widths.size()/2];
    }
    void paint(const cv::Mat& bgr,const std::vector<dtlane::Segment>& segments,
               const Command& command,cv::Mat* view,
               const std::vector<dtlane::Segment>* accepted=nullptr)const {
        if(!view)return;
        *view=bgr.clone();
        for(const auto& segment:segments)
            cv::line(*view,segment.pixel0,segment.pixel1,{80,80,80},1);
        if(accepted)for(const auto& segment:*accepted)
            cv::line(*view,segment.pixel0,segment.pixel1,
                segment.color==dtlane::Color::White?cv::Scalar(0,255,0):cv::Scalar(0,255,255),2);
        // Selected centre path in cyan (command.path holds (-y*white_side, x)).
        {
            cv::Point last;
            bool last_ok=false;
            for(const auto& point:command.path){
                cv::Point pixel;
                const bool ok=projector_.image({point.y,-point.x},pixel);
                if(ok&&last_ok&&cv::norm(pixel-last)<60)cv::line(*view,last,pixel,{255,255,0},1);
                last=pixel;last_ok=ok;
            }
        }
        // Fitted centre path in magenta.
        cv::Point previous_pixel;
        bool previous_ok=false;
        for(const auto& point:command.fit_path){
            cv::Point pixel;
            const bool ok=projector_.image({point.x,point.y*model_.white_side},pixel);
            if(ok&&previous_ok)cv::line(*view,previous_pixel,pixel,{255,0,255},1);
            previous_pixel=pixel;previous_ok=ok;
        }
        if(command.ok){
            cv::Point pixel;
            if(projector_.image({command.target.y,-command.target.x},pixel))
                cv::circle(*view,pixel,4,{0,0,255},-1);
        }
        cv::putText(*view,command.boundary_path?std::string(command.reason)+" ALONG"+(command.aim_rejected?" REJ":""):std::string(command.reason),
            {4,16},cv::FONT_HERSHEY_SIMPLEX,.4,command.ok?cv::Scalar(0,255,0):cv::Scalar(0,165,255),1);
        char text[160];
        std::snprintf(text,sizeof(text),"%s n:%d k:%+.3f d:%+.2f phi:%+.2f",
            params_.lane==dtlane::Lane::Outer?"OUTER":"INNER",command.matches,
            command.kappa,command.d,command.phi);
        cv::putText(*view,text,{4,32},cv::FONT_HERSHEY_SIMPLEX,.35,{255,255,0},1);
        char feedforward[24]="none";
        if(command.curve_fit)std::snprintf(feedforward,sizeof(feedforward),"%+.3f%s%s",command.kappa_ff,command.ff_held?"H":"",command.ff_path?"P":"");
        std::snprintf(text,sizeof(text),"span W:%.2f Y:%.2f min:%.2f ff:%s",
            command.white_span,command.yellow_span,.5*params_.lookahead,feedforward);
        cv::putText(*view,text,{4,46},cv::FONT_HERSHEY_SIMPLEX,.32,{255,255,0},1);
        std::snprintf(text,sizeof(text),"width:%.2f yclr:%.2f guard:%+.2f",
            command.lane_width,command.yellow_clearance,command.kappa_guard);
        cv::putText(*view,text,{4,58},cv::FONT_HERSHEY_SIMPLEX,.32,
            command.kappa_guard!=0?cv::Scalar(0,0,255):cv::Scalar(255,255,0),1);
    }
public:
    explicit Follower(Params params={}):params_(params),bootstrap_(params) {
        if(params_.lane!=dtlane::Lane::Outer)throw std::runtime_error("Only yellow-left, white-right lane is supported");
        if(const char* route=std::getenv("LANE_ROUTE")){
            if(std::string(route)=="inner")throw std::runtime_error("Only yellow-left, white-right lane is supported");
            else if(std::string(route)=="outer")params_.lane=dtlane::Lane::Outer;
            else throw std::runtime_error("LANE_ROUTE must be inner or outer");
        }
        // Integer percent settings: value/100 is stored.
        auto percent_env=[](const char* name,long minimum,long maximum,double& value){
            const char* text=std::getenv(name);
            if(!text)return;
            char* end=nullptr;
            const long percent=std::strtol(text,&end,10);
            if(end==text||*end||percent<minimum||percent>maximum)
                throw std::runtime_error(std::string(name)+" must be "+std::to_string(minimum)+".."+std::to_string(maximum));
            value=percent/100.0;
        };
        // 0 disables the curve feed-forward.
        percent_env("LANE_CURVE_FF",0,100,params_.curve_feedforward);
        percent_env("LANE_CURVE_RANGE",130,275,params_.curve_fit_range);
        // Lane-width percent; 0 restores the same-direction-only rule.
        percent_env("LANE_CURVE_OVERRIDE",0,50,params_.curve_override_lateral);
        // White-only, no yellow in view; 12 restores the old rule.
        percent_env("LANE_CURVE_OVERRIDE_WHITE",0,50,params_.curve_override_lateral_white);
        // Early slow-down threshold (fit kappa x100); 0 disables it.
        percent_env("LANE_EARLY_SLOW",0,300,params_.early_slow_min);
        // Full feed-forward against an opposite aim (fit kappa x100); 0 disables it.
        percent_env("LANE_FF_FULL",0,300,params_.ff_full_min);
        // 62 restores the original minimum gain of the gearbox.
        percent_env("LANE_GAIN_MIN",62,260,params_.gain_min);
        // 260 restores the original maximum gain of the gearbox.
        percent_env("LANE_GAIN_MAX",62,260,params_.gain_max);
        // Gain change per second in percent; 100000 effectively removes the limit.
        percent_env("LANE_GAIN_RATE",10,100000,params_.gain_rate);
        // 0 uses the forward-station centre path for a single boundary (previous behaviour).
        if(const char* text=std::getenv("LANE_BOUNDARY_PATH")){
            if(std::string(text)=="0")params_.boundary_path=false;
            else if(std::string(text)=="1")params_.boundary_path=true;
            else throw std::runtime_error("LANE_BOUNDARY_PATH must be 0 or 1");
        }
        // Camera focal length in pixels of the 384x216 frame (default 320, an assumed value).
        // 2026-12-11 simulator: the teammate's IMX708 Wide model has 409.2 px at 960x540,
        // i.e. about 164 px here; with 164 the pitch computed from the fitted horizon is
        // 31.6 deg against the model's 31.34 deg (320 gives 17.5 deg).
        if(const char* text=std::getenv("LANE_FOCAL_PX")){
            char* end=nullptr;
            const long px=std::strtol(text,&end,10);
            if(end==text||*end||px<80||px>800)throw std::runtime_error("LANE_FOCAL_PX must be 80..800");
            params_.focal_px=px;
        }
        // 0: white-only centre always on the lane side of the tape; 1 (default): old car-side test.
        if(const char* text=std::getenv("LANE_BOUNDARY_SIDE_FLIP")){
            if(std::string(text)=="0")params_.boundary_side_flip=false;
            else if(std::string(text)=="1")params_.boundary_side_flip=true;
            else throw std::runtime_error("LANE_BOUNDARY_SIDE_FLIP must be 0 or 1");
        }
        // Trim time constant in milliseconds; 0 disables the straight-section trim.
        if(const char* text=std::getenv("LANE_TRIM_TAU_MS")){
            char* end=nullptr;
            const long ms=std::strtol(text,&end,10);
            if(end==text||*end||ms<0||ms>20000)throw std::runtime_error("LANE_TRIM_TAU_MS must be 0..20000");
            params_.trim_tau=ms/1000.0;
        }
        // Trim limit in percent of curvature (default 25; 40 = earlier limit).
        percent_env("LANE_TRIM_LIMIT",0,60,params_.trim_limit);
        // Trim learning only below this |pure-pursuit curvature|, in percent.
        percent_env("LANE_TRIM_GATE",5,300,params_.trim_kappa_gate);
        // Straight road needed after a turn before the trim learns, in milliseconds.
        if(const char* text=std::getenv("LANE_TRIM_HOLD_MS")){
            char* end=nullptr;
            const long ms=std::strtol(text,&end,10);
            if(end==text||*end||ms<0||ms>5000)throw std::runtime_error("LANE_TRIM_HOLD_MS must be 0..5000");
            params_.trim_hold=ms/1000.0;
        }
        // 0 restores the previous trim learning gate.
        if(const char* text=std::getenv("LANE_TRIM_STEADY")){
            if(std::string(text)=="0")params_.trim_steady=false;
            else if(std::string(text)=="1")params_.trim_steady=true;
            else throw std::runtime_error("LANE_TRIM_STEADY must be 0 or 1");
        }
        // Chain smoothing half-window (points); 0 = unsmoothed chain.
        if(const char* text=std::getenv("LANE_BOUNDARY_SMOOTH")){
            char* end=nullptr;
            const long n=std::strtol(text,&end,10);
            if(end==text||*end||n<0||n>6)throw std::runtime_error("LANE_BOUNDARY_SMOOTH must be 0..6");
            params_.boundary_smooth=int(n);
        }
        // LANE_PATH_CURVE=0: no centre-path curvature when the quadratic fit fails.
        if(const char* text=std::getenv("LANE_PATH_CURVE")){
            if(std::string(text)=="0")params_.path_curvature=false;
            else if(std::string(text)=="1")params_.path_curvature=true;
            else throw std::runtime_error("LANE_PATH_CURVE must be 0 or 1");
        }
        // Aim-beyond-white rejection hold in milliseconds; 0 disables it.
        if(const char* text=std::getenv("LANE_AIM_REJECT_MS")){
            char* end=nullptr;
            const long ms=std::strtol(text,&end,10);
            if(end==text||*end||ms<0||ms>1000)throw std::runtime_error("LANE_AIM_REJECT_MS must be 0..1000");
            params_.aim_reject_hold=ms/1000.0;
        }
        // Early slow-down hold after its last trigger in milliseconds; 0 disables it.
        if(const char* text=std::getenv("LANE_EARLY_HOLD_MS")){
            char* end=nullptr;
            const long ms=std::strtol(text,&end,10);
            if(end==text||*end||ms<0||ms>2000)throw std::runtime_error("LANE_EARLY_HOLD_MS must be 0..2000");
            params_.early_hold=ms/1000.0;
        }
        // Feed-forward hold inside turns in milliseconds; 0 disables it.
        if(const char* text=std::getenv("LANE_FF_HOLD_MS")){
            char* end=nullptr;
            const long ms=std::strtol(text,&end,10);
            if(end==text||*end||ms<0||ms>2000)throw std::runtime_error("LANE_FF_HOLD_MS must be 0..2000");
            params_.ff_hold=ms/1000.0;
        }
        // 0 holds the feed-forward only while the gearbox reports a turn.
        if(const char* text=std::getenv("LANE_FF_HOLD_STRAIGHT")){
            if(std::string(text)=="0")params_.ff_hold_straight=false;
            else if(std::string(text)=="1")params_.ff_hold_straight=true;
            else throw std::runtime_error("LANE_FF_HOLD_STRAIGHT must be 0 or 1");
        }
        // LANE_TRIM_PAIRED=0 restores learning with a single boundary.
        if(const char* text=std::getenv("LANE_TRIM_PAIRED")){
            if(std::string(text)=="0")params_.trim_paired_only=false;
            else if(std::string(text)=="1")params_.trim_paired_only=true;
            else throw std::runtime_error("LANE_TRIM_PAIRED must be 0 or 1");
        }
        // LANE_WIDTH_LEARN=0 keeps the fixed half-lane offset 0.5 (previous behaviour).
        if(const char* text=std::getenv("LANE_WIDTH_LEARN")){
            if(std::string(text)=="0")params_.learn_lane_width=false;
            else if(std::string(text)=="1")params_.learn_lane_width=true;
            else throw std::runtime_error("LANE_WIDTH_LEARN must be 0 or 1");
        }
        // Yellow keep-out distance in percent of the lane width; 0 disables it.
        percent_env("LANE_YELLOW_GUARD",0,60,params_.yellow_guard);
        // Keep-out strength: curvature per lane width of intrusion, in percent.
        percent_env("LANE_GUARD_GAIN",0,1500,params_.guard_gain);
        if(const char* filename=std::getenv("LANE_CAMERA_CONFIG"))camera_config_=filename;
        if(const char* filename=std::getenv("LANE_TRACK_CONFIG")){
            cv::FileStorage config(filename,cv::FileStorage::READ);
            if(!config.isOpened())throw std::runtime_error("Cannot open lane track configuration");
            auto read=[&](const char* key,auto& value){if(!config[key].empty())config[key]>>value;};
            read("top_cutoff",detector_.top_cutoff);
            read("canny_low",detector_.canny_low);read("canny_high",detector_.canny_high);
            read("hough_threshold",detector_.hough_threshold);
            read("minimum_length",detector_.minimum_length);read("maximum_gap",detector_.maximum_gap);
            auto color=[&](const char* key,cv::Scalar& value){
                if(config[key].empty())return;
                std::vector<double> values;config[key]>>values;
                if(values.size()!=3)throw std::runtime_error("Colour thresholds require three HSV values");
                value={values[0],values[1],values[2]};
            };
            color("white_low",detector_.white_low);color("white_high",detector_.white_high);
            color("yellow_low",detector_.yellow_low);color("yellow_high",detector_.yellow_high);
            read("inlier_alpha",filter_params_.inlier_alpha);
            read("lookahead",params_.lookahead);read("max_range",params_.max_range);
            if(!config["white_width"].empty()){
                read("white_width",filter_params_.white_width);estimate_white_width_=false;
            }
            if(!config["yellow_width"].empty()){
                read("yellow_width",filter_params_.yellow_width);estimate_yellow_width_=false;
            }
            if(detector_.top_cutoff<0||detector_.top_cutoff>=216||detector_.canny_low<0||
               detector_.canny_high<=detector_.canny_low||detector_.hough_threshold<1||
               !std::isfinite(detector_.minimum_length)||detector_.minimum_length<=0||
               !std::isfinite(detector_.maximum_gap)||detector_.maximum_gap<0||
               !std::isfinite(params_.lookahead)||params_.lookahead<=0||
               !std::isfinite(params_.max_range)||params_.max_range<=params_.lookahead||
               !std::isfinite(filter_params_.inlier_alpha)||filter_params_.inlier_alpha<=0||
               !std::isfinite(filter_params_.white_width)||filter_params_.white_width<=0||
               !std::isfinite(filter_params_.yellow_width)||filter_params_.yellow_width<=0)
                throw std::runtime_error("Invalid lane track configuration");
            for(int channel=0;channel<3;++channel){
                const double maximum=channel==0?180:255;
                for(auto bounds:{std::make_pair(detector_.white_low,detector_.white_high),
                                 std::make_pair(detector_.yellow_low,detector_.yellow_high)}){
                    if(!std::isfinite(bounds.first[channel])||!std::isfinite(bounds.second[channel])||
                       bounds.first[channel]<0||bounds.second[channel]>maximum||
                       bounds.first[channel]>bounds.second[channel])
                        throw std::runtime_error("Invalid HSV colour range");
                }
            }
        }
        // The bootstrap mask keeps its original tolerance on the standard profile.
        // A higher tracking ceiling also admits those tinted whites during startup.
        bootstrap_.set_white_saturation(std::max(110.0,detector_.white_high[1]));
        filter_=dtlane::HistogramFilter(filter_params_);
    }
    const Calibration& calibration()const{return model_;}
    bool restore(Calibration model) {
        if(!bootstrap_.restore(model))return false;
        target_was_valid_=false;
        model_=model;approximate_projection();
        selector_.reset();
        if(estimate_white_width_)filter_params_.white_width=model_.white_width;
        if(estimate_yellow_width_)filter_params_.yellow_width=model_.yellow_width;
        filter_=dtlane::HistogramFilter(filter_params_);
        return true;
    }
    Command update(const cv::Mat& bgr,cv::Mat* view=nullptr,
                   std::chrono::steady_clock::time_point now=std::chrono::steady_clock::now()) {
        const bool previous_target_valid=std::exchange(target_was_valid_,false);
        Command command;command.model=model_;
        if(bgr.empty()||bgr.size()!=cv::Size(384,216)||bgr.type()!=CV_8UC3){command.reason="BAD_FRAME";return command;}
        if(!model_.valid){
            auto initial=bootstrap_.update(bgr,view,now);
            if(!bootstrap_.calibration().valid)return initial;
            model_=bootstrap_.calibration();approximate_projection();
            if(estimate_white_width_)filter_params_.white_width=stripe_width(bgr,dtlane::Color::White);
            if(estimate_yellow_width_)filter_params_.yellow_width=stripe_width(bgr,dtlane::Color::Yellow);
            if(filter_params_.white_width<=0||filter_params_.yellow_width<=0){
                model_.valid=false;command.reason="WAIT_STRIPE_WIDTH";
                paint(bgr,{},command,view);return command;
            }
            model_.white_width=filter_params_.white_width;
            model_.yellow_width=filter_params_.yellow_width;
            filter_=dtlane::HistogramFilter(filter_params_);
            selector_.seed(bootstrap_.white_seed(),bootstrap_.yellow_seed(),now);
        }
        command.ready=true;command.model=model_;command.calibration_count=params_.calibration_frames;
        if(last_valid_!=std::chrono::steady_clock::time_point{}&&
           std::chrono::duration<double>(now-last_valid_).count()>params_.history_seconds){
            command.reason="BOUNDARY_HISTORY_STALE";paint(bgr,{},command,view);return command;
        }
        auto detected=dtlane::detect(bgr,detector_);
        std::vector<dtlane::Segment> ground;
        for(auto segment:detected){
            if(project(segment.pixel0,segment.ground0)&&project(segment.pixel1,segment.ground1)&&
               cv::norm(segment.ground1-segment.ground0)>1e-6)ground.push_back(segment);
        }
        const double dt=previous_==std::chrono::steady_clock::time_point{}?1.0/30:
            std::chrono::duration<double>(now-previous_).count();
        previous_=now;
        const double target_gap=std::chrono::duration<double>(now-last_valid_).count();
        const bool use_target_history=previous_target_valid&&target_gap>0&&target_gap<=.075;
        filter_.predict(std::clamp(dt,0.0,.3));
        auto estimate=filter_.update(ground);
        command.d=estimate.d;command.phi=estimate.phi;command.confidence=estimate.maximum;
        auto boundary=selector_.update(ground,estimate.inliers,now,bgr,detector_);
        auto white=dtlane::preprocess(boundary.segments,dtlane::Color::White);
        auto yellow=dtlane::preprocess(boundary.segments,dtlane::Color::Yellow);
        command.white_span=dtlane::observed_span(white);command.yellow_span=dtlane::observed_span(yellow);
        auto white_path=dtlane::path_points(white,dtlane::Color::White);
        auto yellow_path=dtlane::path_points(yellow,dtlane::Color::Yellow);
        // Segment count alone overstates support when many Hough fragments cover
        // one tiny near-field piece. Require an observed extent of half lookahead.
        // This is a confidence gate, not an extrapolated continuation of the tape.
        const double minimum_span=.5*params_.lookahead;
        if(command.white_span<minimum_span){white_path.clear();white={};}
        if(command.yellow_span<minimum_span){yellow_path.clear();yellow={};}
        auto selected=dtlane::target(white_path,yellow_path,params_.lane,params_.lookahead);
        bool paired=false;
        if(selected.valid&&!white_path.empty()&&!yellow_path.empty()){
            std::vector<cv::Point2d> center;
            std::vector<double> widths;
            const auto target=paired_center_target(boundary.segments,center,use_target_history,&widths);
            if(target.valid&&center.size()>1){
                if(params_.learn_lane_width&&widths.size()>=3){
                    // Median over stations, then a slow average over frames: one frame
                    // with a stray fragment cannot move the estimate much.
                    std::sort(widths.begin(),widths.end());
                    const double width=widths[widths.size()/2];
                    const double alpha=1-std::exp(-std::clamp(dt,0.0,.2)/params_.lane_width_tau);
                    lane_width_=std::clamp(lane_width_+alpha*(width-lane_width_),
                                           params_.lane_width_min,params_.lane_width_max);
                }
                const double prior_angle=std::atan2(selected.point.y,selected.point.x);
                const double paired_angle=std::atan2(target.point.y,target.point.x);
                // Retain some of the existing steering aim as paired evidence disappears in a bend.
                constexpr double center_weight=.55;
                const double bearing=(1-center_weight)*prior_angle+center_weight*paired_angle;
                selected={true,dtlane::Color::Yellow,
                          params_.lookahead*cv::Point2d(std::cos(bearing),std::sin(bearing))};
                yellow_path=std::move(center);
                paired=true;
            }
        }
        // Centre samples from each boundary that passed the observed-span gate.
        const double half_lane=.5*lane_width_;
        const auto white_samples=white_path.empty()?std::vector<cv::Point2d>{}:
            center_samples(center_lines(boundary.segments,dtlane::Color::White,half_lane));
        const auto yellow_samples=yellow_path.empty()?std::vector<cv::Point2d>{}:
            center_samples(center_lines(boundary.segments,dtlane::Color::Yellow,half_lane));
        bool along_boundary=false;
        if(selected.valid&&selected.color==dtlane::Color::White){
            std::vector<cv::Point2d> curved_path;
            boundary_info_={};
            auto curved=params_.boundary_path?
                boundary_target(boundary.segments,dtlane::Color::White,curved_path):dtlane::Target{};
            along_boundary=curved.valid;
            {
                const auto printed=[&](cv::Point2d p){return cv::Point2d(-model_.white_side*p.y,p.x);};
                command.bp_chain=boundary_info_.chain;command.bp_points=boundary_info_.points;
                command.bp_arc=boundary_info_.arc;command.bp_end=printed(boundary_info_.end);
                command.bp_alt=printed(boundary_info_.alt);command.bp_last=printed(boundary_info_.last);
            }
            if(!curved.valid){
                curved_path.clear();
                curved=curve_target(white_samples,dtlane::Color::White,curved_path,use_target_history);
            }
            if(curved.valid){selected=curved;white_path=std::move(curved_path);}
            else if(!target_visible(selected.point))selected.valid=false;
            if(selected.valid&&params_.aim_reject_hold>0&&beyond_white(boundary.segments,selected.point)){
                if(aim_reject_time_<params_.aim_reject_hold&&previous_target_valid){
                    selected.point=params_.lookahead*cv::Point2d(std::cos(last_bearing_),std::sin(last_bearing_));
                    command.aim_rejected=true;
                }
                aim_reject_time_+=std::clamp(dt,0.0,.2);
            } else aim_reject_time_=0;
        } else if(selected.valid&&!paired){
            // Yellow alone: same centre path as white, shifted to the right of yellow.
            std::vector<cv::Point2d> curved_path;
            auto curved=params_.boundary_path?
                boundary_target(boundary.segments,dtlane::Color::Yellow,curved_path):dtlane::Target{};
            along_boundary=curved.valid;
            if(!curved.valid){
                curved_path.clear();
                curved=curve_target(yellow_samples,dtlane::Color::Yellow,curved_path,use_target_history);
            }
            if(curved.valid){selected=curved;yellow_path=std::move(curved_path);}
        }
        command.boundary_path=along_boundary;
        if(!selected.valid||selected.color!=dtlane::Color::White)aim_reject_time_=0;
        // Each colour is fitted separately: the two half-lane offsets need not agree
        // exactly under the approximate projection, and mixing them per station
        // would create a false bend where one colour stops being observed.
        CurveFit fit;
        {
            const auto white_fit=selected.valid&&(paired||selected.color==dtlane::Color::White)?
                fit_center(white_samples):CurveFit{};
            const auto yellow_fit=selected.valid&&(paired||selected.color==dtlane::Color::Yellow)?
                fit_center(yellow_samples):CurveFit{};
            if(white_fit.valid&&yellow_fit.valid){
                fit=white_fit.reach>=yellow_fit.reach?white_fit:yellow_fit;
                const double total=white_fit.reach+yellow_fit.reach;
                fit.kappa=(white_fit.kappa*white_fit.reach+yellow_fit.kappa*yellow_fit.reach)/total;
            } else fit=white_fit.valid?white_fit:yellow_fit;
            // Single boundary followed along its length: if the quadratic was
            // rejected, use the heading change of the smoothed centre path.
            if(!fit.valid&&params_.path_curvature&&along_boundary&&!paired&&selected.valid&&!command.aim_rejected){
                const auto& along=selected.color==dtlane::Color::White?white_path:yellow_path;
                fit=path_curve(along);
                command.ff_path=fit.valid;
            }
        }
        command.matches=int(boundary.segments.size());
        if(!estimate.observed||!selected.valid){
            command.reason=boundary.ambiguous?"BOUNDARY_AMBIGUOUS":
                estimate.observed?"NO_CONNECTED_BOUNDARY":"NO_LANE_VOTES";
            paint(bgr,detected,command,view,&boundary.segments);return command;
        }
        gearbox_.update(white,yellow,std::clamp(dt,0.0,.2));
        {
            const double wanted=std::clamp(gearbox_.gain,params_.gain_min,std::max(params_.gain_min,params_.gain_max));
            if(gain_<=0)gain_=wanted;
            else {
                const double step=params_.gain_rate*std::clamp(dt,0.0,.2);
                gain_+=std::clamp(wanted-gain_,-step,step);
            }
        }
        command.speed_fraction=gearbox_.speed_fraction;command.steering_gain=gain_;
        const double raw_bearing=std::atan2(selected.point.y,selected.point.x);
        double bearing=raw_bearing;
        if(use_target_history){
            // Bound the correction so a large turn still responds to this frame.
            const double correction=std::clamp((last_bearing_-raw_bearing)*std::exp(-target_gap/.075),-.09,.09);
            const double radius=cv::norm(selected.point);
            const cv::Point2d candidate(radius*std::cos(raw_bearing+correction),radius*std::sin(raw_bearing+correction));
            if(!target_visible(selected.point)||target_visible(candidate)){
                selected.point=candidate;
                bearing+=correction;
            }
        }
        double kappa=dtlane::curvature(selected.point,gain_);
        const double step_dt=std::clamp(dt,0.0,.2);
        {
            // Learn only on observed straight road: the gearbox sees no turn, the
            // fitted centre path, when available, is nearly straight, pure pursuit is
            // not turning hard, and the road has been straight for trim_hold seconds.
            const bool road_straight=gearbox_.turn==dtlane::Turn::Straight&&
                (!fit.valid||std::abs(fit.kappa)<params_.trim_straight_kappa);
            straight_time_=road_straight?straight_time_+step_dt:0;
            const bool old_gate=road_straight&&straight_time_>=params_.trim_hold&&
                std::abs(kappa)<params_.trim_kappa_gate&&
                (paired||!params_.trim_paired_only);
            // Steady-state gate (Params::trim_steady).
            const bool turning=gearbox_.turn!=dtlane::Turn::Straight;
            turn_free_time_=turning?0:turn_free_time_+step_dt;
            const double aim=selected.point.y;
            aim_history_.emplace_back(now,aim);
            const auto window=std::chrono::duration<double>(params_.trim_steady_window);
            while(!aim_history_.empty()&&now-aim_history_.front().first>window+std::chrono::milliseconds(1))
                aim_history_.pop_front();
            bool steady_aim=aim_history_.size()>=3&&
                std::chrono::duration<double>(now-aim_history_.front().first).count()>=params_.trim_steady_window-.05;
            for(const auto& entry:aim_history_)
                if(std::abs(entry.second-aim)>=params_.trim_steady_change)steady_aim=false;
            const bool steady_gate=!turning&&turn_free_time_>=params_.trim_hold&&paired&&
                (!fit.valid||std::abs(fit.kappa)<params_.trim_straight_kappa)&&
                std::abs(kappa)<params_.trim_kappa_gate&&
                std::abs(aim)<=params_.trim_steady_aim*params_.lookahead&&steady_aim;
            const bool straight=params_.trim_steady?steady_gate:old_gate;
            if(params_.trim_tau>0&&straight){
                trim_+=std::clamp(dt,0.0,.2)/params_.trim_tau*kappa;
                trim_=std::clamp(trim_,-params_.trim_limit,params_.trim_limit);
            }
            command.kappa_trim=-model_.white_side*trim_;
        }
        {
            // Bridge single-frame fit dropouts inside a turn with the last fit.
            // With ff_hold_straight the hold also works before the gearbox reports
            // the turn, but only for a fit of at least ff_hold_straight_min.
            const bool turning=gearbox_.turn!=dtlane::Turn::Straight;
            if(!turning&&!params_.ff_hold_straight){held_ff_=0;held_ff_age_=1e9;}
            else if(fit.valid){held_ff_=fit.kappa;held_ff_age_=0;held_ff_path_=command.ff_path;}
            else {
                held_ff_age_+=step_dt;
                if(params_.ff_hold>0&&held_ff_age_<params_.ff_hold&&held_ff_!=0&&
                   (turning||std::abs(held_ff_)>=params_.ff_hold_straight_min)){
                    fit=CurveFit{};
                    fit.valid=true;
                    fit.kappa=held_ff_*(1-held_ff_age_/params_.ff_hold);
                    fit.reach=0;  // no fitted path to draw
                    command.ff_held=true;
                }
            }
        }
        {
            // Early slow-down (Params::early_slow_min): a strong curve fit while the
            // gearbox still reports Straight drops the speed to the turn speed at
            // once; it stays there for early_hold after the last trigger, then the cap
            // rises at the gearbox's own acceleration rate.
            const bool turning=gearbox_.turn!=dtlane::Turn::Straight;
            const bool early=params_.early_slow_min>0&&!turning&&fit.valid&&
                std::abs(fit.kappa)>=params_.early_slow_min;
            if(early){early_speed_=0;early_age_=0;}
            else if((early_age_+=step_dt)<params_.early_hold){}
            else early_speed_=std::min(1.0,early_speed_+.03/.3*std::clamp(step_dt*30,0.0,6.0));
            const double cap=early_speed_*early_speed_;
            if(cap<command.speed_fraction){command.speed_fraction=cap;command.early_slow=true;}
        }
        if(fit.valid){
            command.curve_fit=true;
            command.kappa_ff=-model_.white_side*fit.kappa;
            // Feed-forward strengthens a turn pure pursuit already leans toward (or is
            // neutral on). Inside a bend pure pursuit already matches the path, so
            // nothing is added. Against the bend it applies only while the aim is
            // nearly straight ahead: a small opposite offset amplified by the gain
            // must not steer out of a clearly observed curve, while a large opposite
            // offset is a real correction away from a boundary and is kept.
            const bool same_direction=fit.kappa*kappa>=0;
            const bool white_only=!paired&&selected.color==dtlane::Color::White&&
                !std::isfinite(yellow_clearance(boundary.segments));
            const double override_lateral=white_only?
                std::max(params_.curve_override_lateral,params_.curve_override_lateral_white):
                params_.curve_override_lateral;
            const bool small_opposite=std::abs(selected.point.y)<=override_lateral*params_.lookahead
                &&std::abs(fit.kappa)>=params_.curve_override_min;
            const bool from_path=command.ff_path||(command.ff_held&&held_ff_path_);
            if(params_.ff_full_min>0&&!same_direction&&!from_path&&
               std::abs(fit.kappa)>=params_.ff_full_min){
                kappa=fit.kappa;
                command.ff_full=true;
            } else if((same_direction||small_opposite)&&std::abs(fit.kappa)>std::abs(kappa))
                kappa+=std::clamp(params_.curve_feedforward,0.0,1.0)*(fit.kappa-kappa);
            for(double x=.1;x<=fit.reach;x+=.1)
                command.fit_path.emplace_back(x,fit.c0+fit.c1*x+fit.c2*x*x);
        }
        kappa+=trim_;
        command.lane_width=lane_width_;
        {
            // Yellow keep-out. Positive kappa turns toward yellow (left). Inside the
            // guard band the left part is scaled down in proportion to the intrusion
            // and a right turn is added; outside it nothing changes.
            const double clearance=yellow_clearance(boundary.segments);
            if(std::isfinite(clearance)){
                command.yellow_clearance=clearance;
                if(params_.yellow_guard>0&&clearance<params_.yellow_guard){
                    // Bounded so a car already on the tape gets a firm but finite
                    // correction (at most guard_gain*0.5) and never trips PATH_GEOMETRY.
                    const double intrusion=std::min(params_.yellow_guard-clearance,.5);
                    const double share=std::clamp(intrusion/params_.yellow_guard,0.0,1.0);
                    const double before=kappa;
                    kappa-=share*std::max(kappa,0.0);
                    kappa-=params_.guard_gain*intrusion;
                    command.kappa_guard=-model_.white_side*(kappa-before);
                }
            }
        }
        command.kappa=-model_.white_side*kappa;
        command.target={-model_.white_side*selected.point.y,selected.point.x};
        const auto& selected_path=selected.color==dtlane::Color::White?white_path:yellow_path;
        for(auto point:selected_path)command.path.emplace_back(-model_.white_side*point.y,point.x);
        command.observed_points=command.path.size();
        command.mode=!white_path.empty()&&!yellow_path.empty()?2:
            selected.color==dtlane::Color::White?1:3;
        if(!std::isfinite(command.kappa)||std::abs(command.kappa)>6){
            command.reason="PATH_GEOMETRY";paint(bgr,detected,command,view,&boundary.segments);return command;
        }
        command.ok=true;command.reason=paired?"DT_PAIRED_PATH":
            selected.color==dtlane::Color::White?"DT_WHITE_PATH":"DT_YELLOW_PATH";
        target_was_valid_=true;
        last_bearing_=bearing;
        last_valid_=now;paint(bgr,detected,command,view,&boundary.segments);return command;
    }
    auto state_writer()const {
        return [model=model_,projector=projector_,lane=params_.lane](FILE* file) {
            if(!file)return;
            std::fprintf(file,"{\"version\":14,\"a\":%.12g,\"horizon\":%.12g,\"white_side\":%d,"
                "\"white_width\":%.12g,\"yellow_width\":%.12g,\"approximate_ground\":%s,\"lane\":\"%s\",\"projection\":",
                model.a,model.horizon,model.white_side,model.white_width,model.yellow_width,
                projector.measured()?"false":"true",lane==dtlane::Lane::Outer?"outer":"inner");
            projector.write_state(file);
            std::fputs("}\n",file);
        };
    }
    void write_state(FILE* file)const {state_writer()(file);}
};
}
