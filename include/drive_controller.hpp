#pragma once
#include <algorithm>
#include <cmath>
#include <chrono>

struct WheelCommand { int left; int right; };
class DriveController {
    double trim_=0;
    double left_=0,right_=0;
    bool started_=false;
    std::chrono::steady_clock::time_point previous_{};
public:
    WheelCommand update(double offset, double heading, int pwm, bool limited, int left_bias, int right_bias) {
        const auto now=std::chrono::steady_clock::now();
        double dt=started_?std::chrono::duration<double>(now-previous_).count():0.033;
        dt=std::clamp(dt,0.005,0.20);
        const double wanted=std::clamp(0.8*offset+2.0*heading,-45.0,45.0);
        const double alpha=1-std::exp(-dt/0.16);
        trim_+=std::clamp(alpha*(wanted-trim_),-100*dt,100*dt);
        const double turn=std::clamp(std::abs(heading)/25.0,0.0,1.0);
        double base=pwm-20*turn;
        if(limited) base=std::min(base,95.0);
        const double target_left=std::clamp(base+trim_+left_bias,0.0,150.0);
        const double target_right=std::clamp(base-trim_+right_bias,0.0,150.0);
        if(!started_) {
            left_=target_left;right_=target_right;
        } else {
            left_+=std::clamp(target_left-left_,-100*dt,100*dt);
            right_+=std::clamp(target_right-right_,-100*dt,100*dt);
        }
        previous_=now;started_=true;
        return {static_cast<int>(std::lround(left_)),static_cast<int>(std::lround(right_))};
    }
};
struct PathDriveParams {
    // Maximum PWM change per second for each wheel (previously fixed at 80).
    double slew_pwm_per_s=180;
    // Curvature low-pass time constant in seconds (previously fixed at 0.15).
    double curvature_tau_s=.08;
    // PWM below which a wheel does not turn under load; 0 disables compensation.
    // Measure on the vehicle with motor_balance before setting.
    double motor_deadband=0;
    // After a lost frame the motors are stopped. false: the next valid frame starts
    // directly at the computed PWM, as the very first start does. true: ramp up from
    // 0 at slew_pwm_per_s (previous behaviour, nearly stalls the car for ~0.3 s).
    bool restart_from_zero=false;
    // 2026-12-11 (simulator, sim_bridge/): the skid-steered car does not turn at all
    // until the left/right PWM difference reaches about 15, whatever the base PWM
    // (sim: diff 12 -> 0.00 rad/s, 20 -> 0.15, 28 -> 0.44). Small steering commands
    // were lost, so bend entries were late and corrections after a bend did nothing.
    // turn_deadband (total PWM difference) is added on top of the computed
    // difference, faded in as |curvature| grows to turn_deadband_kappa (normalized
    // lane-width units), so a straight-road command near 0 stays nearly unchanged.
    // 0 disables (LANE_TURN_DEADBAND). Real-car value not measured yet.
    double turn_deadband=0;
    double turn_deadband_kappa=.2;
};
class PathDriveController {
    PathDriveParams params_;
    double filtered_=0,left_=0,right_=0;
    bool started_=false,recovering_=false;
    std::chrono::steady_clock::time_point previous_{};
public:
    explicit PathDriveController(PathDriveParams params={}):params_(params){}
    const PathDriveParams& params()const{return params_;}
    void reset(){started_=false;recovering_=true;filtered_=0;left_=right_=0;}
    WheelCommand update(double curvature,int pwm,int left_bias,int right_bias,double speed_fraction=0) {
        if(!std::isfinite(curvature)){reset();return {0,0};}
        const auto now=std::chrono::steady_clock::now();
        const double dt=started_?std::clamp(std::chrono::duration<double>(now-previous_).count(),.005,.2):.033;
        const bool jump=!started_&&(!recovering_||!params_.restart_from_zero);
        if(jump)filtered_=curvature;
        else if(params_.curvature_tau_s<=0)filtered_=curvature;
        else filtered_+=(1-std::exp(-dt/params_.curvature_tau_s))*(curvature-filtered_);
        // Track half-width / lane width is a configurable approximation, not measured calibration.
        constexpr double half_track=.25;
        const double minimum_pwm=std::max(60,pwm-20);
        const double velocity=minimum_pwm+(pwm-minimum_pwm)*std::clamp(speed_fraction,0.0,1.0);
        const double difference=std::clamp(filtered_*half_track,-.85,.85);
        // Wheel speed is treated as proportional to PWM above the dead band.
        // The left/right ratio is applied to that effective part, so straight-line
        // PWM is unchanged and the inner wheel stays above the dead band in turns.
        const double deadband=std::clamp(params_.motor_deadband,0.0,velocity);
        const double effective=velocity-deadband;
        // Turn dead band: extra half-difference per wheel, same sign as the turn.
        double extra=0;
        if(params_.turn_deadband>0&&params_.turn_deadband_kappa>0){
            const double fade=std::clamp(std::abs(filtered_)/params_.turn_deadband_kappa,0.0,1.0);
            extra=(filtered_>0?1:filtered_<0?-1:0)*.5*params_.turn_deadband*fade;
        }
        const double desired_left=std::clamp(deadband+effective*(1+difference)+extra+left_bias,0.0,150.0);
        const double desired_right=std::clamp(deadband+effective*(1-difference)-extra+right_bias,0.0,150.0);
        const double step=params_.slew_pwm_per_s*dt;
        if(jump){left_=desired_left;right_=desired_right;}
        else {
            left_+=std::clamp(desired_left-left_,-step,step);
            right_+=std::clamp(desired_right-right_,-step,step);
        }
        started_=true;recovering_=false;previous_=now;
        return {int(std::lround(left_)),int(std::lround(right_))};
    }
};
