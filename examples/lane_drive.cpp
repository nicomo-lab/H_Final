#include "lane_vision.hpp"
#include "drive_controller.hpp"
#include "curve_follow.hpp"
#include "diagnostic_recording.hpp"
#include "ultrasonic.hpp"
#include <deque>
#include <string>
#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <mutex>

#include <camera/camera_api.h>
#include <devctl.h>
#include <fcntl.h>
#include <hw/i2c.h>
#include <thread>
#include <unistd.h>

extern "C" { extern char** environ; }  // POSIX; declared here in case unistd.h does not

namespace {
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;






constexpr auto kFrameTimeout = 200ms;
volatile std::sig_atomic_t interrupted = 0;

void on_signal(int) { interrupted = 1; }

struct Frame {
    cv::Mat bgr;
    Clock::time_point received{};
    unsigned sequence=0;
};
struct Capture {
    std::mutex mutex;
    std::condition_variable ready;
    Frame latest;
};
void on_frame(camera_handle_t, camera_buffer_t* buffer, void* context) {
    auto received=Clock::now();
    auto& capture=*static_cast<Capture*>(context);
    Frame frame;
    frame.received=received;
    try { frame.bgr=lanevision::color_frame(buffer); }
    catch(const cv::Exception& e) { std::fprintf(stderr,"Camera conversion: %s\n",e.what()); }
    {
        std::lock_guard<std::mutex> lock(capture.mutex);
        if(received<capture.latest.received) return;
        frame.sequence=capture.latest.sequence+1;
        capture.latest=std::move(frame);
    }
    capture.ready.notify_one();
}
class Motors {
public:
    Motors(bool diagnostic) : fd_(diagnostic ? -1 : open("/dev/i2c1", O_RDWR)), diagnostic_(diagnostic) {}
    ~Motors() {
        if (fd_ >= 0) {
            if (!stopped_) {
                stop();
            }
            close(fd_);
        }
    }
    bool available() const { return diagnostic_ || fd_ >= 0; }
    bool stop() {
        if(diagnostic_) return true;
        const std::uint8_t bytes[] = {0x02, 0x00};
        stopped_ = send(bytes, sizeof(bytes));
        return stopped_;
    }
    bool drive(int left, int right) {
        if(diagnostic_) return true;
        const std::uint8_t bytes[] = {
            0x01, 1, static_cast<std::uint8_t>(left), 1, static_cast<std::uint8_t>(right)
        };
        stopped_ = false;
        return send(bytes, sizeof(bytes));
    }

private:
    bool send(const std::uint8_t* data, std::size_t size) {
        struct Packet { i2c_send_t header; std::uint8_t bytes[5]; } packet{};
        packet.header.slave.addr = 0x16;
        packet.header.slave.fmt = I2C_ADDRFMT_7BIT;
        packet.header.len = static_cast<unsigned>(size);
        packet.header.stop = 1;
        std::memcpy(packet.bytes, data, size);
        const int status = devctl(fd_, DCMD_I2C_SEND, &packet,
                                 sizeof(i2c_send_t) + size, nullptr);
        if (status != EOK) {
            std::fprintf(stderr, "Motor I2C: %s (%d)\n", std::strerror(status), status);
        }
        return status == EOK;
    }

    int fd_;
    bool diagnostic_;
    bool stopped_ = false;
};

// 2026-12-07 obstacle avoidance (LANE_AVOID=1; default 0 leaves driving unchanged).
// When the front ultrasonic sees something within trigger_cm outside a curve (in a
// curve the reading is ignored and lane following continues), the
// car runs a fixed, timed S-manoeuvre to the left lane, drives straight, and runs
// the mirror S back. The camera is not used for steering during the manoeuvre.
// Afterwards the car stops and the lane follower starts over exactly as at startup
// (new Follower, stable yellow-left/white-right pair required).
// The times and PWM values below are starting values, not measured on the track.
struct AvoidParams {
    bool enabled=false;
    // LANE_AVOID_CM: start the manoeuvre at or below this distance. 35, not 20: in
    // lane_run_1298449 the distance fell 42.1 -> 21.8 cm from frame 30 to 49 (about
    // 32 cm/s at ~33 ms per frame), so the two first turns (0.8 s) move the car about
    // 26 cm forward. A rough estimate from one run, not a measured speed.
    int trigger_cm=35;
    int stop_cm=10;      // LANE_AVOID_STOP_CM: stop if this close during the manoeuvre (0 = off)
    int pwm=0;           // LANE_AVOID_PWM: speed during the manoeuvre (0 = run base PWM)
    int steer=30;        // LANE_AVOID_STEER: PWM added to one wheel and taken from the other in turns
    // LANE_AVOID_TURN_MS: length of each of the four turn steps. In the second track
    // test 400 ms moved the car about 5 cm sideways (user's estimate); one lane is
    // about 28 cm. Shift of one S ~ steer x turn_ms^2 for small angles, so
    // 400 x sqrt(28/5) = 950 ms. With ~32 cm/s the turn angle reaches ~53 degrees, where
    // the small-angle rule slightly overestimates the shift: 1000 ms may be needed.
    int turn_ms=950;
    // LANE_AVOID_PASS_MS: straight drive in the other lane. Third track test (turn 950 ms):
    // the move over and the return were right, the 2000 ms straight was a bit long.
    int pass_ms=1000;
    // LANE_AVOID_BACK_MS: length of the two return turns (BACK_RIGHT, ALIGN_LEFT);
    // 0 = turn_ms. Both get the same time so the car ends straight; the sideways
    // return grows with its square. 2026-12-11: the car did not get back fully.
    int back_ms=0;
    // LANE_AVOID_ALIGN_MS: length of the last step (ALIGN_LEFT) alone; 0 = back_ms.
    // 2026-12-11 (lane_run_9498641, 9502737, back 900): at the hand-over the camera
    // saw the outer white line across the top of the image and phi was -0.35..-0.75,
    // i.e. the equal-time return left the car pointing right (toward the outer
    // edge), and lane following first had to turn hard left.
    int align_ms=0;
    // LANE_AVOID_CROSS_MS: straight step between BACK_RIGHT and ALIGN_LEFT, so the
    // car keeps crossing toward its lane at the BACK_RIGHT angle before it turns
    // straight again; 0 = none. 2026-12-11 (lane_run_10878993, 10985489, back 900,
    // pass 50): at the hand-over the car was still 0.5..0.8 lane widths left of the
    // centre; the user saw it turn left before it was back.
    int cross_ms=0;
    // LANE_AVOID_DIFF: fixed right-minus-left PWM for driving straight during the
    // manoeuvre, instead of the mean of the last 30 driven frames. 2026-12-11
    // (lane_run_6963217): the obstacle came in a gentle left bend, the mean was the
    // lane-following left turn (+10, PWM 74/86), and the whole manoeuvre turned left.
    // That day the start straight needed about +1.
    bool fixed_diff=false;
    int diff=0;
    // LANE_AVOID_RIGHT_PCT: right-turn steps (ALIGN_RIGHT, BACK_RIGHT) last this % of
    // their time. 2026-12-11 (lane_run_7282705, 7389201): with equal left/right times
    // the car stayed slightly angled left in the other lane and did not get back, i.e.
    // it turns less to the right than to the left.
    int right_pct=100;
    int rearm_ms=5000;   // LANE_AVOID_REARM_MS: time allowed to find the lane pair again
    // LANE_AVOID_RESUME=1: after the manoeuvre keep the camera calibration from the
    // start (Follower::restore) instead of the startup check, which needs 5 frames of
    // a stable yellow-left/white-right pair from standing. Lane following then starts
    // with the first valid lane frame and steers the rest of the way back.
    // 2026-12-11 (lane_run_8450065, video): the car ended about half a lane short,
    // on the yellow line and roughly parallel, and the startup check never passed.
    bool resume=false;
};

// Runs the whole manoeuvre and returns with the motors stopped. straight_diff is
// right-minus-left PWM that kept the car straight just before the obstacle
// (this car needs a difference to go straight). Returns false if it was cut short.
bool avoid_obstacle(Motors& motors,const Ultrasonic& ultrasonic,const AvoidParams& avoid,
                    int pwm,double straight_diff) {
    struct Step { const char* name; int ms; int turn; };  // turn: +1 left, -1 right, 0 straight
    const int back_ms=avoid.back_ms>0?avoid.back_ms:avoid.turn_ms;
    const auto right_ms=[&](int ms){return int(std::lround(ms*avoid.right_pct/100.0));};
    const Step steps[]={
        {"OUT_LEFT",avoid.turn_ms,+1},{"ALIGN_RIGHT",right_ms(avoid.turn_ms),-1},
        {"PASS",avoid.pass_ms,0},
        {"BACK_RIGHT",right_ms(back_ms),-1},{"CROSS",avoid.cross_ms,0},
        {"ALIGN_LEFT",avoid.align_ms>0?avoid.align_ms:back_ms,+1}};
    const double left=pwm-straight_diff/2,right=pwm+straight_diff/2;
    for(const auto& step:steps) {
        if(step.ms<=0)continue;  // e.g. CROSS when LANE_AVOID_CROSS_MS is 0
        // Same sign as PathDriveController: the faster right wheel turns the car left.
        const int l=std::clamp(int(std::lround(left-step.turn*avoid.steer)),0,150);
        const int r=std::clamp(int(std::lround(right+step.turn*avoid.steer)),0,150);
        std::printf("Avoid %s %d ms PWM=%d/%d\n",step.name,step.ms,l,r);
        const auto end=Clock::now()+std::chrono::milliseconds(step.ms);
        while(Clock::now()<end) {
            if(interrupted){motors.stop();return false;}
            if(!motors.drive(l,r)){motors.stop();return false;}
            if(avoid.stop_cm>0) {
                const auto reading=ultrasonic.latest();
                if(reading.valid&&Clock::now()-reading.at<300ms&&reading.cm<=avoid.stop_cm) {
                    motors.stop();
                    std::fprintf(stderr,"Avoid: %.1f cm during %s. Stopping.\n",reading.cm,step.name);
                    return false;
                }
            }
            std::this_thread::sleep_for(20ms);
        }
    }
    return motors.stop();
}


int follow_lane(Capture& capture, Motors& motors, DiagnosticRecording& recording,
                int pwm, int seconds, bool diagnostic, int left_bias, int right_bias,
                PathDriveParams drive_params,const Ultrasonic* ultrasonic,int gap_hold_ms,
                const AvoidParams& avoid) {
    // Pointer so the avoidance can start the lane follower over from scratch.
    auto follower=std::make_unique<curve::Follower>();
    PathDriveController controller(drive_params);
    // Right-minus-left PWM of recent straight frames, used to drive straight blind.
    std::deque<int> straight_diffs;
    bool curve_ignore_logged=false;  // one console line per close reading ignored in a curve
    auto last_curve=Clock::time_point{};  // last |kappa| > 0.8 frame (avoidance curve hold)
    bool rearming=false;  // stopped after an avoidance, waiting for the lane pair again
    WheelCommand last_wheels{0,0};
    auto arm_deadline=Clock::now()+5s;
    auto diagnostic_deadline=Clock::now()+std::chrono::seconds(seconds);
    auto drive_deadline=Clock::time_point::max(),drive_started=drive_deadline;
    auto last_valid=Clock::now();
    bool driving=false,failure_saved=false,announced=false;
    unsigned sequence=0,frames=0,valid_frames=0;
    const char* last_reason="";
    cv::Mat previous_valid;
    std::deque<DiagnosticRecording::EvidenceFrame> history;
    struct Summary {
        unsigned& frames;unsigned& valid;
        ~Summary(){std::printf("Frames=%u valid=%u (%.1f%%)\n",frames,valid,frames?100.0*valid/frames:0);}
    } summary{frames,valid_frames};
    while(!interrupted) {
        recording.check();
        // drive_deadline is max() until the first start, so min() changes nothing then.
        const auto deadline=diagnostic?diagnostic_deadline:(driving?drive_deadline:std::min(arm_deadline,drive_deadline));
        if(rearming&&Clock::now()>=deadline){
            if(Clock::now()>=drive_deadline){std::puts("Test duration finished.");return 0;}
            std::fputs("Lane pair not found again after avoidance. Stopping.\n",stderr);return 1;
        }
        if(Clock::now()>=deadline){
            std::puts(diagnostic?"Diagnostic finished: no motor commands sent.":
                driving?"Test duration finished.":"No stable pair / ground initialization failed.");
            return diagnostic?(driving&&Clock::now()-last_valid<=300ms?0:2):(driving?0:1);
        }
        Frame frame;
        {
            std::unique_lock<std::mutex> lock(capture.mutex);
            if(!capture.ready.wait_until(lock,std::min(deadline,Clock::now()+kFrameTimeout),
                    [&]{return capture.latest.sequence!=sequence;})) {
                if(driving){motors.stop();std::fputs("Camera frame timeout. Stopping.\n",stderr);return 1;}
                continue;
            }
            frame=capture.latest;
        }
        sequence=frame.sequence;++frames;
        const auto vision_start=Clock::now();
        const bool fresh=vision_start-frame.received<kFrameTimeout;
        cv::Mat annotated;
        curve::Command command;
        if(fresh)command=follower->update(frame.bgr,(diagnostic||recording.enabled())?&annotated:nullptr,frame.received);
        else command.reason="STALE_FRAME";
        const auto vision_end=Clock::now();
        if(command.ok)++valid_frames;
        const int base=(!driving||Clock::now()-drive_started<1s)?std::max(80,pwm-5):pwm;
        const bool valid=fresh&&command.ok;
        WheelCommand wheels{0,0};
        // 2026-12-07: a short vision miss while driving keeps the last wheel command
        // instead of stopping and resetting the controller. In lane_run_2125868 all 14
        // misses lasted 1-2 frames and the steering had the same sign before and after.
        // LANE_GAP_HOLD_MS=0 restores the old stop. last_valid is not refreshed while
        // holding, so the 300 ms "Lane lost" limit is unchanged.
        const bool hold=!valid&&driving&&fresh&&gap_hold_ms>0&&
            Clock::now()-last_valid<=std::chrono::milliseconds(gap_hold_ms);
        if(valid)wheels=controller.update(command.kappa,base,left_bias,right_bias,command.speed_fraction);
        else if(hold)wheels=last_wheels;
        else if(driving)controller.reset();
        const auto decision_time=Clock::now();
        bool sent=false,expired=false,motor_failed=false,started_driving=false;
        if(!diagnostic){
            if(!valid){
                if(hold&&!interrupted&&decision_time<deadline){
                    sent=motors.drive(wheels.left,wheels.right);
                    motor_failed=!sent;
                } else if(driving)motor_failed=!motors.stop();
            } else if(!interrupted&&decision_time<deadline){
                if(decision_time-frame.received>=kFrameTimeout){
                    expired=true;
                    motor_failed=!motors.stop();
                } else {
                    sent=motors.drive(wheels.left,wheels.right);
                    motor_failed=!sent;
                    if(sent){
                        last_valid=decision_time;previous_valid=frame.bgr;failure_saved=false;
                        last_wheels=wheels;
                        if(!driving){
                            started_driving=driving=true;
                            drive_started=decision_time;
                            // After an avoidance the run keeps its original end time.
                            if(drive_deadline==Clock::time_point::max())
                                drive_deadline=drive_started+std::chrono::seconds(seconds);
                            rearming=false;
                        }
                    }
                }
            }
        }
        char row[300];
        std::snprintf(row,sizeof(row),"%u,%lld,%d,%s,%d,%d,%.8f,%.8f,%.8f,%d,%d,%d,%.6f,%.6f,%.6f,%.6f,%.6f\n",
            sequence,static_cast<long long>(std::chrono::duration_cast<std::chrono::milliseconds>(frame.received.time_since_epoch()).count()),
            fresh,command.reason,command.mode,command.matches,command.target.x,command.target.y,command.kappa,wheels.left,wheels.right,command.predicted,command.d,command.phi,command.confidence,command.speed_fraction,command.steering_gain);
        using Milliseconds=std::chrono::duration<double,std::milli>;
        // -1 = sensor off or nothing in range, otherwise median distance in cm.
        double ultrasonic_cm=-1;
        if(ultrasonic){
            const auto reading=ultrasonic->latest();
            if(reading.valid&&Clock::now()-reading.at<300ms)ultrasonic_cm=reading.cm;
        }
        recording.write(sequence,frame.bgr,annotated,row,command,*follower,
            Milliseconds(vision_start-frame.received).count(),
            Milliseconds(vision_end-vision_start).count(),
            Milliseconds(decision_time-frame.received).count(),sent,ultrasonic_cm);
        history.push_back({frame.bgr,row});if(history.size()>15)history.pop_front();
        if(expired){
            std::fputs("Frame expired before motor command. Stopping.\n",stderr);return 1;
        }
        if(motor_failed)return 1;
        if(command.ready&&!announced) {
            const auto& model=command.model;
            std::printf("ground init (check LANE_CAMERA_CONFIG for measured projection): a=%.4f horizon=%.2f white_side=%s focal=%s half_track=0.25\n",
                model.a,model.horizon,model.white_side>0?"RIGHT":"LEFT",
                std::getenv("LANE_FOCAL_PX")?std::getenv("LANE_FOCAL_PX"):"320");
            announced=true;
        }
        if(started_driving)std::puts("Startup confirmed: stable lane pair + common path. Driving.");
        if(diagnostic||std::strcmp(last_reason,command.reason)!=0||sequence%10==0) {
            std::printf("frame=%u mode=%s reason=%s init=%d/5 fresh=%d matches=%d k=%+.4f target=(%+.3f,%.3f) PWM=%d/%d predicted=%d d=%.3f phi=%.3f q=%.3f speed=%.3f%s gain=%.3f ff=%+.4f%s trim=%+.4f%s us=%.1f width=%.2f yclr=%.2f guard=%+.3f\n",
                sequence,hold&&sent?"HOLD":command.mode==2?"PAIR":command.mode==1?"WHITE":command.mode==3?"YELLOW":"WAIT",command.reason,
                command.calibration_count,fresh,command.matches,command.kappa,command.target.x,command.target.y,wheels.left,wheels.right,command.predicted,command.d,command.phi,command.confidence,command.speed_fraction,command.early_slow?" EARLY":"",command.steering_gain,
                command.kappa_ff,command.curve_fit?(command.ff_full?(command.ff_held?"(hold) FULL":" FULL"):command.ff_held?"(hold)":command.ff_path?"(path)":""):"(no fit)",command.kappa_trim,command.boundary_path?(command.aim_rejected?" ALONG REJ":" ALONG"):"",ultrasonic_cm,
                command.lane_width,command.yellow_clearance,command.kappa_guard);
            last_reason=command.reason;
        }
        if(avoid.enabled&&!diagnostic&&driving&&sent) {
            // The obstacle is expected within about 1 m of the start, i.e. on the start
            // straight a second or two after starting. So no "settled straight" streak
            // is required (it stopped the first test, lane_run_1298449: 12 of 15 frames).
            // Right-minus-left PWM of the last <=30 driven frames, to drive straight blind.
            straight_diffs.push_back(wheels.right-wheels.left);
            if(straight_diffs.size()>30)straight_diffs.pop_front();
            const bool near=ultrasonic_cm>0&&ultrasonic_cm<=avoid.trigger_cm;
            // Clear curve: |FF| >= 0.5 or |kappa| > 0.8. In the first 2.5 s of the recorded
            // runs that started on a clean straight, |kappa| stayed <= 0.55 and |FF| >= 0.5
            // appeared in at most 2 of ~73 frames; inside curves both are well above.
            // Strong steering (|kappa| > 0.8) keeps counting as curve for 0.5 s: in
            // lane_run_1019921 kappa jumped to +0.07 for one frame (211) between -1.17 and
            // -1.01 inside a curve, with a guard wall at 30.9 cm; that frame alone would
            // have started an avoidance. |FF| >= 0.5 counts only for its own frame: held
            // too, single FF spikes on clean start straights blocked 10-16 frames
            // (~0.5 s) in 4 of 15 recorded runs; this way 0-3 frames.
            if(std::abs(command.kappa)>.8)last_curve=Clock::now();
            const bool curve=std::abs(command.kappa_ff)>=.5||Clock::now()-last_curve<500ms;
            // 2026-12-07: in a curve the distance is ignored and lane following goes on.
            // Obstacles are placed only on straights, and the track's guard walls stand
            // ahead of the car in curves (it used to stop and end the run there).
            if(near&&curve&&!curve_ignore_logged) {
                std::printf("Ultrasonic %.1f cm ignored in a curve (ff=%+.3f k=%+.3f)\n",
                            ultrasonic_cm,command.kappa_ff,command.kappa);
                curve_ignore_logged=true;
            }
            if(!near)curve_ignore_logged=false;  // log again for the next close reading
            if(near&&!curve) {
                double diff=0;
                for(int value:straight_diffs)diff+=value;
                diff/=double(straight_diffs.size());
                // Start-straight averages in the recorded runs were -8..+8; a larger value
                // is lane-centring steering, not the straight-driving difference.
                diff=std::clamp(diff,-10.0,10.0);
                if(avoid.fixed_diff)diff=avoid.diff;
                const int avoid_pwm=avoid.pwm>0?avoid.pwm:pwm;
                std::printf("Obstacle at %.1f cm (frame %u). Avoiding: PWM=%d straight_diff=%+.1f from %zu frames\n",
                            ultrasonic_cm,sequence,avoid_pwm,diff,straight_diffs.size());
                if(!avoid_obstacle(motors,*ultrasonic,avoid,avoid_pwm,diff))return 1;
                const auto calibration=follower->calibration();
                follower=std::make_unique<curve::Follower>();
                if(avoid.resume&&follower->restore(calibration))
                    std::puts("Avoid finished. Stopped; lane following resumes with the start calibration.");
                else
                    std::puts("Avoid finished. Stopped; looking for the lane pair again as at startup.");
                controller.reset();
                driving=false;rearming=true;announced=false;failure_saved=false;
                arm_deadline=Clock::now()+std::chrono::milliseconds(avoid.rearm_ms);
                last_wheels={0,0};straight_diffs.clear();history.clear();previous_valid.release();
                continue;
            }
        }
        if(diagnostic) {
            if(command.ok)last_valid=Clock::now();
            if(command.ok&&!driving) {
                driving=true;drive_started=Clock::now();
                std::puts("Diagnostic tracking started; motors disabled.");
            }
            if(frames%15==0){
                recording.preview(frame.bgr,annotated);
            }
            continue;
        }
        if(!valid) {
            if(driving) {
                if(!failure_saved) {
                    recording.failure(previous_valid,frame.bgr,history,*follower);
                    failure_saved=true;
                }
                if(Clock::now()-last_valid>300ms) {
                    std::fputs("Lane lost for 300 ms. Stopping test.\n",stderr);return 1;
                }
            }
            continue;
        }
    }
    return 0;
}

bool parse_number(const char* text, int minimum, int maximum, int& value) {
    char* end = nullptr;
    errno = 0;
    const long number = std::strtol(text, &end, 10);
    if (errno || end == text || *end || number < minimum || number > maximum) {
        return false;
    }
    value = static_cast<int>(number);
    return true;
}
}  // namespace

int main(int argc, char** argv) {
    int unit = 4;
    int pwm = 80;
    int seconds = 30;
    const bool diagnostic=argc==5 && std::strcmp(argv[4],"--diagnostic")==0;
    if (argc > 5 || (argc==5 && !diagnostic) ||
        (argc > 1 && !parse_number(argv[1], 1, CAMERA_UNIT_NUM_UNITS - 1, unit)) ||
        (argc > 2 && !parse_number(argv[2], 80, 150, pwm)) ||
        (argc > 3 && !parse_number(argv[3], 1, 30, seconds))) {
        std::fprintf(stderr, "Usage: %s [camera_unit] [base_pwm 80..150] [seconds: drive 1..30, diagnostic 1..30] [--diagnostic]\n", argv[0]);
        return 1;
    }

    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);
    std::setvbuf(stdout, nullptr, _IOLBF, 0);
    // 2026-12-11: a misspelled LANE_* name would be ignored silently and the run would
    // use the default behaviour. Refuse to start instead. Add new names here.
    {
        static const char* const known[]={"LANE_AIM_REJECT_MS","LANE_BOUNDARY_PATH","LANE_BOUNDARY_SIDE_FLIP",
            "LANE_BOUNDARY_SMOOTH","LANE_CAMERA_CONFIG","LANE_CURVE_FF","LANE_CURVE_OVERRIDE","LANE_CURVE_OVERRIDE_WHITE",
            "LANE_CURVE_RANGE","LANE_EARLY_HOLD_MS","LANE_EARLY_SLOW","LANE_FF_FULL","LANE_FOCAL_PX","LANE_FF_HOLD_MS","LANE_FF_HOLD_STRAIGHT",
            "LANE_GAIN_MAX","LANE_GAIN_MIN","LANE_GAIN_RATE","LANE_GAP_HOLD_MS","LANE_GUARD_GAIN","LANE_KAPPA_TAU_MS",
            "LANE_LEFT_BIAS","LANE_MOTOR_DEADBAND","LANE_PATH_CURVE","LANE_PWM_SLEW","LANE_RECORD_PREFIX",
            "LANE_RESTART_FROM_ZERO","LANE_RIGHT_BIAS","LANE_ROUTE","LANE_TRACK_CONFIG","LANE_TRIM_GATE","LANE_TRIM_HOLD_MS",
            "LANE_TRIM_LIMIT","LANE_TRIM_PAIRED","LANE_TRIM_STEADY","LANE_TRIM_TAU_MS","LANE_TURN_DEADBAND","LANE_ULTRASONIC",
            "LANE_WIDTH_LEARN","LANE_YELLOW_GUARD",
            "LANE_AVOID","LANE_AVOID_ALIGN_MS","LANE_AVOID_BACK_MS","LANE_AVOID_CM","LANE_AVOID_CROSS_MS","LANE_AVOID_DIFF",
            "LANE_AVOID_PASS_MS","LANE_AVOID_PWM","LANE_AVOID_REARM_MS","LANE_AVOID_RESUME","LANE_AVOID_RIGHT_PCT",
            "LANE_AVOID_STEER","LANE_AVOID_STOP_CM","LANE_AVOID_TURN_MS"};
        bool unknown=false;
        for(char** entry=environ;entry&&*entry;++entry){
            if(std::strncmp(*entry,"LANE_",5)!=0)continue;
            const char* equals=std::strchr(*entry,'=');
            const std::string name(*entry,equals?static_cast<std::size_t>(equals-*entry):std::strlen(*entry));
            if(std::none_of(std::begin(known),std::end(known),[&](const char* k){return name==k;})){
                std::fprintf(stderr,"Unknown setting %s (misspelled?). Not starting.\n",name.c_str());
                unknown=true;
            }
        }
        if(unknown)return 1;
    }
    int left_bias=0,right_bias=0;
    const char* lb=std::getenv("LANE_LEFT_BIAS");
    const char* rb=std::getenv("LANE_RIGHT_BIAS");
    if((lb && !parse_number(lb,-20,20,left_bias)) || (rb && !parse_number(rb,-20,20,right_bias))) {
        std::fputs("Motor bias must be -20..20.\n",stderr);return 1;
    }
    PathDriveParams drive_params;
    int slew=static_cast<int>(drive_params.slew_pwm_per_s);
    int tau_ms=static_cast<int>(std::lround(drive_params.curvature_tau_s*1000));
    int deadband=static_cast<int>(drive_params.motor_deadband);
    const char* slew_text=std::getenv("LANE_PWM_SLEW");
    const char* tau_text=std::getenv("LANE_KAPPA_TAU_MS");
    const char* deadband_text=std::getenv("LANE_MOTOR_DEADBAND");
    if((slew_text && !parse_number(slew_text,40,600,slew)) ||
       (tau_text && !parse_number(tau_text,0,300,tau_ms)) ||
       (deadband_text && !parse_number(deadband_text,0,55,deadband))) {
        std::fputs("LANE_PWM_SLEW must be 40..600, LANE_KAPPA_TAU_MS 0..300, LANE_MOTOR_DEADBAND 0..55.\n",stderr);
        return 1;
    }
    drive_params.slew_pwm_per_s=slew;
    drive_params.curvature_tau_s=tau_ms/1000.0;
    drive_params.motor_deadband=deadband;
    int restart_from_zero=0;
    const char* restart_text=std::getenv("LANE_RESTART_FROM_ZERO");
    if(restart_text && !parse_number(restart_text,0,1,restart_from_zero)) {
        std::fputs("LANE_RESTART_FROM_ZERO must be 0 or 1.\n",stderr);
        return 1;
    }
    drive_params.restart_from_zero=restart_from_zero!=0;
    // Total left/right PWM difference added in turns (skid-steer turn dead band); 0 = off.
    int turn_deadband=0;
    const char* turn_deadband_text=std::getenv("LANE_TURN_DEADBAND");
    if(turn_deadband_text && !parse_number(turn_deadband_text,0,60,turn_deadband)) {
        std::fputs("LANE_TURN_DEADBAND must be 0..60.\n",stderr);
        return 1;
    }
    drive_params.turn_deadband=turn_deadband;
    int gap_hold_ms=100;
    const char* gap_text=std::getenv("LANE_GAP_HOLD_MS");
    if(gap_text && !parse_number(gap_text,0,250,gap_hold_ms)) {
        std::fputs("LANE_GAP_HOLD_MS must be 0..250.\n",stderr);
        return 1;
    }
    AvoidParams avoid;
    {
        auto read_env=[](const char* name,int minimum,int maximum,int& value){
            const char* text=std::getenv(name);
            if(text&&!parse_number(text,minimum,maximum,value)){
                std::fprintf(stderr,"%s must be %d..%d.\n",name,minimum,maximum);return false;
            }
            return true;
        };
        int enabled=0,resume=0;
        if(!read_env("LANE_AVOID",0,1,enabled)||!read_env("LANE_AVOID_RESUME",0,1,resume)||!read_env("LANE_AVOID_CM",5,100,avoid.trigger_cm)||
           !read_env("LANE_AVOID_STOP_CM",0,50,avoid.stop_cm)||!read_env("LANE_AVOID_PWM",0,150,avoid.pwm)||
           !read_env("LANE_AVOID_STEER",0,70,avoid.steer)||!read_env("LANE_AVOID_TURN_MS",50,3000,avoid.turn_ms)||
           !read_env("LANE_AVOID_PASS_MS",0,10000,avoid.pass_ms)||!read_env("LANE_AVOID_REARM_MS",500,10000,avoid.rearm_ms)||
           !read_env("LANE_AVOID_BACK_MS",0,3000,avoid.back_ms)||
           !read_env("LANE_AVOID_ALIGN_MS",0,3000,avoid.align_ms)||
           !read_env("LANE_AVOID_CROSS_MS",0,3000,avoid.cross_ms)||
           !read_env("LANE_AVOID_DIFF",-30,30,avoid.diff)||
           !read_env("LANE_AVOID_RIGHT_PCT",50,200,avoid.right_pct))
            return 1;
        avoid.fixed_diff=std::getenv("LANE_AVOID_DIFF")!=nullptr;
        if(avoid.pwm!=0&&avoid.pwm<60){std::fputs("LANE_AVOID_PWM must be 0 or 60..150.\n",stderr);return 1;}
        if(avoid.stop_cm>=avoid.trigger_cm){std::fputs("LANE_AVOID_STOP_CM must be below LANE_AVOID_CM.\n",stderr);return 1;}
        avoid.enabled=enabled!=0;avoid.resume=resume!=0;
    }
    std::puts("Lane build: paired-boundary-center");
    std::printf("Mode=%s left_bias=%d right_bias=%d\n",diagnostic?"DIAGNOSTIC - NO MOTOR I2C":"DRIVE",left_bias,right_bias);
    std::printf("Drive slew=%d PWM/s kappa_tau=%d ms deadband=%d restart_from_zero=%d gap_hold=%d ms turn_deadband=%d\n",slew,tau_ms,deadband,restart_from_zero,gap_hold_ms,turn_deadband);
    if(avoid.enabled)
        std::printf("Avoid=ON trigger=%d cm stop=%d cm pwm=%d steer=%d turn=%d ms pass=%d ms back=%d ms cross=%d ms align=%d ms rearm=%d ms straight_diff=%s right=%d%% resume=%s\n",
                    avoid.trigger_cm,avoid.stop_cm,avoid.pwm>0?avoid.pwm:pwm,avoid.steer,avoid.turn_ms,avoid.pass_ms,
                    avoid.back_ms>0?avoid.back_ms:avoid.turn_ms,avoid.cross_ms,
                    avoid.align_ms>0?avoid.align_ms:avoid.back_ms>0?avoid.back_ms:avoid.turn_ms,avoid.rearm_ms,
                    avoid.fixed_diff?std::getenv("LANE_AVOID_DIFF"):"measured",avoid.right_pct,
                    avoid.resume?"calibration":"startup check");
    else std::puts("Avoid=OFF (LANE_AVOID=1 turns it on)");
    for(const char* name:{"LANE_CURVE_FF","LANE_CURVE_RANGE","LANE_CURVE_OVERRIDE","LANE_CURVE_OVERRIDE_WHITE","LANE_GAIN_MIN","LANE_GAIN_MAX","LANE_GAIN_RATE","LANE_TRIM_TAU_MS","LANE_TRIM_LIMIT","LANE_TRIM_GATE","LANE_TRIM_HOLD_MS","LANE_TRIM_STEADY","LANE_FF_HOLD_MS","LANE_FF_HOLD_STRAIGHT","LANE_EARLY_SLOW","LANE_EARLY_HOLD_MS","LANE_FF_FULL","LANE_BOUNDARY_SMOOTH","LANE_PATH_CURVE","LANE_AIM_REJECT_MS","LANE_TRIM_PAIRED","LANE_BOUNDARY_PATH","LANE_WIDTH_LEARN","LANE_YELLOW_GUARD","LANE_GUARD_GAIN","LANE_BOUNDARY_SIDE_FLIP","LANE_FOCAL_PX"}){
        const char* value=std::getenv(name);
        std::printf("%s=%s ",name,value?value:"default");
    }
    std::puts("(defaults: FF 60, curve range 160, override 12, override white 30, gain min 100, gain max 130, gain rate 400, trim tau 2000, trim limit 40, trim gate 30, trim hold 1000, trim steady 1, ff hold 1000, ff hold straight 1, early slow 50, early hold 800, ff full 0, boundary smooth 2, path curve 0, aim reject 200, trim paired 0, boundary path 1, width learn 0, yellow guard 0, guard gain 400, boundary side flip 1)");
    Motors motors(diagnostic);
    if (!motors.available()) {
        std::perror("/dev/i2c1");
        return 1;
    }
    if (!motors.stop()) {
        return 1;
    }
    std::this_thread::sleep_for(1s);
    if (interrupted) {
        return 0;
    }

    Capture capture;
    camera_handle_t camera = CAMERA_HANDLE_INVALID;
    const auto opened = camera_open(static_cast<camera_unit_t>(unit), CAMERA_MODE_RO, &camera);
    if (opened != CAMERA_EOK || camera == CAMERA_HANDLE_INVALID) {
        std::fprintf(stderr, "camera_open(%d): %d\n", unit, static_cast<int>(opened));
        return 1;
    }

    const auto started = camera_start_viewfinder(camera, on_frame, nullptr, &capture);
    if (started != CAMERA_EOK) {
        std::fprintf(stderr, "camera_start_viewfinder: %d\n", static_cast<int>(started));
        camera_close(camera);
        return 1;
    }

    std::printf("Looking for yellow centerline and white outer boundary in an NV12 frame. Base PWM=%d.\n", pwm);
    // Front ultrasonic ranging (LANE_ULTRASONIC=1 turns it on). A missing sensor
    // only disables the distance column; lane following is unchanged either way.
    // 2026-12-07: off by default, as in the 31 s run; LANE_AVOID=1 turns it on.
    int ultrasonic_on=avoid.enabled?1:0;
    const char* ultrasonic_text=std::getenv("LANE_ULTRASONIC");
    if(ultrasonic_text && !parse_number(ultrasonic_text,0,1,ultrasonic_on)) {
        std::fputs("LANE_ULTRASONIC must be 0 or 1.\n",stderr);
        camera_stop_viewfinder(camera);camera_close(camera);
        return 1;
    }
    Ultrasonic ultrasonic;
    const bool ultrasonic_ready=ultrasonic_on&&ultrasonic.start();
    if(ultrasonic_on&&!ultrasonic_ready)std::perror("Ultrasonic disabled (GPIO 23/24 via /dev/gpio/msg)");
    std::printf("Ultrasonic=%s (logged as us= and ultrasonic_cm)\n",ultrasonic_ready?"ON":"OFF");
    if(avoid.enabled&&!ultrasonic_ready&&!diagnostic) {
        std::fputs("LANE_AVOID=1 needs the ultrasonic sensor (and LANE_ULTRASONIC not 0). Not driving.\n",stderr);
        camera_stop_viewfinder(camera);camera_close(camera);
        return 1;
    }
    int result = 1;
    std::unique_ptr<DiagnosticRecording> recording;
    try {
        recording=std::make_unique<DiagnosticRecording>();
        result = follow_lane(capture, motors, *recording, pwm, seconds, diagnostic, left_bias, right_bias, drive_params,
                             ultrasonic_ready?&ultrasonic:nullptr,gap_hold_ms,avoid);
    } catch (const std::exception& error) {
        std::fprintf(stderr, "Lane processing failed: %s\n", error.what());
    }
    const bool stopped = motors.stop();
    if (!stopped) {
        std::fputs("Stop command failed. Cut vehicle power.\n", stderr);
    }
    const auto stop_camera = camera_stop_viewfinder(camera);
    const auto close_camera = camera_close(camera);
    const bool recorded=!recording||recording->finish();
    return (!stopped || !recorded || stop_camera != CAMERA_EOK || close_camera != CAMERA_EOK) ? 1 : result;
}
