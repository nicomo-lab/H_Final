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


int follow_lane(Capture& capture, Motors& motors, DiagnosticRecording& recording,
                int pwm, int seconds, bool diagnostic, int left_bias, int right_bias,
                PathDriveParams drive_params,const Ultrasonic* ultrasonic,int gap_hold_ms) {
    curve::Follower follower;
    PathDriveController controller(drive_params);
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
        const auto deadline=diagnostic?diagnostic_deadline:(driving?drive_deadline:arm_deadline);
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
        if(fresh)command=follower.update(frame.bgr,(diagnostic||recording.enabled())?&annotated:nullptr,frame.received);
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
                            drive_deadline=drive_started+std::chrono::seconds(seconds);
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
        // Logged only for now; the avoidance manoeuvre is not implemented yet.
        // -1 = sensor off or nothing in range, otherwise median distance in cm.
        double ultrasonic_cm=-1;
        if(ultrasonic){
            const auto reading=ultrasonic->latest();
            if(reading.valid&&Clock::now()-reading.at<300ms)ultrasonic_cm=reading.cm;
        }
        recording.write(sequence,frame.bgr,annotated,row,command,follower,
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
                    recording.failure(previous_valid,frame.bgr,history,follower);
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
            "LANE_WIDTH_LEARN","LANE_YELLOW_GUARD"};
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
    std::puts("Lane build: paired-boundary-center");
    std::printf("Mode=%s left_bias=%d right_bias=%d\n",diagnostic?"DIAGNOSTIC - NO MOTOR I2C":"DRIVE",left_bias,right_bias);
    std::printf("Drive slew=%d PWM/s kappa_tau=%d ms deadband=%d restart_from_zero=%d gap_hold=%d ms turn_deadband=%d\n",slew,tau_ms,deadband,restart_from_zero,gap_hold_ms,turn_deadband);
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
    int ultrasonic_on=0;  // 2026-12-07: off by default, as in the 31 s run
    const char* ultrasonic_text=std::getenv("LANE_ULTRASONIC");
    if(ultrasonic_text && !parse_number(ultrasonic_text,0,1,ultrasonic_on)) {
        std::fputs("LANE_ULTRASONIC must be 0 or 1.\n",stderr);
        camera_stop_viewfinder(camera);camera_close(camera);
        return 1;
    }
    Ultrasonic ultrasonic;
    const bool ultrasonic_ready=ultrasonic_on&&ultrasonic.start();
    if(ultrasonic_on&&!ultrasonic_ready)std::perror("Ultrasonic disabled (GPIO 23/24 via /dev/gpio/msg)");
    std::printf("Ultrasonic=%s (logged as us= and ultrasonic_cm; no avoidance yet)\n",ultrasonic_ready?"ON":"OFF");
    int result = 1;
    std::unique_ptr<DiagnosticRecording> recording;
    try {
        recording=std::make_unique<DiagnosticRecording>();
        result = follow_lane(capture, motors, *recording, pwm, seconds, diagnostic, left_bias, right_bias, drive_params,
                             ultrasonic_ready?&ultrasonic:nullptr,gap_hold_ms);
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
