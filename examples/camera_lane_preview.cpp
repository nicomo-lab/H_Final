#include "curve_follow.hpp"
#include <array>
#include <chrono>
#include <condition_variable>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <mutex>
#include <unistd.h>

namespace {
constexpr int width = 384;
constexpr int height = 216;
std::mutex mutex;
std::condition_variable ready;
cv::Mat latest;
std::chrono::steady_clock::time_point latest_received;
unsigned sequence = 0;
volatile std::sig_atomic_t stopped = 0;
void stop(int) { stopped = 1; }
void frame(camera_handle_t, camera_buffer_t* buffer, void*) {
    cv::Mat color;
    try { color=lanevision::color_frame(buffer); }
    catch(const cv::Exception&) { return; }
    if(color.empty()) return;
    std::lock_guard<std::mutex> lock(mutex);
    latest=std::move(color);
    latest_received=std::chrono::steady_clock::now();
    ++sequence;
    ready.notify_one();
}
}
int run_preview(int argc, char** argv) {
    int unit = 4;
    if (argc > 2) {
        return 1;
    }
    if (argc == 2) {
        char* end = nullptr;
        const long number = std::strtol(argv[1], &end, 10);
        if (end == argv[1] || *end || number <= 0 || number >= CAMERA_UNIT_NUM_UNITS) {
            return 1;
        }
        unit = static_cast<int>(number);
    }
    std::signal(SIGINT, stop);
    std::signal(SIGTERM, stop);
    std::signal(SIGPIPE, stop);
    curve::Follower follower;
    camera_handle_t camera = CAMERA_HANDLE_INVALID;
    const auto opened = camera_open(static_cast<camera_unit_t>(unit), CAMERA_MODE_RO, &camera);
    if (opened != CAMERA_EOK) {
        std::fprintf(stderr, "camera_open(%d): %d\n", unit, static_cast<int>(opened));
        return 1;
    }
    const auto started = camera_start_viewfinder(camera, frame, nullptr, nullptr);
    if (started != CAMERA_EOK) {
        std::fprintf(stderr, "camera_start_viewfinder: %d\n", static_cast<int>(started));
        camera_close(camera);
        return 1;
    }
    std::printf("PID %ld\n", static_cast<long>(getpid()));
    std::fflush(stdout);
    bool failed=false;
    unsigned last_sequence = 0;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::minutes(5);
    while (!stopped && std::chrono::steady_clock::now() < deadline) {
        cv::Mat color;
        std::chrono::steady_clock::time_point received;
        {
            std::unique_lock<std::mutex> lock(mutex);
            if (!ready.wait_for(lock, std::chrono::seconds(2), [&] { return sequence != last_sequence; })) {
                std::fputs("No NV12 frame for 2 seconds.\n", stderr);
                break;
            }
            color = latest;
            received=latest_received;
            last_sequence = sequence;
        }
        cv::Mat annotated,rgb;
        try {follower.update(color,&annotated,received);}
        catch(const std::exception& error){
            std::fprintf(stderr,"Lane preview: %s\n",error.what());failed=true;break;
        }
        cv::cvtColor(annotated,rgb,cv::COLOR_BGR2RGB);
        if (std::printf("P6\n%d %d\n255\n", width, height) < 0 ||
            std::fwrite(rgb.data, 1, rgb.total()*3, stdout) != rgb.total()*3 ||
            std::fflush(stdout) != 0) {
            break;
        }
        usleep(100000);
    }
    camera_stop_viewfinder(camera);
    camera_close(camera);
    return failed?1:0;
}

int main(int argc,char** argv){
    try {return run_preview(argc,argv);}
    catch(const std::exception& error){std::fprintf(stderr,"Lane preview: %s\n",error.what());return 1;}
}
