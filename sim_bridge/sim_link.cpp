// PC side of the fake QNX layer: connects the unmodified lane_drive.cpp to the
// MuJoCo simulator (raspbot_sim_only/sim.py, control_link.py) over localhost UDP.
//
//   simulator -> {"type":"camera","sequence":N,...,"image_jpeg":"<base64>"}
//             -> decoded, converted to NV12, passed to lane_drive's on_frame()
//   lane_drive Motors::drive/stop (I2C 0x16 packet via devctl)
//             -> {"type":"pwm","sequence":N,"left":pwm/255,"right":pwm/255}
//
// Environment: SIM_PORT (default 8766), SIM_LINK_VERBOSE=1 prints link events,
// SIM_FRAME_DELAY_MS (0..200, default 0) delays every frame before lane_drive sees it.
#include <fcntl.h>
#include <unistd.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>

#include "camera/camera_api.h"
#include "devctl.h"
#include "hw/i2c.h"
#undef open
#include "qnx_gpio.hpp"

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace {
using Clock = std::chrono::steady_clock;

constexpr camera_handle_t kHandle = 1;
int i2c_placeholder = -1;
int sock = -1;
sockaddr_in sim_addr{};
std::atomic<long long> latest_sequence{-1};
std::atomic<bool> running{false};
std::thread viewfinder_thread;
std::mutex send_mutex;
bool verbose = false;
std::chrono::milliseconds frame_delay{0};

void send_json(const std::string& text) {
    if (sock < 0) return;
    std::lock_guard<std::mutex> lock(send_mutex);
    sendto(sock, text.data(), text.size(), 0, reinterpret_cast<const sockaddr*>(&sim_addr), sizeof(sim_addr));
}

// Value of a JSON key in the simulator's packet (json.dumps output, flat enough for this).
const char* find_value(const char* text, const char* key) {
    const std::string quoted = std::string("\"") + key + "\"";
    const char* at = std::strstr(text, quoted.c_str());
    if (!at) return nullptr;
    at += quoted.size();
    while (*at == ' ' || *at == ':') ++at;
    return at;
}

bool base64_decode(const char* begin, const char* end, std::vector<unsigned char>& out) {
    static int table[256];
    static bool ready = false;
    if (!ready) {
        for (int& v : table) v = -1;
        const char* alphabet = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
        for (int i = 0; i < 64; ++i) table[static_cast<unsigned char>(alphabet[i])] = i;
        ready = true;
    }
    out.clear();
    out.reserve((end - begin) * 3 / 4);
    unsigned buffer = 0;
    int bits = 0;
    for (const char* p = begin; p < end; ++p) {
        if (*p == '=') break;
        const int v = table[static_cast<unsigned char>(*p)];
        if (v < 0) return false;
        buffer = (buffer << 6) | static_cast<unsigned>(v);
        bits += 6;
        if (bits >= 8) {
            bits -= 8;
            out.push_back(static_cast<unsigned char>((buffer >> bits) & 0xff));
        }
    }
    return true;
}

void viewfinder(camera_viewfinder_cb callback, void* arg) {
    std::vector<char> packet(70000);
    std::vector<unsigned char> jpeg;
    std::vector<unsigned char> nv12;
    auto last_frame = Clock::time_point{};
    auto last_hello = Clock::time_point{};
    long long frames = 0;
    // SIM_FRAME_DELAY_MS: each frame is handed to lane_drive this long after it arrived,
    // to imitate the real camera pipeline latency (frames keep their order; the PWM reply
    // carries the delayed frame's sequence, which the simulator accepts for 0.25 s).
    struct Pending { Clock::time_point due; long long sequence; int w, h; std::vector<unsigned char> data; };
    std::deque<Pending> delayed;
    auto deliver = [&] {
        while (!delayed.empty() && delayed.front().due <= Clock::now()) {
            Pending& f = delayed.front();
            camera_buffer_t buffer{};
            buffer.frametype = CAMERA_FRAMETYPE_NV12;
            buffer.framesize = f.data.size();
            buffer.framebuf = f.data.data();
            buffer.framedesc.nv12.width = f.w;
            buffer.framedesc.nv12.height = f.h;
            buffer.framedesc.nv12.stride = f.w;
            buffer.framedesc.nv12.uv_offset = static_cast<int64_t>(f.w) * f.h;
            buffer.framedesc.nv12.uv_stride = f.w;
            latest_sequence = f.sequence;
            callback(kHandle, &buffer, arg);
            delayed.pop_front();
        }
    };
    while (running) {
        deliver();
        const auto now = Clock::now();
        // Announce ourselves until frames flow (the simulator may start after us).
        if (now - last_frame > std::chrono::milliseconds(500) &&
            now - last_hello > std::chrono::milliseconds(500)) {
            send_json("{\"type\":\"hello\"}");
            last_hello = now;
            if (verbose) std::fprintf(stderr, "[sim_link] hello -> 127.0.0.1:%d\n", ntohs(sim_addr.sin_port));
        }
        const ssize_t size = recv(sock, packet.data(), packet.size() - 1, 0);
        if (size <= 0) continue;  // receive timeout: 100 ms, or 3 ms with a frame delay
        packet[size] = '\0';
        const char* seq_text = find_value(packet.data(), "sequence");
        const char* image = find_value(packet.data(), "image_jpeg");
        if (!seq_text || !image || *image != '"') continue;
        const char* image_end = std::strchr(image + 1, '"');
        if (!image_end || !base64_decode(image + 1, image_end, jpeg)) continue;
        const cv::Mat bgr = cv::imdecode(jpeg, cv::IMREAD_COLOR);
        if (bgr.empty() || bgr.cols % 2 || bgr.rows % 2) continue;
        // BGR -> I420 -> NV12 (Y plane, then interleaved U,V), as the real viewfinder delivers.
        cv::Mat i420;
        cv::cvtColor(bgr, i420, cv::COLOR_BGR2YUV_I420);
        const int w = bgr.cols, h = bgr.rows;
        const size_t y_size = static_cast<size_t>(w) * h, quarter = y_size / 4;
        nv12.resize(y_size * 3 / 2);
        std::memcpy(nv12.data(), i420.data, y_size);
        const unsigned char* u = i420.data + y_size;
        const unsigned char* v = u + quarter;
        unsigned char* uv = nv12.data() + y_size;
        for (size_t i = 0; i < quarter; ++i) { uv[2 * i] = u[i]; uv[2 * i + 1] = v[i]; }
        last_frame = Clock::now();
        if (verbose && ++frames == 1) std::fprintf(stderr, "[sim_link] first frame %dx%d\n", w, h);
        delayed.push_back({last_frame + frame_delay, std::strtoll(seq_text, nullptr, 10), w, h, nv12});
        if (verbose && frames % 100 == 0)
            std::fprintf(stderr, "[sim_link] frame %lld: %zu frame(s) waiting (delay %lld ms)\n",
                         frames, delayed.size(), static_cast<long long>(frame_delay.count()));
        deliver();
    }
}
}  // namespace

// ----- camera API ---------------------------------------------------------------------
camera_error_t camera_open(camera_unit_t, uint32_t, camera_handle_t* handle) {
    verbose = std::getenv("SIM_LINK_VERBOSE") && std::strcmp(std::getenv("SIM_LINK_VERBOSE"), "1") == 0;
    int port = 8766;
    if (const char* text = std::getenv("SIM_PORT")) port = std::atoi(text);
    if (port < 1 || port > 65535) return CAMERA_EINVAL;
    sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0) return CAMERA_EIO;
    if (const char* text = std::getenv("SIM_FRAME_DELAY_MS")) {
        const int ms = std::atoi(text);
        if (ms < 0 || ms > 200) return CAMERA_EINVAL;
        frame_delay = std::chrono::milliseconds(ms);
    }
    timeval timeout{0, frame_delay.count() > 0 ? 3000 : 100000};
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
    int buffer = 1 << 20;
    setsockopt(sock, SOL_SOCKET, SO_RCVBUF, &buffer, sizeof(buffer));
    sim_addr.sin_family = AF_INET;
    sim_addr.sin_port = htons(static_cast<uint16_t>(port));
    sim_addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    *handle = kHandle;
    std::fprintf(stderr, "[sim_link] camera = MuJoCo simulator on 127.0.0.1:%d\n", port);
    return CAMERA_EOK;
}

camera_error_t camera_start_viewfinder(camera_handle_t handle, camera_viewfinder_cb callback,
                                       camera_status_cb, void* arg) {
    if (handle != kHandle || sock < 0 || !callback || running) return CAMERA_EINVAL;
    running = true;
    viewfinder_thread = std::thread(viewfinder, callback, arg);
    return CAMERA_EOK;
}

camera_error_t camera_stop_viewfinder(camera_handle_t handle) {
    if (handle != kHandle) return CAMERA_EINVAL;
    running = false;
    if (viewfinder_thread.joinable()) viewfinder_thread.join();
    send_json("{\"type\":\"stop\"}");  // simulator sets both wheels to 0 and drops us
    return CAMERA_EOK;
}

camera_error_t camera_close(camera_handle_t handle) {
    if (handle != kHandle) return CAMERA_EINVAL;
    if (sock >= 0) close(sock);
    sock = -1;
    return CAMERA_EOK;
}

// ----- motor I2C ----------------------------------------------------------------------
int fake_qnx_open(const char* path, int flags, ...) {
    if (std::strcmp(path, "/dev/i2c1") == 0) {
        if (i2c_placeholder < 0) i2c_placeholder = open("/dev/null", O_RDWR);
        return i2c_placeholder >= 0 ? dup(i2c_placeholder) : -1;
    }
    mode_t mode = 0;
    if (flags & O_CREAT) {
        va_list args;
        va_start(args, flags);
        mode = static_cast<mode_t>(va_arg(args, int));
        va_end(args);
    }
    return open(path, flags, mode);
}

int devctl(int, int dcmd, void* data, std::size_t nbytes, int*) {
    if (dcmd != DCMD_I2C_SEND || nbytes < sizeof(i2c_send_t)) return EINVAL;
    const auto* header = static_cast<const i2c_send_t*>(data);
    const auto* bytes = reinterpret_cast<const unsigned char*>(header + 1);
    if (header->slave.addr != 0x16 || header->len > nbytes - sizeof(i2c_send_t)) return EINVAL;
    double left = 0, right = 0;
    if (header->len == 5 && bytes[0] == 0x01) {
        // [0x01, L_DIR, L_PWM, R_DIR, R_PWM]; lane_drive always sends direction 1 (forward).
        // Any other direction value is treated as reverse here (not used by lane_drive).
        left = (bytes[1] == 1 ? 1 : -1) * bytes[2] / 255.0;
        right = (bytes[3] == 1 ? 1 : -1) * bytes[4] / 255.0;
    } else if (!(header->len == 2 && bytes[0] == 0x02)) {
        return EINVAL;  // only drive (0x01) and stop (0x02) are used by lane_drive
    }
    const long long sequence = latest_sequence;
    if (sequence < 0) return EOK;  // no frame yet: the simulated car is already stopped
    char text[160];
    std::snprintf(text, sizeof(text), "{\"type\":\"pwm\",\"sequence\":%lld,\"left\":%.6f,\"right\":%.6f}",
                  sequence, left, right);
    send_json(text);
    return EOK;
}

// ----- GPIO (ultrasonic): no sensor in the simulator ------------------------------------
namespace qnx_gpio {
Client::Client() : fd_(-1) {}
Client::~Client() = default;
bool Client::is_open() const { return false; }
bool Client::setup(unsigned, Direction) { return false; }
bool Client::setup_with_pull(unsigned, Direction, Pull) { return false; }
bool Client::write(unsigned, Level) { return false; }
bool Client::add_edge_event(unsigned, int, Edge, int) { return false; }
bool Client::send(void*, std::size_t, bool) { return false; }
}  // namespace qnx_gpio
