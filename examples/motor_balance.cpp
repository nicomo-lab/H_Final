#include <cerrno>
#include <cstdlib>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <devctl.h>
#include <fcntl.h>
#include <hw/i2c.h>
#include <time.h>
#include <unistd.h>

namespace {

constexpr const char* kI2cDevice = "/dev/i2c1";
constexpr unsigned kRaspbotAddress = 0x16;

// 0 또는 1. 두 값은 실차 모터 배선에 맞춰 각각 확인한다.
constexpr std::uint8_t kLeftForward = 1;
constexpr std::uint8_t kRightForward = 1;

// Bounded calibration pulses; an operator must observe each wheel.
volatile std::sig_atomic_t interrupted=0;
void on_signal(int){interrupted=1;}

bool i2c_send(int fd, const std::uint8_t* bytes, std::size_t count) {
    struct Packet {
        i2c_send_t header;
        std::uint8_t data[5];
    } packet{};

    if (count > sizeof(packet.data)) {
        errno = EINVAL;
        return false;
    }

    packet.header.slave.addr = kRaspbotAddress;
    packet.header.slave.fmt = I2C_ADDRFMT_7BIT;
    packet.header.len = static_cast<unsigned>(count);
    packet.header.stop = 1;
    std::memcpy(packet.data, bytes, count);

    return devctl(fd, DCMD_I2C_SEND, &packet,
                  sizeof(i2c_send_t) + count, nullptr) == EOK;
}

bool stop_motors(int fd) {
    const std::uint8_t command[] = {0x02, 0x00};
    return i2c_send(fd, command, sizeof(command));
}

class StopOnExit {
public:
    explicit StopOnExit(int fd) : fd_(fd) {}
    ~StopOnExit() {
        (void)stop_motors(fd_);
        (void)close(fd_);
    }

private:
    int fd_;
};

}  // namespace

int main(int argc,char** argv) {
    int values[3]={100,100,2};
    if(argc!=4) {std::fprintf(stderr,"Usage: %s left_pwm(0..150) right_pwm(0..150) seconds(1..2)\n",argv[0]);return 1;}
    for(int i=0;i<3;++i) {
        char* end=nullptr;errno=0;long n=std::strtol(argv[i+1],&end,10);
        if(errno || end==argv[i+1] || *end || n<(i==2?1:0) || n>(i==2?2:150)) return 1;
        values[i]=static_cast<int>(n);
    }
    std::signal(SIGINT,on_signal);std::signal(SIGTERM,on_signal);
    const int fd = open(kI2cDevice, O_RDWR);
    if (fd < 0) {
        std::perror("open /dev/i2c1");
        return 1;
    }

    StopOnExit safety_stop(fd);
    if (!stop_motors(fd)) {
        std::perror("initial motor stop");
        return 1;
    }

    sleep(1);
    if(interrupted) return 0;
    const std::uint8_t drive[] = {
        0x01, kLeftForward, static_cast<std::uint8_t>(values[0]), kRightForward, static_cast<std::uint8_t>(values[1])
    };

    std::printf("Balance test PWM=%d/%d duration=%d s\n",values[0],values[1],values[2]);
    if (!i2c_send(fd, drive, sizeof(drive))) {
        std::perror("motor drive command");
        return 1;
    }

    for(int i=0;i<values[2]*100 && !interrupted;++i) usleep(10000);

    if (!stop_motors(fd)) {
        std::perror("motor stop command");
        return 1;
    }

    std::puts("Motor test complete; stop command sent.");
    return 0;
}

