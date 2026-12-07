#pragma once
// Continuous HC-SR04 ranging on a background thread for lane_drive.
// One measurement can block up to 50 ms waiting for the echo, so it must not run
// in the camera/steering loop. Same pins and timing as examples/ultrasonic_min.cpp.
#include "qnx_gpio.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <thread>

#include <sys/neutrino.h>
#include <time.h>

class Ultrasonic {
public:
    using Clock=std::chrono::steady_clock;
    struct Reading {
        bool valid=false;        // false until a good echo arrives, or after errors
        double cm=0;             // median of the last three good echoes
        double raw_cm=0;         // last echo, or -1 when it timed out
        Clock::time_point at{};  // time of the last good echo
    };

    Ultrasonic()=default;
    Ultrasonic(const Ultrasonic&)=delete;
    Ultrasonic& operator=(const Ultrasonic&)=delete;
    ~Ultrasonic(){stop();}

    // Returns false when the GPIO resource manager cannot be used; driving continues.
    bool start() {
        channel_=ChannelCreate(_NTO_CHF_PRIVATE);
        if(channel_==-1)return false;
        connection_=ConnectAttach(0,0,channel_,_NTO_SIDE_CHANNEL,0);
        if(connection_==-1){release();return false;}
        if(!gpio_.is_open()||
           !gpio_.setup(kTrigger,qnx_gpio::Direction::output)||
           !gpio_.write(kTrigger,qnx_gpio::Level::low)||
           !gpio_.setup_with_pull(kEcho,qnx_gpio::Direction::input,qnx_gpio::Pull::off)||
           !gpio_.add_edge_event(kEcho,connection_,qnx_gpio::Edge::both,kEchoEvent)){
            release();return false;
        }
        running_=true;
        worker_=std::thread([this]{run();});
        return true;
    }
    void stop() {
        running_=false;
        if(worker_.joinable())worker_.join();
        release();
    }
    Reading latest() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return reading_;
    }

private:
    static constexpr unsigned kTrigger=23;   // physical pin 16
    static constexpr unsigned kEcho=24;      // physical pin 18
    static constexpr int kEchoEvent=1;
    static constexpr std::uint64_t kEdgeTimeoutNs=50'000'000ULL;
    static constexpr double kSpeedOfSoundCmPerUs=.0343;
    static constexpr double kMaxCm=300;      // beyond this the echo is treated as "nothing"
    static constexpr auto kPeriod=std::chrono::milliseconds(60);  // HC-SR04 minimum cycle

    bool edge(timespec& stamp,std::uint64_t timeout_ns) {
        if(TimerTimeout(CLOCK_MONOTONIC,_NTO_TIMEOUT_RECEIVE,nullptr,&timeout_ns,nullptr)==-1)return false;
        _pulse pulse{};
        if(MsgReceivePulse(channel_,&pulse,sizeof(pulse),nullptr)==-1)return false;
        if(pulse.code!=_PULSE_CODE_MINAVAIL||pulse.value.sival_int!=kEchoEvent)return false;
        return clock_gettime(CLOCK_MONOTONIC,&stamp)==0;
    }
    void drain() {
        // Throw away edges left over from a timed-out cycle so rising/falling stay paired.
        timespec ignored{};
        while(edge(ignored,0)){}
    }
    double measure() {
        drain();
        if(!gpio_.write(kTrigger,qnx_gpio::Level::high))return -1;
        timespec width{0,10'000L};
        nanosleep(&width,nullptr);
        if(!gpio_.write(kTrigger,qnx_gpio::Level::low))return -1;
        timespec rising{},falling{};
        if(!edge(rising,kEdgeTimeoutNs)||!edge(falling,kEdgeTimeoutNs))return -1;
        const double us=((falling.tv_sec-rising.tv_sec)*1e9+(falling.tv_nsec-rising.tv_nsec))/1000.0;
        const double cm=us*kSpeedOfSoundCmPerUs/2;
        return cm>0&&cm<=kMaxCm?cm:-1;
    }
    void run() {
        std::array<double,3> recent{};
        unsigned count=0,failures=0;
        auto next=Clock::now();
        while(running_){
            const double cm=measure();
            const auto now=Clock::now();
            {
                std::lock_guard<std::mutex> lock(mutex_);
                reading_.raw_cm=cm;
                if(cm>0){
                    recent[count++%recent.size()]=cm;failures=0;
                    const unsigned n=std::min<unsigned>(count,recent.size());
                    std::array<double,3> sorted=recent;
                    std::sort(sorted.begin(),sorted.begin()+n);
                    reading_.cm=sorted[n/2];reading_.at=now;reading_.valid=true;
                } else if(++failures>=3){
                    // Three timeouts in a row: nothing in range (or the sensor is not answering).
                    reading_.valid=false;count=0;
                }
            }
            next+=kPeriod;
            if(next<now)next=now;
            std::this_thread::sleep_until(next);
        }
    }
    void release() {
        if(connection_!=-1){ConnectDetach(connection_);connection_=-1;}
        if(channel_!=-1){ChannelDestroy(channel_);channel_=-1;}
    }

    qnx_gpio::Client gpio_;
    int channel_=-1,connection_=-1;
    std::atomic<bool> running_{false};
    std::thread worker_;
    mutable std::mutex mutex_;
    Reading reading_;
};
