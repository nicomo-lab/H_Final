#pragma once
// PC stand-in for the QNX kernel calls in ultrasonic.hpp. There is no sensor in the
// simulator: ChannelCreate fails, so Ultrasonic::start() returns false and lane_drive
// logs ultrasonic_cm=-1, exactly as on the car with LANE_ULTRASONIC unset (the default).
#include <cstddef>
#include <cstdint>
#include <csignal>
#include <ctime>

#define _NTO_CHF_PRIVATE 0
#define _NTO_SIDE_CHANNEL 0x40000000
#define _NTO_TIMEOUT_RECEIVE 0
#define _PULSE_CODE_MINAVAIL 0

struct _pulse {
    uint16_t type, subtype;
    int8_t code;
    uint8_t zero[3];
    union sigval value;
    int32_t scoid;
};

inline int ChannelCreate(unsigned) { return -1; }
inline int ChannelDestroy(int) { return -1; }
inline int ConnectAttach(uint32_t, int, int, unsigned, int) { return -1; }
inline int ConnectDetach(int) { return -1; }
inline int TimerTimeout(clockid_t, int, const void*, const uint64_t*, uint64_t*) { return -1; }
inline int MsgReceivePulse(int, void*, std::size_t, void*) { return -1; }
