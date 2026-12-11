#pragma once
// PC stand-in for QNX devctl(): the motor I2C packet is forwarded to the simulator.
#include <cstddef>

#ifndef EOK
#define EOK 0
#endif

int devctl(int fd, int dcmd, void* data, std::size_t nbytes, int* info);
