#pragma once
// PC stand-in for QNX <hw/i2c.h>, only what lane_drive.cpp's Motors class uses.
#include <cstdint>

#define I2C_ADDRFMT_7BIT 1
#define DCMD_I2C_SEND 0x1001

typedef struct { uint32_t addr; uint32_t fmt; } i2c_addr_t;
typedef struct { i2c_addr_t slave; uint32_t len; uint32_t stop; } i2c_send_t;

// lane_drive.cpp opens "/dev/i2c1", which does not exist on the PC. Calls to open()
// written after this header go through fake_qnx_open, which returns a placeholder
// descriptor for that path and calls the real open() for every other path.
int fake_qnx_open(const char* path, int flags, ...);
#define open(...) fake_qnx_open(__VA_ARGS__)
