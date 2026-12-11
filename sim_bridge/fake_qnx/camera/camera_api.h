#pragma once
// PC stand-in for the QNX camera API, only the parts lane_drive.cpp uses.
// Frames come from the MuJoCo simulator over UDP (see ../../sim_link.cpp) and are
// handed to the viewfinder callback as NV12, like the real IMX708 viewfinder.
#include <cstdint>

typedef int camera_handle_t;
#define CAMERA_HANDLE_INVALID (-1)
typedef int camera_unit_t;
#define CAMERA_UNIT_NUM_UNITS 16

typedef enum { CAMERA_EOK = 0, CAMERA_EIO = 5, CAMERA_EINVAL = 22 } camera_error_t;
typedef enum { CAMERA_MODE_RO = 1 } camera_mode_t;
typedef enum { CAMERA_FRAMETYPE_NV12 = 4 } camera_frametype_t;

typedef struct {
    uint32_t width, height, stride;
    int64_t uv_offset;
    uint32_t uv_stride;
} camera_frame_nv12_t;

typedef union { camera_frame_nv12_t nv12; } camera_framedesc_t;

typedef struct {
    camera_frametype_t frametype;
    uint64_t framesize;
    void* framebuf;
    camera_framedesc_t framedesc;
} camera_buffer_t;

typedef void (*camera_viewfinder_cb)(camera_handle_t, camera_buffer_t*, void*);
typedef void (*camera_status_cb)(camera_handle_t, int, uint16_t, void*);

camera_error_t camera_open(camera_unit_t unit, uint32_t mode, camera_handle_t* handle);
camera_error_t camera_start_viewfinder(camera_handle_t handle, camera_viewfinder_cb viewfinder,
                                       camera_status_cb status, void* arg);
camera_error_t camera_stop_viewfinder(camera_handle_t handle);
camera_error_t camera_close(camera_handle_t handle);
