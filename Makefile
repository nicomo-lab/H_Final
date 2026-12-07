CXX := q++ -Vgcc_ntoaarch64le_cxx
CXXFLAGS := -std=gnu++17 -Wall -Wextra -Wpedantic -O2 -g
CPPFLAGS := -Iinclude
BIN_DIR := build/aarch64le

PROGRAMS := \
	$(BIN_DIR)/motor_min \
	$(BIN_DIR)/servo_center_min \
	$(BIN_DIR)/led_min \
	$(BIN_DIR)/ultrasonic_min \
	$(BIN_DIR)/camera_imx708_min

.PHONY: all hardware camera lane_drive clean

all: $(PROGRAMS) $(BIN_DIR)/lane_drive $(BIN_DIR)/camera_lane_preview $(BIN_DIR)/motor_balance

hardware: $(filter-out $(BIN_DIR)/camera_imx708_min,$(PROGRAMS))

camera: $(BIN_DIR)/camera_imx708_min

$(BIN_DIR):
	mkdir -p $(BIN_DIR)

$(BIN_DIR)/motor_min: examples/motor_min.cpp | $(BIN_DIR)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -o $@ $<

$(BIN_DIR)/servo_center_min: examples/servo_center_min.cpp | $(BIN_DIR)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -o $@ $<

$(BIN_DIR)/led_min: examples/led_min.cpp src/qnx_gpio.cpp include/qnx_gpio.hpp | $(BIN_DIR)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -o $@ examples/led_min.cpp src/qnx_gpio.cpp

$(BIN_DIR)/ultrasonic_min: examples/ultrasonic_min.cpp src/qnx_gpio.cpp include/qnx_gpio.hpp | $(BIN_DIR)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -o $@ examples/ultrasonic_min.cpp src/qnx_gpio.cpp

$(BIN_DIR)/camera_imx708_min: examples/camera_imx708_min.cpp | $(BIN_DIR)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -o $@ $< -lcamapi

OPENCV_ROOT := third_party/opencv
OPENCV_CPPFLAGS := -I$(OPENCV_ROOT)/include/opencv4
OPENCV_LIBS := $(OPENCV_ROOT)/lib/libopencv_imgproc.a $(OPENCV_ROOT)/lib/libopencv_core.a $(OPENCV_ROOT)/lib/opencv4/3rdparty/libzlib.a

lane_drive: $(BIN_DIR)/lane_drive

$(BIN_DIR)/lane_drive: examples/lane_drive.cpp src/qnx_gpio.cpp include/qnx_gpio.hpp include/ultrasonic.hpp include/diagnostic_recording.hpp include/lane_vision.hpp include/drive_controller.hpp include/curve_follow.hpp include/dt_segments.hpp include/dt_control.hpp include/dt_projection.hpp include/boundary_selection.hpp | $(BIN_DIR)
	$(CXX) $(CPPFLAGS) $(OPENCV_CPPFLAGS) $(CXXFLAGS) -o $@ $< src/qnx_gpio.cpp $(OPENCV_LIBS) -lcamapi

$(BIN_DIR)/camera_lane_preview: examples/camera_lane_preview.cpp include/lane_vision.hpp include/curve_follow.hpp include/dt_segments.hpp include/dt_control.hpp include/dt_projection.hpp include/boundary_selection.hpp | $(BIN_DIR)
	$(CXX) $(CPPFLAGS) $(OPENCV_CPPFLAGS) $(CXXFLAGS) -o $@ $< $(OPENCV_LIBS) -lcamapi

clean:
	rm -rf build




$(BIN_DIR)/motor_balance: examples/motor_balance.cpp | $(BIN_DIR)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -o $@ $<

