# sim_bridge — lane_drive를 MuJoCo 시뮬레이터에서 실행

`examples/lane_drive.cpp`와 `include/`를 **수정하지 않고** PC(WSL Ubuntu 22.04)용으로 빌드한다.
QNX 전용 부분만 `fake_qnx/`의 가짜 헤더와 `sim_link.cpp`로 바꾼다.

| QNX 부분 | 시뮬레이터에서 |
|---|---|
| `camera_open` / `camera_start_viewfinder` | 시뮬레이터(UDP 8766)의 JPEG 프레임을 받아 NV12로 바꿔 `on_frame`에 넘김 |
| `/dev/i2c1` + `devctl` (모터 0x16) | `[0x01,1,L,1,R]` → `{"type":"pwm","left":L/255,"right":R/255}` 전송, 정지(0x02) → 0,0 |
| 초음파 (`sys/neutrino.h`, GPIO) | 센서 없음. 실차의 기본값(`LANE_ULTRASONIC` 미설정)과 같이 꺼짐 |

## 빌드 (WSL)

```sh
bash sim_bridge/build.sh      # → sim_bridge/build/lane_drive_sim
```

필요 패키지: `g++`, `libopencv-dev` (WSL은 OpenCV 4.5.4, 실차는 4.12.0).

## 실행 (WSL, 터미널 2개)

```sh
# 1) 시뮬레이터 (raspbot_sim_only 폴더). 이 PC에서 실시간이 유지되는 설정은 --camera-effects off
MUJOCO_GL=egl ~/raspbot_sim_venv/bin/python sim.py --headless --seconds 40 --camera-effects off --output ~/simrun/sim.csv

# 2) 주행 코드 (launch와 같은 환경값)
LANE_ROUTE=outer LANE_GAIN_MIN=130 LANE_RECORD_PREFIX=$HOME/simrun/lane_run ./sim_bridge/build/lane_drive_sim 4 80 30
```

`--diagnostic`을 붙이면 모터 명령을 보내지 않는다. `SIM_PORT`로 포트 변경, `SIM_LINK_VERBOSE=1`로 연결 로그 출력.
WSL의 `/tmp`는 WSL이 다시 시작되면 지워질 수 있으므로 기록은 홈 폴더에 둔다.
