# Raspbot QNX Pi5 차선 주행

Raspberry Pi 5 + QNX 8.0 + Yahboom Raspbot에서 카메라로 **바깥 차로**(왼쪽 노란 중앙선, 오른쪽 흰 바깥선)를 따라 주행하는 코드입니다.
Duckietown의 선분 검출·차로 추정·Pure Pursuit·Gearbox 계산을 C++로 옮긴 뒤, 실제 주행 기록을 보며 커브 주행을 보완해 왔습니다.

- 실행 방법: 아래 [빠른 시작](#빠른-시작)
- 동작 방식: 아래 [동작 방식](#동작-방식)
- 작업 히스토리: [HISTORY.md](HISTORY.md)
- 변경별 상세 설명과 환경변수: [DRIVING_GUIDE.md](DRIVING_GUIDE.md)

> 상태(2026-12-07): 최근 주행(lane_run_5025809)은 약 3/4바퀴 동안 커브에서 반대로 꺾는 프레임 없이 주행했습니다. 다만 같은 코드에서도 주행마다 결과 차이가 있었고, 한 바퀴 이상 반복 완주는 아직 확인하지 않았습니다.

## 빠른 시작

### 1. 준비

- QNX SDP 8.0 (Windows). `build.cmd`는 SDK 위치를 `C:\Users\user\qnx800_2`로 가정합니다. 다른 위치면 `build.cmd` 첫 `call` 줄을 고칩니다.
- QNX Momentics IDE에서 이 폴더를 프로젝트로 엽니다(`.project`, `.cproject` 포함).
- 실행 설정(launch)의 보드 주소는 휴대폰 핫스팟(Wi-Fi) 주소 `172.20.10.3`입니다(2026-12-11 기준). 연결 방법은 [WIFI_HOTSPOT.md](WIFI_HOTSPOT.md).
  - 유선으로 연결할 때는 보드 주소가 `192.168.137.2`(PC 쪽 192.168.137.1)이므로 IDE에서 실행 설정의 대상을 바꿉니다.
- 차량을 바깥 차로의 **직선**에 노란선이 왼쪽, 흰선이 오른쪽에 보이도록 둡니다.

### 2. 빌드

```bat
build.cmd
```

결과는 `build/aarch64le/lane_drive`입니다. IDE에서 프로젝트를 빌드해도 됩니다.

### 3. 주행: `Lane Drive - Raspberry Pi 5.launch` 실행

IDE에서 **Lane Drive - Raspberry Pi 5** 실행 설정을 Run 하면 됩니다. 설정 내용:

| 항목 | 값 | 뜻 |
|---|---|---|
| 인자 | `4 80 24` | 카메라 unit 4, 기준 PWM 80 (80..150), 주행 최대 24초 (1..30, 약 한 바퀴) |
| `LANE_ROUTE` | `outer` | 바깥 차로 |
| `LANE_RECORD_PREFIX` | `/tmp/lane_run` | 주행 기록 저장 위치 |
| `LANE_GAIN_MIN` | `130` | 직선 조향 gain 1.3 |

QNX 셸에서 직접 실행할 때:

```sh
LANE_ROUTE=outer LANE_RECORD_PREFIX=/tmp/lane_run LANE_GAIN_MIN=130 ./lane_drive 4 80 24
```

정상 시작 순서(콘솔):

1. `Lane recording prefix: /tmp/lane_run_<번호>`
2. `CALIBRATING_PAIR init=1/5 ... 5/5`: 노란선·흰선이 5프레임 연속 함께 보여야 출발합니다(5초 안에 안 되면 `No stable pair` 로 종료).
3. `Startup confirmed: stable lane pair + common path. Driving.`
4. 매 프레임 `frame=... k=... PWM=좌/우 speed=... ff=... trim=...`. 커브 직전 감속 시 `EARLY`, 강한 커브 FF 사용 시 `FULL`.

멈추는 경우:

| 메시지 | 뜻 |
|---|---|
| `Lane lost for 300 ms. Stopping test.` | 차선을 300ms 넘게 놓침 (100ms 이하는 직전 명령 유지, 콘솔 `HOLD`) |
| `Frame expired before motor command. Stopping.` | 카메라 프레임이 200ms 넘게 오래된 상태에서 명령을 내려야 했음 |
| `Cannot create diagnostic recording: ... File exists` | 예전 빌드의 문제. 지금은 겹치지 않는 번호를 자동으로 고릅니다 |

### 3-1. 장애물 회피 주행: `Lane Drive Avoid - Raspberry Pi 5.launch`

일반 주행 설정에 장애물 회피를 켠 실행 설정입니다(인자 `4 80 30`). 직선에서 앞 초음파가 35 cm 이내를 보면 정해진 시간으로 왼쪽 차선에 갔다가 원래 차선으로 돌아오고, 그 뒤 차선 주행을 이어 갑니다. 커브에서는 초음파를 무시합니다.

| 항목 | 값 | 뜻 |
|---|---|---|
| `LANE_AVOID` | `1` | 회피 켜기 (초음파 자동 켜짐, 센서가 없으면 출발 안 함) |
| `LANE_AVOID_STEER` / `LANE_AVOID_TURN_MS` | `30` / `800` | 나갈 때 회전 세기 / 두 회전 각각의 시간 |
| `LANE_AVOID_PASS_MS` | `0` | 옆 차선 직진 없음 |
| `LANE_AVOID_BACK_MS` / `LANE_AVOID_CROSS_MS` | `1000` / `0` | 돌아올 때 두 회전 각각의 시간 / 그 사이 직진 없음 |
| `LANE_AVOID_RESUME` | `1` | 회피 후 출발 때 카메라 보정을 그대로 써서 바로 차선 주행 |
| `LANE_AVOID_DIFF` | `0` | 회피 중 직진용 좌우 PWM 차 고정 |

- 콘솔: 시작 때 `Avoid=ON ...`, 회피 때 `Obstacle at ... Avoiding`, `Avoid OUT_LEFT ...` 등 단계별 줄, `Avoid finished ...`.
- 2026-12-11 실차(1차 완성): 출발 직선의 장애물은 8회 모두 회피 후 차로로 돌아와 첫 커브를 통과했습니다. 첫 커브를 빠져나온 직후의 장애물은 회피 뒤 바깥쪽에서 넘겨받는 경우가 많아, 바로 이어지는 왼쪽 커브에서 바깥으로 나가 멈추는 일이 있습니다(1000/1000 설정 4회 중 2회 통과). 자세한 내용은 [DRIVING_GUIDE.md](DRIVING_GUIDE.md) 맨 아래.

### 4. 모터 없이 진단: `Lane Diagnostic - Raspberry Pi 5.launch`

인자 `4 85 30 --diagnostic`. 모터를 열지 않고 같은 계산과 기록(`/tmp/lane_diag_<번호>`)만 합니다. 차를 손으로 밀며 화면 처리 결과를 확인할 때 씁니다.

### 5. 주행 기록 받기 (PC)

```powershell
& ".\Fetch Lane Run.cmd" lane_run last 1      # 가장 최근 1개 (최대 3)
& ".\Fetch Lane Run.cmd" lane_run 5025809     # 번호 지정 (최대 3개)
& ".\Fetch Lane Run.cmd" lane_run all         # 최근 3개 중 아직 안 받은 것
& ".\Fetch Lane Run.cmd" lane_run 5025809 --frames 180-220   # 그 구간 이미지만 추가로
& ".\Fetch Lane Run.cmd" lane_run 5025809 --images           # 이미지 전부 + view.mp4 (오래 걸림)
```

보드 qnxuser 비밀번호를 물어봅니다. 기본은 `runs/lane_run_<번호>/`에 `trace.csv`와 `state.json`만 받습니다(약 100KB, 몇 초).
이미지는 보드에 프레임마다 비압축 PPM(약 250KB)으로 저장돼 주행 한 번에 100MB가 넘을 수 있으므로, 필요할 때만 `--frames A-B`(trace.csv의 frame 번호)나 `--images`(전부, 실패 스냅샷과 `view.mp4` 포함)로 같은 폴더에 받습니다. 같은 번호의 다른 주행이 이미 있으면 `_2` 폴더에 받습니다.

- 이 저장소에는 각 주행의 `trace.csv`만 올라가 있습니다(이미지·영상은 용량 때문에 제외).
- **보드 `/tmp`의 기록은 재부팅해도 지워지지 않고 계속 쌓입니다**(주행당 이미지 약 1,700장). 파일이 root 소유라 root로 지워야 합니다: `cd /tmp; ls | grep '^lane_run_' | xargs rm -f`. 지우면 되돌릴 수 없습니다.

### 6. 기록 분석 도구 (PC, 명령만 다시 계산)

`tools/replay_*.py`는 저장된 `trace.csv`로 조향 명령만 다시 계산합니다. 차의 실제 궤적은 다시 계산하지 않습니다.

```powershell
python -I tools/replay_ff_share.py runs/lane_run_3977260/trace.csv
```

## 동작 방식

한 프레임(384×216, 약 30fps)마다 다음 순서로 계산합니다.

```
카메라(NV12) → 선분 검출 → 바닥 좌표 투영 → 경계 선택 → 목표점(조준점)
 → Pure Pursuit 곡률 + 커브 피드포워드(FF) + 직선 보정(trim)
 → Gearbox(커브 판단, 속도·gain) + 커브 전 미리 감속 → 좌/우 PWM → I2C 모터
```

| 단계 | 파일 | 내용 |
|---|---|---|
| 선분 검출 | `include/dt_segments.hpp` | Duckietown LineDetector를 옮김: HSV 색 마스크, Canny, 팽창, HoughLinesP, 법선 |
| 투영 | `include/dt_projection.hpp` | 영상 좌표 → 차량 기준 바닥 좌표(앞 x, 왼쪽 y). 기본은 출발 직선의 두 선으로 만든 근사값(차로 폭=1). 실측 보정은 `LANE_CAMERA_CONFIG` |
| 출발 판정 | `include/startup_gate.hpp`, `include/lane_vision.hpp` | 출발 전 직선에서 두 경계를 5프레임 연속 확인(초기 방식 유지) |
| 경계 선택 | `include/boundary_selection.hpp` | 같은 색 테이프 조각을 묶고, 출발 때 확인한 두 경계부터 추적 |
| 차로 추정·제어 기본 | `include/dt_control.hpp` | 히스토그램 필터(d, phi), Pure Pursuit, 커브 판단과 Gearbox(pp-navigation) |
| 연결·조준점·FF | `include/curve_follow.hpp` | 아래 설명 |
| 바퀴 명령 | `include/drive_controller.hpp` | 곡률 저역 필터(80ms), PWM 변화 제한(180/s), 좌우 차등 → PWM |
| 실행 루프·안전 | `examples/lane_drive.cpp` | 출발 조건, 200ms 프레임 신선도, 100ms 끊김 유지, 300ms 소실 정지 |
| 기록 | `include/diagnostic_recording.hpp` | 프레임별 CSV(49열)와 원본·표시 이미지 |

### 조준점

- **두 선이 모두 보일 때**: 같은 앞 거리에서 흰선과 노란선의 가운데를 잡고, 차에서 거리 1.0(lookahead, 차로 폭 단위)에 가까운 점을 조준점으로 씁니다.
- **흰선만(또는 노란선만) 보일 때**: 선을 따라 점을 이어 붙인 뒤 반 차로 폭만큼 안쪽으로 옮긴 중앙선에서, 차와의 거리가 1.0을 처음 넘는 점을 씁니다(화면/콘솔 `ALONG`).

### 조향 곡률

1. Pure Pursuit: `k = gain × 2y / |p|²` (p = 조준점, y = 옆 위치).
2. 커브 FF: 중앙 경로 점에 2차식을 맞춘 곡률(`ff`). 조준점 방향과 같거나 조건이 맞으면 60%만큼 섞습니다. 반대 방향이어도 |FF| ≥ 1.0이면 FF를 그대로 씁니다(`FULL`). FF가 잠깐 끊기면 직전 값을 1초에 걸쳐 줄이며 유지합니다(`(hold)`).
3. trim: 두 선이 보이고 안정된 직선에서 남는 쏠림을 천천히 학습해 더합니다.

### 속도

- Gearbox가 커브를 판단하면 속도를 낮추고(기준 80 → 최저 60), 직선에서 다시 올립니다.
- Gearbox는 커브를 늦게 알아채므로, FF가 |FF| ≥ 0.5인 커브를 보면 먼저 최저 속도로 낮추고 0.8초 유지합니다(`EARLY`).

### 주요 환경변수 (기본값)

전체 목록과 각 변경 이유는 [DRIVING_GUIDE.md](DRIVING_GUIDE.md)에 있습니다. 시작할 때 콘솔에 현재 값이 모두 출력됩니다.

| 변수 | 기본 | 내용 (0이면 대부분 이전 동작) |
|---|---|---|
| `LANE_CURVE_FF` | 60 | FF 섞는 비율 % |
| `LANE_FF_FULL` | 0 (꺼짐) | 조준점과 반대여도 FF를 그대로 쓰는 기준(곡률×100). 100이면 2026-12-07~12-10 동작 |
| `LANE_FF_HOLD_MS` / `LANE_FF_HOLD_STRAIGHT` | 1000 / 1 | FF 끊김 유지 시간 / 직선 판단 중에도 유지 |
| `LANE_EARLY_SLOW` / `LANE_EARLY_HOLD_MS` | 50 / 800 | 미리 감속 기준(곡률×100) / 유지 시간 |
| `LANE_GAIN_MIN` / `LANE_GAIN_MAX` | 100 (launch 130) / 130 | 조향 gain 하한/상한 % |
| `LANE_TRIM_TAU_MS` / `LANE_TRIM_STEADY` | 2000 / 1 | trim 학습 시간 상수 / 안정 직선에서만 학습 |
| `LANE_GAP_HOLD_MS` | 100 | 차선을 잠깐 놓쳤을 때 직전 명령 유지 시간 |
| `LANE_CURVE_OVERRIDE` / `LANE_CURVE_OVERRIDE_WHITE` | 12 / 30 | 조준점이 반대쪽이어도 FF를 섞는 옆 거리 한계(차로 폭 %) |
| `LANE_PWM_SLEW` / `LANE_KAPPA_TAU_MS` | 180 / 80 | 바퀴 PWM 변화 제한 / 곡률 필터 |
| `LANE_LEFT_BIAS` / `LANE_RIGHT_BIAS` | 0 / 0 | 좌우 바퀴 PWM 보정 |
| `LANE_FOCAL_PX` | 320 | 카메라 초점거리(px, 384 폭 기준). 실차는 줄자로 320 확인(50 cm 거리에서 폭 약 60 cm) |
| `LANE_TURN_DEADBAND` | 0 | 커브에서 좌우 PWM 차이에 더할 양(시뮬레이터 시험용, 실차 미시험) |
| `LANE_BOUNDARY_SIDE_FLIP` | 1 | 흰선 중앙선의 차 쪽 판정(시뮬레이터 시험용, 실차 미시험) |
| `LANE_AVOID` | 0 | 1이면 장애물 회피 (초음파 자동 켜짐). `LANE_AVOID_*` 세부 값은 DRIVING_GUIDE 맨 아래 |

`LANE_`으로 시작하는 환경변수 이름이 위 목록과 DRIVING_GUIDE의 `LANE_AVOID_*` 목록에 없으면(오타 등) `Unknown setting ... Not starting.`을 출력하고 출발하지 않습니다.

### 규칙

- 코스를 미리 학습하거나 저장하지 않습니다. 모든 보정은 그 주행 안에서만 관측으로 합니다.
- 각 변경은 환경변수로 끄고 켤 수 있게 두고, 가능하면 기존 기록으로 재생 확인 후 주행으로 확인합니다.

## 폴더

| 경로 | 내용 |
|---|---|
| `examples/lane_drive.cpp` | 주행 프로그램 |
| `examples/camera_lane_preview.cpp`, `Camera Preview.cmd`, `tools/camera_viewer.py` | 카메라 미리보기 |
| `examples/*_min.cpp`, `motor_balance.cpp` | 하드웨어 단품 확인 예제 (아래) |
| `include/` | 주행 계산 헤더 |
| `tools/` | 기록 다운로드, 재생 분석, 보정 도구, 그 실행에 필요한 Python 라이브러리 |
| `runs/lane_run_*/trace.csv` | 주행 기록 CSV |
| `third_party/` | OpenCV 정적 라이브러리, Duckietown 출처·라이선스 |
| `wip/obstacle_avoidance/` | 카메라 기반 장애물 회피 설계(보류, 지금 쓰는 시간 기반 회피는 `lane_drive.cpp`) |

## 하드웨어 단품 예제 (초기 자료)

아래는 처음 만든 장치별 확인 예제의 설명입니다. 각 예제는 장치 하나만 확인합니다.

### 대상

- Raspberry Pi 5
- QNX OS 8.0 / QNX SDP 8.0
- Yahboom Raspbot(원형, Raspbot V2 아님)
- Raspberry Pi Camera Module 3 (Sony IMX708)

검토에 사용한 SDK: `C:\Users\user\qnx800_2`

### 포함 파일

- `examples/motor_min.cpp`: I2C 모터를 저속으로 0.5초 구동한 뒤 정지
- `examples/servo_center_min.cpp`: 카메라 짐벌 S1/S2를 90도로 이동(선택 사항)
- `examples/led_min.cpp`: Raspbot 적색·청색 LED를 각각 1초 점등
- `examples/ultrasonic_min.cpp`: 초음파 거리 1회 측정
- `examples/camera_imx708_min.cpp`: IMX708 프레임 1장 수신 및 형식 출력
- `include/qnx_gpio.hpp`, `src/qnx_gpio.cpp`: LED·초음파 예제에 필요한 최소 QNX GPIO 클라이언트

### 빌드

Windows 명령 프롬프트에서 실행합니다.

```bat
call C:\Users\user\qnx800_2\qnxsdp-env.bat
cd /d <이 폴더의 경로>
make
```

생성 파일은 `build/aarch64le/`에 있습니다.

### 실행 전 확인

1. Pi 5의 QNX 이미지에 `/dev/i2c1`, `/dev/gpio/msg`가 있어야 합니다.
2. Camera Module 3를 연결한 뒤 Sensor Framework/Camera 서비스가 IMX708 설정으로 시작되어 있어야 합니다.
3. 카메라 1번 커넥터의 기본 Camera API unit은 `3`, 카메라 2번 커넥터는 `4`입니다. 실제 지원 unit은 카메라 예제가 함께 출력합니다.
4. 모터 예제는 **차체를 들어 바퀴가 바닥에 닿지 않은 상태**에서 먼저 실행합니다.
5. `motor_min.cpp`의 좌우 전진 방향 비트는 실차 배선에 맞게 각각 확인합니다.

### 실행

```sh
./motor_min
./servo_center_min
./led_min
./ultrasonic_min
./camera_imx708_min        # 기본 unit 3
./camera_imx708_min 4      # 두 번째 카메라 커넥터인 경우
```

### 핀과 프로토콜

GPIO 번호는 BCM 번호입니다.

| 기능 | 물리 핀 | BCM GPIO |
|---|---:|---:|
| 초음파 Trig | 16 | 23 |
| 초음파 Echo | 18 | 24 |
| 청색 LED | 38 | 20 |
| 적색 LED | 40 | 21 |

Raspbot 제어 보드의 I2C 주소는 `0x16`입니다.

- 모터: `[0x01, L_DIR, L_PWM, R_DIR, R_PWM]`
- 정지: `[0x02, 0x00]`
- 서보: `[0x03, SERVO_ID, ANGLE]`

PWM의 장치 범위는 `0~255`입니다. 모터 예제의 `50`은 하드웨어 최대값이 아니라 최초 실차 확인을 위한 낮은 시험값입니다.

### 검증 범위

- QNX SDP 8.0 aarch64le C++ 교차 컴파일: 확인
- SDK의 `hw/i2c.h`, Camera API 헤더 및 `libcamapi`: 확인
- QNX 공식 Raspberry Pi GPIO 클라이언트 프로토콜과 HC-SR04 샘플: 대조
- 실제 차량 구동 및 IMX708 프레임 수신: 실차에서 최종 확인 필요

### 근거 자료

- QNX SDK의 `source/sf-camera-examples-0.3.0.zip`
- QNX 공식 Raspberry Pi Hardware Component Samples
- QNX Raspberry Pi 5 BSP의 `gpio-rp1`/`rpi_gpio` 인터페이스
- Yahboom Raspbot 하드웨어 제어 자료

