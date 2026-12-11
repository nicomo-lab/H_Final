# 장애물 회피 (작업 보류 중, 2026-12-03)

> 2026-12-07: 아래 카메라 기반(노란선 기준 목표 이동) 설계 대신, 더 단순한 **시간 기반 S자 차선 변경**을 먼저 구현했습니다.
> curve_follow.hpp는 바꾸지 않았고 lane_drive.cpp에만 들어 있습니다. 설명은 DRIVING_GUIDE.md 맨 아래 "장애물 회피" 절.
> 아래 내용은 시간 기반 방식이 부족할 때 다시 볼 대안으로 남겨 둡니다.

직선 위 장애물을 초음파로 감지 → 옆 차선(노란선 왼쪽)으로 이동 → 지나침 → 원래 차선 복귀 → 평소 주행.
`LANE_AVOID=1`일 때만 동작하고, 끄면 기존 주행과 완전히 같아야 합니다.

## 완료된 것 (1단계, 빌드에 포함)

- `include/ultrasonic.hpp`: HC-SR04(GPIO 23 트리거 / 24 에코)를 별도 스레드에서 60ms마다 측정. 최근 3회 중앙값, 3회 연속 무응답이면 범위 밖.
- `examples/lane_drive.cpp`: 콘솔 `us=` 출력, `LANE_ULTRASONIC`(기본 1, 0이면 끔). 센서를 못 열면 경고만.
- 주행 CSV 마지막 열 `ultrasonic_cm` (-1 = 꺼짐 또는 범위 밖).
- 주행 동작은 바뀌지 않음. 실차 확인 전.

## 합의한 기본값

| 값 | 기본 | 환경변수 |
|---|---|---|
| 감지 거리 | 20cm, 원시값 2회 연속 | `LANE_AVOID_CM` |
| 회피 중 속도 | 기본 PWM의 70% (최소 60) | `LANE_AVOID_SLOW` |
| 차선 이동 | 2초, 처음 빠르게 (offset = 1-(1-u)^3, 0.5초에 약 58%) | `LANE_AVOID_SHIFT_MS` |
| 옆 차선 주행 | 1초 (실측 후 조정) | `LANE_AVOID_PASS_MS` |
| 복귀 | 2초, 일정 속도 (1→0 선형) | `LANE_AVOID_RETURN_MS` |
| 근접 정지 | 10cm 이내면 정지 (0이면 끔) | `LANE_AVOID_STOP_CM` |

## 2단계 구현 메모 (아직 코드 없음)

### Follower (`include/curve_follow.hpp`)
- `set_lane_offset(double)` (0..1, 차로 폭 단위, 왼쪽 +). `Command`에 `lane_offset` 추가.
- offset > 0이면 일반 경로(selector, 쌍 검사, gearbox, 피드포워드, trim 학습)를 건너뛰고:
  - 투영된 원시 선분(`ground`) 중 노란색만 사용.
  - `boundary_target`에 side 지정 인자를 추가: side = -0.5 + offset. **차 위치 기준 side 뒤집기는 끔** (노란선을 넘는 동안 뒤집히면 원래 차선으로 돌아가 버림).
  - 노란 점선 구간 때문에 체인 간격은 0.6으로 넓힘.
  - kappa = curvature(target, gain 1.0) + trim_(학습 없이 더하기만), speed_fraction = 1.
  - reason `AVOID_YELLOW_OFFSET`, 노란선 없으면 `AVOID_NO_YELLOW`.
- 복귀 후 `end_offset()`: `selector_.seed(bootstrap_.white_seed(), bootstrap_.yellow_seed(), now)`, `target_was_valid_=false`.

### 주행 루프 (`examples/lane_drive.cpp`) 상태 머신
1. NORMAL: 주행 중 + 쌍 경로(mode 2) + 직선(맞춤 없음 또는 |kappa_ff| < 0.3)에서 원시 거리 ≤ 20cm 2회 연속이면 SHIFT. 직선이 아니면 정지 후 대기(BLOCKED, 거리가 0.5초 이상 비면 재개).
2. SHIFT: offset 0→1 (ease-out cubic, 2초). 거리 ≤ STOP_CM이면 정지·종료.
3. PASS: offset 1 유지, PASS_MS.
4. RETURN: offset 1→0 선형, 2초. 끝나면 `end_offset()`.
5. CONFIRM: 평소 주행, 쌍 경로 5프레임 확인 전까지 재감지 금지.
- 회피 중 무효 프레임: 0.3초까지 직전 바퀴 명령 유지, 0.3초 넘으면 정지, 1초 넘으면 종료. 기존 "300ms 차선 상실 종료"는 회피 중 건너뜀.
- 회피 중 PWM = max(60, base×SLOW), speed_fraction 1.
- CSV에 `avoid_state`, `lane_offset` 열 추가.

### 확인할 위험
- 노란선을 넘는 순간 노란선이 차 바로 아래로 들어가 체인 시작점이 흔들릴 수 있음.
- 옆 차선의 다른 차는 감지 못 함.
- 장애물 옆을 지날 때 초음파가 비스듬히 장애물을 보고 근접 정지가 오작동할 수 있음 → STOP_CM 조정.
