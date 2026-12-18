# 측정 모드 (dev 브랜치)

로봇이 잘 도는 펌웨어(main)는 그대로 두고, **dev 브랜치**에 포트폴리오용 측정 기능을 넣었다.
로봇 메뉴 `MEASURE` → 측정 실행 → UART 로 CSV 가 나옴 → PC 에서 저장·그래프.

## 준비 (PC, 한 번)
```powershell
pip install -r tools/measure/requirements.txt
```
ST-LINK 가상 COM 포트 번호는 장치 관리자 → 포트(COM & LPT) → `STMicroelectronics STLink Virtual COM Port (COMx)`.
(Tera Term 같은 다른 프로그램이 그 포트를 열고 있으면 안 됨)

## 순서
1. dev 펌웨어를 보드에 올림
2. PC 에서 받기 시작
   ```powershell
   cd tools/measure
   python capture.py COM5 data --tag 8.1V
   ```
3. 로봇: 메뉴 짧게 눌러 `MEASURE` → 길게 → 측정 고르기(짧게) → 실행(길게). 끝나면 버튼 한 번 = 측정 메뉴로
4. 블록마다 `data/<이름>_<날짜시간>_<tag>.csv` 로 저장됨
5. 그래프·표
   ```powershell
   python plot.py data/*.csv --out plots
   ```
   → `plots/*.png` 와 `plots/summary.md` (포트폴리오에 바로 붙일 표)

## USB 없이 측정하기 (플래시 저장)
측정 결과는 UART 로 나가는 것과 똑같은 글자가 **보드 내부 플래시(384 KB)** 에도 이어서 저장된다. 전원을 꺼도 남는다.
1. 배터리로 측정 여러 번 (USB 안 꽂아도 됨)
2. 나중에 USB 꽂고 PC 에서 `python capture.py COM5 data --tag dump` 켜기
3. 로봇: `MEASURE` → `LOG DUMP` (길게) → 저장된 블록이 전부 다시 나와서 CSV 로 저장됨 (384 KB 가득이면 약 35초)
4. 다 받았으면 `LOG CLEAR` (길게 → 확인 길게) 로 지우기. 3~6초 걸림 (이때 보드가 잠깐 멈추는 게 정상)
- 지우기 전까지는 측정할 때마다 뒤에 이어 붙음. 같은 측정이 DUMP 에 여러 번 나오면 `#ms=` (켠 뒤 시간) 로 구분
- 가득 차면 LCD 에 `LOG FULL`, UART 에 `#LOG FULL`. 측정 자체와 UART 출력은 그대로 됨
- 저장 위치: 섹터 5~7 (0x08020000~). 링커 스크립트에서 코드를 앞 128 KB 로 막아 둠 (넘으면 빌드 실패). dev 를 올려도 이 영역은 지워지지 않음*

\* STM32CubeProgrammer/CubeIDE 로 올릴 때 "Full chip erase" 를 켜면 같이 지워짐
## RUN MAZE 주행 기록 (자동 저장)
메인 메뉴 `RUN MAZE` 를 돌리면 끝날 때 플래시 로그에 블록 3개가 저장된다 (UART 실시간 출력은 예전 그대로). `LOG DUMP` 로 꺼냄.
- `maze_run` — 동작 하나에 한 줄 (로봇이 멈춘 뒤 기록)
  `step,phase,t_ms,x,y,heading,f_mm,l_mm,r_mm,walls_flr,action,cells,turn_deg,turn_fwd_mm,turn_enc_l,turn_enc_r,enc_l,enc_r,move_ms,to_x,to_y,to_heading,result`
  - 이동 경로 = (x,y) → (to_x,to_y), 벽 판정 = walls_flr (앞 4 + 왼 2 + 오 1), 센서 값 f/l/r_mm
  - 회전 기록 = turn_deg, 회전 전 전진 turn_fwd_mm, 회전하는 동안 바퀴 틱 turn_enc_l/r
  - 끝에 요약 `#result #total_ms #explore_return_ms #explore_cells #return_cells #fast_cells #turns #motion_errors`
    + 주행 전체 `#isr_avg_ns #isr_max_ns #ctrl_avg_ns #ctrl_max_ns` (실행 시간), `#err_max_mm_x10 #err_rms_mm_x10` (바퀴 위치 오차)
- `maze_map` — 끝났을 때 로봇이 알아낸 벽 지도. 칸마다 `x,y,wall_n/e/s/w,known_n/e/s/w,visited`
- `maze_trace` — 100 ms 마다 `t_ms,step,x_mm,y_mm,heading_x10,f_mm,l_mm,r_mm,err_l_x10,err_r_x10,duty_l,duty_r` (탐색/최단 각각 200초까지, 넘으면 `#truncated=1`)
  - x, y, heading = **추정 위치** (바퀴축 가운데, 미로 좌표 mm: 출발 칸 왼아래 모서리 0,0, 북 +y). 2 ms 마다 엔코더로 적분(추측항법) → 바퀴가 미끄러지면 오차가 쌓임
  - f/l/r = 초음파(필터 값, 센서당 180 ms 갱신). plot.py 가 옆벽 값으로 통로 가운데 기준 좌우 위치를 보정해서 같이 그림
  - 카메라 같은 정답 측정이 없으니 "추정 경로"로 표기할 것
- 한 번 주행에 약 10~70 KB (주행 시간에 따라)
- plot.py: 세 블록을 `#ms` 로 짝지어 주행마다 `maze_N_map.png` (찾은 벽 + 탐색/복귀/최단 경로, o = 회전), `maze_N_trace.png` (오차/duty), summary.md 에 요약표·회전표
## 측정 메뉴
| 메뉴 | 놓는 곳 | 하는 일 | 결과 |
|---|---|---|---|
| INFO | 아무 데 | 이론값 출력 | 칸당 틱, 90° 틱, 제어 주기, 초음파 갱신 간격, 게인 |
| LOOP TIME | 바퀴 띄움 또는 바닥 (±1칸) | 5초 정지 + 1칸 앞뒤 2번 동안 실행 시간 | 1 ms 인터럽트 / 제어 계산 평균·최대 µs, CPU 부하 %, 히스토그램 |
| DEADBAND | **바퀴 띄움** | duty 를 5 ms마다 1씩 올려 처음 도는 값, 내려서 멈추는 값. 왼/오 × 앞/뒤 × 5번 | 정지마찰·운동마찰 duty (평균 ± σ) vs DUTY_MIN 300 |
| DUTY SWEEP | **바퀴 띄움** | duty 0→950, 0→-950 (25씩, 0.5초) | duty → 속도 곡선, 기울기 = KFF 근거, 절편 = 출발 duty |
| PWM 5k/20k | - | 모터 PWM 5 kHz ↔ 20 kHz (다시 켜면 5 kHz) | SWEEP·DEADBAND 를 두 주파수로 → 5 kHz 로 바꾼 근거 |
| STEP RESP | **바퀴 띄움** | duty 400/600/800 계단, 1 ms 기록 | 정상 속도, 지연, 시정수 τ |
| TRACK FF+PD / PD / FF / P | **바닥, 앞 1칸** | 한 칸 전진 (옆벽 보정 끔), 2 ms마다 목표/실제 위치·속도·duty | 추종 그래프, RMS·최대·끝 오차, 제어 방식 비교 |
| REPEAT CELL | 바닥, 앞뒤 1칸 | 1칸 앞 → 1칸 뒤 x10 | 칸당 틱 평균 ± σ, 왼/오 차이 (+ 자로 잰 끝 위치) |
| REPEAT TURN | 바닥 | 오른쪽 90° x12 (= 3바퀴) | 90° 틱 평균 ± σ (+ 손으로 잰 끝 방향 오차 ÷ 12) |
| SONAR LOG | 자로 잰 거리에 벽 | 20초 동안 필터 전/후 | 평균·σ·무응답, raw vs 중앙값 그래프. `--tag 150mm` 처럼 실제 거리 |
| TICKS/REV | 손으로 | 바퀴를 손으로 정확히 10바퀴 | 한 바퀴 틱, 기어비, 실제 바퀴 지름 |

실행 중 아무 버튼 = 멈춤.

## 측정 기록표 (결과와 같이 적어 두기)
| 날짜 | 측정 | 배터리 전압 | 바닥 | PWM | 파일 | 손으로 잰 값 | 메모 |
|---|---|---|---|---|---|---|---|
| | REPEAT CELL | | | 5 kHz | | 끝 위치 오차 mm | |
| | REPEAT TURN | | | 5 kHz | | 끝 방향 오차 ° | |
| | SONAR LOG | | | - | | 실제 거리 mm | |

## 이론값 계산
- 칸당 틱 = 250 mm × ENC_COUNTS_PER_MM (18.80) ≈ 4700
- 90° 틱 = π × TRACK_MM(134) / 4 × 18.80 ≈ 1978
- 데이터시트 값 = 7 펄스 × 4체배 × 기어비 / (π × 45 mm). TICKS/REV 로 기어비를 재면 "기어비 vs 실제 바퀴 지름" 으로 이론-실측 차이를 나눠 설명할 수 있음

## 펌웨어에서 바뀐 것 (main 동작은 그대로)
- `measure.c/.h` 새로 (측정 메뉴), `maze_run.c` 메뉴에 MEASURE 한 줄
- `drv_board.c` : DWT 사이클 카운터 켜고 1 ms 콜백 실행 시간 통계
- `motion.c` : 제어 계산 시간 통계, 게인을 실행 중 바꿀 수 있게 (기본값 = robot_cfg.h), 제어 주기마다 값 기록 훅
- `drv_motor.c` : PWM 주파수 바꾸기 함수, `drv_sonar.c` : 필터 전 값 읽기
- RAM 48 KB 기록 버퍼 (128 KB 중)
