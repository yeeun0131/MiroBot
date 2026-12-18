# MiroBot (미로봇)

STM32 Nucleo-F411RE 기반 미로 탐색 로봇 펌웨어.
초음파로 벽을 읽고 **플러드필(flood fill)** 로 도착 칸까지 길을 찾은 뒤,
출발 칸으로 돌아와 확인된 최단 경로로 다시 달린다.

## 자료
| 위치 | 내용 |
|---|---|
| `자료/미로봇 초기 설계도.pdf` | 로봇 설계도 |
| `자료/미로봇 배선.pdf` | 배선도 |
| `자료/3D 디자인 뷰어.html` | 3D 디자인 뷰어 (다운로드 후 더블클릭, 인터넷 필요) |
| `자료/mirobot_maze_simulation.html` | 미로찾기 시뮬레이션 (다운로드 후 더블클릭) |

HTML 파일은 GitHub에서 누르면 코드로 보인다 → **Download raw file** 로 받아서 브라우저로 연다.

## 측정 모드 (dev 브랜치)
메뉴 `MEASURE` : 제어 루프 실행 시간, 정지마찰, duty-속도 곡선, 계단 응답, 제어 추종(FF/P/PD 비교), 반복 정밀도, 초음파 특성.
PC 저장·그래프 : `tools/measure/` (README 참고).

## 하드웨어
| 부품 | 내용 |
|---|---|
| MCU | STM32 Nucleo-F411RE (100 MHz) |
| 모터 | N20 엔코더 기어모터 2개 + L298N 드라이버 |
| 거리 센서 | HC-SR04 초음파 3개 (앞 / 왼 / 오른) |
| 표시 | LCD1602 + PCF8574 I2C 모듈 |
| 입력 | 보드 B1 버튼 (짧게 = 다음 메뉴, 길게 = 실행 / 주행 중 아무 버튼 = 정지) |

## 동작
1. **탐색** : (0,0)에서 북쪽을 보고 출발 → 칸마다 벽 3방향 읽기 → 플러드필로 다음 칸 결정
   (거리가 같으면 **직진 > 오른쪽 > 왼쪽 > 뒤** 순서)
2. **복귀** : 도착 칸 (2,2)에 닿으면 출발 칸으로 돌아오며 계속 벽 기록
3. **최단주행** : 확인된 벽만으로 최단 경로를 계산해 이어진 직진은 한 번에 빠르게

미로 : 4×4 칸, 칸 크기 250 mm

## 코드 구조 (3층)
| 층 | 파일 | 하는 일 |
|---|---|---|
| 앱 | `maze_run.c` | 메뉴, 보정 화면, 칸마다 벽 읽기 → 두뇌에 묻기 → 동작 실행 |
| 3층 미로 두뇌 | `maze.c`, `maze_app.c` | 플러드필, 탐색 → 복귀 → 최단주행 단계 관리 (HAL 없음) |
| 2층 동작 제어 | `motion.c` | 한 칸 전진, 제자리 회전, 옆벽 보고 가운데 맞추기 (사다리꼴 속도 + 위치 PD) |
| 1층 드라이버 | `drv_board.c`, `drv_motor.c`, `drv_encoder.c`, `drv_sonar.c`, `drv_lcd.c` | 1 ms 틱, 모터 PWM, 엔코더, 초음파, 버튼, LCD, UART printf |

`main.c` 는 `HwTest_Init()` / `HwTest_Loop()` 만 부르고, `hw_test.c` 가 미로 앱으로 연결한다.

## 설정값
모든 보정값은 **`Core/Inc/robot_cfg.h`** 한 곳에 있다.
- 미로 : `CELL_MM`, `GOAL_X/Y`, `WALL_MM`
- 바퀴 : `ENC_COUNTS_PER_MM`, `TRACK_MM`
- 배선 방향 : `MOTOR_L/R_CH`, `MOTOR_L/R_SIGN`, `ENC_SWAP_LR`, `ENC_L/R_SIGN`
- 속도 : `V_EXPLORE`, `V_FAST`, `V_TURN`, `ACC_MM_S2`
- 벽 맞춤 : `SIDE_CENTER_MM`, `FRONT_STOP_MM`

## 메뉴 (LCD)
| 메뉴 | 내용 |
|---|---|
| RUN MAZE | 탐색 → 복귀 → (버튼) 최단주행 |
| SENSOR VIEW | 초음파 F / L / R 거리 (mm) |
| CAL PUSH 25cm | 손으로 250 mm 밀어서 엔코더 cnt/mm 측정 |
| CAL TURN 4x90 | 오른쪽 90° 4번 → `TRACK_MM` 보정 |
| CAL 1 CELL | 한 칸 전진 → 거리 확인 |
| MAZE BY HAND | 모터 없이 손으로 옮기며 두뇌만 시험 |
| MOTOR TEST | 왼/오른 바퀴 순서대로 앞으로 → 배선 확인 |

## 핀 배치 (project.ioc)
| 기능 | 핀 |
|---|---|
| 모터 PWM | TIM3 CH3 = ENA (PB0), CH4 = ENB (PB1) |
| 모터 방향 | IN1 PB12, IN2 PB13, IN3 PB14, IN4 PB15 |
| 엔코더 | TIM1 = PA8 / PA9, TIM4 = PB6 / PB7 |
| 초음파 TRIG | 앞 PC0, 왼 PC1, 오른 PC2 |
| 초음파 ECHO | 앞 PA10, 왼 PB4, 오른 PB5 (EXTI 양쪽 엣지) |
| LCD I2C1 | SCL PB8, SDA PB9 |
| 버튼 / LED | B1 PC13, LD2 PA5 |
| UART2 | PA2 / PA3 (ST-LINK 가상 COM, 115200) |
| 타이머 | TIM2 = 1 ms 틱, TIM5 = 1 µs 카운터 |

## 처음 부품 테스트로 바꾸기
`Core/Inc/hw_test.h` 의 `#define HW_TEST_OLD` 를 **1** 로 바꾸고 다시 빌드하면
처음 하드웨어 테스트(`hw_test_old.c` : 초음파 cm / 엔코더 / 모터)가 올라간다. **0** 이면 미로 메뉴.

## 빌드 / 올리기
STM32CubeIDE 로 프로젝트 열기 → Build.
올리기가 "Error finishing flash operation" 으로 실패하면 Debug Configurations → Debugger 의
ST-LINK 주파수를 **480 kHz** 로 (이 저장소의 `project Debug.launch` 는 이미 480 kHz).
