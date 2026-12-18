/*
 * maze_run.h — 맨 위 앱: 메뉴 + 미로 주행 순서 (3층 미로 두뇌 maze_app.c 와 2층 motion.c 를 연결)
 *
 *   층 구조
 *     3층 미로 두뇌 : maze.c, maze_app.c   (플러드필, 탐색→복귀→최단. HAL 없음, PC 시뮬과 같은 코드)
 *     2층 동작 제어 : motion.c             (한 칸 전진, 제자리 회전, 벽 가운데 맞추기)
 *     1층 드라이버  : drv_*.c, lcd.c       (모터, 엔코더, 초음파, 버튼, LCD, UART)
 *     앱            : maze_run.c           (칸마다: 벽 읽기 → 두뇌에 묻기 → 동작 실행)
 *
 * main.c 는 그대로: HwTest_Init() / HwTest_Loop() 가 이 앱을 부름 (hw_test.c)
 *
 * 버튼 B1: 짧게 = 다음 메뉴, 길게(0.8초) = 실행.  달리는 중에 아무 버튼 = 즉시 정지
 */
#ifndef MAZE_RUN_H_
#define MAZE_RUN_H_

void MazeRun_Init(void);
void MazeRun_Loop(void);

#endif /* MAZE_RUN_H_ */
