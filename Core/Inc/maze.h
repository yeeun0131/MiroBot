/*
 * maze.h — MZ-S 미로 두뇌 (플러드필). HAL을 쓰지 않아서 PC에서도 그대로 컴파일됨.
 *
 * 좌표: (0,0) = 출발 칸 (왼쪽 아래), x = 동쪽(오른쪽) +, y = 북쪽(위) +
 * 방향: 0 북 N, 1 동 E, 2 남 S, 3 서 W  (시계 방향 +1)
 *
 * 로봇 쪽에서 쓰는 순서 (칸 가운데에 설 때마다):
 *   1) Maze_SenseRel(x, y, heading, 앞벽?, 왼벽?, 오른벽?)   // 초음파 결과로 벽 기록
 *   2) rel = Maze_Next(x, y, heading, mode)                  // 다음 동작 (앞/오른/뒤/왼)
 *   3) rel만큼 제자리 회전 → 한 칸 전진                       // motion 쪽 일
 *   4) Maze_Apply(&x, &y, &heading, rel)                     // 위치 갱신
 */
#ifndef MAZE_H_
#define MAZE_H_
#include <stdint.h>

#ifndef MAZE_W
#define MAZE_W 4            // 칸 수 (가로)
#endif
#ifndef MAZE_H
#define MAZE_H 4            // 칸 수 (세로)
#endif
#define MAZE_INF 255

enum { DIR_N = 0, DIR_E = 1, DIR_S = 2, DIR_W = 3 };

typedef enum {               // 현재 방향 기준 다음 동작 (돌고 나서 한 칸 전진)
    REL_FRONT = 0,           // 그대로 전진
    REL_RIGHT = 1,           // 오른쪽 90° 돌고 전진
    REL_BACK  = 2,           // 180° 돌고 전진
    REL_LEFT  = 3,           // 왼쪽 90° 돌고 전진
    REL_STOP  = 4,           // 목표 도착 (또는 갈 길 없음)
    REL_STUCK = 5            // 알려진 벽만으로는 목표에 갈 수 없음
} MazeRel;

typedef enum {
    MODE_EXPLORE = 0,        // 모르는 벽은 "없다"고 보고 목표로 (탐색)
    MODE_KNOWN   = 1         // 모르는 벽은 "있다"고 보고 목표로 (확인된 길만 = 최단주행)
} MazeMode;

typedef struct {
    uint8_t wall[MAZE_W][MAZE_H];   // bit d = 방향 d에 벽 있음
    uint8_t known[MAZE_W][MAZE_H];  // bit d = 방향 d 벽 정보를 알고 있음
    uint8_t visited[MAZE_W][MAZE_H];
    uint8_t dist[MAZE_W][MAZE_H];   // 마지막 플러드필 결과 (목표까지 칸 수)
    uint8_t gx, gy;                 // 현재 목표 칸
} Maze;

extern Maze maze;

void    Maze_Init(void);                                  // 바깥 테두리만 아는 상태로 초기화
void    Maze_SetGoal(uint8_t gx, uint8_t gy);             // 목표 칸 바꾸기 (탐색: 도착칸, 복귀: 0,0)
void    Maze_SetWall(uint8_t x, uint8_t y, uint8_t dir, uint8_t present);  // 절대 방향 벽 기록 (옆 칸도 같이)
void    Maze_SenseRel(uint8_t x, uint8_t y, uint8_t heading, uint8_t front, uint8_t left, uint8_t right);
void    Maze_Flood(MazeMode mode);                        // dist[][] 다시 계산
MazeRel Maze_Next(uint8_t x, uint8_t y, uint8_t heading, MazeMode mode);
void    Maze_Apply(uint8_t *x, uint8_t *y, uint8_t *heading, MazeRel rel);
uint8_t Maze_IsOpenKnown(uint8_t x, uint8_t y, uint8_t dir);   // 벽 없음이 확인됨?
uint8_t Maze_PathComplete(void);                          // 출발→목표 최단 경로가 확인된 칸으로만 이어지나?

#endif /* MAZE_H_ */
