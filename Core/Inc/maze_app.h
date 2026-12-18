/*
 * maze_app.h — 미로 주행 단계(탐색 → 복귀 → 최단주행) 관리. HAL 없음.
 *
 * 펌웨어에서 쓰는 법 (칸 가운데에 섰을 때마다 한 번):
 *   MazeRel r = MazeApp_Step(앞벽, 왼벽, 오른벽);   // 초음파 < WALL_CM 이면 1
 *   r == REL_FRONT/RIGHT/LEFT/BACK → 그만큼 돌고 한 칸 전진 (motion)
 *   r == REL_STOP  → 멈춤. PH_WAIT_FAST(탐색 끝, 출발 칸) 이면 버튼 누를 때 MazeApp_StartFast(),
 *                    PH_DONE 이면 최단주행 도착
 *   (도착 칸에서 복귀로 바뀌는 건 안에서 바로 이어서 다음 동작을 돌려줌)
 *   r == REL_STUCK → 갈 수 없음 (벽 오인식). 정지 + 에러 표시
 */
#ifndef MAZE_APP_H_
#define MAZE_APP_H_
#include "maze.h"

typedef enum {
    PH_EXPLORE = 0,   // 출발 → 도착 (모르는 벽은 없다고 가정)
    PH_RETURN,        // 도착 → 출발 (가면서 계속 벽 기록)
    PH_WAIT_FAST,     // 출발 칸에서 대기 (버튼 기다림)
    PH_FAST,          // 확인된 길로만 최단 주행
    PH_DONE,
    PH_ERROR
} MazePhase;

typedef struct {
    uint8_t   x, y, heading;     // 지금 칸, 방향
    MazePhase phase;
    uint8_t   round;             // 탐색 왕복 횟수
    uint16_t  moves[3];          // 단계별 이동 칸 수 (탐색, 복귀, 최단)
    uint8_t   goal_x, goal_y;
} MazeApp;

extern MazeApp mapp;

void      MazeApp_Init(uint8_t goal_x, uint8_t goal_y);   // (0,0) 북쪽을 보고 출발
MazeRel   MazeApp_Step(uint8_t front, uint8_t left, uint8_t right);
void      MazeApp_StartFast(void);
MazePhase MazeApp_Phase(void);
const char *MazeApp_PhaseName(MazePhase p);

#endif /* MAZE_APP_H_ */
