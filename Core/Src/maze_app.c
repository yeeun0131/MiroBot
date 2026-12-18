/*
 * maze_app.c — 탐색 → 복귀 → (필요하면 한 번 더 왕복) → 최단주행.
 */
#include "maze_app.h"

#define MAX_ROUNDS 3        // 최단 경로가 확정 안 되면 왕복을 더 함 (최대 3번)

MazeApp mapp;

void MazeApp_Init(uint8_t goal_x, uint8_t goal_y)
{
    Maze_Init();
    mapp.x = 0; mapp.y = 0; mapp.heading = DIR_N;
    mapp.phase = PH_EXPLORE; mapp.round = 1;
    mapp.moves[0] = mapp.moves[1] = mapp.moves[2] = 0;
    mapp.goal_x = goal_x; mapp.goal_y = goal_y;
    Maze_SetGoal(goal_x, goal_y);
}

MazePhase MazeApp_Phase(void) { return mapp.phase; }

const char *MazeApp_PhaseName(MazePhase p)
{
    static const char *n[] = { "EXPLORE", "RETURN", "WAIT", "FAST", "DONE", "ERROR" };
    return p <= PH_ERROR ? n[p] : "?";
}

void MazeApp_StartFast(void)
{
    if (mapp.phase != PH_WAIT_FAST) return;
    Maze_SetGoal(mapp.goal_x, mapp.goal_y);
    mapp.phase = PH_FAST;
}

MazeRel MazeApp_Step(uint8_t front, uint8_t left, uint8_t right)
{
    if (mapp.phase == PH_WAIT_FAST || mapp.phase == PH_DONE || mapp.phase == PH_ERROR) return REL_STOP;

    // 최단주행 중에는 지도를 바꾸지 않음 (확인된 길만 감). 탐색/복귀 중에는 계속 기록.
    if (mapp.phase != PH_FAST) Maze_SenseRel(mapp.x, mapp.y, mapp.heading, front, left, right);

    MazeRel r = Maze_Next(mapp.x, mapp.y, mapp.heading, mapp.phase == PH_FAST ? MODE_KNOWN : MODE_EXPLORE);

    if (r == REL_STUCK) { mapp.phase = PH_ERROR; return r; }
    if (r == REL_STOP) {                          // 이번 목표 칸 도착
        switch (mapp.phase) {
        case PH_EXPLORE:                          // 도착 → 바로 복귀 출발
            mapp.phase = PH_RETURN; Maze_SetGoal(0, 0);
            return MazeApp_Step(front, left, right);
        case PH_RETURN:                           // 출발 칸으로 돌아옴
            Maze_SetGoal(mapp.goal_x, mapp.goal_y);
            if (Maze_PathComplete() || mapp.round >= MAX_ROUNDS) { mapp.phase = PH_WAIT_FAST; break; }
            mapp.round++; mapp.phase = PH_EXPLORE;  // 아직 더 짧은 길이 있을 수 있음 → 한 번 더 탐색
            return MazeApp_Step(front, left, right);
        case PH_FAST:
            mapp.phase = PH_DONE; break;
        default: break;
        }
        return REL_STOP;
    }
    uint8_t idx = mapp.phase == PH_EXPLORE ? 0 : (mapp.phase == PH_RETURN ? 1 : 2);
    mapp.moves[idx]++;
    Maze_Apply(&mapp.x, &mapp.y, &mapp.heading, r);   // motion이 이 동작을 한다고 보고 위치 갱신
    return r;
}
