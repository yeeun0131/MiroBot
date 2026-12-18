/*
 * maze.c — MZ-S 미로 두뇌 (플러드필). HAL 없음 → STM32와 PC 시뮬레이터에서 같은 파일을 씀.
 */
#include "maze.h"
#include <string.h>

Maze maze;

static const int8_t DX[4] = { 0, 1, 0, -1 };   // N E S W
static const int8_t DY[4] = { 1, 0, -1, 0 };

static uint8_t in_maze(int x, int y) { return x >= 0 && y >= 0 && x < MAZE_W && y < MAZE_H; }

void Maze_Init(void)
{
    memset(&maze, 0, sizeof maze);
    for (int x = 0; x < MAZE_W; x++)
        for (int y = 0; y < MAZE_H; y++)
            for (int d = 0; d < 4; d++)
                if (!in_maze(x + DX[d], y + DY[d])) {          // 바깥 테두리는 처음부터 벽
                    maze.wall[x][y]  |= (uint8_t)(1u << d);
                    maze.known[x][y] |= (uint8_t)(1u << d);
                }
    maze.gx = MAZE_W - 1; maze.gy = MAZE_H - 1;
}

void Maze_SetGoal(uint8_t gx, uint8_t gy) { maze.gx = gx; maze.gy = gy; }

void Maze_SetWall(uint8_t x, uint8_t y, uint8_t dir, uint8_t present)
{
    int nx = x + DX[dir], ny = y + DY[dir];
    uint8_t b = (uint8_t)(1u << dir), ob = (uint8_t)(1u << ((dir + 2) & 3));
    maze.known[x][y] |= b;
    if (present) maze.wall[x][y] |= b; else maze.wall[x][y] &= (uint8_t)~b;
    if (in_maze(nx, ny)) {                                     // 옆 칸의 반대쪽 벽도 같이
        maze.known[nx][ny] |= ob;
        if (present) maze.wall[nx][ny] |= ob; else maze.wall[nx][ny] &= (uint8_t)~ob;
    }
}

void Maze_SenseRel(uint8_t x, uint8_t y, uint8_t heading, uint8_t front, uint8_t left, uint8_t right)
{
    maze.visited[x][y] = 1;
    Maze_SetWall(x, y, heading, front);
    Maze_SetWall(x, y, (heading + 3) & 3, left);
    Maze_SetWall(x, y, (heading + 1) & 3, right);
}

uint8_t Maze_IsOpenKnown(uint8_t x, uint8_t y, uint8_t dir)
{
    uint8_t b = (uint8_t)(1u << dir);
    return (maze.known[x][y] & b) && !(maze.wall[x][y] & b);
}

// 갈 수 있나? 탐색: 벽이 확인된 곳만 막힘 / 최단주행: 벽 없음이 확인된 곳만 열림
static uint8_t passable(int x, int y, int d, MazeMode mode)
{
    uint8_t b = (uint8_t)(1u << d);
    if (maze.wall[x][y] & b) return 0;
    if (mode == MODE_KNOWN && !(maze.known[x][y] & b)) return 0;
    return in_maze(x + DX[d], y + DY[d]);
}

void Maze_Flood(MazeMode mode)
{
    uint8_t qx[MAZE_W * MAZE_H], qy[MAZE_W * MAZE_H];
    int head = 0, tail = 0;
    memset(maze.dist, MAZE_INF, sizeof maze.dist);
    maze.dist[maze.gx][maze.gy] = 0;
    qx[tail] = maze.gx; qy[tail] = maze.gy; tail++;
    while (head < tail) {                                      // BFS: 목표에서 거꾸로 퍼져 나감
        int x = qx[head], y = qy[head]; head++;
        for (int d = 0; d < 4; d++) {
            if (!passable(x, y, d, mode)) continue;
            int nx = x + DX[d], ny = y + DY[d];
            if (maze.dist[nx][ny] != MAZE_INF) continue;
            maze.dist[nx][ny] = (uint8_t)(maze.dist[x][y] + 1);
            qx[tail] = (uint8_t)nx; qy[tail] = (uint8_t)ny; tail++;
        }
    }
}

MazeRel Maze_Next(uint8_t x, uint8_t y, uint8_t heading, MazeMode mode)
{
    Maze_Flood(mode);
    if (x == maze.gx && y == maze.gy) return REL_STOP;
    if (maze.dist[x][y] == MAZE_INF) return REL_STUCK;
    static const uint8_t pref[4] = { REL_FRONT, REL_RIGHT, REL_LEFT, REL_BACK };   // 같으면 직진 우선 (회전 줄이기)
    int best = -1; uint8_t bestd = MAZE_INF;
    for (int i = 0; i < 4; i++) {
        int d = (heading + pref[i]) & 3;
        if (!passable(x, y, d, mode)) continue;
        uint8_t nd = maze.dist[x + DX[d]][y + DY[d]];
        if (nd < bestd) { bestd = nd; best = pref[i]; }
    }
    return best < 0 ? REL_STUCK : (MazeRel)best;
}

void Maze_Apply(uint8_t *x, uint8_t *y, uint8_t *heading, MazeRel rel)
{
    if (rel > REL_LEFT) return;
    *heading = (uint8_t)((*heading + rel) & 3);
    *x = (uint8_t)(*x + DX[*heading]);
    *y = (uint8_t)(*y + DY[*heading]);
}

uint8_t Maze_PathComplete(void)
{
    uint8_t gx = maze.gx, gy = maze.gy;
    Maze_Flood(MODE_KNOWN);  uint8_t k = maze.dist[0][0];
    Maze_Flood(MODE_EXPLORE); uint8_t e = maze.dist[0][0];
    maze.gx = gx; maze.gy = gy;
    return k != MAZE_INF && k == e;        // 아직 모르는 벽을 다 열어 봐도 더 짧은 길이 없으면 확정
}
