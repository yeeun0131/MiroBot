/*
 * hw_test.c — main.c 를 안 고쳐도 되게 하는 연결 파일.
 * main.c 의 HwTest_Init() / HwTest_Loop() 가 미로 로봇 앱(maze_run.c)을 부름.
 * (예전 부품 테스트는 메뉴의 SENSOR VIEW / MOTOR TEST / MAZE BY HAND 로 옮김)
 */
#include "hw_test.h"
#if !HW_TEST_OLD                 // HW_TEST_OLD 1 이면 hw_test_old.c 가 대신 씀
#include "maze_run.h"

void HwTest_Init(void) { MazeRun_Init(); }
void HwTest_Loop(void) { MazeRun_Loop(); }
#endif
