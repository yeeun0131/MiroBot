/*
 * hw_test.h — MZ-S 배선 확인용 부품 테스트
 * main.c에서 쓰는 것은 아래 두 함수뿐:
 *   USER CODE BEGIN 2  →  HwTest_Init();
 *   USER CODE BEGIN 3  →  HwTest_Loop();
 */
#ifndef HW_TEST_H_
#define HW_TEST_H_

/* 어떤 프로그램을 올릴지 고르는 스위치 (이 숫자 하나만 바꾸고 다시 빌드)
 *   1 = 처음 부품 테스트 (hw_test_old.c : 0 SONAR cm / 1 ENCODER / 2 MOTOR)
 *   0 = 미로 로봇 메뉴   (hw_test.c → maze_run.c)                         */
#define HW_TEST_OLD 0

void HwTest_Init(void);   // 타이머·PWM·엔코더 시작, I2C 스캔, LCD 초기화
void HwTest_Loop(void);   // while(1) 안에서 계속 호출

#endif /* HW_TEST_H_ */
