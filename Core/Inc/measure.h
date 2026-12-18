/*
 * measure.h — 측정 모드 (dev 브랜치, 포트폴리오용 숫자·그래프 데이터)
 *
 * 메인 메뉴 "MEASURE" → 아래 메뉴 (짧게 = 다음, 길게 = 실행, EXIT 길게 = 메인 메뉴)
 * 결과는 UART(115200)로 CSV 블록 "#BEGIN 이름" ~ "#END" 을 보냄
 *   → PC 에서 tools/measure/capture.py 가 블록마다 CSV 파일로 저장, plot.py 가 그래프·통계
 */
#ifndef MEASURE_H_
#define MEASURE_H_

#include <stdint.h>
void Measure_Menu(void);
int16_t *Measure_Buffer(int *n);   // 측정 기록 버퍼 (int16 n 개). RUN MAZE 제어 기록도 같이 씀

#endif /* MEASURE_H_ */
