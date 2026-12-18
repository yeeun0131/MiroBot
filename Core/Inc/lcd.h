#ifndef DRV_LCD_H_                                      // 이 헤더가 두 번 포함되지 않게 막는 가드 시작
#define DRV_LCD_H_                                      // 가드 이름 정의

#include "stm32f4xx_hal.h"                              // HAL 함수와 I2C_HandleTypeDef 타입 사용
#include <stdint.h>                                     // uint8_t 같은 크기가 정해진 정수 타입 사용

#define LCD_RS 	0                                       // PCF8574 P0 = LCD RS (0: 명령, 1: 글자 데이터)
#define LCD_RW 	1                                       // PCF8574 P1 = LCD RW (0: 쓰기, 1: 읽기)
#define LCD_E 	2                                       // PCF8574 P2 = LCD E (1→0으로 떨어질 때 LCD가 데이터를 읽음)
#define LCD_BL	3                                       // PCF8574 P3 = 백라이트 (1: 켜짐)

#define LCD_I2C_ADDR_7BIT 0x27                          // PCF8574 모듈의 I2C 주소 (모듈에 따라 0x3F일 수도 있음)
#define LCD_I2C_ADDR_8BIT (LCD_I2C_ADDR_7BIT << 1)      // HAL 함수용 주소: 7비트 주소를 왼쪽으로 1칸 민 값 = 0x4E

#define LCD_CMD_CLEAR               0x01                // 0000 0001: 화면 지우고 커서 맨 앞으로 (약 1.5ms 걸림)
#define LCD_CMD_HOME                0x02                // 0000 0010: 커서만 맨 앞으로 (내용은 유지)
#define LCD_CMD_ENTRY_MODE          0x06                // 0000 0110: I/D=1 글자 쓰면 커서 오른쪽, S=0 화면 고정
#define LCD_CMD_DISPLAY_ON          0x0C                // 0000 1100: D=1 화면 켬, C=0 커서 숨김, B=0 깜빡임 끔
#define LCD_CMD_DISPLAY_OFF         0x08                // 0000 1000: D=0 화면 끔
#define LCD_CMD_FUNCTION_SET_4BIT   0x28                // 0010 1000: DL=0 4비트, N=1 2줄, F=0 5x8 글꼴
#define LCD_CMD_FUNCTION_SET_8BIT   0x38                // 0011 1000: DL=1 8비트 (초기화 때 상위 0011만 쓰임)

void LCD_Cmd(uint8_t cmd);                              // 명령 1바이트 보내기 (RS=0)
void LCD_Char(uint8_t character);                       // 글자 1개(ASCII 코드) 보내기 (RS=1)
void LCD_BacklightOn(void);                             // 백라이트 켜기
void LCD_BacklightOff(void);                            // 백라이트 끄기
void LCD_SetAddress(uint8_t addr7);                     // I2C 주소 바꾸기 (0x27, 0x3F 등)
void LCD_Init(I2C_HandleTypeDef *phi2c);                // LCD 초기화 (사용할 I2C 핸들을 넘겨받음)
void LCD_Cursor(uint8_t row, uint8_t col);              // 커서를 row(0~1), col(0~15) 위치로 이동
void LCD_Clear(void);                                   // 화면 전체 지우기
void LCD_String(const char *pstr);                      // 문자열을 현재 커서 위치부터 출력

#endif /* DRV_LCD_H_ */
