#include "lcd.h"                                        // 핀 번호, 명령 값, 공개 함수 선언을 가져옴

static uint8_t lcdData = 0;                             // PCF8574 8개 핀(P7~P0)의 현재 상태를 기억 (이 파일 안에서만 사용)
static I2C_HandleTypeDef *hLcdI2C = 0;
static uint16_t lcdAddr8 = LCD_I2C_ADDR_8BIT;           // HAL용 8비트 주소 (LCD_SetAddress로 바꿀 수 있음)

void LCD_SetAddress(uint8_t addr7) { lcdAddr8 = (uint16_t)(addr7 << 1); }  // I2C 스캔으로 찾은 7비트 주소 지정                  // LCD_Init에서 받은 I2C 핸들을 저장해 둘 포인터

static void LCD_SendData(uint8_t data) {                // 1바이트를 I2C로 PCF8574에 보냄 → 8개 핀이 한꺼번에 바뀜
	HAL_I2C_Master_Transmit(hLcdI2C, lcdAddr8, &data, 1, 10);  // 주소 0x4E로 data 1바이트 전송, 최대 1000ms 대기
}

static void LCD_E_High(void) {                          // E 핀을 1로 올리는 함수
	lcdData |= (1 << LCD_E);                            // bit2(E)만 1로 켬, 나머지 비트는 그대로
	LCD_SendData(lcdData);                              // 바뀐 8비트를 PCF8574로 전송
	HAL_Delay(1);                                       // LCD가 신호를 확실히 받도록 1ms 대기
}

static void LCD_E_Low(void) {                           // E 핀을 0으로 내리는 함수 (이 순간 LCD가 데이터를 읽음)
	lcdData &= ~(1 << LCD_E);                           // bit2(E)만 0으로 끔
	LCD_SendData(lcdData);                              // 전송 → E가 1에서 0으로 떨어짐
	HAL_Delay(1);                                       // 1ms 대기 (LCD 명령 처리 시간 약 40us보다 충분히 김)
}

static void LCD_cmdMode(void) {                         // 명령 모드로 바꾸는 함수
	lcdData &= ~(1 << LCD_RS);                          // RS = 0 (변수만 바꾸고 아직 전송은 안 함)
}

static void LCD_DataMode(void) {                        // 글자 데이터 모드로 바꾸는 함수
	lcdData |= (1 << LCD_RS);                           // RS = 1 (변수만 바꾸고 아직 전송은 안 함)
}

static void LCD_WriteMode(void) {                       // 쓰기 모드로 바꾸는 함수
	lcdData &= ~(1 << LCD_RW);                          // RW = 0 (변수만 바꾸고 아직 전송은 안 함)
}

static void LCD_WriteNibble(uint8_t nibble) {           // 4비트(니블) 하나를 LCD에 보내는 함수 = E 펄스 1번
	LCD_E_High();                                       // E = 1로 올리고 시작

	lcdData = (lcdData & 0x0F);            // 하위 4비트만(BL,EN,RW,RS) 남긴다
	lcdData = lcdData | (nibble & 0xF0);   // 상위 4비트에(D7~D4) 새 값을 채운다

	LCD_SendData(lcdData);                              // 새 4비트가 DB7~DB4에 올라간 바이트 전송

	LCD_E_Low();                                        // E = 0으로 내림 → LCD가 DB7~DB4를 읽어 감
}

static void LCD_WriteByte(uint8_t data) {               // 1바이트를 니블 2번으로 나눠 보내는 함수 (4비트 모드)
	LCD_WriteNibble(data);                              // 상위 4비트 전송 (WriteNibble 안에서 & 0xF0으로 위쪽만 사용)
	LCD_WriteNibble(data << 4);                         // 하위 4비트를 위로 4칸 밀어서 전송
}

void LCD_Cmd(uint8_t cmd) {                             // 명령 1바이트를 보내는 함수
	LCD_cmdMode();      // RS = 0
	LCD_WriteMode();   // RW = 0
	LCD_WriteByte(cmd);                                 // 명령 바이트를 니블 2번으로 전송
}

void LCD_Char(uint8_t character) {                      // 글자 1개(ASCII 코드)를 보내는 함수
	LCD_DataMode();                                     // RS = 1 (글자 데이터)
	LCD_WriteMode();                                    // RW = 0 (쓰기)
	LCD_WriteByte(character);                           // 글자 코드 전송 → 화면에 표시되고 커서가 오른쪽으로 이동
}

void LCD_BacklightOn(void) {                            // 백라이트를 켜는 함수
	lcdData |= (1 << LCD_BL);                           // bit3(BL)을 1로
	LCD_SendData(lcdData);                              // 바로 전송 (P3 → 트랜지스터 → 백라이트 LED)
}

void LCD_BacklightOff(void) {                           // 백라이트를 끄는 함수
	lcdData &= ~(1 << LCD_BL);                          // bit3(BL)을 0으로
	LCD_SendData(lcdData);                              // 바로 전송
}

void LCD_Init(I2C_HandleTypeDef *phi2c) {               // LCD 초기화 함수 (데이터시트 4-Bit 초기화 순서도대로)
	hLcdI2C = phi2c;                                    // 사용할 I2C 핸들 저장 (이후 LCD_SendData가 사용)

	HAL_Delay(50);                        // 전원 안정화

	LCD_cmdMode();                        // RS = 0
	LCD_WriteMode();                     // RW = 0

	LCD_WriteNibble(LCD_CMD_FUNCTION_SET_8BIT);   // 8비트로 설정
	HAL_Delay(5);                                       // 4.1ms 이상 대기 (데이터시트)

	LCD_WriteNibble(LCD_CMD_FUNCTION_SET_8BIT);   // 다시한번 더
	HAL_Delay(1);                                       // 100us 이상 대기 (데이터시트)

	LCD_WriteNibble(LCD_CMD_FUNCTION_SET_8BIT);   // 한번 더
	HAL_Delay(1);                                       // 100us 이상 대기 (데이터시트)

	LCD_WriteNibble(LCD_CMD_FUNCTION_SET_4BIT);   // 4비트로 전환

	LCD_Cmd(LCD_CMD_FUNCTION_SET_4BIT);                 // 0x28: 4비트, 2줄, 5x8 글꼴 확정 (여기부터 니블 2번씩)
	LCD_Cmd(LCD_CMD_DISPLAY_OFF);                       // 0x08: 화면 끔
	LCD_Cmd(LCD_CMD_CLEAR);                             // 0x01: 화면 지움
	HAL_Delay(5);                                       // Clear는 오래 걸려서 5ms 대기
	LCD_Cmd(LCD_CMD_ENTRY_MODE);                        // 0x06: 글자 쓰면 커서 오른쪽 이동
	LCD_Cmd(LCD_CMD_DISPLAY_ON);                        // 0x0C: 화면 켬, 커서 숨김
	LCD_BacklightOn();                                  // 백라이트 켬 → 초기화 끝
}

void LCD_Cursor(uint8_t row, uint8_t col) {             // 커서를 (row, col) 위치로 옮기는 함수
	col %= 16;                                          // col을 0~15로 제한 (16 → 0)
	row %= 2;                                           // row를 0~1로 제한

	uint8_t lcdRegisterAddress = (0x40 * row) + col;    // DDRAM 주소: 첫째 줄 0x00부터, 둘째 줄 0x40부터
	uint8_t command = 0x80 | lcdRegisterAddress;        // Set DDRAM Address 명령: DB7=1(0x80)에 주소를 합침

	LCD_Cmd(command);                                   // 명령 전송 → 커서 이동
}

void LCD_Clear(void) {                                  // 화면 전체를 지우는 함수
	LCD_Cmd(LCD_CMD_CLEAR);                             // 0x01 전송
	HAL_Delay(5);            // 최악의 상황에 최대 실행 시간 4.1ms 보다 큰 값
}

void LCD_String(const char *pstr) {                     // 문자열을 한 글자씩 출력하는 함수
	while (*pstr) {                                     // 현재 글자가 '\0'(문자열 끝)이 아니면 반복
		LCD_Char((uint8_t) (*pstr));                    // 현재 글자를 uint8_t로 바꿔 LCD에 출력
		pstr++;                                         // 다음 글자로 포인터 이동
	}
}
