#include "HardwareSerial.h"
#include "line_scan_camera_driver.h"

static void init_ADC(void)
{
  // ADMUX – ADC Multiplexer Selection Register
  ADMUX = 0;
  ADMUX &= ~_BV(REFS1);
  ADMUX |=  _BV(REFS0);   // AVCC + AREF핀 사용
  ADMUX &= ~_BV(ADLAR);   // 오른쪽 정렬 방식

  // ADCSRA – ADC Control and Status Register A
  ADCSRA |= _BV(ADEN);    // ADC Enable
  ADCSRA &= ~_BV(ADSC);   // Start conversion = 0
  ADCSRA &= ~_BV(ADATE);  // Auto trigger disable
  ADCSRA |= _BV(ADIF);    // ADIF 지우기
  ADCSRA &= ~_BV(ADIE);   // ADC interrupt disable

  // division factor = 32 → 500 KHz clock
  ADCSRA |= _BV(ADPS2);
  ADCSRA &= ~_BV(ADPS1);
  ADCSRA |= _BV(ADPS0);
}

static inline void get_ADC(uint16_t *val)
{
  ADCSRA |= _BV(ADSC);                  // start conversion
  while (ADCSRA & _BV(ADSC));     // 변환 종료 대기
  *val = ADCW;                     // 값 저장
}

void init_line_scan_camera(void)
{
  DDRA |= _BV(CLK);
  DDRA |= _BV(SI);

  init_ADC();
}

void get_line_scan_data(uint16_t *arr)
{
  // line scan camera 읽기 시작
  PORTA &= ~_BV(CLK);    // CLK low

  PORTA |= _BV(SI);     // SI high
  PORTA |= _BV(CLK);    // CLK high

  PORTA &= ~_BV(SI);    // SI low
  delay(1);
  
  for (uint8_t i = 0; i < PIXEL_LENGTH; i++) {
    get_ADC(&arr[i]);     // A0 핀 읽기
    PORTA &= ~_BV(CLK);     // CLK low
    PORTA |=  _BV(CLK);     // CLK high
  }

  PORTA &= ~_BV(CLK);       // CLK low
}

void line_scan_monitor(const uint16_t *arr)
{
  static int s_cnt = 0;

  for (int i = s_cnt*20; i < (s_cnt+1)*20; i++) {
    Serial.print(arr[i]);
    Serial.print(',');
    if (i > 127) break;
  }
  Serial.println(' ');

  s_cnt++;
  if (s_cnt >= 7) {
    s_cnt = 0;
    Serial.print('S');
  }
}

void send_scan_data(const uint16_t *arr)
{
  static int s_cnt = 0;

  for (int i = s_cnt*20; i < (s_cnt+1)*20; i++) {
    if (i >= PIXEL_LENGTH) break;   // 먼저 체크
    Serial.print(arr[i]);
    Serial.print(' ');
  }

  s_cnt++;
  if (s_cnt >= (PIXEL_LENGTH + 19) / 20) { // 7회 출력 후 리셋
    s_cnt = 0;
    Serial.println();  // 문자열로 출력 + 줄바꿈
  }
}




