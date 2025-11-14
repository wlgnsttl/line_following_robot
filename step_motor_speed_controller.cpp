#include "Arduino.h"

#include "step_motor_speed_controller.h"

volatile uint32_t DDA_cnt_L = 0;
volatile uint32_t DDA_cnt_R = 0;

volatile uint32_t L_motor_desired_freq = 0;
volatile uint32_t R_motor_desired_freq = 0;

static void set_timer_CTC(void)
{
	TCCR1B &= ~_BV(WGM13);	/* WGM13 = 0 */
	TCCR1B |=  _BV(WGM12);	/* WGM12 = 1 */
	TCCR1A &= ~_BV(WGM11);	/* WGM11 = 0 */
	TCCR1A &= ~_BV(WGM10);	/* WGM10 = 0 */
}

static void set_timer_freq()
{
	TCCR1B &= ~_BV(CS12);
	TCCR1B &= ~_BV(CS11);
	TCCR1B |=  _BV(CS10);
	OCR1A = 799;
	TIMER_1 = 0;
}

static void init_timer(void)
{
	set_timer_CTC();
	set_timer_freq();
	cli_timer();
}

static void init_step_motor_pins(void)
{
  pinMode(17, OUTPUT);
  digitalWrite(17, LOW);
  
  DDRD |= _BV(L_MOTOR_STEP);
  DDRD |= _BV(L_MOTOR_DIR);
  DDRD |= _BV(R_MOTOR_STEP);
  DDRD |= _BV(R_MOTOR_DIR);
}

void init_step_motor(void)
{
  init_timer();
  init_step_motor_pins();
}

void control_motor_direction(uint8_t l_motor_dir, uint8_t r_motor_dir)
{
  cli_timer();
  if (l_motor_dir == CW) {
    PORTD |= _BV(L_MOTOR_DIR);
  } else {
    PORTD &= ~_BV(L_MOTOR_DIR);
  }

  if (r_motor_dir == CW) {
    PORTD |= _BV(R_MOTOR_DIR);
  } else {
    PORTD &= ~_BV(R_MOTOR_DIR);
  }
  sei_timer();
}

void control_motor_speed(float L_motor_speed, float R_motor_speed) 
{
  /*
   * 왼쪽 모터와 오른쪽 모터의 속도(rad/s)을 제어한다
   * rad/s를 인자로 받아 정수 형태의 freq로 변환
   */
  cli_timer();
  L_motor_desired_freq = (uint32_t)(L_motor_speed * rad_per_sec_to_freq + 0.5f);
  R_motor_desired_freq = (uint32_t)(R_motor_speed * rad_per_sec_to_freq + 0.5f);

  DDA_cnt_L = 0;
  DDA_cnt_R = 0;
  sei_timer();
}

ISR(TIMER1_COMPA_vect)
{
  DDA_cnt_L += L_motor_desired_freq;
  if (DDA_cnt_L >= f_c) {
    DDA_cnt_L -= f_c;
    PORTD |= _BV(L_MOTOR_STEP);
    
    __asm__ __volatile__(
      "nop\n\t""nop\n\t""nop\n\t""nop\n\t"
      "nop\n\t""nop\n\t""nop\n\t""nop\n\t"
      "nop\n\t""nop\n\t""nop\n\t""nop\n\t"
      "nop\n\t""nop\n\t""nop\n\t""nop\n\t"
      "nop\n\t""nop\n\t""nop\n\t""nop\n\t"
    ); //1us delay
    PORTD &= ~_BV(L_MOTOR_STEP);
  }

  DDA_cnt_R += R_motor_desired_freq;
  if (DDA_cnt_R >= f_c) {
    DDA_cnt_R -= f_c;
    PORTD |= _BV(R_MOTOR_STEP);
    __asm__ __volatile__(
      "nop\n\t""nop\n\t""nop\n\t""nop\n\t"
      "nop\n\t""nop\n\t""nop\n\t""nop\n\t"
      "nop\n\t""nop\n\t""nop\n\t""nop\n\t"
      "nop\n\t""nop\n\t""nop\n\t""nop\n\t"
      "nop\n\t""nop\n\t""nop\n\t""nop\n\t"
    ); //1us delay
    PORTD &= ~_BV(R_MOTOR_STEP);
  }
}