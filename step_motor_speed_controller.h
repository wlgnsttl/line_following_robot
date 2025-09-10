#include <stdint.h>
#ifndef _STEP_MOTOR_SPEED_CONTROLLER_H_
#define _STEP_MOTOR_SPEED_CONTROLLER_H_

#include <Arduino.h>

/*
 * Left motor pin
 * step : 21
 * dir	: 20
 * Right motor pin
 * step : 19
 * dir	: 18
 */
#define L_MOTOR_STEP	PD0
#define L_MOTOR_DIR		PD1
#define R_MOTOR_STEP	PD2
#define R_MOTOR_DIR		PD3

#define TIMER_1   					TCNT1
#define f_c									20000
#define rad_per_sec_to_freq	254.6479f

#define CW	1
#define CCW	0

extern volatile uint32_t DDA_cnt_L;
extern volatile uint32_t DDA_cnt_R;

extern volatile uint32_t L_motor_desired_freq;
extern volatile uint32_t R_motor_desired_freq;

inline void cli_timer(void)
{
	TIMSK1 &= ~_BV(OCIE1A);	/* Timer1 Compare Match A 인터럽트 disable */
}

inline void sei_timer(void)
{
	TIMSK1 |= _BV(OCIE1A);	/* Timer1 Compare Match A 인터럽트 enable */
	TIFR1  |= _BV(OCF1A);	  /* OCF1A 플래그 클리어 */
}

void init_step_motor(void);
void control_motor_direction(uint8_t l_motor_dir, uint8_t r_motor_dir);
void control_motor_speed(float L_motor_speed, float R_motor_speed);

#endif