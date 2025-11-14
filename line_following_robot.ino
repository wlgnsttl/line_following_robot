#include "step_motor_speed_controller.h"
#include "line_scan_camera_driver.h"
#include "lane_detector.h"

#define CONTROL_PERIOD_US 1e4
#define lAPS 3

const float Ts = CONTROL_PERIOD_US * 1e-6f;
uint16_t line_data[PIXEL_LENGTH] = {0};
int16_t ref_lane = 0;

float L_speed = 0;
float R_speed = 0;

float prev_err = 0;
float kp = 0.55;
float kd = 0.015;

inline void rise_debug_pin(void)
{
  PORTB |= _BV(PB7);
}

inline void fall_debug_pin(void)
{
  PORTB &= ~_BV(PB7);
}

void wait_next_period(uint32_t *start_time_us)
{
	uint32_t now = micros();
	uint32_t delta = *start_time_us - now;

	if (delta & 0x80000000UL) {
		*start_time_us = now + CONTROL_PERIOD_US;
	}
	else {
		while (!((*start_time_us - micros()) & 0x80000000UL)) {
			
		}
		*start_time_us += CONTROL_PERIOD_US;
	}
}

void ready_to_start(void)
{
  uint32_t start_time_us = micros() + CONTROL_PERIOD_US;

  for (int i=0; i < 100; i++) {
    get_line_scan_data(line_data);

    calibrate_lane_detector(line_data, PIXEL_LENGTH);
    ref_lane += lane_center;

    wait_next_period(&start_time_us);
  }

  ref_lane = ref_lane/100;
  Serial.println(ref_lane);
}

void follow_line(void)
{
  uint32_t start_time_us = micros() + CONTROL_PERIOD_US;
  uint8_t end_line_cnt = 0;

  float v_ref = 20.0;

  while(1) 
  {
    rise_debug_pin();
    /* start */

    get_line_scan_data(line_data);

    if (!detect_lane_center(line_data, lane_center)) {
      end_line_cnt++;
      
      if (end_line_cnt >= lAPS) {
        control_motor_speed(0, 0);
        delay(3000);
      
        return;
      }
      delay(100);
    }

    
    // convert_edge_to_monitor(line_data);
    // line_scan_monitor(line_data);

    int16_t err = ref_lane - lane_center;
    float phi = kp * err + kd * (err - prev_err) / Ts;

    L_speed = v_ref - phi;
    R_speed = v_ref + phi;

    control_motor_speed(L_speed, R_speed);

    prev_err = err;

    /* end */
    fall_debug_pin();

    /* monitor */
    Serial.println(err);
    
    
    wait_next_period(&start_time_us);
  }
}

void setup() 
{
  pinMode(13, OUTPUT);  /* 오실로스코프 핀 */

  Serial.begin(115200);
  delay(50);

  init_line_scan_camera();
  init_step_motor();
  control_motor_direction(CCW, CW);

  sei_timer();
  sei();


  ready_to_start();
  follow_line();
}

void loop() 
{

}

