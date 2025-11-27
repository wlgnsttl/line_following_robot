#include "step_motor_speed_controller.h"
#include "line_scan_camera_driver.h"
#include "lane_detector.h"

#define CONTROL_PERIOD_US 1e4
#define lAPS 2

const float Ts = CONTROL_PERIOD_US * 1e-6f;
uint16_t line_data[PIXEL_LENGTH] = {0};
int16_t ref_lane = 0;

float present_v = 0;
float max_v = 25;

float L_speed = 0;
float R_speed = 0;

float max_L_motor_speed = 27;
float max_R_motor_speed = 27;
float min_L_motor_speed = 10;
float min_R_motor_speed = 10;

float prev_err = 0;
float kp = 0.75;
float ki = 0;
float kd = 0;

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
  uint16_t err_integ = 0;

  while(1) 
  {
    /* start */
    get_line_scan_data(line_data);

    if (!detect_lane_center(line_data, lane_center)) {
      end_line_cnt++;
      
      if (end_line_cnt >= lAPS) {
        control_motor_speed(0, 0);
        while (1) 
        {
          digitalWrite(13, HIGH);
          digitalWrite(12, HIGH);
          digitalWrite(11, HIGH);
          delay(500);
          digitalWrite(13, LOW);
          digitalWrite(12, LOW);
          digitalWrite(11, LOW);
          delay(500);
        }
      }
      delay(100);
    }

    
    // convert_edge_to_monitor(line_data);
    // line_scan_monitor(line_data);

    int16_t err = ref_lane - lane_center;
    int16_t err_diff = err - prev_err;
    err_integ += err;

    float phi = kp * err + ki * err_integ + kd * (err_diff/Ts);

    L_speed = present_v - phi;
    R_speed = present_v + phi;

    if (L_speed > max_L_motor_speed)
      L_speed = max_L_motor_speed;
    if (R_speed > max_R_motor_speed)
      R_speed = max_R_motor_speed;
    if (L_speed < min_L_motor_speed)
      L_speed = min_L_motor_speed;
    if (R_speed < min_R_motor_speed)
      R_speed = min_R_motor_speed;

    control_motor_speed(L_speed, R_speed);

    if (present_v < max_v) 
      present_v += 0.2;

    prev_err = err;


    /* monitor */
    Serial.print(err);
    Serial.print(" ");
    Serial.print(L_speed * rad_per_sec_to_freq);
    Serial.print(" ");
    Serial.println(R_speed * rad_per_sec_to_freq);
    
    
    wait_next_period(&start_time_us);
  }
}

void setup() 
{
  pinMode(13, OUTPUT); 
  pinMode(12, OUTPUT);
  pinMode(11, OUTPUT); 

  digitalWrite(13, HIGH);
  digitalWrite(12, HIGH);
  digitalWrite(11, HIGH);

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

