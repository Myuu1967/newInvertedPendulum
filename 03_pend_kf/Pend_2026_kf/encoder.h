#pragma once

#include "config.h"

// Wheel angle and angular velocity (deg, deg/s)
extern int   encoder_value;
extern float W_angle;
extern float W_angle_ave;
extern float W_angle_dot;
extern float W_angle_dot_ave;

// Timer handle (started/cancelled in main)
extern struct repeating_timer timer_encorder;
extern bool cancelled_encorder;

extern uint32_t t_end_encoder;
extern volatile uint32_t enc_n_bad;

int   read_encoder(void);
bool  rotary_encoder_check(struct repeating_timer* t);
float get_W_angle(void);
float get_W_angle_dot(void);
void  encoder_init(void);   // initialize moving average buffers
