/**
 * =============================================================================
 *  pid.c — PID Controller Implementation
 * =============================================================================
 */
#include "pid.h"

void PID_Init(PID_Controller_t *pid, float kp, float ki, float kd)
{
    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;

    pid->integral       = 0.0f;
    pid->prev_error     = 0.0f;
    pid->prev_measurement = 0.0f;

    pid->output_min     = -100.0f;
    pid->output_max     =  100.0f;
    pid->integral_min   = -50.0f;
    pid->integral_max   =  50.0f;

    pid->d_filter_coeff = 0.1f;

    pid->last_error     = 0.0f;
    pid->last_output    = 0.0f;
    pid->last_p_term    = 0.0f;
    pid->last_i_term    = 0.0f;
    pid->last_d_term    = 0.0f;
}

float PID_Compute(PID_Controller_t *pid, float setpoint, float measurement, float dt)
{
    if (dt <= 0.0f) return pid->last_output;

    /* --- Proportional -------------------------------------------------- */
    float error = setpoint - measurement;
    float p_term = pid->Kp * error;

    /* --- Integral with anti-windup ------------------------------------- */
    pid->integral += error * dt;
    if (pid->integral > pid->integral_max)  pid->integral = pid->integral_max;
    if (pid->integral < pid->integral_min)  pid->integral = pid->integral_min;
    float i_term = pid->Ki * pid->integral;

    /* --- Derivative (on measurement to avoid setpoint kick) ------------ */
    float d_measurement = (measurement - pid->prev_measurement) / dt;
    /* Low-pass filter on derivative */
    static float d_filtered = 0.0f;
    d_filtered = d_filtered * (1.0f - pid->d_filter_coeff)
               + d_measurement * pid->d_filter_coeff;
    float d_term = -pid->Kd * d_filtered;

    /* --- Sum and clamp ------------------------------------------------- */
    float output = p_term + i_term + d_term;
    if (output > pid->output_max)  output = pid->output_max;
    if (output < pid->output_min)  output = pid->output_min;

    /* --- Store diagnostics --------------------------------------------- */
    pid->prev_error       = error;
    pid->prev_measurement = measurement;
    pid->last_error       = error;
    pid->last_output      = output;
    pid->last_p_term      = p_term;
    pid->last_i_term      = i_term;
    pid->last_d_term      = d_term;

    return output;
}

void PID_Reset(PID_Controller_t *pid)
{
    pid->integral         = 0.0f;
    pid->prev_error       = 0.0f;
    pid->prev_measurement = 0.0f;
    pid->last_error       = 0.0f;
    pid->last_output      = 0.0f;
    pid->last_p_term      = 0.0f;
    pid->last_i_term      = 0.0f;
    pid->last_d_term      = 0.0f;
}

void PID_SetGains(PID_Controller_t *pid, float kp, float ki, float kd)
{
    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
    /* Reset integral to prevent windup from stale gains */
    pid->integral = 0.0f;
}

void PID_SetOutputLimits(PID_Controller_t *pid, float min_out, float max_out)
{
    pid->output_min = min_out;
    pid->output_max = max_out;
}
