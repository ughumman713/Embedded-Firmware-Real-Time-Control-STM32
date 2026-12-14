/**
 * =============================================================================
 *  pid.h — PID Controller Interface for Dual-Joint Robotic Arm
 * =============================================================================
 *  Provides independent PID controllers for Motor 1 (Base) and Motor 2 (Shoulder).
 *  Features: Anti-windup, derivative filtering, configurable gains via UART.
 *
 *  Target: STM32F401RE (ARM Cortex-M4)
 *  RTOS:   FreeRTOS
 * =============================================================================
 */
#ifndef PID_H
#define PID_H

#include <stdint.h>

/* ---- PID Controller Data Structure ------------------------------------ */
typedef struct {
    /* Tuning Gains */
    float Kp;                   /* Proportional gain                        */
    float Ki;                   /* Integral gain                            */
    float Kd;                   /* Derivative gain                          */

    /* Internal State */
    float integral;             /* Accumulated integral term                */
    float prev_error;           /* Previous error for derivative calc       */
    float prev_measurement;     /* Previous measurement for D-on-measurement*/

    /* Limits */
    float output_min;           /* Minimum PID output (e.g., -100.0)       */
    float output_max;           /* Maximum PID output (e.g.,  100.0)       */
    float integral_min;         /* Anti-windup: integral lower clamp        */
    float integral_max;         /* Anti-windup: integral upper clamp        */

    /* Derivative Low-Pass Filter Coefficient (0.0 - 1.0) */
    float d_filter_coeff;

    /* Diagnostics */
    float last_error;           /* Most recent error value                  */
    float last_output;          /* Most recent PID output                   */
    float last_p_term;          /* Most recent proportional component       */
    float last_i_term;          /* Most recent integral component           */
    float last_d_term;          /* Most recent derivative component         */
} PID_Controller_t;

/* ---- Performance Metrics ---------------------------------------------- */
typedef struct {
    float overshoot_pct;        /* Maximum overshoot as percentage          */
    float settling_time_ms;     /* Time to settle within ±2% of setpoint   */
    float rise_time_ms;         /* Time from 10% to 90% of setpoint        */
    float steady_state_error;   /* Final steady-state error                 */
    float peak_value;           /* Maximum value reached                    */
    uint32_t sample_count;      /* Number of samples processed              */
} PID_Performance_t;

/* ---- Public API ------------------------------------------------------- */

/**
 * @brief  Initialize a PID controller with default gains.
 * @param  pid    Pointer to PID controller structure.
 * @param  kp     Proportional gain.
 * @param  ki     Integral gain.
 * @param  kd     Derivative gain.
 */
void PID_Init(PID_Controller_t *pid, float kp, float ki, float kd);

/**
 * @brief  Compute PID output for one control cycle.
 * @param  pid        Pointer to PID controller structure.
 * @param  setpoint   Desired position (degrees).
 * @param  measurement Current measured position (degrees).
 * @param  dt         Time delta since last call (seconds).
 * @return PID control effort (clamped to output limits).
 */
float PID_Compute(PID_Controller_t *pid, float setpoint, float measurement, float dt);

/**
 * @brief  Reset PID internal state (integral, derivative history).
 * @param  pid    Pointer to PID controller structure.
 */
void PID_Reset(PID_Controller_t *pid);

/**
 * @brief  Update PID gains at runtime (e.g., from UART tuning command).
 * @param  pid    Pointer to PID controller structure.
 * @param  kp     New proportional gain.
 * @param  ki     New integral gain.
 * @param  kd     New derivative gain.
 */
void PID_SetGains(PID_Controller_t *pid, float kp, float ki, float kd);

/**
 * @brief  Set output clamping limits.
 * @param  pid        Pointer to PID controller structure.
 * @param  min_out    Minimum output value.
 * @param  max_out    Maximum output value.
 */
void PID_SetOutputLimits(PID_Controller_t *pid, float min_out, float max_out);

#endif /* PID_H */
