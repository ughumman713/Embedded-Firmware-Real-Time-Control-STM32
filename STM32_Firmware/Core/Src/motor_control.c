/**
 * =============================================================================
 *  motor_control.c — BLDC Motor Control Implementation
 * =============================================================================
 */
#include "motor_control.h"

/* ---- Static Motor State ----------------------------------------------- */
static Motor_Status_t motor_status[MOTOR_COUNT];

/* ---- Selected Motor Specifications ------------------------------------ */
static const Motor_Spec_t motor_specs[MOTOR_COUNT] = {
    {
        .model_name     = "JGB37-520 DC Gearmotor",
        .rated_voltage  = 12.0f,
        .rated_current  = 0.8f,
        .stall_torque   = 2.5f,
        .no_load_speed  = 280.0f,
        .efficiency_pct = 78.0f,
        .encoder_cpr    = 4096,
        .encoder_type   = "AS5600 Magnetic"
    },
    {
        .model_name     = "JGB37-520 DC Gearmotor",
        .rated_voltage  = 12.0f,
        .rated_current  = 0.8f,
        .stall_torque   = 2.5f,
        .no_load_speed  = 280.0f,
        .efficiency_pct = 78.0f,
        .encoder_cpr    = 4096,
        .encoder_type   = "AS5600 Magnetic"
    }
};

void Motor_Init(void)
{
    for (int i = 0; i < MOTOR_COUNT; i++) {
        motor_status[i].state          = MOTOR_STATE_IDLE;
        motor_status[i].current_angle  = 90.0f;
        motor_status[i].target_angle   = 90.0f;
        motor_status[i].pwm_duty       = 0.0f;
        motor_status[i].current_draw_ma = 0.0f;
        motor_status[i].temperature_c  = 25.0f;
        motor_status[i].speed_dps      = 0.0f;
        motor_status[i].fault_code     = 0;
    }
    /* TODO: Initialize TIM3/TIM4 PWM channels for actual hardware */
}

void Motor_SetEffort(Motor_ID_t motor, float effort)
{
    if (motor >= MOTOR_COUNT) return;
    if (motor_status[motor].state == MOTOR_STATE_ESTOP) return;

    /* Clamp effort */
    if (effort >  100.0f) effort =  100.0f;
    if (effort < -100.0f) effort = -100.0f;

    motor_status[motor].pwm_duty = effort;
    motor_status[motor].state    = MOTOR_STATE_RUNNING;

    /* TODO: Apply to hardware TIM CCR register */
}

void Motor_EmergencyStop(void)
{
    for (int i = 0; i < MOTOR_COUNT; i++) {
        motor_status[i].state    = MOTOR_STATE_ESTOP;
        motor_status[i].pwm_duty = 0.0f;
        /* TODO: Force all PWM outputs LOW */
    }
}

void Motor_ReleaseEstop(void)
{
    for (int i = 0; i < MOTOR_COUNT; i++) {
        if (motor_status[i].state == MOTOR_STATE_ESTOP) {
            motor_status[i].state = MOTOR_STATE_IDLE;
        }
    }
}

Motor_Status_t Motor_GetStatus(Motor_ID_t motor)
{
    if (motor >= MOTOR_COUNT) {
        Motor_Status_t empty = {0};
        return empty;
    }
    return motor_status[motor];
}

const Motor_Spec_t* Motor_GetSpec(Motor_ID_t motor)
{
    if (motor >= MOTOR_COUNT) return &motor_specs[0];
    return &motor_specs[motor];
}
