/**
 * =============================================================================
 *  motor_control.h — BLDC Motor Control Interface
 * =============================================================================
 *  Controls two BLDC motors (Base and Shoulder joints) via PWM.
 *  Supports:
 *    - Individual PWM duty cycle control per motor
 *    - Direction control
 *    - Emergency stop
 *    - Motor status reporting
 *
 *  Target: STM32F401RE (ARM Cortex-M4)
 *  RTOS:   FreeRTOS
 * =============================================================================
 */
#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include <stdint.h>
#include <stdbool.h>

/* ---- Motor Identification --------------------------------------------- */
typedef enum {
    MOTOR_BASE     = 0,         /* Motor 1: Base Joint                      */
    MOTOR_SHOULDER = 1,         /* Motor 2: Shoulder Joint                  */
    MOTOR_COUNT    = 2
} Motor_ID_t;

/* ---- Motor State ------------------------------------------------------ */
typedef enum {
    MOTOR_STATE_IDLE     = 0,
    MOTOR_STATE_RUNNING  = 1,
    MOTOR_STATE_ESTOP    = 2,
    MOTOR_STATE_FAULT    = 3
} Motor_State_t;

/* ---- Motor Status Data ------------------------------------------------ */
typedef struct {
    Motor_State_t state;
    float         current_angle;    /* Current position in degrees          */
    float         target_angle;     /* Commanded target in degrees          */
    float         pwm_duty;         /* Current PWM duty cycle (0-100%)      */
    float         current_draw_ma;  /* Estimated current draw (mA)          */
    float         temperature_c;    /* Motor temperature estimate (°C)      */
    float         speed_dps;        /* Speed in degrees per second          */
    uint32_t      fault_code;       /* Bitfield of active faults            */
} Motor_Status_t;

/* ---- Motor Specifications (for GUI display) --------------------------- */
typedef struct {
    const char   *model_name;
    float         rated_voltage;    /* Volts                                */
    float         rated_current;    /* Amps                                 */
    float         stall_torque;     /* N·m                                  */
    float         no_load_speed;    /* RPM                                  */
    float         efficiency_pct;   /* %                                    */
    uint16_t      encoder_cpr;      /* Counts per revolution                */
    const char   *encoder_type;     /* "AS5600" / "Incremental" / etc.      */
} Motor_Spec_t;

/* ---- Public API ------------------------------------------------------- */

/**
 * @brief  Initialize motor control hardware (TIM PWM, GPIO).
 */
void Motor_Init(void);

/**
 * @brief  Set PWM effort for a specific motor.
 * @param  motor   Motor ID (MOTOR_BASE or MOTOR_SHOULDER).
 * @param  effort  Control effort from PID (-100.0 to +100.0).
 */
void Motor_SetEffort(Motor_ID_t motor, float effort);

/**
 * @brief  Emergency stop all motors immediately.
 */
void Motor_EmergencyStop(void);

/**
 * @brief  Release emergency stop and return to idle.
 */
void Motor_ReleaseEstop(void);

/**
 * @brief  Get current status of a motor.
 * @param  motor   Motor ID.
 * @return Motor status structure.
 */
Motor_Status_t Motor_GetStatus(Motor_ID_t motor);

/**
 * @brief  Get motor hardware specifications.
 * @param  motor   Motor ID.
 * @return Pointer to motor spec structure.
 */
const Motor_Spec_t* Motor_GetSpec(Motor_ID_t motor);

#endif /* MOTOR_CONTROL_H */
