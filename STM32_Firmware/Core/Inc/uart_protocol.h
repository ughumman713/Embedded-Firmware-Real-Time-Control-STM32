/**
 * =============================================================================
 *  uart_protocol.h — UART Communication Protocol for ROS2 Bridge
 * =============================================================================
 *  Handles structured UART communication between STM32 and the Python ROS2
 *  bridge node. Supports:
 *    - Command reception ($CMD, $PID, ESTOP)
 *    - Telemetry transmission ($SNS, $ACK, $PERF)
 *    - DMA-based non-blocking TX/RX
 *
 *  Target: STM32F401RE (ARM Cortex-M4)
 *  RTOS:   FreeRTOS
 * =============================================================================
 */
#ifndef UART_PROTOCOL_H
#define UART_PROTOCOL_H

#include <stdint.h>
#include <stdbool.h>

/* ---- Command Types ---------------------------------------------------- */
typedef enum {
    CMD_MOVE        = 0,    /* $CMD,A<angle>,B<angle>,T<time_ms>            */
    CMD_PID_TUNE    = 1,    /* $PID,M<motor>,P<kp>,I<ki>,D<kd>             */
    CMD_ESTOP       = 2,    /* ESTOP                                        */
    CMD_RELEASE     = 3,    /* RELEASE                                      */
    CMD_QUERY       = 4,    /* $QRY — request full status dump              */
    CMD_UNKNOWN     = 255
} UART_CmdType_t;

/* ---- Parsed Command --------------------------------------------------- */
typedef struct {
    UART_CmdType_t type;
    uint8_t        motor_id;        /* 0 = Base, 1 = Shoulder               */
    float          angle_a;         /* Target angle Motor A (degrees)       */
    float          angle_b;         /* Target angle Motor B (degrees)       */
    uint32_t       duration_ms;     /* Movement duration (ms)               */
    float          kp, ki, kd;      /* PID gains for tuning commands        */
} UART_Command_t;

/* ---- Telemetry Packet ------------------------------------------------- */
typedef struct {
    float   pos_a, pos_b;           /* Current positions                    */
    float   speed_a, speed_b;       /* Current speeds (deg/s)               */
    float   load_a, load_b;         /* Motor load (%)                       */
    float   temp_a, temp_b;         /* Motor temperature (°C)               */
    float   error_a, error_b;       /* Current position error               */
    float   pid_out_a, pid_out_b;   /* PID output effort                    */
    float   target_a, target_b;     /* Current setpoints                    */
    uint8_t state;                  /* System state (0=IDLE, 1=RUN, 2=ESTOP)*/
    float   loop_freq_hz;           /* Control loop frequency               */
    float   overshoot_a, overshoot_b;
    float   settling_time_a, settling_time_b;
} UART_Telemetry_t;

/* ---- Public API ------------------------------------------------------- */

/**
 * @brief  Initialize UART2 with DMA for non-blocking communication.
 */
void UART_Init(void);

/**
 * @brief  Parse a received UART line into a command structure.
 * @param  line     Null-terminated string from UART RX buffer.
 * @param  cmd_out  Pointer to output command structure.
 * @return true if parsing succeeded.
 */
bool UART_ParseCommand(const char *line, UART_Command_t *cmd_out);

/**
 * @brief  Transmit a formatted telemetry packet.
 * @param  tel  Pointer to telemetry data.
 */
void UART_SendTelemetry(const UART_Telemetry_t *tel);

/**
 * @brief  Send an ACK response for a received command.
 * @param  cmd_type  The command type being acknowledged.
 */
void UART_SendAck(UART_CmdType_t cmd_type);

/**
 * @brief  Send a performance metrics packet.
 * @param  motor_id   Motor identifier.
 * @param  overshoot  Overshoot percentage.
 * @param  settling   Settling time in ms.
 * @param  rise       Rise time in ms.
 */
void UART_SendPerformance(uint8_t motor_id, float overshoot, float settling, float rise);

#endif /* UART_PROTOCOL_H */
