/**
 * =============================================================================
 *  system_monitor.h — System Health and Diagnostics Monitor
 * =============================================================================
 *  Provides real-time system health monitoring for FYP defense demonstration:
 *    - Control loop frequency measurement
 *    - Communication latency tracking
 *    - CPU load estimation
 *    - Safety watchdog
 *
 *  Target: STM32F401RE (ARM Cortex-M4)
 *  RTOS:   FreeRTOS
 * =============================================================================
 */
#ifndef SYSTEM_MONITOR_H
#define SYSTEM_MONITOR_H

#include <stdint.h>
#include <stdbool.h>

/* ---- System Diagnostics ----------------------------------------------- */
typedef struct {
    float   control_loop_hz;        /* Measured PID loop frequency          */
    float   sampling_time_ms;       /* Actual dt between PID cycles        */
    float   uart_latency_ms;        /* Round-trip UART latency             */
    float   cpu_load_pct;           /* Estimated CPU utilization           */
    float   max_error_a;            /* Maximum recorded error for Motor A  */
    float   max_error_b;            /* Maximum recorded error for Motor B  */
    float   current_error_a;        /* Current error Motor A               */
    float   current_error_b;        /* Current error Motor B               */
    uint32_t total_commands;        /* Total commands received              */
    uint32_t uptime_seconds;        /* System uptime                       */
    bool    estop_active;           /* Emergency stop state                 */
    bool    sensor_a_healthy;       /* Sensor A health flag                 */
    bool    sensor_b_healthy;       /* Sensor B health flag                 */
} System_Diagnostics_t;

/* ---- Public API ------------------------------------------------------- */

/**
 * @brief  Initialize system monitoring timers and counters.
 */
void SysMon_Init(void);

/**
 * @brief  Call at the start of each PID control cycle to measure loop timing.
 */
void SysMon_MarkLoopStart(void);

/**
 * @brief  Call at the end of each PID control cycle.
 */
void SysMon_MarkLoopEnd(void);

/**
 * @brief  Record a UART command reception timestamp (for latency calc).
 */
void SysMon_MarkUartRx(void);

/**
 * @brief  Get the current system diagnostics snapshot.
 * @return System diagnostics structure.
 */
System_Diagnostics_t SysMon_GetDiagnostics(void);

/**
 * @brief  Check if system is operating within safe parameters.
 * @return true if all safety checks pass.
 */
bool SysMon_IsSafe(void);

#endif /* SYSTEM_MONITOR_H */
