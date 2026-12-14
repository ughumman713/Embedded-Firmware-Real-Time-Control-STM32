/**
 * =============================================================================
 *  system_monitor.c — System Health and Diagnostics Implementation
 * =============================================================================
 */
#include "system_monitor.h"

static System_Diagnostics_t diag;
static uint32_t loop_start_tick = 0;
static uint32_t last_loop_duration_us = 0;

/* Simple tick counter substitute (replace with DWT or TIM on real hardware) */
static uint32_t get_tick_us(void)
{
    /* TODO: Use DWT->CYCCNT / (SystemCoreClock / 1000000) for microsecond precision */
    return 0;
}

void SysMon_Init(void)
{
    diag.control_loop_hz    = 0.0f;
    diag.sampling_time_ms   = 0.0f;
    diag.uart_latency_ms    = 0.0f;
    diag.cpu_load_pct       = 0.0f;
    diag.max_error_a        = 0.0f;
    diag.max_error_b        = 0.0f;
    diag.current_error_a    = 0.0f;
    diag.current_error_b    = 0.0f;
    diag.total_commands     = 0;
    diag.uptime_seconds     = 0;
    diag.estop_active       = false;
    diag.sensor_a_healthy   = true;
    diag.sensor_b_healthy   = true;
}

void SysMon_MarkLoopStart(void)
{
    loop_start_tick = get_tick_us();
}

void SysMon_MarkLoopEnd(void)
{
    uint32_t now = get_tick_us();
    last_loop_duration_us = now - loop_start_tick;

    /* Compute loop frequency */
    if (last_loop_duration_us > 0) {
        diag.sampling_time_ms  = (float)last_loop_duration_us / 1000.0f;
        diag.control_loop_hz   = 1000000.0f / (float)last_loop_duration_us;
    }
}

void SysMon_MarkUartRx(void)
{
    diag.total_commands++;
}

System_Diagnostics_t SysMon_GetDiagnostics(void)
{
    return diag;
}

bool SysMon_IsSafe(void)
{
    if (diag.estop_active) return false;
    if (!diag.sensor_a_healthy || !diag.sensor_b_healthy) return false;
    /* Add more safety checks as needed */
    return true;
}
