/**
 * =============================================================================
 *  uart_protocol.c — UART Communication Protocol Implementation
 * =============================================================================
 */
#include "uart_protocol.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

/* ---- TX Buffer -------------------------------------------------------- */
static char tx_buf[256];

bool UART_ParseCommand(const char *line, UART_Command_t *cmd_out)
{
    if (!line || !cmd_out) return false;

    memset(cmd_out, 0, sizeof(UART_Command_t));

    /* ESTOP command */
    if (strncmp(line, "ESTOP", 5) == 0) {
        cmd_out->type = CMD_ESTOP;
        return true;
    }

    /* RELEASE command */
    if (strncmp(line, "RELEASE", 7) == 0) {
        cmd_out->type = CMD_RELEASE;
        return true;
    }

    /* $CMD,A<angle>,B<angle>,T<time> */
    if (strncmp(line, "$CMD,", 5) == 0) {
        cmd_out->type = CMD_MOVE;
        const char *p = line + 5;
        while (*p) {
            if (*p == 'A') cmd_out->angle_a = (float)atoi(p + 1);
            else if (*p == 'B') cmd_out->angle_b = (float)atoi(p + 1);
            else if (*p == 'T') cmd_out->duration_ms = (uint32_t)atoi(p + 1);
            /* Advance to next comma or end */
            while (*p && *p != ',') p++;
            if (*p == ',') p++;
        }
        return true;
    }

    /* $PID,M<id>,P<kp>,I<ki>,D<kd> */
    if (strncmp(line, "$PID,", 5) == 0) {
        cmd_out->type = CMD_PID_TUNE;
        const char *p = line + 5;
        while (*p) {
            if (*p == 'M') cmd_out->motor_id = (uint8_t)atoi(p + 1);
            else if (*p == 'P') cmd_out->kp = (float)atof(p + 1);
            else if (*p == 'I') cmd_out->ki = (float)atof(p + 1);
            else if (*p == 'D') cmd_out->kd = (float)atof(p + 1);
            while (*p && *p != ',') p++;
            if (*p == ',') p++;
        }
        return true;
    }

    /* $QRY — query full status */
    if (strncmp(line, "$QRY", 4) == 0) {
        cmd_out->type = CMD_QUERY;
        return true;
    }

    cmd_out->type = CMD_UNKNOWN;
    return false;
}

void UART_SendTelemetry(const UART_Telemetry_t *tel)
{
    /* Format: $SNS,A<pos>,B<pos>,SA<spd>,SB<spd>,LA<load>,LB<load>,
               TA<temp>,TB<temp>,EA<err>,EB<err>,PA<pid>,PB<pid>,ST<state> */
    snprintf(tx_buf, sizeof(tx_buf),
        "$SNS,A%03d,B%03d,SA%03d,SB%03d,LA%03d,LB%03d,"
        "TA%02d,TB%02d,EA%+.1f,EB%+.1f,PA%+.1f,PB%+.1f,"
        "GA%03d,GB%03d,ST%d,LF%.1f\n",
        (int)tel->pos_a, (int)tel->pos_b,
        (int)tel->speed_a, (int)tel->speed_b,
        (int)tel->load_a, (int)tel->load_b,
        (int)tel->temp_a, (int)tel->temp_b,
        tel->error_a, tel->error_b,
        tel->pid_out_a, tel->pid_out_b,
        (int)tel->target_a, (int)tel->target_b,
        (int)tel->state,
        tel->loop_freq_hz
    );
    /* TODO: HAL_UART_Transmit_DMA(&huart2, tx_buf, strlen(tx_buf)); */
}

void UART_SendAck(UART_CmdType_t cmd_type)
{
    snprintf(tx_buf, sizeof(tx_buf), "$ACK,%d\n", (int)cmd_type);
    /* TODO: HAL_UART_Transmit_DMA */
}

void UART_SendPerformance(uint8_t motor_id, float overshoot, float settling, float rise)
{
    snprintf(tx_buf, sizeof(tx_buf),
        "$PERF,M%d,OV%.1f,ST%.1f,RT%.1f\n",
        motor_id, overshoot, settling, rise);
    /* TODO: HAL_UART_Transmit_DMA */
}

void UART_Init(void)
{
    /* TODO: Initialize USART2 with DMA on STM32F401RE */
}
