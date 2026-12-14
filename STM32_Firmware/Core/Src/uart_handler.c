#include "main.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

extern UART_HandleTypeDef huart2;
uint8_t rx_byte;
char rx_buffer[128];
int rx_idx = 0;

// Removed outdated globals
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if(huart->Instance == USART2) {
        if(rx_byte == '\n' || rx_byte == '\r') {
            rx_buffer[rx_idx] = '\0';
            // Parse buffer
            if(strncmp(rx_buffer, "$CMD", 4) == 0) {
                // $CMD,A090,B045,T2000
                char *p = rx_buffer;
                extern int g_currentA, g_currentB;
                extern int g_targetA, g_targetB;
                extern int g_startA, g_startB;
                extern int g_moveDuration;
                extern uint32_t g_moveStartTime;

                int a = g_targetA, b = g_targetB, t = 1000; // default 1s
                
                if(p[5] == 'A') a = atoi(p+6);
                if(p[10] == 'B') b = atoi(p+11);
                if(strlen(p) > 15 && p[15] == 'T') t = atoi(p+16);

                g_startA = g_currentA;
                g_startB = g_currentB;
                g_targetA = a;
                g_targetB = b;
                g_moveDuration = t;
                g_moveStartTime = HAL_GetTick();

                char ack[64];
                sprintf(ack, "$ACK,A%03d,B%03d\n", a, b);
                HAL_UART_Transmit(&huart2, (uint8_t*)ack, strlen(ack), 100);
            }
            rx_idx = 0;
        } else {
            if(rx_idx < 127) {
                rx_buffer[rx_idx++] = rx_byte;
            }
        }
        HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
    }
}
