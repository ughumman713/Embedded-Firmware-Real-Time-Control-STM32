#include "main.h"
#include <stdio.h>
#include <string.h>



int g_currentA = 90;
int g_currentB = 90;
int g_targetA = 90;
int g_targetB = 90;
int g_startA = 90;
int g_startB = 90;

int g_moveDuration = 0;
uint32_t g_moveStartTime = 0;

int g_simLoad = 5;
int g_simTemp = 25;
int g_simSpeed = 0;

extern UART_HandleTypeDef huart2;

void telemetry_task(void) {
    uint32_t now = HAL_GetTick();

    if (g_moveDuration > 0 && (now - g_moveStartTime) < (uint32_t)g_moveDuration) {
        // We are moving!
        float t = (float)(now - g_moveStartTime) / (float)g_moveDuration;
        
        // S-Curve: smoothstep (3t^2 - 2t^3)
        float smooth_t = t * t * (3.0f - 2.0f * t);
        
        g_currentA = g_startA + (int)((g_targetA - g_startA) * smooth_t);
        g_currentB = g_startB + (int)((g_targetB - g_startB) * smooth_t);

        // Simulated Physics
        // Speed is proportional to the derivative of smooth_t: 6(t - t^2)
        float speed = 6.0f * (t - t * t); // peaks at 1.5 when t=0.5
        g_simLoad = 5 + (int)(speed * 60.0f); // Peak load around 95
        g_simSpeed = (int)(speed * 66.0f);    // Peak speed around 100

        // Simulate heating up when under high load
        if (g_simLoad > 50 && g_simTemp < 60) {
            g_simTemp += 1;
        }
    } else {
        // Movement complete or idle
        g_currentA = g_targetA;
        g_currentB = g_targetB;
        g_simSpeed = 0;
        
        // Cool down and reduce load
        if (g_simLoad > 5) g_simLoad -= 5;
        if (g_simLoad < 5) g_simLoad = 5;
        
        // Cool down temp slowly (once every 10 ticks roughly)
        if (g_simTemp > 25 && (now % 1000) < 100) {
            g_simTemp -= 1;
        }
    }

    // 1. Send 10Hz telemetry
    char sns[128];
    // Format: $SNS,A090,B090,SA000,SB000,LA005,LB005,TA25,TB25,ST0
    sprintf(sns, "$SNS,A%03d,B%03d,SA%03d,SB%03d,LA%03d,LB%03d,TA%02d,TB%02d,ST0\n", 
            g_currentA, g_currentB, g_simSpeed, g_simSpeed, g_simLoad, g_simLoad, g_simTemp, g_simTemp);
    
    HAL_UART_Transmit(&huart2, (uint8_t*)sns, strlen(sns), 100);

    HAL_Delay(100);
}
