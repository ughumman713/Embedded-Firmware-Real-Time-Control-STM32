/**
 * =============================================================================
 *  sensor_interface.c — Position Sensor Interface Implementation
 * =============================================================================
 */
#include "sensor_interface.h"

/* ---- Static Sensor State ---------------------------------------------- */
static Sensor_Data_t sensor_data[SENSOR_COUNT];
static float filter_alpha[SENSOR_COUNT] = {0.15f, 0.15f};

/* ---- Sensor Hardware Specs -------------------------------------------- */
static const Sensor_Spec_t sensor_specs[SENSOR_COUNT] = {
    {
        .model_name      = "AS5600",
        .type            = SENSOR_TYPE_AS5600,
        .resolution_deg  = 0.0879f,       /* 12-bit: 360/4096              */
        .resolution_bits = 12,
        .update_rate_hz  = 150.0f,
        .interface_type  = "I2C (0x36)"
    },
    {
        .model_name      = "AS5600",
        .type            = SENSOR_TYPE_AS5600,
        .resolution_deg  = 0.0879f,
        .resolution_bits = 12,
        .update_rate_hz  = 150.0f,
        .interface_type  = "I2C (0x36)"
    }
};

void Sensor_Init(void)
{
    for (int i = 0; i < SENSOR_COUNT; i++) {
        sensor_data[i].angle_deg         = 90.0f;
        sensor_data[i].raw_angle_deg     = 90.0f;
        sensor_data[i].angular_velocity  = 0.0f;
        sensor_data[i].status            = SENSOR_OK;
        sensor_data[i].read_count        = 0;
        sensor_data[i].error_count       = 0;
        sensor_data[i].noise_estimate    = 0.0f;
    }
    /* TODO: Initialize I2C1 for AS5600 communication */
}

Sensor_Data_t Sensor_Read(Sensor_ID_t sensor)
{
    if (sensor >= SENSOR_COUNT) {
        Sensor_Data_t empty = {0};
        empty.status = SENSOR_ERROR;
        return empty;
    }

    /* TODO: Read raw angle from AS5600 register 0x0C-0x0D via I2C */
    /* For now, return the current stored value (updated by Renode sim) */

    /* Apply Exponential Moving Average (EMA) low-pass filter */
    float alpha = filter_alpha[sensor];
    float raw = sensor_data[sensor].raw_angle_deg;
    float prev = sensor_data[sensor].angle_deg;
    sensor_data[sensor].angle_deg = alpha * raw + (1.0f - alpha) * prev;

    /* Estimate noise as |raw - filtered| */
    float noise = raw - sensor_data[sensor].angle_deg;
    if (noise < 0) noise = -noise;
    sensor_data[sensor].noise_estimate =
        0.9f * sensor_data[sensor].noise_estimate + 0.1f * noise;

    sensor_data[sensor].read_count++;

    return sensor_data[sensor];
}

const Sensor_Spec_t* Sensor_GetSpec(Sensor_ID_t sensor)
{
    if (sensor >= SENSOR_COUNT) return &sensor_specs[0];
    return &sensor_specs[sensor];
}

bool Sensor_IsHealthy(Sensor_ID_t sensor)
{
    if (sensor >= SENSOR_COUNT) return false;
    return (sensor_data[sensor].status == SENSOR_OK);
}

void Sensor_SetFilterCoeff(Sensor_ID_t sensor, float alpha)
{
    if (sensor >= SENSOR_COUNT) return;
    if (alpha < 0.0f) alpha = 0.0f;
    if (alpha > 1.0f) alpha = 1.0f;
    filter_alpha[sensor] = alpha;
}
