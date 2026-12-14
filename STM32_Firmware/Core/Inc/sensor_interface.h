/**
 * =============================================================================
 *  sensor_interface.h — Position Sensor Interface for Robotic Arm Joints
 * =============================================================================
 *  Reads absolute position from AS5600 magnetic encoders via I2C.
 *  Features:
 *    - Multi-sample averaging
 *    - Low-pass digital filtering
 *    - Sensor health monitoring
 *
 *  Target: STM32F401RE (ARM Cortex-M4)
 *  RTOS:   FreeRTOS
 * =============================================================================
 */
#ifndef SENSOR_INTERFACE_H
#define SENSOR_INTERFACE_H

#include <stdint.h>
#include <stdbool.h>

/* ---- Sensor Identification -------------------------------------------- */
typedef enum {
    SENSOR_BASE     = 0,        /* Sensor for Motor 1 (Base Joint)          */
    SENSOR_SHOULDER = 1,        /* Sensor for Motor 2 (Shoulder Joint)      */
    SENSOR_COUNT    = 2
} Sensor_ID_t;

/* ---- Sensor Type ------------------------------------------------------ */
typedef enum {
    SENSOR_TYPE_AS5600          = 0,   /* Magnetic absolute encoder         */
    SENSOR_TYPE_INCREMENTAL     = 1,   /* Quadrature incremental encoder    */
    SENSOR_TYPE_HALL_EFFECT      = 2   /* Hall-effect position sensor       */
} Sensor_Type_t;

/* ---- Sensor Status ---------------------------------------------------- */
typedef enum {
    SENSOR_OK       = 0,
    SENSOR_ERROR    = 1,
    SENSOR_TIMEOUT  = 2,
    SENSOR_NOMAGNET = 3         /* AS5600: magnet not detected              */
} Sensor_Status_t;

/* ---- Sensor Data ------------------------------------------------------ */
typedef struct {
    float           angle_deg;          /* Filtered angle (0.0 - 360.0)     */
    float           raw_angle_deg;      /* Unfiltered raw angle             */
    float           angular_velocity;   /* Computed velocity (deg/s)        */
    Sensor_Status_t status;             /* Current sensor health            */
    uint32_t        read_count;         /* Total successful reads           */
    uint32_t        error_count;        /* Total read errors                */
    float           noise_estimate;     /* Estimated sensor noise (deg)     */
} Sensor_Data_t;

/* ---- Sensor Specifications -------------------------------------------- */
typedef struct {
    const char     *model_name;         /* e.g., "AS5600"                   */
    Sensor_Type_t   type;
    float           resolution_deg;     /* Angular resolution               */
    uint16_t        resolution_bits;    /* ADC bits (12 for AS5600)         */
    float           update_rate_hz;     /* Maximum read rate                */
    const char     *interface_type;     /* "I2C" / "SPI" / "Analog"         */
} Sensor_Spec_t;

/* ---- Public API ------------------------------------------------------- */

/**
 * @brief  Initialize all position sensors (I2C bus, calibration).
 */
void Sensor_Init(void);

/**
 * @brief  Read and filter position from a specific sensor.
 * @param  sensor  Sensor ID.
 * @return Sensor data with filtered angle and status.
 */
Sensor_Data_t Sensor_Read(Sensor_ID_t sensor);

/**
 * @brief  Get sensor hardware specifications.
 * @param  sensor  Sensor ID.
 * @return Pointer to sensor specification structure.
 */
const Sensor_Spec_t* Sensor_GetSpec(Sensor_ID_t sensor);

/**
 * @brief  Check if a sensor is healthy and reporting valid data.
 * @param  sensor  Sensor ID.
 * @return true if sensor is operational.
 */
bool Sensor_IsHealthy(Sensor_ID_t sensor);

/**
 * @brief  Set the digital low-pass filter coefficient.
 * @param  sensor  Sensor ID.
 * @param  alpha   Filter coefficient (0.0 = heavy filter, 1.0 = no filter).
 */
void Sensor_SetFilterCoeff(Sensor_ID_t sensor, float alpha);

#endif /* SENSOR_INTERFACE_H */
