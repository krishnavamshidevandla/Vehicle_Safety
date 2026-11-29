/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "lwip.h"
#include "usb_host.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <stdint.h>
#include "lwip/udp.h"
#include "lwip/pbuf.h"
#include "lwip/ip_addr.h"
#include "lwip/ip4_addr.h"
#include <string.h>
#include "lwip/netif.h"
#include "lwip/dhcp.h"
#include "mqtt_app.h"
#include "audio_data.h"
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

typedef struct
{
    int16_t accel_raw[3];
    int16_t gyro_raw[3];

    float accel_mg[3];
    float gyro_dps[3];

    uint32_t timestamp_ms;

} SensorData;

static struct udp_pcb *sensor_udp_pcb = NULL;
extern ETH_HandleTypeDef heth;
extern struct netif gnetif;
typedef enum
{
    STATE_MONITORING = 0,
    STATE_POTENTIAL_CRASH,
    STATE_DRIVER_ALERT,
    STATE_CRASH_CONFIRMED,
    STATE_ALERT_CANCELLED

} CrashState;


/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* Demo crash-detection thresholds */
#define CRASH_ACCEL_MIN_MG              850
#define CRASH_ACCEL_MAX_MG              1150
#define CRASH_GYRO_THRESHOLD_DPS        20
#define CRASH_CONFIRM_SAMPLES            2U

/* Driver response window */
#define DRIVER_RESPONSE_TIMEOUT_MS      60000U

/* SWT1 */
#define SWT1_GPIO_PORT                  GPIOC
#define SWT1_GPIO_PIN                   GPIO_PIN_11

/* Audio */
#define AUDIO_REPEAT_INTERVAL_MS        500U

#define CRASH_MQTT_RETRY_INTERVAL_MS  1000U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
DAC_HandleTypeDef hdac;
DMA_HandleTypeDef hdma_dac1;

I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim6;

/* USER CODE BEGIN PV */
static SensorData latest_sensor_data;

static uint32_t last_sensor_sample_tick = 0U;

#define SENSOR_SAMPLE_INTERVAL_MS       50U
#define DASHBOARD_TELEMETRY_INTERVAL_MS 250U

/* Audio playback configuration */
#define AUDIO_DMA_BUFFER_SIZE 512U

static uint16_t audio_dma_buffer[AUDIO_DMA_BUFFER_SIZE];

static volatile uint32_t audio_sample_index = 0U;
static volatile uint8_t audio_playing = 0U;
static volatile uint8_t audio_finished = 0U;

/* Crash monitoring */
static CrashState crash_state = STATE_MONITORING;

static uint32_t crash_alert_start_tick = 0U;
static uint32_t last_dashboard_tick = 0U;
static uint32_t last_audio_tick = 0U;

static uint8_t crash_detection_count = 0U;
static uint8_t button_last_state = 1U;
static uint8_t button_stable_state = 1U;
static uint32_t button_change_tick = 0U;

/* Sensor magnitude values for monitoring/debugging */
volatile uint32_t accel_magnitude_mg = 0U;
volatile uint32_t gyro_magnitude_dps = 0U;

static volatile uint8_t audio_end_queued = 0U;
static volatile uint8_t audio_last_half = 0U;

static uint32_t last_crash_publish_tick = 0U;

/* LCD refresh helpers: the HD44780 driver is slow, so only redraw on change */
static uint32_t last_lcd_countdown_second = UINT32_MAX;
static uint8_t  lcd_confirmed_drawn = 0U;
static uint8_t  last_rain_shown = 0xFFU;

/* Ethernet link check timer */
static uint32_t last_link_check_tick = 0U;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_I2C1_Init(void);
static void MX_DAC_Init(void);
static void MX_TIM6_Init(void);
void MX_USB_HOST_Process(void);

/* USER CODE BEGIN PFP */
static HAL_StatusTypeDef LSM9DS1_Init(void);
static HAL_StatusTypeDef LSM9DS1_ReadXYZ(
    uint8_t start_reg,
    int16_t xyz[3]);
static void LSM9DS1_DisplayData(void);
static HAL_StatusTypeDef Sensor_CollectData(SensorData *data);
static err_t Sensor_SendUDP(const SensorData *data);
void LCD_DisplayMQTTStatus(void);

static void Audio_Start(void);
static void Audio_Stop(void);
static void Audio_FillBuffer(uint16_t *buffer, uint32_t length);
static void Dashboard_SendEvent(const char *event);
static void Crash_StateMachine_Process(uint8_t new_sensor_sample);
static void Servo_StartCrashMotion(void);
static void Servo_Update(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */


#define LCD_RS GPIO_PIN_7
#define LCD_RW GPIO_PIN_10
#define LCD_EN GPIO_PIN_11
#define LCD_D4 GPIO_PIN_12
#define LCD_D5 GPIO_PIN_13
#define LCD_D6 GPIO_PIN_14
#define LCD_D7 GPIO_PIN_15

#define LSM9DS1_OUT_X_L_G   0x18
#define LSM9DS1_OUT_X_L_XL  0x28

#define LSM9DS1_AG_ADDR       (0x6B << 1)

/* Register addresses */
#define LSM9DS1_WHO_AM_I      0x0F

#define LSM9DS1_CTRL_REG1_G   0x10
#define LSM9DS1_CTRL_REG4     0x1E

#define LSM9DS1_CTRL_REG5_XL  0x1F
#define LSM9DS1_CTRL_REG6_XL  0x20

#define UDP_DEST_PORT 5005

/* Replace with your computer's actual IPv4 address */
#define PC_IP1 192
#define PC_IP2 168
#define PC_IP3 0
#define PC_IP4 101

#define MDC_PORT   GPIOC
#define MDC_PIN    GPIO_PIN_1
#define MDIO_PORT  GPIOA
#define MDIO_PIN   GPIO_PIN_2

#define KSZ_PHY_ADDRESS        3U
#define KSZ_PHY_ID             0x00221560UL
#define KSZ_REG_OP_MODE_OVR    0x16U
#define KSZ_REG_CONTROL_2      0x1FU
#define KSZ_BROADCAST_DISABLE  (1UL << 9U)
#define KSZ_REG1F_BIT7         (1UL << 7U)   /* KSZ8081_RND_25MHZ_MODE in the example */

volatile uint32_t phy_dbg_id1 = 0U, phy_dbg_id2 = 0U;
volatile uint32_t phy_dbg_status = 0xFFU; /* 0 ok, 1 read fail, 2 ID mismatch, 3 write fail, 4 verify fail */

/* HC-SR04 connections */
#define HCSR04_TRIG_PORT    GPIOD
#define HCSR04_TRIG_PIN     GPIO_PIN_8

#define HCSR04_ECHO_PORT    GPIOD
#define HCSR04_ECHO_PIN     GPIO_PIN_9

/* Maximum time to wait for an echo: 30 ms */
#define HCSR04_TIMEOUT_US   30000U

#define SERVO_GPIO_PORT       GPIOD
#define SERVO_GPIO_PIN        GPIO_PIN_1

#define SERVO_FRAME_US        20000U
#define SERVO_MIN_PULSE_US    1000U
#define SERVO_CENTER_US       1500U
#define SERVO_MAX_PULSE_US    2000U

static uint8_t Crash_Detect(const SensorData *data)
{
    int32_t ax = (int32_t)data->accel_mg[0];
    int32_t ay = (int32_t)data->accel_mg[1];
    int32_t az = (int32_t)data->accel_mg[2];

    int32_t gx = (int32_t)data->gyro_dps[0];
    int32_t gy = (int32_t)data->gyro_dps[1];
    int32_t gz = (int32_t)data->gyro_dps[2];

    uint32_t accel_sq =
        (uint32_t)(ax * ax) +
        (uint32_t)(ay * ay) +
        (uint32_t)(az * az);

    uint32_t gyro_sq =
        (uint32_t)(gx * gx) +
        (uint32_t)(gy * gy) +
        (uint32_t)(gz * gz);

    /* Integer magnitude approximations */
    uint32_t accel_mag = 0U;
    uint32_t gyro_mag = 0U;

    /* Square-root approximation using sqrtf */
    accel_mag = (uint32_t)sqrtf((float)accel_sq);
    gyro_mag = (uint32_t)sqrtf((float)gyro_sq);

    accel_magnitude_mg = accel_mag;
    gyro_magnitude_dps = gyro_mag;

    uint8_t accel_trigger =
        (accel_mag < CRASH_ACCEL_MIN_MG ||
         accel_mag > CRASH_ACCEL_MAX_MG);

    uint8_t gyro_trigger =
        (gyro_mag > CRASH_GYRO_THRESHOLD_DPS);

    return (accel_trigger || gyro_trigger);
}

static uint8_t Button_SWT1_Pressed(void)
{
    uint8_t current_state =
        (HAL_GPIO_ReadPin(SWT1_GPIO_PORT, SWT1_GPIO_PIN)
         == GPIO_PIN_SET) ? 1U : 0U;

    uint32_t now = HAL_GetTick();

    if (current_state != button_last_state)
    {
        button_last_state = current_state;
        button_change_tick = now;
    }

    if ((uint32_t)(now - button_change_tick) >= 30U)
    {
        if (current_state != button_stable_state)
        {
            button_stable_state = current_state;

            /* Active-low: 0 means pressed */
            if (button_stable_state == 0U)
            {
                return 1U;
            }
        }
    }

    return 0U;
}

static void Crash_StateMachine_Process(uint8_t new_sensor_sample)
{
    uint32_t now = HAL_GetTick();

    switch (crash_state)
    {
		case STATE_MONITORING:

			/* Evaluate crash conditions only when a new sample is available */
			if (new_sensor_sample)
			{
				if (Crash_Detect(&latest_sensor_data))
				{
					if (crash_detection_count < CRASH_CONFIRM_SAMPLES)
					{
						crash_detection_count++;
					}

					if (crash_detection_count >= CRASH_CONFIRM_SAMPLES)
					{
						crash_detection_count = 0U;
						crash_state = STATE_POTENTIAL_CRASH;
					}
				}
				else
				{
					crash_detection_count = 0U;
				}
			}

			break;


        case STATE_POTENTIAL_CRASH:

            /* Immediately notify local dashboard */
            Dashboard_SendEvent("POTENTIAL_CRASH");

            crash_alert_start_tick = now;
            last_audio_tick = 0U;
            last_lcd_countdown_second = UINT32_MAX;

            crash_state = STATE_DRIVER_ALERT;

            break;


        case STATE_DRIVER_ALERT:

            /* Driver pressed SWT1 */
            if (Button_SWT1_Pressed())
            {
                Audio_Stop();

                Dashboard_SendEvent("CRASH_CANCELLED");

                crash_state = STATE_ALERT_CANCELLED;
                break;
            }

            /* Repeat voice prompt */
            if (!audio_playing &&
                (uint32_t)(now - last_audio_tick) >=
                AUDIO_REPEAT_INTERVAL_MS)
            {
                Audio_Start();
                last_audio_tick = now;
            }

            /* Driver did not respond within 60 seconds */
            if ((uint32_t)(now - crash_alert_start_tick) >=
                DRIVER_RESPONSE_TIMEOUT_MS)
            {
                Audio_Stop();

                /* Allow the first MQTT publish attempt immediately */
                last_crash_publish_tick =
                    now - CRASH_MQTT_RETRY_INTERVAL_MS;

                crash_state = STATE_CRASH_CONFIRMED;
            }

            break;


        case STATE_CRASH_CONFIRMED:

            /*
             * Retry publishing at a controlled interval.
             * Keep the crash pending until MQTT_App_Publish succeeds.
             */
            if ((uint32_t)(now - last_crash_publish_tick) >=
                CRASH_MQTT_RETRY_INTERVAL_MS)
            {
                last_crash_publish_tick = now;

                if (MQTT_App_Publish(
                        "{\"crash_status\":\"CRASH_CONFIRMED\","
                        "\"vehicle\":\"VehicleB\"}") == 1)
                {
                    Dashboard_SendEvent("CRASH_CONFIRMED");

                    /* Start servo movement once for this confirmed crash */
                    Servo_StartCrashMotion();

                    crash_detection_count = 0U;
                    crash_state = STATE_MONITORING;
                }
            }

            break;


        case STATE_ALERT_CANCELLED:

            /* Return to normal monitoring */
            crash_detection_count = 0U;
            crash_state = STATE_MONITORING;

            break;


        default:

            crash_state = STATE_MONITORING;
            break;
    }
}

/* Convert 8-bit audio samples to 12-bit DAC samples */
static void Audio_FillBuffer(uint16_t *buffer, uint32_t length)
{
    for (uint32_t i = 0; i < length; i++)
    {
        if (audio_sample_index < AUDIO_SAMPLE_COUNT)
        {
            buffer[i] =
                ((uint16_t)audio_samples[audio_sample_index]) << 4;

            audio_sample_index++;
        }
        else
        {
            buffer[i] = 2048U;
        }
    }
}


void HAL_DAC_ConvHalfCpltCallbackCh1(DAC_HandleTypeDef *hdac)
{
    if (hdac->Instance != DAC || !audio_playing)
        return;

    if (audio_end_queued && audio_last_half == 1U)
    {
        audio_finished = 1U;
        return;
    }

    Audio_FillBuffer(
        &audio_dma_buffer[0],
        AUDIO_DMA_BUFFER_SIZE / 2U
    );

    if (audio_sample_index >= AUDIO_SAMPLE_COUNT)
    {
        audio_end_queued = 1U;
        audio_last_half = 1U;
    }
}


void HAL_DAC_ConvCpltCallbackCh1(DAC_HandleTypeDef *hdac)
{
    if (hdac->Instance != DAC || !audio_playing)
        return;

    if (audio_end_queued && audio_last_half == 2U)
    {
        audio_finished = 1U;
        return;
    }

    Audio_FillBuffer(
        &audio_dma_buffer[AUDIO_DMA_BUFFER_SIZE / 2U],
        AUDIO_DMA_BUFFER_SIZE / 2U
    );

    if (audio_sample_index >= AUDIO_SAMPLE_COUNT)
    {
        audio_end_queued = 1U;
        audio_last_half = 2U;
    }
}

static void Audio_Start(void)
{
    /* Do not restart if audio is already playing */
    if (audio_playing)
    {
        return;
    }

    /* Reset playback position */
    audio_sample_index = 0U;
    audio_end_queued = 0U;
    audio_last_half = 0U;
    audio_finished = 0U;

    /* Prepare the initial DMA buffer */
    Audio_FillBuffer(audio_dma_buffer, AUDIO_DMA_BUFFER_SIZE);

    /* Mark playback active */
    audio_playing = 1U;

    /* Start DAC DMA */
    if (HAL_DAC_Start_DMA(
            &hdac,
            DAC_CHANNEL_1,
            (uint32_t *)audio_dma_buffer,
            AUDIO_DMA_BUFFER_SIZE,
            DAC_ALIGN_12B_R) != HAL_OK)
    {
        audio_playing = 0U;
        return;
    }

    /* Start the 16 kHz timer trigger */
    if (HAL_TIM_Base_Start(&htim6) != HAL_OK)
    {
        Audio_Stop();
    }
}


static void Audio_Stop(void)
{
    audio_playing = 0U;

    HAL_TIM_Base_Stop(&htim6);

    HAL_DAC_Stop_DMA(&hdac, DAC_CHANNEL_1);

    /* Return DAC output to midpoint silence */
    HAL_DAC_SetValue(
        &hdac,
        DAC_CHANNEL_1,
        DAC_ALIGN_12B_R,
        2048U
    );
}

static void Servo_DWT_Init(void)
{
    /* Enable trace and DWT cycle counter */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static void Servo_DelayUs(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;

    /* Convert microseconds to CPU cycles */
    uint32_t cycles = us * (SystemCoreClock / 1000000U);

    while ((uint32_t)(DWT->CYCCNT - start) < cycles)
    {
        /* Busy wait */
    }
}

static void Servo_SetPulse(uint16_t pulse_us)
{
    if (pulse_us < SERVO_MIN_PULSE_US)
        pulse_us = SERVO_MIN_PULSE_US;

    if (pulse_us > SERVO_MAX_PULSE_US)
        pulse_us = SERVO_MAX_PULSE_US;

    /* Start pulse */
    HAL_GPIO_WritePin(SERVO_GPIO_PORT, SERVO_GPIO_PIN, GPIO_PIN_SET);
    Servo_DelayUs(pulse_us);

    /* End pulse */
    HAL_GPIO_WritePin(SERVO_GPIO_PORT, SERVO_GPIO_PIN, GPIO_PIN_RESET);

    /* Complete the 20 ms frame */
    Servo_DelayUs(SERVO_FRAME_US - pulse_us);
}

static void Servo_HoldPosition(uint16_t pulse_us, uint16_t frames)
{
    for (uint16_t i = 0; i < frames; i++)
    {
        Servo_SetPulse(pulse_us);
    }
}

/*
 * Non-blocking servo crash motion.
 *
 * Servo_Update() is called on every pass of the main loop. It sends ONE servo
 * frame every 20 ms. The pulse itself (1.0 to 2.0 ms) is timed with the DWT
 * cycle counter so its width is accurate; the rest of the 20 ms frame is left
 * to the main loop, so MQTT/lwIP keep running while the servo moves.
 *
 * Motion: centre -> max -> min -> centre, then a few settling frames, then the
 * signal line stays low (idle).
 */
typedef enum
{
    SERVO_PHASE_IDLE = 0,
    SERVO_PHASE_UP,
    SERVO_PHASE_DOWN,
    SERVO_PHASE_RETURN,
    SERVO_PHASE_SETTLE
} ServoPhase;

#define SERVO_STEP_US          25U
#define SERVO_SETTLE_FRAMES    10U

static ServoPhase servo_phase = SERVO_PHASE_IDLE;
static uint16_t   servo_pulse_us = SERVO_CENTER_US;
static uint32_t   servo_last_frame_tick = 0U;
static uint8_t    servo_settle_frames = 0U;

static void Servo_StartCrashMotion(void)
{
    /* Ignore a second request while a motion is already running */
    if (servo_phase != SERVO_PHASE_IDLE)
    {
        return;
    }

    servo_pulse_us = SERVO_CENTER_US;
    servo_phase = SERVO_PHASE_UP;

    /* Make the first frame due immediately */
    servo_last_frame_tick =
        HAL_GetTick() - (SERVO_FRAME_US / 1000U);
}

static void Servo_Update(void)
{
    if (servo_phase == SERVO_PHASE_IDLE)
    {
        return;
    }

    uint32_t now = HAL_GetTick();

    if ((uint32_t)(now - servo_last_frame_tick) < (SERVO_FRAME_US / 1000U))
    {
        return;
    }

    servo_last_frame_tick = now;

    /* One servo pulse (blocks for at most 2 ms) */
    HAL_GPIO_WritePin(SERVO_GPIO_PORT, SERVO_GPIO_PIN, GPIO_PIN_SET);
    Servo_DelayUs(servo_pulse_us);
    HAL_GPIO_WritePin(SERVO_GPIO_PORT, SERVO_GPIO_PIN, GPIO_PIN_RESET);

    /* Choose the pulse width for the next frame */
    switch (servo_phase)
    {
        case SERVO_PHASE_UP:
            if ((servo_pulse_us + SERVO_STEP_US) >= SERVO_MAX_PULSE_US)
            {
                servo_pulse_us = SERVO_MAX_PULSE_US;
                servo_phase = SERVO_PHASE_DOWN;
            }
            else
            {
                servo_pulse_us += SERVO_STEP_US;
            }
            break;

        case SERVO_PHASE_DOWN:
            if (servo_pulse_us <= (SERVO_MIN_PULSE_US + SERVO_STEP_US))
            {
                servo_pulse_us = SERVO_MIN_PULSE_US;
                servo_phase = SERVO_PHASE_RETURN;
            }
            else
            {
                servo_pulse_us -= SERVO_STEP_US;
            }
            break;

        case SERVO_PHASE_RETURN:
            if ((servo_pulse_us + SERVO_STEP_US) >= SERVO_CENTER_US)
            {
                servo_pulse_us = SERVO_CENTER_US;
                servo_settle_frames = SERVO_SETTLE_FRAMES;
                servo_phase = SERVO_PHASE_SETTLE;
            }
            else
            {
                servo_pulse_us += SERVO_STEP_US;
            }
            break;

        case SERVO_PHASE_SETTLE:
            if (servo_settle_frames > 0U)
            {
                servo_settle_frames--;
            }

            if (servo_settle_frames == 0U)
            {
                servo_phase = SERVO_PHASE_IDLE;   /* ready for the next crash */
            }
            break;

        default:
            servo_phase = SERVO_PHASE_IDLE;
            break;
    }
}


/* Initialize GPIO and DWT cycle counter */
void HCSR04_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    /* Enable GPIOD clock */
    __HAL_RCC_GPIOD_CLK_ENABLE();

    /* Configure TRIG as output */
    GPIO_InitStruct.Pin = HCSR04_TRIG_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(HCSR04_TRIG_PORT, &GPIO_InitStruct);

    /* Configure ECHO as input */
    GPIO_InitStruct.Pin = HCSR04_ECHO_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(HCSR04_ECHO_PORT, &GPIO_InitStruct);

    /* Keep TRIG low initially */
    HAL_GPIO_WritePin(
        HCSR04_TRIG_PORT,
        HCSR04_TRIG_PIN,
        GPIO_PIN_RESET
    );

    /* Enable DWT cycle counter */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}


/* Delay using the CPU cycle counter */
static void HCSR04_DelayUs(uint32_t microseconds)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t cycles = (SystemCoreClock / 1000000U) * microseconds;

    while ((DWT->CYCCNT - start) < cycles)
    {
        /* Wait */
    }
}


/* Wait for ECHO to reach the requested state */
static uint8_t HCSR04_WaitForPin(GPIO_PinState state,
                                 uint32_t timeout_us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t timeout_cycles =
        (SystemCoreClock / 1000000U) * timeout_us;

    while (HAL_GPIO_ReadPin(HCSR04_ECHO_PORT,
                            HCSR04_ECHO_PIN) != state)
    {
        if ((DWT->CYCCNT - start) > timeout_cycles)
        {
            return 0;
        }
    }

    return 1;
}


/* Measure distance in centimetres.
   Returns -1 if no valid echo is received. */
float HCSR04_ReadDistanceCm(void)
{
    uint32_t pulse_start;
    uint32_t pulse_cycles;
    uint32_t cycles_per_us;

    cycles_per_us = SystemCoreClock / 1000000U;

    /* Ensure TRIG is low before starting */
    HAL_GPIO_WritePin(
        HCSR04_TRIG_PORT,
        HCSR04_TRIG_PIN,
        GPIO_PIN_RESET
    );

    HCSR04_DelayUs(2);

    /* Send 10 us trigger pulse */
    HAL_GPIO_WritePin(
        HCSR04_TRIG_PORT,
        HCSR04_TRIG_PIN,
        GPIO_PIN_SET
    );

    HCSR04_DelayUs(10);

    HAL_GPIO_WritePin(
        HCSR04_TRIG_PORT,
        HCSR04_TRIG_PIN,
        GPIO_PIN_RESET
    );

    /* Wait for ECHO to go high */
    if (!HCSR04_WaitForPin(GPIO_PIN_SET, HCSR04_TIMEOUT_US))
    {
        return -1.0f;
    }

    /* Measure ECHO high pulse */
    pulse_start = DWT->CYCCNT;

    if (!HCSR04_WaitForPin(GPIO_PIN_RESET, HCSR04_TIMEOUT_US))
    {
        return -1.0f;
    }

    pulse_cycles = DWT->CYCCNT - pulse_start;

    /* Convert cycles to microseconds */
    float pulse_us = (float)pulse_cycles / (float)cycles_per_us;

    /* HC-SR04: distance in cm = pulse duration / 58 */
    return pulse_us / 58.0f;
}

static void PHY_Reset(void)
{
    GPIO_InitTypeDef g = {0};

    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_10, GPIO_PIN_RESET);
    g.Pin = GPIO_PIN_10; g.Mode = GPIO_MODE_OUTPUT_PP; g.Pull = GPIO_NOPULL; g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOD, &g);

    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, GPIO_PIN_SET);      /* strap: PHY address 3 */
    g.Pin = GPIO_PIN_7; g.Mode = GPIO_MODE_OUTPUT_PP; g.Speed = GPIO_SPEED_FREQ_MEDIUM;
    HAL_GPIO_Init(GPIOA, &g);

    g.Pin = GPIO_PIN_1; g.Mode = GPIO_MODE_INPUT; g.Pull = GPIO_NOPULL;   /* REF_CLK is a PHY output */
    HAL_GPIO_Init(GPIOA, &g);

    HAL_Delay(10U);
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_10, GPIO_PIN_SET);     /* release reset */
    HAL_Delay(1U);
}

static void ETH_ConfigurePins(void)
{
    GPIO_InitTypeDef g = {0};
    g.Mode = GPIO_MODE_AF_PP; g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_VERY_HIGH; g.Alternate = GPIO_AF11_ETH;

    g.Pin = GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_7;   HAL_GPIO_Init(GPIOA, &g);
    g.Pin = GPIO_PIN_11 | GPIO_PIN_12 | GPIO_PIN_13; HAL_GPIO_Init(GPIOB, &g);
    g.Pin = GPIO_PIN_1 | GPIO_PIN_4 | GPIO_PIN_5;   HAL_GPIO_Init(GPIOC, &g);
}

static HAL_StatusTypeDef PHY_Configure(ETH_HandleTypeDef *eth)
{
    uint32_t v;

    if (HAL_ETH_ReadPHYRegister(eth, KSZ_PHY_ADDRESS, 2U, (uint32_t *)&phy_dbg_id1) != HAL_OK ||
        HAL_ETH_ReadPHYRegister(eth, KSZ_PHY_ADDRESS, 3U, (uint32_t *)&phy_dbg_id2) != HAL_OK)
    { phy_dbg_status = 1U; return HAL_ERROR; }

    if (((phy_dbg_id1 << 16U) | (phy_dbg_id2 & 0xFFF0U)) != KSZ_PHY_ID)
    { phy_dbg_status = 2U; return HAL_ERROR; }

    if (HAL_ETH_ReadPHYRegister(eth, KSZ_PHY_ADDRESS, KSZ_REG_OP_MODE_OVR, &v) != HAL_OK ||
        HAL_ETH_WritePHYRegister(eth, KSZ_PHY_ADDRESS, KSZ_REG_OP_MODE_OVR, v | KSZ_BROADCAST_DISABLE) != HAL_OK ||
        HAL_ETH_ReadPHYRegister(eth, KSZ_PHY_ADDRESS, KSZ_REG_CONTROL_2, &v) != HAL_OK ||
        HAL_ETH_WritePHYRegister(eth, KSZ_PHY_ADDRESS, KSZ_REG_CONTROL_2, v | KSZ_REG1F_BIT7) != HAL_OK)
    { phy_dbg_status = 3U; return HAL_ERROR; }

    if (HAL_ETH_ReadPHYRegister(eth, KSZ_PHY_ADDRESS, KSZ_REG_CONTROL_2, &v) != HAL_OK ||
        (v & KSZ_REG1F_BIT7) == 0U)
    { phy_dbg_status = 4U; return HAL_ERROR; }

    phy_dbg_status = 0U;
    return HAL_OK;
}

void HAL_ETH_MspInit(ETH_HandleTypeDef *eth)
{
    if (eth->Instance != ETH) { return; }

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    __HAL_RCC_ETH_CLK_ENABLE();

    PHY_Reset();
    ETH_ConfigurePins();
    HAL_ETH_SetMDIOClockRange(eth);
    (void)PHY_Configure(eth);     /* result is in phy_dbg_status, no hang here */
}


static err_t Sensor_SendUDP(const SensorData *data)
{
    if (data == NULL)
    {
        return ERR_ARG;
    }

    /* Create UDP PCB only once */
    if (sensor_udp_pcb == NULL)
    {
        sensor_udp_pcb = udp_new();

        if (sensor_udp_pcb == NULL)
        {
            return ERR_MEM;
        }
    }

    /* Prepare destination IP address */
    ip_addr_t destination_ip;

    IP_ADDR4(&destination_ip,
             PC_IP1, PC_IP2, PC_IP3, PC_IP4);

    /* Create JSON payload */
    char json[200];

    int len = snprintf(
        json,
        sizeof(json),
        "{\"device\":\"STM32F407\","
        "\"timestamp_ms\":%lu,"
        "\"accel_mg\":{\"x\":%d,\"y\":%d,\"z\":%d},"
        "\"gyro_dps\":{\"z\":%d}}",
        (unsigned long)data->timestamp_ms,
        (int)data->accel_mg[0],
        (int)data->accel_mg[1],
        (int)data->accel_mg[2],
        (int)data->gyro_dps[2]
    );

    if (len <= 0 || len >= (int)sizeof(json))
    {
        return ERR_BUF;
    }

    /* Allocate LwIP packet buffer */
    struct pbuf *packet = pbuf_alloc(
        PBUF_TRANSPORT,
        (u16_t)len,
        PBUF_RAM
    );

    if (packet == NULL)
    {
        return ERR_MEM;
    }

    /* Copy JSON into packet buffer */
    err_t result = pbuf_take(packet, json, (u16_t)len);

    if (result == ERR_OK)
    {
        /* Send UDP packet */
        result = udp_sendto(
            sensor_udp_pcb,
            packet,
            &destination_ip,
            UDP_DEST_PORT
        );
    }

    /* Release packet buffer */
    pbuf_free(packet);

    return result;
}

static void Dashboard_SendEvent(const char *event)
{
    if (event == NULL)
        return;

    if (sensor_udp_pcb == NULL)
    {
        sensor_udp_pcb = udp_new();

        if (sensor_udp_pcb == NULL)
            return;
    }

    ip_addr_t destination_ip;

    IP_ADDR4(&destination_ip,
             PC_IP1, PC_IP2, PC_IP3, PC_IP4);

    char json[160];

    int len = snprintf(
        json,
        sizeof(json),
        "{\"device\":\"STM32F407\","
        "\"event\":\"%s\","
        "\"timestamp_ms\":%lu}",
        event,
        (unsigned long)HAL_GetTick()
    );

    if (len <= 0 || len >= (int)sizeof(json))
        return;

    struct pbuf *packet = pbuf_alloc(
        PBUF_TRANSPORT,
        (u16_t)len,
        PBUF_RAM
    );

    if (packet == NULL)
        return;

    if (pbuf_take(packet, json, (u16_t)len) == ERR_OK)
    {
        udp_sendto(
            sensor_udp_pcb,
            packet,
            &destination_ip,
            UDP_DEST_PORT
        );
    }

    pbuf_free(packet);
}


static void LCD_PulseEnable(void)
{
    HAL_GPIO_WritePin(GPIOE, LCD_EN, GPIO_PIN_SET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(GPIOE, LCD_EN, GPIO_PIN_RESET);
    HAL_Delay(1);
}



static void LCD_Write4Bits(uint8_t data)
{
    HAL_GPIO_WritePin(GPIOE, LCD_D4,
        (data & 0x01) ? GPIO_PIN_SET : GPIO_PIN_RESET);

    HAL_GPIO_WritePin(GPIOE, LCD_D5,
        (data & 0x02) ? GPIO_PIN_SET : GPIO_PIN_RESET);

    HAL_GPIO_WritePin(GPIOE, LCD_D6,
        (data & 0x04) ? GPIO_PIN_SET : GPIO_PIN_RESET);

    HAL_GPIO_WritePin(GPIOE, LCD_D7,
        (data & 0x08) ? GPIO_PIN_SET : GPIO_PIN_RESET);

    LCD_PulseEnable();
}

static void LCD_Send(uint8_t value, uint8_t isData)
{
    HAL_GPIO_WritePin(GPIOE, LCD_RS,
        isData ? GPIO_PIN_SET : GPIO_PIN_RESET);

    HAL_GPIO_WritePin(GPIOE, LCD_RW, GPIO_PIN_RESET);

    LCD_Write4Bits(value >> 4);
    LCD_Write4Bits(value & 0x0F);
}

static void LCD_Command(uint8_t command)
{
    LCD_Send(command, 0);

    if (command == 0x01 || command == 0x02)
        HAL_Delay(2);
}

static void LCD_Data(uint8_t data)
{
    LCD_Send(data, 1);
}

static void LCD_Init(void)
{
    HAL_Delay(50);

    HAL_GPIO_WritePin(GPIOE, LCD_RS | LCD_RW | LCD_EN,
                      GPIO_PIN_RESET);

    LCD_Write4Bits(0x03);
    HAL_Delay(5);

    LCD_Write4Bits(0x03);
    HAL_Delay(1);

    LCD_Write4Bits(0x03);
    HAL_Delay(1);

    LCD_Write4Bits(0x02);

    LCD_Command(0x28);  // 4-bit, 2-line mode
    LCD_Command(0x0C);  // Display ON, cursor OFF
    LCD_Command(0x06);  // Cursor moves right
    LCD_Command(0x01);  // Clear display
}

static void LCD_Print(const char *text)
{
    while (*text)
    {
        LCD_Data((uint8_t)*text);
        text++;
    }
}


static void LSM9DS1_DisplayData(void)
{
    int16_t accel[3];
    int16_t gyro[3];

    char line[17];

    if (LSM9DS1_ReadXYZ(LSM9DS1_OUT_X_L_XL, accel) != HAL_OK)
    {
        LCD_Command(0x80);
        LCD_Print("Accel read error");
        return;
    }

    if (LSM9DS1_ReadXYZ(LSM9DS1_OUT_X_L_G, gyro) != HAL_OK)
    {
        LCD_Command(0x80);
        LCD_Print("Gyro read error ");
        return;
    }

    /*
     * Accelerometer sensitivity at ±2g:
     * 0.061 mg per digit
     */
    int ax = (int)((accel[0] * 61L) / 1000);
    int ay = (int)((accel[1] * 61L) / 1000);
    int az = (int)((accel[2] * 61L) / 1000);

    /*
     * Gyroscope sensitivity at ±245 dps:
     * 8.75 mdps per digit
     */
    int gx = (int)((gyro[0] * 875L) / 100000);
    int gy = (int)((gyro[1] * 875L) / 100000);
    int gz = (int)((gyro[2] * 875L) / 100000);


    /* Display accelerometer */
    LCD_Command(0x01);
    HAL_Delay(2);

    LCD_Command(0x80);
    snprintf(line, sizeof(line), "AX:%4d AY:%4d", ax, ay);
    LCD_Print(line);

    LCD_Command(0xC0);
    snprintf(line, sizeof(line), "AZ:%4d mg", az);
    LCD_Print(line);

    HAL_Delay(1000);


    /* Display gyroscope */
    LCD_Command(0x01);
    HAL_Delay(2);

    LCD_Command(0x80);
    snprintf(line, sizeof(line), "GX:%4d GY:%4d", gx, gy);
    LCD_Print(line);

    LCD_Command(0xC0);
    snprintf(line, sizeof(line), "GZ:%4d dps", gz);
    LCD_Print(line);

    HAL_Delay(1000);
}



/* LSM9DS1 accelerometer + gyroscope I2C address */


static HAL_StatusTypeDef LSM9DS1_ReadReg(
    uint8_t reg,
    uint8_t *value)
{
    return HAL_I2C_Mem_Read(
        &hi2c1,
        LSM9DS1_AG_ADDR,
        reg,
        I2C_MEMADD_SIZE_8BIT,
        value,
        1,
        100
    );
}


static HAL_StatusTypeDef LSM9DS1_WriteReg(
    uint8_t reg,
    uint8_t value)
{
    return HAL_I2C_Mem_Write(
        &hi2c1,
        LSM9DS1_AG_ADDR,
        reg,
        I2C_MEMADD_SIZE_8BIT,
        &value,
        1,
        100
    );
}


/* Read 3-axis signed 16-bit data */
static HAL_StatusTypeDef LSM9DS1_ReadXYZ(
    uint8_t start_reg,
    int16_t xyz[3])
{
    uint8_t data[6];

    /* Bit 7 enables register address auto-increment */
    uint8_t reg = start_reg | 0x80;

    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(
        &hi2c1,
        LSM9DS1_AG_ADDR,
        reg,
        I2C_MEMADD_SIZE_8BIT,
        data,
        6,
        100
    );

    if (status != HAL_OK)
        return status;

    xyz[0] = (int16_t)((data[1] << 8) | data[0]);
    xyz[1] = (int16_t)((data[3] << 8) | data[2]);
    xyz[2] = (int16_t)((data[5] << 8) | data[4]);

    return HAL_OK;
}

static HAL_StatusTypeDef Sensor_CollectData(SensorData *data)
{
    if (data == NULL)
    {
        return HAL_ERROR;
    }

    /* Read accelerometer X, Y, Z */
    if (LSM9DS1_ReadXYZ(LSM9DS1_OUT_X_L_XL,
                        data->accel_raw) != HAL_OK)
    {
        return HAL_ERROR;
    }

    /* Read gyroscope X, Y, Z */
    if (LSM9DS1_ReadXYZ(LSM9DS1_OUT_X_L_G,
                        data->gyro_raw) != HAL_OK)
    {
        return HAL_ERROR;
    }

    /*
     * Accelerometer configured at ±2 g:
     * sensitivity = 0.061 mg/digit
     */
    for (int i = 0; i < 3; i++)
    {
        data->accel_mg[i] =
            (float)data->accel_raw[i] * 0.061f;
    }

    /*
     * Gyroscope configured at ±245 dps:
     * sensitivity = 0.00875 dps/digit
     */
    for (int i = 0; i < 3; i++)
    {
        data->gyro_dps[i] =
            (float)data->gyro_raw[i] * 0.00875f;
    }

    /* Record the time of this sample */
    data->timestamp_ms = HAL_GetTick();

    return HAL_OK;
}

/* Configure accelerometer and gyroscope */
static HAL_StatusTypeDef LSM9DS1_Init(void)
{
    uint8_t id = 0;

    if (LSM9DS1_ReadReg(LSM9DS1_WHO_AM_I, &id) != HAL_OK)
        return HAL_ERROR;

    /* LSM9DS1 accelerometer/gyro expected ID */
    if (id != 0x68)
        return HAL_ERROR;

    /* Gyroscope: 119 Hz, ±245 dps */
    if (LSM9DS1_WriteReg(LSM9DS1_CTRL_REG1_G, 0x60) != HAL_OK)
        return HAL_ERROR;

    /* Enable gyroscope X, Y, Z */
    if (LSM9DS1_WriteReg(LSM9DS1_CTRL_REG4, 0x38) != HAL_OK)
        return HAL_ERROR;

    /* Enable accelerometer X, Y, Z */
    if (LSM9DS1_WriteReg(LSM9DS1_CTRL_REG5_XL, 0x38) != HAL_OK)
        return HAL_ERROR;

    /* Accelerometer: 119 Hz, ±2 g */
    if (LSM9DS1_WriteReg(LSM9DS1_CTRL_REG6_XL, 0x60) != HAL_OK)
        return HAL_ERROR;

    HAL_Delay(100);

    return HAL_OK;
}

void LCD_DisplayMQTTStatus(void)
{
    static int last_status = -1;
    int status = (int)mqtt_app_status;

    // Update the LCD only when the MQTT status changes
    if (status == last_status)
    {
        return;
    }

    last_status = status;

    LCD_Command(0x01);   // Clear display

    LCD_Command(0x80);   // First row
    LCD_Print("MQTT STATUS");

    LCD_Command(0xC0);   // Second row

    switch (status)
    {
        case MQTT_APP_WAIT_IP:
            LCD_Print("WAITING FOR IP");
            break;

        case MQTT_APP_DNS_PENDING:
            LCD_Print("DNS LOOKUP");
            break;

        case MQTT_APP_CONNECTING:
            LCD_Print("CONNECTING");
            break;

        case MQTT_APP_CONNECTED:
            LCD_Print("CONNECTED OK");
            break;

        case MQTT_APP_ERROR:
            LCD_Print("MQTT ERROR");
            break;

        default:
            LCD_Print("UNKNOWN STATUS");
            break;
    }
}


/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_I2C1_Init();
  MX_USB_HOST_Init();
  MX_LWIP_Init();
  MX_DAC_Init();
  MX_TIM6_Init();
  /* USER CODE BEGIN 2 */
  MQTT_App_Init();
  /* Initialize microsecond timing */
  Servo_DWT_Init();

  /* Keep servo signal LOW before starting */
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_1, GPIO_PIN_RESET);


  HAL_Delay(1000);

  /* Make sure accelerometer is not selected */
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3, GPIO_PIN_SET);
  HAL_Delay(10);

  /* Initialize LCD */
  LCD_Init();

  HAL_Delay(1000);
  HCSR04_Init();

  LCD_Command(0x80);
  LCD_Print("Checking sensor");

  LCD_Command(0xC0);
  LCD_Print("Please wait...");


  if (LSM9DS1_Init() == HAL_OK)
  {
      LCD_Command(0x01);

      LCD_Command(0x80);
      LCD_Print("LSM9DS1 Ready");

      LCD_Command(0xC0);
      LCD_Print("Reading sensor");

      HAL_Delay(1000);
  }
  else
  {
      LCD_Command(0x01);

      LCD_Command(0x80);
      LCD_Print("Sensor error");

      LCD_Command(0xC0);
      LCD_Print("Check I2C");

      while (1)
      {
          HAL_Delay(100);
      }
  }
  /* Trigger the first sample immediately */
  last_sensor_sample_tick =
      HAL_GetTick() - SENSOR_SAMPLE_INTERVAL_MS;

  /* Optional UART message - keep if you want */
//  HAL_UART_Transmit(
//      &huart2,
//      (uint8_t *)uart_message,
//      message_length,
//      100
//  );

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
      uint32_t current_tick = HAL_GetTick();

      /* Keep Ethernet, lwIP and MQTT running.
       * MQTT_App_Process() also keeps the cloud_rain_alert listener alive. */
      MX_LWIP_Process();

      MQTT_App_Process();

      /* Servo crash motion (one 20 ms frame at a time, non-blocking) */
      Servo_Update();

      /* Ethernet link state, twice a second */
      if ((netif_default != NULL) &&
          ((uint32_t)(current_tick - last_link_check_tick) >= 500U))
      {
          last_link_check_tick = current_tick;
          ethernet_link_check_state(netif_default);
      }

//      MX_USB_HOST_Process();
      uint8_t new_sensor_sample = 0U;

      /* Sensor sampling every 50 ms */
      if ((uint32_t)(current_tick - last_sensor_sample_tick)
          >= SENSOR_SAMPLE_INTERVAL_MS)
      {
          last_sensor_sample_tick = current_tick;

          if (Sensor_CollectData(&latest_sensor_data) == HAL_OK)
          {
              new_sensor_sample = 1U;

              /* Send live sensor data to local dashboard every 250 ms */
              if ((uint32_t)(current_tick - last_dashboard_tick)
                  >= DASHBOARD_TELEMETRY_INTERVAL_MS)
              {
                  last_dashboard_tick = current_tick;

                  Sensor_SendUDP(&latest_sensor_data);
              }
          }
      }

      /* Process crash detection, button and alert state */
      Crash_StateMachine_Process(new_sensor_sample);

      /* Stop audio after the complete clip has played */
      if (audio_finished)
      {
          Audio_Stop();
          audio_finished = 0U;
      }

      /* Update LCD according to current crash state.
       * The HD44780 driver needs about 4 ms per character, so the screen is
       * redrawn only when its content changes. */
      if (crash_state != STATE_CRASH_CONFIRMED)
      {
          lcd_confirmed_drawn = 0U;
      }

      if (crash_state == STATE_DRIVER_ALERT)
      {
          last_rain_shown = 0xFFU;    /* redraw the idle screen afterwards */

          uint32_t elapsed =
              HAL_GetTick() - crash_alert_start_tick;

          uint32_t remaining = 0U;

          if (elapsed < DRIVER_RESPONSE_TIMEOUT_MS)
          {
              remaining =
                  (DRIVER_RESPONSE_TIMEOUT_MS - elapsed + 999U) / 1000U;
          }

          /* Redraw only when the displayed second changes */
          if (remaining != last_lcd_countdown_second)
          {
              last_lcd_countdown_second = remaining;

              char line[17];

              LCD_Command(0x80);
              LCD_Print("POTENTIAL CRASH ");

              LCD_Command(0xC0);

              snprintf(line, sizeof(line), "Wait: %2lu sec   ",
                       (unsigned long)remaining);

              LCD_Print(line);
          }
      }
      else if (crash_state == STATE_CRASH_CONFIRMED)
      {
          last_rain_shown = 0xFFU;

          if (!lcd_confirmed_drawn)
          {
              lcd_confirmed_drawn = 1U;

              LCD_Command(0x80);
              LCD_Print("CRASH CONFIRMED ");

              LCD_Command(0xC0);
              LCD_Print("Sending MQTT... ");
          }
      }
      else if (crash_state == STATE_MONITORING)
      {
          /* Idle screen: show the cloud_rain_alert shared attribute.
           * TODO: start/stop the TinyRad distance measurement here when
           * rain_alert changes (the TinyRad driver is not part of this file). */
          uint8_t rain_alert = MQTT_App_GetRainAlert();

          if (rain_alert != last_rain_shown)
          {
              last_rain_shown = rain_alert;

              LCD_Command(0x80);
              LCD_Print(rain_alert ? "RAIN ALERT: ON  "
                                   : "RAIN ALERT: OFF ");

              LCD_Command(0xC0);
              LCD_Print("Monitoring...   ");
          }
      }
  }
    /* USER CODE END WHILE */
    MX_USB_HOST_Process();

    /* USER CODE BEGIN 3 */
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief DAC Initialization Function
  * @param None
  * @retval None
  */
static void MX_DAC_Init(void)
{

  /* USER CODE BEGIN DAC_Init 0 */

  /* USER CODE END DAC_Init 0 */

  DAC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN DAC_Init 1 */

  /* USER CODE END DAC_Init 1 */

  /** DAC Initialization
  */
  hdac.Instance = DAC;
  if (HAL_DAC_Init(&hdac) != HAL_OK)
  {
    Error_Handler();
  }

  /** DAC channel OUT1 config
  */
  sConfig.DAC_Trigger = DAC_TRIGGER_T6_TRGO;
  sConfig.DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
  if (HAL_DAC_ConfigChannel(&hdac, &sConfig, DAC_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN DAC_Init 2 */

  /* USER CODE END DAC_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 41;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 124;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream5_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, CS_I2C_SPI_Pin|GPIO_PIN_4|GPIO_PIN_7|GPIO_PIN_10
                          |GPIO_PIN_11|GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_14
                          |GPIO_PIN_15, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(OTG_FS_PowerSwitchOn_GPIO_Port, OTG_FS_PowerSwitchOn_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_8|LD4_Pin|LD3_Pin|LD5_Pin
                          |LD6_Pin|GPIO_PIN_1|Audio_RST_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);

  /*Configure GPIO pin : PE2 */
  GPIO_InitStruct.Pin = GPIO_PIN_2;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : CS_I2C_SPI_Pin PE4 PE7 PE10
                           PE11 PE12 PE13 PE14
                           PE15 */
  GPIO_InitStruct.Pin = CS_I2C_SPI_Pin|GPIO_PIN_4|GPIO_PIN_7|GPIO_PIN_10
                          |GPIO_PIN_11|GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_14
                          |GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pin : OTG_FS_PowerSwitchOn_Pin */
  GPIO_InitStruct.Pin = OTG_FS_PowerSwitchOn_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(OTG_FS_PowerSwitchOn_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : PDM_OUT_Pin */
  GPIO_InitStruct.Pin = PDM_OUT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF5_SPI2;
  HAL_GPIO_Init(PDM_OUT_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_EVT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : SPI1_SCK_Pin SPI1_MISO_Pin */
  GPIO_InitStruct.Pin = SPI1_SCK_Pin|SPI1_MISO_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF5_SPI1;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : BOOT1_Pin PB8 */
  GPIO_InitStruct.Pin = BOOT1_Pin|GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : CLK_IN_Pin */
  GPIO_InitStruct.Pin = CLK_IN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF5_SPI2;
  HAL_GPIO_Init(CLK_IN_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : PD8 LD4_Pin LD3_Pin LD5_Pin
                           LD6_Pin PD1 Audio_RST_Pin */
  GPIO_InitStruct.Pin = GPIO_PIN_8|LD4_Pin|LD3_Pin|LD5_Pin
                          |LD6_Pin|GPIO_PIN_1|Audio_RST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pins : PD9 OTG_FS_OverCurrent_Pin */
  GPIO_InitStruct.Pin = GPIO_PIN_9|OTG_FS_OverCurrent_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pins : I2S3_MCK_Pin I2S3_SCK_Pin I2S3_SD_Pin */
  GPIO_InitStruct.Pin = I2S3_MCK_Pin|I2S3_SCK_Pin|I2S3_SD_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF6_SPI3;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : PC11 */
  GPIO_InitStruct.Pin = GPIO_PIN_11;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : PB7 */
  GPIO_InitStruct.Pin = GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : MEMS_INT2_Pin */
  GPIO_InitStruct.Pin = MEMS_INT2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_EVT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(MEMS_INT2_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* SWT1 - PC11 */
  GPIO_InitStruct.Pin = GPIO_PIN_11;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */ m
