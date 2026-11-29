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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
// main.h or top of main.c

#define TRIG_PIN GPIO_PIN_0
#define TRIG_PORT GPIOA
#define ECHO_PIN GPIO_PIN_8
#define ECHO_PORT GPIOA

//#define DHT11_PORT GPIOA
//#define DHT11_PIN  GPIO_PIN_1

#define RAIN_PIN GPIO_PIN_5
#define RAIN_PORT GPIOC

#define MCP_CS_PORT GPIOB
#define MCP_CS_PIN  GPIO_PIN_6

#define MCP_CMD_RESET       0xC0
#define MCP_CMD_WRITE       0x02
#define MCP_CMD_RTS_TX0     0x81

#define MCP_CANINTF     0x2C
#define MCP_RXB0SIDH    0x61
#define MCP_RXB0SIDL    0x62
#define MCP_RXB0DLC     0x65
#define MCP_RXB0D0      0x66

#define MCP_RX0IF       0x01

extern TIM_HandleTypeDef htim2;
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
SPI_HandleTypeDef hspi1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim3;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_SPI1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
typedef struct {
	uint16_t can_id;
	uint8_t dlc;
	uint8_t payload[8];
} CAN_Frame;

CAN_Frame Frame1;
CAN_Frame Frame2;

void delay (uint16_t time)
{
	__HAL_TIM_SET_COUNTER(&htim1, 0);
	while (__HAL_TIM_GET_COUNTER (&htim1) < time);
}

int __io_putchar(int ch)
{
	HAL_UART_Transmit(&huart2,(uint8_t*)&ch,1,100);
	return ch;
}

uint32_t IC_Val1 = 0;
uint32_t IC_Val2 = 0;
uint32_t Difference = 0;
uint8_t Is_First_Captured = 0;
volatile uint16_t Distance = 0;
uint8_t Rain = 0;
volatile uint8_t r2_value = 0;
uint32_t pwm_value = 0;
uint8_t r2_command = 0;
uint32_t last_r2_tick = 0;

void delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * (HAL_RCC_GetHCLKFreq() / 1000000U);

    while ((DWT->CYCCNT - start) < ticks);
}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
	if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1)  // if the interrupt source is channel1
	{
		if (Is_First_Captured==0) // if the first value is not captured
		{
			IC_Val1 = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1); // read the first value
			Is_First_Captured = 1;  // set the first captured as true
			// Now change the polarity to falling edge
			__HAL_TIM_SET_CAPTUREPOLARITY(htim, TIM_CHANNEL_1, TIM_INPUTCHANNELPOLARITY_FALLING);
		}

		else if (Is_First_Captured==1)   // if the first is already captured
		{
			IC_Val2 = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);  // read second value
			__HAL_TIM_SET_COUNTER(htim, 0);  // reset the counter

			if (IC_Val2 > IC_Val1)
			{
				Difference = IC_Val2-IC_Val1;
			}

			else if (IC_Val1 > IC_Val2)
			{
				Difference = (0xffff - IC_Val1) + IC_Val2;
			}

			Distance = Difference * .034/2;
			Is_First_Captured = 0; // set it back to false

			// set polarity to rising edge
			__HAL_TIM_SET_CAPTUREPOLARITY(htim, TIM_CHANNEL_1, TIM_INPUTCHANNELPOLARITY_RISING); 
		}
	}
}

uint8_t Rain_Read (void)
{
	return HAL_GPIO_ReadPin(RAIN_PORT, RAIN_PIN);
}

void HCSR04_Read(void)
{
    Is_First_Captured = 0;

    __HAL_TIM_SET_CAPTUREPOLARITY(
        &htim1,
        TIM_CHANNEL_1,
        TIM_INPUTCHANNELPOLARITY_RISING
    );

    HAL_GPIO_WritePin(TRIG_PORT, TRIG_PIN, GPIO_PIN_SET);

    delay(10);

    HAL_GPIO_WritePin(TRIG_PORT, TRIG_PIN, GPIO_PIN_RESET);
}

void MCP_CS_LOW(void)
{
    HAL_GPIO_WritePin(MCP_CS_PORT, MCP_CS_PIN, GPIO_PIN_RESET);
}

void MCP_CS_HIGH(void)
{
    HAL_GPIO_WritePin(MCP_CS_PORT, MCP_CS_PIN, GPIO_PIN_SET);
}

void MCP_Write(uint8_t addr, uint8_t data)
{
    uint8_t buf[3] = {MCP_CMD_WRITE, addr, data};

    MCP_CS_LOW();
    HAL_SPI_Transmit(&hspi1, buf, 3, HAL_MAX_DELAY);
    MCP_CS_HIGH();
}

void MCP2515_Reset(void)
{
    uint8_t cmd = MCP_CMD_RESET;

    MCP_CS_LOW();
    HAL_SPI_Transmit(&hspi1, &cmd, 1, HAL_MAX_DELAY);
    MCP_CS_HIGH();

    HAL_Delay(10);
}


void MCP2515_SendFrame(CAN_Frame *frame)
{
	uint8_t buf[14];

	    // MCP2515 WRITE command
	    buf[0] = 0x02;       // WRITE
	    buf[1] = 0x31;       // TXB0SIDH (start address)

	    // Standard ID (11-bit)
	    buf[2] = (frame->can_id >> 3) & 0xFF;   // SIDH
	    buf[3] = (frame->can_id << 5) & 0xE0;   // SIDL
	    buf[4] = 0x00;                          // EID8
	    buf[5] = 0x00;                          // EID0

	    // DLC
	    buf[6] = frame->dlc & 0x0F;

	    // Data
	    for (int i = 0; i < frame->dlc; i++)
	    {
	        buf[7 + i] = frame->payload[i];
	    }

	    uint8_t len = 7 + frame->dlc;

	    __disable_irq();

	    MCP_CS_LOW();
	    for (volatile int i = 0; i < 20; i++); // small setup delay

	    HAL_SPI_Transmit(&hspi1, buf, len, HAL_MAX_DELAY);

	    for (volatile int i = 0; i < 20; i++); // hold delay
	    MCP_CS_HIGH();

	    __enable_irq();

	    // ===== REQUEST TO SEND =====
	    uint8_t rts = 0x81; // RTS TXB0

	    __disable_irq();

	    MCP_CS_LOW();
	    for (volatile int i = 0; i < 20; i++);

	    HAL_SPI_Transmit(&hspi1, &rts, 1, HAL_MAX_DELAY);

	    for (volatile int i = 0; i < 20; i++);
	    MCP_CS_HIGH();

	    __enable_irq();
}

uint8_t MCP_Read(uint8_t addr)
{
    uint8_t cmd[2] = {0x03, addr};
    uint8_t data = 0x00;

    MCP_CS_LOW();

    HAL_SPI_Transmit(
        &hspi1,
        cmd,
        2,
        100
    );

    HAL_SPI_Receive(
        &hspi1,
        &data,
        1,
        100
    );

    MCP_CS_HIGH();

    return data;
}

void MCP_Read_R2(void)
{
    uint8_t canintf = MCP_Read(MCP_CANINTF);

//    printf("CANINTF: 0x%02X\r\n", canintf);

    if (!(canintf & MCP_RX0IF))
    {
        return;
    }

    uint8_t sidh = MCP_Read(MCP_RXB0SIDH);
    uint8_t sidl = MCP_Read(MCP_RXB0SIDL);
    uint8_t dlc  = MCP_Read(MCP_RXB0DLC);

    uint16_t can_id =
        ((uint16_t)sidh << 3) | (sidl >> 5);

    printf("SIDH: %02X, SIDL: %02X\r\n", sidh, sidl);
    printf("CAN ID: 0x%03X, DLC: %d\r\n",
           can_id, dlc & 0x0F);

    if (can_id == 0x200 && (dlc & 0x0F) >= 2)
    {
        r2_value = MCP_Read(MCP_RXB0D0);
        uint8_t pressed  = MCP_Read(MCP_RXB0D0 + 1);

        r2_command = pressed ? r2_value : 0;
        last_r2_tick = HAL_GetTick();

        printf("R2: %d, Pressed: %d\r\n",
               r2_value, pressed);
    }

    uint8_t cmd[3] = {
        0x05,
        MCP_CANINTF,
        MCP_RX0IF
    };

    uint8_t data = 0x00;

    MCP_CS_LOW();
    HAL_SPI_Transmit(&hspi1, cmd, 3, 100);
    HAL_SPI_Transmit(&hspi1, &data, 1, 100);
    MCP_CS_HIGH();
}

void MCP2515_Init(void)
{
    MCP2515_Reset();
    MCP_Write(0x0F, 0x80); // CANCTRL = CONFIG mode
    HAL_Delay(10);
    MCP_Write(0x2A, 0x00); // CNF1
    MCP_Write(0x29, 0x91); // CNF2
    MCP_Write(0x28, 0x01); // CNF3
    MCP_Write(0x60, 0x60); // receive all incoming CAN msg
    // normal mode
    MCP_Write(0x0F, 0x00); // CANCTRL
}


#define MOTOR_PWM_TIMER  (&htim3)
#define MOTOR_PWM_CHANNEL TIM_CHANNEL_2

#define MOTOR_PWM_MAX 999U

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

  MX_SPI1_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 500);
  MX_USART2_UART_Init();

  /* USER CODE BEGIN 2 */
//  HAL_TIM_Base_Start(&htim1);
  HAL_TIM_IC_Start_IT(&htim1, TIM_CHANNEL_1);
//  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
  MCP2515_Init();

//  MCP2515_Reset();
  HAL_Delay(10);

  printf("\r\n--- RESET CHECK ---\r\n");

  for (int i = 0; i < 100; i++)
  {

	  if (MCP_Read(0x2C) & 0x01)
	        break;

	    HAL_Delay(1);

  }

  // Clear RX0 interrupt flag
  MCP_Write(0x2C, 0x00);

  // Clear RX0 overflow flag
  MCP_Write(0x2D, 0x00);

  // Request Normal Mode
  MCP_Write(0x0F, 0x00);

  HAL_Delay(10);

  printf("CANCTRL: %02X\r\n", MCP_Read(0x0F));
  printf("CANSTAT: %02X\r\n", MCP_Read(0x0E));
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  while (1)
  {

    /* USER CODE END WHILE */

	  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_9, 1);
	  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_8, 0);


		  Rain = !(Rain_Read());
//
		  Frame1.can_id = 0x401;
		  Frame1.dlc = 1;
		  Frame1.payload[0] = Rain;

		  MCP2515_SendFrame(&Frame1);

//		  uint32_t now = HAL_GetTick();
		  MCP_Read_R2();

	  // Convert R2: 0-255 to PWM: 0-999
		      uint32_t pwm_value =
		          ((uint32_t)r2_value * MOTOR_PWM_MAX) / 255U;

		      __HAL_TIM_SET_COMPARE(
		          MOTOR_PWM_TIMER,
		          MOTOR_PWM_CHANNEL,
		          pwm_value
		      );

		  HAL_Delay(100); 

		  HCSR04_Read(); 

		  Frame2.can_id = 0x101;
		  Frame2.dlc = 2;
		  Frame2.payload [0]= (Distance >> 8) & 0xFF;
		  Frame2.payload [1]= (Distance & 0xFF);
		  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET); //CS Pin

		  printf("Distance: %lu\n\r", Distance);
	  	  MCP_Write(Frame2.payload, Distance);

		  MCP2515_SendFrame(&Frame2);

		  HAL_Delay(100);

		  uint8_t tx = 0xA5;
		  uint8_t rx = 0x00;

		  HAL_SPI_TransmitReceive(&hspi1, &tx, &rx, 1, 100);
//
////--------------debug only------------------------------------
//	  	  printf("TX: %02X RX: %02X\r\n", tx, rx);
//	  	  printf("CR1: %04X\r\n", SPI1->CR1);
//	  	  printf("SR : %04X\r\n", SPI1->SR);
//
//		  printf("CANSTAT : %02X\n\r", MCP_Read(0x0E));
//		  printf("TXB0CTRL: %02X\n\r", MCP_Read(0x30));
//		  printf("EFLG    : %02X\n\r", MCP_Read(0x2D));
//		  printf("TEC     : %02X\n\r", MCP_Read(0x1C));
//		  printf("CNF1: %02X\r\n", MCP_Read(0x2A));
//		  printf("CNF2: %02X\r\n", MCP_Read(0x29));
//		  printf("CNF3: %02X\r\n", MCP_Read(0x28));


    /* USER CODE BEGIN 3 */
  }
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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  __HAL_RCC_SPI1_CLK_ENABLE();
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_256;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_IC_InitTypeDef sConfigIC = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 16-1;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65535;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_IC_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 0;
  if (HAL_TIM_IC_ConfigChannel(&htim1, &sConfigIC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */

}
static void MX_TIM3_Init(void)
{
    TIM_OC_InitTypeDef sConfigOC = {0};

    __HAL_RCC_TIM3_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    // PC7 = TIM3_CH2, AF2
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    GPIO_InitStruct.Pin = GPIO_PIN_7;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF2_TIM3;

    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    // TIM3 configuration
    htim3.Instance = TIM3;
    htim3.Init.Prescaler = 15;
    htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim3.Init.Period = 999;
    htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
    {
        Error_Handler();
    }

    // PWM Channel 2
    sConfigOC.OCMode = TIM_OCMODE_PWM1;
    sConfigOC.Pulse = 0;
    sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;

    if (HAL_TIM_PWM_ConfigChannel(
            &htim3,
            &sConfigOC,
            TIM_CHANNEL_2) != HAL_OK)
    {
        Error_Handler();
    }
}
/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStruct = {0};

	  __HAL_RCC_GPIOA_CLK_ENABLE();
	  __HAL_RCC_GPIOB_CLK_ENABLE();
	  __HAL_RCC_GPIOC_CLK_ENABLE();

	  /* ===================== OUTPUT DEFAULT ===================== */
	  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, GPIO_PIN_RESET);
	  HAL_GPIO_WritePin(MCP_CS_PORT, MCP_CS_PIN, GPIO_PIN_SET);
	  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_9, GPIO_PIN_RESET);

	  /* ===================== MCP2515 CS ===================== */
	  GPIO_InitStruct.Pin = MCP_CS_PIN;
	  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	  GPIO_InitStruct.Pull = GPIO_NOPULL;
	  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
	  HAL_GPIO_Init(MCP_CS_PORT, &GPIO_InitStruct);

	  /* ===================== HC-SR04 ===================== */
	  GPIO_InitStruct.Pin = GPIO_PIN_0;
	  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	  GPIO_InitStruct.Pull = GPIO_NOPULL;
	  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

	  GPIO_InitStruct.Pin = ECHO_PIN;
	  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
	  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
	  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	  GPIO_InitStruct.Alternate = GPIO_AF1_TIM1;
	  HAL_GPIO_Init(ECHO_PORT, &GPIO_InitStruct);

	  /* ===================== LED ===================== */
	  GPIO_InitStruct.Pin = GPIO_PIN_9 | GPIO_PIN_8;
	  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
	  GPIO_InitStruct.Pull = GPIO_NOPULL;
	  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

	  /* ===================== Rain Sensor ===================== */
	  	  GPIO_InitStruct.Pin = RAIN_PIN;
	  	  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
	  	  GPIO_InitStruct.Pull = GPIO_NOPULL;
//	  	  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	  	  HAL_GPIO_Init(RAIN_PORT, &GPIO_InitStruct);

	  /* ===================== SPI1 PINS ===================== */
	  // PA5 = SCK
	  // PA6 = MISO
	  // PA7 = MOSI
	  GPIO_InitStruct.Pin = GPIO_PIN_5 | GPIO_PIN_6| GPIO_PIN_7;
	  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
	  GPIO_InitStruct.Pull = GPIO_NOPULL;
	  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
	  GPIO_InitStruct.Alternate = GPIO_AF5_SPI1;
	  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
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
#endif /* USE_FULL_ASSERT */

