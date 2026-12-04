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
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define NUM_BOIDS       40
#define WIDTH           800.0f
#define HEIGHT          600.0f
#define WIN_SCORE       40
#define MAX_HOLD_FRAMES 150     // ~3.0 s max continuous hold (at ~50 FPS)
#define COOLDOWN_FRAMES 100     // ~2.0 s overheat cooldown penalty
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef huart3;

/* USER CODE BEGIN PV */
typedef struct {
    float x, y;
    float vx, vy;
} Boid;

Boid boids[NUM_BOIDS];
uint8_t  laser_active[4];     // 1 = active pull, 0 = off/overheated
uint16_t hold_timer[4];       // how long each sensor has been held
uint16_t cooldown_timer[4];   // overheat lockout time per sensor
uint32_t score_p1 = 0;
uint32_t score_p2 = 0;
uint8_t  winner = 0;          // 0 = playing, 1 = P1 wins, 2 = P2 wins
char     tx_buf[1200];

// 4-Corner Sensor Coordinates:
// [0]=Top-Left (PA3), [1]=Bot-Left (PA4), [2]=Top-Right (PA5), [3]=Bot-Right (PA6)
const float sensor_x[4] = { 30.0f,  30.0f,  770.0f, 770.0f };
const float sensor_y[4] = { 120.0f, 480.0f, 120.0f, 480.0f };
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART3_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

void Init_Boids(void)
{
    score_p1 = 0;
    score_p2 = 0;
    winner = 0;
    for (int s = 0; s < 4; s++) {
        hold_timer[s] = 0;
        cooldown_timer[s] = 0;
        laser_active[s] = 0;
    }
    for (int i = 0; i < NUM_BOIDS; i++) {
        boids[i].x  = (WIDTH  / 2.0f) + ((rand() % 120) - 60);
        boids[i].y  = (HEIGHT / 2.0f) + ((rand() % 200) - 100);
        boids[i].vx = ((rand() % 100) / 25.0f) - 2.0f;
        boids[i].vy = ((rand() % 100) / 25.0f) - 2.0f;
    }
}

void Read_Lasers(void)
{
    GPIO_PinState raw[4];
    // NOTE: GPIO_PIN_RESET = laser/torch triggers sensor.
    // Change the comparison below to GPIO_PIN_SET if a hand-shadow triggers it instead.
    raw[0] = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_3);
    raw[1] = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_4);
    raw[2] = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_5);
    raw[3] = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_6);

    for (int s = 0; s < 4; s++) {
        uint8_t triggered = (raw[s] == GPIO_PIN_RESET) ? 1 : 0;

        if (cooldown_timer[s] > 0) {
            // Sensor is overheated and locked out
            cooldown_timer[s]--;
            laser_active[s] = 0;
        } else if (triggered) {
            hold_timer[s]++;
            if (hold_timer[s] >= MAX_HOLD_FRAMES) {
                // Held too long -> overheat cooldown
                cooldown_timer[s] = COOLDOWN_FRAMES;
                hold_timer[s] = 0;
                laser_active[s] = 0;
            } else {
                laser_active[s] = 1;
            }
        } else {
            // Released -> recover heat quickly
            if (hold_timer[s] >= 2) hold_timer[s] -= 2;
            else hold_timer[s] = 0;
            laser_active[s] = 0;
        }
    }
}

void Update_Boids(void)
{
    if (winner != 0) return;   // Freeze game once someone reaches WIN_SCORE

    const float visual_range     = 55.0f;
    const float protected_range  = 18.0f;
    const float centering_factor = 0.004f;
    const float matching_factor  = 0.04f;
    const float avoid_factor     = 0.08f;
    const float max_speed = 5.5f;
    const float min_speed = 2.0f;

    for (int i = 0; i < NUM_BOIDS; i++) {
        float xpos_avg = 0, ypos_avg = 0, xvel_avg = 0, yvel_avg = 0;
        float close_dx = 0, close_dy = 0;
        int neighboring_boids = 0;

        for (int j = 0; j < NUM_BOIDS; j++) {
            if (i == j) continue;
            float dx = boids[i].x - boids[j].x;
            float dy = boids[i].y - boids[j].y;
            float dist_sq = dx * dx + dy * dy;

            if (dist_sq < protected_range * protected_range) {
                close_dx += dx;
                close_dy += dy;
            } else if (dist_sq < visual_range * visual_range) {
                xpos_avg += boids[j].x;
                ypos_avg += boids[j].y;
                xvel_avg += boids[j].vx;
                yvel_avg += boids[j].vy;
                neighboring_boids++;
            }
        }

        if (neighboring_boids > 0) {
            xpos_avg /= neighboring_boids;
            ypos_avg /= neighboring_boids;
            xvel_avg /= neighboring_boids;
            yvel_avg /= neighboring_boids;

            boids[i].vx += (xpos_avg - boids[i].x) * centering_factor
                         + (xvel_avg - boids[i].vx) * matching_factor;
            boids[i].vy += (ypos_avg - boids[i].y) * centering_factor
                         + (yvel_avg - boids[i].vy) * matching_factor;
        }

        boids[i].vx += close_dx * avoid_factor;
        boids[i].vy += close_dy * avoid_factor;

        // Global tug-of-war pull across the entire arena
        for (int s = 0; s < 4; s++) {
            if (laser_active[s]) {
                float lx = sensor_x[s] - boids[i].x;
                float ly = sensor_y[s] - boids[i].y;
                float dist = sqrtf(lx * lx + ly * ly) + 1.0f;
                boids[i].vx += (lx / dist) * 0.42f;
                boids[i].vy += (ly / dist) * 0.42f;
            }
        }

        // Soft screen boundary turn-around
        const float margin = 40.0f;
        const float turn   = 0.4f;
        if (boids[i].x < margin)          boids[i].vx += turn;
        if (boids[i].x > WIDTH  - margin) boids[i].vx -= turn;
        if (boids[i].y < margin)          boids[i].vy += turn;
        if (boids[i].y > HEIGHT - margin) boids[i].vy -= turn;

        float speed = sqrtf(boids[i].vx * boids[i].vx + boids[i].vy * boids[i].vy);
        if (speed > max_speed) {
            boids[i].vx = (boids[i].vx / speed) * max_speed;
            boids[i].vy = (boids[i].vy / speed) * max_speed;
        } else if (speed < min_speed && speed > 0.001f) {
            boids[i].vx = (boids[i].vx / speed) * min_speed;
            boids[i].vy = (boids[i].vy / speed) * min_speed;
        }

        boids[i].x += boids[i].vx;
        boids[i].y += boids[i].vy;

        // Goal zones (Left = Player 1, Right = Player 2). First to WIN_SCORE wins.
        if (hypotf(boids[i].x - 50.0f, boids[i].y - 300.0f) < 48.0f) {
            score_p1++;
            if (score_p1 >= WIN_SCORE) { winner = 1; return; }
            boids[i].x = WIDTH  / 2.0f;
            boids[i].y = HEIGHT / 2.0f;
        } else if (hypotf(boids[i].x - 750.0f, boids[i].y - 300.0f) < 48.0f) {
            score_p2++;
            if (score_p2 >= WIN_SCORE) { winner = 2; return; }
            boids[i].x = WIDTH  / 2.0f;
            boids[i].y = HEIGHT / 2.0f;
        }
    }
}

// Packs state into tx_buf and returns the number of bytes to send.
// Format: S,st0,st1,st2,st3,score1,score2,winner|x,y,vx*10,vy*10;...;\n
// Sensor state: 0 = idle, 1 = active, 2 = overheated/cooldown
static int Build_Packet(void)
{
    uint8_t s_state[4];
    for (int s = 0; s < 4; s++) {
        if (cooldown_timer[s] > 0) s_state[s] = 2;
        else s_state[s] = laser_active[s];
    }

    int offset = snprintf(tx_buf, sizeof(tx_buf), "S,%u,%u,%u,%u,%lu,%lu,%u|",
                          s_state[0], s_state[1], s_state[2], s_state[3],
                          (unsigned long)score_p1, (unsigned long)score_p2,
                          winner);

    for (int i = 0; i < NUM_BOIDS; i++) {
        // Stop if the buffer is nearly full (leave room for '\n')
        if (offset < 0 || (size_t)offset >= sizeof(tx_buf) - 32) break;

        offset += snprintf(tx_buf + offset, sizeof(tx_buf) - offset, "%d,%d,%d,%d;",
                           (int)boids[i].x, (int)boids[i].y,
                           (int)(boids[i].vx * 10), (int)(boids[i].vy * 10));
    }

    if (offset < 0) offset = 0;
    if ((size_t)offset > sizeof(tx_buf) - 1) offset = sizeof(tx_buf) - 1;
    tx_buf[offset++] = '\n';
    return offset;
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
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */
  Init_Boids();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    Read_Lasers();
    Update_Boids();

    int len = Build_Packet();
    // ~600 bytes at 115200 baud takes ~52 ms, so 50 ms would truncate packets
    HAL_UART_Transmit(&huart3, (uint8_t *)tx_buf, (uint16_t)len, 100);

    HAL_Delay(20);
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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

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
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, LD1_Pin|LD3_Pin|LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(USB_PowerSwitchOn_GPIO_Port, USB_PowerSwitchOn_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : USER_Btn_Pin */
  GPIO_InitStruct.Pin = USER_Btn_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USER_Btn_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : PA3 PA4 PA5 PA6 */
  GPIO_InitStruct.Pin = GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5|GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : LD1_Pin LD3_Pin LD2_Pin */
  GPIO_InitStruct.Pin = LD1_Pin|LD3_Pin|LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : USB_PowerSwitchOn_Pin */
  GPIO_InitStruct.Pin = USB_PowerSwitchOn_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(USB_PowerSwitchOn_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : USB_OverCurrent_Pin */
  GPIO_InitStruct.Pin = USB_OverCurrent_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USB_OverCurrent_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : USB_SOF_Pin USB_ID_Pin USB_DM_Pin USB_DP_Pin */
  GPIO_InitStruct.Pin = USB_SOF_Pin|USB_ID_Pin|USB_DM_Pin|USB_DP_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF10_OTG_FS;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : USB_VBUS_Pin */
  GPIO_InitStruct.Pin = USB_VBUS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USB_VBUS_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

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
#endif /* USE_FULL_ASSERT */
