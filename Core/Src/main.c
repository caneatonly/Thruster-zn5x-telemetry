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
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <inttypes.h>
#include "zn5x.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
// PWM脉宽定义 (单位: 计数值, 对应μs)
#define PWM_MIN         1000    // 1ms - 反转最大
#define PWM_STOP        1500    // 1.5ms - 停止
#define PWM_MAX         2000    // 2ms - 正转最大

// 串口缓冲区大小
#define RX_BUFFER_SIZE  32
#define TX_BUFFER_SIZE  96

// 上报周期 (ms)
#define REPORT_INTERVAL 200

// Temporary debug: forward USART2 raw bytes to USART1.
#define USART2_PASSTHROUGH_DEBUG 0
#define USART2_DEBUG_BUF_SIZE    128

// 1: USART1 only outputs raw USART2 passthrough bytes.
#define PURE_USART2_OUTPUT       0
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
volatile uint16_t current_pulse = PWM_STOP;  // 当前PWM脉宽
uint8_t rx_buffer[RX_BUFFER_SIZE];           // 串口接收缓冲
uint8_t uart1_rx_data;                       // USART1 single-byte RX
uint8_t uart2_rx_data;                       // USART2 single-byte RX
uint8_t rx_index = 0;                        // command RX index
uint32_t last_report_time = 0;               // 上次上报时间
volatile uint8_t cmd_ready = 0;              // 命令就绪标志 (在主循环处理)
char cmd_buffer[RX_BUFFER_SIZE];             // 完整命令缓存 (以\0结尾)
#if USART2_PASSTHROUGH_DEBUG
volatile uint8_t usart2_dbg_buf[USART2_DEBUG_BUF_SIZE];
volatile uint16_t usart2_dbg_head = 0;
volatile uint16_t usart2_dbg_tail = 0;
volatile uint32_t usart2_dbg_drop_cnt = 0;
#endif
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void ESC_Init(void);
void Set_Motor_Pulse(uint16_t pulse);
void Parse_Command(char* cmd);
void Report_Status(void);
void Process_Pending_Command(void);
void Flush_USART2_Debug_Passthrough(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/**
  * @brief  电调初始化
  * @note   按照电调协议进行油门校准
  */
void ESC_Init(void)
{
    // 1. 启动PWM输出
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
    
    // 2. 发送最高转速信号 (2ms) - 等待哔声
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, PWM_MAX);
    HAL_Delay(1000);
    
    // 3. 发送停止信号 (1.5ms) - 等待哔声
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, PWM_STOP);
    HAL_Delay(1000);
    
    // 初始化完成，电调就绪
    current_pulse = PWM_STOP;
}

/**
  * @brief  设置电机PWM脉宽
  * @param  pulse: 脉宽值 (1000-2000)
  */
void Set_Motor_Pulse(uint16_t pulse)
{
    // 限幅保护
    if (pulse < PWM_MIN) pulse = PWM_MIN;
    if (pulse > PWM_MAX) pulse = PWM_MAX;
    
    current_pulse = pulse;
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, pulse);
}

/**
  * @brief  解析串口命令
  * @param  cmd: 命令字符串 (格式: "PWM:1500")
  */
void Parse_Command(char* cmd)
{
  if (cmd == NULL)
    return;

  while (*cmd == ' ' || *cmd == '\t')
    cmd++;

  if (strncmp(cmd, "PWM:", 4) == 0)
  {
    char* value_str = cmd + 4;
    char* endptr = NULL;
    long value = strtol(value_str, &endptr, 10);

    if (endptr == value_str)
    {
#if !PURE_USART2_OUTPUT
      const char* err = "ERR,BAD_CMD\r\n";
      HAL_UART_Transmit(&huart1, (uint8_t*)err, (uint16_t)strlen(err), 100);
#endif
      return;
    }

    while (*endptr == ' ' || *endptr == '\t')
      endptr++;

    if (*endptr != '\0')
    {
#if !PURE_USART2_OUTPUT
      const char* err = "ERR,BAD_CMD\r\n";
      HAL_UART_Transmit(&huart1, (uint8_t*)err, (uint16_t)strlen(err), 100);
#endif
      return;
    }

    Set_Motor_Pulse((uint16_t)value);

    // 回显确认
#if !PURE_USART2_OUTPUT
    char tx_buf[TX_BUFFER_SIZE];
    int len = snprintf(tx_buf, TX_BUFFER_SIZE, "OK,PULSE:%u\r\n", current_pulse);
    if (len < 0)
      return;
    if (len >= TX_BUFFER_SIZE)
      len = TX_BUFFER_SIZE - 1;
    HAL_UART_Transmit(&huart1, (uint8_t*)tx_buf, (uint16_t)len, 100);
#endif
  }
  else
  {
#if !PURE_USART2_OUTPUT
    const char* err = "ERR,UNKNOWN_CMD\r\n";
    HAL_UART_Transmit(&huart1, (uint8_t*)err, (uint16_t)strlen(err), 100);
#endif
  }
}

/**
  * @brief  上报当前状态 (时间戳 + PWM脉宽)
  */
void Report_Status(void)
{
#if PURE_USART2_OUTPUT
    return;
#else
    char tx_buffer[TX_BUFFER_SIZE];
    char thrust_buffer[24];
    uint32_t timestamp = HAL_GetTick();
    ZN5X_Sample sample;
    int len;

    if (zn5x_get_latest(&sample) && zn5x_format_net(&sample, thrust_buffer, sizeof(thrust_buffer)))
    {
      len = snprintf(tx_buffer, TX_BUFFER_SIZE,
               "TIME=%" PRIu32 ",PULSE=%" PRIu16 ",THRUST=%s\r\n",
               timestamp, current_pulse, thrust_buffer);
    }
    else
    {
      len = snprintf(tx_buffer, TX_BUFFER_SIZE,
               "TIME=%" PRIu32 ",PULSE=%" PRIu16 ",THRUST=NA\r\n",
               timestamp, current_pulse);
    }
    if (len < 0)
      return;
    if (len >= TX_BUFFER_SIZE)
      len = TX_BUFFER_SIZE - 1;
    HAL_UART_Transmit(&huart1, (uint8_t*)tx_buffer, (uint16_t)len, 100);
#endif
}

  /**
    * @brief  在主循环中处理待解析的串口命令 (避免在中断中阻塞发送)
    */
  void Process_Pending_Command(void)
  {
    if (!cmd_ready)
      return;

    char local_cmd[RX_BUFFER_SIZE];

    __disable_irq();
    strncpy(local_cmd, cmd_buffer, RX_BUFFER_SIZE);
    cmd_ready = 0;
    __enable_irq();

    local_cmd[RX_BUFFER_SIZE - 1] = '\0';
    Parse_Command(local_cmd);
  }

void Flush_USART2_Debug_Passthrough(void)
{
#if USART2_PASSTHROUGH_DEBUG
  while (usart2_dbg_tail != usart2_dbg_head)
  {
    uint8_t b;

    __disable_irq();
    b = usart2_dbg_buf[usart2_dbg_tail];
    usart2_dbg_tail = (uint16_t)((usart2_dbg_tail + 1U) % USART2_DEBUG_BUF_SIZE);
    __enable_irq();

    HAL_UART_Transmit(&huart1, &b, 1U, 10U);
  }
#endif
}

/**
  * @brief  串口接收完成回调函数
  */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        if (uart1_rx_data == '\n' || uart1_rx_data == '\r')
        {
            if (rx_index > 0)
            {
        // 收到完整命令：只缓存，留到主循环解析
        if (!cmd_ready)
        {
          rx_buffer[rx_index] = '\0';
          strncpy(cmd_buffer, (char*)rx_buffer, RX_BUFFER_SIZE);
          cmd_buffer[RX_BUFFER_SIZE - 1] = '\0';
          cmd_ready = 1;
        }
                rx_index = 0;
            }
        }
        else if (rx_index < RX_BUFFER_SIZE - 1)
        {
            rx_buffer[rx_index++] = uart1_rx_data;
        }
        
        // 继续接收下一个字节
        HAL_UART_Receive_IT(&huart1, &uart1_rx_data, 1);
    }
    else if (huart->Instance == USART2)
    {
#if USART2_PASSTHROUGH_DEBUG
        uint16_t next = (uint16_t)((usart2_dbg_head + 1U) % USART2_DEBUG_BUF_SIZE);
        if (next != usart2_dbg_tail)
        {
          usart2_dbg_buf[usart2_dbg_head] = uart2_rx_data;
          usart2_dbg_head = next;
        }
        else
        {
          usart2_dbg_drop_cnt++;
        }
#endif
        zn5x_feed_byte(uart2_rx_data, HAL_GetTick());
        HAL_UART_Receive_IT(&huart2, &uart2_rx_data, 1);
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
  MX_TIM2_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */

  // 发送启动信息
#if !PURE_USART2_OUTPUT
  char* start_msg = "\r\n=== ESC Controller Started ===\r\n";
  HAL_UART_Transmit(&huart1, (uint8_t*)start_msg, strlen(start_msg), 100);
  
  char* init_msg = "Initializing ESC...\r\n";
  HAL_UART_Transmit(&huart1, (uint8_t*)init_msg, strlen(init_msg), 100);
#endif
  
  // 电调初始化
  ESC_Init();
  
#if !PURE_USART2_OUTPUT
  char* ready_msg = "ESC Ready! Send PWM:1000~2000\r\n";
  HAL_UART_Transmit(&huart1, (uint8_t*)ready_msg, strlen(ready_msg), 100);
#endif

  // Force RS485 transceiver into RX mode (DE/RE tied to PA4).
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);

  zn5x_init();

#if USART2_PASSTHROUGH_DEBUG && !PURE_USART2_OUTPUT
  {
    const char *dbg_msg = "[DBG] USART2 raw passthrough to USART1 enabled\r\n";
    HAL_UART_Transmit(&huart1, (uint8_t*)dbg_msg, (uint16_t)strlen(dbg_msg), 100);
  }
#endif
  
  // 启动串口中断接收
  HAL_UART_Receive_IT(&huart1, &uart1_rx_data, 1);
  HAL_UART_Receive_IT(&huart2, &uart2_rx_data, 1);
  
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    // 处理串口命令
    Process_Pending_Command();
    Flush_USART2_Debug_Passthrough();
    zn5x_poll_timeout(HAL_GetTick());

    // 定时上报状态
#if !PURE_USART2_OUTPUT
    if (HAL_GetTick() - last_report_time >= REPORT_INTERVAL)
    {
        Report_Status();
        last_report_time = HAL_GetTick();
    }
#endif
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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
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
