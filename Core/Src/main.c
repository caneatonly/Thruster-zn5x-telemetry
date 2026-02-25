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
typedef enum
{
  SCAN_STATE_IDLE = 0,
  SCAN_STATE_START_TARE,
  SCAN_STATE_POINT_BASELINE,
  SCAN_STATE_POINT_SETTLE,
  SCAN_STATE_POINT_STEADY,
  SCAN_STATE_END_TARE,
  SCAN_STATE_DONE,
  SCAN_STATE_ABORTED
} ScanRunState;

typedef struct
{
  uint8_t active;
  uint8_t point_index;
  ScanRunState state;
  uint16_t target_pwm;
  uint32_t phase_start_ms;
  uint32_t next_log_ms;
} ScanContext;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
// PWM脉宽定义 (单位: 计数值, 对应μs)
#define PWM_MIN         1000    // 1ms - 反转最大
#define PWM_STOP        1500    // 1.5ms - 停止
#define PWM_MAX         2000    // 2ms - 正转最大

// 串口缓冲区大小
#define RX_BUFFER_SIZE  32
#define TX_BUFFER_SIZE  160

// 上报周期 (ms)
#define REPORT_INTERVAL 200

// 点位表: 死区附近(1510~1600)步长10，远端(1620~2000)步长20，共30点
#define SCAN_POINT_COUNT      52U
#define SCAN_BASELINE_MS      3000U
#define SCAN_SETTLE_MS        2000U
#define SCAN_STEADY_MS        4000U
#define SCAN_START_TARE_MS    10000U
#define SCAN_END_TARE_MS      10000U
#define SCAN_LOG_INTERVAL_MS  100U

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
static ScanContext g_scan = {0};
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
uint8_t Scan_Start(void);
uint8_t Scan_Stop(void);
void Scan_Process(void);
void Scan_MaybeLog(uint32_t now_ms);
void Scan_Report_Status(void);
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

static void UART1_Send_Text(const char *msg)
{
#if !PURE_USART2_OUTPUT
  if (msg == NULL)
  {
    return;
  }
  HAL_UART_Transmit(&huart1, (uint8_t *)msg, (uint16_t)strlen(msg), 100);
#else
  (void)msg;
#endif
}

/* PWM点位表: 0~9 为死区附近密集段(步长10), 10~29 为粗扫段(步长20) */
static const uint16_t g_scan_pwm_table[SCAN_POINT_COUNT] = {
  /* ultra-dense near neutral: 1501..1505, step 1 (5 pts) */
  1501U, 1502U, 1503U, 1504U, 1505U,
  /* dense zone: 1510..1650, step 5 (29 pts) */
  1510U, 1515U, 1520U, 1525U,
  1530U, 1535U, 1540U, 1545U, 1550U,
  1555U, 1560U, 1565U, 1570U, 1575U,
  1580U, 1585U, 1590U, 1595U, 1600U,
  1605U, 1610U, 1615U, 1620U, 1625U,
  1630U, 1635U, 1640U, 1645U, 1650U,
  /* coarse zone: 1660..2000, step 20 (18 pts) */
  1660U, 1680U, 1700U, 1720U, 1740U,
  1760U, 1780U, 1800U, 1820U, 1840U,
  1860U, 1880U, 1900U, 1920U, 1940U,
  1960U, 1980U, 2000U,
};

static uint16_t Scan_Target_For_Index(uint8_t index)
{
  if (index >= SCAN_POINT_COUNT)
  {
    index = (uint8_t)(SCAN_POINT_COUNT - 1U);
  }
  return g_scan_pwm_table[index];
}

static const char *Scan_State_Name(ScanRunState state)
{
  switch (state)
  {
    case SCAN_STATE_IDLE: return "IDLE";
    case SCAN_STATE_START_TARE: return "START_TARE";
    case SCAN_STATE_POINT_BASELINE: return "POINT_BASELINE";
    case SCAN_STATE_POINT_SETTLE: return "POINT_SETTLE";
    case SCAN_STATE_POINT_STEADY: return "POINT_STEADY";
    case SCAN_STATE_END_TARE: return "END_TARE";
    case SCAN_STATE_DONE: return "DONE";
    case SCAN_STATE_ABORTED: return "ABORTED";
    default: return "UNKNOWN";
  }
}

static uint8_t Scan_State_To_PhaseId(ScanRunState state, uint8_t *out_phase_id)
{
  if (out_phase_id == NULL)
  {
    return 0U;
  }

  switch (state)
  {
    case SCAN_STATE_START_TARE:
    case SCAN_STATE_POINT_BASELINE:
    case SCAN_STATE_END_TARE:
      *out_phase_id = 0U;
      return 1U;
    case SCAN_STATE_POINT_SETTLE:
      *out_phase_id = 1U;
      return 1U;
    case SCAN_STATE_POINT_STEADY:
      *out_phase_id = 2U;
      return 1U;
    default:
      return 0U;
  }
}

static uint16_t Scan_State_TargetPwm(void)
{
  if ((g_scan.state == SCAN_STATE_START_TARE) || (g_scan.state == SCAN_STATE_END_TARE))
  {
    return PWM_STOP;
  }
  return g_scan.target_pwm;
}

static void Scan_Log_Row(uint16_t u_cmd, uint16_t target_pwm, uint8_t phase_id)
{
#if !PURE_USART2_OUTPUT
  char tx_buffer[TX_BUFFER_SIZE];
  char thrust_buffer[24];
  uint32_t timestamp = HAL_GetTick();
  ZN5X_Sample sample;
  int len;

  if (zn5x_get_latest(&sample) && zn5x_format_net(&sample, thrust_buffer, sizeof(thrust_buffer)))
  {
    len = snprintf(tx_buffer, sizeof(tx_buffer), "%" PRIu32 ",%" PRIu16 ",%" PRIu16 ",%u,%s\r\n",
                   timestamp, u_cmd, target_pwm, (unsigned int)phase_id, thrust_buffer);
  }
  else
  {
    len = snprintf(tx_buffer, sizeof(tx_buffer), "%" PRIu32 ",%" PRIu16 ",%" PRIu16 ",%u,NA\r\n",
                   timestamp, u_cmd, target_pwm, (unsigned int)phase_id);
  }

  if (len < 0)
  {
    return;
  }
  if (len >= (int)sizeof(tx_buffer))
  {
    len = (int)sizeof(tx_buffer) - 1;
  }
  HAL_UART_Transmit(&huart1, (uint8_t *)tx_buffer, (uint16_t)len, 100);
#else
  (void)u_cmd;
  (void)target_pwm;
  (void)phase_id;
#endif
}

static void Scan_Log_Current_Phase(void)
{
  uint8_t phase_id;

  if (!g_scan.active)
  {
    return;
  }

  if (!Scan_State_To_PhaseId(g_scan.state, &phase_id))
  {
    return;
  }

  Scan_Log_Row(current_pulse, Scan_State_TargetPwm(), phase_id);
}

static void Scan_Enter_State(ScanRunState state, uint32_t now_ms)
{
  g_scan.state = state;
  g_scan.phase_start_ms = now_ms;
  g_scan.next_log_ms = now_ms + SCAN_LOG_INTERVAL_MS;

  switch (state)
  {
    case SCAN_STATE_START_TARE:
      g_scan.target_pwm = PWM_STOP;
      Set_Motor_Pulse(PWM_STOP);
      break;

    case SCAN_STATE_POINT_BASELINE:
      g_scan.target_pwm = Scan_Target_For_Index(g_scan.point_index);
      Set_Motor_Pulse(PWM_STOP);
      break;

    case SCAN_STATE_POINT_SETTLE:
    case SCAN_STATE_POINT_STEADY:
      g_scan.target_pwm = Scan_Target_For_Index(g_scan.point_index);
      Set_Motor_Pulse(g_scan.target_pwm);
      break;

    case SCAN_STATE_END_TARE:
      g_scan.target_pwm = PWM_STOP;
      Set_Motor_Pulse(PWM_STOP);
      break;

    default:
      break;
  }

  Scan_Log_Current_Phase();
}

static void Scan_Finish(ScanRunState final_state)
{
  g_scan.active = 0U;
  g_scan.state = final_state;
  g_scan.phase_start_ms = HAL_GetTick();
  g_scan.next_log_ms = 0U;
  g_scan.target_pwm = PWM_STOP;
  Set_Motor_Pulse(PWM_STOP);

  if (final_state == SCAN_STATE_DONE)
  {
    UART1_Send_Text("OK,SCAN:DONE\r\n");
  }
  else if (final_state == SCAN_STATE_ABORTED)
  {
    UART1_Send_Text("OK,SCAN:ABORTED\r\n");
  }
}

uint8_t Scan_Start(void)
{
  uint32_t now_ms;

  if (g_scan.active)
  {
    return 0U;
  }

  g_scan.active = 1U;
  g_scan.point_index = 0U;
  g_scan.target_pwm = PWM_STOP;
  g_scan.phase_start_ms = 0U;
  g_scan.next_log_ms = 0U;
  g_scan.state = SCAN_STATE_IDLE;

  now_ms = HAL_GetTick();
  UART1_Send_Text("#t_ms,u_cmd,target_pwm,phase_id,T_meas\r\n");
  Scan_Enter_State(SCAN_STATE_START_TARE, now_ms);
  return 1U;
}

uint8_t Scan_Stop(void)
{
  if (!g_scan.active)
  {
    return 0U;
  }

  Scan_Finish(SCAN_STATE_ABORTED);
  return 1U;
}

void Scan_Report_Status(void)
{
#if !PURE_USART2_OUTPUT
  char tx_buf[TX_BUFFER_SIZE];
  int len;

  if (!g_scan.active)
  {
    len = snprintf(tx_buf, sizeof(tx_buf),
                   "SCAN,ACTIVE=0,STATE=%s,PULSE=%" PRIu16 "\r\n",
                   Scan_State_Name(g_scan.state), current_pulse);
  }
  else
  {
    len = snprintf(tx_buf, sizeof(tx_buf),
                   "SCAN,ACTIVE=1,STATE=%s,IDX=%u/%u,TARGET=%" PRIu16 ",PULSE=%" PRIu16 "\r\n",
                   Scan_State_Name(g_scan.state),
                   (unsigned int)(g_scan.point_index + 1U),
                   (unsigned int)SCAN_POINT_COUNT,
                   Scan_State_TargetPwm(),
                   current_pulse);
  }

  if (len < 0)
  {
    return;
  }
  if (len >= (int)sizeof(tx_buf))
  {
    len = (int)sizeof(tx_buf) - 1;
  }
  HAL_UART_Transmit(&huart1, (uint8_t *)tx_buf, (uint16_t)len, 100);
#endif
}

void Scan_MaybeLog(uint32_t now_ms)
{
  if (!g_scan.active)
  {
    return;
  }

  if ((int32_t)(now_ms - g_scan.next_log_ms) >= 0)
  {
    Scan_Log_Current_Phase();
    g_scan.next_log_ms = now_ms + SCAN_LOG_INTERVAL_MS;
  }
}

void Scan_Process(void)
{
  uint32_t now_ms;
  uint32_t elapsed_ms;
  uint8_t advanced;

  if (!g_scan.active)
  {
    return;
  }

  now_ms = HAL_GetTick();

  do
  {
    advanced = 0U;
    elapsed_ms = now_ms - g_scan.phase_start_ms;

    switch (g_scan.state)
    {
      case SCAN_STATE_START_TARE:
        if (elapsed_ms >= SCAN_START_TARE_MS)
        {
          Scan_Enter_State(SCAN_STATE_POINT_BASELINE, now_ms);
          advanced = 1U;
        }
        break;

      case SCAN_STATE_POINT_BASELINE:
        if (elapsed_ms >= SCAN_BASELINE_MS)
        {
          Scan_Enter_State(SCAN_STATE_POINT_SETTLE, now_ms);
          advanced = 1U;
        }
        break;

      case SCAN_STATE_POINT_SETTLE:
        if (elapsed_ms >= SCAN_SETTLE_MS)
        {
          Scan_Enter_State(SCAN_STATE_POINT_STEADY, now_ms);
          advanced = 1U;
        }
        break;

      case SCAN_STATE_POINT_STEADY:
        if (elapsed_ms >= SCAN_STEADY_MS)
        {
          if ((uint8_t)(g_scan.point_index + 1U) < SCAN_POINT_COUNT)
          {
            g_scan.point_index++;
            Scan_Enter_State(SCAN_STATE_POINT_BASELINE, now_ms);
          }
          else
          {
            Scan_Enter_State(SCAN_STATE_END_TARE, now_ms);
          }
          advanced = 1U;
        }
        break;

      case SCAN_STATE_END_TARE:
        if (elapsed_ms >= SCAN_END_TARE_MS)
        {
          Scan_Finish(SCAN_STATE_DONE);
        }
        break;

      default:
        Scan_Finish(SCAN_STATE_ABORTED);
        break;
    }
  } while (advanced && g_scan.active);

  if (g_scan.active)
  {
    Scan_MaybeLog(HAL_GetTick());
  }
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

  if (strncmp(cmd, "SCAN:", 5) == 0)
  {
    if (strcmp(cmd, "SCAN:START") == 0)
    {
      if (!Scan_Start())
      {
        UART1_Send_Text("ERR,SCAN_BUSY\r\n");
        return;
      }
      UART1_Send_Text("OK,SCAN:START\r\n");
      return;
    }

    if (strcmp(cmd, "SCAN:STOP") == 0)
    {
      if (!g_scan.active)
      {
        UART1_Send_Text("ERR,SCAN_IDLE\r\n");
        return;
      }
      UART1_Send_Text("OK,SCAN:STOP\r\n");
      (void)Scan_Stop();
      return;
    }

    if (strcmp(cmd, "SCAN:STATUS") == 0)
    {
      Scan_Report_Status();
      return;
    }

    UART1_Send_Text("ERR,BAD_SCAN_CMD\r\n");
    return;
  }
  else if (strncmp(cmd, "PWM:", 4) == 0)
  {
    char* value_str = cmd + 4;
    char* endptr = NULL;
    long value = strtol(value_str, &endptr, 10);

    if (g_scan.active)
    {
      UART1_Send_Text("ERR,SCAN_BUSY\r\n");
      return;
    }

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
    UART1_Send_Text("ERR,UNKNOWN_CMD\r\n");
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
    Scan_Process();

    // 定时上报状态
#if !PURE_USART2_OUTPUT
    if ((!g_scan.active) && (HAL_GetTick() - last_report_time >= REPORT_INTERVAL))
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
