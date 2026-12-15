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

#include "dma.h"

#include "drv_bsp-boarda.h"




#include "fdcan.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "drv_bsp.h"
#include "h723/drv_can.h"
#include "chassis_motor.h"
#include "gm6020_control.h"
#include "h723/drv_uart.h"
#include "stm32h7xx_hal.h"
#include "stm32h7xx_hal_def.h"
#include <float.h>
#include <stdint.h>
#include "remote_control.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
int16_t Rx_Encoder, Rx_Omega, Rx_Torque, Rx_Temperature;
float Tx_Encoder, Tx_Omega, Tx_Torque, Tx_Temperature;
float Now_Angle;

volatile HAL_StatusTypeDef FDCAN2_Start_Status = HAL_ERROR;
volatile HAL_StatusTypeDef FDCAN3_Start_Status = HAL_ERROR;
volatile uint32_t FDCAN2_Rx_Count;
volatile uint32_t FDCAN3_Rx_Count;
volatile uint32_t FDCAN2_Poll_Errors;
volatile uint32_t FDCAN3_Poll_Errors;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void FDCAN2_RxCallback(Struct_CAN_Rx_Buffer *)
{
  ++FDCAN2_Rx_Count;
}

static void FDCAN3_RxCallback(Struct_CAN_Rx_Buffer *)
{
  ++FDCAN3_Rx_Count;
}

void CAN_Motor_Call_Back(Struct_CAN_Rx_Buffer *Rx_Buffer)
{
  if (Rx_Buffer->Header.DataLength != FDCAN_DLC_BYTES_8)
  {
    return;
  }

  switch (Rx_Buffer->Header.Identifier) //读取报文的CANID
  {
    case GM6020_Feedback_Id:
    {
      GM6020_OnFeedback(Rx_Buffer->Data);
      break;
    }
    case 0x201U:
    case 0x202U:
    case 0x203U:
    case 0x204U:
    {
      robot::chassis::ChassisMotor_OnFeedback(*Rx_Buffer);//把接收数据的首地址交给电机类的解析函776命令
      break;
    }
  }

} 

static constexpr uint16_t PID_Tuning_Max_Length = 100U;

static void UART_PID_Tuning_Call_Back(uint8_t *Buffer, uint16_t Length)
{
  if (Buffer == nullptr || Length < 5U || Length > PID_Tuning_Max_Length ||
      (Buffer[1] != 'a' && Buffer[1] != 'o') ||
      Buffer[2] != '=' || Buffer[Length - 1U] != '#')
  {
    return;
  }

  const bool negative = Buffer[3] == '-';
  uint16_t index = negative ? 4U : 3U;
  bool has_digit = false;
  bool has_decimal_point = false;
  double value = 0.0;
  double divisor = 1.0;
  for (; index < Length - 1U; ++index)
  {
    const uint8_t byte = Buffer[index];
    if (byte >= '0' && byte <= '9')
    {
      has_digit = true;
      value = value * 10.0 + (byte - '0');
      if (has_decimal_point)
      {
        divisor *= 10.0;
      }
    }
    else if (byte == '.' && !has_decimal_point)
    {
      has_decimal_point = true;
    }
    else
    {
      return;
    }
  }
  if (!has_digit)
  {
    return;
  }

  const double signed_gain = (negative ? -value : value) / divisor;
  if (signed_gain < -FLT_MAX || signed_gain > FLT_MAX)
  {
    return;
  }
  const float gain = static_cast<float>(signed_gain);
  // pa/ia 等指令按首字母选择 PID 参数，保留 a/o 后缀兼容性。
  //电机调PID
  switch (Buffer[0])
  {
    case 'p':
      GM6020_Set_Kp(gain);
      break;
    case 'i':
      GM6020_Set_Ki(gain);
      break;
    case 'd':
      GM6020_Set_Kd(gain);
      break;
  }
}
struct RemoteMotorState
{
  bool running = false;
  bool require_enable_release = false;//是否要求操作手先松开使能，才能重新启动
};

static void RemoteMotorStep(const RC_State_t &rc, RemoteMotorState &state,
                            int16_t axis, uint16_t slider, uint32_t feedback_count,
                            volatile uint32_t &enable, volatile uint32_t &control_mode,
                            volatile float &speed_target, volatile float &angle_target,
                            float speed_scale, volatile uint32_t *angle_mode = nullptr)
{
  // 记住故障，避免下一毫秒又被遥控器持续发送的 enabled 位拉起来。
  if (state.running && enable == 0U)
  {
    state.require_enable_release = true;
  }
  if (!rc.link_valid || rc.stopped || !rc.enabled)//遥控器安全状态检查
  {
    enable = 0U;

    // 失联恢复后，需要收到一帧有效的“松开使能”再启动。
    state.require_enable_release = !rc.link_valid && (state.running || state.require_enable_release);
    state.running = false;
    return;
  }
  if (state.require_enable_release)
  {
    enable = 0U;
    state.running = false;
    return;
  }

  const uint32_t mode = slider >= 500U ? 1U : 0U;
  if (control_mode != mode || (mode == 1U && angle_mode != nullptr && *angle_mode != 0U))
  {
    enable = 0U;
    control_mode = mode;
    if (angle_mode != nullptr)
    {
      *angle_mode = 0U;  // 多圈坐标，正负目标保留方向
    }
    state.running = false;

    // 让本周期后面的 ControlStep 在停控状态处理模式变化。
    // C620 在检测到模式变化时会主动清使能。
    return;
  }

  const float stick = axis / 1000.0f;
  if (mode == 0U)
  {
    speed_target = stick * speed_scale;
  }
  else
  {
    angle_target = stick * 180.0f;
  }

  if (!state.running && feedback_count != 0U)
  {
    enable = 1U;
    state.running = true;
  }
}

static void GM6020_RemoteStep(const RC_State_t &rc)
{
  static RemoteMotorState gm6020;

  // 旧版联动行为记录：
  // 任一控制器曾因反馈超时、CAN 错误等原因停控，两台一起退出。
  // 独立控制时，每台电机单独处理自身故障。
  //	左摇杆左右 axes[0]，滑块 1 sliders[0]
  //  右摇杆左右 axes[2]，滑块 2 sliders[1]
  RemoteMotorStep(rc, gm6020, rc.axes[0], rc.sliders[0], GM6020_Feedback_Count,
                  GM6020_Control_Enable, GM6020_Control_Mode,
                  GM6020_Target_Omega_DegS, GM6020_Target_Angle_Deg, 360.0f);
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

  /* MPU Configuration--------------------------------------------------------*/

  MPU_Config();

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
  MX_FDCAN1_Init();
  MX_FDCAN2_Init();
  MX_FDCAN3_Init();  
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
   if (RC_Init(115200U) != HAL_OK)
  {
    Error_Handler();
  }
  
  if (CAN_Init(&hfdcan1, CAN_Motor_Call_Back) != HAL_OK)
  {
    Error_Handler();
  }
  FDCAN2_Start_Status = CAN_Init(&hfdcan2, FDCAN2_RxCallback);
  FDCAN3_Start_Status = CAN_Init(&hfdcan3, FDCAN3_RxCallback);
  UART_Init(&huart2, UART_PID_Tuning_Call_Back, PID_Tuning_Max_Length);
  GM6020_Init();


  robot::chassis::ChassisMotor_Init();
  // 轮径和轮速上限暂用默认值 0，先验证反馈和零电流帧。
  // 上述为原几何模式的调试设置。当前相对模式无需尺寸，使能后会输出电流。
  robot::chassis::ChassisConfig chassis_config{};
  chassis_config.type = robot::chassis::ChassisType::MecanumRelative;
  chassis_config.relative_limit_rpm = 72.0f;  // 输出轴目标上限，低速档取一半
  robot::chassis::ChassisController chassis{chassis_config};
  uint32_t last_motor_control_tick = HAL_GetTick();
  bool can1_poll_ok = true;



  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if (CAN_Poll(&hfdcan1) != HAL_OK)
    {
      GM6020_Control_Enable = 0U;
      can1_poll_ok = false;
    }
    if (FDCAN2_Start_Status == HAL_OK && CAN_Poll(&hfdcan2) != HAL_OK)
    {
      ++FDCAN2_Poll_Errors;
    }
    if (FDCAN3_Start_Status == HAL_OK && CAN_Poll(&hfdcan3) != HAL_OK)
    {
      ++FDCAN3_Poll_Errors;
    }
    GM6020_UpdateSpeedTelemetry();
    //PID相关计算
    const uint32_t now = HAL_GetTick();
    if (now != last_motor_control_tick)
    {
      last_motor_control_tick = now;
      RC_State_t rc{};
      RC_GetState(&rc);

      FDCAN_ProtocolStatusTypeDef can1_protocol{};
      const bool can1_ok = can1_poll_ok &&
                           HAL_FDCAN_GetProtocolStatus(&hfdcan1, &can1_protocol) == HAL_OK &&
                           can1_protocol.BusOff == 0U;
      can1_poll_ok = true;

      GM6020_RemoteStep(rc);
      chassis.process(now, rc, can1_ok);
      GM6020_ControlStep(now);
    }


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

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 2;
  RCC_OscInitStruct.PLL.PLLN = 40;
  RCC_OscInitStruct.PLL.PLLP = 1;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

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
