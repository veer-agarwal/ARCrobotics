/*
 * READ ME (Recruit Task):
 *   1) Before the main loop, complete the CAN/GM6020 init block (TODO STEP 1)
 *      so the motor receives current commands. Reference gm6020_driver.c/h and
 *      the HAL-generated CAN code for function signatures.
 *   2) Inside the loop, fill TODO STEPs 2-4 to keep sending current, blink the
 *      heartbeat LED, and emit feedback via GM6020_PrintFeedback().
 *   3) Finish the helper sections: CAN FIFO callback (STEP 5) and the
 *      GM6020_PrintFeedback() body (STEP 6). Debug_Print() is already provided.
 *   4) Ignore Error_Handler(); you can assume HAL calls succeed.
 *   
 *   Rely on gm6020_driver.c/h plus the HAL library sources whenever unsure.
 *   Ask questions for anything thats confusing/you dont understand! Leads have the filled out/answer key version of this
 *   and we are happy to help/give you snippets if you get stuck.
 */
/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
      // TODO: print the feedback copy, use GM6020_PrintFeedback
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
#include "can.h"
#include "dma.h"
#include "i2c.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "usb_device.h"
#include "gpio.h"
#include "gm6020_driver.h"
#include "usbd_cdc_if.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <stdarg.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define GM6020_KEY_MOTOR_ID        5U //You need to adjust this if you are using a different motor ID. Check ID blinks/switch 
#define GM6020_KEY_ON_CURRENT      8000 //This will be the initial current sent to the motor
#define GM6020_COMMAND_PERIOD_MS   5U //Period to send current commands to the motor
#define HEARTBEAT_PERIOD_MS        1000U //Period for heartbeat LED toggle and debug message
#define HEARTBEAT_LED_GPIO_PORT    GPIOH //Note that the U in the numbers above just indicates unsigned
#define HEARTBEAT_LED_PIN          GPIO_PIN_11
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static volatile uint8_t s_feedback_pending = 0;
static GM6020_Feedback_t s_last_feedback = {0};
static int16_t s_command_current = 0;
static uint32_t s_last_command_tick = 0;
static uint32_t s_last_heartbeat_tick = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void GM6020_PrintFeedback(const GM6020_Feedback_t *fb); //TODO: Fill this function out below
static void Debug_Print(const char *fmt, ...); //implemented for you

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_CAN1_Init();
  MX_CAN2_Init();
  MX_SPI1_Init();
  MX_I2C3_Init();
  MX_USART1_UART_Init();
  MX_USART3_UART_Init();
  MX_USB_DEVICE_Init();
  MX_TIM4_Init();
  MX_USART6_UART_Init();
  /* USER CODE BEGIN 2 */

  // TODO STEP 1 (Motor spin setup):
  
  //TODO: Call the command from the driver to configure the filter, pass in the address of hcan1 (&hcan1)
  GM6020_ConfigFilter(&hcan1);

  //TODO: Activate CAN FIFO0 RX interrupts for feedback processing by passing in the address of hcan1 (&hcan1) and the interrupt type CAN_IT_RX_FIFO0_MSG_PENDING
  //Look for HAL_CAN_ActivateNotification in the HAL generated CAN code for reference
  HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);

  //TODO: Start CAN1 in normal mode by passing in the address of hcan1 (&hcan1)
  //Look for HAL_CAN_Start in the HAL generated CAN code for reference
  HAL_CAN_Start(&hcan1);

  s_command_current = GM6020_KEY_ON_CURRENT;
  s_last_command_tick = HAL_GetTick();
  s_last_heartbeat_tick = s_last_command_tick;

  Debug_Print("[BOOT] Type-C board alive, CAN1 online.\r\n");

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - s_last_command_tick) >= GM6020_COMMAND_PERIOD_MS) {
      s_last_command_tick = now;
      /* TODO STEP 2 (Keep motor spinning, sending the same current command periodically):
       *   // send via GM6020_SendCurrent
          // you can try adjusting/incrementing the command current and see what happens
          // make sure you make it wrap around/zero before exceeding GM6020_CURRENT_MAX
       */
      //TODO: send the command current via GM6020_SendCurrent;
      GM6020_SendCurrent(&hcan1, GM6020_KEY_MOTOR_ID, s_command_current);
    }

    if ((uint32_t)(now - s_last_heartbeat_tick) >= HEARTBEAT_PERIOD_MS) {
      s_last_heartbeat_tick = now; //set the last tick to now
        // TODO STEP 3: toggle the heartbeat LED
        HAL_GPIO_TogglePin(HEARTBEAT_LED_GPIO_PORT, HEARTBEAT_LED_PIN);
        // TODO STEP 3: print a heartbeat debug message with Debug_Print
        Debug_Print("[HB] tick=%lu cmd=%d\r\n", (unsigned long)now, (int)s_command_current);
    }

    uint8_t have_feedback = 0; //initialize a uint8_t called have_feedback to 0 
    GM6020_Feedback_t feedback_copy = {0}; //initialize a GM6020_Feedback_t struct called feedback_copy to {0}
    __disable_irq();
    if (s_feedback_pending) {
      //TODO: copy the  s_last_feedback to feedback_copy
      feedback_copy = s_last_feedback;
      //TODO: set s_feedback_pending to 0
      s_feedback_pending = 0;
      //TODO: set have_feedback to 1 (written as 1U, indicates unsigned
      have_feedback = 1U;
    }
    __enable_irq();
    if (have_feedback) {
      /* TODO STEP 4 (Feedback telemetry):
       *   // send via Debug_Print
           //make sure you complete the gm6020_printfeedback function first
       */
     // TODO: print the feedback copy, use GM6020_PrintFeedback
      GM6020_PrintFeedback(&feedback_copy);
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
  RCC_OscInitStruct.PLL.PLLM = 6;
  RCC_OscInitStruct.PLL.PLLN = 72;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 3;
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


/* TODO STEP 5 (CAN feedback handler)
 *   // pull message from FIFO0
 *   // parse GM6020 frame
 *   // store latest feedback for target motor
 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
  CAN_RxHeaderTypeDef rx = {0};
  uint8_t data[8] = {0};
  GM6020_Feedback_t feedback = {0};

  if (hcan != &hcan1) {
    return;
  }
  //TODO: Pull the message from FIFO0 by calling HAL_CAN_GetRxMessage with hcan, CAN_RX_FIFO0, &rx, data
  HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx, data);

  //TODO: Parse the GM6020 frame by calling GM6020_ParseFeedback with &rx, data, &feedback
  //Do this in an if statement, as if it has valid feedback we want to set s_last_feedback and s_feedback_pending
  if (GM6020_ParseFeedback(&rx, data, &feedback)) { //TODO: parse GM6020 frame
    if (feedback.motor_id == GM6020_KEY_MOTOR_ID) { //TODO: check if the motor id matches the key motor id
      //TODO: store the feedback in s_last_feedback
      s_last_feedback = feedback;
       //TODO: set s_feedback_pending to 1U (unsigned)
      s_feedback_pending = 1U;
    }
  }
}

/* TODO STEP 6 (Implement GM6020_PrintFeedback)
 *   // verify fb pointer
 *   // build formatted string
 *   // Debug_Print(...)
 */
static void GM6020_PrintFeedback(const GM6020_Feedback_t *fb)
{
  if (fb == NULL) { //what should happen if fb is NULL?
    return;
  }
  //complete the debug print statement
  //You should read the feedback struct in the gm6020_driver.h file to see what fields are available/what they are called
  //each line, access the fields of the fb (feedback) struct
  //first, print motor id
  //the raw angle (unsigned int)
  //rotations per minute(int)
  //torque current (int)
  //temp (unsigned int)
  Debug_Print("[GM6020] id=%u angle=%u rpm=%d curr=%d temp=%u\r\n",
              (unsigned int)fb->motor_id,
              (unsigned int)fb->angle_raw,
              (int)fb->rpm,
              (int)fb->torque_current,
              (unsigned int)fb->temperature);
}

/* 
 *   GIVEN: Debug_Print(), utilizes USB CDC first, UART fallback for serial output
 */
static void Debug_Print(const char *fmt, ...)
{
  char buffer[160];
  va_list args;
  va_start(args, fmt);
  int len = vsnprintf(buffer, sizeof(buffer), fmt, args);
  va_end(args);
  if (len <= 0) {
    return;
  }
  if (len > (int)sizeof(buffer)) {
    len = (int)sizeof(buffer);
  }

  /* First try USB CDC, similar to Debug_Printf() in robomaster-control modules */
  uint8_t retries = 5;
  while (retries--) {
    uint8_t status = CDC_Transmit_FS((uint8_t *)buffer, (uint16_t)len);
    if (status == USBD_OK) {
      return;
    }
    if (status == USBD_BUSY) {
      HAL_Delay(2);
      continue;
    }
    break;
  }

  /* Fallback to UART1 if USB CDC is not ready */
  HAL_UART_Transmit(&huart1, (uint8_t *)buffer, (uint16_t)len, 10);
}

/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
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
    //this code would run in case of an error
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
