/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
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
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "4_Task/tsk_config_and_callback.h"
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
/* USER CODE BEGIN Variables */
static osThreadId_t imuTaskHandle;
static const osThreadAttr_t imuTask_attributes = {
  .name = "imuTask",
  .stack_size = 4096,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* USER CODE END Variables */
/* Definitions for statusTask */
osThreadId_t statusTaskHandle;
const osThreadAttr_t statusTask_attributes = {
  .name = "statusTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for controlTask */
osThreadId_t controlTaskHandle;
const osThreadAttr_t controlTask_attributes = {
  .name = "controlTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static void StartImuTask(void *argument);
/* USER CODE END FunctionPrototypes */

void StartStatusTask(void *argument);
void StartControlTask(void *argument);

extern void MX_USB_DEVICE_Init(void);
void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* Hook prototypes */
void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName);

/* USER CODE BEGIN 4 */
/* 任务栈溢出时由 FreeRTOS 调用，交给统一的故障处理入口。 */
void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName)
{
  (void)xTask;
  (void)pcTaskName;
  Error_Handler();
}
/* USER CODE END 4 */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */
  /* main() 已完成应用初始化。这里创建三个任务，回到 main() 后才启动调度。 */
  /* 就绪任务按优先级运行。controlTask 优先处理电机，imuTask 更新姿态，
     statusTask 在较低优先级处理灯光和通信。各循环用 osDelayUntil 等待下个周期。 */
  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of statusTask */
  statusTaskHandle = osThreadNew(StartStatusTask, NULL, &statusTask_attributes);

  /* creation of controlTask */
  controlTaskHandle = osThreadNew(StartControlTask, NULL, &controlTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* IMU 任务在用户区创建。三个任务都创建成功后，主程序才能继续启动调度。 */
  /* osThreadNew 返回 NULL 表示创建失败。这里统一进入故障处理，避免部分任务缺失时发车。 */
  imuTaskHandle = osThreadNew(StartImuTask, NULL, &imuTask_attributes);
  if (controlTaskHandle == NULL || statusTaskHandle == NULL || imuTaskHandle == NULL)
  {
    Error_Handler();
  }
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartStatusTask */
/**
 * @brief 状态任务入口，先初始化 USB CDC，再进入 10 ms 状态循环。
 * @param argument RTOS 传入的任务参数，当前未使用。
 * @details 任务循环负责 WS2812、串口接收恢复和 MaixCAM 遥测。
 */
/* USER CODE END Header_StartStatusTask */
void StartStatusTask(void *argument)
{
  /* init code for USB_DEVICE */
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN StartStatusTask */
  (void)argument;
  Task_Status_Run();
  /* USER CODE END StartStatusTask */
}

/* USER CODE BEGIN Header_StartControlTask */
/**
  * @brief 进入最高应用优先级的 1 ms 控制循环。
  * @param argument RTOS 传入的任务参数，当前未使用。
  * @details 控制循环检查供电，更新任务状态机，并向电机和舵机下发指令。
  */
/* USER CODE END Header_StartControlTask */
void StartControlTask(void *argument)
{
  /* USER CODE BEGIN StartControlTask */
  (void)argument;
  Task_Control_Run();
  /* USER CODE END StartControlTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
/* IMU 任务入口。校准成功后以 1 ms 为周期更新姿态，供控制任务读取。 */
static void StartImuTask(void *argument)
{
  (void)argument;
  Task_Imu_Run();
}
/* USER CODE END Application */

