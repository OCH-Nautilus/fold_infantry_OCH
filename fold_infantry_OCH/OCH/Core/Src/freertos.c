/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "ins_task.h"
#include "imu.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define U2_RX_LEN   80
extern uint8_t u2Rx[U2_RX_LEN];
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
osThreadId Mode_TaskHandle;
osThreadId INSTaskHandle;
osThreadId ChassisTaskHandle;
osThreadId GIMBALTaskHandle;
osThreadId TriggerTaskHandle;
osThreadId ShootTaskHandle;
osThreadId CurrentTaskHandle;
osThreadId Detect_TaskHandle;
osThreadId DMimu_taskHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void mode_task(void const * argument);
void ins_Task(void const * argument);
void chassis_task(void const * argument);
void gimbal_task(void const * argument);
void trigger_task(void const * argument);
void shoot_task(void const * argument);
void current_task(void const * argument);
void detect_task(void const * argument);
void dm_imu_task(void const * argument);

extern void MX_USB_DEVICE_Init(void);
void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* GetIdleTaskMemory prototype (linked to static allocation support) */
void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize );

/* USER CODE BEGIN GET_IDLE_TASK_MEMORY */
static StaticTask_t xIdleTaskTCBBuffer;
static StackType_t xIdleStack[configMINIMAL_STACK_SIZE];

void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize )
{
  *ppxIdleTaskTCBBuffer = &xIdleTaskTCBBuffer;
  *ppxIdleTaskStackBuffer = &xIdleStack[0];
  *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
  /* place for user code */
}
/* USER CODE END GET_IDLE_TASK_MEMORY */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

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
  /* definition and creation of Mode_Task */
  osThreadDef(Mode_Task, mode_task, osPriorityNormal, 0, 512);
  Mode_TaskHandle = osThreadCreate(osThread(Mode_Task), NULL);

  /* definition and creation of INSTask */
  osThreadDef(INSTask, ins_Task, osPriorityNormal, 0, 1024);
  INSTaskHandle = osThreadCreate(osThread(INSTask), NULL);

  /* definition and creation of ChassisTask */
  osThreadDef(ChassisTask, chassis_task, osPriorityNormal, 0, 512);
  ChassisTaskHandle = osThreadCreate(osThread(ChassisTask), NULL);

  /* definition and creation of GIMBALTask */
  osThreadDef(GIMBALTask, gimbal_task, osPriorityNormal, 0, 512);
  GIMBALTaskHandle = osThreadCreate(osThread(GIMBALTask), NULL);

  /* definition and creation of TriggerTask */
  osThreadDef(TriggerTask, trigger_task, osPriorityNormal, 0, 512);
  TriggerTaskHandle = osThreadCreate(osThread(TriggerTask), NULL);

  /* definition and creation of ShootTask */
  osThreadDef(ShootTask, shoot_task, osPriorityNormal, 0, 512);
  ShootTaskHandle = osThreadCreate(osThread(ShootTask), NULL);

  /* definition and creation of CurrentTask */
  osThreadDef(CurrentTask, current_task, osPriorityNormal, 0, 512);
  CurrentTaskHandle = osThreadCreate(osThread(CurrentTask), NULL);

  /* definition and creation of Detect_Task */
  osThreadDef(Detect_Task, detect_task, osPriorityNormal, 0, 512);
  Detect_TaskHandle = osThreadCreate(osThread(Detect_Task), NULL);

  /* definition and creation of DMimu_task */
  osThreadDef(DMimu_task, dm_imu_task, osPriorityNormal, 0, 1024);
  DMimu_taskHandle = osThreadCreate(osThread(DMimu_task), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

}

/* USER CODE BEGIN Header_mode_task */
/**
  * @brief  Function implementing the Mode_Task thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_mode_task */
__weak void mode_task(void const * argument)
{
  /* init code for USB_DEVICE */
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN mode_task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END mode_task */
}

/* USER CODE BEGIN Header_ins_Task */
/**
* @brief Function implementing the INSTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_ins_Task */
__weak void ins_Task(void const * argument)
{
  /* USER CODE BEGIN ins_Task */
	INS_Init();
  /* Infinite loop */
  for(;;)
  {
		INS_Task();
    osDelay(1);
  }
  /* USER CODE END ins_Task */
}

/* USER CODE BEGIN Header_chassis_task */
/**
* @brief Function implementing the ChassisTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_chassis_task */
__weak void chassis_task(void const * argument)
{
  /* USER CODE BEGIN chassis_task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END chassis_task */
}

/* USER CODE BEGIN Header_gimbal_task */
/**
* @brief Function implementing the GIMBALTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_gimbal_task */
__weak void gimbal_task(void const * argument)
{
  /* USER CODE BEGIN gimbal_task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END gimbal_task */
}

/* USER CODE BEGIN Header_trigger_task */
/**
* @brief Function implementing the TriggerTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_trigger_task */
__weak void trigger_task(void const * argument)
{
  /* USER CODE BEGIN trigger_task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END trigger_task */
}

/* USER CODE BEGIN Header_shoot_task */
/**
* @brief Function implementing the ShootTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_shoot_task */
__weak void shoot_task(void const * argument)
{
  /* USER CODE BEGIN shoot_task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END shoot_task */
}

/* USER CODE BEGIN Header_current_task */
/**
* @brief Function implementing the CurrentTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_current_task */
__weak void current_task(void const * argument)
{
  /* USER CODE BEGIN current_task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END current_task */
}

/* USER CODE BEGIN Header_detect_task */
/**
* @brief Function implementing the Detect_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_detect_task */
__weak void detect_task(void const * argument)
{
  /* USER CODE BEGIN detect_task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END detect_task */
}

/* USER CODE BEGIN Header_dm_imu_task */
/**
* @brief Function implementing the DMimu_task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_dm_imu_task */
__weak void dm_imu_task(void const * argument)
{
  /* USER CODE BEGIN dm_imu_task */
  /* Infinite loop */
  for(;;)
  {imu_data_unpack(u2Rx);
    osDelay(1);
  }
  /* USER CODE END dm_imu_task */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */
