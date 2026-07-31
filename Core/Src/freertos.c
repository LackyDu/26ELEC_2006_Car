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

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
typedef StaticTask_t osStaticThreadDef_t;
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

/* USER CODE END Variables */
/* Definitions for Start_PID_Calculate_Task */
osThreadId_t Start_PID_Calculate_TaskHandle;
uint32_t Start_PID_Calculate_TaskBuffer[ 2048 ];
osStaticThreadDef_t Start_PID_Calculate_TaskControlBlock;
const osThreadAttr_t Start_PID_Calculate_Task_attributes = {
  .name = "Start_PID_Calculate_Task",
  .cb_mem = &Start_PID_Calculate_TaskControlBlock,
  .cb_size = sizeof(Start_PID_Calculate_TaskControlBlock),
  .stack_mem = &Start_PID_Calculate_TaskBuffer[0],
  .stack_size = sizeof(Start_PID_Calculate_TaskBuffer),
  .priority = (osPriority_t) osPriorityBelowNormal6,
};
/* Definitions for Start_Vofa_Transmit_Task */
osThreadId_t Start_Vofa_Transmit_TaskHandle;
uint32_t Start_Vofa_Transmit_TaskBuffer[ 512 ];
osStaticThreadDef_t Start_Vofa_Transmit_TaskControlBlock;
const osThreadAttr_t Start_Vofa_Transmit_Task_attributes = {
  .name = "Start_Vofa_Transmit_Task",
  .cb_mem = &Start_Vofa_Transmit_TaskControlBlock,
  .cb_size = sizeof(Start_Vofa_Transmit_TaskControlBlock),
  .stack_mem = &Start_Vofa_Transmit_TaskBuffer[0],
  .stack_size = sizeof(Start_Vofa_Transmit_TaskBuffer),
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for Start_Buzzer_Task */
osThreadId_t Start_Buzzer_TaskHandle;
uint32_t Start_Buzzer_TaskBuffer[ 256 ];
osStaticThreadDef_t Start_Buzzer_TaskControlBlock;
const osThreadAttr_t Start_Buzzer_Task_attributes = {
  .name = "Start_Buzzer_Task",
  .cb_mem = &Start_Buzzer_TaskControlBlock,
  .cb_size = sizeof(Start_Buzzer_TaskControlBlock),
  .stack_mem = &Start_Buzzer_TaskBuffer[0],
  .stack_size = sizeof(Start_Buzzer_TaskBuffer),
  .priority = (osPriority_t) osPriorityBelowNormal,
};
/* Definitions for Start_Planner_Calculate_Task */
osThreadId_t Start_Planner_Calculate_TaskHandle;
uint32_t Start_Planner_Calculate_TaskBuffer[ 4096 ];
osStaticThreadDef_t Start_Planner_Calculate_TaskControlBlock;
const osThreadAttr_t Start_Planner_Calculate_Task_attributes = {
  .name = "Start_Planner_Calculate_Task",
  .cb_mem = &Start_Planner_Calculate_TaskControlBlock,
  .cb_size = sizeof(Start_Planner_Calculate_TaskControlBlock),
  .stack_mem = &Start_Planner_Calculate_TaskBuffer[0],
  .stack_size = sizeof(Start_Planner_Calculate_TaskBuffer),
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for Start_Vofa_Control_Task */
osThreadId_t Start_Vofa_Control_TaskHandle;
uint32_t Start_Vofa_Control_TaskBuffer[ 1024 ];
osStaticThreadDef_t Start_Vofa_Control_TaskControlBlock;
const osThreadAttr_t Start_Vofa_Control_Task_attributes = {
  .name = "Start_Vofa_Control_Task",
  .cb_mem = &Start_Vofa_Control_TaskControlBlock,
  .cb_size = sizeof(Start_Vofa_Control_TaskControlBlock),
  .stack_mem = &Start_Vofa_Control_TaskBuffer[0],
  .stack_size = sizeof(Start_Vofa_Control_TaskBuffer),
  .priority = (osPriority_t) osPriorityNormal3,
};
/* Definitions for Start_Car_Task */
osThreadId_t Start_Car_TaskHandle;
uint32_t Start_CarBuffer[ 2048 ];
osStaticThreadDef_t Start_CarControlBlock;
const osThreadAttr_t Start_Car_Task_attributes = {
  .name = "Start_Car_Task",
  .cb_mem = &Start_CarControlBlock,
  .cb_size = sizeof(Start_CarControlBlock),
  .stack_mem = &Start_CarBuffer[0],
  .stack_size = sizeof(Start_CarBuffer),
  .priority = (osPriority_t) osPriorityAboveNormal6,
};
/* Definitions for Start_Alive_Detect_Task */
osThreadId_t Start_Alive_Detect_TaskHandle;
uint32_t Start_Alive_Detect_TaskBuffer[ 512 ];
osStaticThreadDef_t Start_Alive_Detect_TaskControlBlock;
const osThreadAttr_t Start_Alive_Detect_Task_attributes = {
  .name = "Start_Alive_Detect_Task",
  .cb_mem = &Start_Alive_Detect_TaskControlBlock,
  .cb_size = sizeof(Start_Alive_Detect_TaskControlBlock),
  .stack_mem = &Start_Alive_Detect_TaskBuffer[0],
  .stack_size = sizeof(Start_Alive_Detect_TaskBuffer),
  .priority = (osPriority_t) osPriorityRealtime,
};
/* Definitions for Start_Ball_Balance_Task */
osThreadId_t Start_Ball_Balance_TaskHandle;
uint32_t Start_Ball_Balance_TaskBuffer[ 2048 ];
osStaticThreadDef_t Start_Ball_Balance_TaskControlBlock;
const osThreadAttr_t Start_Ball_Balance_Task_attributes = {
  .name = "Start_Ball_Balance_Task",
  .cb_mem = &Start_Ball_Balance_TaskControlBlock,
  .cb_size = sizeof(Start_Ball_Balance_TaskControlBlock),
  .stack_mem = &Start_Ball_Balance_TaskBuffer[0],
  .stack_size = sizeof(Start_Ball_Balance_TaskBuffer),
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for Start_Menu_Task */
osThreadId_t Start_Menu_TaskHandle;
uint32_t Start_Menu_TaskBuffer[ 1024 ];
osStaticThreadDef_t Start_Menu_TaskControlBlock;
const osThreadAttr_t Start_Menu_Task_attributes = {
  .name = "Start_Menu_Task",
  .cb_mem = &Start_Menu_TaskControlBlock,
  .cb_size = sizeof(Start_Menu_TaskControlBlock),
  .stack_mem = &Start_Menu_TaskBuffer[0],
  .stack_size = sizeof(Start_Menu_TaskBuffer),
  .priority = (osPriority_t) osPriorityLow,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void PID_Calculate_Task(void *argument);
extern void Vofa_Transmit_Task(void *argument);
extern void Buzzer_Task(void *argument);
extern void Planner_Calculate_Task(void *argument);
extern void Vofa_Control_Task(void *argument);
extern void Car_Task(void *argument);
extern void Alive_Detect_Task(void *argument);
extern void Ball_Balance_Task(void *argument);
extern void Menu_Task(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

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
  /* creation of Start_PID_Calculate_Task */
  Start_PID_Calculate_TaskHandle = osThreadNew(PID_Calculate_Task, NULL, &Start_PID_Calculate_Task_attributes);

  /* creation of Start_Vofa_Transmit_Task */
  Start_Vofa_Transmit_TaskHandle = osThreadNew(Vofa_Transmit_Task, NULL, &Start_Vofa_Transmit_Task_attributes);

  /* creation of Start_Buzzer_Task */
  Start_Buzzer_TaskHandle = osThreadNew(Buzzer_Task, NULL, &Start_Buzzer_Task_attributes);

  /* creation of Start_Planner_Calculate_Task */
  Start_Planner_Calculate_TaskHandle = osThreadNew(Planner_Calculate_Task, NULL, &Start_Planner_Calculate_Task_attributes);

  /* creation of Start_Vofa_Control_Task */
  Start_Vofa_Control_TaskHandle = osThreadNew(Vofa_Control_Task, NULL, &Start_Vofa_Control_Task_attributes);

  /* creation of Start_Car_Task */
  Start_Car_TaskHandle = osThreadNew(Car_Task, NULL, &Start_Car_Task_attributes);

  /* creation of Start_Alive_Detect_Task */
  Start_Alive_Detect_TaskHandle = osThreadNew(Alive_Detect_Task, NULL, &Start_Alive_Detect_Task_attributes);

  /* creation of Start_Ball_Balance_Task */
  Start_Ball_Balance_TaskHandle = osThreadNew(Ball_Balance_Task, NULL, &Start_Ball_Balance_Task_attributes);

  /* creation of Start_Menu_Task */
  Start_Menu_TaskHandle = osThreadNew(Menu_Task, NULL, &Start_Menu_Task_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_PID_Calculate_Task */
/**
  * @brief  Function implementing the Start_PID_Calculate_Task thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_PID_Calculate_Task */
__weak void PID_Calculate_Task(void *argument)
{
  /* USER CODE BEGIN PID_Calculate_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END PID_Calculate_Task */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

