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
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum {
  ERR_NONE        = 0U,
  ERR_PHASE       = (1U << 0), // 1: ошибка чередования фаз (Time_b > Time_c)
  ERR_ESD         = (1U << 1), // 2: аварийный стоп (ESD)
  ERR_TEMP_F1     = (1U << 2), // 3: перегрев F1
  ERR_TEMP_F2     = (1U << 3), // 4: перегрев F2
  ERR_TEMP_F3     = (1U << 4), // 5: перегрев F3
  ERR_FREQ_HIGH   = (1U << 5), // 6: слишком высокая частота / малый период TIM2
  ERR_CURRENT_HI  = (1U << 6), // 7: перегруз по току M4
  ERR_DIR_LEFT    = (1U << 7), // 8: несовпадение направления (ожидали лево)
  ERR_DIR_RIGHT   = (1U << 8)  // 9: несовпадение направления (ожидали право)
} MachineErrorMask_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
/* USER CODE BEGIN TIMERS_MAP
 * TIM1  : M1 PWM, фаза A (CH1/CH2 по polyarity, старт в EXTI4_IRQHandler)
 * TIM2  : Input Capture IT (обратная связь скорости/частоты; сброс CNT > 10000 в MainTask)
 * TIM3  : Счётчик фазовых сдвигов A->B->C (сброс на EXTI4, замеры Time_b / Time_c)
 * TIM8  : M1 PWM, фаза C (CH1/CH2 по polyarity, старт в EXTI3_IRQHandler)
 * TIM9  : M1 PWM, фаза B (CH1/CH2 по polyarity, старт в EXTI2_IRQHandler)
 * TIM11 : M1 доп. ШИМ (CCR1 = PWM_M1, старт в EXTI4_IRQHandler)
 * TIM13 : M1 доп. ШИМ (CCR1 = PWM_M1, старт в EXTI2_IRQHandler)
 * TIM14 : M1 доп. ШИМ (CCR1 = PWM_M1, старт в EXTI3_IRQHandler)
 * USER CODE END TIMERS_MAP */
extern ADC_HandleTypeDef hadc1;
extern DMA_HandleTypeDef hdma_adc1;

extern IWDG_HandleTypeDef hiwdg;

extern SPI_HandleTypeDef hspi2;

extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim8;
extern TIM_HandleTypeDef htim9;
extern TIM_HandleTypeDef htim11;
extern TIM_HandleTypeDef htim13;
extern TIM_HandleTypeDef htim14;

extern UART_HandleTypeDef huart4;
extern DMA_HandleTypeDef hdma_uart4_rx;
extern DMA_HandleTypeDef hdma_uart4_tx;

//--------my global variables----------//
volatile uint16_t dma[4];
volatile uint8_t  feed_motion=0, M1_motion=0, polyarity,first_intrrupt=1; // 0-off 1-rigt, 2-left, 3-Rocking, 4-brake active
volatile uint16_t error_my=ERR_NONE, Time_b=0,Time_c=0, feed_speed_sp=0, I_M4=0;
volatile uint16_t PWM_M1=0; //0-1000 
volatile uint16_t PWM_M4=0;//1000 RPS
volatile uint32_t Freq_TIM2=10000;  //10000 is one rpm/sec or 600000 is one rpm/min
//========================================//

/* USER CODE END Variables */
/* Definitions for MainTask */
osThreadId_t MainTaskHandle;
const osThreadAttr_t MainTask_attributes = {
  .name = "MainTask",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for Comunication */
osThreadId_t ComunicationHandle;
const osThreadAttr_t Comunication_attributes = {
  .name = "Comunication",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal3,
};
/* Definitions for feed */
osThreadId_t feedHandle;
const osThreadAttr_t feed_attributes = {
  .name = "feed",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
//---------------------------exti--------------------//

void EXTI4_IRQHandler(void)
{
  
  HAL_GPIO_EXTI_IRQHandler(EXTI_A_Pin);
  if (HAL_GPIO_ReadPin(EXTI_A_GPIO_Port,EXTI_A_Pin)==GPIO_PIN_SET)   //polyarity hight
  {
    if(polyarity==0){
      HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    }         
    __HAL_TIM_SET_COUNTER(&htim3,0);
  }else{
    if(polyarity==1){
      HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    }       
  }
  //-----M1---//
  TIM11->CCR1=PWM_M1;
  HAL_TIM_PWM_Start(&htim11, TIM_CHANNEL_1);
}
void EXTI2_IRQHandler(void)
{
  
  HAL_GPIO_EXTI_IRQHandler(EXTI_B_Pin);
  if (HAL_GPIO_ReadPin(EXTI_B_GPIO_Port,EXTI_B_Pin)==GPIO_PIN_SET)
  {
    //polyarity hight
    Time_b=TIM3->CNT;
    if(polyarity==0){
      HAL_TIM_PWM_Start(&htim9, TIM_CHANNEL_2);
    } 
  }else{
    if(polyarity==1){
      HAL_TIM_PWM_Start(&htim9, TIM_CHANNEL_1);
    } 
  }
  //-----M1---//
  TIM13->CCR1=PWM_M1;
  HAL_TIM_PWM_Start(&htim13, TIM_CHANNEL_1);
}
void EXTI3_IRQHandler(void)
{
  HAL_GPIO_EXTI_IRQHandler(EXTI_C_Pin);
  if (HAL_GPIO_ReadPin(EXTI_C_GPIO_Port,EXTI_C_Pin)==GPIO_PIN_SET)
  {
    if(polyarity==0){
      HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_2);
    } 
    Time_c=TIM3->CNT;
  }else{
    if(polyarity==1){
      HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1);
    }     
  }
  //-----M1---//
  TIM14->CCR1=PWM_M1;
  HAL_TIM_PWM_Start(&htim14, TIM_CHANNEL_1);    
}

//====================================================//
/* USER CODE END FunctionPrototypes */

void StartMainTask(void *argument);
void StartComunication(void *argument);
void StartFeed(void *argument);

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
  /* creation of MainTask */
  MainTaskHandle = osThreadNew(StartMainTask, NULL, &MainTask_attributes);
  
  /* creation of Comunication */
  ComunicationHandle = osThreadNew(StartComunication, NULL, &Comunication_attributes);
  
  /* creation of feed */
  feedHandle = osThreadNew(StartFeed, NULL, &feed_attributes);
  
  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */
  
  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */
  
}

/* USER CODE BEGIN Header_StartMainTask */
/**
* @brief  Function implementing the MainTask thread.
* @param  argument: Not used
* @retval None
*/
/* USER CODE END Header_StartMainTask */
void StartMainTask(void *argument)
{
  /* USER CODE BEGIN StartMainTask */
  /* USER CODE BEGIN 5 */
  HAL_GPIO_WritePin(DO_51_K6_GPIO_Port,DO_51_K6_Pin,GPIO_PIN_SET);
  HAL_GPIO_WritePin(DO_63_K7_GPIO_Port,DO_63_K7_Pin,GPIO_PIN_SET);
  HAL_ADC_Stop(&hadc1);
  HAL_ADC_Stop_DMA(&hadc1);
  HAL_ADC_Start_DMA(&hadc1,(uint32_t*)&dma,4);
  NVIC_EnableIRQ(EXTI2_IRQn);
  NVIC_EnableIRQ(EXTI3_IRQn);
  NVIC_EnableIRQ(EXTI4_IRQn); 
  NVIC_EnableIRQ(TIM2_IRQn); 
  HAL_TIM_IC_Start_IT(&htim2,TIM_CHANNEL_1);
  osDelay(50);  
  static uint8_t oil_pump_state=0, limit_switches=0; // feed_motion 1- x left, 2-x right, 3-y left, 4-y right, 5-z up, 6-z down same for limit swiches but coded in bits
  
  uint16_t feed_sp_buf[3]={0}, I_M4_buf[3]={0},feed_sp_temp, I_M4_temp;
  struct button_without_fix {
    GPIO_PinState pos_current;
    GPIO_PinState pos_previous;
  };
  struct button_without_fix X_left= {GPIO_PIN_RESET,GPIO_PIN_RESET}, X_right= {GPIO_PIN_RESET,GPIO_PIN_RESET}, Y_left= {GPIO_PIN_RESET,GPIO_PIN_RESET}, 
  Y_right= {GPIO_PIN_RESET,GPIO_PIN_RESET}, Z_up= {GPIO_PIN_RESET,GPIO_PIN_RESET}, Z_down={GPIO_PIN_RESET,GPIO_PIN_RESET}, lock_All={GPIO_PIN_RESET,GPIO_PIN_RESET},
  Unlock_X={GPIO_PIN_RESET,GPIO_PIN_RESET}, Unlock_Y={GPIO_PIN_RESET,GPIO_PIN_RESET}, Unlock_Z={GPIO_PIN_RESET,GPIO_PIN_RESET}, Feed_Stop={GPIO_PIN_RESET,GPIO_PIN_RESET}, 
  M1_on={GPIO_PIN_RESET,GPIO_PIN_RESET}, M1_off={GPIO_PIN_RESET,GPIO_PIN_RESET}, Oil_pump={GPIO_PIN_RESET,GPIO_PIN_RESET}, auto_man={GPIO_PIN_RESET,GPIO_PIN_RESET}, Rocking_btn={GPIO_PIN_RESET,GPIO_PIN_RESET},
  Deblock_btn={GPIO_PIN_RESET,GPIO_PIN_RESET};
  /* Infinite loop */
  for(;;)
  {
    HAL_IWDG_Refresh(&hiwdg);
    
    
    
    // phase error
    if (Time_b>Time_c){
      error_my|=ERR_PHASE;
    }
    // ESD error
    if (HAL_GPIO_ReadPin(ESD_m_GPIO_Port,ESD_m_Pin)==GPIO_PIN_SET)
    {
      error_my|=ERR_ESD;
    }
    // Temperature error F1
    if (HAL_GPIO_ReadPin(F1_DI_m_GPIO_Port,F1_DI_m_Pin)==GPIO_PIN_SET)
    {
      error_my|=ERR_TEMP_F1;
      HAL_GPIO_WritePin(led_Temper_GPIO_Port,led_Temper_Pin, GPIO_PIN_RESET);
    }
    // Temperature error F2
    if (HAL_GPIO_ReadPin(F2_DI_m_GPIO_Port,F2_DI_m_Pin)==GPIO_PIN_SET)
    {
      error_my|=ERR_TEMP_F2;
      HAL_GPIO_WritePin(led_Temper_GPIO_Port,led_Temper_Pin, GPIO_PIN_RESET);
    }
    // Temperature error F3
    if (HAL_GPIO_ReadPin(F3_DI_m_GPIO_Port,F3_DI_m_Pin)==GPIO_PIN_SET)
    {
      error_my|=ERR_TEMP_F3;
      HAL_GPIO_WritePin(led_Temper_GPIO_Port,led_Temper_Pin, GPIO_PIN_RESET);
    }
    
    // oil pump on
    Oil_pump.pos_previous=Oil_pump.pos_current;
    Oil_pump.pos_current=HAL_GPIO_ReadPin(DI_26_S4_m_GPIO_Port,DI_26_S4_m_Pin);
    if ((Oil_pump.pos_previous==GPIO_PIN_SET)&&(Oil_pump.pos_current==GPIO_PIN_RESET))
    {
      oil_pump_state=~oil_pump_state;
    }
    
    //auto man btn
    auto_man.pos_previous=auto_man.pos_current;
    auto_man.pos_current=HAL_GPIO_ReadPin(DI_203_S35_m_GPIO_Port,DI_203_S35_m_Pin);
    if ((auto_man.pos_previous==GPIO_PIN_SET)&(auto_man.pos_current==GPIO_PIN_RESET))
    {
      HAL_GPIO_TogglePin(led_manual_GPIO_Port,led_manual_Pin);
    }                          
    
    // lock xyz
    lock_All.pos_previous=lock_All.pos_current;
    lock_All.pos_current=HAL_GPIO_ReadPin(DI_87_S15_m_GPIO_Port,DI_87_S15_m_Pin);
    if ((lock_All.pos_previous==GPIO_PIN_SET) && (lock_All.pos_current==GPIO_PIN_RESET))
    {
      if ((feed_motion!=1)&&(feed_motion!=2))
      {
        HAL_GPIO_WritePin(DO_308_Clamp_x_GPIO_Port,DO_308_Clamp_x_Pin,GPIO_PIN_RESET);
        HAL_GPIO_WritePin(led_X_lock_m_GPIO_Port,led_X_lock_m_Pin,GPIO_PIN_RESET);
      }
      if ((feed_motion!=3)&&(feed_motion!=4))
      {
        HAL_GPIO_WritePin(DO_310_Clamp_y_GPIO_Port,DO_310_Clamp_y_Pin,GPIO_PIN_RESET);
        HAL_GPIO_WritePin(led_Y_lock_m_GPIO_Port,led_Y_lock_m_Pin,GPIO_PIN_RESET);
      }
      if ((feed_motion!=5)&&(feed_motion!=6))
      {
        HAL_GPIO_WritePin(DO_312_Clamp_z_GPIO_Port,DO_312_Clamp_z_Pin,GPIO_PIN_RESET);
        HAL_GPIO_WritePin(led_Z_lock_m_GPIO_Port,led_Z_lock_m_Pin,GPIO_PIN_RESET);  //reset mens on
      }
    } 
    //unclamp X
    Unlock_X.pos_previous=Unlock_X.pos_current;
    Unlock_X.pos_current=HAL_GPIO_ReadPin(DI_88_S16_m_GPIO_Port,DI_88_S16_m_Pin);
    if ((Unlock_X.pos_previous==GPIO_PIN_SET)&&(Unlock_X.pos_current==GPIO_PIN_RESET))  
    {
      HAL_GPIO_WritePin(led_X_lock_m_GPIO_Port,led_X_lock_m_Pin,GPIO_PIN_SET);
      HAL_GPIO_WritePin(DO_308_Clamp_x_GPIO_Port,DO_308_Clamp_x_Pin,GPIO_PIN_SET);
    }
    //unclamp Y
    Unlock_Y.pos_previous=Unlock_Y.pos_current;
    Unlock_Y.pos_current=HAL_GPIO_ReadPin(DI_89_S17_m_GPIO_Port,DI_89_S17_m_Pin);
    if ((Unlock_Y.pos_previous==GPIO_PIN_SET)&&(Unlock_Y.pos_current==GPIO_PIN_RESET))  
    {    
      HAL_GPIO_WritePin(led_Y_lock_m_GPIO_Port,led_Y_lock_m_Pin,GPIO_PIN_SET);
      HAL_GPIO_WritePin(DO_310_Clamp_y_GPIO_Port,DO_310_Clamp_y_Pin,GPIO_PIN_SET);
    }    
    //unclamp Z
    Unlock_Z.pos_previous=Unlock_Z.pos_current;
    Unlock_Z.pos_current=HAL_GPIO_ReadPin(DI_90_S18_m_GPIO_Port,DI_90_S18_m_Pin);
    if ((Unlock_Z.pos_previous==GPIO_PIN_SET)&&(Unlock_Z.pos_current==GPIO_PIN_RESET))      
    {
      HAL_GPIO_WritePin(led_Z_lock_m_GPIO_Port,led_Z_lock_m_Pin,GPIO_PIN_SET);
      HAL_GPIO_WritePin(DO_312_Clamp_z_GPIO_Port,DO_312_Clamp_z_Pin,GPIO_PIN_SET);   
    }      
    
    //motion defenition 2 t 4 t  man/auto end swich
    X_left.pos_previous=X_left.pos_current;
    X_left.pos_current=HAL_GPIO_ReadPin(DI_276_S30_m_GPIO_Port,DI_276_S30_m_Pin);
    
    X_right.pos_previous=X_right.pos_current;
    X_right.pos_current=HAL_GPIO_ReadPin(DI_275_S29_m_GPIO_Port,DI_275_S29_m_Pin);
    
    Y_left.pos_previous=Y_left.pos_current;
    Y_left.pos_current=HAL_GPIO_ReadPin(DI_278_S32_m_GPIO_Port,DI_278_S32_m_Pin);
    
    Y_right.pos_previous=Y_right.pos_current;
    Y_right.pos_current=HAL_GPIO_ReadPin(DI_277_S31_m_GPIO_Port,DI_277_S31_m_Pin);
    
    Z_up.pos_previous=Z_up.pos_current;
    Z_up.pos_current=HAL_GPIO_ReadPin(DI_280_S34_m_GPIO_Port,DI_280_S34_m_Pin);
    
    Z_down.pos_previous=Z_down.pos_current;
    Z_down.pos_current=HAL_GPIO_ReadPin(DI_279_S33_m_GPIO_Port,DI_279_S33_m_Pin);
    
    limit_switches= HAL_GPIO_ReadPin(DI_246_m_GPIO_Port,DI_246_m_Pin)+HAL_GPIO_ReadPin(DI_253_m_GPIO_Port,DI_253_m_Pin)*2+HAL_GPIO_ReadPin(DI_252_m_GPIO_Port,DI_252_m_Pin)*4+HAL_GPIO_ReadPin(S27Y_endswitch1_GPIO_Port,S27Y_endswitch1_Pin)*8+HAL_GPIO_ReadPin(S25Z_endswitch2_GPIO_Port,S25Z_endswitch2_Pin)*16+HAL_GPIO_ReadPin(S28Z_endswitch1_GPIO_Port,S28Z_endswitch1_Pin)*32;
    
    
    
    
    if ((HAL_GPIO_ReadPin(DI_82_S13_m_GPIO_Port,DI_82_S13_m_Pin)==GPIO_PIN_SET)&&(feed_motion==0)) //2t 4t feed control mode
    { 
      if ((X_left.pos_previous==GPIO_PIN_SET)&&(X_left.pos_current==GPIO_PIN_RESET))       
      {
        feed_motion=1;
        polyarity=1;
      }    
      if ((X_right.pos_previous==GPIO_PIN_SET)&&(X_right.pos_current==GPIO_PIN_RESET))  
      {
        feed_motion=2;
        polyarity=0;
      } 
      if ((Y_left.pos_previous==GPIO_PIN_SET)&&(Y_left.pos_current==GPIO_PIN_RESET))      
      {
        feed_motion=3;
        polyarity=1;
      }   
      if ((Y_right.pos_previous==GPIO_PIN_SET)&&(Y_right.pos_current==GPIO_PIN_RESET))     
      {
        feed_motion=4;
        polyarity=0;
      }     
      if ((Z_up.pos_previous==GPIO_PIN_SET)&&(Z_up.pos_current==GPIO_PIN_RESET))       
      {
        feed_motion=5;
        polyarity=1;
      } 
      if ((Z_down.pos_previous==GPIO_PIN_SET)&&(Z_down.pos_current==GPIO_PIN_RESET))     
      {
        feed_motion=6;
        polyarity=0;
      } 
    } else if (feed_motion==0) {
      if (X_left.pos_current==GPIO_PIN_SET)       
      {
        feed_motion=1;
        polyarity=1;
      }    
      if (X_right.pos_current==GPIO_PIN_SET)  
      {
        feed_motion=2;
        polyarity=0;
      } 
      if (Y_left.pos_current==GPIO_PIN_SET)      
      {
        feed_motion=3;
        polyarity=1;
      }   
      if (Y_right.pos_current==GPIO_PIN_SET)     
      {
        feed_motion=4;
        polyarity=0;
      }     
      if (Z_up.pos_current==GPIO_PIN_SET)       
      {
        feed_motion=5;
        polyarity=1;
      } 
      if (Z_down.pos_current==GPIO_PIN_SET)     
      {
        feed_motion=6;
        polyarity=0;
      }
      if (!(X_left.pos_current|X_right.pos_current|Y_left.pos_current|Y_right.pos_current|Z_up.pos_current|Z_down.pos_current))
      {
        feed_motion=0;
      }
    }
    
    
    Feed_Stop.pos_previous=Feed_Stop.pos_current;
    Feed_Stop.pos_current=HAL_GPIO_ReadPin(DI_260_S22_m_GPIO_Port,DI_260_S22_m_Pin);
    if (((Feed_Stop.pos_previous==GPIO_PIN_SET)&&(Feed_Stop.pos_current==GPIO_PIN_RESET))||(error_my!=0))         
    {
      feed_motion=0;
    }   
    
    
    switch (feed_motion) //check endswiches
    {
    case 0:
      HAL_GPIO_WritePin(DO_304_Feed_x_GPIO_Port,DO_304_Feed_x_Pin,GPIO_PIN_SET);  //cluch engadement
      HAL_GPIO_WritePin(DO_306_Feed_z_GPIO_Port,DO_306_Feed_z_Pin,GPIO_PIN_SET);  //cluch engadement
      HAL_GPIO_WritePin(DO_305_Feed_y_GPIO_Port,DO_305_Feed_y_Pin,GPIO_PIN_SET);  //cluch engadement
      
      
      break;
    case 1:
      if (limit_switches&1){
        feed_motion=0;
      } else{
        HAL_GPIO_WritePin(led_X_lock_m_GPIO_Port,led_X_lock_m_Pin,GPIO_PIN_SET);
        HAL_GPIO_WritePin(DO_308_Clamp_x_GPIO_Port,DO_308_Clamp_x_Pin,GPIO_PIN_SET);
        HAL_GPIO_WritePin(DO_304_Feed_x_GPIO_Port,DO_304_Feed_x_Pin,GPIO_PIN_RESET);  //cluch engadement
        HAL_GPIO_WritePin(DO_306_Feed_z_GPIO_Port,DO_306_Feed_z_Pin,GPIO_PIN_SET);  //cluch engadement
        HAL_GPIO_WritePin(DO_305_Feed_y_GPIO_Port,DO_305_Feed_y_Pin,GPIO_PIN_SET);  //cluch engadement
      }
      break;
    case 2:
      if (limit_switches&2){
        feed_motion=0;
      } else{
        HAL_GPIO_WritePin(led_X_lock_m_GPIO_Port,led_X_lock_m_Pin,GPIO_PIN_SET);
        HAL_GPIO_WritePin(DO_308_Clamp_x_GPIO_Port,DO_308_Clamp_x_Pin,GPIO_PIN_SET);
        HAL_GPIO_WritePin(DO_304_Feed_x_GPIO_Port,DO_304_Feed_x_Pin,GPIO_PIN_RESET);  //cluch engadement
        HAL_GPIO_WritePin(DO_306_Feed_z_GPIO_Port,DO_306_Feed_z_Pin,GPIO_PIN_SET);  //cluch engadement
        HAL_GPIO_WritePin(DO_305_Feed_y_GPIO_Port,DO_305_Feed_y_Pin,GPIO_PIN_SET);  //cluch engadement        
      }
      break;
    case 3:
      if (limit_switches&4){
        feed_motion=0;
      } else {        
        HAL_GPIO_WritePin(led_Y_lock_m_GPIO_Port,led_Y_lock_m_Pin,GPIO_PIN_SET);
        HAL_GPIO_WritePin(DO_310_Clamp_y_GPIO_Port,DO_310_Clamp_y_Pin,GPIO_PIN_SET);
        HAL_GPIO_WritePin(DO_305_Feed_y_GPIO_Port,DO_305_Feed_y_Pin,GPIO_PIN_RESET);  //cluch engadement     
        HAL_GPIO_WritePin(DO_304_Feed_x_GPIO_Port,DO_304_Feed_x_Pin,GPIO_PIN_SET);  //cluch engadement
        HAL_GPIO_WritePin(DO_306_Feed_z_GPIO_Port,DO_306_Feed_z_Pin,GPIO_PIN_SET);  //cluch engadement
      }
      break;   
    case 4:
      if (limit_switches&8){
        feed_motion=0;
      } else {                
        HAL_GPIO_WritePin(led_Y_lock_m_GPIO_Port,led_Y_lock_m_Pin,GPIO_PIN_SET);
        HAL_GPIO_WritePin(DO_310_Clamp_y_GPIO_Port,DO_310_Clamp_y_Pin,GPIO_PIN_SET);
        HAL_GPIO_WritePin(DO_305_Feed_y_GPIO_Port,DO_305_Feed_y_Pin,GPIO_PIN_RESET);  //cluch engadement      
        HAL_GPIO_WritePin(DO_304_Feed_x_GPIO_Port,DO_304_Feed_x_Pin,GPIO_PIN_SET);  //cluch engadement
        HAL_GPIO_WritePin(DO_306_Feed_z_GPIO_Port,DO_306_Feed_z_Pin,GPIO_PIN_SET);  //cluch engadement        
      }
      break;
    case 5:
      if (limit_switches&16){
        feed_motion=0;
      } else {                
        HAL_GPIO_WritePin(led_Z_lock_m_GPIO_Port,led_Z_lock_m_Pin,GPIO_PIN_SET);
        HAL_GPIO_WritePin(DO_312_Clamp_z_GPIO_Port,DO_312_Clamp_z_Pin,GPIO_PIN_SET);  
        HAL_GPIO_WritePin(DO_306_Feed_z_GPIO_Port,DO_306_Feed_z_Pin,GPIO_PIN_RESET); //cluch engadement     
        HAL_GPIO_WritePin(DO_305_Feed_y_GPIO_Port,DO_305_Feed_y_Pin,GPIO_PIN_SET);  //cluch engadement      
        HAL_GPIO_WritePin(DO_304_Feed_x_GPIO_Port,DO_304_Feed_x_Pin,GPIO_PIN_SET);  //cluch engadement        
      }  
      break;   
    case 6:
      if (limit_switches&32){
        feed_motion=0;
      } else {             
        HAL_GPIO_WritePin(led_Z_lock_m_GPIO_Port,led_Z_lock_m_Pin,GPIO_PIN_SET);
        HAL_GPIO_WritePin(DO_312_Clamp_z_GPIO_Port,DO_312_Clamp_z_Pin,GPIO_PIN_SET);  
        HAL_GPIO_WritePin(DO_306_Feed_z_GPIO_Port,DO_306_Feed_z_Pin,GPIO_PIN_RESET);  //cluch engadement   
        HAL_GPIO_WritePin(DO_305_Feed_y_GPIO_Port,DO_305_Feed_y_Pin,GPIO_PIN_SET);  //cluch engadement      
        HAL_GPIO_WritePin(DO_304_Feed_x_GPIO_Port,DO_304_Feed_x_Pin,GPIO_PIN_SET);  //cluch engadement               
      }
      break;        
    }
    // feed speed I_M4 (скользящее среднее по 3 измерениям без циклов)
    feed_sp_buf[0] = feed_sp_buf[1];
    feed_sp_buf[1] = feed_sp_buf[2];
    feed_sp_buf[2] = (dma[1] >= 4096U) ? 0U : dma[1];

    I_M4_buf[0] = I_M4_buf[1];
    I_M4_buf[1] = I_M4_buf[2];
    I_M4_buf[2] = (dma[3] >= 4096U) ? 0U : dma[3];

    feed_sp_temp = (uint16_t)(feed_sp_buf[0] + feed_sp_buf[1] + feed_sp_buf[2]);
    I_M4_temp    = (uint16_t)(I_M4_buf[0]    + I_M4_buf[1]    + I_M4_buf[2]);

    I_M4 = I_M4_temp / 12U; // 0-1024 (при 12-битном АЦП: 3 * 4095 / 12 ≈ 1023)
    if (HAL_GPIO_ReadPin(DI_91_S19_m_GPIO_Port, DI_91_S19_m_Pin) == GPIO_PIN_SET)
    {
      feed_speed_sp = feed_sp_temp / 120U; // 0-1000
      HAL_GPIO_WritePin(led_2t_m_GPIO_Port, led_2t_m_Pin, GPIO_PIN_RESET);
    }
    else
    {
      feed_speed_sp = feed_sp_temp / 12U;  // 0-1000
      HAL_GPIO_WritePin(led_2t_m_GPIO_Port, led_2t_m_Pin, GPIO_PIN_SET);
    }
    if (HAL_GPIO_ReadPin(DI_92_S20_m_GPIO_Port, DI_92_S20_m_Pin) == GPIO_PIN_SET)
    {
      feed_speed_sp = Feed_Fast_SP;
    }
    
    //----------------------------------------//
    
    // gripe instrument
    if ((HAL_GPIO_ReadPin(S11Gripe_GPIO_Port,S11Gripe_Pin)==GPIO_PIN_SET)&&(M1_motion==0)&&(feed_motion==0))
    {
      HAL_GPIO_WritePin(DO_51_K6_GPIO_Port,DO_51_K6_Pin,GPIO_PIN_RESET);
    } else{
      HAL_GPIO_WritePin(DO_51_K6_GPIO_Port,DO_51_K6_Pin,GPIO_PIN_SET);
    }
    if ((HAL_GPIO_ReadPin(S12ungrip_GPIO_Port,S12ungrip_Pin)==GPIO_PIN_SET)&&(M1_motion==0)&&(feed_motion==0))
    {
      HAL_GPIO_WritePin(DO_63_K7_GPIO_Port,DO_63_K7_Pin,GPIO_PIN_RESET);
    } else{
      HAL_GPIO_WritePin(DO_63_K7_GPIO_Port,DO_63_K7_Pin,GPIO_PIN_SET);
    }        
    //----------------------------------------//
    
    
    
    // M1 on off, rocking motion
    M1_on.pos_previous=M1_on.pos_current;
    M1_on.pos_current=HAL_GPIO_ReadPin(DI_34_S7_m_GPIO_Port,DI_34_S7_m_Pin);
    if ((HAL_GPIO_ReadPin(S6Gearbox_GPIO_Port,S6Gearbox_Pin)==GPIO_PIN_SET)&&error_my==0)
    {
      
      if ((M1_on.pos_previous==GPIO_PIN_SET)&&(M1_on.pos_current==GPIO_PIN_RESET)&&(M1_motion==0))  
      { 
        if (HAL_GPIO_ReadPin(DI_34_S8_m_GPIO_Port,DI_34_S8_m_Pin)==GPIO_PIN_SET){
          M1_motion=1;
        } else{
          M1_motion=2;
        }
      }   
    } 
    
    Rocking_btn.pos_previous=Rocking_btn.pos_current;
    Rocking_btn.pos_current=HAL_GPIO_ReadPin(S2rocking_GPIO_Port,S2rocking_Pin);
    if ((Rocking_btn.pos_previous==GPIO_PIN_SET)&&(Rocking_btn.pos_current==GPIO_PIN_RESET)&&(error_my==0)&&(M1_motion==0))
    {
      M1_motion=3;  // zero when over (time based)
    }
    M1_off.pos_previous=M1_off.pos_current;
    M1_off.pos_current=HAL_GPIO_ReadPin(DI_29_S5_m_GPIO_Port,DI_29_S5_m_Pin);
    if ((M1_off.pos_previous==GPIO_PIN_SET)&&(M1_off.pos_current==GPIO_PIN_RESET)&&(M1_motion==1||M1_motion==2))  
    {
      M1_motion=4;
    }
    //----------------------------------------//
    
    
    // pumps xyiamps error blocks everithyng    
    if (error_my==0){
      
      if (oil_pump_state!=0)
      {
        HAL_GPIO_WritePin(Q2_GPIO_Port,Q2_Pin,GPIO_PIN_RESET);
        HAL_GPIO_WritePin(led_oil_GPIO_Port,led_oil_Pin,GPIO_PIN_RESET);
      }else{
        oil_pump_state=0;
        HAL_GPIO_WritePin(Q2_GPIO_Port,Q2_Pin,GPIO_PIN_SET);
        HAL_GPIO_WritePin(led_oil_GPIO_Port,led_oil_Pin,GPIO_PIN_SET);
      }
      //----------------------------------------//
      // coolant pump on
      if (HAL_GPIO_ReadPin(DI_63_S9_m_GPIO_Port,DI_63_S9_m_Pin)==GPIO_PIN_SET)
      {
        HAL_GPIO_WritePin(Q5_GPIO_Port,Q5_Pin,GPIO_PIN_RESET);
      } else {
        HAL_GPIO_WritePin(Q5_GPIO_Port,Q5_Pin,GPIO_PIN_SET);
      }
      //----------------------------------------//
      HAL_GPIO_WritePin(led_error_m_GPIO_Port,led_error_m_Pin, GPIO_PIN_SET);
      
      
    }else{
      M1_motion=0;
      feed_speed_sp=0;
      HAL_GPIO_WritePin(Q5_GPIO_Port,Q5_Pin,GPIO_PIN_SET);
      HAL_GPIO_WritePin(Q2_GPIO_Port,Q2_Pin,GPIO_PIN_SET);
      HAL_GPIO_WritePin(led_oil_GPIO_Port,led_oil_Pin,GPIO_PIN_SET);
      HAL_GPIO_WritePin(led_Temper_GPIO_Port,led_Temper_Pin, GPIO_PIN_SET);
      HAL_GPIO_WritePin(led_error_m_GPIO_Port,led_error_m_Pin, GPIO_PIN_RESET);
    }
    
    
    
    osDelay(50);  //20hz
    
    Deblock_btn.pos_previous=Deblock_btn.pos_current;
    Deblock_btn.pos_current=HAL_GPIO_ReadPin(DI_88_S16_m_GPIO_Port,DI_88_S16_m_Pin);
    if ((Deblock_btn.pos_previous==GPIO_PIN_SET)&&(Deblock_btn.pos_current==GPIO_PIN_RESET))  
    {
      error_my=0;
    }    
    
    //frequency check if interrupts not work and RPS less then 1 Reverse per/SEC motor max RPM 4000/60= 66 rps
    if ((TIM2->CNT)>10000)
    {
      TIM2->CNT=0;
      first_intrrupt=1;
    }
  }
  /* USER CODE END StartMainTask */
}

/* USER CODE BEGIN Header_StartComunication */
/**
* @brief Function implementing the Comunication thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartComunication */
void StartComunication(void *argument)
{
  /* USER CODE BEGIN StartComunication */
  char Ch232[128] = {0};
  HAL_UART_StateTypeDef state_uart;

  /* Infinite loop */
  for (;;)
  {
    osDelay(100);

    if (error_my != 0U)
    {
      HAL_GPIO_TogglePin(led_manual_GPIO_Port, led_manual_Pin);
    }
    else
    {
      HAL_GPIO_WritePin(led_manual_GPIO_Port, led_manual_Pin, GPIO_PIN_SET);
    }

#if Comissioning == 1
    state_uart = HAL_UART_GetState(&huart4);
    if ((state_uart & HAL_UART_STATE_BUSY_TX) == 0U)
    {
      int len = snprintf(
          Ch232,
          sizeof(Ch232),
          "SP-%u FRQ-%lu IM4-%u FdMtn-%u err-0x%04X Pol-%u\r\n",
          (unsigned)feed_speed_sp,
          (unsigned long)Freq_TIM2,
          (unsigned)I_M4,
          (unsigned)feed_motion,
          (unsigned)error_my,
          (unsigned)polyarity);

      if (len > 0)
      {
        uint16_t tx_len = (len < (int)sizeof(Ch232)) ? (uint16_t)len : (uint16_t)(sizeof(Ch232) - 1U);
        HAL_GPIO_WritePin(RE_DE_GPIO_Port, RE_DE_Pin, GPIO_PIN_SET); // transmit
        HAL_UART_Transmit_DMA(&huart4, (uint8_t *)Ch232, tx_len);
      }
    }
#endif
  }
  /* USER CODE END StartComunication */
}

/* USER CODE BEGIN Header_StartFeed */
/**
* @brief Function implementing the feed thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartFeed */
void StartFeed(void *argument)
{
  /* USER CODE BEGIN StartFeed */
  uint8_t startuem=0, M1_motion_prev=0,iter,feed_motion_prev=0; 
  uint16_t i=0, Freqency;  //frequency 0-1000 -0 RPM 1000-4000 RPM
  int16_t errorsold1[200]={0};
  int16_t  Error1;
  int32_t regD1=0,regP1=0,regI1=0,PID1;
  /* Infinite loop */
  for(;;)
  {
    //--rocking motion actually not rocking---//
    if ((M1_motion==3)&&(i<Roking_time)){     
      HAL_GPIO_WritePin(Q8_GPIO_Port,Q8_Pin, GPIO_PIN_SET); //shunt  
      HAL_GPIO_WritePin(Q4_GPIO_Port,Q4_Pin, GPIO_PIN_SET);  
      HAL_GPIO_WritePin(Q3_GPIO_Port,Q3_Pin, GPIO_PIN_RESET);
      HAL_GPIO_WritePin(Q6_GPIO_Port,Q6_Pin, GPIO_PIN_SET);
      PWM_M1=1000-M1_start_PWM;  
      i++;
    }else if((M1_motion==3)&&(i>=Roking_time))
    {
      HAL_GPIO_WritePin(Q4_GPIO_Port,Q4_Pin, GPIO_PIN_SET);  
      HAL_GPIO_WritePin(Q3_GPIO_Port,Q3_Pin, GPIO_PIN_SET);
      HAL_GPIO_WritePin(Q6_GPIO_Port,Q6_Pin, GPIO_PIN_SET);
      HAL_GPIO_WritePin(Q8_GPIO_Port,Q8_Pin, GPIO_PIN_SET); //shunt  
      PWM_M1=1000;      
      M1_motion=0;
      i=0;
    }
    //----------------------------------------//   
    
    //---M1 left right------------------------//
    if (M1_motion==1&&M1_motion_prev==0) //right
    {
      i=0;
      PWM_M1=1000;  
      HAL_GPIO_WritePin(Q4_GPIO_Port,Q4_Pin, GPIO_PIN_SET);  
      HAL_GPIO_WritePin(Q3_GPIO_Port,Q3_Pin, GPIO_PIN_RESET);
      HAL_GPIO_WritePin(Q6_GPIO_Port,Q6_Pin, GPIO_PIN_SET);
      startuem=1;
    }    
    if (M1_motion==2&&M1_motion_prev==0)  //left
    {
      i=0;
      PWM_M1=1000;  
      HAL_GPIO_WritePin(Q4_GPIO_Port,Q4_Pin, GPIO_PIN_RESET);  
      HAL_GPIO_WritePin(Q3_GPIO_Port,Q3_Pin, GPIO_PIN_SET);
      HAL_GPIO_WritePin(Q6_GPIO_Port,Q6_Pin, GPIO_PIN_SET);
      startuem=1;
    }    
    if(startuem==1&&i<Acceleration_time)
    {
      
      PWM_M1=1000-M1_start_PWM-(600/Acceleration_time)*i;  //max 90%
      i++;
    }else if(startuem==1&&i>=Acceleration_time) {
      i=0;
      PWM_M1=0;
      startuem=0;
      HAL_GPIO_WritePin(Q8_GPIO_Port,Q8_Pin, GPIO_PIN_RESET); //shunt  
    }
    //----------------------------------------//
    
    //---M1 brake------------------------//
    if ((M1_motion_prev==1||M1_motion_prev==2)&&M1_motion==4)
    {
      i=0;
      PWM_M1=1000;  
      HAL_GPIO_WritePin(Q4_GPIO_Port,Q4_Pin, GPIO_PIN_SET);  
      HAL_GPIO_WritePin(Q3_GPIO_Port,Q3_Pin, GPIO_PIN_SET);
      HAL_GPIO_WritePin(Q8_GPIO_Port,Q8_Pin, GPIO_PIN_SET); //shunt  
    }
    if (M1_motion==4&&i<Brake_time)
    {
      HAL_GPIO_WritePin(Q6_GPIO_Port,Q6_Pin, GPIO_PIN_RESET);
      i++;
    }else if((M1_motion==4)&&(i>=Brake_time))
    {
      HAL_GPIO_WritePin(Q6_GPIO_Port,Q6_Pin, GPIO_PIN_SET);
      i=0;
      M1_motion=0;
    }
    //----------------------------------------//    
    
    //----------NA VSYAKII SLYCHAI---------//
    if (M1_motion==0)
    {
      i=0;
      PWM_M1=1000;  
      HAL_GPIO_WritePin(Q4_GPIO_Port,Q4_Pin, GPIO_PIN_SET);  
      HAL_GPIO_WritePin(Q3_GPIO_Port,Q3_Pin, GPIO_PIN_SET);
      HAL_GPIO_WritePin(Q6_GPIO_Port,Q6_Pin, GPIO_PIN_SET);
      HAL_GPIO_WritePin(Q8_GPIO_Port,Q8_Pin, GPIO_PIN_SET); //shunt  
      startuem=0;
    }
    //-------------------------------------//
    
    
    //-------------------------FEED-----------------------------//
    if (Freq_TIM2>10000){
      Freq_TIM2=10000;
    }else if (Freq_TIM2<130){
      error_my|=ERR_FREQ_HIGH; //very hight frequency 
    }
    Freqency=(uint16_t)(1000-Freq_TIM2/10); //os    
    //enable
    if (feed_motion==0){
      HAL_GPIO_WritePin(Q7_GPIO_Port,Q7_Pin, GPIO_PIN_SET); 
      if (feed_motion_prev!=0){
          memset(errorsold1, 0, sizeof(errorsold1));
      }
    }else{
      HAL_GPIO_WritePin(Q7_GPIO_Port,Q7_Pin, GPIO_PIN_RESET); 
      //-------------------pid1------------------------------------------//   
      Error1=feed_speed_sp-Freqency;    //0-1000 zadanie 16-1003 feedback
      regI1=0;
      for (iter=0; iter<199; iter++)  
      {
        regI1=regI1+errorsold1[iter];
      } 
      regP1=Error1*P1;  
      regI1 =(I1>0)? (regI1 + Error1)*I1:0; 
      regD1=(Error1-errorsold1[0])*D1*20; //becouse dt is 0.05
      if (regD1<(-10000))
      {
        regD1=(-10000);
      }
      if (regD1>(10000))
      {
        regD1=(10000);
      }
      if (regI1<(-10000))
      {
        regI1=(-10000);
      }
      if (regI1>(10000))
      {
        regI1=(10000);
      }

      iter=199;
      while(iter)
      {
        iter--;
        errorsold1[iter+1]=errorsold1[iter];
        
      } 
      errorsold1[0]=Error1;
      if ((Error1>=dead_zone1)||(dead_zone1==0)||(Error1<=(dead_zone1*(-1))) )  
      {
        
        if (direct_pid==0){
          PID1=regP1+regI1+regD1;
        }else{
          PID1=(regP1+regI1+regD1)*(-1);
        }
        if (PID1<0)
        {
          PID1=0;
        }
        if (PID1>=10000)
        {
          PID1=10000;
        }
        if(I_M4<Hi_Current_lim)  //current limit
        {
          PWM_M4=1999-PID1/10; //output
        }else if((I_M4>=Hi_Current_lim)&&(PWM_M4<1990))
        {
          PWM_M4=PWM_M4+10;
        }
        
      }
      
      if (I_M4>Hi_Current_error){
        error_my|=ERR_CURRENT_HI; //very hight currnet 
      }    
      //---------------------------------------------------------//          
      
    }
    
    if ((polyarity==1)&&(HAL_GPIO_ReadPin(tacho_dir_right_GPIO_Port,tacho_dir_right_Pin)==GPIO_PIN_SET)&&(I_M4>Rotation_lim))//left and actual right
    {
      error_my|=ERR_DIR_LEFT; //something wrong with direction left 
    }
    if ((polyarity==0)&&(HAL_GPIO_ReadPin(tacho_dir_left_GPIO_Port,tacho_dir_left_Pin)==GPIO_PIN_SET)&&(I_M4>Rotation_lim))
    {
      error_my|=ERR_DIR_RIGHT; //something wrong with direction right
    }
    
    //----------------------------------------------------------//
    osDelay(5);  //200 hz
    M1_motion_prev=M1_motion;
    feed_motion_prev=feed_motion;
  }  
  /* USER CODE END StartFeed */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

