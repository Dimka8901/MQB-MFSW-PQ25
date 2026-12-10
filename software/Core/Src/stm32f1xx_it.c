/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    stm32f1xx_it.c
  * @brief   Interrupt Service Routines.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2022 STMicroelectronics.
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
#include "stm32f1xx_it.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "main.h"
#include "buttons.h"
#include "string.h"
#include "identification.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN TD */

/* USER CODE END TD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

uint8_t rxByte = 0;
uint8_t diagStr = 0;

uint8_t misc = 0;

uint32_t linSlaveRxCnt = 0;
uint32_t linSlaveTxCnt = 0;

uint32_t txBytes = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/* External variables --------------------------------------------------------*/
extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart2;
/* USER CODE BEGIN EV */

extern LIN_State slaveState;
HAL_StatusTypeDef slaveWrite = HAL_OK;
HAL_StatusTypeDef slaveRead = HAL_OK;

/* USER CODE END EV */

/******************************************************************************/
/*           Cortex-M3 Processor Interruption and Exception Handlers          */
/******************************************************************************/
/**
  * @brief This function handles Non maskable interrupt.
  */
void NMI_Handler(void)
{
  /* USER CODE BEGIN NonMaskableInt_IRQn 0 */

  /* USER CODE END NonMaskableInt_IRQn 0 */
  /* USER CODE BEGIN NonMaskableInt_IRQn 1 */
  while (1)
  {
  }
  /* USER CODE END NonMaskableInt_IRQn 1 */
}

/**
  * @brief This function handles Hard fault interrupt.
  */
void HardFault_Handler(void)
{
  /* USER CODE BEGIN HardFault_IRQn 0 */

  /* USER CODE END HardFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_HardFault_IRQn 0 */
    /* USER CODE END W1_HardFault_IRQn 0 */
  }
}

/**
  * @brief This function handles Memory management fault.
  */
void MemManage_Handler(void)
{
  /* USER CODE BEGIN MemoryManagement_IRQn 0 */

  /* USER CODE END MemoryManagement_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_MemoryManagement_IRQn 0 */
    /* USER CODE END W1_MemoryManagement_IRQn 0 */
  }
}

/**
  * @brief This function handles Prefetch fault, memory access fault.
  */
void BusFault_Handler(void)
{
  /* USER CODE BEGIN BusFault_IRQn 0 */

  /* USER CODE END BusFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_BusFault_IRQn 0 */
    /* USER CODE END W1_BusFault_IRQn 0 */
  }
}

/**
  * @brief This function handles Undefined instruction or illegal state.
  */
void UsageFault_Handler(void)
{
  /* USER CODE BEGIN UsageFault_IRQn 0 */

  /* USER CODE END UsageFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_UsageFault_IRQn 0 */
    /* USER CODE END W1_UsageFault_IRQn 0 */
  }
}

/**
  * @brief This function handles System service call via SWI instruction.
  */
void SVC_Handler(void)
{
  /* USER CODE BEGIN SVCall_IRQn 0 */

  /* USER CODE END SVCall_IRQn 0 */
  /* USER CODE BEGIN SVCall_IRQn 1 */

  /* USER CODE END SVCall_IRQn 1 */
}

/**
  * @brief This function handles Debug monitor.
  */
void DebugMon_Handler(void)
{
  /* USER CODE BEGIN DebugMonitor_IRQn 0 */

  /* USER CODE END DebugMonitor_IRQn 0 */
  /* USER CODE BEGIN DebugMonitor_IRQn 1 */

  /* USER CODE END DebugMonitor_IRQn 1 */
}

/**
  * @brief This function handles Pendable request for system service.
  */
void PendSV_Handler(void)
{
  /* USER CODE BEGIN PendSV_IRQn 0 */

  /* USER CODE END PendSV_IRQn 0 */
  /* USER CODE BEGIN PendSV_IRQn 1 */

  /* USER CODE END PendSV_IRQn 1 */
}

/**
  * @brief This function handles System tick timer.
  */
void SysTick_Handler(void)
{
  /* USER CODE BEGIN SysTick_IRQn 0 */

  /* USER CODE END SysTick_IRQn 0 */
  HAL_IncTick();
  /* USER CODE BEGIN SysTick_IRQn 1 */

  /* USER CODE END SysTick_IRQn 1 */
}

/******************************************************************************/
/* STM32F1xx Peripheral Interrupt Handlers                                    */
/* Add here the Interrupt Handlers for the used peripherals.                  */
/* For the available peripheral interrupt handler names,                      */
/* please refer to the startup file (startup_stm32f1xx.s).                    */
/******************************************************************************/

/**
  * @brief This function handles USART1 global interrupt.
  */
void USART1_IRQHandler(void)
{
  /* USER CODE BEGIN USART1_IRQn 0 */
	
  /* USER CODE END USART1_IRQn 0 */
  HAL_UART_IRQHandler(&huart1);
  /* USER CODE BEGIN USART1_IRQn 1 */
	uint32_t isrflags = huart1.Instance->SR;
    
    if ((isrflags & USART_SR_LBD) != RESET)
    {
      CLEAR_BIT(huart1.Instance->SR, USART_SR_LBD);
    }
		else if ((isrflags & USART_SR_RXNE) != RESET)
		{
			uint16_t temp = huart1.Instance->DR;
			CLEAR_BIT(huart1.Instance->SR, USART_SR_RXNE);
		}
  /* USER CODE END USART1_IRQn 1 */
}

/**
  * @brief This function handles USART2 global interrupt.
  */
void USART2_IRQHandler(void)
{
  /* USER CODE BEGIN USART2_IRQn 0 */

  /* USER CODE END USART2_IRQn 0 */
  HAL_UART_IRQHandler(&huart2);
  /* USER CODE BEGIN USART2_IRQn 1 */
  if (slaveState == LIN_RECEIVING_BREAK)
  {
    uint32_t isrflags = huart2.Instance->SR;
    
    if ((isrflags & USART_SR_LBD) != RESET)
    {
      CLEAR_BIT(huart2.Instance->SR, USART_SR_LBD);
      uint16_t temp = huart2.Instance->DR;
      dbgBreakCount++;
      slaveState = LIN_RECEIVING_SYNC;
      HAL_UART_Receive_IT(&huart2, &rxByte, 1);
    }
  }
}
  /* USER CODE END USART2_IRQn 1 */

/* USER CODE BEGIN 1 */

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
		switch(slaveState)
    { 

			case LIN_SENDING_DATA_TO_MASTER_UART2:
					slaveState = LIN_RECEIVING_BREAK;
					HAL_IWDG_Refresh(&hiwdg);	
					break;
				
      default:
        break;
    }
}



void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
		uint8_t linSync = LIN_SYNC_BYTE;

    switch(slaveState)
    {
      case LIN_RECEIVING_SYNC:
        if (rxByte == LIN_SYNC_BYTE)
        {
          dbgSyncOkCount++;
          slaveState = LIN_RECEIVING_ID;
          HAL_UART_Receive_IT(&huart2, &rxByte, 1);
        }
        else
        {
          slaveState = LIN_RECEIVING_BREAK;
					HAL_IWDG_Refresh(&hiwdg);
        }
        break;
          
      case LIN_RECEIVING_ID:
				dbgIdCount++;
				dbgLastId = rxByte;
				labIdHist[rxByte & 0x3F]++;
				if (rxByte == STATUS_ID)
				{
					dbgIdStatus++;
					slaveState = LIN_RECEIVING_DATA_FROM_MASTER_UART2;
					HAL_UART_Receive_IT(&huart2, statusBuf, STATUS_LEN);
				}
				else if (rxByte == BUTTONS_ID)
				{
					dbgIdButtons++;
					slaveState = LIN_SENDING_DATA_TO_MASTER_UART2; // wait for TxCpltCallback to confirm the transfer really finished
					HAL_UART_Transmit_IT(&huart2, buttonData, BUTTONS_LEN);
					needButtonsRefresh = 1; // actual (blocking) wheel poll happens in main loop
				}
				else if (rxByte == DIAG_RS_ID)
				{
					dbgIdDiag++;
					slaveState = LIN_RECEIVING_BREAK; // diag pass-through disabled in blocking design; count and skip
					HAL_IWDG_Refresh(&hiwdg);
				}
				else if (rxByte == DIAG_ID)
				{
					dbgIdDiag++;
					slaveState = LIN_RECEIVING_BREAK; // diag pass-through disabled in blocking design; count and skip
					HAL_IWDG_Refresh(&hiwdg);
				}
				else if (rxByte == TEMP_ID)
				{
					dbgIdTemp++;
					slaveState = LIN_SENDING_DATA_TO_MASTER_UART2;
					HAL_UART_Transmit_IT(&huart2, tempData, TEMP_LEN + 1);
					needTempRefresh = 1;
				}
				else if (rxByte == 0x4C && (lab4cEn || cruise4cEn))
				{
					uint8_t d[8];
					uint8_t n;
					if (lab4cEn)   // manual override from Watch
					{
						n = lab4cLen;
						if (n < 1) n = 1;
						if (n > 8) n = 8;
						if (lab4cIncIdx >= 1 && lab4cIncIdx <= 8) lab4cData[lab4cIncIdx - 1] += lab4cIncStep;
						for (uint8_t i = 0; i < n; i++) d[i] = lab4cData[i];
					}
					else           // live frame built from the wheel, completed to a valid GRA_Neu
					{
						static uint8_t graCounter = 0;  // GRA_Neu counter, +1 per frame (0..15)
						n = 4;
						d[1] = cruise4c[1];
						d[2] = (uint8_t)((graCounter << 4) | (cruise4c[2] & 0x0F));
						d[3] = cruise4c[3];
						d[0] = (uint8_t)(d[1] ^ d[2] ^ d[3]);   // GRA_Neu checksum
						graCounter = (uint8_t)((graCounter + 1) & 0x0F);
					}
					uint16_t sum = 0x4C;                    // PID is part of the CRC (enhanced)
					for (uint8_t i = 0; i < n; i++) { lab4cTx[i] = d[i]; sum += d[i]; }
					while (sum > 0xFF) sum -= 0xFF;
					lab4cTx[n] = (uint8_t)(0xFF - sum);
					slaveState = LIN_SENDING_DATA_TO_MASTER_UART2;
					if (HAL_UART_Transmit_IT(&huart2, (uint8_t*)lab4cTx, n + 1) != HAL_OK)
					{
						slaveState = LIN_RECEIVING_BREAK;
					}
					lab4cSent++;
				}
				else
				{
					dbgIdUnknown++;
					slaveState = LIN_RECEIVING_BREAK;
					HAL_IWDG_Refresh(&hiwdg);
				}
				break;
								
      case LIN_RECEIVING_DATA_FROM_MASTER_UART2:
        if (rxByte == STATUS_ID)
				{
					memcpy(statusData, statusBuf, STATUS_LEN);
					needBacklightRefresh = 1; // actual (blocking) send to wheel happens in main loop
					slaveState = LIN_RECEIVING_BREAK;
					HAL_IWDG_Refresh(&hiwdg);
				}
				if (rxByte == DIAG_ID)
				{
					loadDiagRequest(diagRqBuf);
					slaveState = LIN_RECEIVING_BREAK;
					HAL_IWDG_Refresh(&hiwdg);
				}
				break;
      
			default:
        break;
    }
 }

/* USER CODE END 1 */