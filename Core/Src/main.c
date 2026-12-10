/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
#include <string.h>
#include "buttons.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#define DEBUG_STANDALONE 0

// 1 = hardware bring-up: both LIN transceivers TX a test frame every 1s
// (check with a scope on LIN1/LIN2 pins), CRUISE_OUT / IO_OUT toggles at
// 1.0 Hz. Takes priority over DEBUG_STANDALONE. Set to 0 for any other build.
#define HW_BRINGUP_TEST 0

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
IWDG_HandleTypeDef hiwdg;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */

uint8_t buttonData[BUTTONS_LEN];
uint8_t statusData[STATUS_LEN];
uint8_t tempData[TEMP_LEN];
uint8_t buttonBuf[BUTTONS_LEN];
uint8_t statusBuf[STATUS_LEN];
uint8_t tempBuf[TEMP_LEN];
uint8_t diagRqBuf[DIAG_RQ_LEN];
HAL_StatusTypeDef sendResult;
HAL_StatusTypeDef readResult;

volatile uint8_t needButtonsRefresh = 0;
volatile uint8_t needTempRefresh = 0;
volatile uint8_t needBacklightRefresh = 0;

volatile uint8_t hornPressed = 0;
volatile uint8_t cruiseOutState = 0;

#if DEBUG_STANDALONE
volatile uint8_t dbgIoInLevel = 0;
volatile uint8_t dbgHornLevel = 0;
volatile uint8_t dbgIoOutLevel = 0;
#endif

#if HW_BRINGUP_TEST
volatile uint32_t dbgTestLoopCount = 0;   // increments once per 500ms tick - proves the loop is alive
volatile uint32_t dbgTestFrameCount = 0;  // increments once per LIN frame sent (both transceivers)
volatile HAL_StatusTypeDef dbgLin1TxStatus = HAL_OK; // last HAL_UART_Transmit return code on LIN1
volatile HAL_StatusTypeDef dbgLin2TxStatus = HAL_OK; // last HAL_UART_Transmit return code on LIN2
#endif

volatile uint32_t dbgBreakCount = 0;
volatile uint32_t dbgSyncOkCount = 0;
volatile uint32_t dbgIdCount = 0;
volatile uint8_t  dbgLastId = 0;
volatile uint32_t dbgIdButtons = 0;
volatile uint32_t dbgIdStatus = 0;
volatile uint32_t dbgIdTemp = 0;
volatile uint32_t dbgIdDiag = 0;
volatile uint32_t dbgIdUnknown = 0;
volatile uint32_t dbgWheelPollOk = 0;
volatile uint32_t dbgWheelPollFail = 0;
volatile uint8_t  dbgWheelBytesGot = 0;
volatile uint8_t  dbgWheelRaw[9] = {0};
volatile uint8_t  dbgPqOut[9] = {0};
volatile uint8_t  dbgSlaveStateSnapshot = 0;

#if DEBUG_STANDALONE
volatile uint8_t debugButtonFrame[9] = {0};
#endif

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_IWDG_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
LIN_State slaveState = LIN_RECEIVING_BREAK;

/* ---- LAB: manual 0x4C reply + 0xCF poll of the wheel ---- */
volatile uint8_t  lab4cEn = 0;          // 1 = answer the car's 0x4C polls
volatile uint8_t  lab4cLen = 4;         // data bytes (1..8), CRC is appended automatically
volatile uint8_t  lab4cData[8] = {0xE8,0x00,0x80,0x60,0,0,0,0};
volatile uint8_t  lab4cTx[9];           // what was actually sent (data + CRC)
volatile uint8_t  lab4cIncIdx = 0;      // 0 = off; 1..8 = auto-increment this data byte on every poll
volatile uint8_t  lab4cIncStep = 1;
volatile uint32_t lab4cSent = 0;
volatile uint32_t labIdHist[64];        // how often the car polled each ID (index = ID without parity)

volatile uint8_t  labPollCF = 1;        // 1 = poll 0xCF on the wheel (needed for cruise buttons)

/* ---- Cruise: live 0x4C frame for the car ----
   The BCM (gateway mode, coding) forwards these 4 bytes unchanged to CAN 0x38A
   (GRA_Neu), so the frame must already be a valid GRA_Neu for the stock EDC16:
   [0] checksum = [1] ^ [2] ^ [3]                         -> filled in the ISR
   [1] bit0 Hauptschalter (Main), bit1 Abbrechen (Cancel),
       bit2 Down_kurz ("-"), bit3 Up_kurz ("+")
   [2] bit0 Neu_Setzen (SET), bit1 Recall (RES),
       bits2-3 Sender, bits4-7 counter                    -> counter filled in the ISR
   [3] 0x00: Typ_Hauptschalt = 0 (latching main switch), no error bits.
       Keep bit4/bit6 at 0: the BCM drops them, the checksum would no longer match.
   GRA_SENDER 1: SET/RES/+/- are separate functions (lever type 3 in EDC16).
   GRA_SENDER 3: "-" = SET/decelerate, "+" = RES/accelerate (lever type 7, the
                 behaviour you had with the patched EDC16). */
#define GRA_SENDER  1
volatile uint8_t  cruise4c[4] = {0x00, 0x00, (GRA_SENDER << 2), 0x00};
volatile uint8_t  cruise4cEn = 1;       // 1 = answer 0x4C with the live frame
volatile uint8_t  cruiseIgnoreCrc = 0;  // 1 = accept 0xCF even if its CRC does not match (diagnostics)

/* O/I button (separate wire, PB10) behaves like in the T6 manual:
   - system off + press            -> ON (Main)
   - system on + short press       -> Cancel pulse (temporary off, speed stays stored)
   - two short presses in a row    -> OFF (Main off)
   - hold >= CRUISE_LONG_MS        -> OFF (Main off) */
#define CRUISE_CANCEL_MS   300   // length of the Cancel pulse after a short O/I press
#define CRUISE_DOUBLE_MS   800   // max time between two short presses (release to release)
#define CRUISE_LONG_MS    1000   // hold time for "off in any mode"

volatile uint32_t cruiseCancelUntil = 0;     // Cancel is asserted in 0x4C until this tick (ms)
/* Long O/I press: the button itself keeps 12V on the BCM/EDC16 line while it is held,
   so Main must stay 1 (and PB1 on) until release, otherwise EDC16 sees pin=1/CAN=0 -> E45.
   While this flag is set Cancel is sent (cruise disengages at once); Main and PB1
   are switched off on release, together with the button's own 12V. */
volatile uint8_t  cruiseOffPending = 0;

static void Cruise_SetMain(uint8_t on)
{
	cruiseOutState = on;
	if (!on) { cruiseCancelUntil = 0; cruiseOffPending = 0; }
	cruise4c[1] = on ? (uint8_t)(cruise4c[1] | 0x01) : 0x00;   // Main bit to the next 0x4C reply right away
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, on ? GPIO_PIN_SET : GPIO_PIN_RESET);   // 12V/0V mirror of Main
#if DEBUG_STANDALONE
	dbgIoOutLevel = on;
#endif
}

static void Cruise_Build(uint8_t cf)
{
	uint8_t b1 = cruiseOutState ? 0x01 : 0x00;   // Main Switch = our O/I state (same as the 12V on PB1)
	uint8_t b2 = (GRA_SENDER << 2);              // Sender; counter is added in the ISR
#if GRA_SENDER == 3
	if (cf == 0x81 || cf == 0x84) b1 |= 0x04;    // SET and "-"  -> Down_kurz (SET / decelerate)
	if (cf == 0x82 || cf == 0x88) b1 |= 0x08;    // "+" and RES  -> Up_kurz   (RES / accelerate)
#else
	if (cf == 0x81) b2 |= 0x01;                  // SET -> Neu_Setzen
	if (cf == 0x88) b2 |= 0x02;                  // RES -> Recall
	if (cf == 0x84) b1 |= 0x04;                  // "-" -> Down_kurz (decelerate)
	if (cf == 0x82) b1 |= 0x08;                  // "+" -> Up_kurz   (accelerate)
#endif
	if (buttonBuf[1] == 0x74) b1 |= 0x02;        // Speed limiter button (0x8E byte 1 = 0x74) -> Cancel (while pressed)
	if ((int32_t)(cruiseCancelUntil - HAL_GetTick()) > 0) b1 |= 0x02;   // Cancel pulse from a short O/I press
	if (cruiseOffPending) b1 |= 0x02;            // long O/I press still held -> Cancel until release
	cruise4c[1] = b1;
	cruise4c[2] = b2;
	cruise4c[3] = 0x00;
}
volatile uint8_t  labCF[9];             // last wheel answer to 0xCF
volatile uint8_t  labCFgot = 0;         // bytes received (data + CRC)
volatile uint8_t  labCFcrcOk = 0;       // CRC (with PID 0xCF) matches at length got-1
volatile uint8_t  labCFbase[9];         // reference frame (nothing pressed)
volatile uint8_t  labCFdiff[9];         // bits that ever differed from the reference
volatile uint8_t  labCFreset = 1;       // set to 1 = take a new reference
volatile uint32_t labCFok = 0, labCFfail = 0;

void Lab_PollCF(void)
{
	uint8_t header[2] = { LIN_SYNC_BYTE, 0xCF };
	uint8_t rx[9] = {0};
	HAL_LIN_SendBreak(&huart1);
	HAL_UART_Transmit(&huart1, header, 2, 10);
	__HAL_UART_CLEAR_PEFLAG(&huart1);
	while (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_RXNE))
	{
		volatile uint8_t dump = (uint8_t)(huart1.Instance->DR);
		(void)dump;
	}
	HAL_UART_Receive(&huart1, rx, 9, 30);
	uint8_t got = 9 - (uint8_t)huart1.RxXferCount;
	labCFgot = got;
	if (got < 3) { labCFfail++; Cruise_Build(0x80); return; }   // no answer -> idle
	labCFok++;
	uint8_t pid = 0xCF;
	labCFcrcOk = (LIN_CalcCheckSum(&pid, rx, got - 1) == rx[got - 1]);
	for (uint8_t i = 0; i < 9; i++) labCF[i] = rx[i];
	if (labCFreset)
	{
		for (uint8_t i = 0; i < 9; i++) { labCFbase[i] = rx[i]; labCFdiff[i] = 0; }
		labCFreset = 0;
	}
	for (uint8_t i = 0; i < 9; i++) labCFdiff[i] |= (rx[i] ^ labCFbase[i]);
	Cruise_Build((labCFcrcOk || cruiseIgnoreCrc) ? rx[2] : 0x80);
}

void ProcessInputs(void)
{
	static uint8_t ioStable = 1, ioLast = 1;
	static uint8_t hornStable = 1, hornLast = 1;
	static uint32_t ioT = 0, hornT = 0;
	static uint32_t ioPressT = 0, ioShortT = 0;
	static uint8_t  ioConsumed = 0, ioHaveShort = 0;
	uint32_t now = HAL_GetTick();

	uint8_t io = (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_10) == GPIO_PIN_SET) ? 1 : 0;
#if DEBUG_STANDALONE
	dbgIoInLevel = io;
#endif
	if (io != ioLast) { ioLast = io; ioT = now; }
	else if ((now - ioT) >= 30 && io != ioStable)
	{
		ioStable = io;
		if (ioStable == 0)                              // O/I pressed
		{
			ioPressT = now;
			if (!cruiseOutState)                        // system was off -> switch ON right away
			{
				Cruise_SetMain(1);
				ioConsumed = 1;                         // this press is used up (no short/long action on release)
				ioHaveShort = 0;
			}
			else
			{
				ioConsumed = 0;
			}
		}
		else                                            // O/I released
		{
			if (cruiseOffPending)                       // end of a long press -> OFF now, together with the button's 12V
			{
				Cruise_SetMain(0);
			}
			else if (!ioConsumed)                       // it was a short press
			{
				if (ioHaveShort && (now - ioShortT) <= CRUISE_DOUBLE_MS)
				{
					Cruise_SetMain(0);                  // second short press -> system OFF
					ioHaveShort = 0;
				}
				else
				{
					cruiseCancelUntil = now + CRUISE_CANCEL_MS;   // first short press -> Cancel pulse
					ioShortT = now;
					ioHaveShort = 1;
				}
			}
		}
	}
	if (ioStable == 0 && !ioConsumed && (now - ioPressT) >= CRUISE_LONG_MS)   // long press -> OFF in any mode
	{
		cruiseOffPending = 1;                           // Cancel now; Main + PB1 off on release (see above)
		ioConsumed = 1;
		ioHaveShort = 0;
	}

	uint8_t h = (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_11) == GPIO_PIN_SET) ? 1 : 0;
#if DEBUG_STANDALONE
	dbgHornLevel = h;
#endif
	if (h != hornLast) { hornLast = h; hornT = now; }
	else if ((now - hornT) >= 20 && h != hornStable)
	{
		hornStable = h;
		hornPressed = (hornStable == 0) ? 1 : 0;
		mqbToPq(buttonBuf, buttonData);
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

  HAL_Init();

  /* USER CODE BEGIN Init */
	
  /* USER CODE END Init */

  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  MX_GPIO_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_IWDG_Init();
  /* USER CODE BEGIN 2 */
	
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_SET);
	
	__HAL_UART_ENABLE_IT(&huart2, UART_IT_LBD);
	__HAL_UART_ENABLE_IT(&huart2, UART_IT_RXNE);
	__HAL_UART_DISABLE_IT(&huart1, UART_IT_LBD);
	HAL_NVIC_DisableIRQ(USART1_IRQn);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

#if HW_BRINGUP_TEST

  uint32_t lastToggle = 0;
  uint8_t ioState = 0;
  uint8_t testCounter = 0;

  while (1)
  {
    uint32_t now = HAL_GetTick();
    if (now - lastToggle >= 500) // 500ms half-period -> 1.0 Hz square wave on CRUISE_OUT / IO_OUT
    {
      lastToggle = now;
      ioState ^= 1;
      dbgTestLoopCount++; // Watch: if this doesn't move, the loop isn't running - check Run/breakpoints first

      HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, ioState ? GPIO_PIN_SET : GPIO_PIN_RESET);

      if (ioState) // once per full 1s cycle, fire a test LIN frame on both transceivers
      {
        uint8_t testId = 0x11;
        uint8_t testData[8] = { testCounter, 0,0,0,0,0,0,0 };
        uint8_t chk = LIN_CalcCheckSum(&testId, testData, 8);
        uint8_t hdr[2] = { LIN_SYNC_BYTE, testId };

        // LIN1 - wheel side
        HAL_LIN_SendBreak(&huart1);
        dbgLin1TxStatus = HAL_UART_Transmit(&huart1, hdr, 2, 10);
        HAL_UART_Transmit(&huart1, testData, 8, 10);
        HAL_UART_Transmit(&huart1, &chk, 1, 10);

        // LIN2 - car side
        HAL_LIN_SendBreak(&huart2);
        dbgLin2TxStatus = HAL_UART_Transmit(&huart2, hdr, 2, 10);
        HAL_UART_Transmit(&huart2, testData, 8, 10);
        HAL_UART_Transmit(&huart2, &chk, 1, 10);

        testCounter++;
        dbgTestFrameCount++; // Watch: should increment once per second alongside dbgTestLoopCount
      }

      HAL_IWDG_Refresh(&hiwdg);
    }
  }

#elif DEBUG_STANDALONE

  while (1)
  {
		ProcessInputs();

		uint8_t lightData[4] = { 0xFF, 0xFF, 0x00, 0x00 };
		SendBacklightToWheel(lightData, 4);

		HAL_Delay(20);

		RefreshButtonsFromWheel();

		memcpy((void*)debugButtonFrame, buttonBuf, 9);

		if (labPollCF) Lab_PollCF();

		HAL_Delay(80);
		HAL_IWDG_Refresh(&hiwdg);
  }

#else

	uint32_t lastHeartbeat = 0;

  while (1)
  {
		ProcessInputs();

		dbgSlaveStateSnapshot = (uint8_t)slaveState;

		uint32_t now = HAL_GetTick();
		if (now - lastHeartbeat >= 500)
		{
			lastHeartbeat = now;
		}

		if (labPollCF)
		{
			static uint32_t tCF = 0;
			if (HAL_GetTick() - tCF >= 50) { tCF = HAL_GetTick(); Lab_PollCF(); }
		}

		if (needBacklightRefresh)
		{
			needBacklightRefresh = 0;
			uint8_t mqbLight[4];
			mqbLight[0] = statusData[0];
			mqbLight[1] = 0x81;
			mqbLight[2] = 0x64;
			mqbLight[3] = 0x40;
			SendBacklightToWheel(mqbLight, 4);
		}
		if (needButtonsRefresh)
		{
			needButtonsRefresh = 0;
			RefreshButtonsFromWheel();
		}
		if (needTempRefresh)
		{
			needTempRefresh = 0;
			RefreshTempFromWheel();
		}
  }

#endif

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_LSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI_DIV2;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL16;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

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

/**
  * @brief IWDG Initialization Function
  * @param None
  * @retval None
  */
static void MX_IWDG_Init(void)
{
  hiwdg.Instance = IWDG;
  hiwdg.Init.Prescaler = IWDG_PRESCALER_32;
  hiwdg.Init.Reload = 1000;
  if (HAL_IWDG_Init(&hiwdg) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 19200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  if (HAL_LIN_Init(&huart1, UART_LINBREAKDETECTLENGTH_11B) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 19200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  if (HAL_LIN_Init(&huart2, UART_LINBREAKDETECTLENGTH_11B) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  HAL_GPIO_WritePin(Led_GPIO_Port, Led_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOA, SLP2_Pin|SLP1_Pin, GPIO_PIN_RESET);

  GPIO_InitStruct.Pin = Led_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(Led_GPIO_Port, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = SLP2_Pin|SLP1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin = GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPIO_PIN_10 | GPIO_PIN_11;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
HAL_StatusTypeDef linSend(UART_HandleTypeDef *huart, uint8_t id, uint8_t data[], uint8_t len)
{
	uint8_t linSync = LIN_SYNC_BYTE;
	uint8_t buf[len + 2];
	buf[0] = linSync;
	buf[1] = id;
	for (int i = 0; i < len; i++)
	{
		buf[i + 2] = data[i];
	}
	HAL_LIN_SendBreak(huart);
	HAL_StatusTypeDef result = HAL_UART_Transmit_IT(huart, buf, len + 2);
	return result;
}

HAL_StatusTypeDef linRead(UART_HandleTypeDef *huart, uint8_t id, uint8_t data[], uint8_t len)
{
	uint8_t linSync = LIN_SYNC_BYTE;
	uint8_t txbuf[2];
	txbuf[0] = linSync;
	txbuf[1] = id;
	HAL_LIN_SendBreak(huart);
	sendResult = HAL_UART_Transmit_IT(huart, txbuf, 2);
	if (sendResult != HAL_OK) {
		return sendResult;
	}
	readResult = HAL_UART_Receive_IT(huart, data, len);
	return readResult;
}

HAL_StatusTypeDef linRequest(UART_HandleTypeDef *huart, uint8_t id)
{
	uint8_t linSync = LIN_SYNC_BYTE;
	uint8_t txbuf[2];
	txbuf[0] = linSync;
	txbuf[1] = id;
	HAL_LIN_SendBreak(huart);
	sendResult = HAL_UART_Transmit_IT(huart, txbuf, 2);
	return sendResult;
}
uint8_t LIN_CalcCheckSum(uint8_t *id, uint8_t *data, uint8_t len)
{
  uint16_t sum = 0;
	sum += *id;
  
  for (uint8_t i = 0; i < len; i++)
  {
    sum += data[i];
  }
  
  while(sum > 0xFF)
  {
    sum -= 0xFF;
  }
  
  sum = 0xFF - sum;
  
  return (uint8_t)sum;
}

void blink(void)
{
	HAL_GPIO_TogglePin(Led_GPIO_Port, Led_Pin);
}

void RefreshButtonsFromWheel(void)
{
	uint8_t linSync = LIN_SYNC_BYTE;
	uint8_t header[2] = { linSync, BUTTONS_ID };
	uint8_t rxBuf[BUTTONS_LEN] = {0};

	HAL_LIN_SendBreak(&huart1);
	HAL_UART_Transmit(&huart1, header, 2, 10);

	__HAL_UART_CLEAR_PEFLAG(&huart1);
	while (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_RXNE))
	{
		volatile uint8_t dump = (uint8_t)(huart1.Instance->DR);
		(void)dump;
	}

	if (HAL_UART_Receive(&huart1, rxBuf, BUTTONS_LEN, 30) == HAL_OK)
	{
		dbgWheelPollOk++;
		memcpy(buttonBuf, rxBuf, BUTTONS_LEN);
		mqbToPq(buttonBuf, buttonData);
		memcpy((void*)dbgWheelRaw, buttonBuf, 9);
		memcpy((void*)dbgPqOut, buttonData, 9);
	}
	else
	{
		dbgWheelPollFail++;
		dbgWheelBytesGot = BUTTONS_LEN - (uint8_t)huart1.RxXferCount;
	}
}

void RefreshTempFromWheel(void)
{
	uint8_t linSync = LIN_SYNC_BYTE;
	uint8_t header[2] = { linSync, TEMP_ID };
	uint8_t rxBuf[TEMP_LEN] = {0};

	HAL_LIN_SendBreak(&huart1);
	HAL_UART_Transmit(&huart1, header, 2, 10);

	__HAL_UART_CLEAR_PEFLAG(&huart1);
	while (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_RXNE))
	{
		volatile uint8_t dump = (uint8_t)(huart1.Instance->DR);
		(void)dump;
	}

	if (HAL_UART_Receive(&huart1, rxBuf, TEMP_LEN, 30) == HAL_OK)
	{
		memcpy(tempBuf, rxBuf, TEMP_LEN);
		memcpy(tempData, tempBuf, TEMP_LEN);
	}
}

void SendBacklightToWheel(uint8_t* data, uint8_t len)
{
	uint8_t linSync = LIN_SYNC_BYTE;
	uint8_t header[2] = { linSync, STATUS_ID };
	uint8_t chkId = STATUS_ID;
	uint8_t checksum = LIN_CalcCheckSum(&chkId, data, len);

	HAL_LIN_SendBreak(&huart1);
	HAL_UART_Transmit(&huart1, header, 2, 10);
	HAL_UART_Transmit(&huart1, data, len, 10);
	HAL_UART_Transmit(&huart1, &checksum, 1, 10);
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}

#ifdef  USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
}
#endif /* USE_FULL_ASSERT */