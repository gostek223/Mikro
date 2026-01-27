/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include<stdlib.h>
#include <stdio.h>
#include <stdarg.h>
#include <stdbool.h>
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
I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
//WIELKOSC BUFORA KOLOWEGO
#define BUFFER_SIZE 1000
//ADRES MIKROPROCESORA
#define STM_ADD 0xAD

typedef enum {
	WAIT_FOR_STX = 0,
	COLLECT_FRAME
}State;

//DEKLARACJA I INICJALIZACJA ZMIENNEJ STANU
State aktualny_stan = WAIT_FOR_STX;

//ZNAK POCZĄTKU RAMKI
#define STX 0x02

//ZNAK KONCA RAMKI
#define ETX 0x03

//MAKSYMALNA DLUGOSC RAMKI W ZNAKACH ASCII(surowe znaki przed konwersja ascii-hex)
#define RAW_BUF_LEN 518

#define RAW_BUF_MIN 10
//BUFOR NA ZNAKI ASCII
char raw_buf[RAW_BUF_LEN];

//INDEKS TABLICY SUROWYCH DANYCH
uint16_t raw_idx=0;

//MAKSYMALNA DLUGOSC RAMKI W JUZ GOTOWYCH BAJTACH(po rzutowaniu ascii-hex)
#define HEX_BUF_LEN 259

uint8_t decoded_data[HEX_BUF_LEN];

//FLAGA POMOCNICZA DO CALLBACKU ABY NIE OBCIAZAC FUNKCJI CALLBACKOWEJ
volatile bool new_BMP280_data_ready = false;

//DLUGOSC BUFORA ARCHIWALNEGO
#define ARCH_SIZE 1000

//WARTOSC INTERWALU CZASOWEGO
volatile uint32_t measurement_interval = 1000;

//LICZNIK MILISEKUND
volatile uint32_t ms_counter = 0;

//FLAGA POMIAROWA
volatile bool trigger_measurement=false;

//MASZYNA STANOW I2C
typedef enum{
		I2C_IDLE,           //STAN BEZCZYNNOSCI
	    I2C_MEASURING,      //STAN ODBIORU TEMP/CIS
	    I2C_READING_ID,     //STAN ODBIORU ID
	    I2C_READING_CONFIG, //STAN ODBIORU KONFIGURACJI
	    I2C_INITIALIZING,    //STAN KALIBRACJI SYSTEMU
		I2C_WRITING //STAN WYSYLANIA KOMENDY PO I2C
} I2C_Task_t;

//POZYCJA STARTOWA MASZYNY
volatile I2C_Task_t current_i2c_task = I2C_INITIALIZING;
//BUFOR DO TYMCZASOWEGO PRZECHOWYWANIA DANYCH Z CZUJNIKA(24 bajty bo 12 dig kazdy po 2 bajty)
uint8_t i2c_temp_buffer[24];
//BUFOR NA SUROWE DANE POMIAROWE
uint8_t raw_sensor_data[6];
//STRUKTURA WYKORZYSTYWANA W BUFORZE KOLOWYM
typedef struct{
	int16_t temp;
	uint32_t press;
}Values;
volatile Values archival[ARCH_SIZE];
uint16_t buffer_head = 0;

//ZMIENNE KALIBRACYJNE BMP280
uint16_t dig_T1;
int16_t  dig_T2, dig_T3;
uint16_t dig_P1;
int16_t  dig_P2, dig_P3, dig_P4, dig_P5, dig_P6, dig_P7, dig_P8, dig_P9;
//POMOCNICZNA ZMIENNA
int32_t t_fine;


#define USART_TXBUF_LEN 4096
#define USART_RXBUF_LEN 518
uint8_t USART_TxBuf[USART_TXBUF_LEN];
uint8_t USART_RxBuf[USART_RXBUF_LEN];


__IO int USART_TX_Empty=0;
__IO int USART_TX_Busy=0;
__IO int USART_RX_Empty=0;
__IO int USART_RX_Busy=0;

typedef enum {
    ERR_NONE = 0x00,               // Brak błędu

    //Błędy Wartości Parametrów (C0 - C9)
    ERR_PARAM_VAL_A0 = 0xC0,       // Nieprawidłowa wartość dla A0
    ERR_PARAM_VAL_A4 = 0xC4,       // Nieprawidłowa wartość dla A4
    ERR_PARAM_VAL_A7 = 0xC7,       // Nieprawidłowa wartość dla A7
    ERR_PARAM_VAL_C9 = 0xC9,       // Nieprawidłowa wartość dla C9
	ERR_PARAM_VAL_CA = 0xCA,

    //Błędy Ilości Parametrów (D0 - D9)
    ERR_PARAM_COUNT_A0 = 0xD0,     // Zła ilość parametrów dla A0
    ERR_PARAM_COUNT_A4 = 0xD4,     // Zła ilość parametrów dla A4
    ERR_PARAM_COUNT_A7 = 0xD7,     // Zła ilość parametrów dla A7
    ERR_PARAM_COUNT_D9 = 0xD9,     // Zła ilość parametrów dla D9
	ERR_PARAM_COUNT_DA = 0xDA,

    //Błędy Systemowe i Komunikacyjne
    ERR_CRC_FAIL     = 0xD1,       // Błąd sumy kontrolnej CRC
    ERR_SENSOR_FAIL  = 0xD2,       // Błąd komunikacyjny czujnika
    ERR_UNKNOWN_CMD  = 0xFA,       // Nieznana komenda
    ERR_INVALID_CHAR = 0xFB,       // Błąd zakresu znakowego (nie 0-9, A-F)
	ERR_ADDRESS_FAIL = 0xFC,        // Błąd adresowania (zły Odbiorca)
	ERR_FRM_LEN = 0xFD 				//Niepoprawna dlugosc ramki (nieparzystosc, zbyt krotka, zbyt dluga)
} SystemErrors;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM3_Init(void);
/* USER CODE BEGIN PFP */
uint8_t Parse_Raw_Frame(uint16_t length);
int8_t ASCII2Hex(char c);
void Send_Error(uint8_t error_code);
uint16_t Calculate_CRC(uint8_t* data, uint16_t length);
void Execute_Command(uint8_t cmd, uint8_t* params, uint16_t len);
void Send_Frame(uint8_t cmd, uint8_t* data, uint16_t len);
uint8_t USART_kbhit(){
	if(USART_RX_Empty==USART_RX_Busy){
		return 0;
	}else{
		return 1;
	}
}//USART_kbhit

int16_t USART_getchar(){
int16_t tmp;
	if(USART_RX_Empty!=USART_RX_Busy){
		 tmp=USART_RxBuf[USART_RX_Busy];
		 USART_RX_Busy++;
		 if(USART_RX_Busy >= USART_RXBUF_LEN)USART_RX_Busy=0;
		 return tmp;
	}else return -1;
}//USART_getchar

uint8_t USART_getline(char *buf){
static uint8_t bf[128];
static uint8_t idx=0;
int i;
uint8_t ret;
 while(USART_kbhit()){
      bf[idx]=USART_getchar();
     // USART_fsend("[%02X]", bf[idx]);
      if(((bf[idx]==10)||(bf[idx]==13))){
    	  bf[idx]=0;
    	  for(i=0;i<=idx;i++){
    	     buf[i]=bf[i];//przekopiuj do bufora
    	  }
    	  ret=idx;
    	  idx=0;
    	  return ret;//odebrano linie
      }else{//jesli tekst dluzszy to zawijamy - trudno
    	  idx++;
    	  if(idx>=128)idx=0;
      }
  }
  return 0;
}//USART_getline

void USART_fsend(char* format,...){
char tmp_rs[512];
int i;
__IO int idx;
va_list arglist;
  va_start(arglist,format);
  vsprintf(tmp_rs,format,arglist);
  va_end(arglist);
  idx=USART_TX_Empty;
  for(i=0;i<strlen(tmp_rs);i++){
	  USART_TxBuf[idx]=tmp_rs[i];
	  idx++;
	  if(idx >= USART_TXBUF_LEN)idx=0;
  }
  __disable_irq();
  if((USART_TX_Empty==USART_TX_Busy)&&(__HAL_UART_GET_FLAG(&huart2,UART_FLAG_TXE)==SET)){//sprawdzic dodatkowo zajetosc bufora nadajnika
	  USART_TX_Empty=idx;
	  uint8_t tmp=USART_TxBuf[USART_TX_Busy];
	  USART_TX_Busy++;
	  if(USART_TX_Busy >= USART_TXBUF_LEN)USART_TX_Busy=0;
	  HAL_UART_Transmit_IT(&huart2, &tmp, 1);
  }else{
	  USART_TX_Empty=idx;
  }
  __enable_irq();
}//fsend

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart){
   if(huart==&huart2){
	   if(USART_TX_Empty!=USART_TX_Busy){
		   uint8_t tmp=USART_TxBuf[USART_TX_Busy];
		   USART_TX_Busy++;
		   if(USART_TX_Busy >= USART_TXBUF_LEN)USART_TX_Busy=0;
		   HAL_UART_Transmit_IT(&huart2, &tmp, 1);
	   }
   }
}
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart){
	 if(huart==&huart2){
		 USART_RX_Empty++;
		 if(USART_RX_Empty>=USART_RXBUF_LEN)USART_RX_Empty=0;
		 HAL_UART_Receive_IT(&huart2,&USART_RxBuf[USART_RX_Empty],1);

	 }
}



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
  MX_USART2_UART_Init();
  MX_I2C1_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */

  //INICJALIZACJA TIMERA
  HAL_TIM_Base_Start_IT(&htim3);

  //POBIERANIE DANYCH KALIBRACYJNYCH
  BMP280_Start_Calibration_Read();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  HAL_UART_Receive_IT(&huart2,&USART_RxBuf[0],1);
  while (1)
  {
	  //SPRAWDZANIE FLAGI POMIAROWEJ
	  if(trigger_measurement==true){
		  //ZMIANA STANU FLAGI
		  trigger_measurement=false;
		  //SPRAWDZENIE CZY I2C JEST WOLNE
		  if(HAL_I2C_GetState(&hi2c1)==HAL_I2C_STATE_READY && current_i2c_task==I2C_IDLE){
			  //ZMIANA STANU ABY UNIKNAC KONFLIKTU
			  current_i2c_task=I2C_MEASURING;
			  //CZYTAMY BAJTY Z REJESTRÓW
			  HAL_I2C_Mem_Read_IT(&hi2c1, (0x76 << 1), 0xF7, I2C_MEMADD_SIZE_8BIT, raw_sensor_data, 6);
		  }

	  }
	  //ZWRACA 1 GDY W BUFORZE KOLOWYM SA DANE
	  if (USART_kbhit())
	  {
	      // SPRAWDZAMY, CZY W BUFORZE KOŁOWYM ZNAJDUJĄ SIĘ JAKIEŚ NOWE DANE (BEZ BLOKOWANIA PROCESORA)
	      uint8_t znak = USART_getchar();

	      // JEŚLI OTRZYMANY ZNAK TO "STX" (START OF TEXT) - OZNACZA TO POCZĄTEK NOWEJ RAMKI
	      if(znak == STX)
	      {
	          // ZERUJEMY INDEKS BUFORA ROBOCZEGO, ABY ZAPISYWAĆ DANE OD POCZĄTKU
	          raw_idx = 0;
	          // PRZEŁĄCZAMY MASZYNĘ STANÓW W TRYB ZBIERANIA DANYCH
	          aktualny_stan = COLLECT_FRAME;
	          // PRZERYWAMY TĘ ITERACJĘ, ABY NIE ZAPISYWAĆ SAMEGO ZNAKU STX DO DANYCH
	          continue;
	      }

	      // OBSŁUGA STANU ZBIERANIA DANYCH - TYLKO JEŚLI WCZEŚNIEJ WYKRYTO STX
	      if(aktualny_stan == COLLECT_FRAME)
	      {
	          // JEŚLI OTRZYMANY ZNAK TO "ETX" (END OF TEXT) - OZNACZA TO KONIEC RAMKI
	          if(znak == ETX)
	          {
	              // SPRAWDZAMY CZY RAMKA MA MINIMALNA MOZLIWA DLUGOSC ORAZ CZY SPELNIA ZALOZENIE PARZYSTOSCI ZNAKOW
	              if(raw_idx >= RAW_BUF_MIN && raw_idx % 2 == 0)
	              {
	                  // WYWOŁUJEMY FUNKCJĘ PARSUJĄCĄ, KTÓRA SPRAWDZA ADRESY, CRC I WYKONUJE KOMENDĘ
	                  uint8_t status = Parse_Raw_Frame(raw_idx);

	                  // JEŚLI FUNKCJA ZWRÓCIŁA KOD BŁĘDU (INNY NIŻ ERR_NONE)
	                  if(status != ERR_NONE)
	                  {
	                      // WYSYŁAMY DO NADAWCY RAMKĘ Z ODPOWIEDNIM KODEM BŁĘDU
	                      Send_Error(status);
	                  }

	              }
	              else
	              {
	                  // JEŚLI RAMKA BYŁA PUSTA (SAME ZNAKI STX I ETX) - ZGŁASZAMY BŁĄD DŁUGOŚCI
	                  Send_Error(ERR_FRM_LEN);
	              }

	              // PO ZAKOŃCZENIU PRZETWARZANIA WRACAMY DO STANU OCZEKIWANIA NA NOWY STX
	              aktualny_stan = WAIT_FOR_STX;
	              // ZERUJEMY LICZNIK DANYCH DLA BEZPIECZEŃSTWA
	              raw_idx = 0;
	          }
	          else
	          {
	        	  //SPRAWDZAMY CZY IDX PO ZMIANIE SIE BEDZIE MIESCILO W ZAKRESIE
	              if(raw_idx + 1 <= RAW_BUF_LEN)
	              {
	            	  //WPIS DO BUFORA
	            	  raw_buf[raw_idx]=znak;
	            	  //INKREMENTACJA
	            	  raw_idx++;
	              }
	              else
	              {
	            	  //JAK DLUGOSC SIE NIE BEDZIE ZGADZAC TO RZUCAMY BLEDEM
	            	  Send_Error(ERR_FRM_LEN);
	            	  //USTAWIAMY STAN NA OCZEKIWANIE NA KOLEJNA RAMKE
	            	  aktualny_stan=WAIT_FOR_STX;
	            	  //RESETUJEMY INDEKS
	            	  raw_idx=0;

	              }
	          }
	      }
	  }
	  if(new_BMP280_data_ready==true){
		  new_BMP280_data_ready==false;
		  Process_BMP280_Data();
	  }


    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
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

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 83;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LD2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
//METODA DO PRZETWARZANIA DANYCH ODEBRANYCH Z CZUJNIKA
void Process_BMP280_Data(void){
	//SKLADANIE SUROWYCH DANYCH POMIAROWYCH (PRZED KOMPENSACJA)
	                int32_t adc_P = (raw_sensor_data[0] << 12) | (raw_sensor_data[1] << 4) | (raw_sensor_data[2] >> 4);
	                int32_t adc_T = (raw_sensor_data[3] << 12) | (raw_sensor_data[4] << 4) | (raw_sensor_data[5] >> 4);

	                //PROCES KOMPENSACJI TEMPERATURY
	                int32_t var1, var2, T;
	                var1 = ((((adc_T >> 3) - ((int32_t)dig_T1 << 1))) * ((int32_t)dig_T2)) >> 11;
	                var2 = (((((adc_T >> 4) - ((int32_t)dig_T1)) * ((adc_T >> 4) - ((int32_t)dig_T1))) >> 12) * ((int32_t)dig_T3)) >> 14;
	                t_fine = var1 + var2;
	                T = (t_fine * 5 + 128) >> 8; // T = temperatura w setnych stopnia (int32)

	                //PROCES KOMPENSACJI CISNIENIA
	                int32_t p;
	                var1 = (((int32_t)t_fine) >> 1) - (int32_t)64000;
	                var2 = (((var1 >> 2) * (var1 >> 2)) >> 11 ) * ((int32_t)dig_P6);
	                var2 = var2 + ((var1 * ((int32_t)dig_P5)) << 1);
	                var2 = (var2 >> 2) + (((int32_t)dig_P4) << 16);
	                var1 = (((dig_P3 * (((var1 >> 2) * (var1 >> 2)) >> 13 )) >> 3) + ((((int32_t)dig_P2) * var1) >> 1)) >> 18;
	                var1 = ((((32768 + var1)) * ((int32_t)dig_P1)) >> 15);
	                if (var1 == 0) { p = 0; } else {
	                    p = (((uint32_t)(((int32_t)1048576) - adc_P) - (var2 >> 12))) * 3125;
	                    if (p < 0x80000000) { p = (p << 1) / ((uint32_t)var1); } else { p = (p / (uint32_t)var1) * 2; }
	                    var1 = (((int32_t)dig_P9) * ((int32_t)(((p >> 3) * (p >> 3)) >> 13))) >> 12;
	                    var2 = (((int32_t)(p >> 2)) * ((int32_t)dig_P8)) >> 13;
	                    p = (uint32_t)((int32_t)p + ((var1 + var2 + dig_P7) >> 4));
	                }

	                //ZAPIS DO BUFORA KOLOWEGO
	                //RZUTOWANIE NA 16BITOWEGO INTA ZGODNIE ZE STRUKTURA
	                archival[buffer_head].temp = (int16_t)T;
	                archival[buffer_head].press = p;

	                buffer_head++;
	                if (buffer_head >= BUFFER_SIZE) buffer_head = 0;

}
void BMP280_WriteReg(uint8_t reg, uint8_t value) {
	//SPRAWDZAM CZY SPRZETOWO ORAZ LOGICZNIE I2C JEST GOTOWE
	if(HAL_I2C_GetState(&hi2c1)!=HAL_I2C_STATE_READY){
		Send_Error(ERR_SENSOR_FAIL);
		return;
	}
	//WRZUCENIE DANYCH DO GLOBALNEGO BUFORA
	i2c_temp_buffer[0]=value;
	current_i2c_task = I2C_WRITING;
	if(HAL_I2C_Mem_Write_IT(&hi2c1, (0x76<<1), reg, I2C_MEMADD_SIZE_8BIT, i2c_temp_buffer, 1)!=HAL_OK){
		current_i2c_task = I2C_IDLE;
		Send_Error(ERR_SENSOR_FAIL);
	}
}

//FUNKCJA POBIERAJACA KALIBRACJE
void BMP280_Start_Calibration_Read(void) {
    current_i2c_task = I2C_INITIALIZING;
    HAL_I2C_Mem_Read_IT(&hi2c1, (0x76 << 1), 0x88, I2C_MEMADD_SIZE_8BIT, i2c_temp_buffer, 24);
}
void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef *hi2c){
	if(hi2c->Instance==I2C1){
		if(current_i2c_task == I2C_WRITING){
			current_i2c_task=I2C_IDLE;
		}
	}
}
//CALLBACK ODBIORU PO I2C
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c) {
	//WYCIAGANIE WARTOSCI INSTANCE ZE WSKAZNIKA ABY DOWIEDZIEC SIE CZY CALLBACK
	//ZOSTAL WYWOLANY PRZEZ ODPOWIEDNI INTERFEJS I2C
    if (hi2c->Instance == I2C1) {
        switch(current_i2c_task) {

            //INICJALIZACJA DANYCH KALIBRACYJNYCH Z CZUJNIKA
            case I2C_INITIALIZING:
                dig_T1 = (i2c_temp_buffer[1] << 8) | i2c_temp_buffer[0];
                dig_T2 = (i2c_temp_buffer[3] << 8) | i2c_temp_buffer[2];
                dig_T3 = (i2c_temp_buffer[5] << 8) | i2c_temp_buffer[4];
                dig_P1 = (i2c_temp_buffer[7] << 8) | i2c_temp_buffer[6];
                dig_P2 = (i2c_temp_buffer[9] << 8) | i2c_temp_buffer[8];
                dig_P3 = (i2c_temp_buffer[11] << 8) | i2c_temp_buffer[10];
                dig_P4 = (i2c_temp_buffer[13] << 8) | i2c_temp_buffer[12];
                dig_P5 = (i2c_temp_buffer[15] << 8) | i2c_temp_buffer[14];
                dig_P6 = (i2c_temp_buffer[17] << 8) | i2c_temp_buffer[16];
                dig_P7 = (i2c_temp_buffer[19] << 8) | i2c_temp_buffer[18];
                dig_P8 = (i2c_temp_buffer[21] << 8) | i2c_temp_buffer[20];
                dig_P9 = (i2c_temp_buffer[23] << 8) | i2c_temp_buffer[22];
                //PO ODEBRANIU DANYCH STAN SPOCZYNKU
                current_i2c_task = I2C_IDLE;
                break;

            //PO ODEBRANIU DANYCH TRZEBA JE ZLOZYC W CALOSC
            /*OBLICZENIA ZOSTALY PRZENIESIONE DO FUNKCJI ZEWNETRZNEJ TAK BY
           	NIE BLOKOWAC PROCESORA*/
            case I2C_MEASURING:
            {
            	//ZMIENIAMY FLAGE
                new_BMP280_data_ready = true;
                //FLAGA NA STAN BEZCZYNNOSCI
                current_i2c_task = I2C_IDLE;
                break;
            }

            //ODBIOR ID
            case I2C_READING_ID: {
                uint8_t resp = i2c_temp_buffer[0];
                Send_Frame(0xB2, &resp, 1);
                current_i2c_task = I2C_IDLE;
                break;
            }
            //ODBIOR KONFIGURACJI
            case I2C_READING_CONFIG: {
                uint8_t r = i2c_temp_buffer[0];
                uint8_t resp[3] = {(r >> 5) & 7, (r >> 2) & 7, r & 3};
                Send_Frame(0xB1, resp, 3);
                current_i2c_task = I2C_IDLE;
                break;
            }
        }
    }
}

//FUNKCJA CALLBACKOWA TIMERA
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
	//SPRAWDZANIE CZY WYWOLANE PRZERWANIE NALEZALO DO TIMERA OD INTERWALU
    if (htim->Instance == TIM3) {
    	//LICZNIK MILISEKUND DO INTERWALU
        ms_counter++;
        //SPRAWDZENIE CZY LICZNIK DOBIEGL DO ZADANYCH MILISEKUND INTERWALU
        if (ms_counter >= measurement_interval) {
        	//RESETUJEMY LICZNIK
            ms_counter = 0;
            //USTAWIENIE FLAGI DLA I2C ABY URUCHOMIL PROCEDURE POMIAROWA
            trigger_measurement = true;
        }
    }
}

void Send_Frame(uint8_t cmd, uint8_t* data, uint16_t len)
{
	uint8_t temp_bin[256];
	uint8_t b_idx = 0;
	char data_hex[500]="";

	temp_bin[b_idx++]=STM_ADD;
	temp_bin[b_idx++]=0x01;
	temp_bin[b_idx++]=cmd;
	for(int i=0; i<len; i++){
		temp_bin[b_idx++]=data[i];
		sprintf(&data_hex[i*2],"%02X", data[i]);
	}
	uint16_t crc = Calculate_CRC(temp_bin, b_idx);
	USART_fsend("%c%02X%02X%02X%s%04X%c", STX, STM_ADD, 0x01, cmd, data_hex, crc, ETX);
}

void Execute_Command(uint8_t cmd, uint8_t* params, uint16_t len)
{
	uint8_t response_buf[16];
	    //INDEKS OSTATNIEGO WPISU
	    uint16_t last_idx = (buffer_head - 1 + ARCH_SIZE) % ARCH_SIZE;

	    switch(cmd)
	    {
	    	//ZMIANA OVERSAMPLING I TRYBU DZIALANIA
	        case 0xA0:

	            if(len != 3)
	            {
	            	Send_Error(ERR_PARAM_COUNT_A0);
	            	return;
	            }
	            if(params[0] > 7 || params[1] > 7 || params[2] > 3)
	            {
	            	Send_Error(ERR_PARAM_VAL_A0);
	            	return;
	            }
	            BMP280_WriteReg(0xF4, (params[0] << 5) | (params[1] << 2) | params[2]);
	            break;

	        //SPRAWDZENIE OVERSAMPLING I TRYBU DZIALANIA
	        case 0xA1:
	        	//SPRAWDZAM CZY I2C JEST GOTOWE
	            if(HAL_I2C_GetState(&hi2c1) != HAL_I2C_STATE_READY) {
	            	Send_Error(ERR_SENSOR_FAIL);
	            	return;
	            }
	            //USTAWIENIE STANU I2C
	            current_i2c_task = I2C_READING_CONFIG;
	            //WYSLANIE ŻĄDANIA
	            HAL_I2C_Mem_Read_IT(&hi2c1, (0x76<<1), 0xF4, 1, i2c_temp_buffer, 1);
	            break;

	        //SPRAWDZENIE STANU CZUJNIKA
	        case 0xA2:
	            if(HAL_I2C_GetState(&hi2c1) != HAL_I2C_STATE_READY) {
	            	Send_Error(ERR_SENSOR_FAIL);
	            	return;
	            }
	            current_i2c_task = I2C_READING_ID;
	            HAL_I2C_Mem_Read_IT(&hi2c1, (0x76<<1), 0xD0, 1, i2c_temp_buffer, 1);
	            break;

	        //RESET CZUJNIKA
	        case 0xA3:
	        	BMP280_WriteReg(0xE0, 0xB6);
	        	break;

	        //ZMIANA CZASU CZUWANIA ORAZ FILTRU
	        case 0xA4:
	            if(len != 2) {
	            	Send_Error(ERR_PARAM_COUNT_A4);
	            	return; }
	            if(params[0] > 7 || params[1] > 7)
	            {
	            	Send_Error(ERR_PARAM_VAL_A4); return;
	            }
	            BMP280_WriteReg(0xF5, (params[0] << 5) | (params[1] << 2));
	            break;

	        //ODCZYT POJEDYNCZEJ TEMPERATURY
	        case 0xA5:
	        {
	            int16_t t = archival[last_idx].temp; // Pobieramy int16
	            response_buf[0] = (t >> 8) & 0xFF;
	            response_buf[1] = (t) & 0xFF;
	            Send_Frame(0xB5, response_buf, 2);
	            break;
	        }

	        //ODCZYT POJEDYNCZEGO CISNIENIA
	        case 0xA6:
	        {
	            uint32_t p = archival[last_idx].press;
	            response_buf[0] = (p >> 16) & 0xFF;
	            response_buf[1] = (p >> 8) & 0xFF;
	            response_buf[2] = (p) & 0xFF;
	            Send_Frame(0xB6, response_buf, 3);
	            break;
	        }

	        //USTAWIANIE INTERWALU
	        case 0xA7:
	            if(len != 4)
	            {
	            	Send_Error(ERR_PARAM_COUNT_A7); return;
	            }
	            uint32_t val = (params[0]<<24)|(params[1]<<16)|(params[2]<<8)|params[3];
	            if(val < 80)
	            {
	            	Send_Error(ERR_PARAM_VAL_A7);
	            	return;
	            }
	            __disable_irq();
	            measurement_interval = val;
	            ms_counter = 0;
	            __enable_irq();
	            break;

	        //ODCZYTANIE INTERWALU
	        case 0xA8:
	             response_buf[0] = (measurement_interval >> 24) & 0xFF;
	             response_buf[1] = (measurement_interval >> 16) & 0xFF;
	             response_buf[2] = (measurement_interval >> 8) & 0xFF;
	             response_buf[3] = (measurement_interval) & 0xFF;
	             Send_Frame(0xB8, response_buf, 4);
	             break;

	        //ARCHIWUM TEMP
	        case 0xA9:
	                {
	                	//SPRAWDZANIE CZY N JEST LICZBA 16BIT
	                	if(len != 2) { Send_Error(ERR_PARAM_COUNT_D9); return; }
	                	//LACZENIE W JEDNA WARTOSC
	                	    uint16_t n = (params[0] << 8) | params[1];
	                	    //SPRAWDZENIE CZY UZYTKOWNIK NIE PODAL ZLEGO PARAMETRU
	                	    if(n > ARCH_SIZE || n == 0) {
	                	        Send_Error(ERR_PARAM_VAL_C9);
	                	        return;
	                	    }
	                	    //LICZNIK WYSLANYCH
	                	    uint16_t count = 0;
	                	    //BUFOR POMOCNICZY
	                	    uint8_t pack[240];

	                	    while(count < n) {
	                	        uint16_t p_ptr = 0;
	                	        uint8_t in_frame = 0;
	                	        //SPRAWDZANIE WYSLANIA ORAZ LIMITU REKORDOW NA JEDNA RAMKE
	                	        while(count < n && in_frame < 60) {
	                	        	//WSKAZNIK Z ZAWIJANIEM
	                	            uint16_t idx = (buffer_head - 1 - count + ARCH_SIZE) % ARCH_SIZE;
	                	            //UMIESZCZANIE INDEKSU W RAMCE
	                	            pack[p_ptr++] = (idx >> 8) & 0xFF;
	                	            pack[p_ptr++] = (idx) & 0xFF;
	                	            //UMIESZCZANIE POMIARU W RAMCE
	                	            int16_t t = archival[idx].temp;
	                	            pack[p_ptr++] = (t >> 8) & 0xFF;
	                	            pack[p_ptr++] = (t) & 0xFF;
	                	            //AKTUALIZACJA LICZNIKOW
	                	            count++;
	                	            in_frame++;
	                	        }
	                	        Send_Frame(0xF1, pack, p_ptr);

	                	    }
	                	    break;
	                }

	                //ARCHIWUM PRESS
	                case 0xAA:
	                {
	                	if(len != 2) { Send_Error(ERR_PARAM_COUNT_DA); return; }

	                	    uint16_t n_to_send = (params[0] << 8) | params[1];

	                	    if(n_to_send > ARCH_SIZE || n_to_send == 0) {
	                	        Send_Error(ERR_PARAM_VAL_CA);
	                	        return;
	                	    }

	                	    uint16_t sent_count = 0;
	                	    uint8_t pack[240];

	                	    while(sent_count < n_to_send) {
	                	        uint16_t p_ptr = 0;
	                	        uint8_t in_frame = 0;

	                	        while(sent_count < n_to_send && in_frame < 48) {
	                	            uint16_t curr_idx = (buffer_head - 1 - sent_count + ARCH_SIZE) % ARCH_SIZE;

	                	            pack[p_ptr++] = (curr_idx >> 8) & 0xFF;
	                	            pack[p_ptr++] = (curr_idx) & 0xFF;
	                	            uint32_t p = archival[curr_idx].press;
	                	            pack[p_ptr++] = (p >> 16) & 0xFF;
	                	            pack[p_ptr++] = (p >> 8) & 0xFF;
	                	            pack[p_ptr++] = (p) & 0xFF;

	                	            sent_count++;
	                	            in_frame++;
	                	        }
	                	        Send_Frame(0xF2, pack, p_ptr);

	                	    }
	                	    break;
	                }
	        default: Send_Error(ERR_UNKNOWN_CMD); break;
	    }
}

void Send_Error(uint8_t error_code)
{
	//ABY NIE PISAC LOGIKI 2 RAZ, WYKORZYSTALEM FUNKCJE SEND_FRAME
	Send_Frame(error_code, 0, 0);
}
//FUNKCJA OBLICZAJACA SUME KONTROLNA ZGODNA CRC 16 IBM/MODBUS
uint16_t Calculate_CRC(uint8_t* data, uint16_t length)
{
    //INICJALIZACJA REJESTRU JEDYNKAMI
    uint16_t crc = 0xFFFF;

    //ODWROCONY WIELOMIAN 0x8005. JEST TO SPOWODOWANE TYM ZE DZIALAMY OD NAJMLODSZEGO DO NAJSTARSZEGO BITU
    uint16_t polynomial = 0xA001;

    //PETLA ITERUJACA TYLE RAZY ILE MAMY DANYCH DO PRZELICZENIA
    for (uint16_t i = 0; i < length; i++)
    {
        // XOR AKTUALNEJ WARTOSCI CRC Z WYCIAGNIETYM BAJTEM
        crc ^= data[i];

        // ITEROWANIE PO BAJCIE BIT PO BICIE
        for (uint8_t j = 0; j < 8; j++)
        {
            //JESLI W NAJMLODSZYM BICIE ZNAJDUJE SIE JEDYNKA
            if ((crc & 0x0001) != 0)
            {
                //PRZESUWAMY W PRAWO O JEDEN I XOR Z WIELOMIANEM
                crc = (crc >> 1) ^ polynomial;
            }
            else
            {
                //JAK BYLO 0 TO PRZESUWAMY BEZ ZADNYCH OBLICZEN I LECIMY DO NASTEPNEGO BITU
                crc >>= 1;
            }
        }
    }

    return crc;
}
//POMOCNICZA FUNKCJA TLUMACZACA ZNAKI ASCII NA WARTOSCI HEX
int8_t ASCII2Hex(char c){
	//JESLI POBRANY ZNAK MIESCI SIE W ZAKRESIE 0-9 TO ODEJMUJEMY OD NIEGO WARTOSC
	//ASCII 0 TAK ABY UZYSKAC JEGO WARTOSC NP. '5'-'0'== 53 - 48 == 5
	if (c>='0'&& c<='9') return c -'0';
	//PODOBNY PRZYPADEK LECZ TUTAJ NALEZY JESZCZE DODAC 10 ABY UZYSKAC WARTOSC HEX
	//NP 'C' - 'A' + 10 == 67 - 65 + 10 == 12
	if (c>='A'&& c<='F') return c -'A' + 10;
	//IDENTYCZNIE JAK DO IF WYZEJ SPRAWDZA ZAKRESY DLA MALYCH LITER
	if (c>='a'&& c<='f') return c -'a' + 10;
	//JAK ZADEN WARUNEK SIE NIE SPELNI, ZWRACAMY FLAGE BLEDU
	return -1;
}

uint8_t Parse_Raw_Frame(uint16_t length)
{

	//ZNACZNIK TABLICY
	uint16_t byte_idx = 0;

	//PETLA KROCZACA CO 2 ZNAKI
	for (uint16_t i=0; i<length; i+=2){
		//STARSZA POLOWA HEX
		char hi = raw_buf[i];
		//MLODSZA POLOWA HEX
		char lo = raw_buf[i+1];
		//ZNAKI STARSZEJ I MLODSZEJ POLOWY HEX SA PRZEKSZTALCANE NA WARTOSC HEKSADECYMALNA
		int8_t h_val = ASCII2Hex(hi);
		int8_t l_val = ASCII2Hex(lo);
		//GDY FUNKCJA ASCII2Hex ZWROCI NAM BLAD PRZY KTORYMS ZE ZNAKOW, RZUCAMY BLEDEM INFORMUJACYM O TYM
		if (h_val == -1 || l_val == -1){
			return ERR_INVALID_CHAR;
		}
		//SKLADANIE POLOWEK HEX W CALOSC
		//(starszy nibble przesuniety w lewo o 4, mlodszy zostaje na dotychczasowym miejscu)
		decoded_data[byte_idx++] = (h_val << 4) | l_val;
	}


	//ADRES NADAWCY Z OTRZYMANYCH DANYCH
	uint8_t sender_id = decoded_data[0];
	//ADRES ODBIORCY Z OTRZYMANYCH DANYCH
	uint8_t reciever_id = decoded_data[1];

	//JESLI ADRESAT I NADAWCA TO TE SAME ADRESY ORAZ JESLI OTRZYMALISMY RAMKE NIEZAADRESOWANA DO NAS
	if (sender_id == reciever_id || reciever_id != STM_ADD)
	{
		//RZUCA BLEDEM ADRESACJI
		return ERR_ADDRESS_FAIL;
	}

	//SKLADANIE OTRZYMANEJ SUMY KONTROLNEJ W CALOSC TJ. STARSZA CZESC ZOSTAJE PRZESUNIETA NA SWOJE MIEJSCE
	//CZYLI O 8 BITOW A NASTEPNIE SCALANA JEST Z BAJTEM MLODSZYM
	uint16_t recieved_crc = (decoded_data[byte_idx-2]<<8) | decoded_data[byte_idx-1];
	//OBLICZANIE CRC
	uint16_t calc_crc = Calculate_CRC(decoded_data, byte_idx-2);
	//JESLI TE WARTOSCI NIE SA IDENTYCZNE TO MUSIMY WYRZUCIC BLAD
	if(recieved_crc != calc_crc){
		return ERR_CRC_FAIL;
	}
	//WYCIAGNIECIE KOMENDY Z BUFORA
	uint8_t cmd_code = decoded_data[2];

	//WSKAZNIK NA PARAMETR
	uint8_t* params = &decoded_data[3];
	//DLUGOSC PARAMETRU JEST WYLICZANA NA PODSTAWIE CALOSCI RAMKI
	//DLUGOSC CALKOWITA - NADAWCA - ODBIORCA - KOMENDA - CRC
	uint16_t param_len = byte_idx-5;
	//WYLUSKANE DANE WYSYLAMY DO FUNKCJI ZAJMUJACEJ SIE KOMENDAMI
	Execute_Command(cmd_code, params, param_len);

	return ERR_NONE;
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */


  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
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
