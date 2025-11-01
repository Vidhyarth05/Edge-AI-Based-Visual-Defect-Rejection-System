/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : DEBUGGED Defect Detection System
  * @author         : Fixed for deadline delivery
  ******************************************************************************
  */

#include "main.h"
#include <string.h>
#include <stdbool.h>
#include <stdio.h>
#include "edge-impulse-sdk/classifier/ei_run_classifier.h"
#include "model-parameters/model_metadata.h"
#include "usart.h"

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;
SPI_HandleTypeDef hspi2;
DMA_HandleTypeDef hdma_spi2_tx;
DMA_HandleTypeDef hdma_spi2_rx;
TIM_HandleTypeDef htim2;

/* USER CODE BEGIN PV */
volatile bool cloth_detected_flag = false;

// ============================================================================
// SYSTEM CONFIGURATION
// ============================================================================
#define LCD_ADDRESS     (0x27 << 1)  // I2C LCD address

#define IMAGE_SIZE_BYTES 2304        // 48x48 grayscale
#define CMD_SIZE 7
#define TOTAL_SIZE (CMD_SIZE + IMAGE_SIZE_BYTES)  // 2311 bytes

// Servo PWM values (in timer counts)
#define SERVO_NEUTRAL   1500
#define SERVO_LEFT      1000  // For defective cloth
#define SERVO_RIGHT     2000  // For good cloth

// Timeout values
#define STATE_TIMEOUT_MS 5000
#define SPI_TIMEOUT_MS 2000

// ============================================================================
// STATE MACHINE
// ============================================================================
typedef enum {
    STATE_IDLE_NO_CLOTH,
    STATE_CLOTH_DETECTED,
    STATE_CAPTURING,
    STATE_ANALYZING,
    STATE_SORTING,
    STATE_ERROR
} SystemState;

volatile SystemState system_state = STATE_IDLE_NO_CLOTH;
uint32_t state_entry_time = 0;

// ============================================================================
// SPI COMMUNICATION VARIABLES (DMA-aligned)
// ============================================================================
// FIX: Added a second underscore to the attribute keyword for correct syntax
uint8_t tx_capture_cmd[TOTAL_SIZE] __attribute__((aligned(4)));
uint8_t tx_get_img_cmd[TOTAL_SIZE] __attribute__((aligned(4)));
uint8_t rx_buffer[TOTAL_SIZE] __attribute__((aligned(4)));

volatile bool dma_transfer_complete = false;
volatile bool transfer_in_progress = false;
volatile bool spi_error_occurred = false;

// ============================================================================
// EDGE IMPULSE VARIABLES
// ============================================================================
static float features[EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE];
static signal_t classifier_signal;
static ei_impulse_result_t result = {0};
static bool ei_initialized = false;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_SPI2_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM2_Init(void);

/* USER CODE BEGIN PFP */
// LCD Functions
static void LCD_Send_Four_Bits(uint8_t data);
static void LCD_SendCommand(uint8_t cmd);
static void LCD_SendData(uint8_t data);
void LCD_Init_Custom(void);
void LCD_Display_String(const char* str);
void LCD_Clear(void);

// SPI Functions
bool Send_SPI_Command(uint8_t *tx_buf, uint32_t timeout_ms);

// System Functions
void Process_Image_And_Control(void);
void Set_Servo_Position(uint16_t pulse_width);
void Set_LEDs_And_Buzzer(bool red, bool green, bool buzzer);
void Reset_System(void);
void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);
bool Check_State_Timeout(void);
/* USER CODE END PFP */

/* USER CODE BEGIN 0 */

// Callback function to provide feature data to the classifier
int get_signal_data(size_t offset, size_t length, float *out_ptr) {
    memcpy(out_ptr, features + offset, length * sizeof(float));
    return EI_IMPULSE_OK;
}

// ============================================================================
// EDGE IMPULSE HELPER FUNCTIONS
// ============================================================================

bool Initialize_EdgeImpulse_Model(void)
{
    classifier_signal.total_length = EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE;
    classifier_signal.get_data = &get_signal_data;

    if (EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE <= 0 || EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE != IMAGE_SIZE_BYTES) {
        return false;
    }

    ei_initialized = true;
    return true;
}

void Convert_Image_To_Features(uint8_t* image_data)
{
    for (int i = 0; i < EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE && i < IMAGE_SIZE_BYTES; i++) {
        features[i] = (float)image_data[i] / 255.0f;
    }
}

// ============================================================================
// GPIO MACROS
// ============================================================================
#ifndef CS_GPIO_Pin
#define CS_GPIO_Pin GPIO_PIN_12
#define CS_GPIO_GPIO_Port GPIOB
#endif

#ifndef CLOTH_INT_Pin
#define CLOTH_INT_Pin GPIO_PIN_0
#define CLOTH_INT_GPIO_Port GPIOA
#endif

#ifndef RED_LED_Pin
#define RED_LED_Pin GPIO_PIN_5
#define RED_LED_GPIO_Port GPIOA
#endif

#ifndef GREE_LED_Pin
#define GREE_LED_Pin GPIO_PIN_6
#define GREE_LED_GPIO_Port GPIOA
#endif

#ifndef BUZZER_Pin
#define BUZZER_Pin GPIO_PIN_7
#define BUZZER_GPIO_Port GPIOA
#endif

#define CS_LOW()  HAL_GPIO_WritePin(CS_GPIO_GPIO_Port, CS_GPIO_Pin, GPIO_PIN_RESET)
#define CS_HIGH() HAL_GPIO_WritePin(CS_GPIO_GPIO_Port, CS_GPIO_Pin, GPIO_PIN_SET)

// ============================================================================
// LCD DRIVER IMPLEMENTATION
// ============================================================================

static void LCD_Send_Four_Bits(uint8_t data)
{
    uint8_t data_u[1];

    data_u[0] = data | 0x0C;
    HAL_I2C_Master_Transmit(&hi2c1, LCD_ADDRESS, data_u, 1, 100);
    HAL_Delay(1);

    data_u[0] = data | 0x08;
    HAL_I2C_Master_Transmit(&hi2c1, LCD_ADDRESS, data_u, 1, 100);
    HAL_Delay(1);
}

static void LCD_SendCommand(uint8_t cmd)
{
    LCD_Send_Four_Bits(cmd & 0xF0);
    LCD_Send_Four_Bits((cmd << 4) & 0xF0);
}

static void LCD_SendData(uint8_t data)
{
    LCD_Send_Four_Bits((data & 0xF0) | 0x01);
    LCD_Send_Four_Bits(((data << 4) & 0xF0) | 0x01);
}

void LCD_Init_Custom(void)
{
    HAL_Delay(50);

    LCD_Send_Four_Bits(0x30); HAL_Delay(10);
    LCD_Send_Four_Bits(0x30); HAL_Delay(5);
    LCD_Send_Four_Bits(0x30); HAL_Delay(5);
    LCD_Send_Four_Bits(0x20);

    LCD_SendCommand(0x28);
    LCD_SendCommand(0x0C);
    LCD_SendCommand(0x01);
    HAL_Delay(5);
    LCD_SendCommand(0x06);
}

void LCD_Clear(void)
{
    LCD_SendCommand(0x01);
    HAL_Delay(2);
}

void LCD_Display_String(const char* str)
{
    LCD_Clear();
    LCD_SendCommand(0x80);

    for (int i = 0; str[i] != '\0' && i < 32; i++)
    {
        if (i == 16) {
            LCD_SendCommand(0xC0);
        }
        LCD_SendData((uint8_t)str[i]);
    }
}

// ============================================================================
// SPI COMMUNICATION FUNCTIONS
// ============================================================================

bool Send_SPI_Command(uint8_t *tx_buf, uint32_t timeout_ms)
{
    HAL_StatusTypeDef status;
    uint32_t start_tick = HAL_GetTick();

    // Wait for SPI to be ready
    while(hspi2.State != HAL_SPI_STATE_READY) {
        if((HAL_GetTick() - start_tick) > timeout_ms) {
            LCD_Display_String("SPI Not Ready!");
            return false;
        }
        HAL_Delay(1);
    }

    transfer_in_progress = true;
    dma_transfer_complete = false;
    spi_error_occurred = false;

    memset(rx_buffer, 0, TOTAL_SIZE);

    // Critical: Ensure DMA is idle
    HAL_Delay(10);

    CS_LOW();
    HAL_Delay(20);  // Increased CS setup time

    status = HAL_SPI_TransmitReceive_DMA(&hspi2, tx_buf, rx_buffer, TOTAL_SIZE);

    if (status != HAL_OK) {
        CS_HIGH();
        transfer_in_progress = false;
        LCD_Display_String("SPI DMA Failed!");
        HAL_Delay(1000);
        return false;
    }

    // Wait for DMA completion with timeout
    start_tick = HAL_GetTick();
    while(!dma_transfer_complete && !spi_error_occurred) {
        if((HAL_GetTick() - start_tick) > timeout_ms) {
            CS_HIGH();
            transfer_in_progress = false;
            HAL_SPI_DMAStop(&hspi2);
            LCD_Display_String("SPI Timeout!");
            HAL_Delay(1000);
            return false;
        }
        HAL_Delay(1);
    }

    if(spi_error_occurred) {
        LCD_Display_String("SPI Error!");
        HAL_Delay(1000);
        return false;
    }

    HAL_Delay(50);  // Post-transfer settling time
    return true;
}

// ============================================================================
// SERVO CONTROL
// ============================================================================

void Set_Servo_Position(uint16_t pulse_width)
{
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, pulse_width);
}

// ============================================================================
// OUTPUT CONTROL (LEDs & Buzzer)
// ============================================================================

void Set_LEDs_And_Buzzer(bool red, bool green, bool buzzer)
{
    HAL_GPIO_WritePin(RED_LED_GPIO_Port, RED_LED_Pin, red ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GREE_LED_GPIO_Port, GREE_LED_Pin, green ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, buzzer ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

// ============================================================================
// STATE TIMEOUT CHECK
// ============================================================================

bool Check_State_Timeout(void)
{
    if((HAL_GetTick() - state_entry_time) > STATE_TIMEOUT_MS) {
        LCD_Display_String("Timeout Error!  Resetting...");
        HAL_Delay(2000);
        return true;
    }
    return false;
}

// ============================================================================
// IMAGE PROCESSING & CNN ANALYSIS
// ============================================================================

void Process_Image_And_Control(void)
{
    uint8_t *image_data = &rx_buffer[CMD_SIZE];

    // For the pixel image verification
    char debug_buf[64];
    snprintf(debug_buf, sizeof(debug_buf), "Pixels: %d, %d, %d, %d, %d\r\n",
             image_data[0], image_data[1], image_data[2], image_data[3], image_data[4]);
    HAL_UART_Transmit(&huart2, (uint8_t*)debug_buf, strlen(debug_buf), 200);
    // ========================================================================
    // Validate received data
    bool has_data = false;
    for(uint32_t i = 0; i < 100; i++) {
        if(image_data[i] != 0x00) {
            has_data = true;
            break;
        }
    }

    if (!has_data) {
        LCD_Display_String("No Image Data!  Check Camera");
        HAL_Delay(2000);
        Reset_System();
        return;
    }

    LCD_Display_String("Running AI...   Please Wait");
    HAL_Delay(500);

    Convert_Image_To_Features(image_data);

    EI_IMPULSE_ERROR res = run_classifier(&classifier_signal, &result, false);

    if (res != EI_IMPULSE_OK) {
        char error_msg[32];
        snprintf(error_msg, sizeof(error_msg), "AI Error: %d", res);
        LCD_Display_String(error_msg);
        HAL_Delay(2000);
        Reset_System();
        return;
    }

    // Find best prediction
    float max_confidence = 0.0f;
    const char* predicted_label = "UNKNOWN";

    for (uint32_t i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
        if (result.classification[i].value > max_confidence) {
            max_confidence = result.classification[i].value;
            predicted_label = result.classification[i].label;
        }
    }

    // Display result with proper formatting
    LCD_Clear();

    // Line 1: Label
    LCD_SendCommand(0x80);
    char line1[17];
    snprintf(line1, 17, "%.15s", predicted_label);  // Limit to 15 chars
    for (int i = 0; line1[i] != '\0'; i++) {
        LCD_SendData((uint8_t)line1[i]);
    }

    // Line 2: Percentage
    LCD_SendCommand(0xC0);
    char line2[17];
    int conf_pct = (int)(max_confidence * 100.0f + 0.5f);  // Round to nearest int
    snprintf(line2, 17, "Score: %d%%", conf_pct);
    for (int i = 0; line2[i] != '\0'; i++) {
        LCD_SendData((uint8_t)line2[i]);
    }

    HAL_Delay(2000);

    // Decision logic
    bool defect_detected = false;

    if (predicted_label != NULL) {
        // Case-insensitive comparison for robustness
        char label_upper[16];
        strncpy(label_upper, predicted_label, 15);
        label_upper[15] = '\0';

        for(int i = 0; label_upper[i]; i++) {
            if(label_upper[i] >= 'a' && label_upper[i] <= 'z') {
                label_upper[i] = label_upper[i] - 'a' + 'A';
            }
        }

        if (strstr(label_upper, "STAIN") != NULL ||
            strstr(label_upper, "DEFECT") != NULL) {
            defect_detected = true;
        }
    }

    if (defect_detected) {
        LCD_Display_String("DEFECT FOUND!   Sorting Left");

        Set_LEDs_And_Buzzer(true, false, true);
        HAL_Delay(100);
        Set_Servo_Position(SERVO_LEFT);

        HAL_Delay(3000);

    } else {
        LCD_Display_String("CLOTH OK!       Sorting Right");

        Set_LEDs_And_Buzzer(false, true, false);
        HAL_Delay(100);
        Set_Servo_Position(SERVO_RIGHT);

        HAL_Delay(3000);
    }

    Reset_System();
}

// ============================================================================
// SYSTEM RESET
// ============================================================================

void Reset_System(void)
{
    Set_LEDs_And_Buzzer(false, false, false);
    HAL_Delay(500);

    Set_Servo_Position(SERVO_NEUTRAL);
    HAL_Delay(500);

    system_state = STATE_IDLE_NO_CLOTH;
    cloth_detected_flag = false;
    dma_transfer_complete = false;
    transfer_in_progress = false;
    spi_error_occurred = false;

    LCD_Display_String("Ready...        Waiting");
}

/* USER CODE END 0 */

int main(void)
{
    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_DMA_Init();
    MX_SPI2_Init();
    MX_I2C1_Init();
    MX_TIM2_Init();

    /* USER CODE BEGIN 2 */

    HAL_Delay(100);  // Initial stabilization

    LCD_Init_Custom();
    LCD_Display_String("System Starting Initialize...");
    HAL_Delay(1000);

    // Initialize Edge Impulse
    LCD_Display_String("Loading AI...   Please Wait");
    HAL_Delay(500);

    if (!Initialize_EdgeImpulse_Model()) {
        LCD_Display_String("AI INIT FAILED! Check Model!");
        while(1) {
            Set_LEDs_And_Buzzer(true, false, true);
            HAL_Delay(300);
            Set_LEDs_And_Buzzer(false, false, false);
            HAL_Delay(300);
        }
    }

    LCD_Display_String("AI Model OK!    Testing HW...");
    HAL_Delay(1000);

    // Prepare SPI command buffers
    memcpy(tx_capture_cmd, "CAPTURE", CMD_SIZE);
    memset(&tx_capture_cmd[CMD_SIZE], 0x00, IMAGE_SIZE_BYTES);

    memcpy(tx_get_img_cmd, "GET IMG", CMD_SIZE);
    memset(&tx_get_img_cmd[CMD_SIZE], 0x00, IMAGE_SIZE_BYTES);

    memset(rx_buffer, 0, TOTAL_SIZE);

    // Initialize outputs
    CS_HIGH();
    Set_LEDs_And_Buzzer(false, false, false);

    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
    Set_Servo_Position(SERVO_NEUTRAL);

    // Hardware self-test
    LCD_Display_String("Testing...      LEDs/Buzzer");
    Set_LEDs_And_Buzzer(true, false, true);
    HAL_Delay(500);
    Set_LEDs_And_Buzzer(false, true, false);
    HAL_Delay(500);
    Set_LEDs_And_Buzzer(false, false, false);

    LCD_Display_String("Testing...      Servo Motor");
    Set_Servo_Position(SERVO_LEFT);
    HAL_Delay(800);
    Set_Servo_Position(SERVO_RIGHT);
    HAL_Delay(800);
    Set_Servo_Position(SERVO_NEUTRAL);
    HAL_Delay(500);

    LCD_Display_String("All Systems OK! Ready...");
    HAL_Delay(1500);

    LCD_Display_String("Ready...        Waiting");

    state_entry_time = HAL_GetTick();

    /* USER CODE END 2 */

    while (1)
    {
        /* USER CODE BEGIN 3 */

        switch(system_state)
        {
            case STATE_IDLE_NO_CLOTH:
                if (cloth_detected_flag) {
                    cloth_detected_flag = false;
                    system_state = STATE_CLOTH_DETECTED;
                    state_entry_time = HAL_GetTick();
                }
                break;

            case STATE_CLOTH_DETECTED:
                LCD_Display_String("Cloth Detected! Stabilizing...");
                HAL_Delay(2000);  // Cloth stabilization time

                LCD_Display_String("Capturing...    Hold Still");

                if(Send_SPI_Command(tx_capture_cmd, SPI_TIMEOUT_MS)) {
                    system_state = STATE_CAPTURING;
                    state_entry_time = HAL_GetTick();
                } else {
                    LCD_Display_String("Capture Failed! Retry");
                    HAL_Delay(1500);
                    Reset_System();
                }
                break;

            case STATE_CAPTURING:
                if (Check_State_Timeout()) {
                    Reset_System();
                    break;
                }

                if (dma_transfer_complete) {
                    dma_transfer_complete = false;
                    transfer_in_progress = false;

                    LCD_Display_String("Photo Captured  Getting Data...");
                    HAL_Delay(1500);

                    if(Send_SPI_Command(tx_get_img_cmd, SPI_TIMEOUT_MS)) {
                        system_state = STATE_ANALYZING;
                        state_entry_time = HAL_GetTick();
                    } else {
                        LCD_Display_String("Data Get Failed Retry");
                        HAL_Delay(1500);
                        Reset_System();
                    }
                }
                break;

            case STATE_ANALYZING:
                if (Check_State_Timeout()) {
                    Reset_System();
                    break;
                }

                if (dma_transfer_complete) {
                    dma_transfer_complete = false;
                    transfer_in_progress = false;

                    system_state = STATE_SORTING;
                    state_entry_time = HAL_GetTick();
                }
                break;

            case STATE_SORTING:
                Process_Image_And_Control();
                break;

            case STATE_ERROR:
                LCD_Display_String("System Error!   Resetting...");
                HAL_Delay(2000);
                Reset_System();
                break;
        }

        HAL_Delay(10);

        /* USER CODE END 3 */
    }
}

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM = 4;
    RCC_OscInitStruct.PLL.PLLN = 84;
    RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ = 7;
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

static void MX_I2C1_Init(void)
{
    hi2c1.Instance = I2C1;
    hi2c1.Init.ClockSpeed = 100000;  // Reduced to 100kHz for reliability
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
}

static void MX_SPI2_Init(void)
{
    hspi2.Instance = SPI2;
    hspi2.Init.Mode = SPI_MODE_MASTER;
    hspi2.Init.Direction = SPI_DIRECTION_2LINES;
    hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
    hspi2.Init.CLKPolarity = SPI_POLARITY_LOW;
    hspi2.Init.CLKPhase = SPI_PHASE_1EDGE;
    hspi2.Init.NSS = SPI_NSS_SOFT;
    hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;  // Reduced speed for stability
    hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
    hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
    hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    hspi2.Init.CRCPolynomial = 10;
    if (HAL_SPI_Init(&hspi2) != HAL_OK)
    {
        Error_Handler();
    }
}

static void MX_TIM2_Init(void)
{
    TIM_ClockConfigTypeDef sClockSourceConfig = {0};
    TIM_MasterConfigTypeDef sMasterConfig = {0};
    TIM_OC_InitTypeDef sConfigOC = {0};

    htim2.Instance = TIM2;
    htim2.Init.Prescaler = 83;  // Adjusted for 84MHz clock
    htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim2.Init.Period = 19999;  // 50Hz PWM
    htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
    {
        Error_Handler();
    }
    sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
    if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
    {
        Error_Handler();
    }
    if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
    {
        Error_Handler();
    }
    sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
    sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
    {
        Error_Handler();
    }
    sConfigOC.OCMode = TIM_OCMODE_PWM1;
    sConfigOC.Pulse = 1500;
    sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
    if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
    {
        Error_Handler();
    }
    HAL_TIM_MspPostInit(&htim2);
}

static void MX_DMA_Init(void)
{
    __HAL_RCC_DMA1_CLK_ENABLE();

    // Configure DMA for SPI2 RX
    hdma_spi2_rx.Instance = DMA1_Stream3;
    hdma_spi2_rx.Init.Channel = DMA_CHANNEL_0;
    hdma_spi2_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma_spi2_rx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_spi2_rx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_spi2_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_spi2_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_spi2_rx.Init.Mode = DMA_NORMAL;
    hdma_spi2_rx.Init.Priority = DMA_PRIORITY_HIGH;
    hdma_spi2_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_spi2_rx) != HAL_OK)
    {
        Error_Handler();
    }
    __HAL_LINKDMA(&hspi2, hdmarx, hdma_spi2_rx);

    // Configure DMA for SPI2 TX
    hdma_spi2_tx.Instance = DMA1_Stream4;
    hdma_spi2_tx.Init.Channel = DMA_CHANNEL_0;
    hdma_spi2_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
    hdma_spi2_tx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_spi2_tx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_spi2_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_spi2_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_spi2_tx.Init.Mode = DMA_NORMAL;
    hdma_spi2_tx.Init.Priority = DMA_PRIORITY_HIGH;
    hdma_spi2_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_spi2_tx) != HAL_OK)
    {
        Error_Handler();
    }
    __HAL_LINKDMA(&hspi2, hdmatx, hdma_spi2_tx);

    // Enable DMA interrupts
    HAL_NVIC_SetPriority(DMA1_Stream3_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream3_IRQn);
    HAL_NVIC_SetPriority(DMA1_Stream4_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream4_IRQn);
}

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOH_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_SYSCFG_CLK_ENABLE();

    // Set initial GPIO states
    HAL_GPIO_WritePin(GPIOA, GREE_LED_Pin|RED_LED_Pin|BUZZER_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(CS_GPIO_GPIO_Port, CS_GPIO_Pin, GPIO_PIN_SET);

    // Touch sensor interrupt (PA0)
    GPIO_InitStruct.Pin = CLOTH_INT_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
    GPIO_InitStruct.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(CLOTH_INT_GPIO_Port, &GPIO_InitStruct);

    // LEDs and Buzzer (PA5, PA6, PA7)
    GPIO_InitStruct.Pin = GREE_LED_Pin|RED_LED_Pin|BUZZER_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    // SPI CS (PB12)
    GPIO_InitStruct.Pin = CS_GPIO_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(CS_GPIO_GPIO_Port, &GPIO_InitStruct);

    // I2C Pins (PB8 = SCL, PB9 = SDA)
    GPIO_InitStruct.Pin = GPIO_PIN_8|GPIO_PIN_9;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF4_I2C1;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    // Enable EXTI interrupt for touch sensor
    HAL_NVIC_SetPriority(EXTI0_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(EXTI0_IRQn);
}

/* USER CODE BEGIN 4 */
// ============================================================================
// INTERRUPT CALLBACKS
// ============================================================================

void EXTI0_IRQHandler(void)
{
    HAL_GPIO_EXTI_IRQHandler(CLOTH_INT_Pin);
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{

	if (GPIO_Pin == CLOTH_INT_Pin && system_state == STATE_IDLE_NO_CLOTH) {
		cloth_detected_flag = true;
	   }
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi->Instance == SPI2)
    {
        CS_HIGH();
        dma_transfer_complete = true;
        transfer_in_progress = false;
    }
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi->Instance == SPI2)
    {
        CS_HIGH();
        transfer_in_progress = false;
        dma_transfer_complete = false;
        spi_error_occurred = true;
    }
}

/* USER CODE END 4 */

void Error_Handler(void)
{
    __disable_irq();
    while (1)
    {
        // Blink red LED to indicate error
        HAL_GPIO_TogglePin(RED_LED_GPIO_Port, RED_LED_Pin);
        for(volatile uint32_t i = 0; i < 1000000; i++);
    }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
}
#endif
