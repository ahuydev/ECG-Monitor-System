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
#include "ssd1306.h"
#include "ssd1306_tests.h"
#include "ssd1306_fonts.h"
#include <stdbool.h>
#include "graphic.h"
#include "mpu6050.h"
#include <math.h>
#include "simple_kalman_filter.h"
#include "cQueue.h"
#include "ble_stream_ecg.h"
#include "ble_types.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define FALL_ACCEL_THRESHOLD    4.1     // G - ngưỡng gia tốc khi té ngã
#define FALL_GYRO_THRESHOLD     250.0   // độ/giây - ngưỡng vận tốc góc khi té ngã


#define RAD_TO_DEG 57.295779513082320876798154814105
#define FALL_ACC_THRESHOLD_LOW   0.7f   // LFT_Acc: rơi tự do
#define FALL_ACC_THRESHOLD_HIGH  4.0f   // UFT_Acc: va chạm
#define FALL_W_THRESHOLD         60.0f  // UFT_W: thay đổi tốc độ góc
#define FALL_ANGLE_THRESHOLD     50.0f  // UFT_Θ: góc nghiêng cơ thể


#define ADC_BUF_LEN 384
#define PART1_LEN 256  // mẫu
#define PART2_LEN 128


#define SAMPLE_RATE_HZ 384
#define MIN_RR_INTERVAL_MS 200
#define MIN_RR_INTERVAL_SAMPLES ((SAMPLE_RATE_HZ * MIN_RR_INTERVAL_MS) / 1000)
#define ECG_HISTORY_LEN 1152


#define MAX_R_PEAKS 10

#define TONE_COUNT (sizeof(STmelody)/sizeof(int))
#define TIM_FREQ 60000000

#define ECG_LEAD_N_OFF()   (HAL_GPIO_ReadPin(BIO_LODn_GPIO_Port, BIO_LODn_Pin) == GPIO_PIN_SET)
#define ECG_LEAD_P_OFF()   (HAL_GPIO_ReadPin(BIO_LODn_GPIO_Port, BIO_LODp_Pin) == GPIO_PIN_SET)


#define DEBOUNCE_TIME_MS 42
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

I2C_HandleTypeDef hi2c1;

IPCC_HandleTypeDef hipcc;

RTC_HandleTypeDef hrtc;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
typedef enum {
    ELECTRODE_CONNECTED,
    ELECTRODE_DISCONNECTED
} ElectrodeStatus_t;

typedef struct {
    uint32_t previousPeakTime;     // Thời gian đỉnh R trước đó (µs)
    uint32_t intervalUs;           // Khoảng thời gian cập nhật HR
    float maxValue;
    float avgValue;
    float hrSum;
    uint16_t hrCount;
    uint16_t currentHR;
} HeartRateInfo_t;


HeartRateInfo_t hrInfo = {
    .intervalUs = 1000000,  // Cập nhật HR mỗi 1 giây
};


typedef struct {
    float Q;        // Nhiễu quá trình
    float R;        // Nhiễu đo lường
    float x;        // Trạng thái (giá trị lọc)
    float P;        // Sai số của trạng thái
    float K;        // Kalman Gain
} KalmanECG_t;


typedef struct {
    uint16_t previousPeakIndex;
    float maxPeak;
    float hrSum;
    uint16_t hrCount;
    uint16_t result;
} HR_Calculator_t;

HR_Calculator_t hrCalc = {0};



typedef struct {
    uint8_t isFalling;
    uint8_t fallConfirmed;
    uint32_t fallStartTime;
} FallStatus_t;

FallStatus_t fallStatus = {0, 0, 0};


//MPU6050_t mpu6050;


uint16_t adc_buf[ADC_BUF_LEN];
uint8_t ecg_buf[ADC_BUF_LEN*2];
volatile uint8_t adc_data_ready = 0;



float ECG_Filtered[384];
float ECG_Amplitude[384];
SimpleKalmanFilter_t ecg_filter;


Queue_t ecgQueue;
typedef struct {
    float filtered[384];
} ECG_Frame;

volatile uint32_t tim1_overflow_count = 0;
uint32_t micros() {
    return (tim1_overflow_count << 16) + __HAL_TIM_GET_COUNTER(&htim1);
}



float fullBuffer[3840];

uint16_t r_peak_indices[MAX_R_PEAKS];
uint32_t r_peak_times[MAX_R_PEAKS];
uint8_t r_peak_count = 0;
uint8_t bpm = 0;
ECG_Frame ecgFrame;



static uint8_t buzzer_warning_active = 0;
static uint32_t buzzer_warning_last_tick = 0;
static int buzzer_warning_index = 0;
static int buzzer_warning_duration = 0;

uint8_t screenWasOff = 0;




#define STABLE_COUNT_THRESHOLD 10  // số lần liên tiếp để xác nhận trạng thái

uint32_t system_start_tick = 0;     // Lưu thời điểm hệ thống bắt đầu
uint8_t lead_off_flag = 0;          // 1 nếu đang mất kết nối
uint8_t warning_issued = 0;         // Chỉ phát cảnh báo một lần

uint8_t disconnect_counter = 0;
uint8_t reconnect_counter = 0;

int STmelody[] = {
    300, 150, 300, 150, 300, 150, 300, 150
};

int STnoteDurations[] = {
    300, 300, 300, 300, 300, 300, 300, 300
};



typedef enum {
    FALL_IDLE,
    FALL_FREE_FALL,
    FALL_WAIT_AFTER_FREEFALL
} FallState_t;

FallState_t fallState = FALL_IDLE;
uint32_t fallTimestamp = 0;


uint8_t currentContrast = 0x7F;  // Giá trị khởi đầu, 50% độ sáng


uint8_t btn1_down = 0;
uint8_t btn2_down = 0;
uint32_t btn1_press_time = 0;
uint32_t btn2_press_time = 0;
uint32_t brightnessModeTick = 0;



typedef enum {
    DEVICE_OFF,
    DEVICE_ON,
    OLED_BRIGHTNESS_ADJUST
} DeviceState_t;

DeviceState_t deviceState = DEVICE_ON;


volatile uint8_t btn1_flag = 0;
volatile uint8_t btn2_flag = 0;
uint32_t lastInteractionTick = 0;   // Khai báo ở phần biến global


ScreenState_t currentScreen = SCREEN_HEART_RATE;
volatile uint8_t isBleConnected = 0;
uint8_t batteryPercent = 75;

uint16_t adc_buf_copy[ADC_BUF_LEN];

float xn1 = 0;
float yn1 = 0;
int k = 0;

uint32_t ecg_timestamp_us = 0;  // thời điểm block ECG bắt đầu




volatile uint8_t btn1_pending = 0;
volatile uint32_t btn1_debounce_tick = 0;

volatile uint8_t btn2_pending = 0;
volatile uint32_t btn2_debounce_tick = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void PeriphCommonClock_Config(void);
static void MX_RF_Init(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C1_Init(void);
static void MX_IPCC_Init(void);
static void MX_RTC_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void HandleDebounceTask(void)
{
    uint32_t now = HAL_GetTick();

    if (btn1_pending && (now - btn1_debounce_tick >= DEBOUNCE_TIME_MS)) {
        btn1_pending = 0;

        GPIO_PinState state = HAL_GPIO_ReadPin(BUTTON0_GPIO_Port, BUTTON0_Pin);
        if (state == GPIO_PIN_SET && !btn1_down) {
            btn1_press_time = now;
            btn1_down = 1;
        } else if (state == GPIO_PIN_RESET && btn1_down) {
            btn1_down = 0;
            btn1_flag = 1;
        }
    }

    if (btn2_pending && (now - btn2_debounce_tick >= DEBOUNCE_TIME_MS)) {
        btn2_pending = 0;

        GPIO_PinState state = HAL_GPIO_ReadPin(BUTTON1_GPIO_Port, BUTTON1_Pin);
        if (state == GPIO_PIN_SET && !btn2_down) {
            btn2_press_time = now;
            btn2_down = 1;
        } else if (state == GPIO_PIN_RESET && btn2_down) {
            btn2_down = 0;
            btn2_flag = 1;
        }
    }
}


int _write(int file, char *data, int len) {
    HAL_UART_Transmit(&huart1, (uint8_t *)data, len, 1000);
    return len;
}




void init_ecg_filter() {
    Kalman_Init(&ecg_filter, 1.2f, 3.2f, 0.025f);
}

void moving_average_filter_2(const uint16_t *input, float *output, uint16_t length) {
    for (uint16_t i = 0; i < length; i++) {
        if (i < 2) {
            // Chưa đủ 2 mẫu, dùng trung bình số mẫu hiện có
            float sum = 0.0f;
            for (uint16_t j = 0; j <= i; j++) {
                sum += input[j];
            }
            output[i] = sum / (float)(i + 1);

        } else {
            // Trung bình 2 mẫu:  i-1, i
            output[i] = (
                input[i - 1] +
                input[i]
            ) / 2.0f;
        }
    }
}



void Butterworth_LowPass_Filter(
    const float *input,     // Dữ liệu đầu vào (buffer mẫu)
    float *output,          // Dữ liệu sau khi lọc
    uint16_t length         // Số lượng mẫu (ví dụ: 384)
) {
    // Hệ số lọc (ví dụ: thiết kế Butterworth bậc 2 với fs=384Hz, fc=35Hz)
    const float b[3] = {0.05514158f, 0.11028315f, 0.05514158f};
    const float a[2] = {1.23475866f, -0.45532496f};

    // Bộ nhớ tạm cho mẫu trước đó
    float x[3] = {0.0f, 0.0f, 0.0f};  // x[n], x[n-1], x[n-2]
    float y[3] = {0.0f, 0.0f, 0.0f};  // y[n], y[n-1], y[n-2]
    // Khởi tạo toàn bộ bộ nhớ tạm với mẫu đầu tiên để tránh drop
       x[0] = x[1] = x[2] = input[0];
       y[0] = y[1] = y[2] = input[0];  // hoặc 0 nếu bạn chắc tín hiệu không có offset

       output[0] = y[0];  // Lưu mẫu đầu tiên

    for (uint16_t i = 0; i < length; i++) {
        // Dịch giá trị cũ
        x[2] = x[1];
        x[1] = x[0];
        x[0] = input[i];

        y[2] = y[1];
        y[1] = y[0];

        // Tính toán theo difference equation
        y[0] = b[0]*x[0] + b[1]*x[1] + b[2]*x[2]
               + a[0]*y[1] + a[1]*y[2];

        // Lưu kết quả lọc
        output[i] = y[0];
    }
}
void ECG_Filter_Run() {
	moving_average_filter_2(adc_buf_copy, ECG_Filtered, 384);
	Butterworth_LowPass_Filter(ECG_Filtered, ECG_Filtered, 384);
    for (int i = 0; i < 384; i++) {
        ECG_Filtered[i] = Kalman_Update(&ecg_filter, (float)ECG_Filtered[i]);
    }
}


int presForFrequency (int frequency)
{
	if (frequency == 0) return 0;
	return ((TIM_FREQ/(1000*frequency))-1);  // 1 is added in the register
}

void Buzzer_Warning(void) {
    if (!buzzer_warning_active) {
        buzzer_warning_index = 0;
        buzzer_warning_last_tick = HAL_GetTick();
        buzzer_warning_duration = STnoteDurations[0];
        __HAL_TIM_SET_PRESCALER(&htim2, presForFrequency(STmelody[0]));
        HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
        buzzer_warning_active = 1;
    }
}

void Buzzer_Warning_Update(void) {
    if (buzzer_warning_active && (HAL_GetTick() - buzzer_warning_last_tick >= buzzer_warning_duration)) {
        buzzer_warning_index++;

        if (buzzer_warning_index >= TONE_COUNT) {
            HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_2);
            buzzer_warning_active = 0;
        } else {
            buzzer_warning_last_tick = HAL_GetTick();
            buzzer_warning_duration = STnoteDurations[buzzer_warning_index];
            __HAL_TIM_SET_PRESCALER(&htim2, presForFrequency(STmelody[buzzer_warning_index]));
            HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
        }
    }
}




void ssd1306_IncContrast(void)
{
    if (currentContrast <= 0xF0) {
        currentContrast += 0x10;  // Tăng từng bước
        ssd1306_SetContrast(currentContrast);
        printf("🔆 Tăng độ tương phản: %d\n", currentContrast);
    }
}

void ssd1306_DecContrast(void)
{
    if (currentContrast >= 0x10) {
        currentContrast -= 0x10;  // Giảm từng bước
        ssd1306_SetContrast(currentContrast);
        printf("🔅 Giảm độ tương phản: %d\n", currentContrast);
    }
}


//void HandleDeviceModes(void)
//{
//    uint32_t now = HAL_GetTick();
//
//    // Tổ hợp giữ cả hai nút trong 2s để vào chế độ chỉnh sáng
//    if (btn1_down && btn2_down &&
//        deviceState != OLED_BRIGHTNESS_ADJUST) {
//        deviceState = OLED_BRIGHTNESS_ADJUST;
//        brightnessModeTick = now;
//        lastInteractionTick = now;
//        ssd1306_SetDisplayOn(1);
//        printf("🔆 Vào chế độ chỉnh độ sáng\n");
//    }
//
//    // Thoát chế độ chỉnh sáng nếu không thao tác trong 5s
//    if (deviceState == OLED_BRIGHTNESS_ADJUST &&
//        (now - brightnessModeTick > 5000)) {
//        deviceState = DEVICE_ON;
//        lastInteractionTick = now;
//        printf("⏹️ Thoát chế độ chỉnh độ sáng do không thao tác\n");
//    }
//
//    // Nếu đang ở chế độ chỉnh sáng
//    if (deviceState == OLED_BRIGHTNESS_ADJUST) {
//        if (btn1_flag) {
//        	ssd1306_DecContrast();
//            brightnessModeTick = now;
//            btn1_flag = 0;
//            lastInteractionTick = now;
//
//        }
//        if (btn2_flag) {
//            ssd1306_IncContrast();
//            brightnessModeTick = now;
//            btn2_flag = 0;
//            lastInteractionTick = now;
//
//        }
//        return; // Không xử lý các chế độ khác khi đang chỉnh sáng
//    }
//
//    // Xử lý nút 1
//    if (btn1_flag) {
//        btn1_flag = 0;
//        if ((now - btn1_press_time >= 2000)) {
//                deviceState = DEVICE_OFF;
//                ssd1306_SetDisplayOn(0);
//                printf("🔌 Tắt thiết bị\n");
//        } else if (deviceState == DEVICE_OFF) {
//        	ssd1306_SetDisplayOn(1);
//            deviceState = DEVICE_ON;
//            lastInteractionTick = now;
//            currentScreen = SCREEN_HEART_RATE;
//            ShowCurrentScreen();
//            printf("⚡ Bật thiết bị\n");
//        }
//    }
//
//    // Xử lý nút 2
//    if (btn2_flag) {
//        btn2_flag = 0;
//
//         if (deviceState != OLED_BRIGHTNESS_ADJUST && deviceState == DEVICE_ON) {
//            ssd1306_SetDisplayOn(1);
//            lastInteractionTick = now;
//            if (screenWasOff) {
//                    currentScreen = SCREEN_HEART_RATE;  // Reset về màn hình nhịp tim
//                    ShowCurrentScreen();                // Hiển thị lại ngay
//                    screenWasOff = 0;                   // Đánh dấu đã xử lý
//                } else {
//                    // Nếu không phải vừa mở lại, chuyển sang giao diện tiếp theo
//                    currentScreen = (currentScreen + 1) % 3;
//                    ShowCurrentScreen();
//                }
//            printf("🖥️ Mở lại màn hình\n");
//        }
//    }
//    // Tự động tắt màn hình sau 30 giây không thao tác
//    if (deviceState == DEVICE_ON && (now - lastInteractionTick > 30000)) {
//        ssd1306_SetDisplayOn(0);
//    	screenWasOff = 1;  // Đánh dấu đã tắt màn hình
////        printf("💤 Màn hình tự tắt sau 30 giây không hoạt động\n");
//    }
//
//}


void ProcessDeviceMode(void)
{
    uint32_t now = HAL_GetTick();

    // Kết hợp giữ 2 nút để vào chế độ chỉnh sáng
    if (btn1_down && btn2_down && deviceState != OLED_BRIGHTNESS_ADJUST) {
        deviceState = OLED_BRIGHTNESS_ADJUST;
        brightnessModeTick = now;
        lastInteractionTick = now;
        ssd1306_SetDisplayOn(1);
        printf("🔆 Vào chế độ chỉnh độ sáng\n");
    }

    if (deviceState == OLED_BRIGHTNESS_ADJUST && (now - brightnessModeTick > 5000)) {
        deviceState = DEVICE_ON;
        lastInteractionTick = now;
        printf("⏹️ Thoát chỉnh độ sáng (timeout)\n");
    }

    // Nếu đang chỉnh sáng
    if (deviceState == OLED_BRIGHTNESS_ADJUST) {
        if (btn1_flag) {
            ssd1306_DecContrast();
            btn1_flag = 0;
            brightnessModeTick = now;
        }
        if (btn2_flag) {
            ssd1306_IncContrast();
            btn2_flag = 0;
            brightnessModeTick = now;
        }
        return;
    }

    // Xử lý nút 1
    if (btn1_flag) {
        btn1_flag = 0;
        if ((now - btn1_press_time >= 2000)) {
            deviceState = DEVICE_OFF;
            ssd1306_SetDisplayOn(0);
            printf("🔌 Tắt thiết bị\n");
        } else if (deviceState == DEVICE_OFF) {
            ssd1306_SetDisplayOn(1);
            deviceState = DEVICE_ON;
            lastInteractionTick = now;
            currentScreen = SCREEN_HEART_RATE;
            ShowCurrentScreen();
            printf("⚡ Bật thiết bị\n");
        }
    }

    // Xử lý nút 2
    if (btn2_flag) {
        btn2_flag = 0;
        if (deviceState == DEVICE_ON) {
            ssd1306_SetDisplayOn(1);
            lastInteractionTick = now;
            if (screenWasOff) {
                currentScreen = SCREEN_HEART_RATE;
                screenWasOff = 0;
            } else {
                currentScreen = (currentScreen + 1) % 3;
            }
            ShowCurrentScreen();
            printf("🖥️ Chuyển màn hình\n");
        }
    }

    // Tự động tắt màn hình sau 30s không thao tác
    if (deviceState == DEVICE_ON && (now - lastInteractionTick > 600000)) {
        ssd1306_SetDisplayOn(0);
        screenWasOff = 1;
    }
}

void UpdateDisplayContent(void)
{
    static uint32_t lastUpdate = 0;
    if (HAL_GetTick() - lastUpdate < 1000) return;  // cập nhật mỗi 1 giây
    lastUpdate = HAL_GetTick();

    if (deviceState != DEVICE_ON || screenWasOff) return;

    switch (currentScreen) {
        case SCREEN_HEART_RATE:
            display_HeartRate(bpm);
            break;
        case SCREEN_BATTERY:
//            batteryPercent = readBatteryPercent();
            display_Battery(batteryPercent);
            break;
        case SCREEN_BLUETOOTH:
            display_Bluetooth(isBleConnected);
            break;
//        case OLED_BRIGHTNESS_ADJUST:
//            display_contrast(100);
//            break;
    }
    ssd1306_UpdateScreen();
}


uint8_t readBatteryPercent()
{
    // Tạm dừng DMA + ADC đang chạy (ECG)
    HAL_ADC_Stop_DMA(&hadc1);

    // Cấu hình lại kênh đo về ADC_CHANNEL_4 (pin)
    ADC_ChannelConfTypeDef sConfig = {0};
    sConfig.Channel = ADC_CHANNEL_4;
    sConfig.Rank = ADC_REGULAR_RANK_1;
    sConfig.SamplingTime = ADC_SAMPLETIME_640CYCLES_5;
    sConfig.SingleDiff = ADC_SINGLE_ENDED;
    sConfig.OffsetNumber = ADC_OFFSET_NONE;
    sConfig.Offset = 0;
    HAL_ADC_ConfigChannel(&hadc1, &sConfig);

    // Đọc thủ công
    HAL_ADC_Start(&hadc1);
    HAL_ADC_PollForConversion(&hadc1, 10);
    uint16_t adcValue = HAL_ADC_GetValue(&hadc1);
    printf("ADC PIN: %u\n",adcValue);
    HAL_ADC_Stop(&hadc1);

    // Tính điện áp thật từ ADC (bộ chia áp R1 = R2 = 100k)
//    float vAdc = ((float)adcValue / 4095.0f) * 3.3f;
//    float vBat = vAdc * 2.0f;  // do chia áp
    float vBat = adcValue * 0.001951f;
    // Tính phần trăm pin (giả sử từ 3.3V đến 4.2V)
    uint8_t percent;
    if (vBat >= 4.2f)
        percent = 100;
    else if (vBat <= 3.3f)
        percent = 0;
    else
        percent = (uint8_t)(((vBat - 3.3f) / (4.2f - 3.3f)) * 100.0f);

    // Khôi phục lại kênh ECG (ADC_CHANNEL_1)
    sConfig.Channel = ADC_CHANNEL_1;
    HAL_ADC_ConfigChannel(&hadc1, &sConfig);

    // Khởi động lại DMA cho ECG
    HAL_ADC_Start_DMA(&hadc1, (uint16_t*)adc_buf, ADC_BUF_LEN);

    return percent;
}


void ShowCurrentScreen(void) {
    ssd1306_Fill(Black);
    switch (currentScreen) {
        case SCREEN_HEART_RATE:
        	display_HeartRate(bpm);
            break;

        case SCREEN_BATTERY:

        	display_Battery(batteryPercent);
            break;

        case SCREEN_BLUETOOTH:
        	display_Bluetooth(1);
            break;
    }

    ssd1306_UpdateScreen();
}


void convert_adc_to_vin_mV(const float* ECG_Filtered, float* ECG_mV, uint16_t length)
{
    for (uint16_t i = 0; i < length; i++) {
        float vout = (ECG_Filtered[i] / 4095.0f) * 3.27f;
        ECG_mV[i] = ((vout - 1.65f) / 1100.0f) * 1000.0f;  // Vin in mV
    }
}


ElectrodeStatus_t check_electrode_status(void)
{
    GPIO_PinState ldop = HAL_GPIO_ReadPin(BIO_LDOp_GPIO_Port, BIO_LDOp_Pin);
    GPIO_PinState ldon = HAL_GPIO_ReadPin(BIO_LODn_GPIO_Port, BIO_LODn_Pin);

    if (ldop == GPIO_PIN_SET || ldon == GPIO_PIN_SET) {
        return ELECTRODE_DISCONNECTED;
    } else {
        return ELECTRODE_CONNECTED;
    }
}




void print_RAW(){
	for (int i = 0; i < ADC_BUF_LEN; i++) {
	//	  	    	ECG_Filtered[i] = kalman_filter((unsigned long *)adc_buf);
		  	    	  printf("%u,%.2f\n", adc_buf_copy[i],ECG_Filtered[i]);
//		  	    	printf("%.2f\n",ECG_Filtered[i]);
//		  	    	printf("%u\n", adc_buf[i]);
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

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();
  /* Config code for STM32_WPAN (HSE Tuning must be done before system clock configuration) */
  MX_APPE_Config();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* Configure the peripherals common clocks */
  PeriphCommonClock_Config();

  /* IPCC initialisation */
  MX_IPCC_Init();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_RF_Init();
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_I2C1_Init();
  MX_RTC_Init();
  MX_USART1_UART_Init();
  MX_TIM2_Init();
  MX_TIM1_Init();
  /* USER CODE BEGIN 2 */


  /* USER CODE END 2 */

  /* Init code for STM32_WPAN */
  MX_APPE_Init();

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  printf("Init I2C\n");
  ssd1306_Init();
  ssd1306_SetContrast(currentContrast);
  ssd1306_Display_Logo_HCMUTE();
  init_ecg_filter();
  q_init(&ecgQueue, sizeof(ECG_Frame), 10, FIFO, false);


  HAL_Delay(1000);
//  while (MPU6050_Init(&hi2c1) == 1){
//  	  printf("MPU Init Error\n");
//    };
//    printf("MPU Init Success\n");
//  ShowCurrentScreen();
//  HAL_Delay(1000);
  HAL_ADC_Start_DMA(&hadc1, (uint16_t*)adc_buf, ADC_BUF_LEN);
  HAL_TIM_Base_Start(&htim2);
  HAL_TIM_Base_Start_IT(&htim1);
  system_start_tick = HAL_GetTick();
  printf("Init Success! \n");
//	  Buzzer_Warning();
  while (1)
  {
//	  Buzzer_Warning_Update();
	  HandleDebounceTask();
	  ProcessDeviceMode();        // xử lý các sự kiện nút
	  UpdateDisplayContent();     // luôn cập nhật giao diện nếu đang bật

	  if (adc_data_ready) {
	  	      adc_data_ready = 0;
	  	    ElectrodeStatus_t electrodeStatus = check_electrode_status();
	  	  if (electrodeStatus == ELECTRODE_DISCONNECTED) {
	  	          bpm = 0;  // Không có nhịp tim
	  	          q_flush(&ecgQueue); // xóa hết dữ liệu trong hàng đợi
	  	          continue;  // Bỏ qua xử lý ECG
	  	  }
//	  	      print_RAW();
	  	    ECG_Filter_Run();
	  	    convert_adc_to_vin_mV(ECG_Filtered, ECG_Amplitude, 384);

	  	  if (isBleConnected) {
//	  		test_send_ECG_data2();
	  		Send_ECG_data2();
	  	  }

//	  	    print_RAW();
	  	  // Lưu vào queue
	  	      memcpy(ecgFrame.filtered, ECG_Filtered, sizeof(ECG_Filtered));
	  	      q_push(&ecgQueue, &ecgFrame);

//	  	       Khi đủ 10 frame (3840 mẫu)
	  	      if (q_getCount(&ecgQueue) == 10) {
	  	          float fullBuffer[3840];

	  	          for (int i = 0; i < 10; i++) {
	  	              ECG_Frame temp;
	  	              q_pop(&ecgQueue, &temp);
	  	              memcpy(&fullBuffer[i * 384], temp.filtered, sizeof(temp.filtered));
	  	          }

	  	        // Reset lại trước khi duyệt
	  	        hrCalc.maxPeak = 0;
	  	        hrCalc.hrSum = 0;
	  	        hrCalc.hrCount = 0;
	  	        hrCalc.previousPeakIndex = 0;

	  	        // Tìm max
	  	        for (int i = 0; i < 3840; i++) {
	  	            if (fullBuffer[i] > hrCalc.maxPeak) {
	  	                hrCalc.maxPeak = fullBuffer[i];
	  	            }
	  	        }

	  	        // Duyệt để tìm đỉnh R và tính nhịp
	  	        for (int i = 1; i < 3839; i++) {
	  	            float val = fullBuffer[i];
	  	            float prev = fullBuffer[i - 1];
	  	            float next = fullBuffer[i + 1];

	  	            // Phát hiện đỉnh R
	  	            if (val > 0.9f * hrCalc.maxPeak && val > prev && val > next) {
	  	                if (hrCalc.previousPeakIndex > 0) {
	  	                    uint16_t rr_samples = i - hrCalc.previousPeakIndex;

	  	                    // Tính BPM theo số mẫu
	  	                    float bpm = 60.0f * SAMPLE_RATE_HZ / rr_samples;

	  	                    if (bpm >= 40 && bpm <= 200) {
	  	                        hrCalc.hrSum += bpm;
	  	                        hrCalc.hrCount++;
	  	                    }
	  	                }
	  	                hrCalc.previousPeakIndex = i;
	  	            }
	  	        }
	  	      }
	  	    electrodeStatus = check_electrode_status();
	  	    if (hrCalc.hrCount > 0 && electrodeStatus == ELECTRODE_CONNECTED) {
	  	        hrCalc.result = hrCalc.hrSum / hrCalc.hrCount;
	  	        bpm = hrCalc.result;
	  	        send_HR_data(&bpm);
//	  	        printf("❤️ Nhịp tim trung bình: %d bpm\n", hrCalc.result);
	  	    } else {
//	  	        printf("⚠️ Không phát hiện đủ đỉnh R để tính HR!\n");
	  	    }
//	  	  print_RAW();

	  }


    /* USER CODE END WHILE */
    MX_APPE_Process();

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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_LSI1
                              |RCC_OSCILLATORTYPE_HSE|RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.MSICalibrationValue = RCC_MSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV1;
  RCC_OscInitStruct.PLL.PLLN = 32;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the SYSCLKSource, HCLK, PCLK1 and PCLK2 clocks dividers
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK4|RCC_CLOCKTYPE_HCLK2
                              |RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.AHBCLK2Divider = RCC_SYSCLK_DIV2;
  RCC_ClkInitStruct.AHBCLK4Divider = RCC_SYSCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief Peripherals Common Clock Configuration
  * @retval None
  */
void PeriphCommonClock_Config(void)
{
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

  /** Initializes the peripherals clock
  */
  PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_SMPS|RCC_PERIPHCLK_RFWAKEUP;
  PeriphClkInitStruct.RFWakeUpClockSelection = RCC_RFWKPCLKSOURCE_HSE_DIV1024;
  PeriphClkInitStruct.SmpsClockSelection = RCC_SMPSCLKSOURCE_HSI;
  PeriphClkInitStruct.SmpsDivSelection = RCC_SMPSCLKDIV_RANGE1;

  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN Smps */

  /* USER CODE END Smps */
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV64;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_640CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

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
  hi2c1.Init.Timing = 0x00503D58;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief IPCC Initialization Function
  * @param None
  * @retval None
  */
static void MX_IPCC_Init(void)
{

  /* USER CODE BEGIN IPCC_Init 0 */

  /* USER CODE END IPCC_Init 0 */

  /* USER CODE BEGIN IPCC_Init 1 */

  /* USER CODE END IPCC_Init 1 */
  hipcc.Instance = IPCC;
  if (HAL_IPCC_Init(&hipcc) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN IPCC_Init 2 */

  /* USER CODE END IPCC_Init 2 */

}

/**
  * @brief RF Initialization Function
  * @param None
  * @retval None
  */
static void MX_RF_Init(void)
{

  /* USER CODE BEGIN RF_Init 0 */

  /* USER CODE END RF_Init 0 */

  /* USER CODE BEGIN RF_Init 1 */

  /* USER CODE END RF_Init 1 */
  /* USER CODE BEGIN RF_Init 2 */

  /* USER CODE END RF_Init 2 */

}

/**
  * @brief RTC Initialization Function
  * @param None
  * @retval None
  */
static void MX_RTC_Init(void)
{

  /* USER CODE BEGIN RTC_Init 0 */

  /* USER CODE END RTC_Init 0 */

  /* USER CODE BEGIN RTC_Init 1 */

  /* USER CODE END RTC_Init 1 */

  /** Initialize RTC Only
  */
  hrtc.Instance = RTC;
  hrtc.Init.HourFormat = RTC_HOURFORMAT_24;
  hrtc.Init.AsynchPrediv = CFG_RTC_ASYNCH_PRESCALER;
  hrtc.Init.SynchPrediv = CFG_RTC_SYNCH_PRESCALER;
  hrtc.Init.OutPut = RTC_OUTPUT_DISABLE;
  hrtc.Init.OutPutPolarity = RTC_OUTPUT_POLARITY_HIGH;
  hrtc.Init.OutPutType = RTC_OUTPUT_TYPE_OPENDRAIN;
  hrtc.Init.OutPutRemap = RTC_OUTPUT_REMAP_NONE;
  if (HAL_RTC_Init(&hrtc) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN RTC_Init 2 */

  /* USER CODE END RTC_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 63;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65535;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 1000;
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
  sConfigOC.Pulse = 500;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_HalfDuplex_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMAMUX1_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);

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
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(BIO_SD_N_GPIO_Port, BIO_SD_N_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : BIO_SD_N_Pin LED_Pin */
  GPIO_InitStruct.Pin = BIO_SD_N_Pin|LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : BIO_LDOp_Pin BATT_CHRG_N_Pin */
  GPIO_InitStruct.Pin = BIO_LDOp_Pin|BATT_CHRG_N_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : BIO_LODn_Pin */
  GPIO_InitStruct.Pin = BIO_LODn_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(BIO_LODn_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : PD1 */
  GPIO_InitStruct.Pin = GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF5_SPI2;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pin : BUTTON0_Pin */
  GPIO_InitStruct.Pin = BUTTON0_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(BUTTON0_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : PB14 PB15 */
  GPIO_InitStruct.Pin = GPIO_PIN_14|GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF5_SPI2;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : BUTTON1_Pin */
  GPIO_InitStruct.Pin = BUTTON1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(BUTTON1_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI4_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI4_IRQn);

  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
//void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc) {
//	 memcpy(adc_buf_copy, adc_buf, sizeof(adc_buf));
//	adc_data_ready = 1;  // Đánh dấu dữ liệu ADC đã sẵn sàng
//}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM1) {
        tim1_overflow_count++;
    }
}



void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef* hadc)
{
    // Copy nửa đầu của buffer
//    memcpy(adc_buf_copy, adc_buf, ADC_BUF_LEN/2 * sizeof(uint16_t));
	memcpy(&adc_buf_copy[0], &adc_buf[0], 192 * sizeof(uint16_t));
//    adc_data_ready = 1;
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc)
{
    // Copy nửa sau của buffer
//    memcpy(adc_buf_copy, &adc_buf[ADC_BUF_LEN/2], ADC_BUF_LEN/2 * sizeof(uint16_t));
	memcpy(&adc_buf_copy[192], &adc_buf[192], 192 * sizeof(uint16_t));
	ecg_timestamp_us = micros();  // sử dụng TIM2
	adc_data_ready = 1;
}



void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
	uint32_t now = HAL_GetTick();

	    if (GPIO_Pin == BUTTON0_Pin) {
	        if (HAL_GPIO_ReadPin(BUTTON0_GPIO_Port, BUTTON0_Pin) == GPIO_PIN_SET) {
	            // Nút 1 được nhấn
	            if (!btn1_down) {
	                btn1_press_time = now;
	                btn1_down = 1;
	            }
	        } else {
	            // Nút 1 được nhả
	            btn1_down = 0;
	            btn1_flag = 1;  // Cờ xử lý sẽ check thời gian nhấn giữ
	        }
	    }

	    if (GPIO_Pin == BUTTON1_Pin) {
	        if (HAL_GPIO_ReadPin(BUTTON1_GPIO_Port, BUTTON1_Pin) == GPIO_PIN_SET) {
	            // Nút 2 được nhấn
	            if (!btn2_down) {
	                btn2_press_time = now;
	                btn2_down = 1;
	            }
	        } else {
	            // Nút 2 được nhả
	            btn2_down = 0;
	            btn2_flag = 1;
	        }
	    }
	    // Ghi nhận yêu cầu debounce
	        if (GPIO_Pin == BUTTON0_Pin) {
	            btn1_pending = 1;
	            btn1_debounce_tick = HAL_GetTick();
	        }

	        if (GPIO_Pin == BUTTON1_Pin) {
	            btn2_pending = 1;
	            btn2_debounce_tick = HAL_GetTick();
	        }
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
  __disable_irq();
  while (1)
  {
  }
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
