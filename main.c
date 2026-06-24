#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/ledc.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_log.h"

static const char *TAG = "Mini Project";

// ==========================================
// 1. НАСТРОЙКИ ЖЕЛЕЗА (БЫЛО: разбросано по всему файлу. СТАЛО: единый блок конфигурации)
// ==========================================
#define ADC_CHANNEL         ADC_CHANNEL_8   // Pin 9
#define ADC_UNIT            ADC_UNIT_1
#define ADC_ATTEN           ADC_ATTEN_DB_12
#define ADC_BITWIDTH        ADC_BITWIDTH_12

#define SERVO_PIN           14
#define SERVO_FREQ          50
#define SERVO_PERIOD_US     20000 // СТАЛО: Перевели период в микросекунды для точной математики (1 000 000 / 50 Гц)
#define SERVO_RESOLUTION    LEDC_TIMER_12_BIT
#define SERVO_MAX_DUTY      ((1 << SERVO_RESOLUTION) - 1) // Для 12 бит это 4095
#define SERVO_UNIT          LEDC_TIMER_0
#define SERVO_CHANNEL       LEDC_CHANNEL_0

#define SUPERLOOP_DELAY     100

// ==========================================
// 2. АРХИТЕКТУРА ДАННЫХ (БЫЛО: статические переменные. СТАЛО: логические структуры)
// ==========================================
typedef struct {
    int min_mv;
    int max_mv;
} SensorConfig;

typedef struct {
    int min_deg;
    int max_deg;
    int min_us;
    int max_us;
} ServoConfig;

// Упаковываем все настройки калибровки в удобные контейнеры
const SensorConfig light_cfg = { .min_mv = 50,  .max_mv = 3000 };
const ServoConfig  servo_cfg = { .min_deg = 10, .max_deg = 170, .min_us = 500, .max_us = 2500 };

// Глобальные хэндлы для АЦП
adc_oneshot_unit_handle_t adc_handle;
adc_cali_handle_t cali_handle;

// ==========================================
// 3. МАТЕМАТИКА И ВСПОМОГАТЕЛЬНЫЕ ФУНКЦИИ
// ==========================================
static int val_clamp(int value, int val_min, int val_max) {
    if (value < val_min) return val_min;
    if (value > val_max) return val_max;
    return value;
}

// БЫЛО: mad_map. СТАЛО: map_value (классическое и понятное имя для этой функции)
static int map_value(int value, int in_min, int in_max, int out_min, int out_max) {
    if (in_min == in_max) return out_max; // Защита от деления на ноль
    value = val_clamp(value, in_min, in_max);
    return out_min + (value - in_min) * (out_max - out_min) / (in_max - in_min);
}

// ==========================================
// 4. ИНИЦИАЛИЗАЦИЯ ЖЕЛЕЗА
// ==========================================
static void ldr_init(void) {
    adc_oneshot_unit_init_cfg_t unit_config = { .unit_id = ADC_UNIT };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_config, &adc_handle));

    adc_oneshot_chan_cfg_t channel_config = {
        .atten = ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle, ADC_CHANNEL, &channel_config));

    adc_cali_curve_fitting_config_t cfg = {
        .unit_id = ADC_UNIT,
        .chan = ADC_CHANNEL,
        .atten = ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH,
    };
    ESP_ERROR_CHECK(adc_cali_create_scheme_curve_fitting(&cfg, &cali_handle));
    ESP_LOGI(TAG, "ADC and Calibration initialized.");
}

static void servo_init(void) {
    ledc_timer_config_t timer_config = {
        .speed_mode       = LEDC_LOW_SPEED_MODE,
        .timer_num        = SERVO_UNIT,
        .duty_resolution  = SERVO_RESOLUTION,
        .freq_hz          = SERVO_FREQ,
        .clk_cfg          = LEDC_AUTO_CLK
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_config));

    ledc_channel_config_t channel_config = {
        .speed_mode     = LEDC_LOW_SPEED_MODE,
        .channel        = SERVO_CHANNEL,
        .timer_sel      = SERVO_UNIT,
        .intr_type      = LEDC_INTR_DISABLE,
        .gpio_num       = SERVO_PIN,
        .duty           = 0
    };
    ESP_ERROR_CHECK(ledc_channel_config(&channel_config));
    ESP_LOGI(TAG, "Servo PWM initialized.");
}

// ==========================================
// 5. ЛОГИКА УПРАВЛЕНИЯ
// ==========================================
static void update_servo_position(int light_mv) {
    // 1. Ограничиваем входные данные
    light_mv = val_clamp(light_mv, light_cfg.min_mv, light_cfg.max_mv);

    // 2. Переводим милливольты в градусы
    int val_deg = map_value(light_mv, light_cfg.min_mv, light_cfg.max_mv, servo_cfg.min_deg, servo_cfg.max_deg);
    
    // 3. Переводим градусы в микросекунды (длительность импульса)
    int val_us = map_value(val_deg, servo_cfg.min_deg, servo_cfg.max_deg, servo_cfg.min_us, servo_cfg.max_us);

    // БЫЛО: uint32_t duty = (uint32_t)(4095 / 20) * val_us / 1000; (Магические числа и потеря точности из-за целочисленного деления 4095/20)
    // СТАЛО: Чистая и точная формула пропорции: (Нужное_Время_мкс * Макс_Регистр) / Весь_Период_мкс
    uint32_t duty = (val_us * SERVO_MAX_DUTY) / SERVO_PERIOD_US;

    ESP_LOGI(TAG, "Light: %4d mV | Angle: %3d° | Pulse: %4d us | Duty: %lu", light_mv, val_deg, val_us, duty);

    // Применяем сигнал
    ESP_ERROR_CHECK(ledc_set_duty(LEDC_LOW_SPEED_MODE, SERVO_CHANNEL, duty));
    ESP_ERROR_CHECK(ledc_update_duty(LEDC_LOW_SPEED_MODE, SERVO_CHANNEL));
}

// ==========================================
// 6. ТОЧКА ВХОДА (SUPERLOOP)
// ==========================================
void app_main(void) {
    ESP_LOGI(TAG, "Starting Smart Light-Servo system...");
    
    // БЫЛО: Вызов инициализации без визуального разделения
    // СТАЛО: Понятный блок старта
    ldr_init();
    servo_init();

    int raw_adc;
    int voltage_mv;

    while(1) {
        // Читаем сырые данные с фоторезистора
        ESP_ERROR_CHECK(adc_oneshot_read(adc_handle, ADC_CHANNEL, &raw_adc));
        
        // Превращаем сырые данные в честные милливольты через калибровку ESP32
        ESP_ERROR_CHECK(adc_cali_raw_to_voltage(cali_handle, raw_adc, &voltage_mv));

        // Обновляем позицию сервопривода на основе света
        update_servo_position(voltage_mv);

        // Пауза (TickRate)
        vTaskDelay(pdMS_TO_TICKS(SUPERLOOP_DELAY));
    }
}