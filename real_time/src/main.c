/*
 * Sistema de controle de veiculo eletrico (simulacao Wokwi)
 *
 * Hardware:
 *  - Potenciometro "throttle" (acelerador)  -> GPIO34 (ADC1_CH6)
 *  - Potenciometro "slope"    (inclinacao)  -> GPIO32 (ADC1_CH4)
 *  - Botao "brake" (freio)                  -> GPIO14 (pull-up interno, ativo em LOW)
 *  - Servo "frontMotor" (motor dianteiro)   -> GPIO25 (PWM estilo servo, 50Hz)
 *  - Servo "rearMotor"  (motor traseiro)    -> GPIO19 (PWM estilo servo, 50Hz)
 *  - LED "regen"  (regeneracao de energia)  -> GPIO17
 *  - LED "warning" (alerta)                 -> GPIO4
 *  - Buzzer                                  -> GPIO23
 *  - LCD2004 (I2C, backpack PCF8574)         -> SDA GPIO21 / SCL GPIO22
 *
 * Logica geral:
 *  - O acelerador (throttle) define a intencao de aceleracao do veiculo.
 *  - O potenciometro de inclinacao (slope) simula uma rampa, de -50% a +50%.
 *  - Subindo (slope > 0) o veiculo perde velocidade mais facilmente.
 *  - Descendo (slope < 0) o veiculo ganha velocidade e, se o freio for
 *    acionado, entra em modo de frenagem regenerativa (LED regen aceso).
 *  - Se a velocidade ficar muito alta sem frenagem, o sistema aciona o
 *    alerta (LED warning + buzzer).
 *  - O LCD mostra acelerador, inclinacao, velocidade estimada e o estado
 *    atual do sistema.
 */

#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/adc.h"
#include "driver/i2c.h"
#include "esp_log.h"
#include "rom/ets_sys.h"

static const char *TAG = "ev_ctrl";

/* ---------------------------------------------------------------------- */
/*  Pinos                                                                  */
/* ---------------------------------------------------------------------- */
#define THROTTLE_ADC_CHANNEL    ADC1_CHANNEL_6   /* GPIO34 */
#define SLOPE_ADC_CHANNEL       ADC1_CHANNEL_4   /* GPIO32 */

#define BRAKE_GPIO              GPIO_NUM_14

#define FRONT_MOTOR_GPIO        GPIO_NUM_25
#define REAR_MOTOR_GPIO         GPIO_NUM_19

#define REGEN_LED_GPIO          GPIO_NUM_17
#define WARNING_LED_GPIO        GPIO_NUM_4
#define BUZZER_GPIO             GPIO_NUM_23

#define I2C_MASTER_SDA_GPIO     GPIO_NUM_21
#define I2C_MASTER_SCL_GPIO     GPIO_NUM_22
#define I2C_MASTER_PORT         I2C_NUM_0
#define I2C_MASTER_FREQ_HZ      100000
#define LCD_I2C_ADDR             0x27

/* ---------------------------------------------------------------------- */
/*  PWM (servo) configuracao                                              */
/* ---------------------------------------------------------------------- */
#define SERVO_LEDC_TIMER        LEDC_TIMER_0
#define SERVO_LEDC_MODE         LEDC_LOW_SPEED_MODE
#define SERVO_LEDC_RES          LEDC_TIMER_16_BIT
#define SERVO_FREQ_HZ           50

#define FRONT_MOTOR_CHANNEL     LEDC_CHANNEL_0
#define REAR_MOTOR_CHANNEL      LEDC_CHANNEL_1

#define SERVO_MIN_US            1000   /* 0%   -> motor parado            */
#define SERVO_MAX_US            2000   /* 100% -> motor em potencia maxima */

/* ---------------------------------------------------------------------- */
/*  Parametros de simulacao                                               */
/* ---------------------------------------------------------------------- */
#define LOOP_PERIOD_MS           100
#define MAX_SPEED                100.0f
#define OVERSPEED_THRESHOLD      85.0f
#define ACCEL_GAIN                0.8f   /* ganho do acelerador por ciclo  */
#define SLOPE_GAIN                0.5f   /* ganho do efeito de inclinacao  */
#define BRAKE_DECEL                6.0f  /* desaceleracao ao frear         */
#define COAST_DECEL                0.3f  /* atrito natural                 */

/* ===================================================================== */
/*  LCD2004 via PCF8574 (modo 4 bits, backlight ligado)                  */
/* ===================================================================== */

#define LCD_BACKLIGHT  0x08
#define LCD_ENABLE     0x04
#define LCD_RS         0x01

static esp_err_t lcd_i2c_write(uint8_t data)
{
    uint8_t buf = data | LCD_BACKLIGHT;
    return i2c_master_write_to_device(I2C_MASTER_PORT, LCD_I2C_ADDR, &buf, 1,
                                       1000 / portTICK_PERIOD_MS);
}

static void lcd_pulse_enable(uint8_t data)
{
    lcd_i2c_write(data | LCD_ENABLE);
    ets_delay_us(1);
    lcd_i2c_write(data & ~LCD_ENABLE);
    ets_delay_us(50);
}

static void lcd_write4(uint8_t nibble, uint8_t mode)
{
    uint8_t data = (nibble & 0xF0) | mode;
    lcd_i2c_write(data);
    lcd_pulse_enable(data);
}

static void lcd_send(uint8_t value, uint8_t mode)
{
    lcd_write4(value & 0xF0, mode);
    lcd_write4((value << 4) & 0xF0, mode);
}

static void lcd_cmd(uint8_t cmd)
{
    lcd_send(cmd, 0);
}

static void lcd_data(uint8_t data)
{
    lcd_send(data, LCD_RS);
}

static void lcd_clear(void)
{
    lcd_cmd(0x01);
    vTaskDelay(2 / portTICK_PERIOD_MS);
}

static void lcd_set_cursor(uint8_t col, uint8_t row)
{
    static const uint8_t row_offsets[] = { 0x00, 0x40, 0x14, 0x54 };
    lcd_cmd(0x80 | (col + row_offsets[row & 0x03]));
}

static void lcd_print(const char *str)
{
    while (*str) {
        lcd_data((uint8_t)*str++);
    }
}

static void lcd_print_line(uint8_t row, const char *str)
{
    char padded[21];
    memset(padded, ' ', sizeof(padded));
    padded[20] = '\0';
    size_t len = strlen(str);
    if (len > 20) {
        len = 20;
    }
    memcpy(padded, str, len);
    lcd_set_cursor(0, row);
    lcd_print(padded);
}

static void lcd_init(void)
{
    vTaskDelay(50 / portTICK_PERIOD_MS);
    lcd_write4(0x30, 0);
    vTaskDelay(5 / portTICK_PERIOD_MS);
    lcd_write4(0x30, 0);
    ets_delay_us(150);
    lcd_write4(0x30, 0);
    lcd_write4(0x20, 0); /* entra em modo 4-bit */

    lcd_cmd(0x28); /* 4 bits, 2 linhas (controlador), fonte 5x8 */
    lcd_cmd(0x0C); /* display on, cursor off, blink off */
    lcd_cmd(0x06); /* increment, sem deslocamento */
    lcd_clear();
}

static esp_err_t i2c_master_init(void)
{
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_MASTER_SDA_GPIO,
        .scl_io_num = I2C_MASTER_SCL_GPIO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ,
    };
    esp_err_t err = i2c_param_config(I2C_MASTER_PORT, &conf);
    if (err != ESP_OK) {
        return err;
    }
    return i2c_driver_install(I2C_MASTER_PORT, conf.mode, 0, 0, 0);
}

/* ===================================================================== */
/*  Perifericos auxiliares                                                */
/* ===================================================================== */

static void gpio_outputs_init(void)
{
    gpio_config_t out_conf = {
        .pin_bit_mask = (1ULL << REGEN_LED_GPIO) |
                         (1ULL << WARNING_LED_GPIO) |
                         (1ULL << BUZZER_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&out_conf);

    gpio_set_level(REGEN_LED_GPIO, 0);
    gpio_set_level(WARNING_LED_GPIO, 0);
    gpio_set_level(BUZZER_GPIO, 0);

    gpio_config_t brake_conf = {
        .pin_bit_mask = (1ULL << BRAKE_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&brake_conf);
}

static void adc_init(void)
{
    adc1_config_width(ADC_WIDTH_BIT_12);
    adc1_config_channel_atten(THROTTLE_ADC_CHANNEL, ADC_ATTEN_DB_12);
    adc1_config_channel_atten(SLOPE_ADC_CHANNEL, ADC_ATTEN_DB_12);
}

static void servo_pwm_init(void)
{
    ledc_timer_config_t timer_conf = {
        .speed_mode = SERVO_LEDC_MODE,
        .duty_resolution = SERVO_LEDC_RES,
        .timer_num = SERVO_LEDC_TIMER,
        .freq_hz = SERVO_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ledc_timer_config(&timer_conf);

    ledc_channel_config_t front_conf = {
        .gpio_num = FRONT_MOTOR_GPIO,
        .speed_mode = SERVO_LEDC_MODE,
        .channel = FRONT_MOTOR_CHANNEL,
        .timer_sel = SERVO_LEDC_TIMER,
        .duty = 0,
        .hpoint = 0,
    };
    ledc_channel_config(&front_conf);

    ledc_channel_config_t rear_conf = {
        .gpio_num = REAR_MOTOR_GPIO,
        .speed_mode = SERVO_LEDC_MODE,
        .channel = REAR_MOTOR_CHANNEL,
        .timer_sel = SERVO_LEDC_TIMER,
        .duty = 0,
        .hpoint = 0,
    };
    ledc_channel_config(&rear_conf);
}

/* Converte uma potencia de 0-100% em pulso de servo (1000-2000us) e
 * aplica no canal LEDC indicado. */
static void servo_set_power(ledc_channel_t channel, float power_percent)
{
    if (power_percent < 0.0f) {
        power_percent = 0.0f;
    } else if (power_percent > 100.0f) {
        power_percent = 100.0f;
    }

    uint32_t pulse_us = SERVO_MIN_US +
        (uint32_t)((SERVO_MAX_US - SERVO_MIN_US) * (power_percent / 100.0f));

    uint32_t max_duty = (1 << SERVO_LEDC_RES) - 1;
    uint32_t duty = (uint32_t)(((uint64_t)pulse_us * (max_duty + 1)) /
                                (1000000UL / SERVO_FREQ_HZ));

    ledc_set_duty(SERVO_LEDC_MODE, channel, duty);
    ledc_update_duty(SERVO_LEDC_MODE, channel);
}

/* Le um canal ADC1 com algumas amostras para reduzir ruido. */
static int adc_read_avg(adc1_channel_t channel, int samples)
{
    long sum = 0;
    for (int i = 0; i < samples; i++) {
        sum += adc1_get_raw(channel);
    }
    return (int)(sum / samples);
}

/* ===================================================================== */
/*  Tarefa principal de controle                                          */
/* ===================================================================== */

static void control_task(void *arg)
{
    float speed = 0.0f;          /* velocidade estimada do veiculo (0-100) */
    bool buzzer_state = false;
    TickType_t last_beep_toggle = 0;

    char line[21];

    while (1) {
        /* ----- Leitura dos sensores ----- */
        int throttle_raw = adc_read_avg(THROTTLE_ADC_CHANNEL, 8);
        int slope_raw = adc_read_avg(SLOPE_ADC_CHANNEL, 8);
        bool brake_pressed = (gpio_get_level(BRAKE_GPIO) == 0);

        float throttle_pct = (throttle_raw / 4095.0f) * 100.0f;          /* 0..100 % */
        float slope_pct = ((slope_raw / 4095.0f) * 100.0f) - 50.0f;      /* -50..+50 % */

        /* ----- Modelo de movimento ----- */
        float slope_effect = -(slope_pct * SLOPE_GAIN) / 10.0f; /* sobe: freia, desce: acelera */

        if (brake_pressed) {
            /* Frenagem: se estiver descendo, regenera energia */
            speed -= BRAKE_DECEL;
        } else {
            speed += (throttle_pct * ACCEL_GAIN) / 10.0f;
            speed += slope_effect;
            speed -= COAST_DECEL;
        }

        if (speed < 0.0f) {
            speed = 0.0f;
        } else if (speed > MAX_SPEED) {
            speed = MAX_SPEED;
        }

        bool regenerating = brake_pressed && (slope_pct < 0.0f) && (speed > 0.5f);
        bool overspeed = (speed >= OVERSPEED_THRESHOLD) && !brake_pressed;

        /* ----- Atuacao nos motores ----- */
        float motor_power = brake_pressed ? 0.0f : speed;
        servo_set_power(FRONT_MOTOR_CHANNEL, motor_power);
        servo_set_power(REAR_MOTOR_CHANNEL, motor_power);

        /* ----- LEDs e buzzer ----- */
        gpio_set_level(REGEN_LED_GPIO, regenerating ? 1 : 0);
        gpio_set_level(WARNING_LED_GPIO, overspeed ? 1 : 0);

        if (overspeed) {
            TickType_t now = xTaskGetTickCount();
            if ((now - last_beep_toggle) >= pdMS_TO_TICKS(250)) {
                buzzer_state = !buzzer_state;
                gpio_set_level(BUZZER_GPIO, buzzer_state);
                last_beep_toggle = now;
            }
        } else {
            gpio_set_level(BUZZER_GPIO, 0);
            buzzer_state = false;
        }

        /* ----- LCD ----- */
        const char *status;
        if (brake_pressed) {
            status = regenerating ? "FREIO + REGEN" : "FREANDO";
        } else if (overspeed) {
            status = "ALERTA VELOCIDADE";
        } else {
            status = "EM MARCHA";
        }

        lcd_print_line(0, "Controle EV - Wokwi");

        snprintf(line, sizeof(line), "Acel:%3.0f%% Inc:%+4.0f%%", throttle_pct, slope_pct);
        lcd_print_line(1, line);

        snprintf(line, sizeof(line), "Vel: %3.0f%%", speed);
        lcd_print_line(2, line);

        lcd_print_line(3, status);

        ESP_LOGI(TAG, "throttle=%.1f%% slope=%+.1f%% speed=%.1f%% brake=%d regen=%d warn=%d",
                 throttle_pct, slope_pct, speed, brake_pressed, regenerating, overspeed);

        vTaskDelay(pdMS_TO_TICKS(LOOP_PERIOD_MS));
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "Inicializando sistema de controle do veiculo eletrico...");

    gpio_outputs_init();
    adc_init();
    servo_pwm_init();

    ESP_ERROR_CHECK(i2c_master_init());
    lcd_init();
    lcd_print_line(0, "Controle EV - Wokwi");
    lcd_print_line(1, "Inicializando...");

    xTaskCreate(control_task, "control_task", 4096, NULL, 5, NULL);
}
