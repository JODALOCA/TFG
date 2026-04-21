#include <math.h>
#include <stdint.h>
#include "driver/gpio.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const gpio_num_t outputPin1 = GPIO_NUM_4;   // Rama A
static const gpio_num_t outputPin2 = GPIO_NUM_13;  // Rama B

static constexpr float frecuenciaOndaTriangular = 5000.0f; // 5000 Hz para unipolar - 5050 Hz para bipolar
static constexpr float frecuenciaSenoidal      = 50.0f;    // 50 Hz
static constexpr float ma                      = 1.0f;     // 0.6, 1.0 o 1.4
static constexpr int64_t samplePeriodUS        = 10;
static constexpr float SAMPLE_FREQ_HZ          = 100000.0f;
static constexpr float TWO_PI                  = 6.28318530717958647692f;

static constexpr int SINE_TABLE_SIZE = 2000;
static float sineTable[SINE_TABLE_SIZE];

static void init_tables()
{
    for (int i = 0; i < SINE_TABLE_SIZE; i++) {
        float fase = (TWO_PI * i) / SINE_TABLE_SIZE;
        sineTable[i] = sinf(fase);
    }
}

static void pwm_task(void *arg)
{
    gpio_reset_pin(outputPin1);
    gpio_reset_pin(outputPin2);
    gpio_set_direction(outputPin1, GPIO_MODE_OUTPUT);
    gpio_set_direction(outputPin2, GPIO_MODE_OUTPUT);

    // Fases normalizadas entre 0 y 1
    float faseSeno = 0.0f;
    float faseTri  = 0.0f;

    const float incSeno = frecuenciaSenoidal / SAMPLE_FREQ_HZ;        
    const float incTri  = frecuenciaOndaTriangular / SAMPLE_FREQ_HZ;

    int64_t nextSampleUS = esp_timer_get_time();

    while (true) {
        int64_t nowUS = esp_timer_get_time();

        while (nowUS >= nextSampleUS) {
            nextSampleUS += samplePeriodUS;

            // Avance de fase seno
            faseSeno += incSeno;
            if (faseSeno >= 1.0f) {
                faseSeno -= 1.0f;
            }

            // Avance de fase triangular
            faseTri += incTri;
            if (faseTri >= 1.0f) {
                faseTri -= 1.0f;
            }

            // Referencia senoidal a partir de tabla
            int sineIndex = (int)(faseSeno * SINE_TABLE_SIZE);
            if (sineIndex >= SINE_TABLE_SIZE) {
                sineIndex = SINE_TABLE_SIZE - 1;
            }

            float ondaSenoidal = ma * sineTable[sineIndex];
            float ondaSenoidalInferior = -ondaSenoidal;

            // Onda triangular entre -1 y +1
            float ondaTriangular;
            if (faseTri < 0.5f) {
                ondaTriangular = 4.0f * faseTri - 1.0f;   // -1 -> +1
            } else {
                ondaTriangular = 3.0f - 4.0f * faseTri;   // +1 -> -1
            }

            int pwmA, pwmB;

            // =====================================================
            // MODULACIÓN UNIPOLAR
            // Cada rama se compara con una senoide opuesta
            // =====================================================
            pwmA = (ondaSenoidal > ondaTriangular) ? 1 : 0;
            pwmB = (ondaSenoidalInferior > ondaTriangular) ? 1 : 0;

            // =====================================================
            // MODULACIÓN BIPOLAR
            // Se compara una única senoide con la triangular
            // y la segunda rama se obtiene como complemento
            // =====================================================
            // pwmA = (ondaSenoidal > ondaTriangular) ? 1 : 0;
            // pwmB = (ondaSenoidal > ondaTriangular) ? 0 : 1;

            gpio_set_level(outputPin1, pwmA);
            gpio_set_level(outputPin2, pwmB);

            nowUS = esp_timer_get_time();
        }
    }
}

extern "C" void app_main(void)
{
    init_tables();

    xTaskCreatePinnedToCore(
        pwm_task,
        "pwm_task",
        4096,
        nullptr,
        configMAX_PRIORITIES - 1,
        nullptr,
        1   // CPU1
    );
}