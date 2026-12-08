#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "hardware/spi.h"
#include "hardware/i2c.h"
#include "hardware/adc.h"
#include "hardware/pio.h"
#include "hardware/pio_instructions.h"
#include "hardware/clocks.h"

// =====================================================================
// 1. РАСПИНОВКА СОГЛАСНО СХЕМЕ KALIMBA
// =====================================================================

// Кнопки управления интерфейсом (активный LOW, внутренний Pull-Up)
#define PIN_BTN_UP     0
#define PIN_BTN_DOWN   1
#define PIN_BTN_LEFT   2
#define PIN_BTN_RIGHT  3
#define PIN_BTN_OK     22

// Шина I2C0: модуль ADS1115 (реостат громкости R1 на входе A0)
#define PIN_I2C_SDA    4
#define PIN_I2C_SCL    5
#define ADS1115_ADDR   0x48

// Шина I2S: ЦАП PCM5102A (PIO0, XSMT подтянут к 3.3V)
#define PIN_I2S_BCK    6
#define PIN_I2S_LRCK   7
#define PIN_I2S_DIN    8

// Галетный переключатель RS-07 (4 положения, активный LOW)
#define PIN_SW_POS1    10
#define PIN_SW_POS2    11
#define PIN_SW_POS3    12
#define PIN_SW_POS4    13

// Дисплей ILI9341 2.8" (SPI0, 320x240, RGB565)
#define PIN_LCD_DC     14
#define PIN_LCD_RST    15
#define PIN_LCD_MISO   16
#define PIN_LCD_CS     17
#define PIN_LCD_SCK    18
#define PIN_LCD_MOSI   19

// Пин режима PWM встроенного DC-DC преобразователя RP2040 (снижает шум АЦП)
#define PIN_SMPS_PWM   23

// Вход АЦП от предусилителя MAX4466EXK+ (два параллельных пьезодатчика HX-2212)
#define PIN_PIEZO_ADC0 26

// =====================================================================
// 2. ПАРАМЕТРЫ АУДИО, DSP И ИНТЕРФЕЙСА
// =====================================================================

#define SAMPLE_RATE          32000   // 32 кГц -> точный делитель PIO и стабильный ФАПЧ PCM5102A
#define WINDOW_SAMPLES       1024    // Окно анализа ноты: 32 мс
#define NUM_NOTES            8       // 1..7 и 1. (C4, D4, E4, F4, G4, A4, B4, C5)
#define DELAY_BUF_SIZE       7200    // Буфер эха (~225 мс при 32 кГц)
#define SINE_LUT_SIZE        512     // Таблица синуса для чистого синтезатора

// Параметры области осциллографа (двойная буферизация без мерцания)
#define WAVE_X               16
#define WAVE_Y               64
#define WAVE_W               288
#define WAVE_H               112
#define WAVE_POINTS          288
#define IDLE_TIMEOUT_MS      20000   // Автовозврат к танцующей волне через 20 секунд

// Настройки чувствительности пьезотракта MAX4466
#define NOISE_GATE_OPEN      4       // Открытие шумоподавителя (отсчеты АЦП)
#define NOISE_GATE_CLOSE     2       // Закрытие шумоподавителя (гистерезис)
#define PIEZO_GAIN           95      // Усиление живого сигнала с MAX4466
#define PLUCK_PP_THRESH      28      // Порог размаха (Peak-to-Peak) для фиксации щипка

// Цветовая палитра (RGB565)
#define COL_BG_NAVY          0x0843
#define COL_BG_PANEL         0x08E6
#define COL_BG_GRID          0x1148
#define COL_HEADER           0x0190
#define COL_MIPT_BLUE        0x03DF
#define COL_MIPT_CYAN        0x07FF
#define COL_WHITE            0xFFFF
#define COL_SILVER           0xBDF7
#define COL_DARK_GRAY        0x4228
#define COL_GREEN            0x07E0
#define COL_YELLOW           0xFFE0
#define COL_ORANGE           0xFD20
#define COL_RED              0xF800

typedef enum {
    FX_CLEAN      = 0,
    FX_OVERDRIVE  = 1,
    FX_DISTORTION = 2,
    FX_DELAY      = 3
} effect_mode_t;

typedef enum {
    UI_STATE_WAVE = 0, // Экран по умолчанию: Танцующая волна + Тюнер
    UI_STATE_MENU = 1, // Главное меню выбора мелодий + Логотип МФТИ
    UI_STATE_GAME = 2  // Игра «Падающие ноты»
} ui_state_t;

static const float NOTE_FREQS[NUM_NOTES] = {
    261.63f, 293.66f, 329.63f, 349.23f,
    392.00f, 440.00f, 493.88f, 523.25f
};

static const char *NOTE_NAMES[NUM_NOTES] = {
    "C4", "D4", "E4", "F4", "G4", "A4", "B4", "C5"
};

static const char *NOTE_JIANPU[NUM_NOTES] = {
    "1", "2", "3", "4", "5", "6", "7", "1."
};

static const uint16_t NOTE_COLORS[NUM_NOTES] = {
    0xF800, // 1  (C4)  - Красный
    0xFD20, // 2  (D4)  - Оранжевый
    0xFFE0, // 3  (E4)  - Желтый
    0x07E0, // 4  (F4)  - Зеленый
    0x07FF, // 5  (G4)  - Бирюзовый
    0x3B9F, // 6  (A4)  - Голубой МФТИ
    0xB81F, // 7  (B4)  - Фиолетовый
    0xF81F  // 1. (C5)  - Пурпурный
};

static const char *FX_NAMES[4] = {
    "CLEAN", "OVERDRIVE", "DISTORTION", "DELAY/ECHO"
};

// =====================================================================
// 3. ГЛОБАЛЬНОЕ СОСТОЯНИЕ МЕЖДУ CORE 0 И CORE 1
// =====================================================================

static volatile int32_t g_master_vol_q12 = 3686; // 0..4096 (по умолчанию ~90%)
static volatile effect_mode_t g_effect_mode = FX_CLEAN;

// Встроенный синтезатор (приветственный аккорд и режим Auto Demo)
static volatile uint32_t g_synth_phase_inc = 0;
static volatile int32_t  g_synth_rem_samples = 0;
static volatile int32_t  g_synth_total_samples = 1;

// Телеметрия пьезодатчиков и детектора нот
static volatile int32_t  g_dc_gp26 = 2048;
static volatile int32_t  g_pp_gp26 = 0;
static volatile int      g_detected_note = -1;
static volatile float    g_detected_freq_hz = 0.0f;
static volatile uint32_t g_note_detect_time = 0;
static volatile uint32_t g_pluck_id = 0;
static volatile bool     g_diag_pluck_flag = false;

// Данные для осциллографа «Танцующая волна»
static volatile int32_t  g_wave_amplitude = 0;
static volatile int8_t   g_wave_buffer[WAVE_POINTS];

// DSP таблицы и буферы
static int32_t goertzel_coeff_q14[NUM_NOTES];
static int16_t sine_lut[SINE_LUT_SIZE];
static int16_t delay_buffer[DELAY_BUF_SIZE];
static uint32_t delay_idx = 0;

// Кадровый буфер волны в RAM (устраняет мерцание дисплея полностью)
static uint8_t wave_fb[WAVE_W * WAVE_H * 2];

static void trigger_synth_tone(float freq, int duration_ms) {
    int32_t total = (duration_ms * SAMPLE_RATE) / 1000;
    if (total < 1) total = 1;
    g_synth_phase_inc = (uint32_t)((freq * 4294967296.0f) / (float)SAMPLE_RATE);
    g_synth_total_samples = total;
    g_synth_rem_samples = total;
}

// =====================================================================
// 4. ЭТАЛОННЫЙ I2S ДРАЙВЕР НА PIO0 С SIDE-SET (32 кГц, 64 ТАКТА/КАДР)
// =====================================================================
static void init_pio_i2s(PIO pio, uint sm) {
    uint16_t i2s_prog_instr[8] = {
        pio_encode_out(pio_pins, 1)  | pio_encode_sideset(2, 0b00),
        pio_encode_jmp_x_dec(0)      | pio_encode_sideset(2, 0b01),
        pio_encode_out(pio_pins, 1)  | pio_encode_sideset(2, 0b10),
        pio_encode_set(pio_x, 14)    | pio_encode_sideset(2, 0b11),
        pio_encode_out(pio_pins, 1)  | pio_encode_sideset(2, 0b10),
        pio_encode_jmp_x_dec(4)      | pio_encode_sideset(2, 0b11),
        pio_encode_out(pio_pins, 1)  | pio_encode_sideset(2, 0b00),
        pio_encode_set(pio_x, 14)    | pio_encode_sideset(2, 0b01)
    };

    struct pio_program prog = {
        .instructions = i2s_prog_instr,
        .length = 8,
        .origin = 0
    };

    uint offset = pio_add_program(pio, &prog);
    pio_sm_config c = pio_get_default_sm_config();

    sm_config_set_wrap(&c, offset + 0, offset + 7);
    sm_config_set_out_pins(&c, PIN_I2S_DIN, 1);
    sm_config_set_sideset_pins(&c, PIN_I2S_BCK);
    sm_config_set_sideset(&c, 2, false, false);
    sm_config_set_out_shift(&c, false, true, 32);
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);

    float div = (float)clock_get_hz(clk_sys) / (float)(SAMPLE_RATE * 64);
    sm_config_set_clkdiv(&c, div);

    pio_gpio_init(pio, PIN_I2S_BCK);
    pio_gpio_init(pio, PIN_I2S_LRCK);
    pio_gpio_init(pio, PIN_I2S_DIN);
    pio_sm_set_consecutive_pindirs(pio, sm, PIN_I2S_BCK, 3, true);

    pio_sm_init(pio, sm, offset, &c);
    pio_sm_clear_fifos(pio, sm);
    pio_sm_exec(pio, sm, pio_encode_set(pio_x, 14) | pio_encode_sideset(2, 0b00));

    // Заполняем TX FIFO тишиной перед стартом, чтобы исключить первый underrun
    for (int i = 0; i < 4; i++) {
        pio_sm_put(pio, sm, 0);
    }
    pio_sm_set_enabled(pio, sm, true);
}

// =====================================================================
// 5. ЯДРО 1: СВЕРХЧИСТЫЙ ЦЕЛОЧИСЛЕННЫЙ DSP-ТРАКТ, ЭФФЕКТЫ И ТЮНЕР
// =====================================================================
static void core1_audio_entry(void) {
    // Предрасчет коэффициентов до входа в цикл 32 кГц
    for (int i = 0; i < NUM_NOTES; i++) {
        float omega = (2.0f * 3.14159265f * NOTE_FREQS[i]) / (float)SAMPLE_RATE;
        goertzel_coeff_q14[i] = (int32_t)(2.0f * cosf(omega) * 16384.0f);
    }
    for (int i = 0; i < SINE_LUT_SIZE; i++) {
        sine_lut[i] = (int16_t)(sinf((2.0f * 3.14159265f * (float)i) / (float)SINE_LUT_SIZE) * 32767.0f);
    }

    // Фиксируем мультиплексор строго на GP26 (ADC0) для исключения помех коммутации
    adc_select_input(0);

    // Точная калибровка начального DC смещения по 64 замерам (без стартового щелчка)
    int32_t dc_sum = 0;
    for (int i = 0; i < 64; i++) {
        dc_sum += (int32_t)adc_read();
    }
    int32_t dc_est = (dc_sum >> 6) << 8;

    // 2-полюсный ФНЧ Баттерворта fc = 3.2 кГц (Q14) — режет писк пьезы и ВЧ-наводку SPI
    const int32_t in_b0 = 1105, in_b1 = 2211, in_b2 = 1105;
    const int32_t in_a1 = 18727, in_a2 = -6763; // инвертированные знаки для y = b*x + a*y
    int32_t in_x1 = 0, in_x2 = 0, in_y1 = 0, in_y2 = 0;

    // 2-полюсный симулятор гитарного кабинета fc = 1.8 кГц, Q = 0.85 (Q14) для Distortion
    const int32_t cab_b0 = 407, cab_b1 = 814, cab_b2 = 407;
    const int32_t cab_a1 = 23688, cab_a2 = -8932;
    int32_t cab_x1 = 0, cab_x2 = 0, cab_y1 = 0, cab_y2 = 0;

    // Вспомогательные фильтры теплоты и тембра эффектов
    int32_t warm_lp = 0;
    int32_t tone_lp = 0;
    int32_t echo_lp = 0;
    int32_t dist_pre_hp = 0;

    // Огибающая плавного шумоподавителя с гистерезисом
    int32_t env_q4 = 0;
    int32_t gate_gain_q8 = 0;
    bool gate_is_open = false;

    // Детектор нот и частоты
    int32_t q1[NUM_NOTES] = {0};
    int32_t q2[NUM_NOTES] = {0};
    int sample_cnt = 0;
    int32_t min_raw = 4095, max_raw = 0;
    int32_t prev_pp = 0;
    int quiet_windows = 2;

    int32_t bp_tuner = 0;
    int32_t prev_bp = 0;
    int zc_count = 0;
    int first_zc = -1, last_zc = -1, zc_timer = 0;

    // Захват волны для экрана
    int wave_idx = 0, wave_decim = 0;
    int32_t prev_vis = 0;
    bool wave_capturing = false;
    uint32_t synth_phase = 0;

    while (true) {
        // 1. 2x передискретизация АЦП на GP26 (-3 дБ белого шума квантования)
        int32_t r1 = (int32_t)adc_read();
        int32_t r2 = (int32_t)adc_read();
        int32_t raw = (r1 + r2) >> 1;

        if (raw < min_raw) min_raw = raw;
        if (raw > max_raw) max_raw = raw;

        // Вычитание постоянной составляющей (~25 Гц ФВЧ против сетевого фона 50 Гц)
        dc_est += ((raw << 8) - dc_est) >> 8;
        int32_t raw_ac = raw - (dc_est >> 8);

        // 2. Входной 2-полюсный ФНЧ Баттерворта (~3.2 кГц)
        int32_t lpf_acc = in_b0 * raw_ac + in_b1 * in_x1 + in_b2 * in_x2 +
                          in_a1 * in_y1 + in_a2 * in_y2;
        int32_t clean_ac = lpf_acc >> 14;
        in_x2 = in_x1; in_x1 = raw_ac;
        in_y2 = in_y1; in_y1 = clean_ac;

        // 3. Плавный шумоподавитель с гистерезисом (Noise Gate без щелчков)
        int32_t abs_in_q4 = abs(clean_ac) << 4;
        if (abs_in_q4 > env_q4) {
            env_q4 += (abs_in_q4 - env_q4) >> 1; // Быстрая атака
        } else {
            env_q4 += (abs_in_q4 - env_q4) >> 9; // Мягкий релиз (~16 мс)
        }
        int32_t env_cts = env_q4 >> 4;

        effect_mode_t mode = g_effect_mode;
        int32_t open_th  = (mode == FX_DISTORTION) ? (NOISE_GATE_OPEN + 2)  : NOISE_GATE_OPEN;
        int32_t close_th = (mode == FX_DISTORTION) ? (NOISE_GATE_CLOSE + 2) : NOISE_GATE_CLOSE;

        if (!gate_is_open) {
            if (env_cts >= open_th) gate_is_open = true;
        } else {
            if (env_cts <= close_th) gate_is_open = false;
        }

        int32_t target_gain = gate_is_open ? 256 : 0;
        if (target_gain > gate_gain_q8) {
            gate_gain_q8 += (target_gain - gate_gain_q8) >> 3; // Открытие ~0.5 мс
            if (gate_gain_q8 > 250) gate_gain_q8 = 256;
        } else {
            gate_gain_q8 += (target_gain - gate_gain_q8) >> 7; // Плавное закрытие ~8 мс
        }

        int32_t gated_sig = (clean_ac * gate_gain_q8) >> 8;
        int32_t x = gated_sig * PIEZO_GAIN;

        // 4. Табличный встроенный синтезатор (для приветствия и Auto Demo)
        int32_t rem = g_synth_rem_samples;
        if (rem > 0) {
            uint32_t idx1 = (synth_phase >> 23) & (SINE_LUT_SIZE - 1);
            uint32_t idx2 = (synth_phase >> 22) & (SINE_LUT_SIZE - 1);
            int32_t wave = (int32_t)sine_lut[idx1] + ((int32_t)sine_lut[idx2] >> 2);
            // Мягкая атака (первые 10 мс) + экспоненциальный спад колокольчика
            int32_t elapsed = g_synth_total_samples - rem;
            int32_t atk_q10 = (elapsed < 320) ? ((elapsed << 10) / 320) : 1024;
            int32_t dec_q10 = (rem << 10) / g_synth_total_samples;
            int32_t env_q10 = (atk_q10 * dec_q10) >> 10;
            int32_t synth_out = (((wave * env_q10) >> 10) * 14000) >> 15;
            x += synth_out;
            synth_phase += g_synth_phase_inc;
            g_synth_rem_samples = rem - 1;
        }

        // 5. Захват формы волны для экрана «Танцующая волна»
        int32_t vis = (gated_sig * 2) + (x >> 8);
        if (!wave_capturing) {
            if (prev_vis < 0 && vis >= 0 && abs(vis) > 5) {
                wave_capturing = true;
                wave_idx = 0;
            }
        } else {
            wave_decim++;
            if (wave_decim >= 3) {
                wave_decim = 0;
                int32_t sc = vis >> 1;
                if (sc > 52) sc = 52;
                if (sc < -52) sc = -52;
                g_wave_buffer[wave_idx++] = (int8_t)sc;
                if (wave_idx >= WAVE_POINTS) wave_capturing = false;
            }
        }
        prev_vis = vis;

        // 6. Детектор нот (Частотомер переходов через 0 + резервный Герцель Q14)
        bp_tuner += (clean_ac - bp_tuner) >> 3;
        if (prev_bp < 0 && bp_tuner >= 0 && abs(clean_ac) > 4) {
            if (first_zc < 0) first_zc = zc_timer;
            last_zc = zc_timer;
            zc_count++;
        }
        prev_bp = bp_tuner;
        zc_timer++;

        for (int i = 0; i < NUM_NOTES; i++) {
            int32_t q0 = (int32_t)(((int64_t)goertzel_coeff_q14[i] * q1[i]) >> 14) - q2[i] + clean_ac;
            q2[i] = q1[i];
            q1[i] = q0;
        }

        sample_cnt++;
        if (sample_cnt >= WINDOW_SAMPLES) {
            int32_t pp = max_raw - min_raw;
            g_dc_gp26 = dc_est >> 8;
            g_pp_gp26 = pp;
            g_wave_amplitude = (pp > NOISE_GATE_OPEN * 2) ? (pp >> 1) : 0;

            if (pp >= PLUCK_PP_THRESH) {
                int detected_idx = -1;
                float meas_hz = 0.0f;

                if (zc_count >= 3 && last_zc > first_zc) {
                    meas_hz = ((float)(zc_count - 1) * (float)SAMPLE_RATE) / (float)(last_zc - first_zc);
                    if (meas_hz >= 170.0f && meas_hz <= 760.0f) {
                        float min_d = 9999.0f;
                        for (int i = 0; i < NUM_NOTES; i++) {
                            float d = fabsf(meas_hz - NOTE_FREQS[i]);
                            if (d < min_d) { min_d = d; detected_idx = i; }
                        }
                    }
                }

                if (detected_idx < 0) {
                    int64_t best_mag = 600000LL;
                    for (int i = 0; i < NUM_NOTES; i++) {
                        int64_t mag = (int64_t)q1[i] * q1[i] + (int64_t)q2[i] * q2[i] -
                                      (((int64_t)goertzel_coeff_q14[i] * q1[i] * q2[i]) >> 14);
                        if (mag > best_mag) {
                            best_mag = mag;
                            detected_idx = i;
                            meas_hz = NOTE_FREQS[i];
                        }
                    }
                }

                if (detected_idx >= 0) {
                    // Засчитываем новый щипок (атака после паузы или заметный скачок энергии)
                    if (quiet_windows >= 1 || pp > (prev_pp + 12) || pp > ((prev_pp * 5) >> 2)) {
                        g_pluck_id++;
                        g_diag_pluck_flag = true;
                    }
                    g_detected_note = detected_idx;
                    g_detected_freq_hz = meas_hz;
                    g_note_detect_time = to_ms_since_boot(get_absolute_time());
                }
                quiet_windows = 0;
            } else {
                if (quiet_windows < 10) quiet_windows++;
            }

            prev_pp = pp;
            memset(q1, 0, sizeof(q1));
            memset(q2, 0, sizeof(q2));
            sample_cnt = 0;
            min_raw = 4095; max_raw = 0;
            zc_count = 0; first_zc = -1; last_zc = -1; zc_timer = 0;
        }

        // 7. 4 качественных режима звука (CLEAN, OVERDRIVE, DISTORTION+CAB, DELAY)
        int32_t y = 0;

        if (mode == FX_CLEAN) {
            // Теплота деревянного резонатора калимбы (+2 дБ в районе 280 Гц) + мягкий лимитер
            warm_lp += (x - warm_lp) >> 5;
            int32_t clean_warm = x + (warm_lp >> 2);
            int32_t ax = abs(clean_warm);
            if (ax > 22000) {
                y = (clean_warm > 0) ? (22000 + ((clean_warm - 22000) >> 2))
                                     : (-22000 + ((clean_warm + 22000) >> 2));
            } else {
                y = clean_warm;
            }
        } else if (mode == FX_OVERDRIVE) {
            // Теплый ламповый Overdrive с легкой асимметрией (четные гармоники)
            int32_t d = x * 3;
            int32_t drv = (d >= 0) ? (int32_t)(((int64_t)d * 25000) / (9500 + d))
                                   : (int32_t)(((int64_t)d * 21000) / (9500 - d));
            tone_lp += (drv - tone_lp) >> 1;
            y = tone_lp;
        } else if (mode == FX_DISTORTION) {
            // Срез мутного низа до перегруза -> 2-ступенчатое плавное насыщение -> 2-полюсный кабсим 1.8 кГц
            dist_pre_hp += (x - dist_pre_hp) >> 5;
            int32_t tight = x - dist_pre_hp;
            int32_t d = tight * 5;
            int32_t sat1 = (d >= 0) ? (int32_t)(((int64_t)d * 22000) / (4500 + d))
                                    : (int32_t)(((int64_t)d * 19500) / (4500 - d));
            // 2-й мягкий каскад сжатия пиков для певучего сустейна
            int32_t sat2 = (int32_t)(((int64_t)sat1 * 23000) / (12000 + abs(sat1)));
            // Спикер-симулятор гитарного кабинета (убирает весь ВЧ-песок и звон)
            int32_t cab_acc = cab_b0 * sat2 + cab_b1 * cab_x1 + cab_b2 * cab_x2 +
                              cab_a1 * cab_y1 + cab_a2 * cab_y2;
            int32_t cab_out = cab_acc >> 14;
            cab_x2 = cab_x1; cab_x1 = sat2;
            cab_y2 = cab_y1; cab_y1 = cab_out;
            y = cab_out;
        } else if (mode == FX_DELAY) {
            // Акустическое эхо с постепенным потеплением повторов (Tape-style)
            int16_t delayed = delay_buffer[delay_idx];
            warm_lp += (x - warm_lp) >> 5;
            int32_t dry = x + (warm_lp >> 3);
            y = dry + ((delayed * 9) >> 4);
            int32_t fb_raw = (dry >> 1) + ((delayed * 9) >> 4);
            echo_lp += (fb_raw - echo_lp) >> 1;
            if (echo_lp > 32767) echo_lp = 32767;
            if (echo_lp < -32768) echo_lp = -32768;
            delay_buffer[delay_idx] = (int16_t)echo_lp;
            delay_idx++;
            if (delay_idx >= DELAY_BUF_SIZE) delay_idx = 0;
        }

        // 8. Мастер-громкость (Q12) и вывод в ЦАП PCM5102A
        y = (int32_t)(((int64_t)y * g_master_vol_q12) >> 12);
        if (y > 32767) y = 32767;
        if (y < -32768) y = -32768;

        uint16_t out16 = (uint16_t)(int16_t)y;
        uint32_t stereo_word = ((uint32_t)out16 << 16) | out16;
        pio_sm_put_blocking(pio0, 0, stereo_word);
    }
}

// =====================================================================
// 6. ДРАЙВЕР ADS1115 (ГРОМКОСТЬ ПО I2C)
// =====================================================================
static void ads1115_start_single_a0(void) {
    uint8_t buf[3] = {0x01, 0xC3, 0x83};
    i2c_write_timeout_us(i2c0, ADS1115_ADDR, buf, 3, false, 2000);
}

static float ads1115_read_volume(void) {
    static float last_vol = 0.90f;
    uint8_t reg = 0x00;
    uint8_t data[2] = {0, 0};
    if (i2c_write_timeout_us(i2c0, ADS1115_ADDR, &reg, 1, true, 2000) == 1) {
        if (i2c_read_timeout_us(i2c0, ADS1115_ADDR, data, 2, false, 2000) == 2) {
            int16_t raw = (int16_t)((data[0] << 8) | data[1]);
            if (raw < 0) raw = 0;
            // С учетом делителя R3(1k) + R1(10k) максимум на A0 ~ 3.0В (~23500 отсчетов)
            float v = (float)raw / 23500.0f;
            if (v > 1.0f) v = 1.0f;
            if (v < 0.20f) v = 0.20f; // Безопасный минимум, чтобы не потерять звук случайно
            last_vol = v;
            ads1115_start_single_a0();
            return v;
        }
    }
    ads1115_start_single_a0();
    return last_vol;
}

// =====================================================================
// 7. ГРАФИЧЕСКИЙ ДРАЙВЕР ILI9341 2.8" И ЛОГОТИП МФТИ
// =====================================================================
static void lcd_cmd(uint8_t cmd) {
    gpio_put(PIN_LCD_DC, 0);
    gpio_put(PIN_LCD_CS, 0);
    spi_write_blocking(spi0, &cmd, 1);
    gpio_put(PIN_LCD_CS, 1);
}

static void lcd_data(uint8_t data) {
    gpio_put(PIN_LCD_DC, 1);
    gpio_put(PIN_LCD_CS, 0);
    spi_write_blocking(spi0, &data, 1);
    gpio_put(PIN_LCD_CS, 1);
}

static void lcd_set_window(int x0, int y0, int x1, int y1) {
    lcd_cmd(0x2A);
    lcd_data(x0 >> 8); lcd_data(x0 & 0xFF);
    lcd_data(x1 >> 8); lcd_data(x1 & 0xFF);
    lcd_cmd(0x2B);
    lcd_data(y0 >> 8); lcd_data(y0 & 0xFF);
    lcd_data(y1 >> 8); lcd_data(y1 & 0xFF);
    lcd_cmd(0x2C);
}

static void lcd_init(void) {
    gpio_put(PIN_LCD_RST, 0); sleep_ms(20);
    gpio_put(PIN_LCD_RST, 1); sleep_ms(150);
    lcd_cmd(0x01); sleep_ms(10);
    lcd_cmd(0x11); sleep_ms(120);
    lcd_cmd(0x3A); lcd_data(0x55);
    lcd_cmd(0x36); lcd_data(0xE8);
    lcd_cmd(0x29); sleep_ms(20);
}

static void lcd_fill_rect(int x, int y, int w, int h, uint16_t color) {
    if (x >= 320 || y >= 240 || w <= 0 || h <= 0) return;
    if (x < 0) { w += x; x = 0; }
    if (y < 0) { h += y; y = 0; }
    if (x + w > 320) w = 320 - x;
    if (y + h > 240) h = 240 - y;

    lcd_set_window(x, y, x + w - 1, y + h - 1);

    uint8_t hi = color >> 8, lo = color & 0xFF;
    uint8_t line_buf[640];
    for (int i = 0; i < w; i++) {
        line_buf[i * 2] = hi;
        line_buf[i * 2 + 1] = lo;
    }

    gpio_put(PIN_LCD_DC, 1);
    gpio_put(PIN_LCD_CS, 0);
    for (int row = 0; row < h; row++) {
        spi_write_blocking(spi0, line_buf, w * 2);
    }
    gpio_put(PIN_LCD_CS, 1);
}

static void lcd_draw_rect_outline(int x, int y, int w, int h, uint16_t color) {
    lcd_fill_rect(x, y, w, 1, color);
    lcd_fill_rect(x, y + h - 1, w, 1, color);
    lcd_fill_rect(x, y, 1, h, color);
    lcd_fill_rect(x + w - 1, y, 1, h, color);
}

static void draw_styled_background(void) {
    lcd_fill_rect(0, 0, 320, 240, COL_BG_NAVY);
    for (int x = 0; x < 320; x += 20) {
        lcd_fill_rect(x, 26, 1, 214, COL_BG_GRID);
    }
    for (int y = 26; y < 240; y += 20) {
        lcd_fill_rect(0, y, 320, 1, COL_BG_GRID);
    }
}

static void draw_mipt_logo(int x0, int y0) {
    const int W = 76;
    const int H = 38;
    uint8_t buf[76 * 38 * 2];

    static const char *MIPT_BITMAP[7] = {
        "##...##..#####..######..##...##",
        "###.###.##.|.##...##....##..###",
        "#######.##.|.##...##....##.####",
        "##.#.##.##.|.##...##....####.##",
        "##...##..#####....##....###..##",
        "##...##....|......##....##...##",
        "##...##....|......##....##...##"
    };

    for (int r = 0; r < H; r++) {
        for (int c = 0; c < W; c++) {
            uint16_t col = COL_BG_PANEL;

            // Закругленная рамка эмблемы МФТИ
            if ((r == 0 || r == H - 1) && c >= 4 && c < W - 4) col = COL_MIPT_BLUE;
            else if ((c == 0 || c == W - 1) && r >= 4 && r < H - 4) col = COL_MIPT_BLUE;
            else if ((r == 1 || r == H - 2) && (c >= 2 && c < 4 || c >= W - 4 && c < W - 2)) col = COL_MIPT_BLUE;
            else if ((c == 1 || c == W - 2) && (r >= 2 && r < 4 || r >= H - 4 && r < H - 2)) col = COL_MIPT_BLUE;

            // Фирменная физтеховская волна
            int wave_y = 14;
            if (c >= 7 && c < 23) wave_y = 14;
            else if (c >= 23 && c < 27) wave_y = 14 + (c - 23);
            else if (c >= 27 && c < 34) wave_y = 18 - (c - 27) * 2;
            else if (c >= 34 && c < 40) wave_y = 4 + (c - 34) * 3;
            else if (c >= 40 && c < 45) wave_y = 22 - (c - 40) * 2;
            else if (c >= 45 && c < 48) wave_y = 12 + (c - 45);
            else if (c >= 48 && c < 69) wave_y = 14;

            if (c >= 7 && c < 69) {
                if (abs(r - wave_y) <= 1) {
                    col = (r == wave_y) ? COL_MIPT_CYAN : COL_MIPT_BLUE;
                }
            }

            // Надпись MIPT (с буквой Ф по центру)
            int br = r - 26;
            int bc = c - 22;
            if (br >= 0 && br < 7 && bc >= 0 && bc < 31) {
                char px = MIPT_BITMAP[br][bc];
                if (px == '#' || px == '|') {
                    col = COL_WHITE;
                }
            }

            int idx = (r * W + c) * 2;
            buf[idx] = col >> 8;
            buf[idx + 1] = col & 0xFF;
        }
    }

    lcd_set_window(x0, y0, x0 + W - 1, y0 + H - 1);
    gpio_put(PIN_LCD_DC, 1);
    gpio_put(PIN_LCD_CS, 0);
    spi_write_blocking(spi0, buf, sizeof(buf));
    gpio_put(PIN_LCD_CS, 1);
}

static uint8_t get_glyph_row(char c, int row) {
    if (c >= '0' && c <= '9') {
        static const uint8_t digits[10][7] = {
            {0x0E,0x11,0x13,0x15,0x19,0x11,0x0E},{0x04,0x0C,0x04,0x04,0x04,0x04,0x0E},
            {0x0E,0x11,0x01,0x06,0x08,0x10,0x1F},{0x1F,0x02,0x04,0x06,0x01,0x11,0x0E},
            {0x02,0x06,0x0A,0x12,0x1F,0x02,0x02},{0x1F,0x10,0x1E,0x01,0x01,0x11,0x0E},
            {0x06,0x08,0x10,0x1E,0x11,0x11,0x0E},{0x1F,0x01,0x02,0x04,0x08,0x08,0x08},
            {0x0E,0x11,0x11,0x0E,0x11,0x11,0x0E},{0x0E,0x11,0x11,0x0F,0x01,0x02,0x0C}
        };
        return digits[c - '0'][row];
    }
    if (c >= 'A' && c <= 'Z') {
        static const uint8_t letters[26][7] = {
            {0x0E,0x11,0x11,0x1F,0x11,0x11,0x11},{0x1E,0x11,0x11,0x1E,0x11,0x11,0x1E},
            {0x0E,0x11,0x10,0x10,0x10,0x11,0x0E},{0x1C,0x12,0x11,0x11,0x11,0x12,0x1C},
            {0x1F,0x10,0x10,0x1E,0x10,0x10,0x1F},{0x1F,0x10,0x10,0x1E,0x10,0x10,0x10},
            {0x0E,0x11,0x10,0x17,0x11,0x11,0x0F},{0x11,0x11,0x11,0x1F,0x11,0x11,0x11},
            {0x0E,0x04,0x04,0x04,0x04,0x04,0x0E},{0x07,0x02,0x02,0x02,0x12,0x12,0x0C},
            {0x11,0x12,0x14,0x18,0x14,0x12,0x11},{0x10,0x10,0x10,0x10,0x10,0x10,0x1F},
            {0x11,0x1B,0x15,0x15,0x11,0x11,0x11},{0x11,0x19,0x15,0x13,0x11,0x11,0x11},
            {0x0E,0x11,0x11,0x11,0x11,0x11,0x0E},{0x1E,0x11,0x11,0x1E,0x10,0x10,0x10},
            {0x0E,0x11,0x11,0x11,0x15,0x12,0x0D},{0x1E,0x11,0x11,0x1E,0x14,0x12,0x11},
            {0x0F,0x10,0x10,0x0E,0x01,0x01,0x1E},{0x1F,0x04,0x04,0x04,0x04,0x04,0x04},
            {0x11,0x11,0x11,0x11,0x11,0x11,0x0E},{0x11,0x11,0x11,0x11,0x11,0x0A,0x04},
            {0x11,0x11,0x11,0x15,0x15,0x1B,0x11},{0x11,0x11,0x0A,0x04,0x0A,0x11,0x11},
            {0x11,0x11,0x0A,0x04,0x04,0x04,0x04},{0x1F,0x01,0x02,0x04,0x08,0x10,0x1F}
        };
        return letters[c - 'A'][row];
    }
    switch (c) {
        case ':': return (row == 2 || row == 4) ? 0x04 : 0x00;
        case '/': return (row > 0 && row < 6) ? (1 << (row - 1)) : 0x00;
        case '-': return (row == 3) ? 0x0E : 0x00;
        case '.': return (row == 6) ? 0x04 : 0x00;
        case ',': return (row == 5) ? 0x04 : ((row == 6) ? 0x08 : 0x00);
        case '!': return (row < 5 || row == 6) ? 0x04 : 0x00;
        case '+': return (row == 3) ? 0x1F : ((row >= 1 && row <= 5) ? 0x04 : 0x00);
        case '=': return (row == 2 || row == 4) ? 0x0E : 0x00;
        case '(': return (row == 0 || row == 6) ? 0x02 : ((row == 1 || row == 5) ? 0x04 : 0x08);
        case ')': return (row == 0 || row == 6) ? 0x08 : ((row == 1 || row == 5) ? 0x04 : 0x02);
        case '<': return (row == 3) ? 0x08 : ((row == 2 || row == 4) ? 0x04 : ((row == 1 || row == 5) ? 0x02 : 0x00));
        case '>': return (row == 3) ? 0x02 : ((row == 2 || row == 4) ? 0x04 : ((row == 1 || row == 5) ? 0x08 : 0x00));
        case '%':
            if (row == 0 || row == 1) return 0x19 >> (row == 1 ? 0 : 0);
            if (row == 2) return 0x02;
            if (row == 3) return 0x04;
            if (row == 4) return 0x08;
            if (row == 5 || row == 6) return 0x13;
            return 0x00;
        default: return 0x00;
    }
}

static void lcd_draw_text(int x, int y, const char *str, uint16_t fg, uint16_t bg, int scale) {
    if (scale < 1) scale = 1;
    if (scale > 3) scale = 3;
    int cw = 6 * scale, ch = 7 * scale;
    uint8_t char_buf[18 * 21 * 2];
    uint8_t fg_hi = fg >> 8, fg_lo = fg & 0xFF;
    uint8_t bg_hi = bg >> 8, bg_lo = bg & 0xFF;

    while (*str) {
        char c = *str++;
        if (c >= 'a' && c <= 'z') c -= 32;
        if (x + cw <= 320 && y + ch <= 240) {
            for (int r = 0; r < 7; r++) {
                uint8_t mask = get_glyph_row(c, r);
                for (int col = 0; col < 6; col++) {
                    bool on = (col < 5) && (mask & (1 << (4 - col)));
                    uint8_t hi = on ? fg_hi : bg_hi;
                    uint8_t lo = on ? fg_lo : bg_lo;
                    for (int sr = 0; sr < scale; sr++) {
                        for (int sc = 0; sc < scale; sc++) {
                            int idx = ((r * scale + sr) * cw + (col * scale + sc)) * 2;
                            char_buf[idx] = hi;
                            char_buf[idx + 1] = lo;
                        }
                    }
                }
            }
            lcd_set_window(x, y, x + cw - 1, y + ch - 1);
            gpio_put(PIN_LCD_DC, 1);
            gpio_put(PIN_LCD_CS, 0);
            spi_write_blocking(spi0, char_buf, cw * ch * 2);
            gpio_put(PIN_LCD_CS, 1);
        }
        x += cw;
    }
}

// =====================================================================
// 8. БЫСТРЫЙ КАДРОВЫЙ РЕНДЕР ТАНЦУЮЩЕЙ ВОЛНЫ (ZERO-FLICKER)
// =====================================================================
static inline void fb_put_px(int x, int y, uint16_t col) {
    if (x < 0 || x >= WAVE_W || y < 0 || y >= WAVE_H) return;
    int idx = (y * WAVE_W + x) * 2;
    wave_fb[idx] = col >> 8;
    wave_fb[idx + 1] = col & 0xFF;
}

static void render_dancing_wave(float phase, int cur_note, int32_t amp) {
    uint8_t bg_hi = COL_BG_PANEL >> 8, bg_lo = COL_BG_PANEL & 0xFF;
    uint8_t gr_hi = COL_BG_GRID >> 8,  gr_lo = COL_BG_GRID & 0xFF;

    // 1. Фон + координатная сетка
    for (int y = 0; y < WAVE_H; y++) {
        bool hline = (y == WAVE_H / 2) || (y % 28 == 0);
        for (int x = 0; x < WAVE_W; x++) {
            bool vline = (x % 24 == 0);
            int idx = (y * WAVE_W + x) * 2;
            if (hline || vline) {
                wave_fb[idx] = gr_hi;
                wave_fb[idx + 1] = gr_lo;
            } else {
                wave_fb[idx] = bg_hi;
                wave_fb[idx + 1] = bg_lo;
            }
        }
    }

    uint16_t main_col = (cur_note >= 0) ? NOTE_COLORS[cur_note] : COL_MIPT_CYAN;
    uint16_t glow_col = (cur_note >= 0) ? COL_MIPT_BLUE : 0x0250;
    uint16_t harm_col = COL_MIPT_BLUE;

    int prev_y1 = WAVE_H / 2;
    int prev_y2 = WAVE_H / 2;

    float synth_amp = 4.0f + (float)(amp > 90 ? 90 : amp) * 0.42f;
    float live_scale = 0.85f;

    // 2. Отрисовка двойной живой волны с огибающей по краям
    for (int i = 0; i < WAVE_W; i++) {
        float env = sinf((3.14159265f * (float)i) / (float)WAVE_W);
        float live = (float)g_wave_buffer[i] * live_scale;
        float s1 = sinf(phase + (float)i * 0.095f) * synth_amp;
        float s2 = cosf(phase * 1.45f - (float)i * 0.065f) * (synth_amp * 0.55f);

        int y1 = (WAVE_H / 2) + (int)((live + s1) * env);
        int y2 = (WAVE_H / 2) + (int)((live * 0.45f + s2) * env);

        if (y1 < 4) y1 = 4;
        if (y1 > WAVE_H - 5) y1 = WAVE_H - 5;
        if (y2 < 4) y2 = 4;
        if (y2 > WAVE_H - 5) y2 = WAVE_H - 5;

        // Гармоническая волна
        int ya = (y2 < prev_y2) ? y2 : prev_y2;
        int yb = (y2 > prev_y2) ? y2 : prev_y2;
        for (int yy = ya; yy <= yb; yy++) {
            fb_put_px(i, yy, harm_col);
        }

        // Основная волна с мягким свечением
        ya = (y1 < prev_y1) ? y1 : prev_y1;
        yb = (y1 > prev_y1) ? y1 : prev_y1;
        for (int yy = ya; yy <= yb; yy++) {
            fb_put_px(i, yy - 2, glow_col);
            fb_put_px(i, yy + 2, glow_col);
            fb_put_px(i, yy - 1, main_col);
            fb_put_px(i, yy,     COL_WHITE);
            fb_put_px(i, yy + 1, main_col);
        }

        prev_y1 = y1;
        prev_y2 = y2;
    }

    // 3. Единая быстрая пересылка кадра на дисплей
    lcd_set_window(WAVE_X, WAVE_Y, WAVE_X + WAVE_W - 1, WAVE_Y + WAVE_H - 1);
    gpio_put(PIN_LCD_DC, 1);
    gpio_put(PIN_LCD_CS, 0);
    spi_write_blocking(spi0, wave_fb, sizeof(wave_fb));
    gpio_put(PIN_LCD_CS, 1);
}

// =====================================================================
// 9. КОЛЛЕКЦИЯ ИЗ 5 МЕЛОДИЙ И ИГРА «ПАДАЮЩИЕ НОТЫ»
// =====================================================================
typedef struct {
    uint8_t tine;      // 0=1(C4)..7=1.(C5)
    uint16_t delay_ms;
} song_step_t;

typedef struct {
    const char *title;
    const song_step_t *steps;
    int length;
    bool auto_synth;
} melody_t;

// 1. Undertale - Memory (Music Box в C-major)
static const song_step_t SONG_UNDERTALE_MEMORY[] = {
    {0,520}, {4,520}, {3,520}, {0,520}, {2,520}, {2,520}, {3,1040},
    {0,520}, {2,520}, {4,520}, {3,520}, {0,520}, {2,520}, {2,520}, {3,1040},
    {0,520}, {4,520}, {3,520}, {0,520}, {2,520}, {3,520}, {2,520}, {0,520}, {1,1150},
    {0,520}, {2,520}, {5,520}, {4,520}, {3,520}, {4,520}, {5,520}, {7,520}, {6,700}, {4,520}, {1,1350}
};

// 2. Ода к радости (Бетховен)
static const song_step_t SONG_ODE[] = {
    {2,500},{2,500},{3,500},{4,500},{4,500},{3,500},{2,500},{1,500},
    {0,500},{0,500},{1,500},{2,500},{2,750},{1,350},{1,950},
    {2,500},{2,500},{3,500},{4,500},{4,500},{3,500},{2,500},{1,500},
    {0,500},{0,500},{1,500},{2,500},{1,750},{0,350},{0,1150}
};

// 3. Twinkle Little Star
static const song_step_t SONG_STAR[] = {
    {0,500},{0,500},{4,500},{4,500},{5,500},{5,500},{4,950},
    {3,500},{3,500},{2,500},{2,500},{1,500},{1,500},{0,950},
    {4,500},{4,500},{3,500},{3,500},{2,500},{2,500},{1,950},
    {4,500},{4,500},{3,500},{3,500},{2,500},{2,500},{1,1150}
};

// 4. Гамма До-мажор (разминка всех 8 язычков)
static const song_step_t SONG_SCALE[] = {
    {0,550},{1,550},{2,550},{3,550},{4,550},{5,550},{6,550},{7,850},
    {7,550},{6,550},{5,550},{4,550},{3,550},{2,550},{1,550},{0,1100}
};

#define NUM_MELODIES 5
static const melody_t MELODIES[NUM_MELODIES] = {
    {"1. UNDERTALE - MEMORY", SONG_UNDERTALE_MEMORY, 35, false},
    {"2. ODE TO JOY",         SONG_ODE,              30, false},
    {"3. TWINKLE STAR",       SONG_STAR,             28, false},
    {"4. C-MAJOR WARMUP",     SONG_SCALE,            16, false},
    {"5. MEMORY (AUTO DEMO)", SONG_UNDERTALE_MEMORY, 35, true}
};

#define MAX_FALLING 16
#define HIT_LINE_Y  180
#define BLOCK_H     12

typedef struct {
    bool active;
    bool hit;
    uint8_t tine;
    int y;
    int prev_y;
} falling_note_t;

// =====================================================================
// 10. ОПРОС ПЕРЕКЛЮЧАТЕЛЯ И КНОПОК С АНТИДРЕБЕЗГОМ
// =====================================================================
typedef struct {
    bool up;
    bool down;
    bool left;
    bool right;
    bool ok;
    bool any;
} btn_events_t;

static btn_events_t poll_buttons(uint32_t now) {
    static bool prev_state[5] = {true, true, true, true, true};
    static uint32_t last_edge_ms[5] = {0};
    const uint pins[5] = {PIN_BTN_UP, PIN_BTN_DOWN, PIN_BTN_LEFT, PIN_BTN_RIGHT, PIN_BTN_OK};
    bool edge[5] = {false};

    for (int i = 0; i < 5; i++) {
        bool cur = gpio_get(pins[i]);
        if (prev_state[i] && !cur && (now - last_edge_ms[i] > 45)) {
            edge[i] = true;
            last_edge_ms[i] = now;
        }
        prev_state[i] = cur;
    }

    btn_events_t ev = {
        .up    = edge[0],
        .down  = edge[1],
        .left  = edge[2],
        .right = edge[3],
        .ok    = edge[4],
        .any   = (edge[0] || edge[1] || edge[2] || edge[3] || edge[4])
    };
    return ev;
}

static bool update_rotary_switch(void) {
    effect_mode_t next_mode = g_effect_mode;
    if (!gpio_get(PIN_SW_POS1))      next_mode = FX_CLEAN;
    else if (!gpio_get(PIN_SW_POS2)) next_mode = FX_OVERDRIVE;
    else if (!gpio_get(PIN_SW_POS3)) next_mode = FX_DISTORTION;
    else if (!gpio_get(PIN_SW_POS4)) next_mode = FX_DELAY;

    if (next_mode != g_effect_mode) {
        g_effect_mode = next_mode;
        printf("[EQ/FX] Mode -> %s\n", FX_NAMES[next_mode]);
        return true;
    }
    return false;
}

static void draw_top_bar_status(effect_mode_t fx, int vol_pct) {
    char fx_str[28];
    snprintf(fx_str, sizeof(fx_str), "%s V:%d%%", FX_NAMES[fx], vol_pct);
    lcd_fill_rect(158, 4, 158, 18, COL_HEADER);
    lcd_draw_text(162, 9, fx_str, COL_YELLOW, COL_HEADER, 1);
}

static void draw_game_lane_pad(int t, bool active) {
    int x = t * 40 + 2;
    uint16_t bg = active ? NOTE_COLORS[t] : COL_BG_PANEL;
    uint16_t fg = active ? COL_BG_NAVY : COL_WHITE;
    lcd_fill_rect(x, 198, 36, 38, bg);
    lcd_draw_rect_outline(x, 198, 36, 38, active ? COL_WHITE : NOTE_COLORS[t]);
    lcd_draw_text(x + 8, 203, NOTE_NAMES[t], fg, bg, 1);
    lcd_draw_text(x + (t == 7 ? 10 : 14), 217, NOTE_JIANPU[t], active ? COL_BG_NAVY : NOTE_COLORS[t], bg, 2);
}

// =====================================================================
// 11. ГЛАВНЫЙ ЦИКЛ (CORE 0: ИНТЕРФЕЙС, МЕНЮ, ВОЛНА И ИГРА)
// =====================================================================
int main(void) {
    stdio_init_all();

    // Малошумящий PWM-режим DC-DC стабилизатора Pico
    gpio_init(PIN_SMPS_PWM);
    gpio_set_dir(PIN_SMPS_PWM, GPIO_OUT);
    gpio_put(PIN_SMPS_PWM, 1);

    const uint btn_pins[] = {
        PIN_BTN_UP, PIN_BTN_DOWN, PIN_BTN_LEFT, PIN_BTN_RIGHT, PIN_BTN_OK,
        PIN_SW_POS1, PIN_SW_POS2, PIN_SW_POS3, PIN_SW_POS4
    };
    for (size_t i = 0; i < sizeof(btn_pins)/sizeof(btn_pins[0]); i++) {
        gpio_init(btn_pins[i]);
        gpio_set_dir(btn_pins[i], GPIO_IN);
        gpio_pull_up(btn_pins[i]);
    }

    i2c_init(i2c0, 100000);
    gpio_set_function(PIN_I2C_SDA, GPIO_FUNC_I2C);
    gpio_set_function(PIN_I2C_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(PIN_I2C_SDA);
    gpio_pull_up(PIN_I2C_SCL);
    ads1115_start_single_a0();

    adc_init();
    adc_gpio_init(PIN_PIEZO_ADC0);

    spi_init(spi0, 31250000);
    gpio_set_function(PIN_LCD_MOSI, GPIO_FUNC_SPI);
    gpio_set_function(PIN_LCD_SCK, GPIO_FUNC_SPI);

    gpio_init(PIN_LCD_DC);  gpio_set_dir(PIN_LCD_DC, GPIO_OUT);
    gpio_init(PIN_LCD_RST); gpio_set_dir(PIN_LCD_RST, GPIO_OUT);
    gpio_init(PIN_LCD_CS);  gpio_set_dir(PIN_LCD_CS, GPIO_OUT);
    gpio_put(PIN_LCD_CS, 1);

    lcd_init();
    init_pio_i2s(pio0, 0);
    multicore_launch_core1(core1_audio_entry);

    // Приветственный аккорд для проверки ЦАП и динамиков
    sleep_ms(300);
    trigger_synth_tone(261.63f, 150); sleep_ms(170);
    trigger_synth_tone(329.63f, 150); sleep_ms(170);
    trigger_synth_tone(392.00f, 150); sleep_ms(170);
    trigger_synth_tone(523.25f, 280);

    ui_state_t ui_state = UI_STATE_WAVE;
    bool need_redraw = true;
    int selected_song = 0;
    int fall_speed = 3;
    int score = 0;
    int combo = 0;

    falling_note_t notes[MAX_FALLING];
    memset(notes, 0, sizeof(notes));
    int next_step_idx = 0;
    uint32_t next_spawn_ms = 0;

    uint32_t last_activity_ms = to_ms_since_boot(get_absolute_time());
    uint32_t last_i2c_ms = 0;
    effect_mode_t prev_fx = (effect_mode_t)99;
    int prev_vol_pct = -1;
    int prev_detected = -2;
    uint32_t last_hit_pluck_id[NUM_NOTES] = {0};
    float wave_phase = 0.0f;

    while (true) {
        uint32_t now = to_ms_since_boot(get_absolute_time());

        // 1. Опрос галетного переключателя режимов и громкости с ADS1115
        if (now - last_i2c_ms >= 70) {
            last_i2c_ms = now;
            if (update_rotary_switch()) {
                last_activity_ms = now;
            }
            float vol = ads1115_read_volume();
            g_master_vol_q12 = (int32_t)(vol * 4096.0f);
        }
        int cur_vol_pct = (int)((g_master_vol_q12 * 100) / 4096);

        // 2. Диагностика щипков в COM-порт
        if (g_diag_pluck_flag) {
            g_diag_pluck_flag = false;
            last_activity_ms = now;
            int n = g_detected_note;
            if (n >= 0 && n < NUM_NOTES) {
                printf("[PIEZO] Tine=%s(%s) | Freq=%.1f Hz (Target=%.1f Hz) | PP=%d | DC=%d\n",
                       NOTE_NAMES[n], NOTE_JIANPU[n], g_detected_freq_hz, NOTE_FREQS[n],
                       (int)g_pp_gp26, (int)g_dc_gp26);
            }
        }

        // Удержание обнаруженной ноты 550 мс на экране
        int cur_note = g_detected_note;
        if (cur_note != -1 && (now - g_note_detect_time > 550)) {
            g_detected_note = -1;
            cur_note = -1;
        }

        // 3. Обработка 5 кнопок
        btn_events_t btn = poll_buttons(now);
        if (btn.any) {
            last_activity_ms = now;
        }

        if (ui_state == UI_STATE_WAVE) {
            if (btn.any) {
                ui_state = UI_STATE_MENU;
                need_redraw = true;
            }
        } else if (ui_state == UI_STATE_MENU) {
            if (btn.up) {
                selected_song = (selected_song + NUM_MELODIES - 1) % NUM_MELODIES;
                need_redraw = true;
            } else if (btn.down) {
                selected_song = (selected_song + 1) % NUM_MELODIES;
                need_redraw = true;
            } else if (btn.right) {
                fall_speed = (fall_speed >= 5) ? 1 : (fall_speed + 1);
                need_redraw = true;
            } else if (btn.left) {
                ui_state = UI_STATE_WAVE;
                need_redraw = true;
            } else if (btn.ok) {
                ui_state = UI_STATE_GAME;
                need_redraw = true;
                score = 0;
                combo = 0;
                next_step_idx = 0;
                next_spawn_ms = now + 450;
                memset(notes, 0, sizeof(notes));
                memset(last_hit_pluck_id, 0, sizeof(last_hit_pluck_id));
            }
        } else if (ui_state == UI_STATE_GAME) {
            if (btn.left || btn.ok) {
                ui_state = UI_STATE_MENU;
                need_redraw = true;
            }
        }

        // 4. Автовозврат на танцующую волну при бездействии > 20 секунд
        if (ui_state != UI_STATE_WAVE) {
            bool keep_demo_alive = (ui_state == UI_STATE_GAME && MELODIES[selected_song].auto_synth);
            if (!keep_demo_alive && (now - last_activity_ms >= IDLE_TIMEOUT_MS)) {
                ui_state = UI_STATE_WAVE;
                need_redraw = true;
            }
        }

        // =================================================================
        // ЭКРАН 1: ТАНЦУЮЩАЯ ВОЛНА + ЖИВОЙ ТЮНЕР
        // =================================================================
        if (ui_state == UI_STATE_WAVE) {
            if (need_redraw) {
                draw_styled_background();
                lcd_fill_rect(0, 0, 320, 26, COL_HEADER);
                lcd_draw_text(8, 6, "KALIMBA DSP", COL_MIPT_CYAN, COL_HEADER, 2);

                lcd_fill_rect(WAVE_X - 2, WAVE_Y - 2, WAVE_W + 4, WAVE_H + 4, COL_BG_PANEL);
                lcd_draw_rect_outline(WAVE_X - 2, WAVE_Y - 2, WAVE_W + 4, WAVE_H + 4, COL_MIPT_BLUE);

                lcd_fill_rect(12, 186, 296, 46, COL_BG_PANEL);
                lcd_draw_rect_outline(12, 186, 296, 46, COL_BG_GRID);
                lcd_draw_text(22, 195, "PRESS ANY BUTTON FOR MENU", COL_WHITE, COL_BG_PANEL, 1);
                lcd_draw_text(22, 211, "ROTARY SWITCH: 4 EQ/FX MODES", COL_MIPT_CYAN, COL_BG_PANEL, 1);

                prev_fx = (effect_mode_t)99;
                prev_vol_pct = -1;
                prev_detected = -2;
                need_redraw = false;
            }

            if (prev_fx != g_effect_mode || abs(cur_vol_pct - prev_vol_pct) >= 2) {
                draw_top_bar_status(g_effect_mode, cur_vol_pct);
                prev_fx = g_effect_mode;
                prev_vol_pct = cur_vol_pct;
            }

            if (cur_note != prev_detected) {
                lcd_fill_rect(14, 30, 292, 28, COL_BG_NAVY);
                if (cur_note >= 0 && cur_note < NUM_NOTES) {
                    char nbuf[32];
                    snprintf(nbuf, sizeof(nbuf), "[%s] %s  %d HZ",
                             NOTE_JIANPU[cur_note], NOTE_NAMES[cur_note], (int)g_detected_freq_hz);
                    lcd_draw_text(18, 36, nbuf, NOTE_COLORS[cur_note], COL_BG_NAVY, 2);
                } else {
                    lcd_draw_text(18, 40, "PLUCK ANY TINE (1..7, 1.)...", COL_SILVER, COL_BG_NAVY, 1);
                }
                prev_detected = cur_note;
            }

            wave_phase += 0.18f;
            render_dancing_wave(wave_phase, cur_note, g_wave_amplitude);
            sleep_ms(5);
        }
        // =================================================================
        // ЭКРАН 2: ГЛАВНОЕ МЕНЮ (5 МЕЛОДИЙ + ЛОГОТИП МФТИ СПРАВА СНИЗУ)
        // =================================================================
        else if (ui_state == UI_STATE_MENU) {
            if (need_redraw || prev_fx != g_effect_mode || abs(cur_vol_pct - prev_vol_pct) >= 2) {
                if (need_redraw) {
                    draw_styled_background();
                    lcd_fill_rect(0, 0, 320, 26, COL_HEADER);
                    lcd_draw_text(10, 6, "KALIMBA MIPT", COL_WHITE, COL_HEADER, 2);

                    lcd_draw_text(10, 31, "OK:PLAY  L:WAVE  R:SPEED", COL_GREEN, COL_BG_NAVY, 1);
                    draw_mipt_logo(238, 196);
                }

                draw_top_bar_status(g_effect_mode, cur_vol_pct);

                for (int i = 0; i < NUM_MELODIES; i++) {
                    bool sel = (i == selected_song);
                    uint16_t bg = sel ? COL_MIPT_BLUE : COL_BG_PANEL;
                    uint16_t fg = sel ? COL_YELLOW : (MELODIES[i].auto_synth ? COL_MIPT_CYAN : COL_WHITE);
                    int y_row = 44 + i * 24;
                    lcd_fill_rect(10, y_row, 224, 21, bg);
                    lcd_draw_rect_outline(10, y_row, 224, 21, sel ? COL_MIPT_CYAN : COL_BG_GRID);
                    if (sel) {
                        lcd_fill_rect(10, y_row, 4, 21, COL_YELLOW);
                    }
                    lcd_draw_text(18, y_row + 7, MELODIES[i].title, fg, bg, 1);
                }

                char spd_buf[38];
                snprintf(spd_buf, sizeof(spd_buf), "SPEED:%d/5  MODE:%s", fall_speed, FX_NAMES[g_effect_mode]);
                lcd_fill_rect(10, 170, 224, 16, COL_BG_NAVY);
                lcd_draw_text(10, 174, spd_buf, COL_MIPT_CYAN, COL_BG_NAVY, 1);

                lcd_draw_text(10, 206, "TUNER:", COL_SILVER, COL_BG_NAVY, 1);
                prev_fx = g_effect_mode;
                prev_vol_pct = cur_vol_pct;
                prev_detected = -2;
                need_redraw = false;
            }

            if (cur_note != prev_detected) {
                lcd_fill_rect(54, 198, 176, 24, COL_BG_NAVY);
                if (cur_note >= 0 && cur_note < NUM_NOTES) {
                    char tbuf[28];
                    snprintf(tbuf, sizeof(tbuf), "%s %dHZ", NOTE_NAMES[cur_note], (int)g_detected_freq_hz);
                    lcd_draw_text(56, 202, tbuf, NOTE_COLORS[cur_note], COL_BG_NAVY, 2);
                } else {
                    lcd_draw_text(56, 202, "--", COL_SILVER, COL_BG_NAVY, 2);
                }
                prev_detected = cur_note;
            }
            sleep_ms(20);
        }
        // =================================================================
        // ЭКРАН 3: ИГРА «ПАДАЮЩИЕ НОТЫ»
        // =================================================================
        else if (ui_state == UI_STATE_GAME) {
            if (need_redraw) {
                lcd_fill_rect(0, 0, 320, 240, COL_BG_NAVY);
                lcd_fill_rect(0, 0, 320, 24, COL_HEADER);
                lcd_draw_text(6, 8, MELODIES[selected_song].title, COL_YELLOW, COL_HEADER, 1);

                char sc_buf[20];
                snprintf(sc_buf, sizeof(sc_buf), "SCR:%d", score);
                lcd_draw_text(242, 8, sc_buf, COL_GREEN, COL_HEADER, 1);

                // Вертикальные границы 8 дорожек
                for (int t = 1; t < NUM_NOTES; t++) {
                    lcd_fill_rect(t * 40, 24, 1, 172, COL_BG_GRID);
                }

                // Целевая линия удара
                lcd_fill_rect(0, HIT_LINE_Y, 320, 3, COL_GREEN);

                // Нижние клавиши всех 8 язычков
                for (int t = 0; t < NUM_NOTES; t++) {
                    draw_game_lane_pad(t, false);
                }

                prev_detected = -2;
                need_redraw = false;
            }

            // Спавн очередного шага мелодии
            const melody_t *mel = &MELODIES[selected_song];
            if (now >= next_spawn_ms) {
                uint8_t lane = mel->steps[next_step_idx].tine;
                uint16_t d_ms = mel->steps[next_step_idx].delay_ms;

                if (mel->auto_synth) {
                    trigger_synth_tone(NOTE_FREQS[lane], d_ms - 40);
                }

                for (int i = 0; i < MAX_FALLING; i++) {
                    if (!notes[i].active) {
                        notes[i].active = true;
                        notes[i].hit = false;
                        notes[i].tine = lane;
                        notes[i].y = 26;
                        notes[i].prev_y = 26;
                        break;
                    }
                }
                next_spawn_ms = now + d_ms;
                next_step_idx = (next_step_idx + 1) % mel->length;
            }

            uint32_t cur_pluck = g_pluck_id;
            int step_px = fall_speed + 1;

            for (int i = 0; i < MAX_FALLING; i++) {
                if (!notes[i].active) continue;

                int x = notes[i].tine * 40 + 4;
                int old_y = notes[i].prev_y;

                // Стираем только освободившуюся верхнюю полосу, не задевая линии дорожек
                int erase_h = (old_y + step_px <= 195) ? step_px : (195 - old_y);
                if (erase_h > 0) {
                    lcd_fill_rect(x, old_y, 32, erase_h, COL_BG_NAVY);
                    // Восстанавливаем зеленую линию попадания, если блок ее пересек
                    for (int ry = old_y; ry < old_y + erase_h; ry++) {
                        if (ry >= HIT_LINE_Y && ry < HIT_LINE_Y + 3) {
                            lcd_fill_rect(x, ry, 32, 1, COL_GREEN);
                        }
                    }
                }

                notes[i].y += step_px;
                notes[i].prev_y = notes[i].y;

                // Проверка попадания в зону удара с защитой от двойного срабатывания на одном звоне
                if (!notes[i].hit && notes[i].y >= (HIT_LINE_Y - 24) && notes[i].y <= (HIT_LINE_Y + 12)) {
                    uint8_t lane = notes[i].tine;
                    if (cur_note == lane && cur_pluck != last_hit_pluck_id[lane]) {
                        notes[i].hit = true;
                        last_hit_pluck_id[lane] = cur_pluck;
                        combo++;
                        score += 10 + (combo > 10 ? 10 : combo);

                        char sc_buf[24];
                        snprintf(sc_buf, sizeof(sc_buf), "SCR:%d x%d", score, combo);
                        lcd_fill_rect(226, 4, 92, 16, COL_HEADER);
                        lcd_draw_text(228, 8, sc_buf, COL_GREEN, COL_HEADER, 1);
                    }
                }

                if (notes[i].y + BLOCK_H > 195) {
                    int rem_h = 195 - old_y;
                    if (rem_h > 0) lcd_fill_rect(x, old_y, 32, rem_h, COL_BG_NAVY);
                    lcd_fill_rect(x, HIT_LINE_Y, 32, 3, COL_GREEN);
                    if (!notes[i].hit) {
                        combo = 0;
                    }
                    notes[i].active = false;
                } else {
                    uint16_t color = notes[i].hit ? COL_GREEN : NOTE_COLORS[notes[i].tine];
                    lcd_fill_rect(x, notes[i].y, 32, BLOCK_H, color);
                    lcd_fill_rect(x + 2, notes[i].y + 2, 28, 2, COL_WHITE);
                }
            }

            // Подсветка нажатого язычка внизу экрана
            if (cur_note != prev_detected) {
                if (prev_detected >= 0 && prev_detected < NUM_NOTES) {
                    draw_game_lane_pad(prev_detected, false);
                }
                if (cur_note >= 0 && cur_note < NUM_NOTES) {
                    draw_game_lane_pad(cur_note, true);
                }
                prev_detected = cur_note;
            }

            sleep_ms(22);
        }
    }
    return 0;
}
