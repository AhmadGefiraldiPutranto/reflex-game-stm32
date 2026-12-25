/*
 * Reflex Game - STM32F411CE Black Pill (CMSIS, tanpa HAL/Arduino)
 *
 * SW1 PA2 = START         SW2 PA3 = TOMBOL MAIN (tekan saat LED tengah)
 * SW3 PA4 = LEVEL +        SW4 PA5 = LEVEL -
 * LED lari : PA8, PB15, PB14(tengah), PB13, PB12
 * D6 (benar) PB1, D5 (salah) PB10, Buzzer PB0 (TIM3_CH3)
 * OLED SSD1306: I2C bit-bang, pin SCL/SDA dicari otomatis (normalnya PB6/PB7)
 */
#include "stm32f4xx.h"
#include <stdint.h>
#include <string.h>

/* ================= PIN ================= */
typedef struct { GPIO_TypeDef *port; uint8_t pin; } Pin;

static const Pin LEDS[5] = {
    {GPIOA, 8}, {GPIOB, 15}, {GPIOB, 14}, {GPIOB, 13}, {GPIOB, 12}
};
#define MID 2
static const Pin LED_OK   = {GPIOB, 1};
static const Pin LED_FAIL = {GPIOB, 10};
static const Pin BTN_START = {GPIOA, 2};   /* SW1 (terbaca di PA2) */
static const Pin BTN_PLAY  = {GPIOA, 3};   /* SW2 (PA3) */
static const Pin BTN_UP    = {GPIOA, 4};   /* SW3 (PA4) */
static const Pin BTN_DOWN  = {GPIOA, 5};   /* SW4 (PA5) */

/* 0 = LED menyala saat pin HIGH, 1 = LED menyala saat pin LOW.
 * Tidak yakin? Tahan SW2 saat power-on untuk MODE TES LED. */
#define LED_ACTIVE_LOW 0
static uint8_t led_on = LED_ACTIVE_LOW ? 0 : 1;
#define LED_ON  (led_on)
#define LED_OFF (!led_on)

/* ================= PARAMETER GAME ================= */
#define LEVEL_MIN     1
#define LEVEL_MAX     9
#define BASE_INTERVAL 420   /* ms per langkah di level 1 */
#define LEVEL_STEP    35    /* tiap level lebih cepat 35 ms */
#define MIN_INTERVAL  45

/* ================= WAKTU (TIM2 = penghitung 1 kHz, tanpa interupsi) ================= */
/** Inisialisasi TIM2 sebagai penghitung waktu 1 kHz (1 hitungan = 1 ms). Dipakai oleh millis() tanpa interupsi. */
static void time_init(void) {
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
    uint32_t psc = SystemCoreClock / 1000U - 1U;
    if (psc > 65535U) psc = 65535U;
    TIM2->PSC = psc;
    TIM2->ARR = 0xFFFFFFFFU;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->CR1 = TIM_CR1_CEN;
}
/** Mengembalikan waktu sejak program mulai dalam milidetik (nilai counter TIM2). */
static inline uint32_t millis(void) { return TIM2->CNT; }

/* ================= GPIO ================= */
/** Mengatur mode pin: 0 = input, 1 = output, 2 = fungsi alternatif, 3 = analog. */
static void gpio_mode(GPIO_TypeDef *p, uint8_t n, uint8_t mode) {
    p->MODER = (p->MODER & ~(3U << (n * 2))) | ((uint32_t)mode << (n * 2));
}
/** Mengaktifkan resistor pull-up internal pada pin tertentu. */
static void gpio_pullup(GPIO_TypeDef *p, uint8_t n) {
    p->PUPDR = (p->PUPDR & ~(3U << (n * 2))) | (1U << (n * 2));
}
/** Memilih fungsi alternatif (AF) sebuah pin, misalnya I2C atau PWM timer. */
static void gpio_af(GPIO_TypeDef *p, uint8_t n, uint8_t af) {
    uint8_t idx = n >> 3, sh = (n & 7) * 4;
    p->AFR[idx] = (p->AFR[idx] & ~(0xFU << sh)) | ((uint32_t)af << sh);
}
/** Mengeluarkan level HIGH (v != 0) atau LOW (v = 0) ke sebuah pin output. */
static inline void pin_write(Pin p, int v) {
    p.port->BSRR = v ? (1U << p.pin) : (1U << (p.pin + 16));
}
/** Membaca level logika sebuah pin: 1 = HIGH, 0 = LOW. */
static inline int pin_read(Pin p) { return (p.port->IDR >> p.pin) & 1; }

/* ================= BUZZER (TIM3 CH3, PB0 AF2) ================= */
static uint32_t beep_end = 0;

/** Menyiapkan TIM3 channel 3 (pin PB0, AF2) sebagai keluaran PWM untuk buzzer. */
static void buzzer_init(void) {
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;
    gpio_mode(GPIOB, 0, 2);
    gpio_af(GPIOB, 0, 2);
    TIM3->PSC = 15;                               /* 16 MHz / 16 = 1 MHz */
    TIM3->CCMR2 = (6U << TIM_CCMR2_OC3M_Pos) | TIM_CCMR2_OC3PE;
    TIM3->CCER = TIM_CCER_CC3E;
    TIM3->ARR = 999;
    TIM3->CCR3 = 0;
    TIM3->EGR = TIM_EGR_UG;
    TIM3->CR1 = TIM_CR1_CEN;
}
/** Membunyikan buzzer dengan frekuensi freq (Hz) selama dur (ms) tanpa menghentikan program. */
static void beep(uint16_t freq, uint16_t dur) {
    uint32_t arr = 1000000UL / freq - 1;
    TIM3->ARR = arr;
    TIM3->CCR3 = (arr + 1) / 2;
    TIM3->EGR = TIM_EGR_UG;
    beep_end = millis() + dur;
}
/** Dipanggil berulang di loop utama untuk mematikan buzzer ketika durasi bunyi habis. */
static void buzzer_service(void) {
    if (beep_end && (int32_t)(millis() - beep_end) >= 0) {
        TIM3->CCR3 = 0;
        beep_end = 0;
    }
}
/** Menunda program selama d milidetik sambil tetap melayani buzzer. */
static void delay_ms(uint32_t d) {
    uint32_t t = millis();
    while (millis() - t < d) buzzer_service();
}

/* ================= I2C BIT-BANG (pin OLED dicari otomatis) ================= */
#define HALF 6
static const Pin OLED_CAND[12] = {
    {GPIOB, 9}, {GPIOB, 8}, {GPIOB, 7}, {GPIOB, 6}, {GPIOB, 5}, {GPIOB, 4},
    {GPIOB, 3}, {GPIOA, 15}, {GPIOA, 12}, {GPIOA, 11}, {GPIOA, 10}, {GPIOA, 9}
};
static Pin SCL, SDA;
static uint8_t oaddr = 0x3C, oled_ok = 0;

/** Jeda sangat singkat (setengah periode clock) untuk pewaktuan I2C bit-bang. */
static void dly(void) { for (volatile uint32_t i = 0; i < HALF; i++) __NOP(); }
/** Melepas jalur I2C (pin menjadi input) sehingga ditarik HIGH oleh resistor pull-up. */
static void rel(Pin l) { l.port->MODER &= ~(3U << (l.pin * 2)); }
/** Menarik jalur I2C ke level LOW (pin output dengan keluaran 0). */
static void low(Pin l) {
    l.port->ODR &= ~(1U << l.pin);
    l.port->MODER = (l.port->MODER & ~(3U << (l.pin * 2))) | (1U << (l.pin * 2));
}
/** Mengirim kondisi START I2C: SDA turun saat SCL tinggi. */
static void i2c_start(void) { rel(SDA); rel(SCL); dly(); low(SDA); dly(); low(SCL); dly(); }
/** Mengirim kondisi STOP I2C: SDA naik saat SCL tinggi. */
static void i2c_stop(void)  { low(SDA); dly(); rel(SCL); dly(); rel(SDA); dly(); }
/** Mengirim satu byte lewat I2C bit-bang. Mengembalikan 1 jika perangkat membalas ACK. */
static int  i2c_wr(uint8_t b) {                       /* 1 = ACK */
    for (int i = 7; i >= 0; i--) {
        if (b & (1U << i)) rel(SDA); else low(SDA);
        dly(); rel(SCL); dly(); low(SCL); dly();
    }
    rel(SDA); dly(); rel(SCL); dly();
    int ack = !pin_read(SDA);
    low(SCL); dly();
    return ack;
}
/** Memeriksa apakah ada perangkat I2C pada alamat a dengan mengirim alamat lalu membaca ACK. */
static int i2c_probe(uint8_t a) {
    i2c_start();
    int ack = i2c_wr((uint8_t)(a << 1));
    i2c_stop();
    return ack;
}
/** Mencoba pasangan pin kandidat (s = SCL, d = SDA) dan mencari OLED di alamat 0x3C/0x3D. Mengembalikan 1 jika ditemukan. */
static int try_pair(int s, int d) {
    SCL = OLED_CAND[s]; SDA = OLED_CAND[d];
    if (i2c_probe(0x3C)) { oaddr = 0x3C; return 1; }
    if (i2c_probe(0x3D)) { oaddr = 0x3D; return 1; }
    rel(SCL); rel(SDA);
    return 0;
}

/* ================= OLED SSD1306 ================= */
/* Opsi tampilan */
#define OLED_COL_OFFSET 0   /* ganti 2 jika OLED tipe SH1106 */
#define OLED_FLIP_180   0   /* ganti 1 jika tulisan terbalik */
static uint8_t fb[1024];

static uint8_t sent[1024];

/** Mengirim satu perintah ke pengendali OLED SSD1306. */
static void oled_cmd(uint8_t c) {
    i2c_start(); i2c_wr(oaddr << 1); i2c_wr(0x00); i2c_wr(c); i2c_stop();
}
/** Mengirim urutan perintah inisialisasi SSD1306 (mode page addressing, charge pump, kontras, dsb.). */
static void oled_init(void) {
    static const uint8_t init[] = {
        0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40, 0x8D, 0x14, 0x20, 0x02,
#if OLED_FLIP_180
        0xA0, 0xC0,
#else
        0xA1, 0xC8,
#endif
        0xDA, 0x12, 0x81, 0xCF, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6, 0xAF
    };
    for (uint32_t i = 0; i < sizeof(init); i++) oled_cmd(init[i]);
    memset(sent, 0xA5, sizeof(sent));                 /* paksa kirim semua di flush pertama */
}
/** Mengirim isi buffer layar ke OLED; hanya halaman (page) yang berubah yang dikirim agar cepat. */
static void oled_flush(void) {
    if (!oled_ok) return;
    for (uint8_t pg = 0; pg < 8; pg++) {
        if (!memcmp(&fb[pg * 128], &sent[pg * 128], 128)) continue;
        i2c_start(); i2c_wr(oaddr << 1); i2c_wr(0x00);
        i2c_wr(0xB0 | pg); i2c_wr(0x00 | (OLED_COL_OFFSET & 0x0F)); i2c_wr(0x10);
        i2c_stop();
        i2c_start(); i2c_wr(oaddr << 1); i2c_wr(0x40);
        for (uint8_t x = 0; x < 128; x++) i2c_wr(fb[pg * 128 + x]);
        i2c_stop();
        memcpy(&sent[pg * 128], &fb[pg * 128], 128);
    }
}
/** Menyiapkan pin kandidat, mencari pin SCL/SDA tempat OLED menjawab, lalu menginisialisasi layar. */
static void oled_setup(void) {
    for (int i = 0; i < 12; i++) {
        Pin l = OLED_CAND[i];
        gpio_mode(l.port, l.pin, 0);
        l.port->PUPDR = (l.port->PUPDR & ~(3U << (l.pin * 2))) | (1U << (l.pin * 2));
    }
    delay_ms(50);
    int found = try_pair(3, 2);                       /* normal: SCL=PB6, SDA=PB7 */
    for (int s = 0; s < 12 && !found; s++)
        for (int d = 0; d < 12 && !found; d++)
            if (s != d) found = try_pair(s, d);
    if (found) { oled_ok = 1; oled_init(); }
}
/** Menghapus seluruh isi buffer layar (semua piksel mati). */
static void oled_clear(void) { memset(fb, 0, sizeof(fb)); }

/* Font 5x7: ASCII 32 (spasi) sampai 90 ('Z'), per kolom, LSB = atas */
static const uint8_t FONT[][5] = {
    {0x00,0x00,0x00,0x00,0x00},{0x00,0x00,0x5F,0x00,0x00},{0x00,0x07,0x00,0x07,0x00},
    {0x14,0x7F,0x14,0x7F,0x14},{0x24,0x2A,0x7F,0x2A,0x12},{0x23,0x13,0x08,0x64,0x62},
    {0x36,0x49,0x55,0x22,0x50},{0x00,0x05,0x03,0x00,0x00},{0x00,0x1C,0x22,0x41,0x00},
    {0x00,0x41,0x22,0x1C,0x00},{0x14,0x08,0x3E,0x08,0x14},{0x08,0x08,0x3E,0x08,0x08},
    {0x00,0x50,0x30,0x00,0x00},{0x08,0x08,0x08,0x08,0x08},{0x00,0x60,0x60,0x00,0x00},
    {0x20,0x10,0x08,0x04,0x02},{0x3E,0x51,0x49,0x45,0x3E},{0x00,0x42,0x7F,0x40,0x00},
    {0x42,0x61,0x51,0x49,0x46},{0x21,0x41,0x45,0x4B,0x31},{0x18,0x14,0x12,0x7F,0x10},
    {0x27,0x45,0x45,0x45,0x39},{0x3C,0x4A,0x49,0x49,0x30},{0x01,0x71,0x09,0x05,0x03},
    {0x36,0x49,0x49,0x49,0x36},{0x06,0x49,0x49,0x29,0x1E},{0x00,0x36,0x36,0x00,0x00},
    {0x00,0x56,0x36,0x00,0x00},{0x08,0x14,0x22,0x41,0x00},{0x14,0x14,0x14,0x14,0x14},
    {0x00,0x41,0x22,0x14,0x08},{0x02,0x01,0x51,0x09,0x06},{0x32,0x49,0x79,0x41,0x3E},
    {0x7E,0x11,0x11,0x11,0x7E},{0x7F,0x49,0x49,0x49,0x36},{0x3E,0x41,0x41,0x41,0x22},
    {0x7F,0x41,0x41,0x22,0x1C},{0x7F,0x49,0x49,0x49,0x41},{0x7F,0x09,0x09,0x09,0x01},
    {0x3E,0x41,0x49,0x49,0x7A},{0x7F,0x08,0x08,0x08,0x7F},{0x00,0x41,0x7F,0x41,0x00},
    {0x20,0x40,0x41,0x3F,0x01},{0x7F,0x08,0x14,0x22,0x41},{0x7F,0x40,0x40,0x40,0x40},
    {0x7F,0x02,0x0C,0x02,0x7F},{0x7F,0x04,0x08,0x10,0x7F},{0x3E,0x41,0x41,0x41,0x3E},
    {0x7F,0x09,0x09,0x09,0x06},{0x3E,0x41,0x51,0x21,0x5E},{0x7F,0x09,0x19,0x29,0x46},
    {0x46,0x49,0x49,0x49,0x31},{0x01,0x01,0x7F,0x01,0x01},{0x3F,0x40,0x40,0x40,0x3F},
    {0x1F,0x20,0x40,0x20,0x1F},{0x3F,0x40,0x38,0x40,0x3F},{0x63,0x14,0x08,0x14,0x63},
    {0x07,0x08,0x70,0x08,0x07},{0x61,0x51,0x49,0x45,0x43}
};

/** Menyalakan satu piksel pada posisi (x, y) di buffer layar. */
static void px(int x, int y) {
    if (x < 0 || x > 127 || y < 0 || y > 63) return;
    fb[(y >> 3) * 128 + x] |= 1U << (y & 7);
}
/** Menulis teks s di posisi (x, y) dengan font 5x7 yang diperbesar sc kali. */
static void oled_text(int x, int y, const char *s, int sc) {
    for (; *s; s++) {
        char c = *s;
        if (c >= 'a' && c <= 'z') c -= 32;
        if (c < 32 || c > 90) c = '?';
        const uint8_t *g = FONT[c - 32];
        for (int cx = 0; cx < 5; cx++)
            for (int cy = 0; cy < 7; cy++)
                if (g[cx] & (1U << cy))
                    for (int a = 0; a < sc; a++)
                        for (int b = 0; b < sc; b++)
                            px(x + cx * sc + a, y + cy * sc + b);
        x += 6 * sc;
    }
}
/** Mengubah bilangan bulat tak bertanda v menjadi string desimal di out. */
static void u2s(uint32_t v, char *out) {           /* angka -> string */
    char t[11]; int n = 0;
    do { t[n++] = '0' + v % 10; v /= 10; } while (v);
    while (n) *out++ = t[--n];
    *out = 0;
}
/** Membentuk string 'txt' diikuti angka v pada buf, misalnya "SKOR: 12". */
static void label(char *buf, const char *txt, uint32_t v) {
    strcpy(buf, txt);
    u2s(v, buf + strlen(buf));
}

/* ================= TOMBOL ================= */
typedef struct { Pin p; uint8_t stable, last; uint32_t t; } Btn;
static Btn bStart, bPlay, bUp, bDown;

/** Menyiapkan pin tombol sebagai input pull-up dan mereset status debounce-nya. */
static void btn_init(Btn *b, Pin p) {
    b->p = p; b->stable = 1; b->last = 1; b->t = 0;
    gpio_mode(p.port, p.pin, 0);
    gpio_pullup(p.port, p.pin);
}
/** Membaca tombol dengan debounce 25 ms. Mengembalikan 1 satu kali saat tombol baru ditekan. */
static int pressed(Btn *b) {
    uint8_t raw = pin_read(b->p);
    if (raw != b->last) { b->last = raw; b->t = millis(); }
    if (millis() - b->t > 25 && raw != b->stable) {
        b->stable = raw;
        if (raw == 0) return 1;
    }
    return 0;
}

/* ================= GAME ================= */
typedef enum { IDLE, PLAYING, GAMEOVER } State;
static State state = IDLE;
static uint8_t  level = 1;
static uint16_t score = 0, best = 0;
static uint32_t interval_ms;
static int8_t   pos = 0, dir = 1;
static uint8_t  locked = 0;
static uint32_t lastStep = 0;
static uint32_t okUntil = 0;                         /* LED hijau menyala sampai waktu ini */
static uint8_t  down_dead = 0;                       /* 1 = pin SW4 selalu LOW, tidak bisa dipakai */
static uint32_t upT = 0;
static uint8_t  upHeld = 0, upFired = 0;

/** Menyalakan hanya LED lintasan ke-'on' (0..4); nilai -1 mematikan semuanya. */
static void set_leds(int8_t on) {
    for (int i = 0; i < 5; i++) pin_write(LEDS[i], i == on ? LED_ON : LED_OFF);
}
/** Menyalakan (v = 1) atau mematikan (v = 0) kelima LED lintasan sekaligus. */
static void all_leds(int v) {
    for (int i = 0; i < 5; i++) pin_write(LEDS[i], v ? LED_ON : LED_OFF);
}

/** Menggambar layar OLED sesuai state permainan (awal, bermain, atau game over) lalu mengirimkannya. */
static void draw_screen(void) {
    char buf[24];
    oled_clear();
    if (state == IDLE) {
        oled_text(10, 2, "REFLEX GAME", 2);
        label(buf, "LEVEL: ", level);  oled_text(8, 26, buf, 2);
        label(buf, "BEST: ", best);    oled_text(8, 46, buf, 1);
        oled_text(8, 56, down_dead ? "TAHAN SW3 = TURUN" : "TEKAN START", 1);
    } else if (state == PLAYING) {
        label(buf, "LEVEL: ", level);  oled_text(4, 4, buf, 2);
        label(buf, "SKOR: ", score);   oled_text(4, 28, buf, 2);
        label(buf, "SPEED: ", interval_ms); strcat(buf, " MS");
        oled_text(4, 54, buf, 1);
    } else {
        oled_text(10, 2, "GAME OVER", 2);
        label(buf, "SKOR: ", score);    oled_text(10, 24, buf, 2);
        label(buf, "BEST: ", best);     oled_text(10, 44, buf, 1);
        oled_text(10, 55, "START = ULANG", 1);
    }
    oled_flush();
}

/** Memulai permainan: reset skor, tetapkan kecepatan awal sesuai level, hitung mundur 3 kedipan. */
static void start_game(void) {
    score = 0;
    interval_ms = BASE_INTERVAL - (level - 1) * LEVEL_STEP;
    pos = 0; dir = 1; locked = 0;
    pin_write(LED_OK, 0); pin_write(LED_FAIL, 0); okUntil = 0;
    for (int i = 0; i < 3; i++) {                  /* hitung mundur */
        all_leds(1); beep(1000, 100); delay_ms(150);
        all_leds(0); delay_ms(250);
    }
    state = PLAYING;
    set_leds(pos);
    draw_screen();
    lastStep = millis();
}
/** Dipanggil saat tekanan tepat di LED tengah: tambah skor, percepat lampu, nyalakan LED hijau, bunyikan beep. */
static void on_hit(void) {
    score++;
    interval_ms = interval_ms * 93 / 100;          /* ~7% lebih cepat */
    if (interval_ms < MIN_INTERVAL) interval_ms = MIN_INTERVAL;
    locked = 1;
    pin_write(LED_OK, 1);                          /* LED hijau (PB1) = BENAR */
    beep(2200, 60);
    draw_screen();
    okUntil = millis() + 250;                      /* tetap menyala 250 ms */
    lastStep = millis();
}
/** Dipanggil saat tekanan salah: akhiri permainan, simpan skor tertinggi, nyalakan LED merah, bunyikan beep. */
static void on_miss(void) {
    state = GAMEOVER;
    pin_write(LED_OK, 0); okUntil = 0;
    if (score > best) best = score;
    pin_write(LED_FAIL, 1);
    beep(200, 600);
    draw_screen();
    for (int i = 0; i < 4; i++) {
        all_leds(1); delay_ms(120);
        all_leds(0); delay_ms(120);
    }
}


/* ================= LEVEL (bisa diubah di tengah permainan) ================= */
/** Menghitung selang langkah lampu dasar (ms) untuk level tertentu; level tinggi = lebih cepat. */
static uint32_t base_interval(uint8_t lv) { return BASE_INTERVAL - (lv - 1) * LEVEL_STEP; }

/** Mengubah level sebesar d (+1/-1), menyesuaikan kecepatan yang sedang berjalan, dan memperbarui layar. */
static void apply_level(int d) {
    int nl = (int)level + d;
    if (nl < LEVEL_MIN || nl > LEVEL_MAX) { beep(300, 80); return; }   /* batas level */
    uint32_t oldb = base_interval(level);
    level = (uint8_t)nl;
    if (state == PLAYING) {                          /* sesuaikan kecepatan yang sedang berjalan */
        interval_ms = interval_ms * base_interval(level) / oldb;
        if (interval_ms < MIN_INTERVAL) interval_ms = MIN_INTERVAL;
    }
    beep(d > 0 ? 1500 : 900, 40);
    if (state != GAMEOVER) draw_screen();
}
/** Menerjemahkan tombol level menjadi +1 (naik), -1 (turun), atau 0. Punya mode cadangan SW3 tahan jika SW4 mati. */
static int level_event(int evUp, int evDown) {
    if (!down_dead) return evUp ? 1 : (evDown ? -1 : 0);
    if (evUp) { upT = millis(); upHeld = 1; upFired = 0; }
    if (upHeld) {
        if (bUp.stable == 0) {
            if (!upFired && millis() - upT > 700) { upFired = 1; return -1; }
        } else {
            upHeld = 0;
            if (!upFired) return 1;
        }
    }
    return 0;
}

/* ================= MODE TES LED (tahan SW2 saat power-on) ================= */
static const char *LED_NAME[5] = {"PA8", "PB15", "PB14", "PB13", "PB12"};

/** Menampilkan judul dan tiga baris teks kecil di OLED (dipakai mode tes LED). */
static void show3(const char *a, const char *b, const char *c, const char *d) {
    oled_clear();
    oled_text(4, 2, a, 2);
    oled_text(4, 26, b, 1);
    oled_text(4, 38, c, 1);
    oled_text(4, 50, d, 1);
    oled_flush();
}
/** Mengeluarkan level logika mentah (0/1) ke kelima pin LED lintasan, tanpa memperhatikan polaritas. */
static void all_level(int lvl) {
    for (int i = 0; i < 5; i++) pin_write(LEDS[i], lvl);
}
/** Mode tes LED (tahan SW2 saat power-on): menentukan polaritas LED dan menampilkan urutan pin LED di OLED. */
static void led_test(void) {
    char buf[24];
    while (!pin_read(BTN_PLAY)) buzzer_service();   /* tunggu SW1 dilepas */
    delay_ms(100);
    btn_init(&bPlay, BTN_PLAY);

    show3("TES LED", "FASE 1: PIN = HIGH", "LED MENYALA?", "");
    all_level(1); beep(1000, 100); delay_ms(2000);
    show3("TES LED", "FASE 2: PIN = LOW", "LED MENYALA?", "");
    all_level(0); beep(1000, 100); delay_ms(150); beep(1000, 100); delay_ms(2000);

    show3("PILIH", "SW3: NYALA DI FASE 1", "SW4: NYALA DI FASE 2", "SW2: TIDAK NYALA");
    int none = 0;
    for (;;) {
        buzzer_service();
        if (pressed(&bUp))   { led_on = 1; break; }
        if (pressed(&bDown)) { led_on = 0; break; }
        if (pressed(&bPlay)) { none = 1; break; }
    }
    all_level(!led_on);

    if (none) {
        show3("LED MATI", "CEK ARAH LED (ANODA", "KATODA) DAN SOLDER R", "SW2 = LANJUT");
        while (!pressed(&bPlay)) buzzer_service();
        return;
    }
    for (int i = 0; i < 5; i++) {                    /* cek urutan atas -> bawah */
        set_leds(i);
        label(buf, "INDEX ", i);
        strcat(buf, " = ");
        strcat(buf, LED_NAME[i]);
        show3("URUTAN", buf, i == MID ? "HARUS LED TENGAH" : "", "");
        beep(1200, 60);
        delay_ms(1500);
    }
    all_leds(0);
    label(buf, "ACTIVE LOW = ", led_on ? 0 : 1);
    show3("HASIL", buf, "ISI DI MAIN.C:", "LED ACTIVE LOW");
    delay_ms(4000);
    show3("HASIL", buf, "SW2 = LANJUT", "");
    while (!pressed(&bPlay)) buzzer_service();
}

/* ================= MAIN ================= */
/** Titik masuk program: inisialisasi perangkat keras, lalu loop utama yang membaca tombol dan menjalankan logika permainan. */
int main(void) {
    SystemCoreClockUpdate();
    time_init();

    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN;
    /* PC13 (LED bawaan, aktif LOW): NYALA selama inisialisasi.
     * Jika menyala terus, program macet di tahap inisialisasi. */
    GPIOC->MODER = (GPIOC->MODER & ~(3U << 26)) | (1U << 26);
    GPIOC->BSRR = (1U << (13 + 16));

    for (int i = 0; i < 5; i++) gpio_mode(LEDS[i].port, LEDS[i].pin, 1);
    gpio_mode(LED_OK.port, LED_OK.pin, 1);
    gpio_mode(LED_FAIL.port, LED_FAIL.pin, 1);
    all_leds(0);

    btn_init(&bStart, BTN_START);
    btn_init(&bPlay,  BTN_PLAY);
    btn_init(&bUp,    BTN_UP);
    btn_init(&bDown,  BTN_DOWN);

    buzzer_init();
    oled_setup();
    down_dead = !pin_read(BTN_DOWN);               /* pin SW4 LOW saat tidak ditekan = bermasalah */
    GPIOC->BSRR = (1U << 13);                      /* inisialisasi selesai: PC13 mati */
    beep(1500, 80);                                /* tanda program berjalan */
    if (!pin_read(BTN_PLAY)) led_test();
    state = IDLE;
    draw_screen();

    while (1) {
        buzzer_service();
        if (okUntil && (int32_t)(millis() - okUntil) >= 0) { pin_write(LED_OK, 0); okUntil = 0; }
        int evStart = pressed(&bStart);
        int evPlay  = pressed(&bPlay);
        int evUp    = pressed(&bUp);
        int evDown  = pressed(&bDown);
        int le = level_event(evUp, evDown);
        if (le) apply_level(le);

        if (state == IDLE || state == GAMEOVER) {
            if (evStart) { pin_write(LED_FAIL, 0); start_game(); }
        } else {
            if (evPlay) {
                if (pos == MID && !locked) on_hit();
                else if (pos != MID) { on_miss(); continue; }
            }
            if (millis() - lastStep >= interval_ms) {
                lastStep = millis();
                pos += dir;
                if (pos >= 4) { pos = 4; dir = -1; }
                if (pos <= 0) { pos = 0; dir = 1; }
                locked = 0;
                set_leds(pos);
            }
        }
    }
}
