// Drone4x4 - 16 I2S mikrofonu tek ESP32-S3 ile es zamanli okuma.
//
// ESP32-S3'un I2S cevre birimi port basina tek veri girisi (2 mikrofon) okuyabilir.
// 16 mikrofon icin su yontem kullanilir:
//   1) I2S0 master olarak sadece saatleri uretir: BCLK = 64*FS ve WS = FS.
//   2) 8 SD hatti + WS, LCD_CAM kamera arayuzunun paralel veri girislerine baglanir.
//      BCLK ayni pinden GPIO matrisi ile geri okunup kamera piksel saati (PCLK) yapilir.
//      Boylece her BCLK yukselen kenarinda 8 SD hatti + WS ayni anda orneklenir.
//   3) GDMA bu kelimeleri dairesel tamponlara yazar; decode.c bitleri 16 kanala ayirir.
// Ek lojik entegre gerekmez; tum mikrofonlar ayni saatle orneklendigi icin kanallar
// arasi faz hatasi olmaz (hüzme olusturma icin sart).

#include "capture.h"
#include "config.h"

#include <string.h>
#include "driver/gpio.h"
#include "driver/i2s_std.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_private/gdma.h"
#include "esp_private/periph_ctrl.h"
#include "esp_rom_gpio.h"
#include "hal/dma_types.h"
#include "hal/gpio_hal.h"
#include "soc/gpio_periph.h"
#include "soc/gpio_sig_map.h"
#include "soc/lcd_cam_struct.h"

static const char *TAG = "capture";

#define CONST_ONE  0x38   // GPIO matrisi: sabit 1 girisi (ESP32-S3)
#define CONST_ZERO 0x3C   // GPIO matrisi: sabit 0 girisi (ESP32-S3)

static const int sd_pins[8] = D4_SD_PINS;

static i2s_chan_handle_t s_i2s_rx;
static gdma_channel_handle_t s_dma;
static dma_descriptor_t *s_desc;
static uint8_t *s_buf[D4_DMA_NDESC];
static TaskHandle_t s_notify;

static volatile uint32_t s_done_cnt;   // ISR: tamamlanan tampon sayisi
static volatile uint32_t s_done_idx;   // ISR: son tamamlanan tanimlayici
static uint32_t s_rd_cnt;              // okuyucu: tuketilen tampon sayisi
static uint32_t s_rd_idx;
static uint32_t s_overruns;

static IRAM_ATTR bool on_dma_eof(gdma_channel_handle_t ch, gdma_event_data_t *ev, void *arg)
{
    uint32_t idx = (uint32_t)(((dma_descriptor_t *)ev->rx_eof_desc_addr) - s_desc);
    if (idx >= D4_DMA_NDESC) idx = (s_done_idx + 1) % D4_DMA_NDESC;
    // Bir kesmede birden fazla tampon tamamlanmis olabilir; aradaki farki say.
    uint32_t adv = (idx + D4_DMA_NDESC - s_done_idx) % D4_DMA_NDESC;
    if (adv == 0) adv = D4_DMA_NDESC;
    s_done_idx = idx;
    s_done_cnt += adv;
    BaseType_t hp = pdFALSE;
    if (s_notify) vTaskNotifyGiveFromISR(s_notify, &hp);
    return hp == pdTRUE;
}

static esp_err_t clocks_start(void)
{
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    esp_err_t err = i2s_new_channel(&chan_cfg, NULL, &s_i2s_rx);
    if (err != ESP_OK) return err;

    i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(D4_FS_HZ),
        // 32 bit slot x 2 = 64 BCLK/kare (mikrofonun istedigi oran)
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = D4_PIN_BCLK,
            .ws = D4_PIN_WS,
            .dout = I2S_GPIO_UNUSED,
            .din = I2S_GPIO_UNUSED,
        },
    };
    err = i2s_channel_init_std_mode(s_i2s_rx, &std_cfg);
    if (err != ESP_OK) return err;
    gpio_set_drive_capability(D4_PIN_BCLK, D4_DRIVE_CAP);
    gpio_set_drive_capability(D4_PIN_WS, D4_DRIVE_CAP);
    // RX master etkinlesince BCLK/WS surekli calisir. I2S'in kendi veri yolu kullanilmaz.
    return i2s_channel_enable(s_i2s_rx);
}

static void route_pins(void)
{
    // BCLK ve WS cikis pinlerini ayni anda giris olarak da ac ve kameraya bagla.
    gpio_hal_context_t hal = { .dev = GPIO_HAL_GET_HW(GPIO_PORT_0) };
    gpio_hal_input_enable(&hal, D4_PIN_BCLK);
    gpio_hal_input_enable(&hal, D4_PIN_WS);
    esp_rom_gpio_connect_in_signal(D4_PIN_BCLK, CAM_PCLK_IDX, false);
    esp_rom_gpio_connect_in_signal(D4_PIN_WS, CAM_DATA_IN8_IDX, false);

    for (int i = 0; i < 8; i++) {
        gpio_reset_pin(sd_pins[i]);
        gpio_set_direction(sd_pins[i], GPIO_MODE_INPUT);
        // Kartta 100k harici pull-down var; dahili olan prototipte (modullerle) is gorur.
        gpio_set_pull_mode(sd_pins[i], GPIO_PULLDOWN_ONLY);
        esp_rom_gpio_connect_in_signal(sd_pins[i], CAM_DATA_IN0_IDX + i, false);
    }
    for (int i = 9; i < 16; i++) {
        esp_rom_gpio_connect_in_signal(CONST_ZERO, CAM_DATA_IN0_IDX + i, false);
    }
    // Kamera senkron sinyalleri kullanilmiyor: surekli "veri gecerli".
    esp_rom_gpio_connect_in_signal(CONST_ONE, CAM_H_ENABLE_IDX, false);
    esp_rom_gpio_connect_in_signal(CONST_ONE, CAM_H_SYNC_IDX, false);
    esp_rom_gpio_connect_in_signal(CONST_ONE, CAM_V_SYNC_IDX, false);
}

static void cam_config(void)
{
    periph_module_enable(PERIPH_LCD_CAM_MODULE);
    periph_module_reset(PERIPH_LCD_CAM_MODULE);

    LCD_CAM.cam_ctrl.val = 0;
    LCD_CAM.cam_ctrl1.val = 0;
    LCD_CAM.cam_rgb_yuv.val = 0;

    // Modulun ic saati: PLL 160 MHz / 4 = 40 MHz (PCLK = 1.024 MHz'den cok hizli olmali)
    LCD_CAM.cam_ctrl.cam_clk_sel = 3;          // 3 = PLL_F160M
    LCD_CAM.cam_ctrl.cam_clkm_div_num = 4;
    LCD_CAM.cam_ctrl.cam_clkm_div_a = 0;
    LCD_CAM.cam_ctrl.cam_clkm_div_b = 0;
    LCD_CAM.cam_ctrl.cam_stop_en = 0;          // FIFO dolsa da durma
    LCD_CAM.cam_ctrl.cam_vsync_filter_thres = 0;
    LCD_CAM.cam_ctrl.cam_byte_order = 0;
    LCD_CAM.cam_ctrl.cam_bit_order = 0;
    LCD_CAM.cam_ctrl.cam_line_int_en = 0;
    LCD_CAM.cam_ctrl.cam_vs_eof_en = 0;        // EOF'u VSYNC degil bayt sayaci uretsin

    LCD_CAM.cam_ctrl1.cam_rec_data_bytelen = D4_DMA_BYTES - 1;   // her tampon sonunda EOF
    LCD_CAM.cam_ctrl1.cam_line_int_num = 0;
    LCD_CAM.cam_ctrl1.cam_clk_inv = 0;         // PCLK yukselen kenarinda ornekle
    LCD_CAM.cam_ctrl1.cam_vsync_filter_en = 0;
    LCD_CAM.cam_ctrl1.cam_2byte_en = 1;        // 16 bit paralel
    LCD_CAM.cam_ctrl1.cam_de_inv = 0;
    LCD_CAM.cam_ctrl1.cam_hsync_inv = 0;
    LCD_CAM.cam_ctrl1.cam_vsync_inv = 0;
    LCD_CAM.cam_ctrl1.cam_vh_de_mode_en = 0;
    LCD_CAM.cam_ctrl.cam_update = 1;
}

static void cam_restart(void)
{
    LCD_CAM.cam_ctrl1.cam_start = 0;
    gdma_stop(s_dma);
    gdma_reset(s_dma);
    LCD_CAM.cam_ctrl1.cam_reset = 1;
    LCD_CAM.cam_ctrl1.cam_reset = 0;
    LCD_CAM.cam_ctrl1.cam_afifo_reset = 1;
    LCD_CAM.cam_ctrl1.cam_afifo_reset = 0;

    for (int i = 0; i < D4_DMA_NDESC; i++) {
        s_desc[i].dw0.size = D4_DMA_BYTES;
        s_desc[i].dw0.length = 0;
        s_desc[i].dw0.suc_eof = 0;
        s_desc[i].dw0.owner = DMA_DESCRIPTOR_BUFFER_OWNER_DMA;
        s_desc[i].buffer = s_buf[i];
        s_desc[i].next = &s_desc[(i + 1) % D4_DMA_NDESC];
    }
    s_done_cnt = 0;
    s_done_idx = D4_DMA_NDESC - 1;
    s_rd_cnt = 0;
    s_rd_idx = 0;

    gdma_start(s_dma, (intptr_t)&s_desc[0]);
    LCD_CAM.cam_ctrl.cam_update = 1;
    LCD_CAM.cam_ctrl1.cam_start = 1;
}

esp_err_t d4_capture_start(TaskHandle_t notify_task)
{
    s_notify = notify_task;

    s_desc = heap_caps_aligned_calloc(4, D4_DMA_NDESC, sizeof(dma_descriptor_t),
                                      MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    if (!s_desc) return ESP_ERR_NO_MEM;
    for (int i = 0; i < D4_DMA_NDESC; i++) {
        s_buf[i] = heap_caps_aligned_calloc(4, 1, D4_DMA_BYTES, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
        if (!s_buf[i]) return ESP_ERR_NO_MEM;
    }

    esp_err_t err = clocks_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2S saat uretimi baslatilamadi: %s", esp_err_to_name(err));
        return err;
    }
    route_pins();
    cam_config();

    gdma_channel_alloc_config_t dma_cfg = { .direction = GDMA_CHANNEL_DIRECTION_RX };
    err = gdma_new_ahb_channel(&dma_cfg, &s_dma);
    if (err != ESP_OK) return err;
    gdma_connect(s_dma, GDMA_MAKE_TRIGGER(GDMA_TRIG_PERIPH_CAM, 0));
    gdma_strategy_config_t strat = { .owner_check = false, .auto_update_desc = false };
    gdma_apply_strategy(s_dma, &strat);
    gdma_rx_event_callbacks_t cbs = { .on_recv_eof = on_dma_eof };
    gdma_register_rx_event_callbacks(s_dma, &cbs, NULL);

    cam_restart();
    ESP_LOGI(TAG, "yakalama basladi: FS=%d Hz, BCLK=%d Hz, tampon=%d kare x %d",
             D4_FS_HZ, D4_FS_HZ * 64, D4_DMA_FRAMES, D4_DMA_NDESC);
    return ESP_OK;
}

void d4_capture_kick(void)
{
    // Bazi durumlarda kamera lojigi ilk VSYNC kenarini bekleyebilir: polariteyi
    // bir kez cevirip geri alarak yapay bir kenar uret ve yakalamayi yeniden baslat.
    LCD_CAM.cam_ctrl1.cam_vsync_inv = 1;
    LCD_CAM.cam_ctrl.cam_update = 1;
    cam_restart();
    LCD_CAM.cam_ctrl1.cam_vsync_inv = 0;
    LCD_CAM.cam_ctrl.cam_update = 1;
}

const uint16_t *d4_capture_peek(size_t *nwords)
{
    uint32_t done = s_done_cnt;
    uint32_t avail = done - s_rd_cnt;
    if (avail == 0) return NULL;
    if (avail >= D4_DMA_NDESC) {
        // DMA okuyucuyu turladi: eldeki veriler bozuk, en yeni tampona atla.
        s_overruns++;
        s_rd_idx = s_done_idx;
        s_rd_cnt = done - 1;
    }
    *nwords = D4_DMA_WORDS;
    return (const uint16_t *)s_buf[s_rd_idx];
}

void d4_capture_release(void)
{
    s_rd_idx = (s_rd_idx + 1) % D4_DMA_NDESC;
    s_rd_cnt++;
}

uint32_t d4_capture_overruns(void) { return s_overruns; }
uint32_t d4_capture_buffers(void) { return s_done_cnt; }

void d4_capture_dump_regs(void)
{
    ESP_LOGW(TAG, "cam_ctrl=0x%08x cam_ctrl1=0x%08x int_raw=0x%08x",
             (unsigned)LCD_CAM.cam_ctrl.val, (unsigned)LCD_CAM.cam_ctrl1.val,
             (unsigned)LCD_CAM.lc_dma_int_raw.val);
}
