// Drone4x4 - I2S saat uretimi + LCD_CAM paralel yakalama (ESP32-S3)
#pragma once
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// I2S0'i master olarak baslatir (BCLK/WS uretir), LCD_CAM'i BCLK ile saatlenen
// 16 bit paralel yakalayiciya cevirir ve dairesel DMA'yi baslatir.
// Her tampon doldugunda notify_task'a bildirim gonderilir.
esp_err_t d4_capture_start(TaskHandle_t notify_task);

// Okunmaya hazir siradaki tamponu verir (yoksa NULL). Isi bitince d4_capture_release().
const uint16_t *d4_capture_peek(size_t *nwords);
void d4_capture_release(void);

uint32_t d4_capture_overruns(void);   // okuyucu geride kaldi sayaci
uint32_t d4_capture_buffers(void);    // DMA'nin doldurdugu toplam tampon
void d4_capture_kick(void);           // veri gelmiyorsa VSYNC kenari uretip yeniden baslatir
void d4_capture_dump_regs(void);
