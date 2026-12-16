// Drone4x4 donanim ayarlari. PCB (hardware/gen_pcb.py) ile ayni olmali.
#pragma once

#ifndef D4_FS_HZ
#define D4_FS_HZ 16000          // ornekleme hizi; BCLK = 64 * FS = 1.024 MHz
#endif

#ifdef D4_BOARD_1S
// Tek yuzlu INMP441 karti (hardware/gen_pcb_inmp441_1s.py uretir; kanal sirasi ayni)
#include "board_1s.h"
#else
// ESP32-S3-DevKitC-1 sol sira (J1) pinleri
#define D4_PIN_BCLK 10          // J1-16  -> tum mikrofonlarin SCK'si (47R seri direnc uzerinden)
#define D4_PIN_WS   9           // J1-15  -> tum mikrofonlarin WS'i  (47R seri direnc uzerinden)

// SD0..SD7: her hat iki mikrofon tasir (sol: LR=GND, sag: LR=3V3).
// PCB'deki cift sirasi: satir1-sol, satir2-sol, satir3-sol, satir4-sol,
//                       satir4-sag, satir3-sag, satir2-sag, satir1-sag
#define D4_SD_PINS { 6, 7, 15, 16, 17, 18, 8, 11 }
#endif

#define D4_DRIVE_CAP GPIO_DRIVE_CAP_1   // BCLK/WS surus gucu (~10 mA)

#define D4_DEFAULT_SHIFT 2      // 24->16 bit donusumde kazanc: 2^shift (0..8)
#define D4_PKT_FRAMES 160       // paket basina kare (10 ms @ 16 kHz)

// Yakalama DMA tamponu: 30 kare * 64 BCLK * 2 bayt = 3840 bayt (<= 4092, 4'un kati)
#define D4_DMA_FRAMES 30
#define D4_DMA_WORDS  (D4_DMA_FRAMES * 64)
#define D4_DMA_BYTES  (D4_DMA_WORDS * 2)
#define D4_DMA_NDESC  16        // ~30 ms halka tampon
