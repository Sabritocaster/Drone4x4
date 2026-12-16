# INMP441 taşıyıcı kart (dizgisiz)

> Yerel baskı (tek yüzlü bakır plaket) için ayrı sürüm: [README_INMP441_1S.md](README_INMP441_1S.md).

16 hazır INMP441 modülü ve ESP32-S3-DevKitC-1 bu karta havya ile lehimlenir. Kartta SMD parça
yok; dizgi, stencil ve LCSC siparişi gerekmez. Mikrofon numaraları, kanallar ve GPIO'lar ICS-43434
kartıyla aynı: firmware ve `array_geometry.json` değişmeden çalışır.

```bash
python3 hardware/gen_pcb_inmp441.py     # production_inmp441/ + pcb_inmp441_preview.png
```

![önizleme](pcb_inmp441_preview.png)

## Siparişten önce: modül pinlerini kontrol et

Kart, yuvarlak siyah INMP441 modülüne göre çizildi. Modülün **yazılı yüzünde** (ses deliği olan,
metal kapaksız yüz) bir sırada `GND VDD SD`, karşı sırada `L/R WS SCK` yazar; karşılıklı pinler
GND↔L/R, VDD↔WS, SD↔SCK. Kartta modül 90° döndürülmüş durur:

```
   L/R  o       o  GND
   WS   o       o  VDD
   SCK  o       o  SD
        |<-7.62->|
```

Takarken serigrafideki pin adlarını modüldeki yazılarla eşleştir. Elindeki modül farklıysa (sıralar ters, sıra arası 7.62 değil) sipariş verme;
`gen_pcb_inmp441.py` başındaki `MOD_PINS` / `MOD_ROW` değiştirilip yeniden üretilir.
Kolay test: modül bir breadboard'un orta kanalının iki yanına oturuyorsa sıra arası 7.62 mm'dir.

## Sipariş

| Alan | Değer |
|---|---|
| Gerber | `production_inmp441/drone4x4_inmp441_gerber.zip` |
| Boyut / katman / adet | 150 × 150 mm, 2 kat, 5 |
| Kalınlık / bakır | 1.6 mm, 1 oz |
| Min yol / açıklık | 6/6 mil (en dar açıklık 0.20 mm) |
| Min delik | 0.3 mm |
| Yüzey | HASL (kurşunsuz) yeterli |
| Dizgi / stencil | Yok |

## Malzeme

| Parça | Adet |
|---|---|
| INMP441 modülü (erkek header'larıyla) | 16 |
| ESP32-S3-DevKitC-1 N16R8 | 1 |
| 1×40 dişi header 2.54 mm (iki adet 22'lik keselecek) | 2 |
| 47 Ω 1/4 W direnç (47–100 Ω olur) | 2 |

## Montaj sırası

1. **R1, R2** arka yüze (serigrafide `R1 47R`, `R2 47R`), ön yüzden lehim.
2. **ESP32 soketleri** arka yüze: DevKitC takılıyken oturt, ön yüzden lehimle. J1 her zaman;
   karşı sıra için kartına uyanı seç (`CLONE 25.40` veya `ORIG 22.86`). `ANT` ve `USB` uçlarına dikkat.
3. Multimetreyle 3V3–GND arası kısa devre olmadığını ölç.
4. **Modüller** ön yüze: önce her modüle erkek header'ı lehimle (plastik metal kapaklı yüzde,
   kısa uçlar yazılı yüzden çıkar). Sonra modülü yazılı yüzü dışarı bakacak şekilde, serigrafideki
   pin adları eşleşerek takıp arka yüzden lehimle. Uzun uçları kes (ESP32 bunların üstünde durur).
   İlk önce M1 ve M4'ü (SD0, SD7) tak, `check_stream.py` ile dene, sonra kalanları ekle.
5. `python3 host/check_stream.py` → `python3 host/live.py`

## Notlar

- ESP32 bu kartta ICS-43434 kartına göre 21.2 mm kaydırıldı (modüllerin arasına sığması için).
  Bu kartın kasası: `mechanical/stl/back_case_inmp441.stl` (USB yarıkları y = ±20.6'da, iki yanda)
  ve `mechanical/stl/front_frame_inmp441.stl` (15 mm derin: 6 mm modül + 6 mm sünger + 3 mm ön
  plaka). Montaj önden arkaya: çerçeve → sünger → PCB (modüller öne) → kasa, 4 × M3×30 cıvata,
  başlar çerçevedeki havşaya gömülür. Çerçeveyi ön yüzü tablaya gelecek şekilde, kasayı tabanı
  tablaya gelecek şekilde, desteksiz bas.
- INMP441'de sol/sağ kanalın aynı anda örneklendiği veri sayfasında açık değil; bkz.
  `docs/PROTOTIP.md` sonundaki not.
- Modüller önde, ses delikleri doğrudan dışarı bakıyor; rüzgâr süngeri modüllerin üstüne gelir.
