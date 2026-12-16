# Prototip: PCB gelmeden önce INMP441 modülleriyle

Robotistan'da PCB + dizgi 5–7 hafta sürüyor. O süre boyunca aynı firmware ve aynı Mac
yazılımıyla, Türkiye'de stokta bulunan hazır INMP441 modülleriyle çalışabilirsiniz.
INMP441 ile PCB'deki ICS-43434 elektriksel olarak aynı arayüzü kullanır (I2S, 24 bit, 64 BCLK/kare).

## Malzeme

| Parça | Adet | Not |
|---|---|---|
| INMP441 I2S MEMS mikrofon modülü | 16 | direnc.net, Robo90, Görsu vb. |
| ESP32-S3-DevKitC-1 (N16R8 veya N8R2, klon olur) | 1 | İki USB-C portlu olan |
| Dişi-dişi jumper kablo, 20 cm | ~100 | Daha kısa olması daha iyi |
| Delikli pertinaks veya breadboard | 1 | Ortak hatları (3V3, GND, BCLK, WS) dağıtmak için |
| 47–100 Ω direnç | 2 | BCLK ve WS çıkışına seri (çınlamayı keser) |
| `mechanical/stl/proto_plate.stl` baskısı | 1 | Modülleri 40 mm ızgarada tutar |
| Veri destekli USB-C kablo | 1 | |

## Mekanik

1. `proto_plate.stl` dosyasını düz yüzü tablaya gelecek şekilde basın (0.2 mm katman, destek yok).
   Cepli yüz arkadır; havşalı küçük delikler öndür (ses tarafı).
2. Her modülü, **modül üzerindeki ses deliği plakadaki deliğe denk gelecek** şekilde cebe oturtun
   ve kenarından sıcak silikonla tutturun. Deliği silikonla kapatmayın. Modülün ses deliği,
   metal kutulu mikrofonun bulunduğu yüzün *tersindedir*; metal kutu arkaya (size) bakmalı.
3. Modül cebinin çapı (`MODULE_D = 14.6 mm`) elinizdeki modüle uymuyorsa
   `mechanical/gen_models.py` içinden değiştirip yeniden üretin.

Mikrofon numaraları, plakaya **önden** bakarken sol üstten başlar (PCB serigrafisiyle aynı):

```
 M1   M2   M3   M4
 M5   M6   M7   M8        önden bakış (ses tarafı)
 M9   M10  M11  M12       arkadan kablolarken sol-sağ ters görünür!
 M13  M14  M15  M16
```

## Kablolama

Tüm modüllerde ortak:

| Modül pini | Bağlantı |
|---|---|
| VDD | ESP32 3V3 |
| GND | ESP32 GND |
| SCK | IO10 (47–100 Ω seri direnç üzerinden) |
| WS | IO9 (47–100 Ω seri direnç üzerinden) |

Modüle özel (SD ve L/R):

| SD hattı | ESP32 pini | L/R = GND olan (sol kanal) | L/R = 3V3 olan (sağ kanal) |
|---|---|---|---|
| SD0 | IO6 | M1 | M2 |
| SD1 | IO7 | M5 | M6 |
| SD2 | IO15 | M9 | M10 |
| SD3 | IO16 | M13 | M14 |
| SD4 | IO17 | M16 | M15 |
| SD5 | IO18 | M12 | M11 |
| SD6 | IO8 | M8 | M7 |
| SD7 | IO11 | M4 | M3 |

Her SD hattına iki modülün SD pini birlikte bağlanır. Kural basit: dış sütundaki mikrofonun
L/R pini GND'ye, iç sütundakinin L/R pini 3V3'e gider.

Dikkat edilecekler:

- L/R pinini boşta bırakmayın; boşta kalırsa iki mikrofon aynı anda hattı sürer.
- BCLK 1 MHz'lik bir saat ve 16 modüle gidiyor. Kabloları kısa tutun, BCLK'yi tek bir uzun
  zincir yerine pertinaks üzerindeki ortak bir noktadan dağıtın. `check_stream.py` çıktısında
  "resync" sayısı artıyorsa veya bazı kanallarda "bit kayması" uyarısı varsa sebep neredeyse
  her zaman BCLK kablolamasıdır.
- Firmware SD pinlerinde dahili pull-down açar; prototipte harici 100 kΩ gerekmez.

## Çalıştırma

```bash
cd firmware && pio run -t upload          # kartın herhangi bir USB portundan
python3 host/check_stream.py              # veri kablosu kartın "USB" yazan portunda olmalı
python3 host/check_stream.py --clap       # kartın önünde el çırpın: gecikmeler tutarlı mı
python3 host/live.py                      # canlı yön haritası
```

Önce 4 mikrofonla (ör. SD0 ve SD7 çiftleri) başlayıp `check_stream.py` ile doğrulamanızı,
sonra kalanları eklemenizi öneririm; hatalı bir kabloyu 16 modül arasında aramak zordur.

## INMP441'e özgü bir belirsizlik

ICS-43434 veri sayfası, aynı hattaki sol ve sağ mikrofonun sesi aynı anda örneklediğini açıkça
söyler. INMP441 veri sayfasında bu açık değil. Prototipte sol ve sağ kanallar arasında yarım
örnek (31 µs) kayma görürseniz (alkış testinde sağ kanalların hepsi sistematik olarak kayık
çıkar), `hardware/array_geometry.json` dosyasının bir kopyasında sağ kanallara
`"delay_samples": 0.5` ekleyip `--geometry` ile verin; yazılım bunu faz düzeltmesi olarak uygular.
