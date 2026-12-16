# Drone4x4 — 4×4 mikrofon dizisiyle akustik drone yön tespiti

> 🇬🇧 English version: [README.md](README.md) · Genel bakış: [docs/OVERVIEW.md](docs/OVERVIEW.md)

16 MEMS mikrofonlu düzlemsel bir dizi, ESP32-S3 ile 16 kanalı eş zamanlı örnekler ve USB'den
Mac'e aktarır. Mac tarafındaki Python yazılımı hüzme oluşturma (beamforming) ile sesin geldiği
yönü bulur, pervane sesine özgü harmonik yapıyı arayarak "drone var/yok" kararı verir.

![canlı ekran](docs/live_demo.png)

## Durum: ne doğrulandı, ne doğrulanmadı

Bu proje masa başında üretildi; elimde donanım yoktu. Açık olmak gerekirse:

| Parça | Durum |
|---|---|
| PCB | Betikle üretildi. Kendi DRC'si temiz (açıklık ≥ 0.2 mm, tüm netler bağlı, kısa devre yok; kasıtlı hata eklenince yakalıyor). Gerber'ler bağımsız bir kütüphaneyle (gerbonara) okunup katmanlar doğru tanındı. **Üretilip denenmedi.** KiCad DRC'sinden geçmedi. |
| Firmware | ESP-IDF 5.3.1 ile uyarısız derleniyor. Bit çözücü (`decode.c`) PC'de test edildi. **LCD_CAM yakalama kısmı gerçek kartta denenmedi**; yazmaç ayarları ESP-IDF başlıklarıyla karşılaştırıldı. |
| Mac yazılımı | Benzetimle test edildi (10 test geçiyor). Gerçek drone kaydıyla denenmedi; eşikler benzetime göre ayarlı. |
| 3B modeller | Geometrik olarak geçerli katılar. Basılıp denenmedi. |

Bu yüzden önerdiğim sıra: önce **prototip** (hazır modüllerle, ~1 hafta), firmware'i gerçek
donanımda doğrulayın, sonra PCB siparişi verin. Ayrıntı: [docs/PROTOTIP.md](docs/PROTOTIP.md).

## ESP32 yeter mi?

- **Klasik ESP32 (WROOM-32): hayır.** I2S portu başına 2 mikrofon okur (toplam 4), TDM yok.
- **ESP32-S3: evet, veri toplayıcı olarak.** I2S portu yine 2 mikrofonla sınırlı, ama S3'teki
  kamera arayüzü (LCD_CAM) 16 bit paralel veriyi dış saatle örnekleyebiliyor. I2S sadece saatleri
  (BCLK, WS) üretiyor; 8 veri hattı + WS kamera girişlerine bağlanıp her BCLK'de birlikte
  okunuyor. Ek entegre gerekmiyor ve 16 kanal aynı saat kenarında örnekleniyor.
- Yön hesabı ESP32'de yapılmıyor; Mac'te yapılıyor. 16 kanal × 16 kHz × 16 bit = 64 kB/s, USB için rahat.

## Sistem

```
16 × ICS-43434 ──8 SD hattı──► ESP32-S3 (LCD_CAM + DMA) ──USB──► Mac (Python)
      ▲  ▲                         │                              SRP hüzme tarama
      └──┴── BCLK 1.024 MHz, WS 16 kHz (I2S0 üretir)              harmonik dedektör
```

| | |
|---|---|
| Dizi | 4×4, 40 mm aralık, 120 mm açıklık, 150×150 mm kart |
| Mikrofon | TDK ICS-43434, I2S, alttan portlu, SNR 64 dBA (LCSC C5656610) |
| Örnekleme | 16 kHz, 24 bit (USB'ye 16 bit + ayarlanabilir kazanç) |
| Kullanılan bant | 800–4000 Hz (40 mm aralıkta uzamsal örtüşme sınırı ≈ 4.3 kHz) |
| Çıktı | Azimut + yükseliş açısı, drone kararı, temel frekans |

### Ne bekleyebilirsiniz

- **Yön verir, mesafe vermez.** Tek bir düzlemsel dizi uzak kaynağın yalnızca yönünü ölçer.
  Konum için ya iki dizi (aralarında 20–50 m, `drone4x4.geometry.triangulate`) ya da bilinen
  irtifa varsayımı (yatay mesafe = irtifa / tan(yükseliş)) gerekir.
- **Açısal çözünürlük kaba.** 12 cm açıklıkla hüzme genişliği (−3 dB) 2 kHz'te ~60°, 4 kHz'te ~30°.
  Benzetimde tek kaynak için tepe konumu hatası 2–5°; ikinci bir gürültü kaynağı varken 5–10°.
  Birbirine yakın iki drone ayrılamaz. Daha iyi çözünürlük için aralığı büyütmek gerekir
  (`PITCH` parametresi; karşılığında üst frekans sınırı düşer).
- **Menzil ortama bağlı** ve bu tasarımla ölçülmedi. Literatürde benzer boyuttaki dizilerle küçük
  quadcopter'lar sessiz açık alanda onlarca metreden ~100 m mertebesine kadar algılanıyor;
  rüzgâr ve trafik gürültüsü bunu ciddi biçimde düşürür. Rüzgâr süngeri şart.

## Klasörler

```
firmware/        ESP32-S3 firmware (PlatformIO + ESP-IDF)
  src/capture.c    I2S saat üretimi + LCD_CAM paralel yakalama
  src/decode.c     bit akışı → 16 kanal PCM (PC'de de test edilir)
  test_host/       decode.c testi
hardware/
  gen_pcb.py         PCB'nin tek kaynağı: yerleşim, yollar, DRC, Gerber, BOM, P&P
  gen_schematic.py   şema çizimi
  schematic.pdf      devre şeması
  pcb_preview.png    kart görünümü
  array_geometry.json  kanal → mikrofon konumu (yazılım bunu okur)
  production/        Robotistan'a yüklenecek dosyalar
host/
  live.py            canlı yön haritası (--sim ile donanımsız)
  check_stream.py    ilk çalıştırma / arıza tespiti
  record.py          16 kanal kayıt
  drone4x4/          protokol, hüzme oluşturma, dedektör, benzetim
  tests/
mechanical/
  gen_models.py      parametrik 3B modeller (CadQuery)
  stl/               back_case, front_frame, proto_plate (.stl + .step)
docs/PROTOTIP.md   hazır modüllerle prototip
```

## Hızlı başlangıç (donanımsız)

```bash
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt
python3 host/live.py --sim              # sanal drone ile canlı ekran
python3 host/tests/test_host.py         # testler
python3 firmware/test_host/test_decode.py
```

## Firmware

```bash
cd firmware
pio run -t upload        # ilk derleme ESP-IDF'i indirir (~10 dk)
pio device monitor       # log: kartın UART/COM portu, 115200
```

Kartta iki USB-C var. **Ses verisi "USB" yazan (native) porttan** akar; "UART/COM" portu log ve
yükleme içindir. Log'da 2 saniyede bir `16000 kare/s | resync=0 overrun=0 ...` ve her kanalın
tepe değeri görünmelidir. Pinler `firmware/src/config.h` içinde.

Sonra Mac'te:

```bash
python3 host/check_stream.py            # akış, kanal seviyeleri, ham bit hizası
python3 host/check_stream.py --clap     # alkış testi: kanal gecikmeleri
python3 host/live.py                    # kart yatık, gökyüzüne bakıyor (varsayılan)
python3 host/live.py --mount front      # kart dik, ufka bakıyor
python3 host/record.py ucus1.npz --seconds 60 --wav
```

`check_stream.py` ilk iş olarak çalıştırılmalı: LCD_CAM yakalaması kartta ilk kez orada
doğrulanacak. Veri hiç gelmiyorsa firmware log'unda `LCD_CAM'den veri gelmiyor` yazar ve yazmaç
değerlerini basar.

## PCB

![pcb](hardware/pcb_preview.png)

- 150×150 mm, 2 kat, 1.6 mm. Ön yüz düz ve bileşensiz (akustik olarak temiz); 43 SMD parçanın
  tamamı arkada. Ses, her mikrofonun altındaki 0.5 mm delikten girer.
- ESP32-S3-DevKitC-1 arkadaki dişi header'lara takılır. Sağ sıra için iki delik dizisi var:
  **CLONE 25.40** (Türkiye'de satılan geniş klonlar) ve **ORIG 22.86** (orijinal Espressif).
  Elinizdeki karta uyan sıraya header lehimleyin. Anten ucu serigrafide `ANT`, USB ucu `USB`.
- Her SD hattında 100 kΩ pull-down, BCLK ve WS çıkışında 47 Ω seri direnç, her mikrofonda 100 nF.
- Kartı değiştirmek için `hardware/gen_pcb.py` içindeki parametreleri düzenleyip yeniden çalıştırın;
  DRC hata verirse dosya üretmez.

### Robotistan siparişi

[robotistan.com/pcb-servisi](https://www.robotistan.com/pcb-servisi) sayfasında:

| Alan | Değer |
|---|---|
| Gerber | `hardware/production/drone4x4_gerber.zip` |
| Boyut / katman / adet | 150 × 150 mm, 2 kat, 5 (minimum) |
| Kalınlık / bakır | 1.6 mm, 1 oz |
| Yüzey kaplama | **ENIG** önerilir (mikrofon LGA pedleri için düz yüzey); bütçe kısıtlıysa kurşunsuz HASL |
| Via | Tented |
| Dizgi yüzeyi | **Alt** (tüm SMD parçalar B.Cu'da) |
| BOM | `drone4x4_BOM.xlsx` (veya `.csv`); C kodu sütunu: `LCSC Part #` |
| Pick & Place | `drone4x4_PickAndPlace.csv` |
| Komponent yerleşimi onayı | **Evet** — gönderilen görselde mikrofonların pin 1 işaretini kontrol edin |

Sipariş öncesi kontrol edin:

1. **ICS-43434 stoku.** Parça üreticide EOL, LCSC'de stok var ama sınırlı; JLC tarafında
   "Standard PCBA, zorluk: yüksek" olarak işaretli. Stok yoksa aynı ayak izine uyan muadil
   sorun (ör. aynı 3.5×2.65 mm LGA-6 I2S mikrofonlar); pin dizilişi veri sayfasından teyit edilmeli.
2. **Mikrofon yönü.** P&P dosyasındaki açı KiCad alt yüz kuralına göre 0°. Dizgi evleri alt yüz
   açılarını farklı yorumlayabiliyor; onay görselinde her mikrofonun ses deliği (yuvarlak halka)
   kartın üst kenarına, 5 küçük ped alt kenarına bakmalı ve serigrafideki üçgen pin 1 köşesinde olmalı.
3. **Kaç kart dizilecek.** 5 kartın hepsine dizgi 80 mikrofon demek. Robotistan'a "5 PCB, 2'sine
   dizgi" mümkün mü diye sorun; maliyetin büyük kısmı mikrofon.
4. BOM'daki `J1,J2` satırı (dişi header) dizgiye dahil değil; elle lehimlenecek.

### Kart geldikten sonra

1. 1×40 dişi header'dan 22'lik iki parça kesin; DevKitC'ye takılı haldeyken karta oturtup
   **ön yüzden** lehimleyin (hizalama için). J1 üst sıra; alt sıra için kartınıza uyan diziyi seçin.
2. DevKitC'yi takmadan önce multimetreyle 3V3–GND arası kısa devre olmadığını ölçün.
3. Mikrofon deliklerine flux temizleyici, basınçlı hava veya sıvı tutmayın.
4. `check_stream.py` → `live.py`.

## 3B baskı

![3b](docs/3d_parts.png)

| Dosya | Ne işe yarar | Baskı |
|---|---|---|
| `back_case.stl` | Arka kasa; ESP32'yi korur, tabanda 1/4"-20 tripod somunu yuvası, iki yanda USB yarığı | Taban aşağı, desteksiz, ~57 g |
| `front_frame.stl` | Ön çerçeve; 5–10 mm akustik sünger veya rüzgâr kumaşını mikrofonların önünde tutar | Düz, ~13 g |
| `proto_plate.stl` | Prototipte 16 INMP441 modülünü aynı 40 mm ızgarada tutar | Ön yüz aşağı, ~35 g |

Montaj: 4 × M3×30 cıvata önden; çerçeve → sünger → PCB → kasa direkleri, somunlar kasa tabanındaki
altıgen yuvalara. Kasa, PCB ve prototip plakasıyla aynı delik düzenini (±69 mm) kullanır.
Ölçüler `mechanical/gen_models.py` başındaki parametrelerle değişir.

## Maliyet (Kasım 2026, yaklaşık)

**Prototip (Türkiye'den, hemen):**

| Kalem | Adet | Birim | Toplam |
|---|---|---|---|
| INMP441 modül (direnc.net, KDV dahil) | 16 | 151 TL | ~2 420 TL |
| ESP32-S3 N16R8 kart (direnc.net, KDV dahil) | 1 | 635 TL | ~635 TL |
| Jumper kablo, pertinaks, direnç, USB-C kablo | | | ~300–500 TL (tahmin) |
| Filament (~110 g PLA) | | | ~100 TL (tahmin) |
| **Toplam** | | | **~3 500–3 700 TL** |

İlk iki satır 16.11.2026'da direnc.net sayfalarından okundu; diğerleri tahmindir.

**PCB + dizgi (Robotistan):** Fiyatı sitedeki hesaplayıcı veriyor; ben göremedim. Aynı işi yapan
Çin servislerinin fiyat yapısına göre kaba tahminim:

| Kalem | Tahmin |
|---|---|
| 5 × PCB 150×150 mm, 2 kat | 25–45 USD (ENIG ile üst uç) |
| Dizgi kurulum + şablon + özel parça ücretleri | 20–40 USD |
| Mikrofon, kart başına 16 × ~1.5–2.5 USD | 25–40 USD / kart |
| Pasifler | < 1 USD / kart |
| **2 kart dizgili** | **~100–170 USD** |
| **5 kart dizgili** | **~170–290 USD** |

Robotistan fiyatına gümrük, KDV ve kargo dahil olduğu için gerçek rakam bunun üstünde çıkabilir;
kesin fiyatı Gerber'i yükleyince görürsünüz. Buna ESP32-S3 kartı (~635 TL), header ve cıvatalar eklenir.

## Bilinen sınırlar ve sonraki adımlar

- Dedektör bir kural (harmonik çıkıntı ≥ 5 dB ve uyum eşiği); eğitilmiş bir sınıflandırıcı değil.
  Motosiklet, çim biçme makinesi gibi harmonik kaynaklar yanlış alarm verebilir. `record.py` ile
  veri toplayıp eşikleri (`Analyzer(score_thr=..., contrast_thr=...)`) sahada ayarlayın.
- Yön bulma gecikme-topla (SRP) ile; iki kaynağı ayırmak için MVDR/MUSIC eklenebilir.
- Ses hızı 343 m/s sabit (20 °C). Sıcaklık çok farklıysa `drone4x4/__init__.py` içinde değiştirin.
- Wi-Fi ile kablosuz aktarım yok; DevKitC anteni kartın GND düzlemi üstünde kaldığı için verimi düşer.
- ICS-43434 16 kHz'te düşük güç modunda çalışır (SNR 64 dBA). 48 kHz'te 65 dBA olur ama veri hızı
  USB full-speed sınırına yaklaşır.
