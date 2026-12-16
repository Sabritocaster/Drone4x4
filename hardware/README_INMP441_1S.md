# INMP441 taşıyıcı kart — tek yüzlü sürüm (yerel baskı)

Bu kart, [README_INMP441.md](README_INMP441.md)'deki kartın **tek bakır yüzlü** sürümüdür. Fabrikaya
Gerber göndermek yerine yerel baskıcıda kâğıda basılıp (toner transferi) aşındırılmak için hazırlandı.
Kartta kaplamalı delik (via) yok. Yollar en az 0.6 mm, boşluklar en az 0.5 mm.

```bash
python3 hardware/gen_pcb_inmp441_1s.py     # production_inmp441_1s/ + firmware/src/board_1s.h
```

![montaj](pcb_inmp441_1s_montaj.png)

Mikrofon konumları ve kanal sırası 2 katlı kartla aynıdır, yani `array_geometry.json` değişmez. Tek
fark ESP32 pinleridir; bu yüzden firmware'in `tekyuz` ortamıyla derlenmesi gerekir (aşağıda).

## Baskıcıya götürülecekler

| Dosya | Ne için |
|---|---|
| `production_inmp441_1s/drone4x4_inmp441_1s_bakir_baski.pdf` **sayfa 1** | Toner/ütü transferi için basılacak sayfa |
| aynı PDF, sayfa 2 | Kontrol: bitmiş kartın bakır yüzü böyle görünmeli |
| `production_inmp441_1s/drone4x4_inmp441_1s_gerber.zip` | Baskıcı Gerber kabul ederse |
| 20×20 cm tek yüzlü FR4 plaket (1.6 mm) | Kart 150×150 mm; kalan parça kesilir |

Baskıcıya söylenecekler:

- **%100 ölçekte** basılmalı ("sayfaya sığdır" kapalı). Sayfadaki 100 mm'lik çizgiyle ölçeği kontrol edin.
- Siyah alanlar bakır olarak kalır. Boş alanların çoğu 3V3 dolgusudur, bu yüzden az bakır aşınır.
- Sayfa 1 kartın arka (bakır) yüzünü, karta önden bakılıyormuş gibi gösterir. Bu yüzden ekrandaki yazı
  ters görünür. Kâğıt bakıra yüzüstü kapatılınca yazı doğru yöne döner. Bitmiş kartta
  **"DRONE4x4 1S BAKIR YUZ" yazısı düz okunmalıdır**; ters okunuyorsa baskı aynalanmış demektir.
- En ince yol 0.6 mm, en dar boşluk 0.5 mm (modül pinlerinin pedleri arası 0.54 mm).

## Delme

| Matkap | Adet |
|---|---|
| 1.0 mm | 158 (modül pinleri, header'lar, dirençler, köprüler) |
| 3.2 mm | 4 (montaj delikleri, köşeler) |

Pedlerin ortasındaki beyaz nokta, aşındırma sonrasında matkap için kılavuz çukur olarak kalır.

## Malzeme

| Parça | Adet |
|---|---|
| INMP441 modülü (erkek header'larıyla) | 16 |
| ESP32-S3-DevKitC-1 N16R8, **klon** (sıra arası 25.40 mm) | 1 |
| 1×22 dişi header (J1) + 1×6 ve 1×2 dişi header (J2: pin 4–9 ve 21–22) | 1 takım |
| 47 Ω 1/4 W direnç (R1, R2; bacaklar 12.7 mm aralıkla bükülür) | 2 |
| 0.6 mm kalaylı tel (veya kesilmiş direnç bacağı) — köprüler K1–K14, toplam ~16 cm | 14 parça |

## Köprüler (K1–K14)

Tek yüzlü kartta bazı hatlar kesişmek zorunda; bunlar ön yüzden tel köprüyle geçilir. Konumlar
`drone4x4_inmp441_1s_montaj.pdf` dosyasının 1. sayfasında, ölçüler `drone4x4_inmp441_1s_kopruler.csv`
dosyasında (koordinatlar mm, kart merkezi orijin, ön yüzden bakış).

- **K1–K7**: modüllerin L/R pinlerini GND'ye veya 3V3'e bağlar. Her köprü iki modüle hizmet eder.
- **K8–K14**: yönlendiricinin geçemediği yerler (3 sinyal, 2 GND, 2 3V3).
- K2, K4, K5, K6 modül gövdesinin altında kalır. Diğer bazı köprüler de modüllere yakın olduğu için
  **tüm köprüleri modüllerden önce takın**. Teller karta düz yatmalıdır.

## Montaj sırası

1. **Köprüler K1–K14**: ön yüzden takılır, arkadan lehimlenir. Fazla uçlar kesilir.
2. **R1, R2** (47R): ön yüze, arkadan lehim.
3. **ESP32 soketleri** arka (bakır) yüze takılır. Bakır aynı yüzde olduğu için header'ı DevKitC
   takılıyken 1–2 mm havada tutun. Her pini, header gövdesinin dışına taşan oval pedin ucundan
   lehimleyin; lehim pine doğru akar. J1 tam 22 pindir. J2 iki parçadır (pin 4–9 ve 21–22) ve
   mekanik destek + GND içindir. `ANT` ve `USB` yönü montaj PDF'inin 2. sayfasında gösterilir.
4. Multimetreyle **3V3–GND arasında kısa devre olmadığını** ölçün.
5. **Modüller**: ön yüze, arkadan lehim. **Her modülün yönü farklı**; montaj çizimindeki pin adlarını
   (L/R, WS, SCK, GND, VDD, SD) modülün üzerindeki yazılarla eşleştirerek takın. Önce iki modül
   takıp deneyin (ör. M1 ve M2, ikisi de SD0), sonra kalanları ekleyin.
6. Firmware'i `tekyuz` ortamıyla yükleyin, sonra `python3 host/check_stream.py` → `python3 host/live.py`.

## Firmware

Bu kartta SD/WS/BCLK hatları farklı GPIO'lara gider. Pin listesi üreteç tarafından
`firmware/src/board_1s.h` dosyasına yazılır:

| Sinyal | GPIO | Pin |
|---|---|---|
| BCLK | IO13 | J1-19 |
| WS | IO14 | J1-20 |
| SD0 … SD7 | IO7, IO5, IO2, IO4, IO9, IO11, IO8, IO10 | J1 ve J2-5 |

```bash
cd firmware
pio run -e tekyuz -t upload
```

2 katlı kart için eski komut (`pio run -t upload`) değişmeden çalışır.

## Notlar

- Mikrofonların GND'si kısmen ESP32 kartının kendi GND pinleri üzerinden dolaşır (J1-22 ile J2-21/22
  DevKitC'nin içinde birbirine bağlıdır). ESP32 takılı değilken kartın bazı GND parçaları birbirinden
  ayrı görünür; bu normaldir.
- ESP32 ve montaj delikleri 2 katlı kartla aynı yerde olduğu için kasa dosyaları
  (`mechanical/stl/*_inmp441.stl`) aynen kullanılır.
- Tek yüzlü kartta toprak düzlemi olmadığı için SD hatları uzun ve BCLK hattına yakın gidiyor. Gürültü
  veya bozuk kanal görülürse önce lehimleri ve köprüleri kontrol edin; sorun sürerse D4_FS_HZ'i
  düşürmek (BCLK yavaşlar) ilk denenecek şeydir.
