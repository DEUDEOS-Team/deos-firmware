# brake_can_test

STM32H563ZI (NUCLEO-H563ZI) üzerinde çalışan, CAN üzerinden frenleme yüzdesi alan
masa testi uygulaması. Lineer aktüatörü aldığı yüzdeye göre sürer, strok ve
arızaları CAN'e bildirir. Araçta kullanılmaz.

## Derleme ve yükleme

```bash
# Normal (harici CAN adaptörü)
west build -b nucleo_h563zi apps/brake_can_test -d build/brake_can_test --pristine

# Loopback (kart içinden komut gönder, adaptör gerekmez)
west build -b nucleo_h563zi apps/brake_can_test -d build/brake_can_test_loopback \
    --pristine -- -DCONFIG_BRAKE_CAN_LOOPBACK=y

west flash -d build/brake_can_test
```

Derlemeden sonra `zephyr.dts` içinde FDCAN1'in PB8/PB9'da ve `i2c1`'in
`disabled` olduğu görülebilir.

## Test sırası

1. **Birim testleri** (donanım gerekmez):

   ```bash
   west twister -T apps/brake_can_test/tests -p native_sim
   ```

2. **24V kapalı, loopback**: loopback yapısını yükleyin, seri konsolda
   `1` normal %30, `2` normal %70, `3` acil %80, `r` reset, `x` göndermeyi kes.
   Hedef ve motor yönü CSV satırlarından izlenir.

3. **24V kapalı, gerçek CAN**: normal yapıyı yükleyin, `tools/brake_can_test.py`
   ile S1'e (PING/PONG) bakın.

   ```bash
   python3 tools/brake_can_test.py --interface socketcan --channel can0 --scenario S1
   ```

4. **24V açık, motor**: aktüatörü boşta sabitleyin, senaryoları S2–S9 için
   çalıştırın. Betik her senaryodan önce Enter bekler ve çıkışta 1 s boyunca
   RESET + %0 gönderir (aktüatörü geri çeker):

   ```bash
   python3 tools/brake_can_test.py --scenario S2
   python3 tools/brake_can_test.py --scenario S3
   ...
   python3 tools/brake_can_test.py --scenario S9
   ```

## Güvenlik

- Aktüatör boşta ve mekanik olarak sabitlenmiş olmalıdır.
- 24V hattında 3,15 A–4 A hızlı atan sigorta ve elle kesme anahtarı bulunmalıdır.
- **J2 klemensi**: güncel PDF'e göre pin 1 = +24V, pin 2 = GND. Eski kılavuzda
  tersi yazıyor; ters bağlantı koruması yoktur, multimetreyle ölçülmelidir.
- CAN hattında en az iki düğüm ve iki uçta 120 Ω olmalıdır. Enerji kapalıyken
  CAN-H ile CAN-L arası yaklaşık 60 Ω ölçülür.

## Neyi nereden değiştiririm

| Ayar | Dosya | Sabit |
|---|---|---|
| Konum kalibrasyonu (ham 212=%0, 2310=%100) | `include/brake_can.h` | `kRawAtZeroPercent`, `kRawAtHundredPercent` |
| Geçerli ADC aralığı | `include/brake_can.h` | `kAdcMinRaw`, `kAdcMaxRaw` |
| Temas noktası strok yüzdesi | `include/brake_can.h` | `kContactStrokePct` |
| CAN kaybında fren yüzdesi | `include/brake_can.h` | `kCanLossBrakePct` |
| CAN zaman aşımı | `include/brake_can.h` | `kCanTimeoutMs` |
| Hedef toleransı (±%) | `include/brake_can.h` | `kPositionTolerancePct` |
| Yeniden sürme eşiği (%) | `include/brake_can.h` | `kRestartDistancePct` |
| Sıkışma zamanı ve ham ilerleme | `include/brake_can.h` | `kStallTimeoutMs`, `kStallMinRawProgress` |
| Hareket zaman aşımı | `include/brake_can.h` | `kMoveTimeoutMs` |
| Yön değiştirme beklemesi | `include/brake_can.h` | `kDirectionRestMs`, `kEmergencyDirectionRestMs` |
| Kontrol ve rapor periyodu | `include/brake_can.h` | `kControlPeriodMs`, `kStatusPeriodMs` |
| CAN kimlikleri (verbatim) | `include/brake_can.h` | `BRAKE_CAN_CMD_ID`, `BRAKE_CAN_STATUS_ID`, `BRAKE_CAN_PING_ID`, `BRAKE_CAN_PONG_ID` |
| Komut bayrakları ve kodları | `include/brake_can.h` | `BRAKE_CMD_*`, `BRAKE_FLAG_*` |
