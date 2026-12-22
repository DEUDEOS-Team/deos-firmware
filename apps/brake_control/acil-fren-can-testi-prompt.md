# Görev: Acil fren CAN masa testi (STM32H563ZI, Zephyr 3.7.3)

Fren kartı için CAN üzerinden test edilen yeni bir Zephyr uygulaması yaz. Kart CAN'den frenleme yüzdesi alacak, lineer aktüatörü o konuma götürecek, konumunu ve arızalarını CAN'den bildirecek. Bu bir masa testi yazılımıdır, araçta kullanılmayacak.

Koda başlamadan önce `brake_control/` ve `gas_control/` klasörlerini oku. Bu belgeyle çelişen bir şey bulursan dur ve bana sor.

## 1. Kapsam

- Yeni uygulama klasörü: `applications/brake_can_test/`. `brake_control`, `gas_control` ve `headlight_control` içinde hiçbir dosyayı değiştirme.
- Teslim edilecekler: Zephyr uygulaması, birim testleri, Python test betiği, kısa bir `README.md`.
- Kapsam dışı: araç hızı, gazla eşgüdüm, PWM, PID, CAN-FD.
- Karta yükleme (`west flash`) yapma. Motor bağlı olabilir, yüklemeyi ben yaparım.

## 2. Donanım

| Sinyal | Pin | Not |
|---|---|---|
| IN1 | PA9 | GPIO çıkışı, 1 = ileri (freni çek, konum artar) |
| IN2 | PA8 | GPIO çıkışı, 1 = geri (freni bırak, konum azalır) |
| Konum potu | PB1 | ADC1 kanal 5, 12 bit, ayarları `brake_control/app.overlay` içinden al |
| CAN TX / RX | PB9 / PB8 | FDCAN1, `fdcan1_tx_pb9` ve `fdcan1_rx_pb8` |

- Motor sürücüsü TB67H450FNG. (0,0) serbest, (1,0) ileri, (0,1) geri. (1,1) bu uygulamada kullanılmaz.
- Kart varsayılanında FDCAN1, PD0/PD1 pinlerindedir. Overlay ile PB8/PB9'a taşı. **PB8/PB9 varsayılan olarak `i2c1`'e bağlı, `i2c1`'i `disabled` yap.**
- CAN alıcı-vericisi MCP2562 (FD olmayan sürüm). **Klasik CAN, 500 kbit/s, 29 bit ID kullan.** FD çerçevesi gönderme.
- Konum kalibrasyonu: ham 212 = %0, ham 2310 = %100. Sabitleri tek yerde tut.

## 3. CAN mesajları

ID yerleşimi: `Priority[28:26] | Class[25:22] | Service[21:16] | Dest[15:8] | Src[7:0]`. Kodlama için `gas_control/src/proto/deos_codec.c` dosyasını kopyalamadan, CMake ile oradan derle.

Adresler: ana kart 0x03, fren 0x12, yayın 0x00.

> Fren için Class = 0x2 ve Service = 0x03 **geçici** değerlerdir. DEOS ICD v0.2'de fren için tanımlı değer varsa onu kullanacağız. Bu iki sabiti ve komut kodlarını tek başlık dosyasında topla, yanına "ICD ile doğrula" notu yaz.

**Fren komutu:** ID `0x00831203`, ana kart → fren, DLC 5, her 50 ms

| Bayt | Alan |
|---|---|
| 0 | Komut = 0x01 |
| 1 | Bayraklar: bit0 = ACİL, bit1 = RESET, diğerleri 0 |
| 2–3 | Frenleme yüzdesi, uint16 little-endian, 0,01 % (0–10000) |
| 4 | Sayaç, her mesajda 1 artar, 255'ten sonra 0 |

**Fren durumu:** ID `0x0C830012`, fren → yayın, DLC 8, her 50 ms

| Bayt | Alan |
|---|---|
| 0 | 0x81 |
| 1 | Durum: 0 BEKLEME, 1 NORMAL, 2 ACİL, 3 CAN_KAYIP, 4 ARIZA |
| 2–3 | Ölçülen strok, uint16 LE, 0,01 % |
| 4–5 | Hedef strok, uint16 LE, 0,01 % |
| 6 | Arıza bitleri: bit0 sensör, bit1 sıkışma, bit2 hareket zaman aşımı, bit3 CAN kaybı, bit4 geçersiz mesaj, bit5 GPIO hatası |
| 7 | Kabul edilen son komutun sayacı |

**PING/PONG:** `gas_control` ile aynı sabitleri kullan. Fren (0x12) kendisine gelen PING'e PONG ile cevap verir.

**Geçersiz komut:** DLC 5 değilse, yüzde 10000'den büyükse, bilinmeyen bayrak varsa, ACİL ile RESET birlikteyse, ACİL ile yüzde 0 geldiyse veya RESET ile yüzde 0'dan farklıysa. Geçersiz komut uygulanmaz ve bit4'ü yakar. Sayacı son kabul edilenle aynı olan komut da uygulanmaz, ama bit4'ü yakmaz. **İkisi de CAN zaman aşımını sıfırlamaz.** Bit4, sonraki geçerli komutta söner.

## 4. Davranış

1. **Açılış:** İki motor çıkışı 0. Geçerli bir komut gelene kadar motor hareket etmez.
2. **Yüzde → strok:** `kContactStrokePct` sabiti kullan, varsayılan 0. Yüzde 0 ise strok 0, değilse `strok = temas + yüzde × (100 − temas) / 100`. Varsayılanla %40 frenleme = %40 strok olur. Balatanın temas noktası ölçülünce sabit değişecek.
3. **Normal komut:** Motor hedef stroka gider, ±%2 içinde durur. Durduktan sonra konum hedeften %4'ten fazla uzaklaşmadıkça yeniden sürmez. Hedefi aşarsa sürekli ileri geri yapmasın.
4. **Acil komut:** ACİL bayrağı geldiği anda uygulanır ve kilitlenir.
   - Kilitliyken normal komutlar CAN zaman aşımını sıfırlar ama hedefi değiştirmez.
   - Yeni acil komut hedefi yalnızca yükseltebilir, düşüremez.
   - Acil hedef o anki stroktan düşükse aktüatör geri çekilmez, bulunduğu konumu tutar.
   - Acilden yalnızca geçerli bir RESET çıkarır. RESET sonrası hedef %0 olur.
5. **Yön değiştirme:** Önce (0,0). Normalde 500 ms, acilde 100 ms beklenir. İkisi de ayarlanabilir sabit olsun.
6. **CAN kaybı:** En az bir geçerli komut alındıktan sonra 200 ms geçerli komut gelmezse durum CAN_KAYIP olur ve strok en az `kCanLossBrakePct` değerine (varsayılan %50) çıkarılır. Strok zaten yüksekse geri çekilmez. Acil kilitliyse durum ACİL kalır, hedef değişmez, yalnızca bit3 yanar. Mesajlar geri gelince normal komut yeniden uygulanır, bit3 söner.
7. **Sıkışma:** Sürüş sırasında 400 ms boyunca konum 8 ham birimden az ilerlerse motor (0,0) yapılır, bit1 yanar. Yeni bir hedef veya RESET gelene kadar tekrar denenmez. Durum değişmez, aktüatör geri çekilmez.
8. **Hareket zaman aşımı:** Tek hareket 6000 ms'yi geçerse motor (0,0), durum ARIZA, bit2.
9. **Sensör hatası:** ADC okuması hata verirse veya ham değer 150–2370 dışına çıkarsa motor (0,0), durum ARIZA, bit0. ADC hareket sırasında da sürekli okunur.
10. **GPIO yazma hatası:** İki çıkışı da 0 yapmayı dene, durum ARIZA, bit5.
11. **ARIZA'dan çıkış:** Yalnızca sebep ortadan kalkmışken gelen RESET ile.

Öncelik: ARIZA > ACİL > CAN_KAYIP > NORMAL.

## 5. Yazılım yapısı

- `brake_logic.c/.h`: bütün karar mantığı. Zephyr'e ve donanıma bağımlı olmasın. Girdisi: zaman, ham ADC, gelen komut. Çıktısı: motor yönü, durum, arızalar. Zamanı parametre olarak alsın ki testte sahte zaman verilebilsin.
- `main.cpp`: 10 ms periyotlu kontrol döngüsü, CAN alma ve gönderme. Motor çıkışlarını yalnızca kontrol döngüsü yazsın. Dinamik bellek yok.
- Donanım tanımları `brake_control` içindeki gibi devicetree üzerinden gelsin.
- CAN filtresi: `id = 0x12 << 8`, `mask = 0xFF << 8`, `flags = CAN_FILTER_IDE`. `gas_control/src/main.cpp` içindeki filtreyi örnek alma. Orada `mask = CAN_FILTER_IDE` yazıyor, bu ID'nin en düşük bitini maskeler ve kaynağı tek sayı olan düğümleri (0x03 dahil) eler.
- `can_set_mode`, `can_add_rx_filter_msgq`, `can_start` ve `can_send` dönüş değerlerini kontrol et. CAN başlamazsa motor çıkışları 0 kalsın ve konsola hata yazılsın. `can_send` kontrol döngüsünü bloklamasın.
- Seri konsola her 50 ms'de bir CSV satırı: `zaman_ms,durum,hedef_pct,strok_pct,ham_adc,in1,in2,ariza`. Kabul edilen her yeni hedefte ve motorun ilk sürüldüğü anda ayrıca olay satırı yaz. Bu kayıttan tepki süresini ve aktüatör hızını hesaplayacağım.
- `CONFIG_BRAKE_CAN_LOOPBACK` seçeneği (varsayılan kapalı): `CAN_MODE_LOOPBACK` ile çalışır. Klavyeden `1` normal %30, `2` normal %70, `3` acil %80, `r` reset, `x` göndermeyi kes. Seçilen komut kart içinden her 50 ms'de bir gerçek CAN yolu üzerinden gönderilir. Böylece CAN adaptörü olmadan da deneyebilirim.

### 5.1 Kod yazım kuralları (zorunlu)

Bu kodu ben okuyup elle düzenleyeceğim. Kısa ve zekice kod yerine düz ve açık kod yaz. İki çözüm de işi görüyorsa basit olanı seç.

**Sadelik**
- İstenmeyen özellik, "ileride lazım olur" diye ek katman, arayüz veya ayar ekleme.
- Sınıf, kalıtım, şablon (template), lambda ve makroyla üretilen fonksiyon kullanma. Veri için düz `struct`, iş için düz fonksiyon yeterli.
- Dosya sayısını bölüm 5'tekiyle sınırlı tut. Tek yerde kullanılan küçük bir iş için yeni dosya açma.
- Aynı mantığı iki yere yazma. Kullanılmayan kod, yorum satırına alınmış eski kod ve boş taslak fonksiyon bırakma.

**Değişkenler**
- Kontrol durumunun tamamı tek bir `struct brake_state` içinde dursun ve fonksiyonlara parametre olarak verilsin. Dağınık global değişken kullanma.
- Aynı bilgiyi iki değişkende tutma. Birbirine bağlı çok sayıda `bool` yerine tek bir `enum` durum kullan.
- Değişkeni kullanıldığı yere yakın tanımla ve ilk değerini ver. Bir değişkeni iki farklı amaçla kullanma.
- `volatile` değişkenle thread'ler arası veri paylaşma, Zephyr mesaj kuyruğu kullan.

**Adlandırma**
- Adlar İngilizce, yorumlar Türkçe olsun. Değişken ve fonksiyonlar `snake_case`, sabitler `k` ile başlayan `kCanTimeoutMs` biçiminde. Örnek: `kContactStrokePct`, `kCanLossBrakePct`.
- Ad ne tuttuğunu ve birimini söylesin: `target_stroke_pct`, `last_command_ms`, `position_raw`. `tmp`, `val`, `data2`, `flag` gibi adlar ve yaygın olmayan kısaltmalar kullanma.
- `bool` adları soru gibi okunsun: `is_emergency_latched`, `has_valid_command`.
- Aynı kavrama her yerde aynı adı ver. Örneğin bir yerde `stroke`, başka yerde `position` deme. Ham ADC için `raw`, yüzde için `stroke` kullan.

**Fonksiyonlar ve akış**
- Her fonksiyon tek iş yapsın, adı bu işi söylesin. Yaklaşık 40 satırı geçerse anlamlı parçalara böl, ama sırf kısaltmak için de bölme.
- Hata durumunda erken `return` kullan. Üçten fazla iç içe blok yazma, iç içe `?:` kullanma.
- Durum geçişleri tek bir fonksiyonda, okunabilir bir `switch` içinde olsun.
- Kontrol döngüsü yukarıdan aşağı okununca akış anlaşılsın: konumu oku, komutu al, karar ver, motoru sür, durumu bildir.

**Sabitler ve yorumlar**
- Koda gömülü sayı yazma. Süre, eşik ve kalibrasyon değerleri birimiyle adlandırılmış sabit olsun ve tek başlıkta toplansın. Ayar yapacağım yer orasıdır.
- Yorum, kodun ne yaptığını tekrar etmesin, neden öyle yapıldığını söylesin. Her fonksiyonun başına bir iki cümle yeterli. Süslü çerçeveler ve uzun başlık blokları kullanma.

**Teslimden önce**
- Kodu baştan sona bir kez oku, sadeleştirilebilecek yerleri sadeleştir, sonra testleri yeniden çalıştır.
- README'ye "Neyi nereden değiştiririm" tablosu ekle: kalibrasyon, temas noktası, tolerans, zaman aşımları, CAN kimlikleri.
- Bu kurallardan birine uymadıysan nedenini son özetinde yaz.

## 6. Birim testleri

`tests/unit.brake_logic/`, `native_sim`, ztest. Yapıyı `gas_control/tests` ile aynı tut. Bölüm 4'teki her maddeye ve bölüm 3'teki her geçersiz komut durumuna en az bir test yaz. Basit bir aktüatör modeli (sabit hızla değişen ham ADC) ile hedefe varışı da test et.

## 7. Python betiği

`tools/brake_can_test.py`, `python-can` ile. `--interface` ve `--channel` parametre olsun, varsayılan `socketcan` ve `can0`. `--scenario` ile bölüm 8'deki S1–S9'dan biri seçilsin. Komutları 50 ms'de bir gönderir, durum mesajlarını okur, her senaryo için GEÇTİ/KALDI yazar ve CSV kaydeder.

- Motoru hareket ettiren her senaryodan önce kullanıcıdan Enter beklesin.
- Senaryo bitince veya Ctrl+C'de RESET ve %0 komutunu 1 s gönderip çıksın. Bu temizliğin aktüatörü geri çekeceğini ekrana yazsın.

## 8. Test senaryoları

| No | Yapılan | Beklenen |
|---|---|---|
| S1 | Kart açılır, komut gönderilmez, sonra PING atılır | Motor hareket etmez, durum BEKLEME, PONG gelir |
| S2 | Normal %30 | Strok %30 ±2'de durur, durum NORMAL |
| S3 | Normal 0→25→50→75→100→50→0, her basamakta varış beklenir | Her basamak ±2 içinde |
| S4 | **Acil %80, hareketsizken** | Mesajdan sonra en geç 20 ms'de motor sürülür, strok %80 ±2, durum ACİL |
| S5 | **%100'den %0'a bırakırken, strok %60'ın altına inince acil %80** | Yön ~100 ms içinde döner, strok %80 ±2 |
| S6 | Acil %80 kilitliyken: normal %0, acil %60, acil %100, RESET | İlk ikisi hedefi değiştirmez, üçüncüsü %100 yapar, RESET sonrası %0'a döner |
| S7 | Normal %20'deyken gönderme kesilir | ~200 ms sonra CAN_KAYIP, strok %50 ±2. Gönderim dönünce %20'ye geri gelir |
| S8 | Acil %80'deyken gönderme kesilir | ACİL kalır, konum korunur, bit3 yanar |
| S9 | Geçersiz komutlar ve sayacı donmuş komut | Hiçbiri uygulanmaz. 200 ms sonra CAN_KAYIP |
| S10 (elle) | **24V kapalıyken** pot kablosu çıkarılır | ARIZA ve bit0 yanarsa geçti. Boşta kalan giriş geçerli aralıkta kalabilir, böyle olursa not al |

20 ms şartını kartın olay satırlarından doğrula. PC'deki zaman ölçümü bunun için yeterince kesin değildir.

## 9. README'de olsun

- Derleme, yükleme ve senaryo çalıştırma komutları.
- Sıra: önce birim testleri, sonra 24V kapalıyken loopback, sonra 24V kapalıyken gerçek CAN, en son 24V açıkken motor.
- Güvenlik: aktüatör boşta ve sabitlenmiş olsun, 24V hattında 3,15A–4A sigorta ve elle kesme anahtarı bulunsun. **J2 klemensi güncel PDF'e göre pin 1 = +24V, pin 2 = GND. Eski kılavuzda tersi yazıyor, ters bağlantı koruması yok, multimetreyle ölçülsün.**
- CAN hattında en az iki düğüm ve iki uçta 120 Ω olmalı. Enerji kapalıyken CAN-H ile CAN-L arası yaklaşık 60 Ω ölçülür.

## 10. Bitti sayılması için

1. `west build -b nucleo_h563zi` normal ve loopback ayarıyla hatasız derlenir. Derlenen `zephyr.dts` içinde FDCAN1'in PB8/PB9'da ve `i2c1`'in kapalı olduğunu göster.
2. `west twister -T tests -p native_sim` çıktısında bütün testler geçer.
3. Kod, bölüm 5.1 kurallarına göre gözden geçirilmiştir.
4. Sonunda oluşturduğun dosyaları, test çıktısını ve donanımda henüz doğrulanmamış noktaları listele. Çalıştırmadığın bir şeyi çalışmış gibi yazma.
