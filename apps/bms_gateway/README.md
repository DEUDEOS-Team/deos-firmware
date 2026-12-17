# DEOS BMS Gateway (Advanced Node & Protocol Proxy)

DEOS BMS Gateway, DEOS (CAN-FD) iletişim omurgası ile **Daly BMS** donanımları (Classic CAN) arasında çift yönlü iletişim sağlayan, otonom proxy ve protokol çeviricidir. 

Bu uygulamanın ana amacı, donanım düzeyinde kapalı bir protokol kullanan Daly BMS cihazlarını, DEOS omurgası üzerinde standart ve bağımsız birer DEOS Node'u gibi göstermektir. Sistem, her iki batarya donanımını (BMS Main ve BMS Aux) soyutlayarak omurgaya entegre eder.

---

## 🏗 Sistem Mimarisi

BMS Gateway, DEOS Core (omurga kütüphanesi) ile Daly BMS'ler (donanım katmanı) arasında asenkron bir köprü kurar.

```mermaid
graph TD
    subgraph DEOS Backbone [DEOS CAN-FD Backbone]
        N1[Other Nodes]
    end

    subgraph BMS Gateway [BMS Gateway Application]
        GW[Gateway Core - Node 0x30]
        Proxy1[Virtual Node: BMS_MAIN 0x20]
        Proxy2[Virtual Node: BMS_AUX 0x21]
        
        GW --- Proxy1
        GW --- Proxy2
    end

    subgraph Hardware [Physical BMS Units]
        Daly1[Daly BMS Main - ID 0x01]
        Daly2[Daly BMS Aux - ID 0x02]
    end

    N1 <==>|FDCAN1| GW
    Proxy1 -.->|FDCAN2| Daly1
    Proxy2 -.->|FDCAN2| Daly2
```

### Virtual (Local) Node Mekanizması
Gateway, ağa fiziksel olarak tek bir CAN arayüzünden (`fdcan1`) bağlansa da, `deos_register_local_node()` API'sini kullanarak ağda **3 farklı Node** gibi davranır:
- **`0x30` DEOS_NODE_BMS_GATEWAY:** Kendi yönlendirme arayüzü ve iletişim hataları için.
- **`0x20` DEOS_NODE_BMS_MAIN:** Daly Board 1'in doğrudan DEOS'taki yansıması.
- **`0x21` DEOS_NODE_BMS_AUX:** Daly Board 2'nin doğrudan DEOS'taki yansıması.

---

## 🧵 Thread ve Cache Mimarisi

Gateway asenkron bir mimariyle çalışır ve DEOS ağ trafiğini boğmamak için **Cache (Önbellek) Mekanizması** kullanır. Cihaz içindeki akış 3 ana iş parçacığı (thread) ve 1 kesme (ISR) üzerinde yürütülür:

### 1. Daly Polling Thread (`polling_thread_id`)
BMS cihazları kendi kendilerine düzenli veri yollamazlar. Polling Thread, her iki cihaza da 100ms/200ms bekleme süreleriyle döngüsel olarak şu istekleri (`0x1800XXXX`) atar:
- `0x90`: Batarya Genel Durumu (Voltaj, Akım, SOC)
- `0x95`: Hücre Voltajları (Döngüsel frame index ile)
- `0x4D` & `0x4F`: Hücre Balancing Durumları
- `0x98`: Fiziksel Sensör ve Alarm Durumları

### 2. Daly RX ISR ve RX Thread (`gateway_thread_id`)
Classic CAN (`fdcan2`) üzerinden gelen paketler anında bir Message Queue (`daly_can_rx_queue`) içine aktarılır. `daly_rx_thread` bu kuyruğu okuyarak `DalyParser` sınıfı aracılığıyla bit seviyesinde verileri çözer ve Gateway'in dahili RAM önbelleğine (`DeosBmsStatus` struct) yazar.

### 3. DEOS MSG Handler (Cache Freshness)
Ağdaki bir cihaz (örneğin Dashboard veya VCU), `DEOS_NODE_BMS_MAIN` cihazından bilgi istediğinde, Gateway önce önbelleğin tazeliğini (`BMS_CACHE_FRESHNESS_MS`, varsayılan: 500ms) kontrol eder:
- Veri taze ise: Gateway, BMS'i hiç yormadan anında `DEOS_CLASS_RESPONSE` üretir.
- Veri bayat ise: Talebi beklemeye alır (Pending Request), Daly BMS'ten güncel veriyi çeker çekmez DEOS'a yollar.

---

## ⚡ Protokol Çeviri ve Veri Haritalama (Mapping)

Daly'den gelen tescilli 8-byte payload'lar, `ICD_BMS.tex` dökümanına tam uyumlu DEOS struct yapılarına dönüştürülür:

| Daly CAN ID | Daly Verisi | DEOS Komutu | Çeviri Mantığı |
|---|---|---|---|
| `0x90` | Pack Status | `DEOS_CMD_BMS_STATUS` | Voltaj, akım ve SOC 0.1 çarpanından DEOS standart çözünürlüğüne kaydırılır. |
| `0x95` | Cell Volts | `DEOS_CMD_BMS_CELL_VOLTAGE` | Her 3 hücrede bir gelen frame parse edilir, DEOS'a 1'den başlayan endekslerle tek tek 16 frame olarak basılır. |
| `0x4D/4F` | Balancing | `DEOS_CMD_BMS_BALANCING` | Bitmask yapısı çözümlenir, 16 bitlik maske taranıp hangi hücrenin aktif/pasif olduğu listelenir, liste 0x00 ile bitirilir. |
| `0x98` | Alarms | `DEOS_FAULT_RAISE` | Byte0 ve Byte1'deki bitler taranır, DEOS Fault API'sine yönlendirilir. |

---

## 🚨 Gelişmiş Fault (Hata) Yönetimi

BMS Gateway, hem donanımsal iletişim hatlarına hem de batarya paketlerinin güvenliğine dair tam teşekküllü bir **Fault Supervisor** görevi görür. Hatalar (Faults), oluştukları katmana göre farklı Node ID'ler ile fırlatılır.

### Gateway Hataları (Node: `0x30`, Global ICD `0x0500+`)
Eğer Gateway, BMS'lerin birinden fiziksel olarak veri alamazsa (`BMS_TIMEOUT_MS` aşılırsa), doğrudan iletişim koptuğunu ilan eder:
- `DEOS_FAULT_GW_MAIN_COMM_LOST (0x0500)`: Ana batarya ile iletişim kesildi!
- `DEOS_FAULT_GW_AUX_COMM_LOST (0x0501)`: Yedek batarya ile iletişim kesildi!

### Batarya Sensör Hataları (Node: `0x20` / `0x21`, Global ICD `0x0400+`)
Gateway, Daly `0x98` Alarm frame'ini çözdüğünde (Parse) fiziksel bir tehlike sezerse (Örn: Hücre voltajı çok yükselmişse), hatayı *Gateway olarak değil*, tehlikede olan *Batarya olarak* bildirir:
- `DEOS_FAULT_BMS_PACK_OVERVOLTAGE (0x0400)`
- `DEOS_FAULT_BMS_PACK_UNDERVOLTAGE (0x0401)`
- `DEOS_FAULT_BMS_CHARGE_OVERCURRENT (0x0402)`
- `DEOS_FAULT_BMS_DISCHARGE_OVERCURRENT (0x0403)`
- `DEOS_FAULT_BMS_OVERTEMPERATURE (0x0404)`
- `DEOS_FAULT_BMS_UNDERTEMPERATURE (0x0405)`
- `DEOS_FAULT_BMS_INTERNAL_ERROR (0x0407)`

Gateway iletişim veya tehlike durumu düzeldiğinde, otonom olarak `deos_fault_set_inactive()` komutunu göndererek hatayı temizler.

---

## 🔌 Donanım Konfigürasyonu (Pinmux)

Nucleo-H563ZI kartında cihaz ağaç (DeviceTree / `app.overlay`) ayarlamaları şu şekildedir:

1. **`fdcan1` (DEOS Network):** 
   - `PD0` (RX) / `PD1` (TX)
   - 1 Mbps / 5 Mbps (CAN-FD)
2. **`fdcan2` (Daly Classic CAN):**
   - `PB5` (RX) / `PB6` (TX)
   - 250 kbps (Classic CAN) - DALY BMS'nin fabrika ayarındaki baudrate'i ile eşleşmelidir.

> **Uyarı:** CAN-FD hatlarında 120 Ohm sonlandırma dirençleri (Termination resistor) bulunmalıdır. Özellikle PB5 ve PB6 pinlerine bağlayacağınız CAN Transceiver'in 3.3V mantık seviyesini desteklediğinden (veya level shifter kullanıldığından) emin olun.

---

## 🚀 Derleme ve Yükleme

Zephyr build sistemini kullanarak firmware'i derlemek için:

```bash
# Zephyr ortamını aktif edin
source ~/zephyrproject/.venv/bin/activate

# BMS Gateway uygulamasını H563ZI için derleyin
west build -p -b nucleo_h563zi apps/bms_gateway
```

PyOCD, STM32CubeProgrammer veya OpenOCD kullanarak cihaza yazın:
```bash
west flash
```

---

## 🛠 Sorun Giderme (Troubleshooting)

- **`[err] can_stm32fd: CAN pinctrl setup failed (-2)`:** 
  Bu hata, `app.overlay` dosyasında `fdcan2` için pin atamalarının (PB5/PB6) hatalı yapılandırıldığı veya Zephyr Pinctrl nodunun devre dışı olduğu durumlarda oluşur. DeviceTree pinmux ayarlarını kontrol edin.
- **Log'larda sürekli `BMS Board X Comm Lost` uyarısı:** 
  - BMS kapalı olabilir.
  - CAN_H ve CAN_L kabloları ters bağlanmış olabilir.
  - İki CAN hattı arasındaki baudrate (hız) eşleşmiyor olabilir.
  - Ortak GND (Toprak) bağlanmamış olabilir.
- **Tüm değerler 0 (sıfır) dönüyor:** 
  Daly BMS, uyku moduna (sleep mode) geçmiş olabilir. Daly BMS'i uyandırmak için UART veya BLE modülü tetiklenmeli veya sistem üzerinden bir wake-up paketi yollanmalıdır.


//ceren




# DEOS BMS Gateway (Advanced Node & Protocol Proxy)

DEOS BMS Gateway, DEOS (CAN-FD) iletişim omurgası ile **Daly BMS** donanımları (Classic CAN) arasında çift yönlü iletişim sağlayan, otonom proxy ve protokol çeviricidir.

Bu uygulamanın ana amacı, donanım düzeyinde kapalı bir protokol kullanan Daly BMS cihazlarını, DEOS omurgası üzerinde standart ve bağımsız birer DEOS Node'u gibi göstermektir. Sistem, her iki batarya donanımını (BMS Main ve BMS Aux) soyutlayarak omurgaya entegre eder.

Referans doküman: `docs/icd/ICD_BMS.tex` (**DOC-ICD-NODE-BMS-012**)

---

## 🏗 Sistem Mimarisi

BMS Gateway, DEOS Core (omurga kütüphanesi) ile Daly BMS'ler (donanım katmanı) arasında asenkron bir köprü kurar. Ağda yalnızca `main_node` (`0x03`) ile CAN-FD üzerinden konuşur. Yer istasyonu, Textual veya ROS tarafından gelen istekler gateway'e `main_node` üzerinden yönlendirilerek ulaşır.

```mermaid
graph TD
    subgraph DEOS Backbone [DEOS CAN-FD Backbone]
        N1[main_node 0x03 / Other Nodes]
    end

    subgraph BMS Gateway [BMS Gateway Application]
        GW[Gateway Core - Node 0x30]
        Proxy1[Virtual Node: BMS_MAIN 0x20]
        Proxy2[Virtual Node: BMS_AUX 0x21]

        GW --- Proxy1
        GW --- Proxy2
    end

    subgraph Hardware [Physical BMS Units]
        Daly1[Daly BMS Main - Board 0x02 - 20S5P]
        Daly2[Daly BMS Aux - Board 0x01 - 7S4P]
    end

    N1 <==>|FDCAN1 - 500k / 2M| GW
    Proxy1 -.->|FDCAN2 - 250k| Daly1
    Proxy2 -.->|FDCAN2 - 250k| Daly2
```

### Virtual (Local) Node Mekanizması
Gateway ağa fiziksel olarak tek bir CAN arayüzünden (`fdcan1`) bağlansa da, `deos_register_local_node()` API'sini kullanarak ağda **3 farklı Node** gibi davranır:
- **`0x30` DEOS_NODE_BMS_GATEWAY:** Kendi yönlendirme arayüzü ve iletişim hataları için. Yalnızca SYSTEM ve DIAGNOSTIC servislerini destekler.
- **`0x20` DEOS_NODE_BMS_MAIN:** Ana bataryanın (20S5P) Daly kartının DEOS'taki doğrudan yansıması.
- **`0x21` DEOS_NODE_BMS_AUX:** Yardımcı bataryanın (7S4P) Daly kartının DEOS'taki doğrudan yansıması.  // bunların kontrol edilmesi gerekiyor test aşamasında

BMS servisi (`0x04`) yalnızca `BMS_MAIN` ve `BMS_AUX` üzerindedir. Bir bataryanın verisi gateway üzerinden taşınsa bile mesajın `Source` alanı ilgili bataryanın kimliğidir (`0x20` / `0x21`). Bu, `deos_send_from_node()` ile sağlanır.

---

## 🚦 Açılış Sırası (Boot Sequence)

`main.cpp` içindeki başlatma sırası `apps/common/NEW_NODE_GUIDE.md` tarafından zorunlu tutulur. Sıra bozulursa CAN filtreleri veya handler'lar eksik kalır.

1. **`deos_init()`:** Birincil kimlik `0x30`, `router_enabled = false`, `hosted_nodes_enabled = true`.
2. **`deos_register_local_node(0x20 / 0x21)`:** Sanal node'lar **CAN başlatılmadan önce** kaydedilir. CAN donanım RX filtreleri bu listeye göre kurulur. Aksi halde `0x20`/`0x21`'e gelen mesajlar hiç içeri alınmaz.
3. **`deos_set_node_info_for_node()`:** Üç node için `GET_NODE_INFO` bilgisi ve servis bitmask'i.
4. **`deos_vehicle_configure_all_endpoint_state_sources()`:** Durum değiştirme yetki listesi ortak araç ayarından (`safety_config.h`) gelir.
5. **`run_bms_gateway()`:** DEOS handler kayıtları ve Daly CAN hattının (`fdcan2`) açılması. Handler'lar `deos_start()`'tan önce kayıtlı olmalıdır.
6. **`deos_can_transport_init()`:** DEOS CAN-FD hattı (`fdcan1`) açılır.
7. **`deos_start()`:** Abonelik zamanlayıcısı başlar.
8. **Gateway `INIT -> STANDBY`:** Tek seferlik boot heartbeat'i gönderilir.

---

## 🔄 Durum Makinesi (State Machine)

DEOS Core hiçbir node'u kendiliğinden `STANDBY`'a geçirmez. Her node kendi öz testini bitirince "hazırım" der. `main_node` (`NodeSupervisor`), `BMS_MAIN` ve `BMS_AUX` node'larını **kritik node** olarak izler: ikisi de `STANDBY`'da olmadan araç `READY` durumuna alınamaz.

- **Gateway (`0x30`):** Açılış tamamlanınca `INIT -> STANDBY`.
- **BMS node'ları (`0x20` / `0x21`):** İlgili Daly kartından **ilk veri geldiğinde** (`markRx()`) `INIT -> STANDBY` geçer ve heartbeat gönderir. Daly hiç cevap vermezse node `INIT`'te kalır ve aracın arm edilmesine izin vermez.
- **Bağlantı kaybı:** Daha önce veri gelmiş bir Daly'den `BMS_TIMEOUT_MS` (3 s) boyunca veri gelmezse ilgili BMS node'u **CRITICAL** `DEOS_FAULT_COMMUNICATION_TIMEOUT` yükseltir ve `FAULT` durumuna geçer. `main_node` bunu görünce tüm aracı `FAULT`'a alır.
- **Toparlanma:** Bağlantı geri geldiğinde fault `INACTIVE` olur, ancak node `FAULT`'ta kalır. `STANDBY`'a dönmek için operatörün `SET_STATE(STANDBY)` göndermesi gerekir (latched davranış).

Heartbeat'i uygulama göndermez. `main_node` `SUBSCRIBE(HEARTBEAT)` açar ve DEOS Core node'un güncel durumunu periyodik olarak kendisi yayınlar.

> **Not:** Yazılım, iletişim ve batarya arızaları her zaman `FAULT`'a götürür. `SAFE` yalnızca operatör ve fiziksel E-STOP içindir.

---

## 🧵 Thread ve Cache Mimarisi

Gateway asenkron bir mimariyle çalışır ve DEOS ağ trafiğini boğmamak için **Cache (Önbellek) Mekanizması** kullanır. Cihaz içindeki akış 3 uygulama thread'i, 1 kesme (ISR) ve DEOS Core bağlamı üzerinde yürütülür:

### 1. Daly Polling Thread (`polling_thread_id`, öncelik 6)
BMS cihazları kendi kendilerine düzenli veri yollamaz. Polling Thread, her iki cihaza da sırayla şu istekleri (`0x18XXYY40`) atar:
- `0x90`: Batarya Genel Durumu (Voltaj, Akım, SOC)
- `0x95`: Hücre Voltajları (her frame'de 3 hücre, döngüsel frame index ile)
- `0x4D` & `0x4F`: Hücre Balancing Durumları
- `0x98`: Fiziksel Sensör ve Alarm Durumları

İstekler arasında 100 ms, her bataryanın sonunda 200 ms beklenir; bir tam tur yaklaşık 1.2 s sürer. Aynı thread her turda iletişim zaman aşımını da kontrol eder (`checkCommStatus()`).

### 2. Daly RX ISR ve RX Thread (`gateway_thread_id`, öncelik 5)
Classic CAN (`fdcan2`) üzerinden gelen paketler ISR içinde hiç işlenmeden anında bir Message Queue (`daly_can_rx_queue`, 32 yuva) içine aktarılır. `daly_rx_thread` bu kuyruğu okuyarak `DalyParser` sınıfı aracılığıyla verileri çözer ve Gateway'in dahili RAM önbelleğine (`DeosBmsStatus` struct) yazar.

### 3. List Sender Thread (`list_sender_thread_id`, öncelik 7)
Hücre voltajı ve balancing gibi **liste tipi** cevaplar handler içinde gönderilmez. Handler yalnızca `list_job_queue` (8 yuva) kuyruğuna bir iş bırakır ve beklemeden döner. Bu thread işleri sırayla alır ve liste elemanlarını ICD'deki **nominal 100 ms** aralıkla gönderir. Bu sayede:
- DEOS mesaj dağıtımı ve abonelik zamanlayıcısı bekletilmez (handler'larda `k_msleep` **kullanılmaz**),
- CAN TX kuyruğu (16 yuva) taşmaz.

### 4. DEOS MSG Handler (Cache Freshness)
Ağdaki bir cihaz (örneğin Dashboard veya VCU), `DEOS_NODE_BMS_MAIN` cihazından bilgi istediğinde, Gateway önce önbelleğin tazeliğini (`BMS_CACHE_FRESHNESS_MS`, varsayılan: 1000 ms) kontrol eder:
- **Veri taze ise:** Gateway, BMS'i hiç yormadan anında `DEOS_CLASS_RESPONSE` üretir (liste cevapları için iş kuyruğa bırakılır).
- **Veri bayat ise:** Talebi beklemeye alır (Pending Request), Daly BMS'ten güncel veriyi çeker çekmez DEOS'a yollar.

---

## ⚡ Protokol Çeviri ve Veri Haritalama (Mapping)

Daly'den gelen tescilli 8-byte payload'lar, `ICD_BMS.tex` dökümanına tam uyumlu DEOS struct yapılarına dönüştürülür:

| Daly CAN ID | Daly Verisi | DEOS Komutu | Çeviri Mantığı |
|---|---|---|---|
| `0x90` | Pack Status | `DEOS_CMD_BMS_STATUS` | Voltaj (0.1 V → 0.01 V) ve SOC (0.1 % → 0.01 %) `×10` ile ölçeklenir. Akım `30000` ofseti çıkarılarak işaretli 0.1 A'ya çevrilir. |
| `0x95` | Cell Volts | `DEOS_CMD_BMS_CELL_VOLTAGE` | Her frame'deki 3 hücre önbelleğe yazılır. Paketin hücre sayısını aşan hücreler (örn. 7S'de 8. ve 9.) yok sayılır. Min/max hücre voltajı her güncellemede tüm hücrelerden yeniden hesaplanır. DEOS'a 1'den başlayan endekslerle tek tek, 100 ms arayla basılır; liste `(0x00, 0x0000)` ile biter. |
| `0x4D/4F` | Balancing | `DEOS_CMD_BMS_BALANCING` | Bitmask yapısı çözümlenir, her hücrenin aktif/pasif durumu tek tek, 100 ms arayla listelenir; liste `(0x00, 0x00)` ile biter. |
| `0x98` | Alarms | `DEOS_FAULT_RAISE` | Byte0 ve Byte1'deki bitler taranır, DEOS Fault API'sine yönlendirilir. |

Hücre sayıları `config.h` içinde tanımlıdır ve `STATUS` mesajındaki `cell_count` alanında bildirilir:
- **BMS_MAIN:** 20 hücre (20S5P)
- **BMS_AUX:** 7 hücre (7S4P)

PING/PONG, `GET_STATE`, `SET_STATE`, `GET_NODE_INFO`, `SUBSCRIBE`, `GET_FAULTS` ve `CLEAR_FAULTS` mesajları DEOS Core tarafından her node için ayrı ayrı ve otomatik olarak cevaplanır.

---

## 🚨 Gelişmiş Fault (Hata) Yönetimi

BMS Gateway, hem donanımsal iletişim hatlarına hem de batarya paketlerinin güvenliğine dair tam teşekküllü bir **Fault Supervisor** görevi görür. Hatalar (Faults), oluştukları katmana göre farklı Node ID'ler ile fırlatılır.

### Gateway Hataları (Node: `0x30`, Global ICD `0x0500+`)
Gateway, BMS'lerin birinden fiziksel olarak veri alamazsa (`BMS_TIMEOUT_MS` aşılırsa) iletişimin koptuğunu ilan eder (ERROR seviyesi):
- `DEOS_FAULT_GW_MAIN_COMM_LOST (0x0500)`: Ana batarya ile iletişim kesildi!
- `DEOS_FAULT_GW_AUX_COMM_LOST (0x0501)`: Yedek batarya ile iletişim kesildi!

### Batarya İletişim Kaybı (Node: `0x20` / `0x21`, Global ICD `0x0004`)
Daha önce veri gelmiş bir bataryanın verisi kesilirse, o bataryanın verisine artık güvenilemez. Hata *Gateway olarak değil*, verisi kesilen *Batarya olarak* bildirilir:
- `DEOS_FAULT_COMMUNICATION_TIMEOUT (0x0004)` — **CRITICAL** → ilgili BMS node'u `FAULT`'a geçer, `main_node` aracı durdurur.

### Batarya Sensör Hataları (Node: `0x20` / `0x21`, Global ICD `0x0400+`)
Gateway, Daly `0x98` Alarm frame'ini çözdüğünde fiziksel bir tehlike sezerse (örn: hücre voltajı çok yükselmişse), hatayı *Gateway olarak değil*, tehlikede olan *Batarya olarak* bildirir:
- `DEOS_FAULT_BMS_PACK_OVERVOLTAGE (0x0400)` — CRITICAL
- `DEOS_FAULT_BMS_PACK_UNDERVOLTAGE (0x0401)` — CRITICAL
- `DEOS_FAULT_BMS_CHARGE_OVERCURRENT (0x0402)` — CRITICAL
- `DEOS_FAULT_BMS_DISCHARGE_OVERCURRENT (0x0403)` — CRITICAL
- `DEOS_FAULT_BMS_OVERTEMPERATURE (0x0404)` — CRITICAL
- `DEOS_FAULT_BMS_UNDERTEMPERATURE (0x0405)` — CRITICAL
- `DEOS_FAULT_BMS_INTERNAL_ERROR (0x0407)` — ERROR

İletişim veya tehlike durumu düzeldiğinde Gateway otonom olarak `deos_fault_set_inactive_for_node()` ile hatayı pasife çeker. Ancak CRITICAL bir fault sonrası node `FAULT`'ta kalır; operatör `SET_STATE(STANDBY)` gönderene kadar araç yeniden arm edilemez.

---

## 🔌 Donanım Konfigürasyonu (Pinmux)

Nucleo-H563ZI kartında cihaz ağacı (DeviceTree) ayarları `app.overlay` (hat hızları, alias'lar, `zephyr,can-primary`) ve `boards/nucleo_h563zi.overlay` (pin atamaları) dosyalarına bölünmüştür. `CMakeLists.txt` içindeki `DTC_OVERLAY_FILE` satırı ikisini birlikte okur.

1. **`fdcan1` (DEOS Network):**
   - `PD0` (RX) / `PD1` (TX)
   - 500 kbps / 2 Mbps (CAN-FD) — `main_node` ve diğer tüm DEOS node'larıyla aynı olmalıdır.
   - `zephyr,can-primary` ve `deos-can` alias'ı.
2. **`fdcan2` (Daly Classic CAN):**
   - `PB5` (RX) / `PB6` (TX)
   - 250 kbps (Classic CAN) — DALY BMS'nin fabrika ayarındaki baudrate'i ile eşleşmelidir.
   - `daly-can` alias'ı.

Daly kart adresleri (`config.h`):
- `DALY_BOARD_MAIN = 0x02` → `BMS_MAIN` (20S5P)
- `DALY_BOARD_AUX = 0x01` → `BMS_AUX` (7S4P)
- `DALY_HOST_ADDRESS = 0x40` → Gateway'in Daly hattındaki adresi

> **Uyarı:** İki Daly kartının adresi **farklı** olmalı ve yukarıdaki eşleşmeyle uyuşmalıdır. Daly kartları fabrikadan genellikle aynı adresle gelir; adresler Daly'nin konfigürasyon yazılımından doğrulanmalıdır. Adresler ters ise ana bataryanın verisi `BMS_AUX` adına gider.

> **Uyarı:** CAN-FD hatlarında 120 Ohm sonlandırma dirençleri (Termination resistor) yalnızca hattın **iki ucunda** bulunmalıdır. Özellikle PB5 ve PB6 pinlerine bağlayacağınız CAN Transceiver'ın 3.3V mantık seviyesini desteklediğinden (veya level shifter kullanıldığından) emin olun.

---

## ⚙️ Ayarlar (`config.h`)

| Sabit | Değer | Açıklama |
|---|---|---|
| `DALY_MAIN_CELL_COUNT` | `20` | Ana batarya seri hücre sayısı |
| `DALY_AUX_CELL_COUNT` | `7` | Yardımcı batarya seri hücre sayısı |
| `BMS_TIMEOUT_MS` | `3000` | Bu süre veri gelmezse bağlantı kopmuş sayılır |
| `BMS_CACHE_FRESHNESS_MS` | `1000` | `GET_STATUS` için önbelleğin taze sayıldığı süre |
| `BMS_LIST_ITEM_PERIOD_MS` | `100` | Liste elemanları arasındaki süre (ICD) |

---

## 🚀 Derleme ve Yükleme

Zephyr build sistemini kullanarak firmware'i derlemek için:

```bash
# Zephyr ortamını aktif edin
source ~/zephyrproject/.venv/bin/activate

# BMS Gateway uygulamasını H563ZI için derleyin
west build -b nucleo_h563zi apps/bms_gateway -d build/bms_gateway --pristine
```

PyOCD, STM32CubeProgrammer veya OpenOCD kullanarak cihaza yazın:
```bash
west flash -d build/bms_gateway
```

---

## 📋 Bilinen Eksikler / Yapılacaklar

- [ ] `DEOS_CMD_BMS_GET_TEMPERATURES` listesi henüz yazılmadı; `STATUS` içindeki `bms_temperature` alanı şu an hep `0`.
- [ ] Daly kart adreslerinin (`0x01` / `0x02`) hangi bataryaya ait olduğu donanım üzerinde doğrulanmalı.
- [ ] `0x4D` / `0x4F` (balancing) ve `0x98` (alarm) bit yerleşimleri Daly dokümanıyla karşılaştırılmalı ve gerçek BMS ile test edilmeli.
- [ ] `DeosBmsStatus` önbelleğine `daly_rx_thread` yazıyor, `list_sender_thread` ve handler'lar okuyor; arada kilit (mutex) yok.
- [ ] `GET_STATUS` sırasında önbellek bayatsa handler içinden `can_send` çağrılıyor (en fazla 100 ms bekleyebilir).
- [ ] Donanım üzerinde uçtan uca test yapılmadı (`main_node` ile `READY` arm, Daly kablosu çekilince `FAULT`).

---

## 🛠 Sorun Giderme (Troubleshooting)

- **`[err] can_stm32fd: CAN pinctrl setup failed (-2)`:**
  Bu hata, `fdcan2` için pin atamalarının (PB5/PB6) hatalı yapılandırıldığı veya overlay dosyalarının derlemeye dahil edilmediği durumlarda oluşur. `CMakeLists.txt` içindeki `DTC_OVERLAY_FILE` satırının hem `app.overlay`'i hem de `boards/${BOARD}.overlay`'i içerdiğini kontrol edin.
- **Derlemede `__device_dts_ord_DT_N_ALIAS_..._ORD` hatası:**
  `app.overlay` derlemeye dahil edilmemiş demektir (yukarıdaki maddeyle aynı sebep).
- **Log'larda sürekli `BMS Board X Comm Lost` uyarısı:**
  - BMS kapalı olabilir.
  - CAN_H ve CAN_L kabloları ters bağlanmış olabilir.
  - İki CAN hattı arasındaki baudrate (hız) eşleşmiyor olabilir (Daly: 250k).
  - Ortak GND (Toprak) bağlanmamış olabilir.
  - Daly kart adresi `config.h` ile uyuşmuyor olabilir.
- **`BMS_MAIN` / `BMS_AUX` hiç `STANDBY`'a geçmiyor:**
  Daly'den hiç veri gelmiyor demektir; yukarıdaki maddeleri kontrol edin.
- **Tüm değerler 0 (sıfır) dönüyor:**
  Daly BMS, uyku moduna (sleep mode) geçmiş olabilir. Daly BMS'i uyandırmak için UART veya BLE modülü tetiklenmeli veya sistem üzerinden bir wake-up paketi yollanmalıdır.