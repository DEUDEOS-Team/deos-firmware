# Yeni DEOS CAN-FD Uç Düğüm (ECU) Geliştirme Rehberi

Bu rehber, `apps/steering`, `apps/brake` veya herhangi bir yeni CAN-FD uç düğümü yazılırken **mutlaka uyulması gereken** başlatma sırası, güvenlik, durum makinesi ve protokol kurallarını özetler.

Referans şablonlar:
- C uç düğüm şablonu: `apps/traction/src/main.c`
- Modüler C++17 OOP kalıbı: `apps/main_node/src/`
- Ortak araç güvenlik konfigürasyonu: `apps/common/include/vehicle/safety_config.h`
- Ortak araç aktif düğüm topolojisi: `apps/common/include/vehicle/topology.h`

---

## 1. Proje İskeleti ve Zorunlu Dosyalar

```text
apps/<node_name>/
├── CMakeLists.txt                # app.overlay + boards/${BOARD}.overlay birleştirme + ../common/include
├── prj.conf                      # CONFIG_CAN=y, CONFIG_CAN_FD_MODE=y, CONFIG_WATCHDOG=y, CONFIG_LOG=y ...
├── app.overlay                   # chosen { zephyr,can-primary = &fdcan1; }; bitrate=<500000>; bitrate-data=<2000000>;
├── boards/
│   └── nucleo_h563zi.overlay     # Kart bazlı pinctrl, GPIO, sensör/aktüatör pin atamaları
└── src/
```

- `CMakeLists.txt` içinde mutlaka:
  - `set(DTC_OVERLAY_FILE "${CMAKE_CURRENT_LIST_DIR}/app.overlay" "${CMAKE_CURRENT_LIST_DIR}/boards/${BOARD}.overlay")`
  - `zephyr_include_directories(../common/include)`
  - `zephyr_include_directories(../../lib/deos_core/include)` (ve `deos_protocol`, `deos_transport_can`)
  - C++17 kullanılıyorsa `-fno-threadsafe-statics`
- **Asla `printf()` kullanmayın** — yalnızca Zephyr `<zephyr/logging/log.h>` (`LOG_INF`, `LOG_WRN`, `LOG_ERR`) kullanın.
- Kütüphane header'larını daima sistem yolu ile ekleyin: `<deos/deos.h>`, `<deos/deos_can.h>`, `<deos/deos_state.h>`, `<vehicle/safety_config.h>`, `<vehicle/topology.h>`.

---

## 2. Zorunlu Başlatma Sırası (Boot Sequence)

Sırayı bozmak donanım CAN RX filtresi eksikliğine veya boot-time race condition'lara yol açar:

1. **Donanım & Watchdog hazırlığı:** GPIO, PWM/ADC/sensörler, `STM32 IWDG` (`hwinfo` reset sebebi okunur).
2. **`deos_init(&cfg)`:** `node_id = DEOS_NODE_<ECU>`, `router_enabled = false`, `hosted_nodes_enabled = <true/false>`.
3. **Varsa hosted düğümler:** `deos_register_local_node(...)` — **mutlaka `deos_can_transport_init()` ve `deos_start()` ÖNCESİNDE!** (Aksi halde CAN-FD donanım RX filtresi hosted düğümler için kurulmaz.)
4. **Düğüm kimliği ve üstverisi (`GET_NODE_INFO` — ZORUNLU):** Her birincil ve hosted düğüm için `deos_set_node_info[_for_node](...)` çağrılarak gerçek `hw_type`, firmware sürümü (`major.minor.patch`), `git_hash` ve `supported_services` bitmask'i kaydedilir (varsayılanlara bırakılmamalı; detaylar Bölüm 3.1'de).
5. **Durum makinesi yetki listesi (KRİTİK!):**
   Tek satırda ortak güvenlik konfigürasyonundan beslenin — el ile eksik allowlist yazmayın:
   ```c
   #include <vehicle/safety_config.h>
   #include <vehicle/topology.h>

   /* Tek düğümlü kartlarda: */
   deos_vehicle_configure_endpoint_state_sources(DEOS_NODE_STEERING);
   deos_vehicle_configure_topology();

   /* Çoklu hosted düğümlü kartlarda (örn. bms_gateway): */
   deos_vehicle_configure_all_endpoint_state_sources();
   deos_vehicle_configure_topology();
   ```
   > **Neden kritik?** `MAIN_STM32`, `GROUND_CONTROL` (LoRa) veya `DIAG_TOOL` (USB) allowlist'te unutulursa `SET_STATE(STANDBY)` reddedilir; özellikle düğüm E-STOP sahibiyse kalıcı `SAFE` deadlock'una yol açar. `deos_vehicle_configure_topology()` ise acil `CRITICAL` fault unicast hedef listesini (`DEOS_VEHICLE_ALL_ACTIVE_NODES`) ve otomatik `ERROR`/`CRITICAL` `FAULT_EVENT (0x05)` bildirim hedeflerini (`DEOS_VEHICLE_FAULT_EVENT_TARGETS`) tek kaynaktan core'a yükler.
6. **Durum callback'leri (`deos_state_set_callbacks`):**
   - `on_change`: `SAFE`, `FAULT`, `STANDBY` veya `CALIBRATING` durumuna geçildiğinde **aktüatör/motor/PWM çıkışını ağ paketinden ÖNCE derhal keser** (fail-safe).
   - `on_validate` (opsiyonel): düğüme özel geçiş ön koşulları (ör. kalibrasyon/donanım hazırlığı).
7. **Uygulama handler kayıtları:** `deos_register_handler[_for_node](...)` (ICD'deki `message_class`, `service`, `command` ile birebir eşleşmeli).
8. **CAN-FD taşıyıcı başlatma:** `deos_can_transport_init(can_dev)` + `can_set_state_change_callback()` (Bus-Off izleme).
9. **`deos_start()`** ve donanım **IWDG** başlatma.
10. **Öz-test (self-test) sonrası `INIT -> STANDBY` ve boot heartbeat:**
    - Donanım/sensör öz-testi bitmeden `STANDBY`'ye geçmeyin (`NodeSupervisor` siz `INIT`'teyken `SUBSCRIBE` açmaz ve aracı arm etmez).
    - Hazır olunca:
      ```c
      deos_state_set(DEOS_STATE_STANDBY);
      deos_send_heartbeat(DEOS_STATE_STANDBY);
      ```

---

## 3. Güvenlik, Durum ve Komut Kuralları

- **Aktüatör Kilidi (Drive/Actuation Interlock):**
  - Hareket/güç komutlarını (`DEOS_CLASS_COMMAND`: ör. `SET_TARGET_ANGLE`, `SET_TARGET_SPEED`, `SET_TARGET`) **yalnızca `DEOS_STATE_ACTIVE`** (veya ICD gerektiriyorsa `READY`) durumunda kabul edin.
  - `INIT`, `STANDBY`, `CALIBRATING`, `SAFE`, `FAULT` durumlarında gelen aktüatör komutlarını `DEOS_RESULT_NOT_ALLOWED` ile reddedin ve çıkışı sıfırlayın.
- **Komut Zaman Aşımı (Command Timeout Watchdog):**
  - Aktüatör düğümleri (`steering`, `brake`, `traction`), `ACTIVE` modda belirli süre boyunca (ör. parametre `CMD_TIMEOUT_MS`) yeni kontrol komutu gelmezse çıkışı güvenli pozisyona/sıfıra çekip fault yükseltmelidir.
- **`SAFE` vs `FAULT` Ayrımı:**
  - Yazılım, sensör, aşırı akım, mekanik limit veya haberleşme arızalarında **asla `SAFE` değil**, ilgili global fault ID ile `deos_fault_raise(..., DEOS_FAULT_SEVERITY_CRITICAL)` yükseltin (`deos_core` otomatik olarak yerel `DEOS_STATE_FAULT` geçişini yapar, `DEOS_VEHICLE_ALL_ACTIVE_NODES` içindeki tüm aktif düğümlere doğrudan `PRIO_EMERGENCY` unicast `SET_STATE(FAULT)` gönderir ve `DEOS_VEHICLE_FAULT_EVENT_TARGETS` hedeflerine `DEOS_CMD_DIAG_FAULT_EVENT (0x05)` olayı iter).
  - `DEOS_STATE_SAFE` yalnızca operatör komutları ve **fiziksel E-STOP mantar butonu** içindir.
- **Bu düğüm fiziksel E-STOP mantar butonu taşıyacaksa:**
  1. `apps/common/include/vehicle/safety_config.h` içindeki `DEOS_VEHICLE_ESTOP_OWNERS` listesine bu düğümü ekleyin (ve `apps/main_node/src/AppConfig.hpp` içindeki `kCriticalEcuProfiles[]`'da bulunduğundan emin olun).
  2. Kart overlay'inde `estop` devicetree alias'ını tanımlayın; GPIO okuma hatasında (`< 0`) fail-safe olarak basılı (`true`) döndürün ve `DEOS_FAULT_ESTOP_HARDWARE_FAULT` yükseltin.
  3. Basıldığında **`deos_state_trigger_estop()`**, bırakıldığında **`deos_state_release_estop()`** çağırın (`deos_fault_raise(ESTOP)` yerine doğrudan bu API'yi kullanın — bırakıldığında düğüm kilitli `SAFE`'te bekler, kendi kendine `STANDBY`'ye geçmez).

### 3.1. `GET_NODE_INFO` Zorunluluğu (Her Düğüm İçin Mecburi)

Sistemdeki **her düğüm** (birincil ECU'lar, hosted mantıksal düğümler ve `deos_core` kullanmayan harici düğümler dahil) `DEOS_CMD_SYSTEM_GET_NODE_INFO` (`Service: DEOS_SERVICE_SYSTEM = 0x00`, `Class: DEOS_CLASS_REQUEST = 0x04`, `Cmd: 0x06`) isteğini **handle etmek zorundadır**.

- **İstek kuralları:** Yalnızca **unicast** ve **0 byte** payload ile kabul edilir; broadcast (`0xFE` / `0xFF`) `GET_NODE_INFO` istekleri yoksayılır/reddedilir.
- **Zephyr / `deos_core` düğümlerinde:** `deos_core` dispatcher'ı (`deos_dispatch.c`) gelen unicast `GET_NODE_INFO` isteklerini otomatik yanıtlar. Ancak düğüm geliştiricisi, `deos_init()` (ve varsa `deos_register_local_node()`) hemen sonrasında **her lokal düğüm için** `deos_set_node_info()` / `deos_set_node_info_for_node()` çağırarak gerçek donanım tipi (`deos_hw_type_t`), firmware sürümü, `git_hash` ve `supported_services` bitmask'ini doldurmak zorundadır (fallback varsayılanlarına bırakılamaz):
  ```c
  const uint32_t supported_services = (1U << DEOS_SERVICE_SYSTEM) |
                                      (1U << DEOS_SERVICE_<DOMAIN>) |
                                      (1U << DEOS_SERVICE_DIAGNOSTIC);
  deos_set_node_info(DEOS_HW_TYPE_STM32H5, 1, 0, 0, 0x00000000U, supported_services);
  ```
- **Harici (`deos_core` dışı) düğümler ve wire sözleşmesi:** Yanıt `Class: DEOS_CLASS_RESPONSE (0x05)`, `Service: DEOS_SERVICE_SYSTEM (0x00)`, `Cmd: 0x06` ile **20 byte, packed, Little-Endian** `struct deos_node_info_payload` (`lib/deos_protocol/include/deos/deos_types.h`) formatında dönülmelidir:

| Offset | Boyut | Tip | Alan | Açıklama |
|---|---|---|---|---|
| `0` | 1 B | `uint8_t` | `result_code` | `DEOS_RESULT_SUCCESS` (`0x00`) |
| `1` | 1 B | `uint8_t` | `node_id` | Yanıtı veren mantıksal node ID (`deos_node_id_t`) |
| `2` | 1 B | `uint8_t` | `hw_type` | `deos_hw_type_t` (`0x01` STM32H5, `0x02` STM32F4, `0x03` LINUX_PC, `0x04` ESP32) |
| `3` | 1 B | `uint8_t` | `proto_version` | `DEOS_PROTOCOL_VERSION` (`0x12` = v1.2) |
| `4..6` | 3 B | `uint8_t[3]` | `fw_version_{major,minor,patch}` | Firmware sürümü (`major.minor.patch`) |
| `7` | 1 B | `uint8_t` | `reserved` | `0x00` (padding) |
| `8..11` | 4 B | `uint32_t` | `git_hash` | 4 byte Git commit prefix'i (LE) |
| `12..15` | 4 B | `uint32_t` | `supported_services` | `(1U << DEOS_SERVICE_*)` bitmask'i (LE) |
| `16..19` | 4 B | `uint32_t` | `uptime_s` | Çalışma süresi, saniye cinsinden (LE) |

---

## 4. Eşzamanlılık, Protokol ve Bellek Kuralları

- **ISR ve DEOS handler'ları asla bloklamayın:** Callback içinde `k_sleep`, `k_msleep`, uzun I2C/SPI/CAN TX beklemesi veya `LOG_*` seli yapmayın; ağır işleri `k_work_delayable` veya adanmış worker thread + `k_msgq` (`K_NO_WAIT`) üzerine devredin.
- **Payload doğrulaması:** Her gelen mesajda `msg->payload_len` uzunluğunu okumadan önce kontrol edin; geçersizse `DEOS_RESULT_INVALID_PARAMETER` dönün.
- **Little-endian & packed struct:** Ham C enum/padding'li struct serileştirmeyin; `lib/deos_protocol/include/deos/deos_types.h` içindeki `__attribute__((packed))` yapıları ve `deos_get_u16_le` / `deos_put_u16_le` yardımcılarını kullanın.
- **Statik bellek:** Gerçek zamanlı yollarda `malloc`/`new` kullanmayın.
- **Thread güvenliği:** Ana döngü, CAN RX callback'leri ve sensör/kontrol thread'leri arasında paylaşılan tüm verileri `k_mutex` veya `atomic_t` ile koruyun; **mutex tutarken `deos_send*` veya `deos_fault_raise` çağırmayın** (lock-free deferred TX).
- **Kalibrasyon (`DEOS_SERVICE_CALIBRATION`):** Rutinler `deos_cal_register_routine()` + `deos_cal_tick()` ile çalıştırılır, sonuçlar `deos_storage` (NVS + CRC32) ile saklanır.

---

## 5. Derleme ve Tamamlama Kontrol Listesi

```bash
source ~/zephyrproject/.venv/bin/activate
west build -b nucleo_h563zi apps/<node_name> -d build/<node_name> --pristine
git diff --check
```

- [ ] 0 hata, 0 derleyici uyarısı ile derleniyor.
- [ ] `deos_vehicle_configure_endpoint_state_sources()` çağrılıyor.
- [ ] Birincil ve varsa tüm hosted düğümler için `deos_set_node_info[_for_node]()` eksiksiz yapılandırıldı (`GET_NODE_INFO` zorunluluğu).
- [ ] `GET_NODE_INFO`, `PING/PONG`, `GET_STATE`, `SET_STATE`, `SUBSCRIBE(HEARTBEAT)`, `GET_FAULTS`, `CLEAR_FAULTS` doğrulandı.
- [ ] `main_node` `NodeSupervisor` ile keşif + `SUBSCRIBED` + `STANDBY -> READY` geçişi test edildi.
- [ ] `AI_CONTEXT.md` (`REPOSITORY_MODEL`, `APPLICATION_SNAPSHOTS`, `snapshot` hash'leri) aynı commit içinde güncellendi.
