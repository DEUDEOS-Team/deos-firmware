# Yeni DEOS CAN-FD Uç Düğüm (ECU) Geliştirme Rehberi

Bu rehber, `apps/steering`, `apps/brake` veya herhangi bir yeni CAN-FD uç düğümü yazılırken **mutlaka uyulması gereken** başlatma sırası, güvenlik, durum makinesi ve protokol kurallarını özetler.

Referans şablonlar:
- C uç düğüm şablonu: `apps/traction/src/main.c`
- Modüler C++17 OOP kalıbı: `apps/main_node/src/`
- Ortak araç güvenlik konfigürasyonu: `apps/common/include/vehicle/safety_config.h`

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
- Kütüphane header'larını daima sistem yolu ile ekleyin: `<deos/deos.h>`, `<deos/deos_can.h>`, `<deos/deos_state.h>`, `<vehicle/safety_config.h>`.

---

## 2. Zorunlu Başlatma Sırası (Boot Sequence)

Sırayı bozmak donanım CAN RX filtresi eksikliğine veya boot-time race condition'lara yol açar:

1. **Donanım & Watchdog hazırlığı:** GPIO, PWM/ADC/sensörler, `STM32 IWDG` (`hwinfo` reset sebebi okunur).
2. **`deos_init(&cfg)`:** `node_id = DEOS_NODE_<ECU>`, `router_enabled = false`, `hosted_nodes_enabled = <true/false>`.
3. **Varsa hosted düğümler:** `deos_register_local_node(...)` — **mutlaka `deos_can_transport_init()` ve `deos_start()` ÖNCESİNDE!** (Aksi halde CAN-FD donanım RX filtresi hosted düğümler için kurulmaz.)
4. **Düğüm üstverisi (`GET_NODE_INFO`):** `deos_set_node_info[_for_node](...)` ile `hw_type`, firmware sürümü ve `supported_services` bitmask'i kaydedilir.
5. **Durum makinesi yetki listesi (KRİTİK!):**
   Tek satırda ortak güvenlik konfigürasyonundan beslenin — el ile eksik allowlist yazmayın:
   ```c
   #include <vehicle/safety_config.h>

   /* Tek düğümlü kartlarda: */
   deos_vehicle_configure_endpoint_state_sources(DEOS_NODE_STEERING);

   /* Çoklu hosted düğümlü kartlarda (örn. bms_gateway): */
   deos_vehicle_configure_all_endpoint_state_sources();
   ```
   > **Neden kritik?** `GROUND_CONTROL` (LoRa) veya `DIAG_TOOL` (USB) allowlist'te unutulursa `GLOBAL_BROADCAST SET_STATE(STANDBY)` reddedilir; özellikle düğüm E-STOP sahibiyse kalıcı `SAFE` deadlock'una yol açar.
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
  - Yazılım, sensör, aşırı akım, mekanik limit veya haberleşme arızalarında **asla `SAFE` değil**, ilgili global fault ID ile `deos_fault_raise(..., DEOS_FAULT_SEVERITY_CRITICAL)` yükseltin (`deos_core` otomatik olarak `DEOS_STATE_FAULT` + `GLOBAL_BROADCAST` yönetir).
  - `DEOS_STATE_SAFE` yalnızca operatör komutları ve **fiziksel E-STOP mantar butonu** içindir.
- **Bu düğüm fiziksel E-STOP mantar butonu taşıyacaksa:**
  1. `apps/common/include/vehicle/safety_config.h` içindeki `DEOS_VEHICLE_ESTOP_OWNERS` listesine bu düğümü ekleyin (ve `apps/main_node/src/AppConfig.hpp` içindeki `kCriticalEcuProfiles[]`'da bulunduğundan emin olun).
  2. Kart overlay'inde `estop` devicetree alias'ını tanımlayın; GPIO okuma hatasında (`< 0`) fail-safe olarak basılı (`true`) döndürün ve `DEOS_FAULT_ESTOP_HARDWARE_FAULT` yükseltin.
  3. Basıldığında **`deos_state_trigger_estop()`**, bırakıldığında **`deos_state_release_estop()`** çağırın (`deos_fault_raise(ESTOP)` yerine doğrudan bu API'yi kullanın — bırakıldığında düğüm kilitli `SAFE`'te bekler, kendi kendine `STANDBY`'ye geçmez).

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
- [ ] `GET_NODE_INFO`, `PING/PONG`, `GET_STATE`, `SET_STATE`, `SUBSCRIBE(HEARTBEAT)`, `GET_FAULTS`, `CLEAR_FAULTS` doğrulandı.
- [ ] `main_node` `NodeSupervisor` ile keşif + `SUBSCRIBED` + `STANDBY -> READY` geçişi test edildi.
- [ ] `AI_CONTEXT.md` (`REPOSITORY_MODEL`, `APPLICATION_SNAPSHOTS`, `snapshot` hash'leri) aynı commit içinde güncellendi.
