# DEOS Protocol v2.0 (`0x20`) — Kapsamlı Uygulama ve Doğrulama Raporu (Walkthrough)

**Dal (Branch):** `refactor/protocol-v2` (tüm 6 depoda aktif — `main` dalına henüz merge edilmedi)
**Tarih:** 24 Aralık 2026
**Kapsam:** `deos_protocol`, `deos_core`, `deos_ros_bridge`, `deos_firmware` (`apps/` + `tools/`), `docs` (15 modüler ICD + ROS 2 & Functional Split raporları + Quick Reference)

---

## 1. Yönetici Özeti (Mimari Değişiklikler)

DEOS Protokol v1.2 (`0x12`) üzerinden biriken tarihsel boşluklar, çifte komut isimleri (`GET_*` / ayrı `PONG`), belirsiz mesaj sınıfları (`SAFETY`/`CONFIG`/`NETWORK`) ve çoklu-paket BMS listeleri temizlenerek sıfırdan tutarlı **DEOS Protokol v2.0 (`0x20`)** standardı uçtan uca hayata geçirildi:

| Alan | v1.2 (`0x12`) | v2.0 (`0x20`) |
|---|---|---|
| **Protokol Sürümü** | `0x12` | `0x20` |
| **Mesaj Sınıfları** | 8 sınıf (`SAFETY`, `CONFIG`, `NETWORK` dahil) | **6 sıfır-istisna sınıf** (`SETPOINT=0`, `COMMAND=1`, `EVENT=2`, `STATUS=3`, `REQUEST=4`, `RESPONSE=5`) |
| **Öncelikler** | `DEOS_PRIO_CONFIG = 4` | `DEOS_PRIO_SERVICE = 4` (8 seviye: `0..7`) |
| **Düğüm ID'leri** | `TEXTUAL=0x01`, `MAIN=0x03`, `ROS=0x04`, `BMS_GW=0x30` | Sıkıştırılmış: `MAIN_STM32=0x01`, `GROUND_CONTROL=0x02`, `ROS_BRIDGE=0x03`, `BMS_GATEWAY=0x22` |
| **Araç Modları** | `NORMAL=0`, `MANUAL=1`, `AUTONOMOUS=2`, `SERVICE=3`, `TEST=4` | Sıkıştırılmış (`NORMAL` kalktı, `TEST` korundu): `MANUAL=0` (default), `AUTONOMOUS=1`, `SERVICE=2`, `TEST=3` |
| **Servis Kataloğu** | Dağınık `0x00..0x09` + gömülü `0xE0..0xE4` | **2 katmanlı boşluksuz 11 servis** (`0x00..0x03` Platform, `0x04..0x0A` Araç Alanı; bağımsız `PARAMETERS=0x03`, `MOTION=0x04`, `IMU=0x09`) |
| **Komut Deseni** | Çift komut (`GET_STATE`/`SET_STATE`, `PING`/`PONG`) | **Desen A:** Tek komut ID + `Message Class` ayrımı; sıfır `GET_` ön eki, sıfır `PONG` |
| **Yanıt Garantisi** | Geliştirici manuel `deos_send_response()` çağırmalıydı | **Derleme-zamanı zorunlu API** (`deos_register_telemetry_handler`, `deos_register_command_handler`) — çekirdek otomatik `RESPONSE` gönderir |
| **`ON_CHANGE` Abonelik** | Uygulama manuel bildirmek zorundaydı | **Tam otomatik FNV-1a 32-bit hash karşılaştırması** (`period_ms=0xFFFF`, 50 ms tarama; uygulama sıfır ekstra kod yazar) |
| **BMS Hücre/Balans** | 20 ayrı paket + `END_OF_LIST` + ekstra `list_sender_thread` | **Tek CAN-FD paketi** batched voltaj/sıcaklık (`<=28` öğe) ve 5 B `balancing_mask` (`uint32_t`) |
| **Fault Registry** | Global 16-bit `0x0000..0x08FF` + `FAULT_EVENT` | **%100 korundu** (yalnızca `DIAGNOSTIC=0x01` altında `FAULTS=0x01..FAULT_EVENT=0x04` hizalandı) |

---

## 2. Depo Bazlı Değişiklik ve Commit Dökümü (`refactor/protocol-v2`)

| Depo | Dal | Commit | Durum & Doğrulama |
|---|---|---|---|
| `lib/deos_protocol` | `refactor/protocol-v2` | `7b96848` | Pushlandı · `ctest` **2/2 PASS** (`deos_protocol_cpp`, `deos_protocol_python`) |
| `lib/deos_core` | `refactor/protocol-v2` | `958fa80` | Pushlandı · Tüm Zephyr uygulamalarıyla derlenip bağlandı |
| `lib/deos_transport_can` | `refactor/protocol-v2` | `0717d75` | Branch oluşturuldu · Kod değişikliği gerektirmedi (29-bit codec zaten genel) |
| `deos_ros_bridge` | `refactor/protocol-v2` | `6328c76` | Pushlandı · `ops/test-unit.sh` **4/4 + UDP PASS**, Python `py_compile` PASS |
| `docs` (`deos-docs`) | `refactor/protocol-v2` | `cb696df` | Pushlandı · **15/15 ICD PDF + 2 Rapor PDF = 17/17 PDF PASS** |
| `deos_firmware` (root) | `refactor/protocol-v2` | *(bu commit)* | Tüm 6 firmware hedefi derlendi, araçlar doğrulandı, `AI_CONTEXT.md` güncellendi |

---

## 3. Alt Sistem Bazlı Teknik Detaylar

### 3.1. `lib/deos_protocol` (SSOT — `7b96848`)
- `include/deos/deos_icd.h`: `DEOS_PROTOCOL_VERSION = 0x20`, 6 mesaj sınıfı, `DEOS_PRIO_SERVICE`, sıkıştırılmış düğümler/modlar, 11 boşluksuz servis ve Desen A komutları, `DEOS_LIGHT_HAZARD = 0x05`, `DEOS_STEERING_FLAG_*` / `DEOS_TRACTION_FLAG_*` / `DEOS_BRAKE_FLAG_*` bayrakları. Tüm `deos_fault_id_t` (`0x0000..0x0807`) birebir korundu.
- `include/deos/deos_types.h`: `deos_motion_*` (4 B `CMD_VEL`, `LINEAR_VEL`, `STEERING_ANGLE`, `BRAKE`, 2 B `ANGULAR_VEL`), işaretli `motor_current` içeren `deos_traction_status_payload` (10 B) / `deos_steering_status_payload` (9 B) / `deos_brake_status_payload` (9 B), toplu BMS başlıkları + `DEOS_BMS_MAX_BATCH_ITEMS (28)` + 5 B `deos_bms_balancing_payload`, 18 B `deos_imu_all_payload` + 6 B `deos_imu_vec3_payload`, 2 B `deos_lighting_set_payload`.
- `src/deos_frame.c`, `python/deos_protocol/`, `tests/`: v2.0 dizge çözücüleri, Python paketleme/çözme katmanı ve birim testleri güncellendi.

### 3.2. `lib/deos_core` (`958fa80`)
- **Derleme-Zamanı Yanıt Zorunluluğu (`deos.h`, `deos_dispatch.c`, `deos_send.c`):**
  - `deos_register_telemetry_handler[_for_node]()` yalnızca `deos_telemetry_handler_t` (`deos_result_t (*)(const deos_message_t*, uint8_t*, uint8_t*, void*)`) kabul eder. `REQUEST` geldiğinde çekirdek otomatik olarak `RESPONSE [result_code, payload]` gönderir; abonelik veya `ON_CHANGE` tetiklendiğinde ham `STATUS` gönderir.
  - `deos_register_command_handler[_for_node]()` yalnızca `deos_command_handler_t` kabul eder; unicast `COMMAND` çağrılarında çekirdek otomatik `RESPONSE [result_code, optional_body]` gönderir, broadcast'te sessiz kalır.
- **Otomatik FNV-1a 32-Bit `ON_CHANGE` Abonelik Motoru (`deos_subscription.c`):**
  - `period_ms == 0xFFFF` aboneliği açıldığında çekirdek 50 ms aralıkla kayıtlı telemetri handler'ını çağırır, ham payload üzerinde FNV-1a 32-bit özet hesaplar ve yalnızca önceki özette değişiklik varsa (veya ilk gönderimde) aboneye `DEOS_CLASS_STATUS` basar. Uygulama kodunda ekstra `notify_change()` çağrısı gerekmez.
- **Çekirdek Servisleri (`deos_network.c`, `deos_state.c`, `deos_cal.c`, `deos_fault.c`, `deos_router.c`):**
  - `PING` (`REQUEST`, 4 B) → `RESPONSE` (`[0x00, 4 B ping_id]`); `HEARTBEAT` artık `DEOS_CLASS_STATUS`; `CLEAR_FAULTS` unicast `RESPONSE` döner; `deos_cal` yeni telemetri/komut kayıt API'lerine taşındı.

### 3.3. `deos_ros_bridge` (`6328c76`)
- `vendor/deos_protocol` alt modülü `7b96848` (v2.0) sürümüne güncellendi.
- Tüm kinematik dönüşümler kaldırıldı; `/cmd_vel` doğrudan `DEOS_CLASS_SETPOINT / DEOS_SERVICE_MOTION (0x04) / DEOS_CMD_MOTION_CMD_VEL (0x01)` olarak `CAN_BROADCAST (0xFE)` hedefine ham 4 B fixed-point (`0.001 m/s`, `0.001 rad/s`) aktarılıyor.
- Aydınlatma (`SET_LIGHT`, `HAZARD=0x05`), IMU (`DEOS_SERVICE_IMU / ALL_DATA`), BMS toplu voltaj/sıcaklık/5 B balans bitmask çözücüleri, `MODE`/`STATE`/`HEARTBEAT` ve `ops/` + Python test araçları v2.0'a geçirildi.

### 3.4. `deos_firmware` Uygulamaları (`apps/`) ve Araçlar (`tools/`)
- **`apps/main_node`:** `AccessPolicy`, `ModeManager`, `LightingController`, `ImuSensor`/`IImuDriver`/`Gy85Driver` (4 bağımsız IMU telemetri komutu: `ALL_DATA`, `ACCEL`, `GYRO`, `MAG`), `MainApp`, `EstopCoordinator`, `CalibrationManager`, `NodeSupervisor`, `AutonomyLinkMonitor`, `AppConfig` tamamen v2.0 OOP + derleme-zamanı handler mimarisine geçirildi.
- **`apps/traction`:** `DEOS_SERVICE_MOTION (0x04)` (`CMD_VEL` + `LINEAR_VEL` `SETPOINT`), `DEOS_CMD_TRACTION_STATUS` (10 B işaretli akım/hız telemetri handler), `DEOS_CMD_TRACTION_SET_TORQUE_LIMIT` (command handler).
- **`apps/bms_gateway`:** `DEOS_NODE_BMS_GATEWAY = 0x22`. Eski `list_sender_thread` ve `list_job_q_` tamamen kaldırıldı; 4 BMS komutu (`STATUS`, `CELL_VOLTAGES`, `TEMPERATURES`, `BALANCING`) tek çerçeve `deos_register_telemetry_handler_for_node()` ile memory-safe & zero-thread-overhead olarak çalışıyor.
- **`apps/steering`:** `SteeringApp` (`SETPOINT` motion + `STEERING_STATUS` 9 B telemetri + `HALL_ACTIVE`/`CONFIGURED` bayrakları; kullanılmayan `SET_MODE` kaldırıldı), `SteeringParamStore` (`DEOS_SERVICE_PARAMETERS = 0x03`: `READ`/`WRITE`/`SAVE`/`RESTORE_DEFAULTS` + non-blocking NVS `k_work`).
- **`apps/diagnosis_active_node` & `apps/dummy_uart`:** v2.0 `DIAGNOSTIC (0x01) / FAULTS (0x01)`, `IMU (0x09)`, `SYSTEM (0x00)` hizalandı.
- **`apps/common`:** `topology.h` ve `NEW_NODE_GUIDE.md` v2.0'a güncellendi. (`apps/brake_can_test` ve `apps/dummy_can` kural gereği dokunulmadı.)
- **`tools/can_diagnostics_web` & `tools/lora_test_suite`:** Tüm JS ve Python araçları `0x20` sürümü, 6 sınıf, 11 servis, Desen A ve toplu BMS/IMU çözücülerine güncellendi.

### 3.5. Dokümantasyon (`docs/` — `cb696df`)
- **Ortak Kurumsal LaTeX Şablonu:** `docs/icd/deos_icd_style.tex` oluşturularak 15 modüler ICD baştan, temiz ve tutarlı tasarımla yeniden yazıldı (yeni `ICD_Motion.tex` ve `ICD_IMU.tex` dahil; `ICD_Fault_Management.tex` içinde tüm `0x0000..0x0807` global arıza kodları eksiksiz korundu).
- **17 / 17 PDF Derlendi:** `docs/icd/build_icd.sh` ile 15 ICD PDF'i + `docs/ros2/ROS2_Topic_Interface.pdf` + `docs/reports/Functional_Split_Report.pdf` sıfır hata ile üretildi ve tüm geçici `.aux/.log/.out/.toc` artıkları temizlendi.
- **Geliştirici Hızlı Referans:** `docs/QUICK_REFERENCE.md` (PDF açmadan tüm v2.0 ID, payload, birim ve `deos_core` şablonlarına bakılabilen tek sayfalık rehber) yayınlandı; geçici kök `DEOS_ICD_V2_PROPOSAL.md` silindi.

---

## 4. Doğrulama ve Test Sonuçları

| Hedef / Test | Komut / Yöntem | Sonuç |
|---|---|---|
| `lib/deos_protocol` C++ & Python testleri | `ctest --output-on-failure` | **2 / 2 PASS** |
| `deos_ros_bridge` birim + UDP testleri | `ops/test-unit.sh` + `py_compile` | **4 / 4 + UDP PASS** |
| `apps/main_node` (Dev `prj.conf`) | `west build -b nucleo_h563zi` | **PASS** (366/366) |
| `apps/main_node` (Release `-DEXTRA_CONF_FILE=prj_release.conf`) | `west build -b nucleo_h563zi` | **PASS** (366/366) |
| `apps/traction` | `west build -b nucleo_h563zi` | **PASS** |
| `apps/bms_gateway` | `west build -b nucleo_h563zi` | **PASS** |
| `apps/diagnosis_active_node` | `west build -b nucleo_h563zi` | **PASS** |
| `apps/dummy_uart` | `west build -b nucleo_h563zi` | **PASS** |
| `apps/steering` (`SteeringApp` & `SteeringParamStore`) | `ninja SteeringApp.cpp.obj SteeringParamStore.cpp.obj` | **PASS** *(Not: `Stm32CanTransport.hpp` dosyasında önceki Zephyr 4.4 `can_state_change_callback` kırığı mevcut)* |
| `tools/lora_test_suite/*.py` | `python3 -m py_compile` | **PASS** |
| `tools/can_diagnostics_web/js/*.js` | `node --check` | **PASS** |
| `docs/icd/` + `docs/ros2/` + `docs/reports/` | `build_icd.sh` + `pdflatex` | **17 / 17 PDF PASS** |
| Whitespace / temizlik kontrolü | `git diff --check` + `/tmp/build_v2_*` silindi | **PASS (0 hata, 0 artık)** |

---

## 5. Sonraki Adım (`main` Birleştirme Rehberi)

Tüm depolar hazır biçimde `origin/refactor/protocol-v2` üzerinde beklemektedir. İnceleme ve donanım duman testinin ardından `main` dalına geçmek için önerilen sırayla birleştirme:
1. `deos_protocol` → `main`
2. `deos_core` → `main`
3. `deos-docs` → `main`
4. `deos_ros_bridge` → `main` (alt modül pointer'ı `deos_protocol` main commit'ine hizalanarak)
5. `deos_firmware` → `main` (alt modül pointer'ları güncel main commit'lerine hizalanarak)

---

## 6. DTC (Diagnostic Trouble Code) Yeniden Yapılandırma ve Hata Düzeltmeleri (Güncel)

`refactor/protocol-v2` dalında `fault` modülü ve kayıt defteri uçtan uca **`DTC`** olarak yeniden adlandırıldı (`DEOS_STATE_FAULT = 0x06` araç çalışma durumu korundu) ve tespit edilen tüm çekirdek hatalar düzeltildi:

### 6.1. Temel Değişiklikler
- **Tek Birleşik Komut (`DEOS_SERVICE_DIAGNOSTIC = 0x01`):** Ayrı `FAULT_EVENT (0x04)` komutu kaldırıldı.
  - `DEOS_CMD_DIAG_DTC (0x01)`:
    - `REQUEST (0 B)` → **11 B standart v2.0 `RESPONSE`** (`[0x00, 10 B deos_dtc_record_payload]`), **50 ms** aralıklı tekil akış, `dtc_id = 0x0000` (`END_OF_LIST`) ile biter (meşgulken 1 B `[0x05]`).
    - **`EVENT` (10 B ham):** Yeni DTC oluşumu, durum değişimi (`INACTIVE ↔ ACTIVE ↔ LATCHED`) veya severity yükselmesinde `DEOS_VEHICLE_DTC_EVENT_TARGETS` hedeflerine otomatik unicast push (`result_code` ve EOF yok). Öncelik: `CRITICAL → EMERGENCY`, `ERROR → STATUS`, `WARNING → LOW`, `INFO → BACKGROUND`.
  - `DEOS_CMD_DIAG_CLEAR_DTCS (0x02)`: `0 B` (tümünü sil) veya `2 B u16 dtc_id LE` (tekil sil, yoksa idempotent `SUCCESS`).
  - `DEOS_CMD_DIAG_NET_STATS (0x03)`: Değişmedi.
- **Düzeltilen 5 Çekirdek Bug & Sertleştirmeler (`lib/deos_core/src/deos_dtc.c`):**
  1. **Tablo doluluğunda `CRITICAL` yutulması:** Önce en eski/düşük severity `INACTIVE`, yoksa daha düşük severity aktif slot tahliye edilir; tablo tamamen dolu olsa bile `deos_state_on_critical_fault()` **her koşulda** çağrılır.
  2. **Severity downgrade engeli:** `ACTIVE`/`LATCHED` kayıtta severity yalnızca yükselebilir.
  3. **Tekil `CLEAR_DTCS` (2 B):** Payload uzunluğu doğrulanarak 0 B tümü / 2 B tekil silme aktif edildi.
  4. **Thread-local re-entrancy koruması:** Global `atomic_t` yerine thread ID slot tablosu (`active_emit_threads[4]`) kullanılarak farklı thread'lerin eşzamanlı `DTC EVENT` bildirimlerinin birbirini yutması engellendi.
  5. **Standart 11 B `RESPONSE` + 50 ms akış:** v2.0 `Byte 0 = deos_result_t` standardına tam uyum sağlandı.
  6. **Ek İyileştirmeler:** 5 s konsol log spam koruması (`repeated +N, total=M`), `deos_start()` sonrası 300 ms gecikmeli boot-öncesi `event_pending` flush, eksik self-DTC ID'leri (`GW_FD_BUS_OFF`, `GW_CAN_BUS_OFF`, `ROUTER_EMERGENCY_TX_FAILED`) eklendi, `DEOS_DTC_SEVERITY_INFO` korundu, `deos_dtc_state_name()` eklendi.
- **Araç & Test Güncellemesi:** `tools/lora_test_suite/fault_viewer.py` → `dtc_viewer.py` (`d` / `c` / `c 0xXXXX`), `tools/can_diagnostics_web/js/{deos_protocol.js,simulator.js}` ve `apps/diagnosis_active_node/src/main.c` 11 B `RESPONSE` + 10 B `EVENT` çözümlemeye geçirildi.

### 6.2. Güncel `refactor/protocol-v2` Commit Hash'leri (DTC Sonrası)

| Depo | Commit | Doğrulama |
|---|---|---|
| `deos_protocol` | `a01ed30` | `ctest` **2/2 PASS** (`deos_protocol_cpp`, `deos_protocol_python`) |
| `deos_core` | `93efe6e` | Tüm 7 firmware hedefiyle derlenip bağlandı |
| `deos_transport_can` | `587fc06` | `deos_dtc` API'ye taşındı, tüm hedeflerle derlendi |
| `deos_ros_bridge` | `7acce14` | `ops/test-unit.sh` **4/4 + UDP PASS**, `py_compile` PASS |
| `docs` (`deos-docs`) | `c36c232` | **15/15 ICD PDF + QUICK_REFERENCE PASS** |
| `deos_firmware` | *(güncel push)* | 7/7 firmware hedefi (`main_node` Dev+Rel, `traction`, `bms_gateway`, `diagnosis_active_node`, `dummy_uart`, `steering` objs) + Python/JS **PASS** |

---

## 7. Uçtan Uca Uyumluluk Denetimi: `steering`, `bms_gateway`, `main_node`, `deos_ros_bridge`

- **`apps/steering` (Tam `zephyr.elf` LINK PASS):**
  - `Stm32CanTransport.hpp/.cpp` Zephyr 4.4 `can_set_state_change_callback()` API'sine taşındı, canlı `is_bus_off()` + cooldown'lı `try_recover()` ve Bus-Off iyileşmesinde `deos_dtc_set_inactive(DEOS_DTC_CAN_BUS_OFF)` eklendi.
  - `SteeringApp::compute_draft_target_angle_cdeg()` geri vites (`vx < 0`) işaret düzeltmeli taslak `CMD_VEL` / `ANGULAR_VEL` → hedef açı eşlemesi (`kDraftWheelbaseM = 1.50`, `TODO(kinematics)`) ile `controller_.set_target()` ve `ACTIVE` watchdog beslemesi uçtan uca bağlandı.
  - `homed` olmadan `READY`/`ACTIVE` geçişleri engellendi (`CAL_UNCALIBRATED` + `STATE_TRANSITION_REJECTED`); reddedilen `SETPOINT` paketlerinin yanlış DTC basması kaldırıldı; geçerli (non-`FAULT`) durum geçişlerinde `STATE_TRANSITION_REJECTED` `set_inactive` yapılıyor; `PARAM_WRITE`'a broadcast koruması eklendi.
  - Kendi kendine iyileşen DTC'lerde (`CAL_UNCALIBRATED`, `INVALID_CONFIGURATION`, `CPR_MISMATCH`, `LOCAL_STORAGE_ERROR`, `CAL_DATA_CORRUPT`) `deos_dtc_clear()` yerine `deos_dtc_set_inactive()` kullanıldı (Yer Kontrol'e canlı `INACTIVE` `EVENT` gider).
  - Eksik DTC'ler eklendi: `STATE_TRANSITION_REJECTED` (`WARNING`), `LOCAL_STORAGE_ERROR`, `CAN_DEV_NOT_READY`.
- **`apps/bms_gateway` (Tam `zephyr.elf` PASS):**
  - IWDG başlatma `STANDBY` geçişinin **önüne** alındı (`wdt_rc != 0` ise `INIT`'te kalır ve `BMS_GATEWAY` `on_validate` guard'ı dışarıdan `STANDBY/READY/ACTIVE` geçişini engeller); ölü `pending_*_requester_` alanları ve `main.cpp`/`prj.conf` içindeki eski `0x30` yorumları temizlendi.
  - Eksik 6 DTC bağlandı: kademeli `DEOS_DTC_BMS_CELL_IMBALANCE` (`50 mV INFO` / `150 mV WARNING` / `300 mV ERROR` + `<40 mV` hysteresis clear), 4-bit kaynak maskeli (`invalid_meas_mask_`) `DEOS_DTC_BMS_INVALID_MEASUREMENT`, `DEOS_DTC_GW_INVALID_FRAME`, `DEOS_DTC_GW_PROTOCOL_ERROR`, `DEOS_DTC_CAN_DEV_NOT_READY`, `DEOS_DTC_STATE_TRANSITION_REJECTED` (`INFO`).
  - `fillTemperaturesPayload()` mutlak sensör indekslerini korur (`first_valid + 1` tabanlı, eksik sensör aralığında `INT16_MIN`); `updateAlarms()` içinde `promoteToStandbyIfInit()` alarm DTC döngüsünün sonrasına taşındı ve kritik alarm aktifken `INIT -> STANDBY` geçiş denemesi engellendi.
- **`deos_ros_bridge` (`b9c9263`, 4/4 + UDP PASS):**
  - `deos_ros_bridge.cpp:644` `yaw_rate` → `chassis_yaw_rate` derleme hatası düzeltildi.
  - `HEARTBEAT` handler'ına `header.source == DEOS_NODE_MAIN_STM32` doğrulaması eklendi.
  - Açılışta ve 3 s sessizlikte otomatik `MAIN_STM32 (HEARTBEAT)`, `TRACTION (STATUS)` ve `STEERING (STATUS)` abonelikleri eklendi (`BMS_MAIN (STATUS)` otomatik aboneliği kaldırıldı; pasif RX handler `header.source == DEOS_NODE_BMS_MAIN` korumasıyla duruyor).
