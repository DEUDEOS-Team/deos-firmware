# DEOS Merkezi Durum Makinesi (`deos_state`) — Uygulama Özeti (Walkthrough)

Bu doküman, `feat/state-machine` branch'i üzerinde `deos-core`, `deos-docs` ve `deos-firmware` repolarında gerçekleştirilen merkezi durum makinesi (`deos_state`) geliştirmesinin eksiksiz teknik özetini, güvenlik kurallarını, dosya bazlı değişiklikleri ve doğrulama sonuçlarını içerir.

---

## 1. Branch ve Commit Özeti

Tüm değişiklikler `main` (`85b388b`) üzerinden açılan **`feat/state-machine`** branch'inde atomik yerel commit'ler halinde kaydedilmiştir:

| Repo | Branch | Commit'ler | Kapsam |
|---|---|---|---|
| **`DEUDEOS-Team/deos-core`** | `feat/state-machine` | `8c0672f`, `dbb2f1e` | `deos_state.h/.c`, `deos_fault` `CRITICAL` otomatik yayını, `deos_network`/`deos_dispatch`/`deos_cal` entegrasyonu |
| **`DEUDEOS-Team/deos-docs`** | `feat/state-machine` | `acf2749` | `ICD_Core_Architecture.tex` + `ICD_Core_Architecture.pdf` (7×7 matris ve güvenlik kuralları) |
| **`DEUDEOS-Team/deos-firmware`** | `feat/state-machine` | `3ca53a8`, `0336cf6`, `220c5c4` | `apps/main_node`, `NetworkMonitor`, `apps/traction`, `CMakeLists.txt`, `AI_CONTEXT.md` |

---

## 2. Mimari ve Durum Makinesi Diyagramı

```mermaid
stateDiagram-v2
    [*] --> INIT : Enerji / Reset

    INIT --> STANDBY : Boot & NVS yükleme tamam
    INIT --> SAFE : Boot sırasında fiziksel E-STOP aktif
    INIT --> FAULT : Başlangıç donanım / CAN hatası

    STANDBY --> READY : Operatör onayı (Ground Control / Textual / Diag; ROS_BRIDGE red)
    STANDBY --> CALIBRATING : Kalibrasyon başlatma (Hız=0, E-STOP=0)
    STANDBY --> SAFE : E-STOP / Operatör Acil Durdurma / Watchdog
    STANDBY --> FAULT : Herhangi bir düğümden CRITICAL arıza

    CALIBRATING --> STANDBY : Kalibrasyon tamamlandı veya ABORT (deos_cal_abort otomatik)
    CALIBRATING --> SAFE : E-STOP / Acil Durdurma (kalibrasyon anında kesilir)
    CALIBRATING --> FAULT : CRITICAL arıza (ör. aşırı akım)

    READY --> ACTIVE : ROS_BRIDGE veya operatör sürüş komutu
    READY --> STANDBY : Park / Beklemeye al
    READY --> SAFE : E-STOP / Watchdog
    READY --> FAULT : CRITICAL arıza

    ACTIVE --> READY : Duraklat / Hız sıfırlandı
    ACTIVE --> STANDBY : Sürüşü bitir / Park
    ACTIVE --> SAFE : E-STOP / Watchdog
    ACTIVE --> FAULT : CRITICAL arıza

    SAFE --> STANDBY : Latched! E-STOP serbest + aktif CRITICAL fault=0 + Yetkili operatör
    SAFE --> FAULT : SAFE iken CRITICAL donanım arızası

    FAULT --> STANDBY : Latched! Aktif CRITICAL fault=0 (INACTIVE veya CLEAR_FAULTS) + E-STOP serbest + Yetkili operatör
    FAULT --> SAFE : E-STOP basıldı
```

### 7×7 Geçiş Matrisi (`deos_state_is_transition_allowed`)

*(Aynı duruma geçiş `X → X` idempotent olarak `SUCCESS` döner ve `on_change` tetiklemez. `INIT` durumuna dışarıdan dönülemez.)*

| Mevcut \ Hedef | `INIT` | `STANDBY` | `READY` | `ACTIVE` | `CALIBRATING` | `SAFE` | `FAULT` |
|---|:---:|:---:|:---:|:---:|:---:|:---:|:---:|
| **`INIT` (`0x00`)** | — | ✅ | ❌ | ❌ | ❌ | ✅ | ✅ |
| **`STANDBY` (`0x01`)** | ❌ | — | ✅ | ❌ | ✅ | ✅ | ✅ |
| **`READY` (`0x02`)** | ❌ | ✅ | — | ✅ | ❌ | ✅ | ✅ |
| **`ACTIVE` (`0x03`)** | ❌ | ✅ | ✅ | — | ❌ | ✅ | ✅ |
| **`CALIBRATING` (`0x04`)** | ❌ | ✅ | ❌ | ❌ | — | ✅ | ✅ |
| **`SAFE` (`0x05`)** | ❌ | ✅ | ❌ | ❌ | ❌ | — | ✅ |
| **`FAULT` (`0x06`)** | ❌ | ✅ | ❌ | ❌ | ❌ | ✅ | — |

---

## 3. Uygulanan Temel Güvenlik Kuralları

### 3.1. İki Adımlı Sürüş Güvenliği (`STANDBY → READY → ACTIVE`)
- Doğrudan `STANDBY → ACTIVE` geçişi çekirdek 7×7 matrisinde yasaklanmıştır (`DEOS_RESULT_NOT_ALLOWED`).
- `MainApp` üzerindeki `main_state_validate_cb` kancası, **`DEOS_NODE_ROS_BRIDGE (0x04)`** kaynağından gelen `STANDBY → READY` ve `SAFE/FAULT → STANDBY` isteklerini reddeder.
- `ROS_BRIDGE` yalnızca operatör (`GROUND_CONTROL`, `TEXTUAL`, `DIAG_TOOL`) aracı `READY` konumuna getirdikten sonra `READY → ACTIVE` geçişi yapıp sürebilir.

### 3.2. `SAFE` ve `FAULT` Ayrımı + `CRITICAL` Fault Otomatik Yayını
- **`DEOS_STATE_SAFE (0x05)`:** Fiziksel E-STOP (`DEOS_FAULT_ESTOP_TRIGGERED`), operatör acil durdurma veya watchdog/haberleşme kaybı.
- **`DEOS_STATE_FAULT (0x06)`:** Herhangi bir düğümde `DEOS_FAULT_SEVERITY_CRITICAL` seviyesinde yükseltilen donanım/alt-sistem arızaları (`BMS_PACK_OVERVOLTAGE`, `CAL_OVERCURRENT`, `CAN_BUS_OFF`, fren kaybı vb.).
- Ayrı bir acil durum fonksiyonuna gerek kalmadan, herhangi bir düğüm `deos_fault_raise(fault_id, DEOS_FAULT_SEVERITY_CRITICAL)` çağırdığında `deos-core`:
  1. Arızayı fault tablosuna kaydeder *(kök sebep + zaman damgası)*,
  2. **Deadlock koruması:** `fault_lock` mutex'ini serbest bıraktıktan sonra `deos_state_on_critical_fault()` çağırır,
  3. Yerel düğümü anında `FAULT` (`DEOS_FAULT_ESTOP_TRIGGERED` ise `SAFE`) durumuna çeker,
  4. **CAN/LoRa Spam koruması:** Yalnızca düğüm bu acil duruma **ilk kez geçerken (1 kez)** `DEOS_PRIO_EMERGENCY` + `DEOS_NODE_GLOBAL_BROADCAST` ile 1 byte `SET_STATE(FAULT/SAFE)` yayınlar.

### 3.3. Yapılandırılabilir Kaynak Yetkilendirmesi (Source Allowlist) ve Asimetrik İstisna
- Her düğüm, normal `SET_STATE` komutlarını kimlerden kabul edeceğini çalışma zamanında `deos_state_allow_source()` ile belirler:
  - **`apps/main_node`:** `GROUND_CONTROL`, `TEXTUAL`, `DIAG_TOOL`, `ROS_BRIDGE`
  - **`apps/traction` (uç düğüm şablonu):** `MAIN_STM32`, `DIAG_TOOL`
- **Asimetrik İstisna:** Herhangi bir geçerli düğüm (`source != DEOS_NODE_INVALID`) allowlist'te olmasa bile **`→ SAFE`** veya **`→ FAULT`** geçişini tetikleyebilir; ancak **`SAFE/FAULT → STANDBY`** çıkışında hiçbir istisna yoktur.

### 3.4. Mandallı (Latched) Kurtarma Prosedürü
- Fiziksel E-STOP mantar düğmesinin geri çekilmesi sistemi **asla otomatik olarak `STANDBY`'a döndürmez** — `MainApp` yalnızca `deos_fault_set_inactive(DEOS_FAULT_ESTOP_TRIGGERED)` çağırır ve sistem `SAFE` konumunda operatör onayını bekler.
- `deos_state.c` içindeki çekirdek kilit, düğümde **`ACTIVE` veya `LATCHED` durumda bir `CRITICAL` arıza** varken `SAFE → STANDBY` ve `FAULT → STANDBY` geçişlerini engeller:
  - Düğüm kendi yazılımında sorun geçince `deos_fault_set_inactive(id)` çağırdıysa bellekten silmeye gerek kalmadan (kayıt teşhis için `INACTIVE` kalır) operatör `SET_STATE(STANDBY)` ile kurtarabilir.
  - Arıza `ACTIVE` kalmışsa veya `LATCHED` ise operatör önce arızalı düğüme `CLEAR_FAULTS` gönderir, ardından `MAIN_STM32`'ye `SET_STATE(STANDBY)` verir.

### 3.5. Split-Brain Önleme (`NetworkMonitor` Fail-Safe Yükseltme)
```mermaid
sequenceDiagram
    participant BRK as Uç Düğüm (ör. BRAKE/BMS)
    participant MAIN as MAIN_STM32 (0x03)
    participant STR as Diğer Düğümler (TRACTION/STEERING)

    BRK-xMAIN: GLOBAL_BROADCAST SET_STATE(FAULT) (CAN parazitiyle kaçırıldı)
    BRK->>MAIN: HEARTBEAT (current_state = FAULT)
    Note over MAIN: NetworkMonitor Fail-Safe Yükseltme!<br/>Düğümü ACTIVE'e zorlamak yerine MAIN kendisi FAULT olur
    MAIN->>STR: GLOBAL_BROADCAST SET_STATE(FAULT)
    Note over BRK,STR: Tüm araç güvenli FAULT durumuna yakınsar
```

---

## 4. Dosya Bazlı Değişiklik Detayları

### `DEUDEOS-Team/deos-core` (`~/DEOS/kutuphaneler/deos-core`)
- **[NEW] `include/deos/deos_state.h`**: Genel durum makinesi API'si (`deos_state_get[_for_node]`, `deos_state_set[_for_node]`, `deos_state_is_transition_allowed`, `deos_state_allow_source[_for_node]`, `deos_state_clear_allowed_sources[_for_node]`, `deos_state_is_source_allowed`, `deos_state_set_callbacks[_for_node]`, `deos_state_name`).
- **[NEW] `src/deos_state.c`**: `atomic_t` tabanlı çoklu-düğüm state deposu, 7×7 geçiş matrisi, kaynak allowlist, `CALIBRATING` çıkışında otomatik `deos_cal_abort_for_node()`, `deos_state_on_critical_fault()` (spam korumalı tek seferlik acil broadcast), unicast/broadcast `GET_STATE` ve `SET_STATE` işleyicileri, `deos_get_local_node_state()` implementasyonu.
- **[MODIFY] `include/deos/deos_fault.h` & `src/deos_fault.c`**: `deos_fault_has_active_critical[_for_node]()` eklendi; `deos_fault_raise_for_node()` içinde `k_mutex_unlock()` sonrası `DEOS_FAULT_SEVERITY_CRITICAL` için `deos_state_on_critical_fault()` tetiklemesi eklendi.
- **[MODIFY] `src/deos_network.c`**: Eski bağımsız `local_node_states[]` dizisi kaldırıldı; artık tüm abone Heartbeat yayınları doğrudan `deos_state` içindeki gerçek anlık durumu raporlar.
- **[MODIFY] `src/deos_dispatch.c`**: `DEOS_CMD_SYSTEM_GET_STATE` (`REQUEST`) ve `DEOS_CMD_SYSTEM_SET_STATE` (`COMMAND` & `REQUEST`) otomatik olarak `deos_state_handle_*` fonksiyonlarına yönlendirildi.
- **[MODIFY] `src/deos_core.c` & `src/deos_internal.h` & `CMakeLists.txt`**: `deos_init()` içine `deos_state_init()` eklendi, `src/deos_state.c` derlemeye dahil edildi.
- **[MODIFY] `src/deos_cal.c`**: Özel `state_provider` atanmayan düğümlerde varsayılan olarak `deos_state_get_for_node()` kontrolü eklendi (`ALL_AUTO` orkestratörü hariç).

### `DEUDEOS-Team/deos-firmware`
- **[MODIFY] `apps/main_node/src/MainApp.hpp` & `MainApp.cpp`**:
  - Manuel `atomic_t current_state`, `set_state_rx_callback` ve `get_state_rx_callback` kaldırıldı.
  - `GROUND_CONTROL`, `TEXTUAL`, `DIAG_TOOL`, `ROS_BRIDGE` allowlist'e eklendi; `main_state_validate_cb` (`ROS_BRIDGE` operatör kilidi + fiziksel E-STOP kilidi) ve `main_state_change_cb` (önce LED güncellemesi, `from_global_broadcast == false` ise `GLOBAL_BROADCAST` yayını) bağlandı.
  - E-STOP basılmasında `deos_fault_raise(DEOS_FAULT_ESTOP_TRIGGERED, DEOS_FAULT_SEVERITY_CRITICAL)`, bırakılmasında `deos_fault_set_inactive(DEOS_FAULT_ESTOP_TRIGGERED)` (Latched `SAFE`) uygulanıyor.
- **[MODIFY] `apps/main_node/src/network/NetworkMonitor.hpp` & `NetworkMonitor.cpp`**:
  - `update_heartbeat(MainApp&, ...)` içine kritik düğüm `FAULT`/`SAFE` bildirdiğinde sistemi derhal acil duruma yükselten split-brain koruması eklendi.
- **[MODIFY] `apps/traction/src/main.c`**:
  - Manuel `g_current_state`, `handle_set_state`, `handle_get_state` ve `traction_state_provider` kaldırıldı.
  - `MAIN_STM32` + `DIAG_TOOL` allowlist, `traction_state_change_cb` güç kesme kancası (`SAFE`/`FAULT`/`CALIBRATING`/`STANDBY`'da PWM %0) ve `SET_TARGET_SPEED` için `READY`/`ACTIVE` durum kontrolü eklendi.
- **[MODIFY] `apps/{main_node,traction,bms_gateway,dummy_can}/CMakeLists.txt`**: `../../lib/deos_core/src/deos_state.c` eklendi.
- **[MODIFY] `AI_CONTEXT.md`**: Yeni `deos_core` (`dbb2f1e`) ve `docs` (`acf2749`) snapshot hash'leri ile merkezi durum makinesi özeti güncellendi.

### `DEUDEOS-Team/deos-docs`
- **[MODIFY] `icd/ICD_Core_Architecture.tex` & `icd/ICD_Core_Architecture.pdf`**: 7×7 durum geçiş matrisi, iki adımlı sürüş güvenliği, `SAFE` vs `FAULT` ayrımı, otomatik `CRITICAL` fault yayını, kaynak allowlist ve split-brain yükseltme kuralları eklendi ve PDF yeniden derlendi.

---

## 5. Derleme ve Doğrulama Sonuçları

| Hedef | Komut | Sonuç | Bellek Kullanımı |
|---|---|---|---|
| `apps/main_node` (`nucleo_h563zi`) | `west build -b nucleo_h563zi apps/main_node -d build/main_node` | **Başarılı (0 hata)** | `FLASH: 221816 B (10.58%)`, `RAM: 88664 B (33.82%)` |
| `apps/traction` (`nucleo_h563zi`) | `west build -b nucleo_h563zi apps/traction -d build/traction` | **Başarılı (0 hata)** | `FLASH: 100792 B (4.81%)`, `RAM: 23728 B (9.05%)` |
| `ICD_Core_Architecture.tex` | `pdflatex -interaction=nonstopmode ICD_Core_Architecture.tex` | **Başarılı** | `248 KB PDF` |

---

## 6. Donanım / Saha Test Kontrol Listesi

1. **İki adımlı sürüş zinciri:** `ROS_BRIDGE` → `MAIN_STM32` `SET_STATE(READY)` gönder → `DEOS_RESULT_NOT_ALLOWED` dönmeli. `GROUND_CONTROL` / `DIAG_TOOL` ile `SET_STATE(READY)` → `SUCCESS`, ardından `ROS_BRIDGE` ile `SET_STATE(ACTIVE)` → `SUCCESS`.
2. **Yetkisiz kaynak testi:** `TRACTION`'a `ROS_BRIDGE` kaynağından `SET_STATE(ACTIVE)` → reddedilmeli; `SET_STATE(SAFE)` veya `SET_STATE(FAULT)` → acil istisna ile kabul edilip motor gücü kesilmeli.
3. **Latched E-STOP testi:** Mantar düğmeye bas → `SAFE` + `GLOBAL_BROADCAST`. Mantar düğmeyi çek → sistem **`SAFE`'te kalmalı**. Operatör `SET_STATE(STANDBY)` gönderdiğinde `STANDBY`'a dönmeli.
4. **`CRITICAL` fault ve kurtarma testi:** Uç düğümde `deos_fault_raise(id, DEOS_FAULT_SEVERITY_CRITICAL)` → tek seferlik `GLOBAL_BROADCAST SET_STATE(FAULT)` basılmalı; hata `ACTIVE`/`LATCHED` iken `SET_STATE(STANDBY)` reddedilmeli; `CLEAR_FAULTS` (veya `set_inactive`) sonrası `SET_STATE(STANDBY)` başarılı olmalı.
5. **Split-brain testi:** `MAIN_STM32` ilk `FAULT` broadcast'ini almasa bile, uç düğümün Heartbeat'te `FAULT` bildirmesiyle `NetworkMonitor` üzerinden tüm ağın `FAULT`'a yakınsadığı doğrulanmalı.
