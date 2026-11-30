# DEOS Merkezi Durum Makinesi (`deos_state`) — Tasarım ve Uygulama Planı (v3)

## Amaç ve Kapsam

Bu plan, tüm DEOS düğümleri için tek bir standart durum makinesini **`deos-core` (`deos_state.h/.c`)** içine taşıyarak:
- İki adımlı güvenlik zincirini (`STANDBY → READY → ACTIVE`) ve `STANDBY → CALIBRATING` kurallarını çekirdek seviyesinde zorunlu kılmayı,
- **`SAFE`** (E-STOP / operatör / watchdog) ile **`FAULT`** (donanım / alt-sistem `CRITICAL` arızası) durumlarını net biçimde ayırmayı,
- Herhangi bir düğümde `DEOS_FAULT_SEVERITY_CRITICAL` yükseltildiğinde ekstra bir API'ye gerek kalmadan otomatik yerel güç kesimi + `GLOBAL_BROADCAST` yapılmasını,
- Her düğümde **yapılandırılabilir yetkili kaynak listesi (source allowlist)** ile `SET_STATE` güvenliğini yönetmeyi,
- **Latched `SAFE`/`FAULT`** ve **`NetworkMonitor` fail-safe yükseltme** kurallarıyla split-brain veya kazara uyanma risklerini sıfırlamayı hedefler.

> [!NOTE]
> **Git Kuralı:** Tüm geliştirme `main` branch'i üzerinde yapılacak; her önemli adımda yerel atomik commit atılacak ve **açık onayınız olmadan `git push` yapılmayacaktır.**

---

## 1. DEOS Durum Makinesi Diyagramı

```mermaid
stateDiagram-v2
    [*] --> INIT : Enerji / Reset

    INIT --> STANDBY : Boot & NVS yükleme tamam
    INIT --> SAFE : Boot sırasında E-STOP aktif
    INIT --> FAULT : Donanım / CAN init hatası

    STANDBY --> READY : Operatör onayı (Ground Control / Textual / Diag; ROS_BRIDGE red)
    STANDBY --> CALIBRATING : Kalibrasyon başlatma (Hız=0, E-STOP=0)
    STANDBY --> SAFE : E-STOP / Operatör Acil Durdurma / Watchdog
    STANDBY --> FAULT : Herhangi bir düğümden CRITICAL arıza

    CALIBRATING --> STANDBY : Kalibrasyon bitti veya iptal (ABORT)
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

    SAFE --> STANDBY : Latched! E-STOP serbest + Yetkili operatör SET_STATE(STANDBY)
    SAFE --> FAULT : SAFE iken CRITICAL donanım arızası

    FAULT --> STANDBY : Arıza giderildi + CLEAR_FAULTS + E-STOP serbest + Yetkili operatör SET_STATE(STANDBY)
    FAULT --> SAFE : E-STOP basıldı
```

---

## 2. Tam Geçiş Matrisi (7×7 Transition Table)

| Mevcut \ Hedef | `INIT` | `STANDBY` | `READY` | `ACTIVE` | `CALIBRATING` | `SAFE` | `FAULT` |
|---|:---:|:---:|:---:|:---:|:---:|:---:|:---:|
| **`INIT` (`0x00`)** | — | ✅ | ❌ | ❌ | ❌ | ✅ | ✅ |
| **`STANDBY` (`0x01`)** | ❌ | — | ✅ *(1)* | ❌ | ✅ *(2)* | ✅ | ✅ |
| **`READY` (`0x02`)** | ❌ | ✅ | — | ✅ *(3)* | ❌ | ✅ | ✅ |
| **`ACTIVE` (`0x03`)** | ❌ | ✅ | ✅ | — | ❌ | ✅ | ✅ |
| **`CALIBRATING` (`0x04`)** | ❌ | ✅ *(4)* | ❌ | ❌ | — | ✅ *(4)* | ✅ *(4)* |
| **`SAFE` (`0x05`)** | ❌ | ✅ *(5)* | ❌ | ❌ | ❌ | — | ✅ |
| **`FAULT` (`0x06`)** | ❌ | ✅ *(6)* | ❌ | ❌ | ❌ | ✅ | — |

**Geçiş Ön Koşulları:**
1. **`STANDBY → READY` (Operatör Kilidi):** `MAIN_STM32` üzerindeki `on_validate` kancası **`DEOS_NODE_ROS_BRIDGE (0x04)` kaynağından gelen `STANDBY → READY` taleplerini reddeder (`DEOS_RESULT_NOT_ALLOWED`)**. Yalnızca operatör arayüzleri (`GROUND_CONTROL`, `TEXTUAL`, `DIAG_TOOL`) bu geçişi yapabilir.
2. **`STANDBY → CALIBRATING`:** E-STOP aktif olmamalı, araç hızı `0` olmalıdır.
3. **`READY → ACTIVE`:** `ROS_BRIDGE` yalnızca sistem `READY` durumundayken sürüşü (`ACTIVE`) başlatabilir.
4. **`CALIBRATING` çıkışı:** `deos-core` otomatik olarak `deos_cal_abort_for_node()` çağırır.
5. **`SAFE → STANDBY` (Latched `SAFE`):** Fiziksel E-STOP mantar düğmesini geri çekmek sistemi **ASLA tek başına `STANDBY`'a döndürmez**. E-STOP serbest olmalı VE yetkili operatör (`ROS_BRIDGE` hariç) bilinçli `SET_STATE(STANDBY)` göndermelidir.
6. **`FAULT → STANDBY` (Latched `FAULT`):** Kritik arıza giderilmiş, `CLEAR_FAULTS` yapılmış, E-STOP serbest ve yetkili operatör `SET_STATE(STANDBY)` göndermiş olmalıdır.

---

## 3. Severity → State Eşlemesi (`SAFE` vs `FAULT`)

| Fault Severity (`deos_icd.h`) | State Etkisi | Açıklama |
|---|---|---|
| **`INFO (0x01)`** | Değişmez | Teşhis / bilgilendirme kaydı. |
| **`WARNING (0x02)`** | Değişmez | Uyarı / kısıtlama (ör. `CAL_UNCALIBRATED`; `READY` ön koşulunu engelleyebilir). |
| **`ERROR (0x03)`** | Değişmez | İşlevsel hata (ör. `CAL_TIMEOUT`, `STORAGE_ERROR`; ilgili işlem reddedilir). |
| **`CRITICAL (0x04)` — E-STOP** | **Otomatik `DEOS_STATE_SAFE`** | `DEOS_FAULT_ESTOP_TRIGGERED` veya operatör/watchdog acil durdurma → kırmızı + 4 Hz dörtlü. |
| **`CRITICAL (0x04)` — Alt Sistem** | **Otomatik `DEOS_STATE_FAULT`** | `BMS_PACK_OVERVOLTAGE`, fren kaybı, `CAL_OVERCURRENT`, `CAN_BUS_OFF` → polis çakarı 5 Hz. |

> [!IMPORTANT]
> **Tek API (`deos_fault_raise`) — Ayrı Emergency Fonksiyonuna Gerek Yok:**
> Herhangi bir düğüm `deos_fault_raise(fault_id, DEOS_FAULT_SEVERITY_CRITICAL)` çağırdığında `deos-core` frame yapısını hiç değiştirmeden otomatik olarak:
> 1. Arızayı fault tablosuna kaydeder *(ilk kök sebep `fault_id` + zaman damgası)*.
> 2. **Deadlock Koruması:** `fault_lock` mutex'ini serbest bıraktıktan sonra durum geçişini yapar.
> 3. Yerel düğümü anında hedef acil duruma (`DEOS_FAULT_ESTOP_TRIGGERED` ise `SAFE`, diğer tüm `CRITICAL` arızalarda `FAULT`) geçirir → anında PWM %0 / güç kesimi.
> 4. **CAN/LoRa Spam Koruması:** Düğüm o acil duruma **yeni geçiyorsa (tek sefer)** `DEOS_PRIO_EMERGENCY` + `DEOS_NODE_GLOBAL_BROADCAST` ile standart 1 byte `SET_STATE(FAULT/SAFE)` yayınlar. Aynı döngü saniyede 100 kez `deos_fault_raise(CRITICAL)` çağırsa bile ağ fırtınası oluşmaz.

---

## 4. Yetkili Kaynak Listesi (Allowlist) ve Split-Brain Koruması

### A. Yapılandırılabilir Kaynak Yetkilendirmesi
- **Uç düğümler (`traction`, `steering`, `brake`, `bms_gateway`) — Başlangıç listesi:**
  - `DEOS_NODE_MAIN_STM32 (0x03)` ve `DEOS_NODE_DIAG_TOOL (0xF0)` *(tek satırla genişletilebilir/daraltılabilir)*.
- **`MAIN_STM32 (0x03)` — Başlangıç listesi:**
  - `DEOS_NODE_GROUND_CONTROL (0x02)`, `DEOS_NODE_TEXTUAL (0x01)`, `DEOS_NODE_DIAG_TOOL (0xF0)`, `DEOS_NODE_ROS_BRIDGE (0x04)` *(`on_validate` ile `ROS_BRIDGE`'e `STANDBY → READY` ve `SAFE/FAULT → STANDBY` yasaklı)*.
- **Acil Durum İstisnası:**
  - **`→ SAFE` ve `→ FAULT` (Giriş):** Herhangi bir geçerli düğüm (`source != DEOS_NODE_INVALID`) allowlist'te olmasa bile acil durdurma geçişini tetikleyebilir.
  - **`SAFE/FAULT → STANDBY` (Çıkış):** Kesinlikle istisna yoktur — yalnızca yetkili kaynaklar ve tüm ön koşullar sağlandığında mümkündür.

### B. `NetworkMonitor` Fail-Safe Yükseltme (Split-Brain Koruması)
Bir uç düğümün ilk `GLOBAL_BROADCAST SET_STATE(FAULT)` yayını CAN paraziti nedeniyle `MAIN_STM32` tarafından kaçırılsa bile:

```mermaid
sequenceDiagram
    participant BRK as BRAKE (0x12)
    participant TRAC as TRACTION (0x10)
    participant MAIN as MAIN_STM32 (0x03)
    participant STR as STEERING (0x11)

    Note over BRK: CRITICAL fault -> FAULT
    BRK-xMAIN: GLOBAL_BROADCAST SET_STATE(FAULT) (kaçırıldı!)
    BRK->>TRAC: GLOBAL_BROADCAST SET_STATE(FAULT) -> TRAC=FAULT
    Note over MAIN,STR: MAIN ve STEERING hâlâ ACTIVE (split-brain riski)
    BRK->>MAIN: HEARTBEAT (state=FAULT)
    Note over MAIN: NetworkMonitor Fail-Safe Yükseltme!<br/>BRK'yi ACTIVE'e zorlamak yerine MAIN=FAULT olur
    MAIN->>STR: GLOBAL_BROADCAST SET_STATE(FAULT)
    STR->>STR: STEERING=FAULT (tüm araç güvenli duruma yakınsar)
```

- `NetworkMonitor::update_heartbeat()` içinde kritik bir düğüm `DEOS_STATE_FAULT` bildiriyorsa ve `MAIN_STM32` henüz `FAULT` değilse, `MAIN_STM32` o düğümü geri zorlamak yerine **kendisi derhal `DEOS_STATE_FAULT`'a geçer** ve tüm ağa `GLOBAL_BROADCAST` basar.
- Kritik bir düğüm `DEOS_STATE_SAFE` bildiriyorsa ve `MAIN_STM32` `ACTIVE`/`READY`/`CALIBRATING` durumundaysa, `MAIN_STM32` kendisi `DEOS_STATE_SAFE`'e geçer ve tüm ağı `SAFE` yapar.

---

## Önerilen Değişiklikler

### 1. `DEUDEOS-Team/deos-core` (`~/DEOS/kutuphaneler/deos-core`)

#### [NEW] `include/deos/deos_state.h`
```c
#define DEOS_STATE_MAX_ALLOWED_SOURCES 8

typedef int (*deos_state_validate_fn_t)(deos_state_t current_state,
                                        deos_state_t requested_state,
                                        deos_node_id_t requester,
                                        void *ctx);

typedef void (*deos_state_change_fn_t)(deos_state_t old_state,
                                       deos_state_t new_state,
                                       deos_node_id_t requester,
                                       bool from_global_broadcast,
                                       void *ctx);

deos_state_t deos_state_get(void);
deos_state_t deos_state_get_for_node(deos_node_id_t local_node);
bool deos_state_is_transition_allowed(deos_state_t from, deos_state_t to);

int deos_state_set(deos_state_t new_state);
int deos_state_set_for_node(deos_node_id_t local_node, deos_state_t new_state);

int deos_state_allow_source(deos_node_id_t source_node);
int deos_state_allow_source_for_node(deos_node_id_t local_node, deos_node_id_t source_node);
int deos_state_clear_allowed_sources(void);
int deos_state_clear_allowed_sources_for_node(deos_node_id_t local_node);
bool deos_state_is_source_allowed(deos_node_id_t local_node,
                                  deos_node_id_t source_node,
                                  deos_state_t requested_state);

int deos_state_set_callbacks(deos_state_validate_fn_t on_validate,
                             deos_state_change_fn_t on_change,
                             void *ctx);
int deos_state_set_callbacks_for_node(deos_node_id_t local_node,
                                      deos_state_validate_fn_t on_validate,
                                      deos_state_change_fn_t on_change,
                                      void *ctx);
```

#### [NEW] `src/deos_state.c`
- Her yerel düğüm için `atomic_t` durum kaydı (başlangıç `DEOS_STATE_INIT`) ve `allowed_sources[8]` tablosu.
- 7×7 geçiş matrisi doğrulaması, `SAFE`/`FAULT` giriş istisnası, `CALIBRATING` çıkışında otomatik `deos_cal_abort_for_node()`.
- `deos_dispatch_local()` üzerinden otomatik `GET_STATE` (`REQUEST`) ve `SET_STATE` (`COMMAND`/`REQUEST`) işleme (broadcast `SET_STATE`'te ağ fırtınasını önlemek için `RESPONSE` sadece unicast isteklere dönülür).
- `deos_internal.h` içindeki `deos_get_local_node_state()` fonksiyonunun gerçek implementasyonu.

#### [MODIFY] `src/deos_fault.c`, `src/deos_core.c`, `src/deos_dispatch.c`, `src/deos_cal.c`, `src/deos_internal.h`, `CMakeLists.txt`
- `deos_fault_raise_for_node()`: `fault_lock` bırakıldıktan sonra `severity == DEOS_FAULT_SEVERITY_CRITICAL` ise otomatik `FAULT` (E-STOP için `SAFE`) geçişi + ilk geçişte tek seferlik `DEOS_PRIO_EMERGENCY` `GLOBAL_BROADCAST`.
- `deos_init()` içinde `deos_state_init()` çağrılır.
- `deos_cal.c` özel `state_provider` verilmemişse doğrudan `deos_state_get_for_node()` okur.

---

### 2. `DEUDEOS-Team/deos-firmware`

#### [MODIFY] `apps/main_node/src/MainApp.hpp` & `MainApp.cpp`
- Yetkili kaynaklar: `GROUND_CONTROL`, `TEXTUAL`, `DIAG_TOOL`, `ROS_BRIDGE`.
- `on_validate`: `ROS_BRIDGE` için `STANDBY → READY` ve `SAFE/FAULT → STANDBY` reddedilir; E-STOP basılıyken `SAFE/FAULT → STANDBY` ve `STANDBY → CALIBRATING` reddedilir.
- `on_change`: Önce LED güncellenir; `from_global_broadcast == false` ise `DEOS_NODE_GLOBAL_BROADCAST` ile yayınlanır.
- E-STOP basıldığında: `deos_fault_raise(DEOS_FAULT_ESTOP_TRIGGERED, DEOS_FAULT_SEVERITY_CRITICAL)` çağrılır.
- E-STOP bırakıldığında (**Latched `SAFE`**): `deos_fault_set_inactive(DEOS_FAULT_ESTOP_TRIGGERED)` yapılır, **otomatik `STANDBY`'a dönülmez** — operatörün bilinçli `SET_STATE(STANDBY)` komutu beklenir.

#### [MODIFY] `apps/main_node/src/network/NetworkMonitor.hpp` & `NetworkMonitor.cpp`
- `update_heartbeat()` içine **Fail-Safe Yükseltme** kuralı eklenir: kritik düğüm `FAULT` (veya `SAFE`) bildiriyorsa `MAIN_STM32` o düğümü geri zorlamak yerine kendisi `FAULT` (veya `SAFE`) durumuna geçer.

#### [MODIFY] `apps/traction/src/main.c`
- Yetkili kaynaklar: `DEOS_NODE_MAIN_STM32` ve `DEOS_NODE_DIAG_TOOL`.
- Elle tutulan `g_current_state`, `handle_set_state`, `handle_get_state` kaldırılıp `deos_state_set_callbacks()` bağlanır.

#### [MODIFY] `apps/*/CMakeLists.txt` & `AI_CONTEXT.md`
- `deos_state.c` tüm `deos_core` kullanan uygulamalara eklenir ve `AI_CONTEXT.md` güncellenir.

---

### 3. `DEUDEOS-Team/deos-docs`

#### [MODIFY] `icd/ICD_Core_Architecture.tex`
- 7×7 durum geçiş matrisi, `SAFE` vs `FAULT` ayrımı, Latched reset kuralı, kaynak allowlist ve `NetworkMonitor` fail-safe yükseltme kuralları dokümante edilip PDF derlenir.

---

## Doğrulama Planı

### Otomatik Derleme
```bash
west build -b nucleo_h563zi apps/main_node -d build/main_node
west build -b nucleo_h563zi apps/traction -d build/traction
```

### Senaryo Doğrulaması
1. `ROS_BRIDGE` → `MAIN_STM32`: `STANDBY → READY` reddi (`NOT_ALLOWED`); operatör (`GROUND_CONTROL`/`DIAG_TOOL`) ile `STANDBY → READY` (`SUCCESS`), ardından `ROS_BRIDGE` ile `READY → ACTIVE` (`SUCCESS`).
2. Uç düğümde `deos_fault_raise(DEOS_FAULT_BMS_PACK_OVERVOLTAGE, DEOS_FAULT_SEVERITY_CRITICAL)` → tek seferlik `GLOBAL_BROADCAST SET_STATE(FAULT)` + spam koruması + kök sebep fault kaydı.
3. E-STOP bas → `SAFE`; E-STOP çek → **hâlâ `SAFE`** (Latched); operatör `SET_STATE(STANDBY)` → `STANDBY`.
4. `MAIN_STM32` ilk `FAULT` broadcast'ini kaçırsa bile, uç düğüm Heartbeat'te `FAULT` bildirdiğinde `NetworkMonitor` fail-safe yükseltmesiyle tüm ağın `FAULT`'a yakınsaması.
