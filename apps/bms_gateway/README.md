# DEOS BMS Gateway (`apps/bms_gateway`)

DEOS BMS Gateway, DEOS **CAN-FD (500 kbps / 2 Mbps)** omurgası ile **Daly Smart BMS** donanımları (**Classic CAN 250 kbps**) arasında tam asenkron, thread-safe ve `DOC-ICD-NODE-BMS-012` (Protokol v1.2 / `0x12`) uyumlu köprü uygulamasıdır.

---

## Sistem Mimarisi ve Mantıksal Düğümler

Gateway tek bir STM32H5/H7 MCU üzerinde `deos_register_local_node()` ile **3 bağımsız DEOS düğümü** sunar:

| Node ID | Sembol | Desteklenen Servisler | Rol |
|---:|---|---|---|
| `0x30` | `DEOS_NODE_BMS_GATEWAY` | `SYSTEM`, `DIAGNOSTIC` | Fiziksel köprü, hat/iletişim sağlığı |
| `0x20` | `DEOS_NODE_BMS_MAIN` | `SYSTEM`, `BMS`, `DIAGNOSTIC` | Ana batarya mantıksal BMS düğümü (Daly Board `0x02`) |
| `0x21` | `DEOS_NODE_BMS_AUX` | `SYSTEM`, `BMS`, `DIAGNOSTIC` | Yardımcı batarya mantıksal BMS düğümü (Daly Board `0x01`) |

> Not: `DEOS_SERVICE_BMS (0x04)` yalnızca `BMS_MAIN` ve `BMS_AUX` üzerinde kayıtlıdır; `BMS_GATEWAY` üzerinde desteklenmez (`ICD_BMS` §2–§3).

### Modüler Kaynak Yapısı

```text
apps/bms_gateway/src/
├── AppConfig.hpp                  # Merkezi sabitler, Daly/ICD profilleri ve static_assert kontrolleri
├── main.cpp                       # Minimal Zephyr giriş noktası
├── BmsGatewayApp.hpp/.cpp         # Başlatma orkestratörü, DEOS handler'lar, state/reset ve yoklama
├── bms/
│   ├── BmsDevice.hpp/.cpp         # Mutex korumalı telemetri önbelleği, min/max, alarm ve comm WD
│   └── ListTransferScheduler.*    # Non-blocking 100 ms k_work_delayable liste aktarım motoru
├── daly/
│   ├── DalyProtocol.hpp           # Daly 29-bit Classic CAN ID ve veri yapıları
│   ├── DalyParser.hpp/.cpp        # 0x90/0x91/0x92/0x94/0x95/0x96/0x4D/0x4F/0x98 çözücü
│   └── DalyCanBus.hpp/.cpp        # fdcan2 asenkron RX/TX kuyrukları ve Bus-Off denetimi
├── io/
│   └── StatusLeds.hpp/.cpp        # Durum ve Daly bağlantı LED göstergeleri
└── system/
    └── HardwareWatchdog.hpp/.cpp  # STM32 IWDG (500 ms) ve hwinfo reset sebebi raporu
```

---

## Protokol Eşleme ve ICD Uyumu

| Daly CAN ID | Daly Verisi | DEOS Çıktısı | Not |
|---|---|---|---|
| `0x90` | Pack V / I / SOC | `DEOS_CMD_BMS_STATUS (0x02)` | Explicit little-endian 16-byte payload |
| `0x91` / `0x95` | Min/Max ve Hücre Voltajları | `DEOS_CMD_BMS_CELL_VOLTAGE (0x04)` | Aktif hücre dizisinden gerçek min/max hesaplama; 100 ms arayla 1-tabanlı liste + `0x00` `END_OF_LIST` |
| `0x92` / `0x96` | Min/Max ve NTC Sıcaklıkları | `DEOS_CMD_BMS_TEMPERATURE (0x06)` | `bms_temperature` max sensör ile güncellenir; 100 ms arayla 1-tabanlı liste + `0x00` `END_OF_LIST` |
| `0x94` | Status Info 1 | `cell_count`, `temperature_sensor_count` | Dinamik hücre ve sıcaklık sensörü sayısı |
| `0x4D` / `0x4F` | Balancing Durumu / Maskesi | `DEOS_CMD_BMS_BALANCING (0x08)` | 100 ms arayla 1-tabanlı liste + `{0x00, 0x00}` `END_OF_LIST` |
| `0x98` | Daly Alarm Bitleri | `0x0400`–`0x0408` BMS Fault'ları | İlgili `BMS_MAIN` / `BMS_AUX` kimliği altında yükseltilir |

### Durum Makinesi ve Güvenlik

- `BMS_GATEWAY`, açılışta `INIT -> STANDBY` geçişi yapar ve tek seferlik boot `HEARTBEAT` yayınlar.
- `BMS_MAIN` ve `BMS_AUX`, kendi fiziksel Daly kartından ilk geçerli telemetri gelene kadar `DEOS_STATE_INIT` durumunda bekler (fiziksel batarya yokken `main_node` aracı `READY` yapamaz); ilk geçerli pakette `STANDBY` durumuna geçip boot `HEARTBEAT` yayınlar.
- Çalışma sırasında çevrimiçi bir Daly bataryasıyla iletişim kesilirse (`kBmsCommTimeoutMs`), `BMS_GATEWAY` üzerinde `GW_MAIN_COMM_LOST` / `GW_AUX_COMM_LOST` (`ERROR`) ve ilgili BMS üzerinde `DEOS_FAULT_COMMUNICATION_TIMEOUT` (`CRITICAL`) yükseltilir.
- Hem `fdcan1` (`DEOS_FAULT_GW_FD_BUS_OFF`) hem `fdcan2` (`DEOS_FAULT_GW_CAN_BUS_OFF`) Bus-Off izlenir; `DEOS_FAULT_BMS_CELL_IMBALANCE (0x0406)` ve `DEOS_FAULT_BMS_INVALID_MEASUREMENT (0x0408)` otomatik denetlenir.

---

## Donanım ve Derleme

- **`fdcan1` (`deos-can` / `zephyr,can-primary`):** `PD0` (RX) / `PD1` (TX) — 500 kbps arbitration, 2 Mbps data (CAN-FD)
- **`fdcan2` (`daly-can`):** `PB5` (RX) / `PB6` (TX) — 250 kbps (Classic CAN)

```bash
source ~/zephyrproject/.venv/bin/activate

# NUCLEO-H563ZI (Debug)
west build -b nucleo_h563zi apps/bms_gateway -d build/bms_gateway --pristine

# NUCLEO-H563ZI (Release)
west build -b nucleo_h563zi apps/bms_gateway -d build/bms_gateway_release --pristine -- -DOVERLAY_CONFIG=prj_release.conf

# NUCLEO-H7A3ZI-Q
west build -b nucleo_h7a3zi_q apps/bms_gateway -d build/bms_gateway_h7 --pristine

# Yükleme
west flash -d build/bms_gateway
```
