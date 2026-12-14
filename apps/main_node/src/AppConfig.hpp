#pragma once

#include <deos/deos_icd.h>
#include <deos/deos_state.h>
#include <vehicle/safety_config.h>
#include <stddef.h>
#include <stdint.h>

/**
 * @file AppConfig.hpp
 * @brief Main Node (STM32H563ZI) merkezi sistem ve zamanlama sabitleri.
 *
 * Yalnizca sistem seviyesinde ayarlanabilir operasyonel parametreleri
 * (dongu periyodu, dugum bazli heartbeat/watchdog profilleri, otonomi
 * zaman asimi ve Ethernet/UDP uc nokta bilgileri) tek bir merkezde toplar.
 * Donanima ozgu sinif-ici detaylar (GPIO pinleri, UART halka tampon
 * boyutlari, IMU kalibrasyon ornek sayisi vb.) ilgili siniflarin icinde
 * kapsullenmis olarak kalir.
 */
namespace AppConfig {

/* ========================================================================= *
 *  Ana Dongu & Donanim Watchdog (STM32 IWDG)
 * ========================================================================= */

/**
 * @brief MainApp ana kontrol dongusunun uyanma periyodu [ms].
 *
 * E-STOP polling yedegi, ECU/otonomi watchdog denetimleri, LED durum
 * animasyonu ve donanim watchdog beslemesi icin temel zaman tabanidir.
 * E-STOP EXTI kesmesi bu periyodu beklemeden donguyu aninda uyandirir.
 */
inline constexpr uint32_t kMainLoopPeriodMs = 10U;

/**
 * @brief STM32 IWDG donanim watchdog zaman asimi [ms].
 *
 * Ana kontrol dongusu donar veya deadlock'a girerse MCU bu sure sonunda
 * otomatik olarak resetlenir.
 */
inline constexpr uint32_t kHardwareWatchdogTimeoutMs = 500U;

/* ========================================================================= *
 *  CAN-FD ECU Ortak Kesif / Abonelik / Kurtarma Protokol Sureleri
 * ========================================================================= */

/**
 * @brief Boot/kesif (DISCOVERING) asamasinda GET_STATE yoklama araligi [ms].
 *
 * Henuz yanit vermemis ECU'ya duzenli olarak GET_STATE gonderme suresidir.
 * Dugumler arasi kademeli (staggered) zamanlama ile CAN hattinda ani yuk
 * olusmasini engeller.
 */
inline constexpr int64_t kEcuDiscoveryPollMs = 500;

/**
 * @brief SUBSCRIBE isteginden sonra ACK (RESPONSE) bekleme zaman asimi [ms].
 *
 * ECU bu sure icinde DEOS_RESULT_SUCCESS ile yanit donmezse abonelik
 * istegi tekrarlanir.
 */
inline constexpr int64_t kEcuSubscribeAckTimeoutMs = 250;

/**
 * @brief Ardisik SUBSCRIBE denemeleri arasindaki minimum bekleme (rate-limit)
 * [ms].
 *
 * Bir ECU boot sirasinda arka arkaya birden fazla heartbeat gonderse bile
 * Main Node'un SUBSCRIBE seli (flood) uretmesini engeller.
 */
inline constexpr int64_t kEcuSubscribeMinRetryMs = 150;

/**
 * @brief RECOVERING asamasinda ECU'ya gonderilen GET_STATE yoklama araligi
 * [ms].
 *
 * Watchdog dustukten sonra kurtarma penceresi boyunca ECU'nun canliligini
 * dogrulamak icin gonderilen aktif GET_STATE yoklamalarinin araligidir.
 */
inline constexpr int64_t kEcuRecoveryProbeIntervalMs = 150;

/* ========================================================================= *
 *  Dugum Bazli CAN-FD ECU Heartbeat & Watchdog Profilleri
 *
 *  Her kritik ECU icin tepki hizi gereksinimine gore ayri heartbeat periyodu,
 *  watchdog esigi ve kurtarma penceresi tanimlanir:
 *    - heartbeat_interval_ms: ECU'dan SUBSCRIBE ile istenen yayin araligi.
 *    - watchdog_timeout_ms:   Sessizlik suresi asildiginda RECOVERING baslar
 *                             (en az 3x heartbeat + jitter payi onerilir).
 *    - recovery_window_ms:    RECOVERING asamasinda CRITICAL FAULT oncesi
 *                             ECU'ya taninan son kurtarma penceresi.
 * ========================================================================= */

/** @brief BMS_MAIN heartbeat abonelik periyodu [ms] (ana batarya yonetimi). */
inline constexpr uint16_t kBmsMainHeartbeatIntervalMs = 450U;
/** @brief BMS_MAIN sessizlik (watchdog) zaman asimi [ms]. */
inline constexpr int64_t kBmsMainWatchdogTimeoutMs = 1400;
/** @brief BMS_MAIN RECOVERING kurtarma penceresi [ms]. */
inline constexpr int64_t kBmsMainRecoveryWindowMs = 600;

/** @brief BMS_AUX heartbeat abonelik periyodu [ms] (yardimci batarya yonetimi).
 */
inline constexpr uint16_t kBmsAuxHeartbeatIntervalMs = 450U;
/** @brief BMS_AUX sessizlik (watchdog) zaman asimi [ms]. */
inline constexpr int64_t kBmsAuxWatchdogTimeoutMs = 1400;
/** @brief BMS_AUX RECOVERING kurtarma penceresi [ms]. */
inline constexpr int64_t kBmsAuxRecoveryWindowMs = 600;

/** @brief TRACTION heartbeat abonelik periyodu [ms] (tahrik aktuatoru). */
inline constexpr uint16_t kTractionHeartbeatIntervalMs = 200U;
/** @brief TRACTION sessizlik (watchdog) zaman asimi [ms]. */
inline constexpr int64_t kTractionWatchdogTimeoutMs = 650;
/** @brief TRACTION RECOVERING kurtarma penceresi [ms]. */
inline constexpr int64_t kTractionRecoveryWindowMs = 500;

/** @brief BRAKE heartbeat abonelik periyodu [ms] (fren aktuatoru). */
inline constexpr uint16_t kBrakeHeartbeatIntervalMs = 200U;
/** @brief BRAKE sessizlik (watchdog) zaman asimi [ms]. */
inline constexpr int64_t kBrakeWatchdogTimeoutMs = 650;
/** @brief BRAKE RECOVERING kurtarma penceresi [ms]. */
inline constexpr int64_t kBrakeRecoveryWindowMs = 500;

/** @brief STEERING heartbeat abonelik periyodu [ms] (direksiyon aktuatoru). */
inline constexpr uint16_t kSteeringHeartbeatIntervalMs = 200U;
/** @brief STEERING sessizlik (watchdog) zaman asimi [ms]. */
inline constexpr int64_t kSteeringWatchdogTimeoutMs = 650;
/** @brief STEERING RECOVERING kurtarma penceresi [ms]. */
inline constexpr int64_t kSteeringRecoveryWindowMs = 500;

/**
 * @brief Tek bir kritik ECU icin abonelik ve watchdog zamanlama profili.
 */
struct EcuMonitoringProfile {
  deos_node_id_t node_id;         /**< Denetlenen kritik ECU dugum kimligi */
  uint16_t heartbeat_interval_ms; /**< SUBSCRIBE(HEARTBEAT) ile istenen yayin
                                     periyodu [ms] */
  int64_t
      watchdog_timeout_ms; /**< SUBSCRIBED sessizlik esigi -> RECOVERING [ms] */
  int64_t recovery_window_ms; /**< RECOVERING kurtarma penceresi -> CRITICAL
                                 FAULT [ms] */
};

/**
 * @brief NodeSupervisor tarafindan denetlenen tum kritik ECU'larin tek kaynak
 * tablosu.
 *
 * Yeni bir kritik ECU eklemek veya mevcut bir ECU'nun periyodunu degistirmek
 * icin yalnizca yukaridaki sabitleri ve bu tabloyu guncellemek yeterlidir.
 */
inline constexpr EcuMonitoringProfile kCriticalEcuProfiles[] = {
    {
        .node_id = DEOS_NODE_BMS_MAIN,
        .heartbeat_interval_ms = kBmsMainHeartbeatIntervalMs,
        .watchdog_timeout_ms = kBmsMainWatchdogTimeoutMs,
        .recovery_window_ms = kBmsMainRecoveryWindowMs,
    },
    {
        .node_id = DEOS_NODE_BMS_AUX,
        .heartbeat_interval_ms = kBmsAuxHeartbeatIntervalMs,
        .watchdog_timeout_ms = kBmsAuxWatchdogTimeoutMs,
        .recovery_window_ms = kBmsAuxRecoveryWindowMs,
    },
    {
        .node_id = DEOS_NODE_TRACTION,
        .heartbeat_interval_ms = kTractionHeartbeatIntervalMs,
        .watchdog_timeout_ms = kTractionWatchdogTimeoutMs,
        .recovery_window_ms = kTractionRecoveryWindowMs,
    },
    {
        .node_id = DEOS_NODE_BRAKE,
        .heartbeat_interval_ms = kBrakeHeartbeatIntervalMs,
        .watchdog_timeout_ms = kBrakeWatchdogTimeoutMs,
        .recovery_window_ms = kBrakeRecoveryWindowMs,
    },
    {
        .node_id = DEOS_NODE_STEERING,
        .heartbeat_interval_ms = kSteeringHeartbeatIntervalMs,
        .watchdog_timeout_ms = kSteeringWatchdogTimeoutMs,
        .recovery_window_ms = kSteeringRecoveryWindowMs,
    },
};

/** @brief Denetlenen toplam kritik ECU sayisi (tablodan otomatik hesaplanir).
 */
inline constexpr size_t kCriticalEcuCount =
    sizeof(kCriticalEcuProfiles) / sizeof(kCriticalEcuProfiles[0]);

/* ========================================================================= *
 *  Fiziksel E-STOP Sahipligi (SAFE Durum Yetki Listesi)
 *
 *  Tek dogruluk kaynagi apps/common/include/vehicle/safety_config.h icindeki
 *  DEOS_VEHICLE_ESTOP_OWNERS makrosudur; tum ECU'lar ayni listeden beslenir.
 * ========================================================================= */

inline constexpr deos_node_id_t kEstopOwnerNodes[] = DEOS_VEHICLE_ESTOP_OWNERS;

inline constexpr size_t kEstopOwnerCount =
    sizeof(kEstopOwnerNodes) / sizeof(kEstopOwnerNodes[0]);

constexpr bool is_estop_owner_node(deos_node_id_t node_id) {
  for (size_t i = 0U; i < kEstopOwnerCount; i++) {
    if (kEstopOwnerNodes[i] == node_id) {
      return true;
    }
  }
  return false;
}

/** @brief MAIN_STM32 uzerinde yerel fiziksel E-STOP butonu aktif mi? */
inline constexpr bool kMainHasLocalEstop =
    is_estop_owner_node(DEOS_NODE_MAIN_STM32);

/* ========================================================================= *
 *  Arac Calisma Modu & Otonomi (ROS 2 Bridge) Canlilik Denetimi
 * ========================================================================= */

/**
 * @brief Arac acilisinda varsayilan ICD calisma modu (guvenli varsayilan: MANUAL).
 *
 * Operator SET_MODE ile AUTONOMOUS, MANUAL, NORMAL, SERVICE veya TEST modunu
 * acikca secer; sistem paket icerigine bakarak mod tahmini yapmaz.
 */
inline constexpr deos_mode_t kDefaultVehicleMode = DEOS_MODE_MANUAL;

/**
 * @brief AUTONOMOUS modda ACTIVE durumundayken ROS_BRIDGE canlilik zaman asimi [ms].
 *
 * Arac AUTONOMOUS modda ve DEOS_STATE_ACTIVE durumundayken ROS_BRIDGE'den bu
 * sure boyunca wire-gecerli, taklit edilmemis herhangi bir DEOS mesaji veya
 * HEARTBEAT gelmezse DEOS_FAULT_AUTONOMY_TIMEOUT (CRITICAL) yukseltilir.
 */
inline constexpr int64_t kAutonomyActiveTimeoutMs = 500;

/**
 * @brief AUTONOMOUS modda READY -> ACTIVE giris kapisi ve MANUAL modda
 * RPi baglanti yoklugu (non-critical ERROR) icin canlilik zaman asimi [ms].
 *
 * Nominal ICD HEARTBEAT periyodu (1000 ms) + ag jitter payi gozetilerek
 * belirlenmistir.
 */
inline constexpr int64_t kAutonomyReadyTimeoutMs = 1500;

/* ========================================================================= *
 *  Ethernet / UDP Haberlesme Uc Noktalari (Raspberry Pi)
 * ========================================================================= */

/**
 * @brief Raspberry Pi (ROS 2 Bridge ve Textual TUI) sabit IPv4 adresi.
 *
 * Main Node'un statik IP'si prj.conf icinde tanimlidir. Her iki UDP kanali da
 * (Textual + ROS Bridge) bu hedefe bagli (connected) UDP soketi uzerinden
 * frame gonderir.
 */
inline constexpr const char *kRpiPeerIpv4 = "192.168.1.20";

/**
 * @brief Textual TUI / yer kontrol haberlesmesi icin UDP port numarasi.
 */
inline constexpr uint16_t kTextualUdpPort = 5000U;

/**
 * @brief ROS 2 otonomi koprusu (deos-ros2-bridge) icin UDP port numarasi.
 */
inline constexpr uint16_t kRosBridgeUdpPort = 5001U;

/**
 * @brief Connected UDP soketleri icin TX zaman asimi (SO_SNDTIMEO)
 * [mikrosaniye].
 *
 * Ethernet kablosu koptugunda veya ARP cozumlemesi geciktiginde send()
 * cagrisinin TX thread'ini uzun sure bloklamasini onler.
 */
inline constexpr long kUdpSendTimeoutUs = 50000L;

/* ========================================================================= *
 *  Derleme Zamani Tutarlilik Denetimleri (Compile-Time Invariants)
 * ========================================================================= */

constexpr bool validate_ecu_profiles() {
  for (size_t i = 0; i < kCriticalEcuCount; i++) {
    const auto &p = kCriticalEcuProfiles[i];
    if (p.heartbeat_interval_ms == 0U) {
      return false;
    }
    if (p.watchdog_timeout_ms <
        (static_cast<int64_t>(p.heartbeat_interval_ms) * 3)) {
      return false;
    }
    if (p.recovery_window_ms <= kEcuRecoveryProbeIntervalMs) {
      return false;
    }
  }
  return true;
}

constexpr bool is_critical_ecu_node(deos_node_id_t node_id) {
  for (size_t i = 0U; i < kCriticalEcuCount; i++) {
    if (kCriticalEcuProfiles[i].node_id == node_id) {
      return true;
    }
  }
  return false;
}

constexpr bool validate_estop_owners() {
  if (kEstopOwnerCount == 0U) {
    return false;
  }
  size_t remote_count = 0U;
  for (size_t i = 0U; i < kEstopOwnerCount; i++) {
    const deos_node_id_t id = kEstopOwnerNodes[i];
    if (id == DEOS_NODE_INVALID || id == DEOS_NODE_CAN_BROADCAST ||
        id == DEOS_NODE_GLOBAL_BROADCAST) {
      return false;
    }
    for (size_t j = i + 1U; j < kEstopOwnerCount; j++) {
      if (kEstopOwnerNodes[j] == id) {
        return false;
      }
    }
    if (id != DEOS_NODE_MAIN_STM32) {
      /* Remote E-STOP owner must be supervised as a critical ECU so arming is blocked if offline */
      if (!is_critical_ecu_node(id)) {
        return false;
      }
      remote_count++;
    }
  }
  return remote_count <= DEOS_STATE_MAX_SAFE_SOURCES;
}

static_assert(kCriticalEcuCount > 0U,
              "At least one critical ECU profile must be configured");
static_assert(validate_estop_owners(),
              "E-STOP owners must be unique valid nodes and every remote E-STOP owner must be in kCriticalEcuProfiles");
static_assert(kHardwareWatchdogTimeoutMs > (kMainLoopPeriodMs * 10U),
              "IWDG timeout must provide ample margin over main loop period");
static_assert(validate_ecu_profiles(),
              "Every ECU profile must have hb > 0, watchdog >= 3x hb, and "
              "recovery > probe interval");
static_assert(
    kEcuSubscribeAckTimeoutMs >= kEcuSubscribeMinRetryMs,
    "Subscribe ACK timeout should not be shorter than retry rate-limit");

} // namespace AppConfig
