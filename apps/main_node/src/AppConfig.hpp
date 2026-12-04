#pragma once

#include <deos/deos_icd.h>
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
 * 100 Hz (10 ms) dongu hizi; E-STOP polling yedegi, ECU/otonomi watchdog
 * denetimleri, LED durum animasyonu ve donanim watchdog beslemesi icin
 * temel zaman tabanidir. E-STOP EXTI kesmesi bu periyodu beklemeden
 * donguyu aninda uyandirir.
 */
inline constexpr uint32_t kMainLoopPeriodMs = 10U;

/**
 * @brief STM32 IWDG donanim watchdog zaman asimi [ms].
 *
 * Ana kontrol dongusu (10 ms periyot) donar veya deadlock'a girerse
 * MCU bu sure sonunda otomatik olarak resetlenir (50 dongu toleransi).
 */
inline constexpr uint32_t kHardwareWatchdogTimeoutMs = 500U;

/* ========================================================================= *
 *  CAN-FD ECU Ortak Kesif / Abonelik / Kurtarma Protokol Sureleri
 * ========================================================================= */

/**
 * @brief Boot/kesif (DISCOVERING) asamasinda GET_STATE yoklama araligi [ms].
 *
 * Henuz yanit vermemis ECU'ya duzenli olarak GET_STATE gonderme suresidir.
 * Agda bulunmayan bir dugumun boot sirasinda hatti gereksiz mesgul
 * etmemesi icin 2 Hz (500 ms) secilmistir (dugumler arasi kademeli/staggered).
 */
inline constexpr int64_t kEcuDiscoveryPollMs = 500;

/**
 * @brief SUBSCRIBE isteginden sonra ACK (RESPONSE) bekleme zaman asimi [ms].
 *
 * ECU bu sure icinde DEOS_RESULT_SUCCESS ile yanit donmezse abonelik
 * istegi tekrarlanir. Normal CAN-FD gidis-donus suresi <5 ms oldugu icin
 * 250 ms paket kaybina karsi hizli yeniden deneme saglar.
 */
inline constexpr int64_t kEcuSubscribeAckTimeoutMs = 250;

/**
 * @brief Ardisik SUBSCRIBE denemeleri arasindaki minimum bekleme (rate-limit) [ms].
 *
 * Bir ECU boot sirasinda arka arkaya birden fazla heartbeat gonderse bile
 * Main Node'un SUBSCRIBE seli (flood) uretmesini engeller.
 */
inline constexpr int64_t kEcuSubscribeMinRetryMs = 150;

/**
 * @brief RECOVERING asamasinda ECU'ya gonderilen GET_STATE yoklama araligi [ms].
 *
 * Watchdog dustukten sonra kurtarma penceresi boyunca ECU'nun canliligini
 * dogrulamak icin gonderilen aktif GET_STATE yoklamalarinin araligidir.
 */
inline constexpr int64_t kEcuRecoveryProbeIntervalMs = 150;

/* ========================================================================= *
 *  Dugum Bazli CAN-FD ECU Heartbeat & Watchdog Profilleri
 *
 *  Her kritik ECU'nun tepki hizi gereksinimine gore ayri heartbeat periyodu,
 *  watchdog esigi ve kurtarma penceresi tanimlanir:
 *    - Hareket/aktuator dugumleri (TRACTION, BRAKE, STEERING):
 *        Yuksek frekansli (100 ms = 10 Hz) -> toplam ariza tespiti 850 ms.
 *    - Guc/batarya dugumleri (BMS_MAIN, BMS_AUX):
 *        Daha dusuk frekansli (250 ms = 4 Hz) -> toplam ariza tespiti 1400 ms.
 *  Toplam CAN-FD heartbeat yuku: (3 x 10 Hz) + (2 x 4 Hz) = 38 fps (<1% bus load).
 * ========================================================================= */

/** @brief BMS_MAIN heartbeat abonelik periyodu [ms] (4 Hz - batarya/guc izleme). */
inline constexpr uint16_t kBmsMainHeartbeatIntervalMs = 250U;
/** @brief BMS_MAIN sessizlik (watchdog) zaman asimi [ms] (3x HB + 50 ms jitter). */
inline constexpr int64_t  kBmsMainWatchdogTimeoutMs   = 800;
/** @brief BMS_MAIN RECOVERING kurtarma penceresi [ms] (toplam tespit: 1400 ms). */
inline constexpr int64_t  kBmsMainRecoveryWindowMs    = 600;

/** @brief BMS_AUX heartbeat abonelik periyodu [ms] (4 Hz - yardimci batarya izleme). */
inline constexpr uint16_t kBmsAuxHeartbeatIntervalMs  = 250U;
/** @brief BMS_AUX sessizlik (watchdog) zaman asimi [ms] (3x HB + 50 ms jitter). */
inline constexpr int64_t  kBmsAuxWatchdogTimeoutMs    = 800;
/** @brief BMS_AUX RECOVERING kurtarma penceresi [ms] (toplam tespit: 1400 ms). */
inline constexpr int64_t  kBmsAuxRecoveryWindowMs     = 600;

/** @brief TRACTION heartbeat abonelik periyodu [ms] (10 Hz - tahrik guvenlik kritik). */
inline constexpr uint16_t kTractionHeartbeatIntervalMs = 100U;
/** @brief TRACTION sessizlik (watchdog) zaman asimi [ms] (3x HB + 50 ms jitter). */
inline constexpr int64_t  kTractionWatchdogTimeoutMs   = 350;
/** @brief TRACTION RECOVERING kurtarma penceresi [ms] (toplam tespit: 850 ms). */
inline constexpr int64_t  kTractionRecoveryWindowMs    = 500;

/** @brief BRAKE heartbeat abonelik periyodu [ms] (10 Hz - frenleme guvenlik kritik). */
inline constexpr uint16_t kBrakeHeartbeatIntervalMs    = 100U;
/** @brief BRAKE sessizlik (watchdog) zaman asimi [ms] (3x HB + 50 ms jitter). */
inline constexpr int64_t  kBrakeWatchdogTimeoutMs      = 350;
/** @brief BRAKE RECOVERING kurtarma penceresi [ms] (toplam tespit: 850 ms). */
inline constexpr int64_t  kBrakeRecoveryWindowMs       = 500;

/** @brief STEERING heartbeat abonelik periyodu [ms] (10 Hz - direksiyon guvenlik kritik). */
inline constexpr uint16_t kSteeringHeartbeatIntervalMs = 100U;
/** @brief STEERING sessizlik (watchdog) zaman asimi [ms] (3x HB + 50 ms jitter). */
inline constexpr int64_t  kSteeringWatchdogTimeoutMs   = 350;
/** @brief STEERING RECOVERING kurtarma penceresi [ms] (toplam tespit: 850 ms). */
inline constexpr int64_t  kSteeringRecoveryWindowMs    = 500;

/**
 * @brief Tek bir kritik ECU icin abonelik ve watchdog zamanlama profili.
 */
struct EcuMonitoringProfile {
    deos_node_id_t node_id;          /**< Denetlenen kritik ECU dugum kimligi */
    uint16_t heartbeat_interval_ms;  /**< SUBSCRIBE(HEARTBEAT) ile istenen yayin periyodu [ms] */
    int64_t  watchdog_timeout_ms;    /**< SUBSCRIBED sessizlik esigi -> RECOVERING [ms] */
    int64_t  recovery_window_ms;     /**< RECOVERING kurtarma penceresi -> CRITICAL FAULT [ms] */
};

/**
 * @brief NodeSupervisor tarafindan denetlenen tum kritik ECU'larin tek kaynak tablosu.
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

/** @brief Denetlenen toplam kritik ECU sayisi (tablodan otomatik hesaplanir). */
inline constexpr size_t kCriticalEcuCount =
    sizeof(kCriticalEcuProfiles) / sizeof(kCriticalEcuProfiles[0]);

/* ========================================================================= *
 *  Otonomi (ROS 2 Bridge) Canlilik Denetimi
 * ========================================================================= */

/**
 * @brief ACTIVE modda ROS_BRIDGE (Raspberry Pi) komut sessizligi zaman asimi [ms].
 *
 * Arac yalnizca DEOS_STATE_ACTIVE durumundayken devrededir. Raspberry Pi
 * uzerindeki ROS 2 surus dugumunden bu sure boyunca hicbir frame gelmezse
 * DEOS_FAULT_SEVERITY_CRITICAL ile sistem durdurulur.
 */
inline constexpr int64_t kAutonomyTimeoutMs = 500;

/* ========================================================================= *
 *  Ethernet / UDP Haberlesme Uc Noktalari (Raspberry Pi)
 * ========================================================================= */

/**
 * @brief Raspberry Pi (ROS 2 Bridge ve Textual TUI) sabit IPv4 adresi.
 *
 * Main Node'un statik IP'si prj.conf icinde 192.168.1.10 olarak tanimlidir.
 * Her iki UDP kanali da (Textual + ROS Bridge) bu hedefe bagli (connected)
 * UDP soketi uzerinden frame gonderir.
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
 * @brief Connected UDP soketleri icin TX zaman asimi (SO_SNDTIMEO) [mikrosaniye].
 *
 * Ethernet kablosu koptugunda veya ARP cozumlemesi geciktiginde send()
 * cagrisinin TX thread'ini uzun sure bloklamasini onler (50 ms = 50000 us).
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
        if (p.watchdog_timeout_ms < (static_cast<int64_t>(p.heartbeat_interval_ms) * 3)) {
            return false;
        }
        if (p.recovery_window_ms <= kEcuRecoveryProbeIntervalMs) {
            return false;
        }
    }
    return true;
}

static_assert(kCriticalEcuCount > 0U,
              "At least one critical ECU profile must be configured");
static_assert(kHardwareWatchdogTimeoutMs > (kMainLoopPeriodMs * 10U),
              "IWDG timeout must provide ample margin over main loop period");
static_assert(validate_ecu_profiles(),
              "Every ECU profile must have hb > 0, watchdog >= 3x hb, and recovery > probe interval");
static_assert(kEcuSubscribeAckTimeoutMs >= kEcuSubscribeMinRetryMs,
              "Subscribe ACK timeout should not be shorter than retry rate-limit");

} // namespace AppConfig
