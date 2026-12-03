#pragma once

#include <stdint.h>

/**
 * @file AppConfig.hpp
 * @brief Main Node (STM32H563ZI) merkezi sistem ve zamanlama sabitleri.
 *
 * Yalnizca sistem seviyesinde ayarlanabilir operasyonel parametreleri
 * (dongu periyodu, watchdog/heartbeat sureleri, otonomi zaman asimi ve
 * Ethernet/UDP uc nokta bilgileri) tek bir merkezde toplar.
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
 *  CAN-FD ECU Denetimi (NodeSupervisor / EcuSession)
 *  Toplam ariza tespit suresi: 350 ms (WD) + 500 ms (Recovery) = 850 ms
 *  CAN-FD hat yuku: 5 kritik ECU x 10 Hz = 50 fps (~0.5%-1.1% bus load)
 * ========================================================================= */

/**
 * @brief Kritik ECU'lardan (BMS_MAIN, BMS_AUX, TRACTION, BRAKE, STEERING)
 *        talep edilen heartbeat periyodu [ms].
 *
 * SUBSCRIBE istegi icinde ECU'lara bildirilen yayin araligidir (100 ms = 10 Hz).
 * Dusuk gecikmeli kopma tespiti saglarken CAN-FD hattini yormaz (50 fps).
 */
inline constexpr uint16_t kEcuHeartbeatIntervalMs = 100U;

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
 * @brief Abone olunmus (SUBSCRIBED) ECU icin sessizlik (watchdog) zaman asimi [ms].
 *
 * 100 ms heartbeat periyodunun 3.5 katidir (3 ardisik kayip paket + 50 ms
 * RTOS/CAN jitter payi). Bu sure asildiginda ECU RECOVERING asamasina alinir.
 */
inline constexpr int64_t kEcuWatchdogTimeoutMs = 350;

/**
 * @brief RECOVERING asamasinda CRITICAL FAULT oncesi toplam kurtarma penceresi [ms].
 *
 * Watchdog dustukten sonra ECU'nun gecici bir kopma veya hizli resetten
 * donmesi icin taninan son penceredir. Bu sure sonunda yanit gelmezse
 * DEOS_FAULT_SEVERITY_CRITICAL yukseltilir (toplam tespit: 350 + 500 = 850 ms).
 */
inline constexpr int64_t kEcuRecoveryWindowMs = 500;

/**
 * @brief RECOVERING asamasinda ECU'ya gonderilen GET_STATE yoklama araligi [ms].
 *
 * 500 ms'lik kurtarma penceresi icinde birden fazla aktif GET_STATE yoklamasi
 * (t = 0, 150, 300, 450 ms) gonderilerek ECU'nun canliligi dogrulanir.
 */
inline constexpr int64_t kEcuRecoveryProbeIntervalMs = 150;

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

static_assert(kHardwareWatchdogTimeoutMs > (kMainLoopPeriodMs * 10U),
              "IWDG timeout must provide ample margin over main loop period");
static_assert(kEcuWatchdogTimeoutMs >= (kEcuHeartbeatIntervalMs * 3U),
              "ECU watchdog timeout must be at least 3x heartbeat interval");
static_assert(kEcuRecoveryWindowMs > kEcuRecoveryProbeIntervalMs,
              "Recovery window must fit multiple recovery probes");
static_assert(kEcuSubscribeAckTimeoutMs >= kEcuSubscribeMinRetryMs,
              "Subscribe ACK timeout should not be shorter than retry rate-limit");

} // namespace AppConfig
