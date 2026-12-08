#pragma once

#include <deos/deos_icd.h>
#include <stddef.h>
#include <stdint.h>
#include <zephyr/devicetree.h>

/**
 * @file AppConfig.hpp
 * @brief DEOS BMS Gateway (0x30) merkezi sistem, zamanlama ve batarya profilleri.
 *
 * Tum operasyonel zamanlamalar, Daly Classic CAN adresleri, ICD liste aktarim
 * araligi ve batarya profil varsayilanlari tek bir kaynakta toplanir.
 */
namespace AppConfig {

/* ========================================================================= *
 *  Devicetree CAN Aliaslari
 * ========================================================================= */

#ifndef DEOS_CAN_NODE
#define DEOS_CAN_NODE DT_ALIAS(deos_can)
#endif

#ifndef DALY_CAN_NODE
#define DALY_CAN_NODE DT_ALIAS(daly_can)
#endif

/* ========================================================================= *
 *  Firmware Ustverisi (GET_NODE_INFO)
 * ========================================================================= */

inline constexpr uint8_t kFwVersionMajor = 1U;
inline constexpr uint8_t kFwVersionMinor = 2U;
inline constexpr uint8_t kFwVersionPatch = 0U;
inline constexpr uint32_t kFwGitTag = 0x424D5347U; /* 'BMSG' */

/* ========================================================================= *
 *  Ana Dongu & Donanim Watchdog (STM32 IWDG)
 * ========================================================================= */

/** @brief Ana gozetleyici dongusunun uyanma periyodu [ms]. */
inline constexpr uint32_t kMainLoopPeriodMs = 20U;

/** @brief STM32 IWDG donanim watchdog zaman asimi [ms]. */
inline constexpr uint32_t kHardwareWatchdogTimeoutMs = 500U;

/** @brief RESET_NODE(BMS_GATEWAY) yanitinin CAN hattina cikmasi icin reset gecikmesi [ms]. */
inline constexpr uint32_t kSoftRebootDelayMs = 150U;

/* ========================================================================= *
 *  Daly Classic CAN Protokol & Yoklama Ayarlari
 * ========================================================================= */

/** @brief Daly Classic CAN host (gateway) adresi. */
inline constexpr uint8_t kDalyHostAddress = 0x40U;

/** @brief Fiziksel Daly BMS kart adresleri (mevcut arac kablolamasi). */
inline constexpr uint8_t kDalyBoardAux = 0x01U;
inline constexpr uint8_t kDalyBoardMain = 0x02U;

/** @brief Ardisik Daly CAN yoklama istekleri arasindaki bekleme suresi [ms]. */
inline constexpr int64_t kDalyPollStepMs = 40;

/** @brief Daly CAN TX sinirli gonderim zaman asimi [ms]. */
inline constexpr uint32_t kDalyCanTxTimeoutMs = 50U;

/** @brief Daly RX/TX asenkron kuyruk derinlikleri. */
inline constexpr size_t kDalyRxQueueDepth = 48U;
inline constexpr size_t kDalyTxQueueDepth = 24U;

/** @brief Bir Daly BMS'in cevrimdisi sayilmasi icin sessizlik esigi [ms]. */
inline constexpr int64_t kBmsCommTimeoutMs = 3000;

/** @brief Onbellekteki BMS verisinin taze kabul edildigi azami sure [ms]. */
inline constexpr int64_t kBmsCacheFreshnessMs = 1500;

/* ========================================================================= *
 *  DEOS BMS ICD (DOC-ICD-NODE-BMS-012) Kapasite ve Liste Aktarim Sabitleri
 * ========================================================================= */

/** @brief Liste tipi yanitlarda ardisik frame araligi [ms] (ICD nominal). */
inline constexpr uint32_t kListTransferIntervalMs = 100U;

/** @brief Desteklenen azami hucre sayisi (Daly 0x95 ve balancing maskesi). */
inline constexpr uint8_t kMaxCells = 32U;

/** @brief Desteklenen azami sicaklik sensoru sayisi (Daly 0x96). */
inline constexpr uint8_t kMaxTempSensors = 16U;

/* ========================================================================= *
 *  Olcum Gecerlilik & Hucre Dengesizligi Esikleri
 * ========================================================================= */

/** @brief Hucre voltaj farki (max - min) bu esigi asarsa CELL_IMBALANCE olusur [mV]. */
inline constexpr uint16_t kCellImbalanceThresholdMv = 150U;

/** @brief Mantikli hucre voltaji alt/ust sinirlari [mV] (INVALID_MEASUREMENT). */
inline constexpr uint16_t kMinSaneCellVoltageMv = 500U;
inline constexpr uint16_t kMaxSaneCellVoltageMv = 5000U;

/** @brief Mantikli paket voltaji ust siniri [0.01 V] ve SOC ust siniri [0.01 %]. */
inline constexpr uint16_t kMaxSanePackVoltageCv = 65000U;
inline constexpr uint16_t kMaxSaneSocCp = 10000U;

/** @brief Mantikli sicaklik alt/ust sinirlari [0.1 degC]. */
inline constexpr int16_t kMinSaneTempDeciC = -400;
inline constexpr int16_t kMaxSaneTempDeciC = 1250;

/* ========================================================================= *
 *  Batarya Profil Tablosu (Single Source of Truth)
 * ========================================================================= */

struct BmsProfile {
    deos_node_id_t node_id;
    uint8_t daly_board_id;
    uint16_t comm_lost_fault_id;
    uint8_t default_cell_count;
    uint8_t default_temp_sensor_count;
    uint16_t nominal_pack_voltage_cv; /* 0.01 V; 0x0000 = ICD tarafindan izin verilen bilinmiyor */
};

inline constexpr BmsProfile kBmsProfiles[] = {
    {
        .node_id = DEOS_NODE_BMS_MAIN,
        .daly_board_id = kDalyBoardMain,
        .comm_lost_fault_id = DEOS_FAULT_GW_MAIN_COMM_LOST,
        .default_cell_count = 16U,
        .default_temp_sensor_count = 1U,
        .nominal_pack_voltage_cv = 0U,
    },
    {
        .node_id = DEOS_NODE_BMS_AUX,
        .daly_board_id = kDalyBoardAux,
        .comm_lost_fault_id = DEOS_FAULT_GW_AUX_COMM_LOST,
        .default_cell_count = 16U,
        .default_temp_sensor_count = 1U,
        .nominal_pack_voltage_cv = 0U,
    },
};

inline constexpr size_t kBmsCount = sizeof(kBmsProfiles) / sizeof(kBmsProfiles[0]);

/* ========================================================================= *
 *  Derleme Zamani Tutarlilik Denetimleri (Compile-Time Invariants)
 * ========================================================================= */

constexpr bool validate_bms_profiles() {
    for (size_t i = 0; i < kBmsCount; i++) {
        const auto &p = kBmsProfiles[i];
        if (p.default_cell_count == 0U || p.default_cell_count > kMaxCells) {
            return false;
        }
        if (p.default_temp_sensor_count == 0U || p.default_temp_sensor_count > kMaxTempSensors) {
            return false;
        }
        for (size_t j = i + 1U; j < kBmsCount; j++) {
            if (p.node_id == kBmsProfiles[j].node_id ||
                p.daly_board_id == kBmsProfiles[j].daly_board_id) {
                return false;
            }
        }
    }
    return true;
}

static_assert(kBmsCount == 2U, "Gateway expects exactly BMS_MAIN and BMS_AUX profiles");
static_assert(validate_bms_profiles(), "BMS profiles must have unique IDs and valid bounds");
static_assert(kBmsCacheFreshnessMs < kBmsCommTimeoutMs,
              "Cache freshness must be strictly shorter than comm timeout");
static_assert(kHardwareWatchdogTimeoutMs > (kMainLoopPeriodMs * 10U),
              "IWDG timeout must provide ample margin over main loop period");
static_assert(kListTransferIntervalMs >= 10U,
              "List transfer pacing interval must be at least 10 ms");
static_assert(kMinSaneCellVoltageMv < kMaxSaneCellVoltageMv,
              "Cell voltage sanity bounds must be ordered");
static_assert(kMinSaneTempDeciC < kMaxSaneTempDeciC,
              "Temperature sanity bounds must be ordered");

} // namespace AppConfig
