#pragma once

#include "../AppConfig.hpp"
#include "BmsDevice.hpp"

#include <deos/deos_icd.h>
#include <stdint.h>
#include <zephyr/kernel.h>

/**
 * @brief Non-blocking ICD-compliant list transfer engine for BMS_MAIN and BMS_AUX.
 *
 * Streams CELL_VOLTAGE (0x04), TEMPERATURE (0x06), and BALANCING (0x08) responses
 * one frame at a time paced at AppConfig::kListTransferIntervalMs (100 ms nominal)
 * via Zephyr delayable work items, terminating with ICD index = 0x00 END_OF_LIST.
 */
class ListTransferScheduler {
public:
    enum class ListType : uint8_t {
        CELL_VOLTAGE = 0,
        TEMPERATURE  = 1,
        BALANCING    = 2,
        COUNT        = 3,
    };

    ListTransferScheduler() = default;

    ListTransferScheduler(const ListTransferScheduler &) = delete;
    ListTransferScheduler &operator=(const ListTransferScheduler &) = delete;

    void init();

    int start_cell_voltages(size_t bms_index, deos_node_id_t source_node,
                            deos_node_id_t target_node,
                            const BmsDevice::CellListSnapshot &snap);

    int start_temperatures(size_t bms_index, deos_node_id_t source_node,
                           deos_node_id_t target_node,
                           const BmsDevice::TempListSnapshot &snap);

    int start_balancing(size_t bms_index, deos_node_id_t source_node,
                        deos_node_id_t target_node,
                        const BmsDevice::BalancingListSnapshot &snap);

    void cancel_for_bms(size_t bms_index);

private:
    static constexpr size_t kSlotCount =
        AppConfig::kBmsCount * static_cast<size_t>(ListType::COUNT);

    struct TransferSlot {
        struct k_work_delayable work{};
        struct k_mutex lock{};
        bool active = false;
        ListType type = ListType::CELL_VOLTAGE;
        deos_node_id_t source_node = DEOS_NODE_INVALID;
        deos_node_id_t target_node = DEOS_NODE_INVALID;
        uint8_t count = 0U;
        uint8_t next_index = 0U;

        uint16_t cells_mV[AppConfig::kMaxCells]{};
        int16_t temps_deci_c[AppConfig::kMaxTempSensors]{};
        uint32_t balancing_mask = 0U;
    };

    static size_t slot_index(size_t bms_index, ListType type) {
        return (bms_index * static_cast<size_t>(ListType::COUNT)) +
               static_cast<size_t>(type);
    }

    static void work_handler(struct k_work *work);
    static void step_slot(TransferSlot &slot);

    TransferSlot slots_[kSlotCount]{};
};
