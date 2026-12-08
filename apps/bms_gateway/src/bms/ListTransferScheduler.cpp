#include "ListTransferScheduler.hpp"

#include <deos/deos.h>
#include <deos/deos_codec.h>
#include <errno.h>
#include <string.h>
#include <zephyr/logging/log.h>

LOG_MODULE_DECLARE(bms_gateway_app);

void ListTransferScheduler::init() {
    for (size_t i = 0U; i < kSlotCount; i++) {
        k_mutex_init(&slots_[i].lock);
        slots_[i].active = false;
        k_work_init_delayable(&slots_[i].work, work_handler);
    }
}

int ListTransferScheduler::start_cell_voltages(size_t bms_index, deos_node_id_t source_node,
                                               deos_node_id_t target_node,
                                               const BmsDevice::CellListSnapshot &snap) {
    if (bms_index >= AppConfig::kBmsCount || target_node == DEOS_NODE_INVALID) {
        return -EINVAL;
    }

    TransferSlot &slot = slots_[slot_index(bms_index, ListType::CELL_VOLTAGE)];
    k_mutex_lock(&slot.lock, K_FOREVER);
    if (slot.active) {
        k_mutex_unlock(&slot.lock);
        return -EBUSY;
    }

    slot.active = true;
    slot.type = ListType::CELL_VOLTAGE;
    slot.source_node = source_node;
    slot.target_node = target_node;
    slot.count = (snap.count <= AppConfig::kMaxCells) ? snap.count : AppConfig::kMaxCells;
    slot.next_index = 0U;
    memcpy(slot.cells_mV, snap.voltages_mV, slot.count * sizeof(uint16_t));
    k_mutex_unlock(&slot.lock);

    /* ICD_BMS §5: first element need not wait 100 ms */
    k_work_reschedule(&slot.work, K_NO_WAIT);
    return 0;
}

int ListTransferScheduler::start_temperatures(size_t bms_index, deos_node_id_t source_node,
                                              deos_node_id_t target_node,
                                              const BmsDevice::TempListSnapshot &snap) {
    if (bms_index >= AppConfig::kBmsCount || target_node == DEOS_NODE_INVALID) {
        return -EINVAL;
    }

    TransferSlot &slot = slots_[slot_index(bms_index, ListType::TEMPERATURE)];
    k_mutex_lock(&slot.lock, K_FOREVER);
    if (slot.active) {
        k_mutex_unlock(&slot.lock);
        return -EBUSY;
    }

    slot.active = true;
    slot.type = ListType::TEMPERATURE;
    slot.source_node = source_node;
    slot.target_node = target_node;
    slot.count = (snap.count <= AppConfig::kMaxTempSensors) ? snap.count : AppConfig::kMaxTempSensors;
    slot.next_index = 0U;
    memcpy(slot.temps_deci_c, snap.temps_deci_c, slot.count * sizeof(int16_t));
    k_mutex_unlock(&slot.lock);

    k_work_reschedule(&slot.work, K_NO_WAIT);
    return 0;
}

int ListTransferScheduler::start_balancing(size_t bms_index, deos_node_id_t source_node,
                                           deos_node_id_t target_node,
                                           const BmsDevice::BalancingListSnapshot &snap) {
    if (bms_index >= AppConfig::kBmsCount || target_node == DEOS_NODE_INVALID) {
        return -EINVAL;
    }

    TransferSlot &slot = slots_[slot_index(bms_index, ListType::BALANCING)];
    k_mutex_lock(&slot.lock, K_FOREVER);
    if (slot.active) {
        k_mutex_unlock(&slot.lock);
        return -EBUSY;
    }

    slot.active = true;
    slot.type = ListType::BALANCING;
    slot.source_node = source_node;
    slot.target_node = target_node;
    slot.count = (snap.count <= AppConfig::kMaxCells) ? snap.count : AppConfig::kMaxCells;
    slot.next_index = 0U;
    slot.balancing_mask = snap.balancing_mask;
    k_mutex_unlock(&slot.lock);

    k_work_reschedule(&slot.work, K_NO_WAIT);
    return 0;
}

void ListTransferScheduler::cancel_for_bms(size_t bms_index) {
    if (bms_index >= AppConfig::kBmsCount) {
        return;
    }

    for (uint8_t t = 0U; t < static_cast<uint8_t>(ListType::COUNT); t++) {
        TransferSlot &slot = slots_[slot_index(bms_index, static_cast<ListType>(t))];
        k_mutex_lock(&slot.lock, K_FOREVER);
        slot.active = false;
        k_mutex_unlock(&slot.lock);
        (void)k_work_cancel_delayable(&slot.work);
    }
}

void ListTransferScheduler::work_handler(struct k_work *work) {
    struct k_work_delayable *dwork = k_work_delayable_from_work(work);
    auto *slot = CONTAINER_OF(dwork, TransferSlot, work);
    step_slot(*slot);
}

void ListTransferScheduler::step_slot(TransferSlot &slot) {
    ListType type = ListType::CELL_VOLTAGE;
    deos_node_id_t source_node = DEOS_NODE_INVALID;
    deos_node_id_t target_node = DEOS_NODE_INVALID;
    uint8_t item_idx = 0U;
    bool is_end_of_list = false;
    uint16_t cell_mv = 0U;
    int16_t temp_deci_c = 0;
    uint8_t bal_state = 0U;

    k_mutex_lock(&slot.lock, K_FOREVER);
    if (!slot.active) {
        k_mutex_unlock(&slot.lock);
        return;
    }

    type = slot.type;
    source_node = slot.source_node;
    target_node = slot.target_node;

    if (slot.next_index < slot.count) {
        item_idx = static_cast<uint8_t>(slot.next_index + 1U); /* 1-based ICD index */
        if (type == ListType::CELL_VOLTAGE) {
            cell_mv = slot.cells_mV[slot.next_index];
        } else if (type == ListType::TEMPERATURE) {
            temp_deci_c = slot.temps_deci_c[slot.next_index];
        } else {
            bal_state = ((slot.balancing_mask & (1UL << slot.next_index)) != 0UL) ? 1U : 0U;
        }
        slot.next_index++;
        is_end_of_list = false;
    } else {
        is_end_of_list = true;
        slot.active = false;
    }
    k_mutex_unlock(&slot.lock);

    /* Perform DEOS transmission strictly outside slot lock */
    switch (type) {
    case ListType::CELL_VOLTAGE: {
        static_assert(sizeof(struct deos_bms_cell_voltage_payload) == 3U,
                      "ICD CELL_VOLTAGE payload must be 3 bytes");
        uint8_t wire[3] = {0U, 0U, 0U};
        if (!is_end_of_list) {
            wire[0] = item_idx;
            deos_put_u16_le(&wire[1], cell_mv);
        }
        (void)deos_send_from_node(source_node, target_node, DEOS_PRIO_STATUS,
                                  DEOS_CLASS_RESPONSE, DEOS_SERVICE_BMS,
                                  DEOS_CMD_BMS_CELL_VOLTAGE, wire, sizeof(wire));
        break;
    }

    case ListType::TEMPERATURE: {
        static_assert(sizeof(struct deos_bms_temperature_payload) == 3U,
                      "ICD TEMPERATURE payload must be 3 bytes");
        uint8_t wire[3] = {0U, 0U, 0U};
        if (!is_end_of_list) {
            wire[0] = item_idx;
            deos_put_u16_le(&wire[1], static_cast<uint16_t>(temp_deci_c));
        }
        (void)deos_send_from_node(source_node, target_node, DEOS_PRIO_STATUS,
                                  DEOS_CLASS_RESPONSE, DEOS_SERVICE_BMS,
                                  DEOS_CMD_BMS_TEMPERATURE, wire, sizeof(wire));
        break;
    }

    case ListType::BALANCING: {
        static_assert(sizeof(struct deos_bms_balancing_payload) == 2U,
                      "ICD BALANCING payload must be 2 bytes");
        /* ICD_BMS §8.2: End of list is strictly {Cell Index = 0x00, Balancing State = 0x00} */
        uint8_t wire[2] = {0U, 0U};
        if (!is_end_of_list) {
            wire[0] = item_idx;
            wire[1] = bal_state;
        }
        (void)deos_send_from_node(source_node, target_node, DEOS_PRIO_STATUS,
                                  DEOS_CLASS_RESPONSE, DEOS_SERVICE_BMS,
                                  DEOS_CMD_BMS_BALANCING, wire, sizeof(wire));
        break;
    }

    default:
        return;
    }

    if (!is_end_of_list) {
        k_work_reschedule(&slot.work, K_MSEC(AppConfig::kListTransferIntervalMs));
    }
}
