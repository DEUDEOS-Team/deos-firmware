#include <errno.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>

#include <deos/deos.h>
#include <deos/deos_can.h>
#include <deos/deos_dtc.h>
#include <deos/deos_ota.h>
#include <deos/deos_state.h>
#include <vehicle/safety_config.h>
#include <vehicle/topology.h>

#include "bms_gateway.h"
#include "config.h"
#include "hardware_watchdog.hpp"

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

namespace {

#if defined(CONFIG_SOC_SERIES_STM32H5X)
constexpr uint8_t kBoardHwType = DEOS_HW_TYPE_STM32H5;
#elif defined(CONFIG_SOC_SERIES_STM32F4X)
constexpr uint8_t kBoardHwType = DEOS_HW_TYPE_STM32F4;
#else
constexpr uint8_t kBoardHwType = DEOS_HW_TYPE_UNKNOWN;
#endif

constexpr uint32_t kGatewayServices =
    (1U << DEOS_SERVICE_SYSTEM) | (1U << DEOS_SERVICE_DIAGNOSTIC) | (1U << DEOS_SERVICE_OTA);
constexpr uint32_t kBmsServices =
    (1U << DEOS_SERVICE_SYSTEM) | (1U << DEOS_SERVICE_BMS) |
    (1U << DEOS_SERVICE_DIAGNOSTIC);

HardwareWatchdog g_watchdog;
BmsGateway g_gateway;
atomic_t g_wdt_ready = ATOMIC_INIT(0);

int gateway_state_validate_cb(deos_state_t current_state,
                              deos_state_t requested_state,
                              deos_node_id_t requester,
                              void *ctx) {
    ARG_UNUSED(current_state);
    ARG_UNUSED(requester);
    ARG_UNUSED(ctx);

    if (requested_state == DEOS_STATE_SAFE || requested_state == DEOS_STATE_FAULT) {
        return 0;
    }

    if ((requested_state == DEOS_STATE_STANDBY ||
         requested_state == DEOS_STATE_READY ||
         requested_state == DEOS_STATE_ACTIVE) &&
        atomic_get(&g_wdt_ready) == 0) {
        LOG_WRN("BMS_GATEWAY rejected transition -> %s: hardware IWDG not started",
                deos_state_name(requested_state));
        deos_dtc_raise_for_node(DEOS_NODE_BMS_GATEWAY,
                                DEOS_DTC_STATE_TRANSITION_REJECTED,
                                DEOS_DTC_SEVERITY_INFO);
        return -EACCES;
    }

    return 0;
}

} // namespace

int main(void) {
    LOG_INF("BMS Gateway starting...");

    /* 1. Hardware watchdog & boot reset-cause capture */
    int err = g_watchdog.init();
    if (err != 0) {
        LOG_ERR("Hardware watchdog init failed: %d", err);
        return err;
    }

    /* 2. Initialize DEOS Core (primary node 0x22 + hosted BMS nodes 0x20/0x21) */
    struct deos_config cfg = {};
    cfg.node_id = DEOS_NODE_BMS_GATEWAY;
    cfg.router_enabled = false;
    cfg.hosted_nodes_enabled = true;

    err = deos_init(&cfg);
    if (err != 0) {
        LOG_ERR("deos_init failed: %d", err);
        return err;
    }

    g_watchdog.reportBootResetCause();

    /* 3. Register hosted BMS logical nodes BEFORE CAN-FD init so RX filters bind all 3 IDs */
    err = deos_register_local_node(DEOS_NODE_BMS_MAIN);
    if (err != 0) {
        LOG_ERR("Failed to register BMS_MAIN: %d", err);
        return err;
    }
    err = deos_register_local_node(DEOS_NODE_BMS_AUX);
    if (err != 0) {
        LOG_ERR("Failed to register BMS_AUX: %d", err);
        return err;
    }

    /* 4. Node capability metadata (GET_NODE_INFO) */
    deos_set_node_info_for_node(DEOS_NODE_BMS_GATEWAY, kBoardHwType,
                                1, 0, 0, 0x424D5347U /* 'BMSG' */, kGatewayServices);
    deos_set_node_info_for_node(DEOS_NODE_BMS_MAIN, kBoardHwType,
                                1, 0, 0, 0x424D534DU /* 'BMSM' */, kBmsServices);
    deos_set_node_info_for_node(DEOS_NODE_BMS_AUX, kBoardHwType,
                                1, 0, 0, 0x424D5341U /* 'BMSA' */, kBmsServices);

    /* 5. Vehicle SSOT SET_STATE / SAFE authority & fault-event topology */
    deos_vehicle_configure_all_endpoint_state_sources();
    deos_vehicle_configure_topology();

    err = deos_state_set_callbacks_for_node(DEOS_NODE_BMS_GATEWAY,
                                            gateway_state_validate_cb, nullptr, nullptr);
    if (err != 0) {
        LOG_ERR("Failed to register state guard for BMS_GATEWAY: %d", err);
        return err;
    }

    /* 6. Phase 1 gateway init: validate Daly CAN and register DEOS handlers before start */
    const struct device *deos_can_dev = DEVICE_DT_GET(DEOS_CAN_NODE);
    if (!device_is_ready(deos_can_dev)) {
        LOG_ERR("DEOS CAN-FD device is not ready");
        deos_dtc_raise_for_node(DEOS_NODE_BMS_GATEWAY,
                                DEOS_DTC_CAN_DEV_NOT_READY,
                                DEOS_DTC_SEVERITY_ERROR);
        return -ENODEV;
    }

    err = g_gateway.init(deos_can_dev);
    if (err != 0) {
        LOG_ERR("BMS gateway init failed: %d", err);
        return err;
    }

    /* 7. Initialize DEOS CAN-FD transport & start DEOS core */
    err = deos_can_transport_init(deos_can_dev);
    if (err != 0) {
        LOG_ERR("DEOS CAN-FD transport init failed: %d", err);
        return err;
    }

    err = deos_start();
    if (err != 0) {
        LOG_ERR("deos_start failed: %d", err);
        return err;
    }

    /* 8. Phase 2 gateway start: start Daly CAN & worker threads ONLY after DEOS is live */
    err = g_gateway.start();
    if (err != 0) {
        LOG_ERR("BMS gateway start failed: %d", err);
        return err;
    }

    /* 9. Arm STM32 hardware IWDG BEFORE advertising STANDBY (matches main_node & steering) */
    const int wdt_rc = g_watchdog.start();
    if (wdt_rc != 0) {
        LOG_ERR("Hardware IWDG failed to start (%d); holding BMS_GATEWAY in INIT", wdt_rc);
        deos_dtc_raise_for_node(DEOS_NODE_BMS_GATEWAY,
                                DEOS_DTC_WATCHDOG_INIT_FAILED,
                                DEOS_DTC_SEVERITY_ERROR);
    } else {
        /* 10. Gateway boot complete -> STANDBY + boot heartbeat (BMS_MAIN/AUX promote on first Daly RX) */
        atomic_set(&g_wdt_ready, 1);
        (void)deos_state_set_for_node(DEOS_NODE_BMS_GATEWAY, DEOS_STATE_STANDBY);
        (void)deos_send_heartbeat_from_node(DEOS_NODE_BMS_GATEWAY, DEOS_STATE_STANDBY);
    }

    LOG_INF("BMS Gateway ready.");

    while (1) {
        deos_ota_tick();
        g_gateway.supervise();
        g_watchdog.feed();
        k_msleep(BMS_MAIN_LOOP_PERIOD_MS);
    }
}
