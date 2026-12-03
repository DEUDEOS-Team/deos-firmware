#include "MainApp.hpp"
#include "transport/eth_textual.hpp"
#include "transport/eth_ros_bridge.hpp"
#include "transport/uart_lora.hpp"
#include <deos/deos_can.h>
#include <deos/deos_cal.h>
#include <deos/deos_fault.h>
#include <deos/deos_state.h>
#include <deos/deos_storage.h>
#include "io/ImuSensor.hpp"
#include <errno.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(main_node_app, LOG_LEVEL_INF);

MainApp& MainApp::getInstance() {
    static MainApp instance;
    return instance;
}

static const char* state_to_str(deos_state_t s) {
    switch(s) {
        case DEOS_STATE_INIT: return "INIT (0x00)";
        case DEOS_STATE_STANDBY: return "STANDBY (0x01)";
        case DEOS_STATE_READY: return "READY (0x02)";
        case DEOS_STATE_ACTIVE: return "ACTIVE (0x03)";
        case DEOS_STATE_CALIBRATING: return "CALIBRATING (0x04)";
        case DEOS_STATE_SAFE: return "SAFE (0x05)";
        case DEOS_STATE_FAULT: return "FAULT (0x06)";
        default: return "UNKNOWN";
    }
}

extern "C" {
    static int main_state_validate_cb(deos_state_t current_state,
                                      deos_state_t requested_state,
                                      deos_node_id_t requester,
                                      void *ctx) {
        auto *app = static_cast<MainApp *>(ctx);
        if (!app) {
            return -EINVAL;
        }
        return app->validate_state_transition(current_state, requested_state, requester);
    }

    static void main_state_change_cb(deos_state_t old_state,
                                     deos_state_t new_state,
                                     deos_node_id_t requester,
                                     bool from_global_broadcast,
                                     void *ctx) {
        auto *app = static_cast<MainApp *>(ctx);
        if (!app) {
            return;
        }
        app->on_state_changed(old_state, new_state, requester, from_global_broadcast);
    }

    int lighting_command_rx_callback(const deos_message_t *msg, void *user_data) {
        ARG_UNUSED(user_data);
        return MainApp::getInstance().handle_lighting_command(msg);
    }

    int lighting_get_status_rx_callback(const deos_message_t *msg, void *user_data) {
        ARG_UNUSED(user_data);
        return MainApp::getInstance().handle_lighting_status_request(msg);
    }

    deos_transport_t c_routing_policy(deos_node_id_t destination) {
        if (destination == DEOS_NODE_MAIN_STM32 || destination == DEOS_NODE_IMU) {
            return DEOS_TRANSPORT_LOCAL;
        } else if (destination == DEOS_NODE_GLOBAL_BROADCAST) {
            return DEOS_TRANSPORT_BROADCAST_ALL;
        } else if (destination == DEOS_NODE_CAN_BROADCAST) {
            return DEOS_TRANSPORT_CAN_FD;
        } else if (destination == DEOS_NODE_GROUND_CONTROL) {
            return DEOS_TRANSPORT_UART_LORA;
        } else if (destination == DEOS_NODE_ROS_BRIDGE) {
            return DEOS_TRANSPORT_ETH_ROS_BRIDGE;
        } else if (destination == DEOS_NODE_DIAG_TOOL) {
            return DEOS_TRANSPORT_ETH_TEXTUAL;
        } else if (destination >= DEOS_NODE_TRACTION && destination <= DEOS_NODE_BMS_GATEWAY) {
            return DEOS_TRANSPORT_CAN_FD;
        }
        return DEOS_TRANSPORT_UNKNOWN;
    }
}

int MainApp::validate_state_transition(deos_state_t current_state,
                                       deos_state_t requested_state,
                                       deos_node_id_t requester) const {
    /* Operator-only lock: ROS_BRIDGE cannot arm STANDBY->READY or clear SAFE/FAULT */
    if (requester == DEOS_NODE_ROS_BRIDGE) {
        if ((current_state == DEOS_STATE_STANDBY && requested_state == DEOS_STATE_READY) ||
            ((current_state == DEOS_STATE_SAFE || current_state == DEOS_STATE_FAULT) &&
             requested_state == DEOS_STATE_STANDBY)) {
            LOG_WRN("ROS_BRIDGE not permitted for %s -> %s (operator action required)",
                    state_to_str(current_state), state_to_str(requested_state));
            return -EACCES;
        }
    }

    /* Physical E-STOP interlock: block arming, calibration, or recovery while pressed */
    if (safety_manager_.is_estop_triggered() &&
        requested_state != DEOS_STATE_SAFE &&
        requested_state != DEOS_STATE_FAULT) {
        LOG_WRN("Transition to %s rejected: physical E-STOP is active",
                state_to_str(requested_state));
        return -EACCES;
    }

    /* Arming gate: all critical nodes must be SUBSCRIBED and in STANDBY */
    if (current_state == DEOS_STATE_STANDBY && requested_state == DEOS_STATE_READY) {
        if (!network_monitor_.are_all_critical_nodes_ready()) {
            LOG_WRN("STANDBY -> READY rejected: critical nodes not all subscribed in STANDBY");
            return -EACCES;
        }
    }

    return 0;
}

void MainApp::on_state_changed(deos_state_t old_state,
                               deos_state_t new_state,
                               deos_node_id_t requester,
                               bool from_global_broadcast) {
    ARG_UNUSED(requester);

    /* Apply local safety effects before any transport operation */
    led_controller_.update(new_state, k_uptime_get_32());
    LOG_INF("System State changed to: %s", state_to_str(new_state));

    /*
     * Avoid re-broadcasting an external GLOBAL_BROADCAST (router already forwarded it).
     * Also do NOT broadcast Main's own local INIT -> STANDBY boot completion, so endpoints
     * still running their own hardware self-tests in INIT are never forced into STANDBY.
     */
    const bool is_local_boot_standby =
        (old_state == DEOS_STATE_INIT && new_state == DEOS_STATE_STANDBY);
    if (!from_global_broadcast && !is_local_boot_standby) {
        deos_priority_t prio = (new_state == DEOS_STATE_SAFE || new_state == DEOS_STATE_FAULT)
                                   ? DEOS_PRIO_EMERGENCY : DEOS_PRIO_CONTROL;
        uint8_t state_byte = (uint8_t)new_state;
        int ret = deos_send(DEOS_NODE_GLOBAL_BROADCAST, prio, DEOS_CLASS_COMMAND,
                            DEOS_SERVICE_SYSTEM, DEOS_CMD_SYSTEM_SET_STATE,
                            &state_byte, sizeof(state_byte));
        if (ret != 0) {
            LOG_WRN("Failed to broadcast state %s: %d", state_to_str(new_state), ret);
        }
    }
}

int MainApp::handle_lighting_command(const deos_message_t *msg) {
    if (msg->payload_len >= 1) {
        uint8_t light_id = msg->payload[0];
        bool turn_on = (msg->command == DEOS_CMD_LIGHTING_TURN_ON);

        LOG_INF("Lighting Cmd RX from %s (0x%02X): Light ID %d -> %s",
                deos_node_name(msg->source), msg->source, light_id, turn_on ? "ON" : "OFF");

        int ret = led_controller_.set_light(light_id, turn_on);
        if (ret == 0) {
            struct deos_lighting_status_payload status = led_controller_.get_status();
            deos_send_response(msg, DEOS_RESULT_SUCCESS, &status, sizeof(status));
        } else {
            deos_send_response(msg, DEOS_RESULT_INVALID_PARAMETER, NULL, 0);
        }
    } else {
        LOG_WRN("Invalid LIGHTING command payload length: %d", msg->payload_len);
        deos_send_response(msg, DEOS_RESULT_INVALID_PARAMETER, NULL, 0);
    }
    return 0;
}

int MainApp::handle_lighting_status_request(const deos_message_t *msg) const {
    struct deos_lighting_status_payload status = led_controller_.get_status();
    deos_send_response(msg, DEOS_RESULT_SUCCESS, &status, sizeof(status));
    return 0;
}

bool MainApp::is_estop_triggered() const {
    return safety_manager_.is_estop_triggered();
}

bool MainApp::are_all_critical_nodes_ready() const {
    return network_monitor_.are_all_critical_nodes_ready();
}

int MainApp::init() {
    int ret = led_controller_.init();
    if (ret != 0) return ret;

    ret = safety_manager_.init();
    if (ret != 0) return ret;

    struct deos_config config = {
        .node_id = DEOS_NODE_MAIN_STM32,
        .router_enabled = true,
        .hosted_nodes_enabled = true
    };

    ret = deos_init(&config);
    if (ret != 0) {
        LOG_ERR("DEOS init failed: %d", ret);
        return ret;
    }

    deos_router_set_lookup_fn(c_routing_policy);

    /* Düğüm kimlik ve yetenek metaverisini kaydet (GET_NODE_INFO) */
    uint32_t supported_services = (1U << DEOS_SERVICE_SYSTEM) |
                                  (1U << DEOS_SERVICE_CALIBRATION) |
                                  (1U << DEOS_SERVICE_LIGHTING);
    deos_set_node_info(DEOS_HW_TYPE_STM32H5, 1, 0, 0, 0, supported_services);

    int storage_rc = deos_storage_init();
    if (storage_rc != 0) {
        LOG_WRN("DEOS NVS storage init returned %d (calibration persistence degraded)", storage_rc);
    }
    
    /* Ağ izleyici (Heartbeat, GET_STATE/SUBSCRIBE ACK, 500 ms keşif ve 2 aşamalı watchdog) */
    network_monitor_.init();

    /* Merkezi durum makinesi: yetkili kaynaklar ve güvenlik kancaları */
    deos_state_allow_source(DEOS_NODE_GROUND_CONTROL);
    deos_state_allow_source(DEOS_NODE_TEXTUAL);
    deos_state_allow_source(DEOS_NODE_DIAG_TOOL);
    deos_state_allow_source(DEOS_NODE_ROS_BRIDGE);
    deos_state_set_callbacks(main_state_validate_cb, main_state_change_cb, this);

    /* LIGHTING (0x08) komut ve durum sorgularını dinle */
    deos_register_handler(DEOS_CLASS_COMMAND, DEOS_SERVICE_LIGHTING, DEOS_CMD_LIGHTING_TURN_ON, lighting_command_rx_callback, NULL);
    deos_register_handler(DEOS_CLASS_COMMAND, DEOS_SERVICE_LIGHTING, DEOS_CMD_LIGHTING_TURN_OFF, lighting_command_rx_callback, NULL);
    deos_register_handler(DEOS_CLASS_REQUEST, DEOS_SERVICE_LIGHTING, DEOS_CMD_LIGHTING_GET_STATUS, lighting_get_status_rx_callback, NULL);

    ret = deos_can_transport_init(NULL);
    if (ret != 0) {
        LOG_ERR("CAN transport init failed: %d", ret);
        return ret;
    }
    EthTextual::getInstance().init();
    EthRosBridge::getInstance().init();
    UartLora::getInstance().init();
    ImuSensor::getInstance().init();
    calibration_manager_.init(*this);

    return 0;
}

deos_state_t MainApp::get_state() const {
    return deos_state_get();
}

int MainApp::set_state(deos_state_t new_state) {
    return deos_state_set(new_state);
}

void MainApp::run() {
    deos_start();

    LOG_INF("Main System Controller (Brain) loop started.");

    /* INIT aşamasında kritik düğümlerin ilk durum yoklamasını başlat (abone olamayanlar STANDBY'da 500 ms'de bir taranır) */
    network_monitor_.begin_boot_discovery();

    bool last_estop_state = safety_manager_.is_estop_triggered();
    if (last_estop_state) {
        LOG_ERR("!!! E-STOP ACTIVE AT BOOT -> SAFE !!!");
        deos_fault_raise(DEOS_FAULT_ESTOP_TRIGGERED, DEOS_FAULT_SEVERITY_CRITICAL);
    } else {
        /* Sistemi hazır bekleme (STANDBY) moduna geçir */
        set_state(DEOS_STATE_STANDBY);
    }
    
    uint32_t ms_counter = 0;

    while (1) {
        bool estop_pressed = safety_manager_.is_estop_triggered();

        /* --- DONANIMSAL KESME / GÜVENLİK KONTROLÜ (LATCHED SAFE) --- */
        if (estop_pressed && !last_estop_state) {
            LOG_ERR("!!! EMERGENCY STOP TRIGGERED !!!");
            deos_fault_raise(DEOS_FAULT_ESTOP_TRIGGERED, DEOS_FAULT_SEVERITY_CRITICAL);
        } else if (!estop_pressed && last_estop_state) {
            deos_fault_set_inactive(DEOS_FAULT_ESTOP_TRIGGERED);
            LOG_INF("E-STOP Released. Remaining in latched %s awaiting operator SET_STATE(STANDBY).",
                    state_to_str(get_state()));
        }
        
        last_estop_state = estop_pressed;

        /* --- CALIBRATION ENGINE TICK (O(1) lockless no-op when idle) --- */
        deos_cal_tick();

        /* --- NETWORK MONITOR (500 ms keşif + 2 aşamalı watchdog / kurtarma) --- */
        network_monitor_.tick();

        /* --- STATE MACHINE (DURUM MAKİNESİ) Görselleri --- */
        led_controller_.update(get_state(), ms_counter);

        ms_counter += 10;
        k_sleep(K_MSEC(10));
    }
}
