#include "NetworkMonitor.hpp"
#include "../MainApp.hpp"
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_DECLARE(main_node_app);

NetworkMonitor::NetworkMonitor() {
    for (int i = 0; i < 256; i++) {
        last_heartbeat[i] = 0;
    }
}

void NetworkMonitor::update_heartbeat(MainApp& app, deos_node_id_t node_id, deos_state_t node_reported_state) {
    last_heartbeat[node_id] = k_uptime_get();

    /* Eğer noddan state bilgisi gelmediyse veya unknown ise kontrol etme */
    if (node_reported_state == DEOS_STATE_UNKNOWN) {
        return;
    }

    deos_state_t expected_state = app.get_state();

    /*
     * Fail-Safe Escalation (Split-Brain Koruması):
     * Kritik bir düğüm FAULT veya SAFE bildiriyorsa ve MAIN_STM32 ilk broadcast'i
     * kaçırdıysa, o düğümü ACTIVE'e zorlamak yerine sistemi derhal acil duruma yükselt.
     */
    if (node_reported_state == DEOS_STATE_FAULT && expected_state != DEOS_STATE_FAULT) {
        LOG_ERR("!!! FAIL-SAFE ESCALATION !!! Node 0x%02X reported FAULT while global state is 0x%02X -> FAULT",
                node_id, expected_state);
        app.set_state(DEOS_STATE_FAULT);
        return;
    }
    if (node_reported_state == DEOS_STATE_SAFE &&
        (expected_state == DEOS_STATE_ACTIVE ||
         expected_state == DEOS_STATE_READY ||
         expected_state == DEOS_STATE_CALIBRATING)) {
        LOG_ERR("!!! FAIL-SAFE ESCALATION !!! Node 0x%02X reported SAFE while global state is 0x%02X -> SAFE",
                node_id, expected_state);
        app.set_state(DEOS_STATE_SAFE);
        return;
    }

    /* Gateway'in global state'i ile nodun kendi raporladığı state uyuşmuyor mu? */
    if (node_reported_state != expected_state) {
        LOG_WRN("Node 0x%02X state mismatch! Expected: 0x%02X, Node: 0x%02X. Enforcing...", 
                node_id, expected_state, node_reported_state);
                
        /* Uyuşmayan noda özel (Unicast) yüksek öncelikli State emri göndererek ikna et */
        deos_priority_t prio = (expected_state == DEOS_STATE_SAFE || expected_state == DEOS_STATE_FAULT) 
                                ? DEOS_PRIO_EMERGENCY : DEOS_PRIO_CRITICAL_CONTROL;

        uint8_t state_byte = (uint8_t)expected_state;
        deos_send(node_id, prio, DEOS_CLASS_COMMAND, DEOS_SERVICE_SYSTEM, 
                  DEOS_CMD_SYSTEM_SET_STATE, &state_byte, sizeof(state_byte));
    }
}

void NetworkMonitor::check_watchdog(MainApp& app) {
    int64_t now = k_uptime_get();

    /* İzlenen kritik düğümler */
    deos_node_id_t critical_nodes[] = {
        DEOS_NODE_BMS_MAIN,
        DEOS_NODE_BMS_AUX,
        DEOS_NODE_TRACTION,
        DEOS_NODE_BRAKE,
        DEOS_NODE_STEERING
    };

    for (size_t i = 0; i < ARRAY_SIZE(critical_nodes); i++) {
        deos_node_id_t n = critical_nodes[i];

        /* Eğer nod önceden bağlandıysa (0 değilse) ve üzerinden 2500 ms geçtiyse */
        if (last_heartbeat[n] != 0 && (now - last_heartbeat[n] > 2500)) {
            LOG_ERR("!!! NETWORK WATCHDOG TIMEOUT !!! Node 0x%02X lost!", n);

            /* Nod koptuğu an sistemi acil durum (SAFE) moduna alıyoruz */
            app.set_state(DEOS_STATE_SAFE);

            /* Sürekli aynı hatayı basmamak için sıfırlıyoruz */
            last_heartbeat[n] = 0;
        }
    }
}

void NetworkMonitor::subscribe_heartbeats() {
    deos_node_id_t targets[] = {
        DEOS_NODE_BMS_MAIN,
        DEOS_NODE_BMS_AUX,
        DEOS_NODE_TRACTION,
        DEOS_NODE_BRAKE,
        DEOS_NODE_STEERING
    };

    for (size_t i = 0; i < ARRAY_SIZE(targets); i++) {
        int ret = deos_subscribe(targets[i], DEOS_SERVICE_SYSTEM,
                                 DEOS_CMD_SYSTEM_HEARTBEAT, 1000, 0);
        if (ret == 0) {
            LOG_INF("Subscribed to HEARTBEAT from node 0x%02X @ 1000 ms (TTL: 0)", targets[i]);
        } else {
            LOG_WRN("Failed to subscribe to node 0x%02X: %d", targets[i], ret);
        }
    }
}
