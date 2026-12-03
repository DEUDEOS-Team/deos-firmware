#pragma once

#include "../ITransport.hpp"
#include <deos/deos.h>
#include <stddef.h>

/**
 * @brief Owns the DEOS routing policy and two-phase transport lifecycle on Main STM32.
 *
 * Phase 1 (init_all): registers routing policy and all transport TX callbacks before CAN RX starts.
 * Phase 2 (start_all): starts application-owned Ethernet and LoRa worker threads after deos_start().
 */
class TransportManager {
public:
    TransportManager() = default;

    int init_all();
    void start_all();

    static deos_transport_t routing_policy(deos_node_id_t destination);

private:
    static constexpr size_t kAppTransportCount = 3U;

    struct ManagedTransport {
        const char *name;
        ITransport *transport;
        bool initialized;
    };

    ManagedTransport app_transports_[kAppTransportCount] = {};
};
