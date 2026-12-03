#pragma once

#include <deos/deos.h>

class ITransport {
public:
    virtual ~ITransport() = default;

    /**
     * @brief Phase 1: Initialize hardware/sockets and register TX callback with DEOS router.
     * Must NOT spawn RX threads yet so all transports finish registration before traffic flows.
     * @return 0 on success, negative error code on failure.
     */
    virtual int init() = 0;

    /**
     * @brief Phase 2: Enable RX interrupts and spawn worker threads.
     * @return 0 on success, negative error code on failure.
     */
    virtual int start() = 0;

    /**
     * @brief Non-blocking enqueue of an outbound DEOS message (K_NO_WAIT).
     * @return 0 on success, negative error code on failure.
     */
    virtual int send(const deos_message_t *msg) = 0;
};
