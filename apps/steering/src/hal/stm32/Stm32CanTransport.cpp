#include "Stm32CanTransport.hpp"

#include <errno.h>
#include <deos/deos_can.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(stm32_can_transport, LOG_LEVEL_INF);

namespace steering::hal::stm32 {

/* ISR context: set atomic flag only (no logging or mutexes in ISR) */
void Stm32CanTransport::can_state_change_isr(const struct device *dev,
                                             struct can_state_change_callback *callback,
                                             enum can_state state,
                                             struct can_bus_err_cnt err_cnt) {
    ARG_UNUSED(dev);
    ARG_UNUSED(err_cnt);

    if (state == CAN_STATE_BUS_OFF && callback != nullptr) {
        auto *ctx = CONTAINER_OF(callback, StateCallbackContext, cb);
        if (ctx->bus_off_flag != nullptr) {
            atomic_set(ctx->bus_off_flag, 1);
        }
    }
}

int Stm32CanTransport::init() {
    const struct device *can_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_can_primary));
    if (!device_is_ready(can_dev)) {
        LOG_ERR("CAN-FD device is not ready");
        return -ENODEV;
    }

    int ret = deos_can_transport_init(can_dev);
    if (ret != 0) {
        LOG_ERR("DEOS CAN-FD transport init failed: %d", ret);
        return ret;
    }

    atomic_set(&bus_off_flag_, 0);
    cb_ctx_.bus_off_flag = &bus_off_flag_;
    can_init_state_change_callback(&cb_ctx_.cb, &Stm32CanTransport::can_state_change_isr);
    (void)can_add_state_change_callback(can_dev, &cb_ctx_.cb);

    return 0;
}

int Stm32CanTransport::start() {
    int ret = deos_can_transport_start();
    if (ret != 0) {
        LOG_ERR("deos_can_transport_start failed: %d", ret);
    }
    return ret;
}

bool Stm32CanTransport::consume_bus_off_event() {
    return atomic_cas(&bus_off_flag_, 1, 0);
}

} // namespace steering::hal::stm32
