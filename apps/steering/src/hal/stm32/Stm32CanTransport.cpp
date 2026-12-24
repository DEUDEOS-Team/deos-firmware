#include "Stm32CanTransport.hpp"

#include <errno.h>
#include <deos/deos_can.h>
#include <deos/deos_dtc.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(stm32_can_transport, LOG_LEVEL_INF);

namespace steering::hal::stm32 {

/* ISR context: set atomic flag only (no logging or mutexes in ISR) */
void Stm32CanTransport::can_state_change_isr(const struct device *dev,
                                             enum can_state state,
                                             struct can_bus_err_cnt err_cnt,
                                             void *user_data) {
    ARG_UNUSED(dev);
    ARG_UNUSED(err_cnt);

    auto *self = static_cast<Stm32CanTransport *>(user_data);
    if (self != nullptr && state == CAN_STATE_BUS_OFF) {
        atomic_set(&self->bus_off_flag_, 1);
    }
}

int Stm32CanTransport::init() {
    const struct device *can_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_can_primary));
    if (!device_is_ready(can_dev)) {
        LOG_ERR("CAN-FD device is not ready");
        deos_dtc_raise(DEOS_DTC_CAN_DEV_NOT_READY, DEOS_DTC_SEVERITY_ERROR);
        return -ENODEV;
    }

    atomic_set(&bus_off_flag_, 0);
    /* Arm Bus-Off state callback before deos_can_transport_init() starts the controller */
    can_set_state_change_callback(can_dev, &Stm32CanTransport::can_state_change_isr, this);

    int ret = deos_can_transport_init(can_dev);
    if (ret != 0) {
        LOG_ERR("DEOS CAN-FD transport init failed: %d", ret);
        return ret;
    }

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
