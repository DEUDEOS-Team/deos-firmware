#include "Stm32CanTransport.hpp"

#include <errno.h>
#include <deos/deos_can.h>
#include <deos/deos_dtc.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#if defined(CONFIG_CAN_MANUAL_RECOVERY_MODE)
#include <zephyr/kernel.h>
#endif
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
    if (self != nullptr) {
        atomic_set(&self->bus_off_flag_, (state == CAN_STATE_BUS_OFF) ? 1 : 0);
    }
}

int Stm32CanTransport::init() {
    const struct device *can_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_can_primary));
    if (!device_is_ready(can_dev)) {
        LOG_ERR("CAN-FD device is not ready");
        deos_dtc_raise(DEOS_DTC_CAN_DEV_NOT_READY, DEOS_DTC_SEVERITY_ERROR);
        return -ENODEV;
    }

    can_dev_ = can_dev;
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

bool Stm32CanTransport::is_bus_off() const {
    return atomic_get(&bus_off_flag_) != 0;
}

void Stm32CanTransport::try_recover() {
#if defined(CONFIG_CAN_MANUAL_RECOVERY_MODE)
    if (can_dev_ != nullptr) {
        const int64_t now_ms = k_uptime_get();
        if ((now_ms - last_recover_ms_) >= kRecoverCooldownMs) {
            last_recover_ms_ = now_ms;
            (void)can_recover(can_dev_, K_MSEC(50));
        }
    }
#endif
}

} // namespace steering::hal::stm32
