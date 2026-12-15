#include "Stm32QdecEncoder.hpp"

#include <errno.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(stm32_qdec_encoder, LOG_LEVEL_INF);

namespace steering::hal::stm32 {

namespace {

#if DT_NODE_EXISTS(DT_ALIAS(steering_encoder))
const struct device *const kQdecDev = DEVICE_DT_GET(DT_ALIAS(steering_encoder));
#define STEERING_DT_QDEC_CPR DT_PROP(DT_ALIAS(steering_encoder), st_counts_per_revolution)
#else
const struct device *const kQdecDev = nullptr;
#define STEERING_DT_QDEC_CPR 0
#endif

/*
 * STM32 TIM1 is a 16-bit counter whose hardware ARR is configured by qdec_stm32.c to:
 *   max_counter_value = UINT16_MAX - (UINT16_MAX % st_counts_per_revolution) - 1
 * Therefore the hardware timer wraps strictly modulo (max_counter_value + 1).
 */
#if (STEERING_DT_QDEC_CPR > 0)
constexpr int64_t kQdecHwModulus =
    static_cast<int64_t>(UINT16_MAX - (UINT16_MAX % static_cast<uint32_t>(STEERING_DT_QDEC_CPR)));
#else
constexpr int64_t kQdecHwModulus = 65536LL;
#endif

constexpr uint32_t kDtQdecCpr = static_cast<uint32_t>(STEERING_DT_QDEC_CPR);

} // namespace

int Stm32QdecEncoder::init() {
    ready_ = false;

#if DT_NODE_EXISTS(DT_ALIAS(steering_encoder))
    if (!device_is_ready(kQdecDev)) {
        LOG_ERR("ZYT52 QDEC encoder device is not ready");
        return -ENODEV;
    }

    uint32_t seed = 0U;
    int rc = read_raw_count(seed);
    if (rc != 0) {
        LOG_ERR("ZYT52 QDEC encoder initial sample fetch failed: %d", rc);
        return -EIO;
    }

    ready_ = true;
    LOG_INF("STM32 TIM1 QDEC encoder ready (DT CPR=%u)", kDtQdecCpr);
    return 0;
#else
    LOG_ERR("ZYT52 QDEC encoder device alias not defined in Devicetree");
    return -ENODEV;
#endif
}

bool Stm32QdecEncoder::is_ready() const {
    return ready_;
}

int Stm32QdecEncoder::read_raw_count(uint32_t &out_count) {
#if DT_NODE_EXISTS(DT_ALIAS(steering_encoder))
    int rc = sensor_sample_fetch_chan(kQdecDev, SENSOR_CHAN_ENCODER_COUNT);
    if (rc != 0) {
        return rc;
    }

    struct sensor_value val = {};
    rc = sensor_channel_get(kQdecDev, SENSOR_CHAN_ENCODER_COUNT, &val);
    if (rc != 0) {
        return rc;
    }

    out_count = static_cast<uint32_t>(val.val1);
    return 0;
#else
    ARG_UNUSED(out_count);
    return -ENODEV;
#endif
}

int64_t Stm32QdecEncoder::wrap_modulus() const {
    return kQdecHwModulus;
}

uint32_t Stm32QdecEncoder::hw_counts_per_rev() const {
    return kDtQdecCpr;
}

} // namespace steering::hal::stm32
