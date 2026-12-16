#include "Zyt52MotorDriver.hpp"

#include <errno.h>
#include <stdlib.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>
#include <zephyr/toolchain.h>

#if defined(CONFIG_PWM) && DT_NODE_HAS_STATUS(DT_ALIAS(steering_pwm), okay)
#include <zephyr/drivers/pwm.h>
#define STEERING_HAS_DT_PWM 1
#else
#define STEERING_HAS_DT_PWM 0
#endif

LOG_MODULE_REGISTER(zyt52_motor_driver, LOG_LEVEL_INF);

namespace steering::hal::stm32 {

namespace {

#if STEERING_HAS_DT_PWM
const struct pwm_dt_spec kMotorPwm = PWM_DT_SPEC_GET(DT_ALIAS(steering_pwm));
#endif

const struct gpio_dt_spec kMotorDirGpio =
    GPIO_DT_SPEC_GET_OR(DT_ALIAS(steering_dir), gpios, {0});
const struct gpio_dt_spec kMotorEnGpio =
    GPIO_DT_SPEC_GET_OR(DT_ALIAS(steering_en), gpios, {0});

} // namespace

int Zyt52MotorDriver::init() {
    ready_ = false;

    if (kMotorEnGpio.port != nullptr) {
        if (!gpio_is_ready_dt(&kMotorEnGpio)) {
            LOG_ERR("Steering H-bridge enable GPIO is not ready");
            return -ENODEV;
        }
        const int rc = gpio_pin_configure_dt(&kMotorEnGpio, GPIO_OUTPUT_INACTIVE);
        if (rc != 0) {
            LOG_ERR("Failed to configure steering H-bridge enable GPIO: %d", rc);
            return rc;
        }
    }

    if (kMotorDirGpio.port != nullptr) {
        if (!gpio_is_ready_dt(&kMotorDirGpio)) {
            LOG_ERR("Steering H-bridge direction GPIO is not ready");
            return -ENODEV;
        }
        const int rc = gpio_pin_configure_dt(&kMotorDirGpio, GPIO_OUTPUT_INACTIVE);
        if (rc != 0) {
            LOG_ERR("Failed to configure steering H-bridge direction GPIO: %d", rc);
            return rc;
        }
    }

#if STEERING_HAS_DT_PWM
    if (!pwm_is_ready_dt(&kMotorPwm)) {
        LOG_ERR("Steering H-bridge PWM peripheral is not ready");
        return -ENODEV;
    }
    const int pwm_rc = pwm_set_pulse_dt(&kMotorPwm, 0U);
    if (pwm_rc != 0) {
        LOG_ERR("Failed to zero steering H-bridge PWM output: %d", pwm_rc);
        return pwm_rc;
    }
    ready_ = true;
    LOG_INF("ZYT52 H-bridge PWM driver initialized (period=%u ns)", kMotorPwm.period);
#else
    ready_ = true;
    LOG_WRN("ZYT52 H-bridge 'steering-pwm' alias not in Devicetree — running in bench/no-PWM mode");
#endif

    return 0;
}

void Zyt52MotorDriver::set_output_permille(int16_t duty_permille) {
    if (!ready_) {
        return;
    }

    int32_t clamped = duty_permille;
    if (clamped > 1000) {
        clamped = 1000;
    } else if (clamped < -1000) {
        clamped = -1000;
    }

    if (clamped == 0) {
#if STEERING_HAS_DT_PWM
        (void)pwm_set_pulse_dt(&kMotorPwm, 0U);
#endif
        if (kMotorEnGpio.port != nullptr) {
            (void)gpio_pin_set_dt(&kMotorEnGpio, 0);
        }
        return;
    }

    if (kMotorDirGpio.port != nullptr) {
        (void)gpio_pin_set_dt(&kMotorDirGpio, (clamped > 0) ? 1 : 0);
    }

#if STEERING_HAS_DT_PWM
    const uint64_t mag = static_cast<uint64_t>(abs(clamped));
    const uint32_t pulse_ns =
        static_cast<uint32_t>((static_cast<uint64_t>(kMotorPwm.period) * mag) / 1000ULL);
    if (pwm_set_pulse_dt(&kMotorPwm, pulse_ns) != 0) {
        if (kMotorEnGpio.port != nullptr) {
            (void)gpio_pin_set_dt(&kMotorEnGpio, 0);
        }
        return;
    }
#endif

    if (kMotorEnGpio.port != nullptr) {
        (void)gpio_pin_set_dt(&kMotorEnGpio, 1);
    }
}

void Zyt52MotorDriver::disable() {
#if STEERING_HAS_DT_PWM
    if (pwm_is_ready_dt(&kMotorPwm)) {
        (void)pwm_set_pulse_dt(&kMotorPwm, 0U);
    }
#endif
    if (kMotorEnGpio.port != nullptr && gpio_is_ready_dt(&kMotorEnGpio)) {
        (void)gpio_pin_set_dt(&kMotorEnGpio, 0);
    }
}

uint16_t Zyt52MotorDriver::read_current_deci_a() {
    /* Populate via STM32 ADC shunt channel once board current-sense pin is assigned */
    return 0U;
}

int16_t Zyt52MotorDriver::read_temp_deci_c() {
    /* Populate via STM32 ADC NTC channel once board thermistor pin is assigned */
    return 300;
}

} // namespace steering::hal::stm32
