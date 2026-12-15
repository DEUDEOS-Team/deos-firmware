#include "Zyt52MotorDriver.hpp"

#include <zephyr/logging/log.h>
#include <zephyr/toolchain.h>

LOG_MODULE_REGISTER(zyt52_motor_driver, LOG_LEVEL_INF);

namespace steering::hal::stm32 {

int Zyt52MotorDriver::init() {
    disable();
    LOG_INF("ZYT52 motor driver template initialized (PWM/ADC hardware hooks ready)");
    return 0;
}

void Zyt52MotorDriver::set_output_permille(int16_t duty_permille) {
    /*
     * TODO(hardware): Bind ZYT52 H-bridge PWM + direction GPIOs from board overlay.
     *   - duty_permille == 0 : disable H-bridge / zero PWM duty
     *   - duty_permille >  0 : right turn direction + |duty_permille| / 1000 PWM
     *   - duty_permille <  0 : left turn direction  + |duty_permille| / 1000 PWM
     */
    ARG_UNUSED(duty_permille);
}

void Zyt52MotorDriver::disable() {
    set_output_permille(0);
}

uint16_t Zyt52MotorDriver::read_current_deci_a() {
    /* TODO(hardware): Replace with STM32 ADC current-sense shunt reading (0.1 A units) */
    return 0U;
}

int16_t Zyt52MotorDriver::read_temp_deci_c() {
    /* TODO(hardware): Replace with NTC thermistor ADC reading (0.1 degC units) */
    return 300; /* 30.0 degC placeholder */
}

} // namespace steering::hal::stm32
