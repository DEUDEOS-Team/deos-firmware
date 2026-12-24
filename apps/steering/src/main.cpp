/*
 * DEOS Firmware - Steering ECU Composition Root
 *
 * Target Node:     DEOS_NODE_STEERING (0x11)
 * Primary Service: DEOS_SERVICE_STEERING (0x06)
 *
 * Hardware Swap Guide:
 *   To switch to a different encoder, Hall sensor, motor driver, status LED,
 *   watchdog, or MCU board, add or replace the concrete driver in src/hal/<target>/
 *   and change ONLY the 6 driver declarations below. All domain estimation,
 *   closed-loop PID/watchdog control, NVS parameter storage, and DEOS state
 *   logic remain completely untouched.
 */

#include "app/SteeringApp.hpp"
#include "app/SteeringParamStore.hpp"
#include "domain/SteeringController.hpp"
#include "domain/SteeringPositionEstimator.hpp"
#include "hal/stm32/NucleoStatusLeds.hpp"
#include "hal/stm32/Stm32CanTransport.hpp"
#include "hal/stm32/Stm32HallSensor.hpp"
#include "hal/stm32/Stm32QdecEncoder.hpp"
#include "hal/stm32/Stm32Watchdog.hpp"
#include "hal/stm32/Zyt52MotorDriver.hpp"

int main(void) {
    /* 1. Hardware-dependent drivers (statically allocated, zero heap) */
    static steering::hal::stm32::Stm32QdecEncoder  encoder_hw;
    static steering::hal::stm32::Stm32HallSensor   hall_hw;
    static steering::hal::stm32::Zyt52MotorDriver  motor_hw;
    static steering::hal::stm32::NucleoStatusLeds  leds_hw;
    static steering::hal::stm32::Stm32CanTransport can_hw;
    static steering::hal::stm32::Stm32Watchdog     watchdog_hw;

    /* 2. Hardware-independent domain & DEOS application modules */
    static steering::domain::SteeringPositionEstimator estimator(encoder_hw, hall_hw);
    static steering::domain::SteeringController        controller(motor_hw);
    static steering::app::SteeringParamStore           param_store(estimator, controller);
    static steering::app::SteeringApp                  app(estimator,
                                                           controller,
                                                           param_store,
                                                           leds_hw,
                                                           can_hw,
                                                           watchdog_hw);

    if (app.init() == 0) {
        app.run();
    }

    return 0;
}
