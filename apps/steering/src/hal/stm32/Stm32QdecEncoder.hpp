#pragma once

#include "../IEncoderDriver.hpp"

namespace steering::hal::stm32 {

/**
 * @brief STM32 TIM1 hardware quadrature encoder driver (Zephyr st,stm32-qdec).
 *
 * Binds to Devicetree alias `steering_encoder`. Swap this class for another
 * IEncoderDriver implementation when changing encoder hardware or MCU.
 */
class Stm32QdecEncoder final : public IEncoderDriver {
public:
    Stm32QdecEncoder() = default;

    int init() override;
    bool is_ready() const override;
    int read_raw_count(uint32_t &out_count) override;
    int64_t wrap_modulus() const override;
    uint32_t hw_counts_per_rev() const override;

private:
    bool ready_{false};
};

} // namespace steering::hal::stm32
