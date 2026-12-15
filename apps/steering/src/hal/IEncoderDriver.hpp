#pragma once

#include <stdint.h>

namespace steering::hal {

/**
 * @brief Hardware-agnostic rotary encoder interface (ISP / DIP).
 *
 * Swap concrete implementations in src/hal/ when changing encoder hardware
 * (e.g. STM32 TIM QDEC, SPI magnetic absolute encoder, CAN encoder) without
 * modifying any angle estimation or control code.
 */
class IEncoderDriver {
public:
    virtual ~IEncoderDriver() = default;

    /**
     * @brief Initialize hardware encoder peripheral and verify readiness.
     * @return 0 on success, negative errno (-ENODEV / -EIO) on failure.
     */
    virtual int init() = 0;

    /**
     * @brief True if the encoder peripheral initialized successfully.
     */
    virtual bool is_ready() const = 0;

    /**
     * @brief Read the current raw hardware counter tick value.
     * @param out_count Populated with the current counter reading on success.
     * @return 0 on success, negative errno on read error.
     */
    virtual int read_raw_count(uint32_t &out_count) = 0;

    /**
     * @brief Hardware counter rollover modulus used for wrap-safe delta tracking.
     *
     * For example, STM32 16-bit QDEC wraps modulo (ARR + 1), while a 24-bit
     * or 32-bit encoder exposes its respective full-scale count modulus.
     */
    virtual int64_t wrap_modulus() const = 0;

    /**
     * @brief Compile-time hardware counts-per-revolution (e.g. Devicetree QDEC CPR),
     *        or 0 if the driver does not enforce a fixed hardware CPR.
     */
    virtual uint32_t hw_counts_per_rev() const = 0;
};

} // namespace steering::hal
