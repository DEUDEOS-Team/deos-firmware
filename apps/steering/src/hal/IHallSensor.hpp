#pragma once

namespace steering::hal {

/**
 * @brief Hardware-agnostic center-zero Hall / proximity switch interface (ISP / DIP).
 */
class IHallSensor {
public:
    virtual ~IHallSensor() = default;

    /**
     * @brief Configure sensor hardware and perform an initial readiness read.
     * @return 0 on success, negative errno on failure.
     */
    virtual int init() = 0;

    /**
     * @brief True if the Hall sensor peripheral initialized successfully.
     */
    virtual bool is_ready() const = 0;

    /**
     * @brief Sample the Hall sensor state.
     * @param out_active Set true when the magnet / center index is detected (hall == 1).
     * @return 0 on success, negative errno on failure.
     */
    virtual int read(bool &out_active) = 0;
};

} // namespace steering::hal
