#pragma once

#include <deos/deos.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <stdint.h>

/**
 * @brief Vehicle exterior lighting controller (headlights, brake light, turn signals, hazards).
 *
 * Currently drives the Nucleo indicator GPIOs as a hardware proxy until the vehicle's
 * power lighting drivers are connected. Owns its own DEOS_SERVICE_LIGHTING handlers.
 */
class LightingController {
public:
    LightingController();
    LightingController(const LightingController&) = delete;
    LightingController& operator=(const LightingController&) = delete;

    /**
     * @brief Configure lighting output GPIOs.
     */
    int init();

    /**
     * @brief Register DEOS_SERVICE_LIGHTING handlers (must be called after deos_init()).
     */
    void register_handlers();

    /**
     * @brief Refresh physical lighting outputs according to current vehicle state and requests.
     */
    void update(deos_state_t current_state, uint32_t ms_counter);

    int set_light(uint8_t light_id, bool turn_on);
    struct deos_lighting_status_payload get_status() const;

private:
    static int command_rx_cb(const deos_message_t *msg, void *user_data);
    static int get_status_rx_cb(const deos_message_t *msg, void *user_data);

    void on_command(const deos_message_t *msg);
    void on_get_status(const deos_message_t *msg) const;

    struct gpio_dt_spec right_signal_out_; /* led0 proxy (Right signal) */
    struct gpio_dt_spec left_signal_out_;  /* led1 proxy (Left signal) */
    struct gpio_dt_spec brake_light_out_;  /* led2 proxy (Brake light) */

    deos_state_t last_system_state_ = DEOS_STATE_INIT;
    mutable struct k_mutex state_lock_;
    bool req_headlight_ = false;
    bool req_brake_ = false;
    bool req_turn_left_ = false;
    bool req_turn_right_ = false;
    bool req_hazard_ = false;

    /* Output dirty-check cache to avoid redundant GPIO writes every 10 ms tick */
    bool outputs_synced_ = false;
    bool last_right_on_ = false;
    bool last_left_on_ = false;
    bool last_brake_on_ = false;
};
