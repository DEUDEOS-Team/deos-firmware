#include "SteeringPositionEstimator.hpp"

#include <errno.h>
#include <limits.h>
#include <math.h>
#include <stdlib.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(steering_estimator, LOG_LEVEL_INF);

namespace steering::domain {

SteeringPositionEstimator::SteeringPositionEstimator(hal::IEncoderDriver &encoder,
                                                     hal::IHallSensor &hall)
    : encoder_(encoder), hall_(hall) {
    k_mutex_init(&lock_);
}

bool SteeringPositionEstimator::is_cfg_complete(const SteeringHwConfig &cfg) {
    if (cfg.encoder_cpr == 0U) {
        return false;
    }
    if (!isfinite(cfg.gearbox_ratio) ||
        cfg.gearbox_ratio < kMinGearboxRatio ||
        cfg.gearbox_ratio > kMaxGearboxRatio) {
        return false;
    }
    if (!isfinite(cfg.ratio_weight) ||
        cfg.ratio_weight < kMinRatioWeight ||
        cfg.ratio_weight > kMaxRatioWeight) {
        return false;
    }
    return true;
}

/* Must be called with lock_ held */
void SteeringPositionEstimator::recompute_angles_locked() {
    state_.encoder_cpr   = hw_cfg_.encoder_cpr;
    state_.gearbox_ratio = hw_cfg_.gearbox_ratio;
    state_.ratio_weight  = hw_cfg_.ratio_weight;
    state_.hw_configured = is_cfg_complete(hw_cfg_);

    /* Refuse unsafe angle calculations until Ground Control configures mechanical constants */
    if (!state_.hw_configured) {
        state_.steering_wheel_angle_cdeg = 0;
        state_.wheel_angle_cdeg = 0;
        return;
    }

    /* Single Source of Truth (SSOT): counts_per_sw_rev derived dynamically from runtime config */
    const double counts_per_sw_rev =
        static_cast<double>(hw_cfg_.encoder_cpr) * static_cast<double>(hw_cfg_.gearbox_ratio);
    if (!isfinite(counts_per_sw_rev) || counts_per_sw_rev <= 0.0) {
        state_.steering_wheel_angle_cdeg = 0;
        state_.wheel_angle_cdeg = 0;
        return;
    }

    const int64_t rel_counts = state_.raw_counts - state_.zero_offset_counts;
    const double sw_cdeg_d = (static_cast<double>(rel_counts) * 36000.0) / counts_per_sw_rev;
    double sw_rounded = (sw_cdeg_d >= 0.0) ? floor(sw_cdeg_d + 0.5) : ceil(sw_cdeg_d - 0.5);

    if (sw_rounded > static_cast<double>(INT32_MAX)) {
        sw_rounded = static_cast<double>(INT32_MAX);
    } else if (sw_rounded < static_cast<double>(INT32_MIN)) {
        sw_rounded = static_cast<double>(INT32_MIN);
    }

    const int32_t sw_cdeg = static_cast<int32_t>(sw_rounded);
    state_.steering_wheel_angle_cdeg = sw_cdeg;

    /* Linear mapping: tyre_angle = ratio_weight * steering_wheel_angle (overflow-safe double clamp) */
    const double tyre_d = static_cast<double>(sw_cdeg) * static_cast<double>(hw_cfg_.ratio_weight);
    double tyre_rounded = (tyre_d >= 0.0) ? floor(tyre_d + 0.5) : ceil(tyre_d - 0.5);

    if (tyre_rounded > static_cast<double>(INT16_MAX)) {
        tyre_rounded = static_cast<double>(INT16_MAX);
    } else if (tyre_rounded < static_cast<double>(INT16_MIN)) {
        tyre_rounded = static_cast<double>(INT16_MIN);
    }
    state_.wheel_angle_cdeg = static_cast<int16_t>(tyre_rounded);
}

/* Must be called with lock_ held */
void SteeringPositionEstimator::apply_encoder_sample_locked(uint32_t cur_hw) {
    if (!hw_count_seeded_) {
        prev_hw_count_ = cur_hw;
        hw_count_seeded_ = true;
        return;
    }

    const int64_t modulus = encoder_.wrap_modulus();
    int64_t delta = static_cast<int64_t>(cur_hw) - static_cast<int64_t>(prev_hw_count_);
    if (modulus > 0) {
        if (delta > (modulus / 2)) {
            delta -= modulus;
        } else if (delta < -(modulus / 2)) {
            delta += modulus;
        }
    }

    prev_hw_count_ = cur_hw;
    state_.raw_counts += delta;
    recompute_angles_locked();
}

int SteeringPositionEstimator::init(bool *out_hall_ready, bool *out_encoder_ready) {
    int ret = 0;

    int hall_rc = hall_.init();
    bool hall_ok = (hall_rc == 0) && hall_.is_ready();
    bool init_hall_val = false;
    if (hall_ok) {
        const int read_rc = hall_.read(init_hall_val);
        if (read_rc != 0) {
            hall_ok = false;
            hall_rc = read_rc;
        }
        (void)hall_.consume_rising_edge();
    }
    if (!hall_ok) {
        ret = (hall_rc != 0) ? hall_rc : -ENODEV;
    }

    int enc_rc = encoder_.init();
    bool enc_ok = (enc_rc == 0) && encoder_.is_ready();
    uint32_t seed_cnt = 0U;
    bool seeded = false;
    if (enc_ok) {
        const int read_rc = encoder_.read_raw_count(seed_cnt);
        if (read_rc == 0) {
            seeded = true;
        } else {
            enc_ok = false;
            enc_rc = read_rc;
        }
    }
    if (!enc_ok && ret == 0) {
        ret = (enc_rc != 0) ? enc_rc : -ENODEV;
    }

    k_mutex_lock(&lock_, K_FOREVER);
    /* Start unconfigured (0 / NAN) and unhomed (zero_offset_counts = 0) */
    hw_cfg_ = SteeringHwConfig{};

    state_ = SteeringSensorSnapshot{};
    state_.hall_active   = init_hall_val;
    state_.encoder_ready = enc_ok;
    state_.hall_ready    = hall_ok;

    prev_hw_count_   = seed_cnt;
    hw_count_seeded_ = seeded;
    prev_hall_       = init_hall_val;
    k_mutex_unlock(&lock_);

    if (out_hall_ready != nullptr) {
        *out_hall_ready = hall_ok;
    }
    if (out_encoder_ready != nullptr) {
        *out_encoder_ready = enc_ok;
    }

    if (hall_ok && enc_ok) {
        LOG_INF("Steering position estimator ready (HW encoder CPR=%u, awaiting NVS/GCS config)",
                encoder_.hw_counts_per_rev());
    }
    return ret;
}

uint32_t SteeringPositionEstimator::hw_encoder_cpr() const {
    return encoder_.hw_counts_per_rev();
}

int SteeringPositionEstimator::set_hw_config(const SteeringHwConfig &cfg, bool *out_cpr_mismatch) {
    if (out_cpr_mismatch != nullptr) {
        *out_cpr_mismatch = false;
    }

    /* Validate any finite fields before mutating state */
    if (isfinite(cfg.gearbox_ratio) &&
        (cfg.gearbox_ratio < kMinGearboxRatio || cfg.gearbox_ratio > kMaxGearboxRatio)) {
        return -EINVAL;
    }
    if (isfinite(cfg.ratio_weight) &&
        (cfg.ratio_weight < kMinRatioWeight || cfg.ratio_weight > kMaxRatioWeight)) {
        return -EINVAL;
    }

    const uint32_t hw_cpr = encoder_.hw_counts_per_rev();
    const bool mismatch = (hw_cpr > 0U && cfg.encoder_cpr > 0U && cfg.encoder_cpr != hw_cpr);
    if (out_cpr_mismatch != nullptr) {
        *out_cpr_mismatch = mismatch;
    }
    if (mismatch) {
        LOG_WRN("Rejected encoder_cpr (%u) != hardware encoder CPR (%u)", cfg.encoder_cpr, hw_cpr);
        return -EINVAL;
    }

    k_mutex_lock(&lock_, K_FOREVER);
    hw_cfg_ = cfg;
    recompute_angles_locked();
    const bool complete = state_.hw_configured;
    k_mutex_unlock(&lock_);

    return complete ? 0 : -EAGAIN;
}

SteeringHwConfig SteeringPositionEstimator::get_hw_config() const {
    k_mutex_lock(&lock_, K_FOREVER);
    const SteeringHwConfig copy = hw_cfg_;
    k_mutex_unlock(&lock_);
    return copy;
}

void SteeringPositionEstimator::reset_hw_config() {
    k_mutex_lock(&lock_, K_FOREVER);
    hw_cfg_ = SteeringHwConfig{};
    recompute_angles_locked();
    k_mutex_unlock(&lock_);
}

bool SteeringPositionEstimator::is_configured() const {
    k_mutex_lock(&lock_, K_FOREVER);
    const bool ok = state_.hw_configured;
    k_mutex_unlock(&lock_);
    return ok;
}

bool SteeringPositionEstimator::is_homed() const {
    k_mutex_lock(&lock_, K_FOREVER);
    const bool ok = state_.homed;
    k_mutex_unlock(&lock_);
    return ok;
}

EstimatorUpdateResult SteeringPositionEstimator::update(bool allow_recal) {
    EstimatorUpdateResult res{};

    /* Perform hardware reads strictly outside the mutex critical section */
    bool hall_now = false;
    const bool hall_read_ok = hall_.is_ready() && (hall_.read(hall_now) == 0);
    const bool hall_irq_edge = hall_read_ok && hall_.consume_rising_edge();

    uint32_t enc_raw = 0U;
    const bool enc_read_ok = encoder_.is_ready() && (encoder_.read_raw_count(enc_raw) == 0);

    res.encoder_fault = !enc_read_ok;
    res.hall_fault    = !hall_read_ok;

    bool log_recal = false;
    bool log_ignored = false;
    int16_t logged_angle = 0;
    uint32_t logged_count = 0U;

    k_mutex_lock(&lock_, K_FOREVER);
    state_.encoder_ready = enc_read_ok;
    state_.hall_ready    = hall_read_ok;

    if (enc_read_ok) {
        apply_encoder_sample_locked(enc_raw);
    }

    if (hall_read_ok) {
        state_.hall_active = hall_now;
    } else {
        hall_now = false;
        state_.hall_active = false;
    }

    const bool rising_pass = hall_irq_edge || (hall_now && !prev_hall_);

    /*
     * Runtime Hall + encoder drift-recalibration gate:
     * Only run automatic +-10.00 deg drift correction AFTER initial center homing
     * (state_.homed == true) has been established via STEERING_ZERO_CENTER, so an
     * off-center boot offset can never falsely zero on an outer shaft revolution.
     */
    if (enc_read_ok && hall_read_ok && state_.hw_configured && state_.homed && rising_pass) {
        const int16_t tyre_angle = state_.wheel_angle_cdeg;
        logged_angle = tyre_angle;

        if (allow_recal &&
            tyre_angle >= -kZeroToleranceCdeg &&
            tyre_angle <= kZeroToleranceCdeg) {
            state_.zero_offset_counts = state_.raw_counts;
            recompute_angles_locked();
            state_.recal_count++;
            logged_count = state_.recal_count;
            res.recalibrated = true;
            log_recal = true;
        } else {
            state_.ignored_hall_count++;
            log_ignored = true;
        }
    }

    prev_hall_ = hall_now;
    k_mutex_unlock(&lock_);

    /* Logging strictly outside mutex critical section */
    if (log_recal) {
        LOG_INF("[HALL ZERO] Recalibrated center (drift=%d.%02d deg, count=%u)",
                logged_angle / 100, abs(logged_angle) % 100, logged_count);
    } else if (log_ignored) {
        LOG_DBG("[HALL ZERO] Ignored pass at tyre=%d.%02d deg (outside +-10.00 deg tolerance)",
                logged_angle / 100, abs(logged_angle) % 100);
    }

    return res;
}

int SteeringPositionEstimator::capture_raw_counts(int64_t &out_raw_counts) {
    uint32_t enc_raw = 0U;
    if (!encoder_.is_ready()) {
        return -ENODEV;
    }
    const int rc = encoder_.read_raw_count(enc_raw);
    if (rc != 0) {
        return rc;
    }

    k_mutex_lock(&lock_, K_FOREVER);
    apply_encoder_sample_locked(enc_raw);
    out_raw_counts = state_.raw_counts;
    k_mutex_unlock(&lock_);
    return 0;
}

void SteeringPositionEstimator::apply_zero_offset(int64_t zero_counts) {
    k_mutex_lock(&lock_, K_FOREVER);
    state_.zero_offset_counts = zero_counts;
    state_.homed = true;
    recompute_angles_locked();
    k_mutex_unlock(&lock_);
}

void SteeringPositionEstimator::set_zero_here() {
    int64_t cur_counts = 0;
    if (capture_raw_counts(cur_counts) == 0) {
        apply_zero_offset(cur_counts);
    }
}

void SteeringPositionEstimator::clear_homing() {
    k_mutex_lock(&lock_, K_FOREVER);
    state_.zero_offset_counts = 0;
    state_.homed = false;
    recompute_angles_locked();
    k_mutex_unlock(&lock_);
}

SteeringSensorSnapshot SteeringPositionEstimator::get_snapshot() const {
    k_mutex_lock(&lock_, K_FOREVER);
    const SteeringSensorSnapshot copy = state_;
    k_mutex_unlock(&lock_);
    return copy;
}

} // namespace steering::domain
