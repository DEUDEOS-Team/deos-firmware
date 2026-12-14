#include "steering_actuator.h"

#include <stdlib.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(steering_actuator, LOG_LEVEL_INF);

static K_MUTEX_DEFINE(g_act_lock);

static struct {
    int16_t  target_angle_cdeg;
    uint16_t target_ang_vel_cdeg_s;
    int16_t  duty_permille;
    uint16_t motor_current_deci_a;
    int16_t  motor_temp_deci_c;
    uint16_t kp_centi;
    uint16_t ki_centi;
    uint16_t kd_centi;
    uint16_t deadband_cdeg;
    uint16_t current_limit_deci_a;
    uint16_t cmd_timeout_ms;
    int32_t  integral_accum;
    int16_t  prev_error_cdeg;
    int64_t  last_cmd_ms;
    bool     tracking;
    bool     cmd_timed_out;
} g_act;

/* ========================================================================= */
/*                 HARDWARE DRIVER PLACEHOLDER HOOKS (ZYT52)                 */
/* ========================================================================= */

static void hw_motor_apply_output_placeholder(int16_t duty_permille)
{
    /*
     * TODO(hardware): Bind ZYT52 H-bridge PWM + direction GPIOs from board overlay.
     *   - duty_permille == 0 : disable H-bridge / zero PWM duty
     *   - duty_permille >  0 : right turn direction + |duty_permille| / 1000 PWM
     *   - duty_permille <  0 : left turn direction  + |duty_permille| / 1000 PWM
     */
    ARG_UNUSED(duty_permille);
}

static uint16_t hw_read_motor_current_deci_a_placeholder(void)
{
    /* TODO(hardware): Replace with STM32 ADC current-sense shunt reading (0.1 A units) */
    return 0U;
}

static int16_t hw_read_motor_temp_deci_c_placeholder(void)
{
    /* TODO(hardware): Replace with NTC thermistor ADC reading (0.1 degC units) */
    return 300; /* 30.0 degC placeholder */
}

/* ========================================================================= */
/*                           PUBLIC ACTUATOR API                             */
/* ========================================================================= */

int steering_actuator_init(void)
{
    k_mutex_lock(&g_act_lock, K_FOREVER);
    g_act.target_angle_cdeg     = 0;
    g_act.target_ang_vel_cdeg_s = 0;
    g_act.duty_permille         = 0;
    g_act.motor_current_deci_a  = 0;
    g_act.motor_temp_deci_c     = 300;
    g_act.kp_centi              = 100U; /* 1.00 default PID Kp template */
    g_act.ki_centi              = 0U;
    g_act.kd_centi              = 0U;
    g_act.deadband_cdeg         = STEERING_ACTUATOR_DEFAULT_DEADBAND_CDEG;
    g_act.current_limit_deci_a  = STEERING_ACTUATOR_DEFAULT_CURRENT_LIM_DA;
    g_act.cmd_timeout_ms        = STEERING_ACTUATOR_DEFAULT_CMD_TIMEOUT_MS;
    g_act.integral_accum        = 0;
    g_act.prev_error_cdeg       = 0;
    g_act.last_cmd_ms           = 0;
    g_act.tracking              = false;
    g_act.cmd_timed_out         = false;
    hw_motor_apply_output_placeholder(0);
    k_mutex_unlock(&g_act_lock);

    LOG_INF("Steering ZYT52 actuator template initialized (PWM/ADC hooks ready)");
    return 0;
}

int steering_actuator_set_target(int16_t target_angle_cdeg, uint16_t target_ang_vel_cdeg_s)
{
    int64_t now = k_uptime_get();

    k_mutex_lock(&g_act_lock, K_FOREVER);
    g_act.target_angle_cdeg     = target_angle_cdeg;
    g_act.target_ang_vel_cdeg_s = target_ang_vel_cdeg_s;
    g_act.last_cmd_ms           = now;
    g_act.tracking              = true;
    g_act.cmd_timed_out         = false;
    k_mutex_unlock(&g_act_lock);

    return 0;
}

void steering_actuator_stop(void)
{
    k_mutex_lock(&g_act_lock, K_FOREVER);
    g_act.tracking       = false;
    g_act.duty_permille  = 0;
    g_act.integral_accum = 0;
    g_act.prev_error_cdeg = 0;
    hw_motor_apply_output_placeholder(0);
    k_mutex_unlock(&g_act_lock);
}

bool steering_actuator_control_tick(int16_t current_angle_cdeg, bool allow_drive)
{
    int64_t now = k_uptime_get();
    uint16_t sampled_curr = hw_read_motor_current_deci_a_placeholder();
    int16_t sampled_temp = hw_read_motor_temp_deci_c_placeholder();
    bool just_timed_out = false;

    k_mutex_lock(&g_act_lock, K_FOREVER);
    g_act.motor_current_deci_a = sampled_curr;
    g_act.motor_temp_deci_c = sampled_temp;

    if (!allow_drive || !g_act.tracking) {
        g_act.tracking = false;
        g_act.duty_permille = 0;
        g_act.integral_accum = 0;
        hw_motor_apply_output_placeholder(0);
        k_mutex_unlock(&g_act_lock);
        return false;
    }

    /* Command timeout watchdog while actively tracking */
    if (g_act.cmd_timeout_ms > 0U &&
        (now - g_act.last_cmd_ms) > (int64_t)g_act.cmd_timeout_ms) {
        g_act.tracking = false;
        g_act.cmd_timed_out = true;
        g_act.duty_permille = 0;
        g_act.integral_accum = 0;
        hw_motor_apply_output_placeholder(0);
        just_timed_out = true;
        k_mutex_unlock(&g_act_lock);
        return just_timed_out;
    }

    /* Overcurrent protection hook */
    if (sampled_curr > g_act.current_limit_deci_a) {
        g_act.duty_permille = 0;
        hw_motor_apply_output_placeholder(0);
        k_mutex_unlock(&g_act_lock);
        return false;
    }

    /* Closed-loop position PID placeholder (error in 0.01 deg) */
    int32_t error = (int32_t)g_act.target_angle_cdeg - (int32_t)current_angle_cdeg;
    if (abs(error) <= (int32_t)g_act.deadband_cdeg) {
        g_act.duty_permille = 0;
        g_act.prev_error_cdeg = 0;
        hw_motor_apply_output_placeholder(0);
        k_mutex_unlock(&g_act_lock);
        return false;
    }

    g_act.integral_accum += error;
    if (g_act.integral_accum > 50000) {
        g_act.integral_accum = 50000;
    } else if (g_act.integral_accum < -50000) {
        g_act.integral_accum = -50000;
    }

    int32_t deriv = error - (int32_t)g_act.prev_error_cdeg;
    g_act.prev_error_cdeg = (int16_t)error;

    int32_t out = ((int32_t)g_act.kp_centi * error +
                   (int32_t)g_act.ki_centi * g_act.integral_accum / 100 +
                   (int32_t)g_act.kd_centi * deriv) / 100;

    if (out > 1000) {
        out = 1000;
    } else if (out < -1000) {
        out = -1000;
    }

    g_act.duty_permille = (int16_t)out;
    hw_motor_apply_output_placeholder(g_act.duty_permille);
    k_mutex_unlock(&g_act_lock);

    return false;
}

void steering_actuator_set_pid(uint16_t kp_centi, uint16_t ki_centi,
                               uint16_t kd_centi, uint16_t deadband_cdeg)
{
    k_mutex_lock(&g_act_lock, K_FOREVER);
    g_act.kp_centi = kp_centi;
    g_act.ki_centi = ki_centi;
    g_act.kd_centi = kd_centi;
    g_act.deadband_cdeg = deadband_cdeg;
    k_mutex_unlock(&g_act_lock);
}

void steering_actuator_set_safety_limits(uint16_t current_limit_deci_a, uint16_t cmd_timeout_ms)
{
    k_mutex_lock(&g_act_lock, K_FOREVER);
    g_act.current_limit_deci_a = current_limit_deci_a;
    g_act.cmd_timeout_ms = cmd_timeout_ms;
    k_mutex_unlock(&g_act_lock);
}

void steering_actuator_get_telemetry(struct steering_actuator_telemetry *out)
{
    if (!out) {
        return;
    }
    k_mutex_lock(&g_act_lock, K_FOREVER);
    out->target_angle_cdeg       = g_act.target_angle_cdeg;
    out->target_ang_vel_cdeg_s   = g_act.target_ang_vel_cdeg_s;
    out->commanded_duty_permille = g_act.duty_permille;
    out->motor_current_deci_a    = g_act.motor_current_deci_a;
    out->motor_temp_deci_c       = g_act.motor_temp_deci_c;
    out->is_tracking_target      = g_act.tracking;
    out->cmd_timed_out           = g_act.cmd_timed_out;
    k_mutex_unlock(&g_act_lock);
}
