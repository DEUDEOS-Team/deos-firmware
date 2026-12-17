#ifndef HALL_SENSOR_ZEPHYR_H
#define HALL_SENSOR_ZEPHYR_H

#include <stdbool.h>
#include <stdint.h>

struct hall_sensor_snapshot {
    float motor_rpm;
    float vehicle_speed_ms;
    float vehicle_speed_kmh;
    uint16_t speed_cms; /* 0.01 m/s (matches deos_traction_status_payload.current_speed) */
    int8_t direction;   /* +1: forward, -1: reverse, 0: stopped */
    bool ready;
};

int hall_sensor_init(uint32_t update_period_ms);
void hall_sensor_update(void);
void hall_sensor_get_snapshot(struct hall_sensor_snapshot *out);

#endif /* HALL_SENSOR_ZEPHYR_H */
