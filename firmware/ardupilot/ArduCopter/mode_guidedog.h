#pragma once

// GuideDog mode, and the BreadCrumb recorder that feeds it. Included by mode.h.

#include <AP_HAL/utility/RingBuffer.h>
#include "hawk_core.h"

/*
  BreadCrumb records terrain height and wind along the way out in any mode while GPS works. GuideDog then flies back along
  that trail without GPS and lands on the raised home pad.
 */
class ModeGuideDog : public Mode {
public:
    ModeGuideDog(void);
    Number mode_number() const override { return Number::GUIDEDOG; }

    bool init(bool ignore_checks) override;
    void run() override;

    bool requires_position() const override { return false; }
    bool has_manual_throttle() const override { return false; }
    bool allows_arming(AP_Arming::Method method) const override { return false; }
    bool is_autopilot() const override { return true; }
    bool is_landing() const override { return out.state >= hawk::State::LAND; }
    bool enabled() const override { return enable > 0; }

    // Samples the sensors and records crumbs, in every mode. Called by the scheduler at the main loop rate.
    void update();

    static const struct AP_Param::GroupInfo var_info[];

protected:
    const char *name() const override { return "GuideDog"; }
    const char *name4() const override { return "GDOG"; }

private:
    AP_Int8 enable;
    AP_Int8 automatic;
    AP_Float drag;
    AP_Float hover_rpm;
    AP_Float pad_radius_m;
    AP_Float pad_height_m;
    AP_Float return_alt_m;
    AP_Int16 trail_length_m;

    // What the main loop hands to the navigation thread every 20 ms
    struct Item {
        hawk::Sample sample;
        bool reset, lose_gps, go_home;
    };

    // What the navigation thread hands back
    struct Output {
        uint32_t ms;
        hawk::State state;
        bool turning;
        hawk::LandedOn landed_on;
        bool aligned, trail_full;
        uint16_t crumbs;
        float want[2], climb, heading, pos[2], vel[2], air[2], wind[2], sigma, compass_error, z, terrain;
    };

    hawk::Core *core;
    ObjectBuffer<Item> *queue;
    HAL_Semaphore sem;
    Output shared, out;         // out is the main loop's own copy

    bool tried_start, was_armed, reset_wanted, go_wanted, offered, warned_full;
    Vector3f accel_sum, gyro_sum, gyro_drift;
    uint8_t gyro_index;
    uint16_t accel_count;
    uint32_t last_sample_us, last_gps_ms, last_tof_ms, tof_seen_ms, last_log_ms;
    uint16_t late;
    Location gps_origin;
    hawk::State told;

    void start();
    void thread();
    hawk::Config config() const;
    bool gps_lost() const;
    void read_ranges(hawk::Sample &s);
    void announce();
    void log() const;
    void log(const hawk::Sample &s) const;
};
