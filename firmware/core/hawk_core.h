// HawkRTH core: BreadCrumb (map the way out with GPS) and GuideDog (fly back without it).
//
// C++ port of scripts/navigator.py and scripts/planner.py with no autopilot code in it, so ArduPilot, PX4 and the Python
// test bench share it. SI units. World frame is ENU with home as origin, body frame is forward-left-up, yaw is
// anticlockwise from east. Heights are above the home pad's surface.
#pragma once

#include <stddef.h>
#include <stdint.h>

#ifndef HAWK_REAL
#define HAWK_REAL float
#endif

namespace hawk {

typedef HAWK_REAL real;

struct Config {
    real drag = 0.303f;             // rotor drag / mass at hover rotor speed, 1/s
    bool pad = true;                // a raised home pad exists; without one it lands on its position estimate
    real pad_radius = 0.6f;
    real pad_height = 0.05f;
    real rest_height = 0.016f;      // height of the vehicle's reference point when landed
    real tof_offset = 0.016f;       // reference point height minus ToF reading, on level ground
    real height = 1.0f;             // return height above home
    real min_agl = 0.6f;            // but never closer than this to the terrain
    uint16_t max_crumbs = 2000;     // 0.1 m each
    uint32_t seed = 1;
};

struct Sample {                     // one every 20 ms
    real dt;
    real roll, pitch, yaw;
    real f[3];                      // accelerometer, m/s/s, about +9.8 in z at rest
    bool have_gyro;                 // without one, roll and pitch have to stay good when GPS is gone
    real gyro[3];                   // mean rate over dt, rad/s, bias removed
    real tof;                       // downward range, or negative if there is none
    real ir[5];                     // forward ranges from right to left; a large value means clear
    real rotor_ratio;               // sum of rotor speeds / the same sum in hover, or 0 if unknown
    bool gps_new;
    real gps_pos[2], gps_vel[2];    // relative to any fixed point; the average before take-off becomes home
    bool airborne;
};

enum class State : uint8_t { ALIGN, MAP, LOST, BRAKE, RETURN, SEARCH, CROSS, LAND, LANDED };
enum class LandedOn : uint8_t { NONE, PAD, ESTIMATE, UNCERTAIN };

struct Crumb {
    real x, y, h, wind[2];
    real lo, hi;                    // terrain heights within +-0.2 m of trail
};

struct Random {
    uint32_t s;
    real spare;
    bool have_spare;
    void seed(uint32_t v);
    real uniform();
    real normal();
};

// p, v, mean wind, accelerometer bias, tilt-error acceleration, compass bias, drag scale, gust, wind ramp
class HorizontalEKF {
public:
    static const uint8_t N = 16, P = 0, V = 2, W = 4, B = 6, T = 8, D = 10, K = 11, U = 12, A = 14;
    real x[N], cov[N][N];
    real gust, gust_mean[2], gust_var, drag;
    real tilt_noise;                // how fast the tilt error wanders, (m/s/s)^2/s
    bool gust_ready, gps_lost;

    void init(real drag_nominal);
    void predict(real dt, const real f_level[3], real yaw, const real *wind_map);
    real update_drag(const real f_body[3], real yaw, real ratio);
    void learn_gust(real dt, const real f_body[3], real yaw, real ratio, const real ground_vel[2]);
    void update_gps(const real pos[2], const real vel[2]);

private:
    real update(uint8_t m, const real *r, const real (*H)[N], const real *noise);
};

// Did the wind change, or did my attitude drift? See WindModels in navigator.py.
class WindModels {
public:
    void init(const HorizontalEKF &ekf);
    void step(real dt, const real f_level[3], const real f_body[3], real yaw, real ratio, const real wind_map[2], HorizontalEKF &out);
    void remove_tilt(HorizontalEKF &out, real tilt[2]);     // hand the estimated tilt error over to the attitude
    bool map_valid;

private:
    static const uint8_t KEEP = 5;
    HorizontalEKF models[KEEP + 2];
    real score[KEEP + 2];
    uint8_t n;
    real since;
};

class Vertical {
public:
    real x[4], cov[4][4];           // z, vz, accelerometer bias, terrain height
    real agl;
    void init(real rest_height, real offset);
    void rest(real dt, real f_up);
    real step(real dt, real f_up, real tof, real cos_tilt, bool clear);

private:
    real sigma, tof_offset, recent[5];
    uint8_t n_recent, far;
};

// 5-ray obstacle detours, from planner.py
class Planner {
public:
    static constexpr real WARN = 0.78f;
    static constexpr real TURN_GAIN = 4;     // 1/s, turn rate per heading error
    enum State : uint8_t { CLEAR, WARNING, SIDESTEP, PASS } state;
    void init();
    void command(const real pos[2], const real goal[2], real yaw, const real ir[5], real max_speed, real &speed, real &rate);

private:
    real detour_dir, approach, corner[2], last_goal[2];
    bool have_goal;
};

class TerrainFilter {
public:
    static const uint16_t N = 1500;
    bool allocate(uint16_t max_crumbs);
    void init(const Config &c, const real pos[2], real pos_var, const real vel_cov[2][2], Crumb *trail, uint16_t count);
    int32_t nearest(real px, real py) const;
    void move(real dt, const real vel[2], const real vel_cov[2][2]);
    void match(real h, const real vel[2]);
    void edge(real step);
    void touch_pad(const real vel[2], real ago);
    void gaussian(real mean[4], real cov[4][4]);

private:
    struct Particle { real x[5]; };     // x, y, velocity error x, y, height offset
    static const uint16_t HEADS = 256;
    const Config *cfg;
    Particle *part, *other;
    real *w;
    Crumb *crumbs;
    uint16_t n_crumbs, *next, head[HEADS];
    real origin[2], floor_h, offset_var, offset;
    Random rng;
    void resample();
    static uint16_t hash(int32_t i, int32_t j);
};

class Core {
public:
    bool init(const Config &c);         // false if there is not enough memory
    void reset(const Config &c);        // forget the map: back to ALIGN. max_crumbs stays what init() was given
    void step(const Sample &s);
    void lose_gps();                    // from here on GPS is ignored
    bool begin_return();                // start flying home; false if there is no map

    // Command: world frame velocity, climb rate and anticlockwise yaw rate
    real want[2], climb, yaw_rate;
    // Estimates
    State state;
    LandedOn landed_on;
    real pos[2], vel[2], pos_cov[2][2];
    real roll, pitch, gyro_bias[2];
    HorizontalEKF ekf;
    Vertical alt;
    Crumb *trail;
    uint16_t n_trail;
    bool trail_full;
    void air(real out[2]) const;        // airspeed vector
    void wind(real out[2]) const;
    bool aligned() const { return n_gps >= 25; }

private:
    Config cfg;
    WindModels models;
    TerrainFilter pf;
    Planner planner;
    bool have_pf, mapping;
    real t, t_state, gps0[2], last_match[2], ratio, rise, rise_t, drift[2], pf_dt, pf_travel[2], search_start, target[2], aim[2];
    real legs[10][2];
    uint16_t n_gps, goal_i;
    uint8_t leg_i, lines;
    bool have_aim, searched, have_gyro;

    real estimate(const Sample &s);
    void take_gaussian();
    void crumb();
    void go(State s) { state = s; t_state = t; }
    bool follow(const Sample &s, real speed, real reach);
    void toward(const real to[2], real speed);
    void hold(const real to[2], real limit);
    void search();
    bool pad_edge(real step);
    void land(LandedOn on, const real to[2]);
};

}  // namespace hawk
