#include "Copter.h"

#if MODE_GUIDEDOG_ENABLED

#include <AP_ESC_Telem/AP_ESC_Telem.h>
#include <AP_RangeFinder/AP_RangeFinder_Backend.h>

/*
  Adapter between ArduPilot (NED, forward-right-down) and the HawkRTH core (ENU, forward-left-up).

  The core has its own estimator, so nothing here needs the EKF to have a position. Only attitude, heading and the
  vertical position controller come from ArduPilot.
 */

const AP_Param::GroupInfo ModeGuideDog::var_info[] = {
    // @Param: ENABLE
    // @DisplayName: BreadCrumb and GuideDog enable
    // @Description: Record a terrain and wind trail in flight and allow GuideDog mode
    // @Values: 0:Disabled,1:Enabled
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO_FLAGS("ENABLE", 1, ModeGuideDog, enable, 0, AP_PARAM_FLAG_ENABLE),

    // @Param: AUTO
    // @DisplayName: Switch to GuideDog when GPS is lost
    // @Description: Change to GuideDog mode when GPS is lost in a mode that needs a position. Modes flown by hand are left alone
    // @Values: 0:Disabled,1:Enabled
    // @User: Standard
    AP_GROUPINFO("AUTO", 2, ModeGuideDog, automatic, 1),

    // @Param: DRAG
    // @DisplayName: Rotor drag coefficient
    // @Description: Lateral acceleration felt per m/s of airspeed at hover rotor speed. Same meaning as EK3_DRAG_MCOEF. Has to be measured for each airframe
    // @Units: 1/s
    // @Range: 0.05 1.0
    // @User: Standard
    AP_GROUPINFO("DRAG", 3, ModeGuideDog, drag, 0.303f),

    // @Param: RPM
    // @DisplayName: Average motor RPM in hover
    // @Description: Used with ESC RPM telemetry to correct the drag for rotor speed. Zero ignores the telemetry
    // @Units: RPM
    // @Range: 0 60000
    // @User: Standard
    AP_GROUPINFO("RPM", 4, ModeGuideDog, hover_rpm, 0),

    // @Param: PAD_R
    // @DisplayName: Home pad radius
    // @Description: Radius of the raised round home pad. Zero if there is none: GuideDog then lands where it thinks home is
    // @Units: m
    // @Range: 0 2
    // @User: Standard
    AP_GROUPINFO("PAD_R", 5, ModeGuideDog, pad_radius_m, 0.6f),

    // @Param: PAD_H
    // @DisplayName: Home pad height
    // @Description: Height of the home pad above the ground around it
    // @Units: m
    // @Range: 0.04 0.3
    // @User: Standard
    AP_GROUPINFO("PAD_H", 6, ModeGuideDog, pad_height_m, 0.05f),

    // @Param: ALT
    // @DisplayName: Return height
    // @Description: Height above home of the flight back. It climbs to stay 0.6m above higher terrain
    // @Units: m
    // @Range: 0.7 3
    // @User: Standard
    AP_GROUPINFO("ALT", 7, ModeGuideDog, return_alt_m, 1.0f),

    // @Param: LEN
    // @DisplayName: Trail length
    // @Description: Length of trail there is memory for. Each metre takes 300 bytes. Recording stops when it is full
    // @Units: m
    // @Range: 20 1000
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("LEN", 8, ModeGuideDog, trail_length_m, 200),

    AP_GROUPEND
};

ModeGuideDog::ModeGuideDog(void) : Mode()
{
    AP_Param::setup_object_defaults(this, var_info);
}

static const uint32_t SAMPLE_US = 20000;

hawk::Config ModeGuideDog::config() const
{
    hawk::Config c;
    const RangeFinder *rf = RangeFinder::get_singleton();
    // Height of the vehicle is measured at the range finder, so landed it is the sensor's ground clearance.
    c.rest_height = rf ? rf->ground_clearance_orient(ROTATION_PITCH_270) : 0;
    c.tof_offset = 0;
    c.drag = drag;
    c.pad = is_positive(pad_radius_m);
    c.pad_radius = pad_radius_m;
    c.pad_height = pad_height_m;
    c.height = return_alt_m;
    c.max_crumbs = constrain_int16(trail_length_m, 20, 1000) * 10;
    c.seed = AP_HAL::micros();
    return c;
}

void ModeGuideDog::start()
{
    core = NEW_NOTHROW hawk::Core;
    queue = NEW_NOTHROW ObjectBuffer<Item>(25);
    if (core == nullptr || queue == nullptr || queue->get_size() == 0 || !core->init(config()) ||
        !hal.scheduler->thread_create(FUNCTOR_BIND_MEMBER(&ModeGuideDog::thread, void), "hawk", 8192, AP_HAL::Scheduler::PRIORITY_SCRIPTING, 0)) {
        core = nullptr;
        gcs().send_text(MAV_SEVERITY_CRITICAL, "GuideDog: not enough memory, lower HAWK_LEN");
    }
}

// The filters take milliseconds, too long for the main loop.
void ModeGuideDog::thread()
{
    while (true) {
        Item item;
        if (!queue->pop(item)) {
            hal.scheduler->delay_microseconds(1000);
            continue;
        }
        if (item.reset) {
            core->reset(config());
        }
        core->step(item.sample);
        if (item.lose_gps) {
            core->lose_gps();
        }
        if (item.go_home) {
            core->begin_return();
        }
        Output o {};
        o.ms = AP_HAL::millis();
        o.state = core->state;
        o.landed_on = core->landed_on;
        o.aligned = core->aligned();
        o.trail_full = core->trail_full;
        o.crumbs = core->n_trail;
        o.climb = core->climb;
        o.turning = !is_zero(core->yaw_rate);
        o.heading = item.sample.yaw + core->yaw_rate / hawk::Planner::TURN_GAIN;
        o.sigma = sqrtf(MAX(0.0f, core->pos_cov[0][0] + core->pos_cov[1][1]));
        o.compass_error = core->ekf.x[hawk::HorizontalEKF::D];
        o.z = core->alt.x[0];
        o.terrain = core->alt.x[3];
        core->air(o.air);
        core->wind(o.wind);
        for (uint8_t i = 0; i < 2; i++) {
            o.want[i] = core->want[i];
            o.pos[i] = core->pos[i];
            o.vel[i] = core->vel[i];
        }
        WITH_SEMAPHORE(sem);
        shared = o;
    }
}

bool ModeGuideDog::gps_lost() const
{
    return AP::gps().status() < AP_GPS::GPS_OK_FIX_3D || AP_HAL::millis() - AP::gps().last_message_time_ms() > 1000;
}

void ModeGuideDog::read_ranges(hawk::Sample &s)
{
    s.tof = -1;
    for (uint8_t i = 0; i < ARRAY_SIZE(s.ir); i++) {
        s.ir[i] = 100;
    }
    RangeFinder *rf = RangeFinder::get_singleton();
    if (rf == nullptr) {
        return;
    }
    rf->update();           // the vehicle code only does this at 20 Hz, too coarse to place a step in the ground
    float ahead[5];
    uint8_t n = 0;
    for (uint8_t i = 0; i < RANGEFINDER_MAX_INSTANCES; i++) {
        const AP_RangeFinder_Backend *b = rf->get_backend(i);
        if (b == nullptr) {
            continue;
        }
        const bool good = b->status() == RangeFinder::Status::Good;
        if (b->orientation() == ROTATION_NONE && n < ARRAY_SIZE(ahead)) {
            ahead[n++] = good ? b->distance() : 100;
        } else if (b->orientation() == ROTATION_PITCH_270 && good && b->last_reading_ms() != last_tof_ms) {
            last_tof_ms = b->last_reading_ms();
            tof_seen_ms = AP_HAL::millis();
            s.tof = b->distance();
        }
    }
    // One to five forward sensors, numbered from right to left, stand in for the five rays.
    for (uint8_t i = 0; n > 0 && i < ARRAY_SIZE(s.ir); i++) {
        s.ir[i] = ahead[(i * (n - 1) + 2) / 4];
    }
}

void ModeGuideDog::update()
{
    if (!enabled()) {
        return;
    }
    const bool armed = motors->armed();
    if (!tried_start && !armed) {
        tried_start = true;
        start();
        reset_wanted = true;
    }
    if (core == nullptr) {
        return;
    }
    accel_sum += AP::ins().get_accel();
    gyro_sum += AP::ins().get_gyro(gyro_index);
    accel_count++;
    const uint32_t now_us = AP_HAL::micros();
    if (now_us - last_sample_us < SAMPLE_US) {
        return;
    }
    if (queue->space() == 0) {
        late++;                                 // keep summing: a lost sample would be a lost rotation
        return;
    }

    if (was_armed && !armed) {
        reset_wanted = true;                    // one map per flight
    }
    if (armed && !was_armed) {
        offered = warned_full = false;
        if (!out.aligned) {
            gcs().send_text(MAV_SEVERITY_WARNING, "BreadCrumb: no GPS home yet, not mapping");
        }
    }
    was_armed = armed;

    const bool lost = gps_lost();
    Item item {};
    hawk::Sample &s = item.sample;
    s.dt = MIN((now_us - last_sample_us) * 1e-6f, 0.5f);
    last_sample_us = now_us;
    s.roll = ahrs.get_roll_rad();
    s.pitch = -ahrs.get_pitch_rad();
    s.yaw = M_PI_2 - ahrs.get_yaw_rad();
    accel_sum /= accel_count;
    s.f[0] = accel_sum.x;
    s.f[1] = -accel_sum.y;
    s.f[2] = -accel_sum.z;
    if (!lost) {
        gyro_index = ahrs.get_primary_gyro_index();
        gyro_drift = ahrs.get_gyro_drift();     // the EKF only knows it while GPS lasts
    }
    const Vector3f gyro = gyro_sum / accel_count + gyro_drift;
    s.have_gyro = true;
    s.gyro[0] = gyro.x;
    s.gyro[1] = -gyro.y;
    s.gyro[2] = -gyro.z;
    accel_sum.zero();
    gyro_sum.zero();
    accel_count = 0;
    s.airborne = armed && !copter.ap.land_complete;
    read_ranges(s);
#if HAL_WITH_ESC_TELEM
    if (is_positive(hover_rpm)) {
        s.rotor_ratio = AP::esc_telem().get_average_motor_rpm() / hover_rpm;
    }
#endif
    const uint32_t gps_ms = AP::gps().last_message_time_ms();
    if (!lost && gps_ms != last_gps_ms) {
        last_gps_ms = gps_ms;
        const Location &loc = AP::gps().location();
        if (!gps_origin.initialised()) {
            gps_origin = loc;
        }
        const Vector2f ne = gps_origin.get_distance_NE(loc);
        const Vector3f &v = AP::gps().velocity();
        float lag = 0;
        UNUSED_RESULT(AP::gps().get_lag(lag));
        s.gps_new = true;
        s.gps_pos[0] = ne.y + v.y * lag;
        s.gps_pos[1] = ne.x + v.x * lag;
        s.gps_vel[0] = v.y;
        s.gps_vel[1] = v.x;
    }
    item.reset = reset_wanted;
    item.lose_gps = lost;
    item.go_home = go_wanted;
    log(s);
    queue->push(item);
    reset_wanted = go_wanted = false;

    {
        WITH_SEMAPHORE(sem);
        out = shared;
    }
    announce();
    log();

    const bool can_return = out.state == hawk::State::MAP || out.state == hawk::State::LOST;
    if (automatic && lost && armed && !copter.ap.land_complete && !offered && can_return && out.crumbs > 1 &&
        copter.flightmode->requires_position()) {
        offered = true;                         // only once, so the pilot can overrule it
        copter.set_mode(Mode::Number::GUIDEDOG, ModeReason::GPS_GLITCH);
    }
}

void ModeGuideDog::announce()
{
    if (out.trail_full && !warned_full) {
        warned_full = true;
        gcs().send_text(MAV_SEVERITY_WARNING, "BreadCrumb: trail full after %dm", int(trail_length_m));
    }
    if (out.state == told) {
        return;
    }
    told = out.state;
    const char *text = nullptr;
    switch (out.state) {
    case hawk::State::ALIGN:
    case hawk::State::LANDED:
        break;
    case hawk::State::MAP:
        text = "BreadCrumb: mapping";
        break;
    case hawk::State::LOST:
        text = "GuideDog: navigating without GPS";
        break;
    case hawk::State::BRAKE:
        text = "GuideDog: braking";
        break;
    case hawk::State::RETURN:
        text = "GuideDog: following crumbs home";
        break;
    case hawk::State::SEARCH:
        text = "GuideDog: searching for pad";
        break;
    case hawk::State::CROSS:
        text = "GuideDog: found pad edge";
        break;
    case hawk::State::LAND:
        text = out.landed_on == hawk::LandedOn::PAD ? "GuideDog: landing on pad" :
               out.landed_on == hawk::LandedOn::ESTIMATE ? "GuideDog: landing, pad not found" : "GuideDog: lost, landing";
        break;
    }
    if (text != nullptr) {
        gcs().send_text(MAV_SEVERITY_NOTICE, "%s", text);
    }
}

void ModeGuideDog::log() const
{
#if HAL_LOGGING_ENABLED
    if (out.state == hawk::State::ALIGN) {
        return;
    }
// @LoggerMessage: HAWK
// @Description: BreadCrumb and GuideDog navigation, relative to home
// @Field: TimeUS: Time since system startup
// @Field: St: State
// @Field: N: Crumbs in the trail
// @Field: PE: Position east
// @Field: PN: Position north
// @Field: VE: Velocity east
// @Field: VN: Velocity north
// @Field: Sig: Position uncertainty
// @Field: Z: Height above home
// @Field: H: Terrain height above home
// @Field: WE: Wind towards east
// @Field: WN: Wind towards north
// @Field: DE: Desired velocity east
// @Field: DN: Desired velocity north
// @Field: Late: Main loops in which the navigation thread was too far behind to take a sample
    AP::logger().WriteStreaming("HAWK", "TimeUS,St,N,PE,PN,VE,VN,Sig,Z,H,WE,WN,DE,DN,Late", "QBHfffffffffffH",
                                AP_HAL::micros64(), uint8_t(out.state), out.crumbs,
                                double(out.pos[0]), double(out.pos[1]), double(out.vel[0]), double(out.vel[1]), double(out.sigma),
                                double(out.z), double(out.terrain), double(out.wind[0]), double(out.wind[1]),
                                double(out.want[0]), double(out.want[1]), late);
#endif
}

// Everything the core is given, so that firmware/sim/replay.py can fly a real log again
void ModeGuideDog::log(const hawk::Sample &s) const
{
#if HAL_LOGGING_ENABLED
    if (!motors->armed()) {
        return;
    }
    const uint64_t now = AP_HAL::micros64();
// @LoggerMessage: HAWI
// @Description: GuideDog inertial input, forward-left-up
// @Field: TimeUS: Time since system startup
// @Field: DT: Time covered
// @Field: R: Roll
// @Field: P: Pitch, nose down
// @Field: Y: Yaw, anticlockwise from east
// @Field: GX: Gyro x
// @Field: GY: Gyro y
// @Field: GZ: Gyro z
// @Field: AX: Accelerometer x
// @Field: AY: Accelerometer y
// @Field: AZ: Accelerometer z
// @Field: T: Downward range, negative if there is none
// @Field: Q: Rotor speed over hover rotor speed, 0 if unknown
    AP::logger().WriteStreaming("HAWI", "TimeUS,DT,R,P,Y,GX,GY,GZ,AX,AY,AZ,T,Q", "Qffffffffffff", now, double(s.dt), double(s.roll), double(s.pitch),
                                double(s.yaw), double(s.gyro[0]), double(s.gyro[1]), double(s.gyro[2]), double(s.f[0]), double(s.f[1]),
                                double(s.f[2]), double(s.tof), double(s.rotor_ratio));
// @LoggerMessage: HAWE
// @Description: GuideDog GPS and forward range input
// @Field: TimeUS: Time since system startup
// @Field: G: Bit 0 new GPS fix, bit 1 airborne, bit 2 GPS lost
// @Field: PE: GPS position east
// @Field: PN: GPS position north
// @Field: VE: GPS velocity east
// @Field: VN: GPS velocity north
// @Field: I1: Forward range, rightmost
// @Field: I2: Forward range
// @Field: I3: Forward range, middle
// @Field: I4: Forward range
// @Field: I5: Forward range, leftmost
    AP::logger().WriteStreaming("HAWE", "TimeUS,G,PE,PN,VE,VN,I1,I2,I3,I4,I5", "QBfffffffff", now, uint8_t(s.gps_new | s.airborne << 1 | gps_lost() << 2),
                                double(s.gps_pos[0]), double(s.gps_pos[1]), double(s.gps_vel[0]), double(s.gps_vel[1]),
                                double(s.ir[0]), double(s.ir[1]), double(s.ir[2]), double(s.ir[3]), double(s.ir[4]));
#endif
}

bool ModeGuideDog::init(bool ignore_checks)
{
    if (core == nullptr || !motors->armed()) {
        return false;
    }
    // Entering again while it is on the way home just carries on.
    if (out.state < hawk::State::MAP || out.state >= hawk::State::LAND || out.crumbs < 2) {
        gcs().send_text(MAV_SEVERITY_WARNING, "GuideDog: no trail to follow");
        return false;
    }
    if (AP_HAL::millis() - tof_seen_ms > 1000) {
        gcs().send_text(MAV_SEVERITY_WARNING, "GuideDog: no downward range finder");
        return false;
    }
    if (!pos_control->D_is_active()) {
        pos_control->D_init_controller();
    }
    go_wanted = true;
    return true;
}

void ModeGuideDog::run()
{
    pos_control->D_set_max_speed_accel_m(0.6f, 0.6f, 1.0f);

    if (copter.ap.land_complete && motors->get_spool_state() == AP_Motors::SpoolState::GROUND_IDLE) {
        copter.arming.disarm(AP_Arming::Method::LANDED);
    }
    if (is_disarmed_or_landed()) {
        make_safe_ground_handling();
        return;
    }
    if (AP_HAL::millis() - out.ms > 500) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "GuideDog: navigation stopped");
        copter.set_mode_land_with_pause(ModeReason::GPS_GLITCH);
        return;
    }
    motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    // Velocity loop on the core's own estimate, plus the drag it feels so that it does not sag downwind
    static const float P_GAIN = 2.7f, MAX_ACCEL = 4.0f;
    const float yaw = M_PI_2 - ahrs.get_yaw_rad() - out.compass_error;
    Vector2f accel;
    // Standing on the ground its velocity estimate drifts, and ArduPilot does not count a leaning vehicle as landed.
    for (uint8_t i = 0; i < 2 && out.state != hawk::State::LANDED; i++) {
        accel[i] = constrain_float(P_GAIN * (out.want[i] - out.vel[i]), -MAX_ACCEL, MAX_ACCEL) + drag * out.air[i];
    }
    const float forward = accel.x * cosf(yaw) + accel.y * sinf(yaw), left = accel.y * cosf(yaw) - accel.x * sinf(yaw);
    const float limit = attitude_control->lean_angle_max_rad();
    const float pitch = constrain_float(-atanf(forward / GRAVITY_MSS), -limit, limit);
    const float roll = constrain_float(-atanf(left * cosf(pitch) / GRAVITY_MSS), -limit, limit);
    if (out.turning) {
        // Ask for the heading itself: the core's turn rate on top of ArduPilot's own heading loop swings at 1 Hz.
        attitude_control->input_euler_angle_roll_pitch_yaw_rad(roll, pitch, wrap_PI(M_PI_2 - out.heading), true);
    } else {
        attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw_rad(roll, pitch, 0);
    }

    // Without the ToF the height above ground is a guess, so hold height on the barometer unless it is landing anyway.
    const bool blind = AP_HAL::millis() - tof_seen_ms > 1000;
    pos_control->D_set_pos_target_from_climb_rate_ms(blind && !is_landing() ? 0 : out.climb, is_landing());
    pos_control->D_update_controller();
}

#endif  // MODE_GUIDEDOG_ENABLED
