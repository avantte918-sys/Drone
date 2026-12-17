#include "Copter.h"

#if MODE_RFLEX_SITL_GATE
#include <AP_InertialSensor/AP_InertialSensor_SITL.h>

static constexpr uint32_t WINDOW_MS = 10000;
static constexpr uint32_t STRONG_US = 5000;
static constexpr uint32_t WEAK_US = 50000;
static constexpr uint32_t MARGIN_PERIOD_US = 15000;
static constexpr uint32_t MARGIN_MAX_AGE_US = 120000;

const AP_Param::GroupInfo ModeRFLEX::var_info[] = {
    // @Param: MIN_AGL
    // @DisplayName: RFLEX minimum projected height
    // @Description: Minimum pre-impact height above ground after allowing for another 0.2 seconds of descent.
    // @Units: m
    // @Range: 0.1 10
    // @Increment: 0.05
    // @User: Advanced
    AP_GROUPINFO("MIN_AGL", 1, ModeRFLEX, min_agl_m, 0.25f),

    // @Param: FLAT_HOME
    // @DisplayName: RFLEX flat SITL field
    // @Description: Allow EKF height relative to home when the SITL field is flat at home elevation and no downward rangefinder is configured.
    // @Values: 0:Disabled,1:Enabled
    // @User: Advanced
    AP_GROUPINFO("FLAT_HOME", 2, ModeRFLEX, flat_home, 0),
    AP_GROUPEND
};

ModeRFLEX::ModeRFLEX()
{
    AP_Param::setup_object_defaults(this, var_info);
}

void ModeRFLEX::init_sampling()
{
    AP_InertialSensor_SITL::set_accel_observer(capture_accel);
}

void ModeRFLEX::capture_accel(uint8_t instance, uint64_t us, const Vector3f &accel)
{
    auto &mode = copter.mode_rflex;
    WITH_SEMAPHORE(mode.sample_sem);
    if (instance != mode.capture_instance) {
        return;
    }
    if (mode.sample_count == MAX_BATCH) {
        mode.sample_overflow = true;
        return;
    }
    mode.samples[mode.sample_count++] = {us, accel.length_squared()};
}

const char *ModeRFLEX::flight_block() const
{
    if (!motors->armed() || !copter.ap.auto_armed || copter.ap.land_complete || copter.ap.land_complete_maybe) {
        return "not airborne";
    }
    if (copter.flightmode != &copter.mode_guided || copter.mode_guided.is_taking_off()) {
        return "requires airborne Guided";
    }
    if (copter.any_failsafe_triggered() || SRV_Channels::get_emergency_stop() || !motors->get_interlock()) {
        return "failsafe or motor stop";
    }
#if AP_FENCE_ENABLED
    if (copter.fence.get_breaches() != 0) {
        return "fence breach";
    }
#endif
    if (rc().has_valid_input() && (!is_zero(channel_roll->norm_input_dz()) ||
        !is_zero(channel_pitch->norm_input_dz()) || !is_zero(channel_yaw->norm_input_dz()))) {
        return "pilot input";
    }
    if (!copter.ekf_alt_ok() || !copter.ins.get_accel_health(ahrs.get_primary_accel_index()) ||
        !copter.ins.get_gyro_health(ahrs.get_primary_gyro_index())) {
        return "navigation or IMU unhealthy";
    }
    return nullptr;
}

ModeRFLEX::Margin ModeRFLEX::read_margin(uint64_t now) const
{
    Margin m{};
    m.us = now;
    if (ahrs.get_rotation_body_to_ned().c.z < 0.707f || !ahrs.get_velocity_D(m.down_ms)) {
        return m;
    }
#if AP_RANGEFINDER_ENABLED
    if (copter.rangefinder_state.enabled) {
        m.valid = copter.rangefinder_state.glitch_count == 0 &&
                  AP_HAL::millis() - copter.rangefinder.last_reading_ms(ROTATION_PITCH_270) <= 120 &&
                  copter.get_rangefinder_height_interpolated_m(m.agl_m);
        return m;
    }
#endif
    if (flat_home.get() == 1) {
        Vector3f position;
        m.valid = ahrs.get_relative_position_NED_home(position);
        m.agl_m = -position.z;
    } else {
        m.valid = ahrs.get_hagl(m.agl_m);
    }
    return m;
}

bool ModeRFLEX::margin_ok(const Margin &m) const
{
    return m.valid && isfinite(m.agl_m) && isfinite(m.down_ms) &&
           min_agl_m >= 0.1f && min_agl_m <= 10.0f &&
           m.agl_m - MAX(0.0f, m.down_ms) * 0.2f >= min_agl_m;
}

ModeRFLEX::Margin ModeRFLEX::before_impact(uint64_t onset) const
{
    Margin best{};
    for (const auto &m : margins) {
        if (m.valid && m.us > best.us && m.us < onset && onset - m.us <= MARGIN_MAX_AGE_US) {
            best = m;
        }
    }
    return best;
}

void ModeRFLEX::finish_window()
{
    WITH_SEMAPHORE(sample_sem);
    capture_instance = -1;
    sample_count = 0;
    window = Window::Spent;
}

void ModeRFLEX::cancel_window(const char *reason)
{
    if (window == Window::Open) {
        finish_window();
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "RFLEX window closed: %s", reason);
    }
}

MAV_RESULT ModeRFLEX::set_window(float request)
{
    if (is_zero(request)) {
        cancel_window("GCS");
        window = Window::Closed;
        return MAV_RESULT_ACCEPTED;
    }
    if (!is_equal(request, 1.0f)) {
        return MAV_RESULT_DENIED;
    }
    if (window == Window::Open) {
        return MAV_RESULT_ACCEPTED; // a retried command never extends the deadline
    }
    if (window == Window::Spent) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "RFLEX: close spent window first");
        return MAV_RESULT_DENIED;
    }
    const char *reason = flight_block();
    const uint64_t now = AP_HAL::micros64();
    const Margin initial = reason == nullptr ? read_margin(now) : Margin{};
    if (reason == nullptr && !margin_ok(initial)) {
        reason = "height/descent margin";
    }
    if (reason != nullptr) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "RFLEX open denied: %s", reason);
        return MAV_RESULT_DENIED;
    }
    accel_index = ahrs.get_primary_accel_index();
    gyro_index = ahrs.get_primary_gyro_index();
    clip_start = copter.ins.get_accel_clip_count(accel_index);
    for (auto &m : margins) {
        m = {};
    }
    for (auto &r : rates) {
        r = {};
    }
    margins[0] = initial;
    margin_index = 0;
    rate_index = 0;
    last_sample_us = now;
    strong_us = weak_us = weak_start_us = 0;
    opened_ms = AP_HAL::millis();
    {
        WITH_SEMAPHORE(sample_sem);
        sample_count = 0;
        sample_overflow = false;
        capture_instance = accel_index;
        window = Window::Open;
    }
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "RFLEX window open");
    return MAV_RESULT_ACCEPTED;
}

void ModeRFLEX::check_impact()
{
    if (window != Window::Open) {
        return;
    }
    const char *reason = flight_block();
    if (reason == nullptr && (accel_index != ahrs.get_primary_accel_index() || gyro_index != ahrs.get_primary_gyro_index())) {
        reason = "primary IMU changed";
    }
    if (reason == nullptr && AP_HAL::millis() - opened_ms >= WINDOW_MS) {
        reason = "timeout";
    }
    if (reason != nullptr) {
        cancel_window(reason);
        return;
    }

    AccelSample batch[MAX_BATCH];
    uint8_t count;
    bool overflow;
    {
        WITH_SEMAPHORE(sample_sem);
        count = sample_count;
        memcpy(batch, samples, count * sizeof(AccelSample));
        sample_count = 0;
        overflow = sample_overflow;
    }
    const uint64_t now = AP_HAL::micros64();
    if (overflow || now - last_sample_us > WEAK_US) {
        cancel_window("IMU gap");
        return;
    }
    uint64_t onset = 0;
    bool strong = false;
    float force_g = 0;
    float delta_rate = 0;
    for (uint8_t i = 0; i < count; i++) {
        const auto &sample = batch[i];
        if (sample.us <= last_sample_us) {
            continue;
        }
        if (sample.us > now || !isfinite(sample.norm_sq)) {
            cancel_window("invalid IMU sample");
            return;
        }
        last_sample_us = sample.us;
        if (sample.norm_sq >= sq(8.0f * GRAVITY_MSS)) {
            if (strong_us != 0 && sample.us - strong_us <= STRONG_US) {
                onset = strong_us;
                strong = true;
                force_g = sqrtf(sample.norm_sq) / GRAVITY_MSS;
                break;
            }
            strong_us = sample.us;
        }
        if (sample.norm_sq >= sq(3.0f * GRAVITY_MSS)) {
            if (weak_us == 0 || sample.us - weak_us > WEAK_US) {
                weak_start_us = sample.us;
            }
            weak_us = sample.us;
            weak_force_g = sqrtf(sample.norm_sq) / GRAVITY_MSS;
        }
    }

    // Frontend gyro is sampled once per main loop; compare vectors in body axes.
    const auto &gyro = copter.ins.get_gyro(gyro_index);
    if (gyro.is_nan() || gyro.is_inf()) {
        cancel_window("invalid gyro");
        return;
    }
    if (!strong && weak_us != 0 && now - weak_us <= WEAK_US) {
        for (const auto &r : rates) {
            if (r.us != 0 && r.us <= weak_us && now - r.us <= WEAK_US &&
                (gyro - r.gyro).length_squared() >= sq(3.0f)) {
                onset = weak_start_us;
                force_g = weak_force_g;
                delta_rate = (gyro - r.gyro).length();
                break;
            }
        }
    }
    rates[rate_index] = {now, gyro};
    rate_index = (rate_index + 1) % ARRAY_SIZE(rates);
    if (onset == 0) {
        // Freeze the margin history from the first possible impact.
        if ((weak_us == 0 || now - weak_us > WEAK_US) && now - margins[margin_index].us >= MARGIN_PERIOD_US) {
            margin_index = (margin_index + 1) % ARRAY_SIZE(margins);
            margins[margin_index] = read_margin(now);
        }
        return;
    }

    const Margin margin = before_impact(onset);
    finish_window();  // consume even if we reject entry
    const uint32_t clips = copter.ins.get_accel_clip_count(accel_index) - clip_start;
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "RFLEX impact %s %.1fg dW%.1f clip+%lu",
                  strong ? "strong" : "combined", double(force_g), double(delta_rate), (unsigned long)clips);
    const bool margin_passed = margin_ok(margin);
    bool entered = false;
    if (margin_passed) {
        entry_authorized = true;
        entered = set_mode(Number::RFLEX, ModeReason::RFLEX_IMPACT);
        entry_authorized = false;
        if (entered) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "RFLEX entered: SITL landing");
        }
    } else {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "RFLEX rejected: pre-impact margin");
    }
#if HAL_LOGGING_ENABLED
    // @LoggerMessage: RFLX
    // @Vehicles: Copter
    // @Description: RFLEX SITL impact decision
    // @Field: TimeUS: Decision time since boot
    // @Field: OnsetUS: First qualifying accelerometer sample in this event
    // @Field: Branch: 1 for the strong branch and 2 for the combined branch
    // @Field: AccG: Confirming accelerometer magnitude in units of standard gravity
    // @Field: DR: Angular rate vector change in rad/s for the combined branch
    // @Field: Clips: Accelerometer clipping increments since the window opened
    // @Field: MargUS: Pre-impact estimate timestamp or zero when unavailable
    // @Field: AGL: Pre-impact height in metres
    // @Field: VD: Pre-impact downward velocity in m/s
    // @Field: MOK: Pre-impact margin accepted
    // @Field: Entered: Mode change succeeded
    AP::logger().Write("RFLX", "TimeUS,OnsetUS,Branch,AccG,DR,Clips,MargUS,AGL,VD,MOK,Entered",
                       "QQBffIQffBB", now, onset, strong ? 1 : 2, double(force_g), double(delta_rate), clips,
                       margin.us, double(margin.agl_m), double(margin.down_ms), int(margin_passed), int(entered));
#endif
}

bool ModeRFLEX::init(bool ignore_checks)
{
    return entry_authorized && flight_block() == nullptr && copter.mode_land.init(false);
}

#endif // MODE_RFLEX_SITL_GATE

#if MODE_RFLEX_ENABLED
void ModeRFLEX::run()
{
    // Only the SITL init path can succeed in this stage.
    copter.mode_land.run();
}
#endif // MODE_RFLEX_ENABLED
