#pragma once
#include <stdint.h>

// Slip rescue while printing (on_use).
//
// The AS5600 magnet sits on the driven BMG gear, so the encoder shows gear
// travel, not filament travel. Gear travel without buffer recovery = slip.
// On slip the motor stops pushing hard and turns slowly in pulses, so the
// extruder can drag the ground spot past the gear. With a self-locking worm
// gearbox, coasting does not free the gear: once it grips again, filament only
// moves as fast as the motor turns, so the slow feed is what keeps it going.
// If that does not help, the caller reports a jam so the printer pauses.
class SlipAssist
{
public:
    enum Action : uint8_t { NORMAL, COAST, PUSH, JAM };

    static constexpr float    MM_PER_COUNT     = 3.14159265f * 7.5f / 4096.0f;
    static constexpr float    LOW_PCT          = 40.0f;
    static constexpr float    SLIP_MM          = 30.0f;  // gear travel without recovery
    static constexpr float    SLIP_MIN_MM_S    = 20.0f;  // well above real extrusion speed
    static constexpr uint32_t STALL_MS         = 5000u;  // hard push, gear hardly moves
    static constexpr float    STALL_MM         = 10.0f;
    static constexpr uint32_t HARD_MAX_MS      = 20000u; // original overall limit
    static constexpr uint32_t HARD_GAP_MS      = 100u;
    static constexpr uint32_t RECOVER_MS       = 500u;
    static constexpr uint32_t ASSIST_MAX_MS    = 30000u; // then retry normal control
    static constexpr uint32_t LOW_JAM_MS       = 5000u;
    static constexpr uint32_t LOW_STALL_MS     = 2000u;  // low and the gear cannot turn
    static constexpr float    LOW_STALL_MM     = 2.0f;
    static constexpr float    LOW_RISE_PCT     = 2.0f;
    static constexpr uint8_t  MAX_ATTEMPTS     = 3u;
    static constexpr float    GOOD_FEED_MM     = 100.0f;
    static constexpr float    V_MIN            = 3.0f;   // mm/s
    static constexpr float    V_MAX            = 15.0f;
    static constexpr float    PWM_START        = 500.0f;
    static constexpr float    PWM_MAX          = 800.0f;
    static constexpr uint32_t PUSH_ON_MS       = 400u;   // motor rest when it cannot turn
    static constexpr uint32_t PUSH_OFF_MS      = 400u;

    bool active() const { return assisting; }
    int  pwm() const { return pwm_out; }

    // Leaving/entering on_use: drop timers, keep the attempt counter.
    void restart() { assisting = false; hard = false; pwm_out = 0; good_valid = false; }
    // New load/unload or channel empty.
    void reset() { restart(); attempts = 0u; }

    // Normal control is running. hard_push = commanded feed PWM above 800.
    Action watch(uint32_t now, float pct, bool hard_push, uint32_t fed)
    {
        if (!good_valid) { good_valid = true; good_from = fed; }
        if (attempts && mm(fed, good_from) >= GOOD_FEED_MM) attempts = 0u;

        if (pct < LOW_PCT) return begin(now, fed);

        if (!hard_push)
        {
            if (hard && now - hard_seen >= HARD_GAP_MS) hard = false;
            return NORMAL;
        }
        if (!hard) { hard = true; hard_t0 = now; hard_from = fed; }
        hard_seen = now;

        const uint32_t t = now - hard_t0;
        const float d = mm(fed, hard_from);
        const bool slip  = d >= SLIP_MM && d * 1000.0f >= SLIP_MIN_MM_S * (float)t;
        const bool stall = t >= STALL_MS && d < STALL_MM;
        if (slip || stall || t >= HARD_MAX_MS) return begin(now, fed);
        return NORMAL;
    }

    // Rescue is running and replaces normal control.
    Action assist(uint32_t now, float dt, float pct, float recover_pct, uint32_t fed)
    {
        pwm_out = 0;

        if (pct >= recover_pct)
        {
            if (!recovering) { recovering = true; recover_t0 = now; }
            if (now - recover_t0 >= RECOVER_MS) { restart(); return NORMAL; }
            low = false;
            lag = 0.0f;
            last_fed = fed;
            driving = false;
            return COAST;
        }
        recovering = false;

        if (pct < LOW_PCT)
        {
            if (!low || pct > low_pct + LOW_RISE_PCT) { low = true; low_t0 = now; low_pct = pct; low_from = fed; }
            const uint32_t t = now - low_t0;
            if (t >= LOW_JAM_MS || (t >= LOW_STALL_MS && mm(fed, low_from) < LOW_STALL_MM))
            {
                restart();
                return JAM;
            }
        }
        else low = false;

        // Not low, not recovered: the extruder still gets filament. Retry normal
        // control; MAX_ATTEMPTS bounds how often this can repeat.
        if (!low && now - assist_t0 >= ASSIST_MAX_MS) { restart(); return NORMAL; }

        // Follow a slow virtual feed. Filament dragging the gear faster than
        // that just makes the motor coast.
        float v = V_MIN + (50.0f - pct) * 0.1f * (V_MAX - V_MIN);
        if (v < V_MIN) v = V_MIN;
        if (v > V_MAX) v = V_MAX;
        lag += v * dt - mm(fed, last_fed);
        last_fed = fed;
        if (lag < 0.0f) lag = 0.0f;
        if (lag > 1.0f) lag = 1.0f;

        if (now - rest_t0 < PUSH_OFF_MS && resting) return COAST;
        resting = false;

        if (lag <= 0.05f) { driving = false; return COAST; }
        if (!driving) { driving = true; move_t0 = now; move_from = fed; }
        if (mm(fed, move_from) >= 0.1f) { move_t0 = now; move_from = fed; }

        const uint32_t still = now - move_t0;
        if (still >= PUSH_ON_MS)
        {
            driving = false;
            resting = true;
            rest_t0 = now;
            return COAST;
        }
        float p = PWM_START + (float)still;
        if (p > PWM_MAX) p = PWM_MAX;
        pwm_out = (int)p;
        return PUSH;
    }

private:
    static float mm(uint32_t a, uint32_t b) { return (float)(int32_t)(a - b) * MM_PER_COUNT; }

    Action begin(uint32_t now, uint32_t fed)
    {
        restart();
        if (attempts >= MAX_ATTEMPTS) return JAM;
        ++attempts;
        assisting = true;
        assist_t0 = now;
        last_fed = fed;
        lag = 0.0f;
        low = recovering = driving = resting = false;
        return COAST;
    }

    bool assisting = false, hard = false, good_valid = false;
    bool low = false, recovering = false, driving = false, resting = false;
    uint8_t attempts = 0u;
    int pwm_out = 0;
    uint32_t good_from = 0u, hard_t0 = 0u, hard_seen = 0u, hard_from = 0u;
    uint32_t assist_t0 = 0u, recover_t0 = 0u, low_t0 = 0u, low_from = 0u;
    uint32_t last_fed = 0u, move_t0 = 0u, move_from = 0u, rest_t0 = 0u;
    float low_pct = 0.0f, lag = 0.0f;
};
