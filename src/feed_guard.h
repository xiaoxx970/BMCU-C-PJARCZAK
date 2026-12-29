#pragma once
#include <stdint.h>

// Slip protection while loading (send_out / before_on_use).
//
// The encoder shows gear travel, not filament travel. Once the buffer is under
// pressure, gear travel without a further pressure rise means the gear slips
// (or, with much tube friction, that filament still moves at steady pressure).
// The two look the same here, so the fast feed is only slowed, never stopped.
// In the hold phase the tip has arrived: there the reached pressure is accepted.
class FeedGuard
{
public:
    static constexpr float MM_PER_COUNT = 3.14159265f * 7.5f / 4096.0f;
    static constexpr float WATCH_PCT    = 58.0f;  // buffer clearly under pressure
    static constexpr float CLEAR_PCT    = 54.0f;  // filament runs freely again
    static constexpr float RISE_PCT     = 2.0f;   // counts as progress
    static constexpr float SLIP_MM      = 12.0f;  // gear travel without progress
    static constexpr float SLOW_MM_S    = 20.0f;  // instead of 60
    static constexpr float HOLD_MIN_PCT = 62.0f;  // below this always push
    static constexpr float HOLD_DROP    = 3.0f;   // push again after this drop

    void reset() { valid = slow = settled = false; }
    bool active() const { return slow || settled; }

    // Fast feed towards the extruder. True: feed slowly.
    bool feed(float pct, uint32_t fed)
    {
        if (pct < CLEAR_PCT) { reset(); return false; }
        if (!slow && (valid || pct >= WATCH_PCT) && no_progress(pct, fed)) slow = true;
        return slow;
    }

    // Hold phase, call only while it wants to push. True: do not push.
    bool hold(float pct, uint32_t fed)
    {
        if (settled)
        {
            if (pct >= settle_pct - HOLD_DROP) return true;
            settled = valid = false;
        }
        if (pct < HOLD_MIN_PCT) { valid = false; return false; }
        if (no_progress(pct, fed)) { settled = true; settle_pct = pct; }
        return settled;
    }
    void hold_idle() { valid = settled = false; }

private:
    bool no_progress(float pct, uint32_t fed)
    {
        if (!valid || pct >= ref_pct + RISE_PCT)
        {
            valid = true;
            ref_pct = pct;
            ref_fed = fed;
            return false;
        }
        return (float)(int32_t)(fed - ref_fed) * MM_PER_COUNT >= SLIP_MM;
    }

    bool valid = false, slow = false, settled = false;
    float ref_pct = 0.0f, settle_pct = 0.0f;
    uint32_t ref_fed = 0u;
};
