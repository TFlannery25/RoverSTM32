#include "Core/Inc/PidController.h"
#include <cstdio>
#include <cmath>

static int g_checks = 0;
static int g_failures = 0;

static void check(const char* name, float actual, float expected, float eps = 1e-3f) {
    g_checks++;
    if (std::fabs(actual - expected) > eps) {
        g_failures++;
        std::printf("FAIL  %-50s expected %10.4f  got %10.4f\n", name, expected, actual);
    } else {
        std::printf("pass  %-50s %10.4f\n", name, actual);
    }
}

// --- P only: Ki = Kd = 0, output should be exactly Kp * error every call,
// independent of how `measured` moves between calls. ---
static void test_p_only() {
    std::printf("\n-- P only --\n");
    PidController pid(/*kp=*/1.0f, /*ki=*/0.0f, /*kd=*/0.0f, /*Ts=*/0.02f,
                       /*outMin=*/-1000.0f, /*outMax=*/1000.0f);

    check("call1: error=50 -> output=50", pid.update(/*target=*/50.0f, /*measured=*/0.0f),  50.0f);
    check("call2: error=20 -> output=20", pid.update(/*target=*/50.0f, /*measured=*/30.0f), 20.0f);
}

// --- D term: zero on the first call (no previous measurement), then matches
// Kd * (-(measured - prev_measured) / Ts) on later calls, both sign directions. ---
static void test_d_term() {
    std::printf("\n-- D term --\n");
    PidController pid(/*kp=*/0.0f, /*ki=*/0.0f, /*kd=*/1.0f, /*Ts=*/0.02f,
                       /*outMin=*/-1000.0f, /*outMax=*/1000.0f);

    check("call1: first call -> D=0",                 pid.update(0.0f, 10.0f),   0.0f);
    check("call2: measured rising 10->15 -> D=-250",  pid.update(0.0f, 15.0f), -250.0f);
    check("call3: measured falling 15->12 -> D=+150", pid.update(0.0f, 12.0f),  150.0f);
}

// --- I term: with output nowhere near saturation, accumulation is
// unconditional -- accumulated_total grows by error*Ts every tick, so a
// constant error produces a fixed, predictable step in output each call. ---
static void test_i_accumulation() {
    std::printf("\n-- I accumulation (no saturation) --\n");
    PidController pid(/*kp=*/0.0f, /*ki=*/2.0f, /*kd=*/0.0f, /*Ts=*/0.1f,
                       /*outMin=*/-1000.0f, /*outMax=*/1000.0f);

    // error = 10 every call. accumulated_total after n calls = n * (10*0.1) = n.
    // output = Ki * accumulated_total = 2 * n.
    check("tick1: output=2", pid.update(10.0f, 0.0f), 2.0f);
    check("tick2: output=4", pid.update(10.0f, 0.0f), 4.0f);
    check("tick3: output=6", pid.update(10.0f, 0.0f), 6.0f);
}

// --- Anti-windup: drive the output into saturation with sustained positive
// error, then reverse the error and confirm the integral actually unwinds
// instead of staying stuck at the ceiling. Black-box on purpose -- we never
// look at accumulated_total directly, only infer its behavior from when
// `output` actually comes off the clamp.
//
// Hand-traced with Kp=0, Ki=1, Kd=0, Ts=1, outMax=10:
//   tick A: error=+20 -> accumulated_total 0->20,  output clamps to 10
//   tick B: error=+20 -> already saturated, same direction -> FROZEN at 20,
//           output still clamps to 10
//   tick C: error=-5  -> pulling back -> allowed: 20->15, output clamps to 10
//   tick D: error=-5  -> 15->10, output == 10 (exactly at the edge)
//   tick E: error=-5  -> 10->5,  output == 5  <-- finally off the clamp
//
// If anti-windup were NOT working (unconditional accumulation), tick B would
// have grown to 40 instead of freezing at 20, and tick E would still show
// output clamped at 10, not 5. That's the whole test.
static void test_antiwindup_recovery() {
    std::printf("\n-- Anti-windup: saturate then recover --\n");
    PidController pid(/*kp=*/0.0f, /*ki=*/1.0f, /*kd=*/0.0f, /*Ts=*/1.0f,
                       /*outMin=*/-10.0f, /*outMax=*/10.0f);

    check("tick A: saturating error -> clamped at 10",       pid.update(20.0f, 0.0f),  10.0f);
    check("tick B: still saturating -> frozen, still 10",    pid.update(20.0f, 0.0f),  10.0f);
    check("tick C: error reverses -> still clamped (15 raw)",pid.update(20.0f, 25.0f), 10.0f);
    check("tick D: unwinding -> exactly at the edge (10 raw)",pid.update(20.0f, 25.0f),10.0f);
    check("tick E: off the clamp -> 5 (proves no windup)",   pid.update(20.0f, 25.0f),  5.0f);
}

// --- Output clamp: with a huge error relative to the output range, confirm
// the final output is pinned exactly at outMin/outMax. ---
static void test_output_clamp() {
    std::printf("\n-- Output clamp --\n");
    PidController pid(/*kp=*/10.0f, /*ki=*/0.0f, /*kd=*/0.0f, /*Ts=*/0.02f,
                       /*outMin=*/-50.0f, /*outMax=*/50.0f);

    check("huge positive error -> clamped to outMax", pid.update(1000.0f, 0.0f),  50.0f);
    check("huge negative error -> clamped to outMin", pid.update(0.0f, 1000.0f), -50.0f);
}

// --- reset(): must clear both the integral accumulator and the "do I have a
// previous measurement" flag for D, so the controller behaves identically to
// a brand new instance right after reset(). ---
static void test_reset() {
    std::printf("\n-- reset() --\n");

    // D side: build up history, reset, confirm a big jump in `measured`
    // doesn't produce a derivative kick (first call after reset is still D=0).
    {
        PidController pid(0.0f, 0.0f, 1.0f, 0.02f, -1000.0f, 1000.0f);
        pid.update(0.0f, 10.0f);  // seeds prev_measured = 10
        pid.update(0.0f, 15.0f);  // D = -250, prev_measured = 15
        pid.reset();
        check("after reset: huge jump still gives D=0", pid.update(0.0f, 999.0f), 0.0f);
        // derivative resumes normally relative to the new baseline
        check("next call after that: normal D again", pid.update(0.0f, 1000.0f), -50.0f);
    }

    // I side: build up the accumulator, reset, confirm it's back to exactly
    // where a fresh controller would be.
    {
        PidController pid(0.0f, 2.0f, 0.0f, 0.1f, -1000.0f, 1000.0f);
        pid.update(10.0f, 0.0f); // -> 2
        pid.update(10.0f, 0.0f); // -> 4
        pid.update(10.0f, 0.0f); // -> 6
        pid.reset();
        check("after reset: accumulator restarts from zero", pid.update(10.0f, 0.0f), 2.0f);
    }
}

int main() {
    test_p_only();
    test_d_term();
    test_i_accumulation();
    test_antiwindup_recovery();
    test_output_clamp();
    test_reset();

    std::printf("\n%d/%d checks passed\n", g_checks - g_failures, g_checks);
    return g_failures == 0 ? 0 : 1;
}
