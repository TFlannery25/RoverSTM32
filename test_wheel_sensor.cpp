#include <cstdint>
#include <cstdio>
#include <cmath>

namespace {

constexpr uint32_t TICK_HZ         = 100000;  // 10 us tick, matches the real TIM3 config
constexpr uint32_t SLOTS_PER_REV   = 20;
constexpr uint32_t MIN_TICKS       = 300;
constexpr uint32_t STOP_TIMEOUT_MS = 600;

struct SensorState {
    uint16_t lastCapture = 0;
    uint32_t periodTicks = 0;
    uint32_t lastEdgeMs  = 0;
    int32_t  count       = 0;
    bool     havePrev    = false;
    int8_t   direction   = 1;
};

SensorState sensor;
uint32_t    testNowMs = 0;   // stands in for HAL_GetTick()

// Ports HAL_TIM_IC_CaptureCallback's per-channel logic for a single wheel.
void simulateEdge(uint16_t captureValue, uint32_t nowMs) {
    SensorState& s = sensor;
    testNowMs = nowMs;

    if (s.havePrev && (nowMs - s.lastEdgeMs) < STOP_TIMEOUT_MS) {
        uint16_t period = (uint16_t)(captureValue - s.lastCapture);   // wrap-safe
        if (period < MIN_TICKS) return;                               // glitch
        s.periodTicks = period;
    } else {
        s.periodTicks = 0;
    }

    s.lastCapture = captureValue;
    s.lastEdgeMs  = nowMs;
    s.havePrev    = true;
    s.count      += s.direction;
}

void setDirection(int8_t dir) { sensor.direction = dir; }
void advanceClockTo(uint32_t nowMs) { testNowMs = nowMs; }

float getRpm() {
    uint32_t period = sensor.periodTicks;
    uint32_t lastMs = sensor.lastEdgeMs;
    bool     have   = sensor.havePrev;

    uint32_t sinceMs = testNowMs - lastMs;
    if (!have || period == 0 || sinceMs > STOP_TIMEOUT_MS) return 0.0f;

    float periodSec = (float)period / TICK_HZ;
    float sinceSec  = sinceMs / 1000.0f;
    if (sinceSec > periodSec) periodSec = sinceSec;

    return (1.0f / periodSec) * 60.0f / SLOTS_PER_REV;
}

float getCountsPerSec() {
    uint32_t period    = sensor.periodTicks;
    uint32_t lastMs     = sensor.lastEdgeMs;
    bool     have       = sensor.havePrev;
    int8_t   direction  = sensor.direction;

    uint32_t sinceMs = testNowMs - lastMs;
    if (!have || period == 0 || sinceMs > STOP_TIMEOUT_MS) return 0.0f;

    float periodSec = (float)period / TICK_HZ;
    float sinceSec  = sinceMs / 1000.0f;
    if (sinceSec > periodSec) periodSec = sinceSec;

    return direction * (1.0f / periodSec);
}

void resetSensor() { sensor = SensorState{}; testNowMs = 0; }

} // namespace

static int g_checks = 0;
static int g_failures = 0;

static void check(const char* name, float actual, float expected, float eps = 1e-3f) {
    g_checks++;
    if (std::fabs(actual - expected) > eps) {
        g_failures++;
        std::printf("FAIL  %-58s expected %10.4f  got %10.4f\n", name, expected, actual);
    } else {
        std::printf("pass  %-58s %10.4f\n", name, actual);
    }
}

static void checkInt(const char* name, int32_t actual, int32_t expected) {
    g_checks++;
    if (actual != expected) {
        g_failures++;
        std::printf("FAIL  %-58s expected %10d  got %10d\n", name, expected, actual);
    } else {
        std::printf("pass  %-58s %10d\n", name, actual);
    }
}

// --- Steady edges: confirm magnitude matches 1/periodSec, and cross-check
// against GetRpm's conversion -- they share the same periodSec/decay logic,
// so this catches any divergence beyond the intentional unit/sign change. ---
static void test_steady_rate() {
    std::printf("\n-- Steady rate, cross-checked against GetRpm --\n");
    resetSensor();
    setDirection(1);

    // 40ms between edges -- matches the project doc's own ~25 counts/s
    // figure at 0.25 m/s. periodTicks = 40ms * (TICK_HZ/1000) = 4000 ticks.
    simulateEdge(0,    0);
    simulateEdge(4000, 40);
    advanceClockTo(40);

    float cps = getCountsPerSec();
    float rpm = getRpm();
    check("countsPerSec at 40ms period -> 25.0", cps, 25.0f);
    check("cross-check: cps*60/SLOTS_PER_REV == rpm", cps * 60.0f / SLOTS_PER_REV, rpm);
}

// --- Direction sign: magnitude must stay identical, only the sign flips. ---
static void test_direction_sign() {
    std::printf("\n-- Direction sign --\n");
    resetSensor();

    setDirection(1);
    simulateEdge(0,    0);
    simulateEdge(4000, 40);
    advanceClockTo(40);
    float forward = getCountsPerSec();

    setDirection(-1);
    simulateEdge(8000, 80);   // another edge at the same 40ms spacing
    advanceClockTo(80);
    float reverse = getCountsPerSec();

    check("forward direction -> positive", forward, 25.0f);
    check("reverse direction -> negative, same magnitude", reverse, -25.0f);
}

// --- Decay while slowing: no new edge yet, but more time has passed than the
// last measured period -- periodSec should grow with sinceSec, so the
// reported speed smoothly drops rather than holding the old value forever. ---
static void test_decay_while_slowing() {
    std::printf("\n-- Decay while slowing (no new edge yet) --\n");
    resetSensor();
    setDirection(1);

    simulateEdge(0,    0);
    simulateEdge(4000, 40);   // periodTicks = 4000 (40ms), last edge at t=40ms

    advanceClockTo(40);
    check("right at the edge -> 25.0", getCountsPerSec(), 25.0f);

    advanceClockTo(80);   // 40ms since the last edge == the last period itself
    check("40ms since edge, == last period -> still 25.0", getCountsPerSec(), 25.0f);

    advanceClockTo(160);  // 120ms since the last edge -- much longer than 40ms
    check("120ms since edge -> decayed to 1/0.12 = 8.33", getCountsPerSec(), 1.0f / 0.12f);
}

// --- Stop timeout: once sinceMs exceeds STOP_TIMEOUT_MS with no new edge,
// both getters must report exactly 0, not a decayed-but-nonzero value. ---
static void test_stop_timeout() {
    std::printf("\n-- Stop timeout --\n");
    resetSensor();
    setDirection(1);

    simulateEdge(0,    0);
    simulateEdge(4000, 40);

    advanceClockTo(40 + STOP_TIMEOUT_MS - 1);  // 599ms since the edge
    check("just under STOP_TIMEOUT_MS -> decayed but nonzero", getCountsPerSec(), 1.0f / 0.599f);

    advanceClockTo(40 + STOP_TIMEOUT_MS + 1);  // 601ms since the edge
    check("past STOP_TIMEOUT_MS -> exactly 0", getCountsPerSec(), 0.0f);
    check("GetRpm agrees -> exactly 0",         getRpm(),         0.0f);
}

// --- Restart after a stop: the first edge after a long gap resets
// periodTicks to 0 rather than computing a period against the stale
// lastCapture, so speed reads 0 until a second edge establishes a real
// period -- otherwise you'd get one wildly wrong spike reading. ---
static void test_restart_after_stop() {
    std::printf("\n-- Restart after a stop --\n");
    resetSensor();
    setDirection(1);

    simulateEdge(0,    0);
    simulateEdge(4000, 40);
    advanceClockTo(40 + STOP_TIMEOUT_MS + 50);  // definitely stopped by now

    // First edge after the long gap -- captureValue is far from lastCapture,
    // but periodTicks must reset to 0, not compute a bogus huge period.
    simulateEdge(50000, 40 + STOP_TIMEOUT_MS + 50);
    check("first edge after a stop -> reads 0, not a garbage spike", getCountsPerSec(), 0.0f);

    // Second edge establishes a real period again (+40ms, 4000 ticks later).
    simulateEdge(54000, 40 + STOP_TIMEOUT_MS + 90);
    check("second edge re-establishes the real rate -> 25.0", getCountsPerSec(), 25.0f);
}

// --- Glitch rejection: an edge less than MIN_TICKS after the previous one is
// noise and must be fully ignored -- no period update, no count increment,
// no change to the reported rate. ---
static void test_glitch_rejection() {
    std::printf("\n-- Glitch rejection --\n");
    resetSensor();
    setDirection(1);

    simulateEdge(0,    0);
    simulateEdge(4000, 40);          // real edge, periodTicks = 4000
    checkInt("count after 2 real edges", sensor.count, 2);

    simulateEdge(4100, 41);          // 100 ticks later: < MIN_TICKS(300) -> glitch
    checkInt("glitch does not increment count", sensor.count, 2);

    advanceClockTo(41);
    check("glitch does not change the reported rate", getCountsPerSec(), 25.0f);
}

// --- Wrap-safe period math: the real capture register is 16-bit and wraps
// around; (uint16_t) subtraction must still produce the correct period even
// when the new capture value is numerically smaller than the old one. ---
static void test_wraparound() {
    std::printf("\n-- Timer wraparound --\n");
    resetSensor();
    setDirection(1);

    simulateEdge(64000, 0);     // close to the 16-bit max (65535)
    simulateEdge(2400,  40);    // wrapped around through 65535 back to 2400
    advanceClockTo(40);

    // True elapsed ticks = (65536 - 64000) + 2400 = 3936, matching what
    // (uint16_t)(2400 - 64000) computes via unsigned wraparound.
    float expectedCps = 100000.0f / 3936.0f;
    check("wrap-safe period -> correct rate despite 16-bit rollover", getCountsPerSec(), expectedCps);
}

int main() {
    test_steady_rate();
    test_direction_sign();
    test_decay_while_slowing();
    test_stop_timeout();
    test_restart_after_stop();
    test_glitch_rejection();
    test_wraparound();

    std::printf("\n%d/%d checks passed\n", g_checks - g_failures, g_checks);
    return g_failures == 0 ? 0 : 1;
}