// PidController.h
#pragma once

// A single discrete-time PID loop. Wheel-agnostic on purpose — it only knows
// about "target vs measured, produce an output," not about wheels, motors, or
// which side of the rover it's on. That means the per-wheel-vs-per-side
// question is answered by how many of these you instantiate and what you feed
// each one, not by anything in this class.
class PidController {
public:
	PidController(float kp, float ki, float kd, float sampleTimeS,
	                              float outputMin, float outputMax);
    // Call exactly once per fixed tick (your 20ms MotorTestTask loop).
    // target/measured must be in the same units — decide what those units are
    // before you write update()'s body (hint: think about what's easiest to
    // reason about, not what's easiest to avoid converting).
    float update(float target, float measured);

    // Call when the loop's history should be forgotten: brake, timeout, or
    // first entry into PID-driven mode. Think about exactly which pieces of
    // state would otherwise cause a problem if left stale — that'll tell you
    // what reset() needs to touch.
    void reset();

private:
    float kp;
	float ki;
    float kd;
    float sampleTimeS;
    float outputMin, outputMax;

    // TODO: what does a discrete PID need to remember between calls?
    // Two different things need "memory from last tick" for two different
    // reasons — figure out what they are before naming these.
    // float ??? = 0.0f;
    // float ??? = 0.0f;
    // bool  ??? = false;   // you'll need to handle "there was no last tick yet"

    float accumulated_total = 0;

    float prev_measured = 0;
    bool prev = false;
};
