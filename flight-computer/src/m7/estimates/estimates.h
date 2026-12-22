#pragma once

#include "vertical_observation.h"
#include "quadratic_apogee.h"
#include "apogee_gru.h"

class EstimateDiagnostics {
public:
    void start(uint32_t originUs) { gru_.start(originUs); }

    void observeImu(uint32_t nowMs, float accelerationZG) {
        ukf_.observeImu(nowMs, accelerationZG);
    }

    void observeBaro(uint32_t readUs, uint32_t nowMs, float barometerAltitude, uint32_t originUs) {
        vertical::BaroTiming timing;
        if (!baro_.accept(readUs, barometerAltitude, timing)) return;
        ukf_.observeBaro(timing, nowMs, barometerAltitude);
        haveBaro_ = true;
        quadratic_.observe((readUs - originUs) * 1e-6, ukf_.altitude());
    }

    void observe(uint32_t nowUs, uint32_t nowMs, const apogee_gru::Sample& sensors,
                 bool sensorsFresh, bool inLaunch) {
        auto input = sensors;
        input.altitude = altitude();
        input.velocity = velocity(nowMs);
        input.quadraticAltitude = quadratic_.altitude();
        gru_.observe(nowUs, input, sensorsFresh && std::isfinite(input.velocity), inLaunch);
    }

    float altitude() const { return haveBaro_ ? ukf_.altitude() : NAN; }
    float velocity(uint32_t nowMs) const { return ukf_.velocity(nowMs); }
    float quadraticAltitude() const { return quadratic_.altitude(); }

    bool advanceGru() { return gru_.advance(); }
    const apogee_gru::Prediction& prediction() const { return gru_.latest(); }

private:
    vertical::BaroHistory baro_;
    vertical::StateEstimator ukf_;
    QuadraticApogee quadratic_;
    apogee_gru::Online gru_;
    bool haveBaro_ = false;
};
