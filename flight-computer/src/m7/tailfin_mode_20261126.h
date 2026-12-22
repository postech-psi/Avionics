#pragma once
#include "tailfin_controller_20261126.h"

namespace tailfin {
struct ControlInputs { float pressurePa; bool enabled; };

// LAUNCH, the flight FSM, chute output, and attitude target are never bypassed.
// Flight gate remains: fresh valid IMU + valid UKF velocity + positive vz + LAUNCH.
// Controller::step additionally requires qbar>=50Pa and sane timing/rates.
inline ControlInputs selectInputs(bool bench, float measuredPressure, float benchPressure,
                                 bool imuValid, bool velocityValid, bool inLaunch, float vz) {
    return {bench ? benchPressure : measuredPressure,
            imuValid && inLaunch && (bench || (velocityValid && vz>0))};
}
} // namespace tailfin
