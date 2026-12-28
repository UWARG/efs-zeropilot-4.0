#pragma once

#include "attitude_manager.hpp"
#include "param_persist.hpp"
#include "system_manager.hpp"
#include "telemetry_manager.hpp"
#include "sd_manager.hpp"

extern AttitudeManager *amHandle;
extern SystemManager *smHandle;
extern TelemetryManager *tmHandle;
extern SDManager *sdmHandle;
extern ParamPersist* paramPersistHandle;

void initManagers();
