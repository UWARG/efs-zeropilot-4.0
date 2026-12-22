#pragma once

#include <cstdint>
#include "canard.h"
#include "can_listener_iface.hpp"
#include "systemutils_iface.hpp"   // getCurrentTimestampMs()
#include "zp_error.h"   
#include "airspeed_iface.hpp"

static constexpr float STANDARD_AIR_DENSITY_KG_M3 = 1.225f;
static constexpr uint16_t AIRSPEED_TIMEOUT = 500;

// Zero-offset calibration: averages the first samples after boot, so the pitot must be at rest.
// A window that looks like moving air is discarded and calibration starts again.
static constexpr uint16_t AIRSPEED_CALIBRATION_SAMPLES = 50;
static constexpr float AIRSPEED_MAX_OFFSET_PA = 50.0f;             // Largest believable resting offset
static constexpr float AIRSPEED_MAX_CALIBRATION_SPREAD_PA = 20.0f; // Largest max - min within one window

// Noise around zero goes slightly negative and reads as 0 m/s.
// Anything below this is a fault, such as swapped pitot tubes.
static constexpr float AIRSPEED_MIN_PRESSURE_PA = -50.0f;

// Decodes uavcan.equipment.air_data.RawAirData (1027), which is what the Holybro DLVR sensor
// broadcasts (not IndicatedAirspeed, 1021), and calculates indicated airspeed from it.
class CanAirspeed : public ICanListener, public IAirspeed {
    public: 
        CanAirspeed(ISystemUtils *systemUtils);

        // ICanListener
        ZP_Error init();
        ZP_Error onTransfer(CanardRxTransfer *transfer) override; 
        ZP_Error readAirspeedData(AirspeedData_t &data) override;
    private:
        ISystemUtils *systemUtils;
        ZP_Error subscribeStatus = ZP_ERROR_OK; 

        AirspeedData_t airspeedData      = {};

        std::uint32_t lastAirSpeedMs     = 0;

        // Calibration state
        float differentialPressureOffset = 0.0f;
        float calibrationSum             = 0.0f;
        float calibrationMin             = 0.0f;
        float calibrationMax             = 0.0f;
        std::uint16_t numSamples         = 0;
        bool calibrated                  = false;

        void addCalibrationSample(float differentialPressurePa);
        ZP_Error decodeRawAirData(CanardRxTransfer *transfer);
};
