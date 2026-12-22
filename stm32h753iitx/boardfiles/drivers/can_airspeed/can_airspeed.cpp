#include "can_airspeed.hpp"
#include "drivers.hpp"
#include "uavcan.equipment.air_data.RawAirData.h"
#include "FreeRTOS.h"
#include "task.h"
#include <algorithm>
#include <cmath>

CanAirspeed::CanAirspeed(ISystemUtils *systemUtils) : systemUtils(systemUtils) {
    if (canControllerHandle == nullptr) { 
        subscribeStatus |= ZP_ERROR_NULLPTR;
        return; 
    }

    // Subscribe to the controller (when a message of the following type arrives, call me)
    subscribeStatus |= canControllerHandle->subscribe(this, UAVCAN_EQUIPMENT_AIR_DATA_RAWAIRDATA_ID, UAVCAN_EQUIPMENT_AIR_DATA_RAWAIRDATA_SIGNATURE);
}

ZP_Error CanAirspeed::init() {
    return subscribeStatus; //reports how the registration went
}

ZP_Error CanAirspeed::onTransfer(CanardRxTransfer *transfer) {
    if(transfer == nullptr) {
        return ZP_ERROR_NULLPTR; // Will be used by subscribe status later
    }

    if (transfer->transfer_type != CanardTransferTypeBroadcast) {
        return ZP_ERROR_UNSUPPORTED; // Airspeed only broadcasts
    }

    if(transfer->data_type_id == UAVCAN_EQUIPMENT_AIR_DATA_RAWAIRDATA_ID){
        return decodeRawAirData(transfer);
    } else {
        return ZP_ERROR_UNSUPPORTED;
    }
}

void CanAirspeed::addCalibrationSample(float differentialPressurePa) {
    if (numSamples == 0) {
        calibrationSum = 0.0f;
        calibrationMin = differentialPressurePa;
        calibrationMax = differentialPressurePa;
    }

    calibrationSum += differentialPressurePa;
    calibrationMin = std::min(calibrationMin, differentialPressurePa);
    calibrationMax = std::max(calibrationMax, differentialPressurePa);
    numSamples++;

    if (numSamples < AIRSPEED_CALIBRATION_SAMPLES) {
        return;
    }

    const float offset = calibrationSum / static_cast<float>(numSamples);
    const float spread = calibrationMax - calibrationMin;
    numSamples = 0; // Start a new window if this one is rejected

    if (std::fabs(offset) <= AIRSPEED_MAX_OFFSET_PA && spread <= AIRSPEED_MAX_CALIBRATION_SPREAD_PA) {
        differentialPressureOffset = offset;
        calibrated = true;
    }
}

ZP_Error CanAirspeed::decodeRawAirData(CanardRxTransfer *transfer) {
    uavcan_equipment_air_data_RawAirData msg = {};

    // Decode returns true on error
    if (uavcan_equipment_air_data_RawAirData_decode(transfer, &msg)) {
        return ZP_ERROR_PARSE;
    }

    const bool pressureIsFinite = std::isfinite(msg.differential_pressure);

    if (!calibrated) {
        if (!pressureIsFinite) {
            return ZP_ERROR_INVALID_DATA;
        }

        addCalibrationSample(msg.differential_pressure);
        return ZP_ERROR_NOT_READY;
    }

    const std::uint32_t time = systemUtils->getCurrentTimestampMs();
    const float correctedPressure = msg.differential_pressure - differentialPressureOffset;

    AirspeedData_t newData = {};
    newData.differentialPressurePa = correctedPressure;
    newData.pitotTemperatureK      = msg.pitot_temperature;
    newData.staticAirTemperatureK  = msg.static_air_temperature;
    newData.staticPressurePa       = msg.static_pressure;
    newData.timestampMs            = time;
    newData.isNew                  = true;
    newData.isValid                = pressureIsFinite && correctedPressure >= AIRSPEED_MIN_PRESSURE_PA;

    if (newData.isValid) {
        newData.indicatedAirspeedMps =
            std::sqrt((2.0f * std::max(correctedPressure, 0.0f)) / STANDARD_AIR_DENSITY_KG_M3);
    }

    // Invalid samples are stored too, so the reader sees the fault instead of the last good value
    taskENTER_CRITICAL();
    airspeedData = newData;
    lastAirSpeedMs = time;
    taskEXIT_CRITICAL();

    return newData.isValid ? ZP_ERROR_OK : ZP_ERROR_INVALID_DATA;
}

ZP_Error CanAirspeed::readAirspeedData(AirspeedData_t &data) {
    taskENTER_CRITICAL();
    data = airspeedData;
    std::uint32_t lastTime = lastAirSpeedMs;
    airspeedData.isNew = false;
    taskEXIT_CRITICAL();

    if (lastTime == 0){
        data.isValid = false; 
        return ZP_ERROR_NOT_READY;
    }

    // Assuming that the sensor has stopped sending data
    if (systemUtils->getCurrentTimestampMs() - lastTime > AIRSPEED_TIMEOUT) {
        data.isValid = false; 
        return ZP_ERROR_TIMEOUT;
    }

    return data.isValid ? ZP_ERROR_OK : ZP_ERROR_INVALID_DATA;
}
