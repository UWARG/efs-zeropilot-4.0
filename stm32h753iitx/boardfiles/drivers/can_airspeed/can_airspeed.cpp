#include "can_airspeed.hpp"
#include "drivers.hpp"
#include "uavcan.equipment.air_data.RawAirData.h"
#include "FreeRTOS.h"
#include "task.h"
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

ZP_Error CanAirspeed::decodeRawAirData(CanardRxTransfer *transfer) {
    uavcan_equipment_air_data_RawAirData msg = {};

    // 1. Extract airspeed data from transfer
    if(uavcan_equipment_air_data_RawAirData_decode(transfer, &msg)){
        return ZP_ERROR_PARSE; //when true is returned, that actually indicates an error
    }

    //whenever the airspeed is decoded successfully, it proceeds as follows
    // 2. Fetch time to determine if data is new
    std::uint32_t time = systemUtils->getCurrentTimestampMs();

    // 3. Check if differential pressure is valid
    const bool pressureIsFinite = std::isfinite(msg.differential_pressure);
    const bool pressureIsNegative = msg.differential_pressure < 0.0f;

    if (!pressureIsFinite || pressureIsNegative) {
        return ZP_ERROR_INVALID_DATA;
    }

    // 4. Calculate indicated airspeed from raw air data
    const float indicatedAirspeedMps = 
        std::sqrt((2.0f * msg.differential_pressure) / STANDARD_AIR_DENSITY_KG_M3);

    AirspeedData_t newData = {};

    newData.indicatedAirspeedMps   = indicatedAirspeedMps;
    newData.differentialPressurePa = msg.differential_pressure;
    newData.pitotTemperatureK      = msg.pitot_temperature;
    newData.staticAirTemperatureK  = msg.static_air_temperature;
    newData.staticPressurePa       = msg.static_pressure;
    newData.timestampMs            = time;

    newData.isNew = true;
    newData.isValid = true;
    // Maybe there will be some other criteria for is valid idk

    taskENTER_CRITICAL();
    airspeedData = newData;
    lastAirSpeedMs = time;
    taskEXIT_CRITICAL();

    return ZP_ERROR_OK; 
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