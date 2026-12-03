#pragma once

#include <cstdint>
#include "canard.h"
#include "can_listener_iface.hpp"
#include "systemutils_iface.hpp"   // getCurrentTimestampMs()
#include "zp_error.h"   
#include "airspeed_iface.hpp"

static constexpr float STANDARD_AIR_DENSITY_KG_M3 = 1.225f;
static constexpr uint16_t AIRSPEED_TIMEOUT = 500;
static constexpr uint16_t AIRSPEED_SAMPLES = 50;
// CAN FRAME for fun:
// airspeed byte 0, airspeed byte 1, airspeed var byte 0, airspeed var byte 1, tail byte

// 1. Create airspeed data struct (now struct is included via hpp file)

// TODO:
/**
 * Just look at like the existing can opflow and get things down
 * But basically I'm just decoding messages from one end to antoher
 * 
 * And improviding a module / "driver" that does that, which also runs on same
 * STM32, so the integration is like
 * Holybro sensor w/ own mcu inside + sensor, all data read through -> send through its can transceiver to our ZP board w/ our own can transceiver, sends signal to MCU slowly, then the can controller will consume it, then it will call this driver and then it will decode it and stuff
 * Tomorrow just start copying over stuff to get a feel for what the driver should look like, and then try to get it in a good spot for saturday to just hammer through it
 */

  /**
  * Questions:
  * 
  * 1. How does can node integrate with this, and how do i integrate this basic driver into cancontroller?
  * 2. How will CanController work and how will it subscribe to the outputs from the CAN thing? Since i imagine its like, it receives the data from the can transceiver by reading stuff and then once it gets the message and accepts it, it then calls the correct driver right?
  * 3. So now its like integration + building the thing, which I don't really know about either
  */
class CanAirspeed : public ICanListener, public IAirspeed {
    public: 
        CanAirspeed(ISystemUtils *systemUtils);

        // ICanListener
        ZP_Error init();
        ZP_Error onTransfer(CanardRxTransfer *transfer) override; 
        ZP_Error readAirspeedData(AirspeedData_t &data) override;
        ZP_Error calibrate(AirspeedData_t &data); 
    private:
        ISystemUtils *systemUtils;
        ZP_Error subscribeStatus = ZP_ERROR_OK; 

        AirspeedData_t airspeedData      = {};

        float lastAirSpeedMs             = 0;
        float differentialPressureOffset = 0;
        float calibratedPressureSum      = 0;
        std::uint16_t numSamples         = 0;
        
        bool calibrated                  = false;

        ZP_Error decodeRawAirData(CanardRxTransfer *transfer);
};

/**
 * Notes fmom 11/28
 * The data sent from the holybro airspeed sensor is 1027, not 1021 (differential air pressure data)
 * Source node ID:
 * Name : sourceNodeId
	Details:2 '\002'
	Default:2 '\002'
	Decimal:2
	Hex:0x2
	Binary:10
	Octal:02

    UAVCAN_EQUIPMENT_AIR_DATA_RAWAIRDATA_ID         // 1027
    UAVCAN_EQUIPMENT_AIR_DATA_RAWAIRDATA_SIGNATURE  // from RawAirData.h
 */