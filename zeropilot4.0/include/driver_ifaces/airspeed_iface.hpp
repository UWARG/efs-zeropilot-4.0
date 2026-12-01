#pragma once
#include "zp_error.h"
#include <cstdint>


//airspeed sensor data 
typedef struct {
    // Calculated from extracted DroneCAN message data
    float indicatedAirspeedMps;

    // DroneCAN message data
    float staticPressurePa;
    float differentialPressurePa;
    float staticAirTemperatureK; 
    float pitotTemperatureK;

    bool isValid; //tells the caller whether it can use the sample
    bool isNew; //whether the driver has saved a sample since the previous read
    std::uint32_t timestampMs; 
} AirspeedData_t;


class IAirspeed{
    private: 

    public: 
        virtual ~IAirspeed() = default; //destructor operation
        virtual ZP_Error readAirspeedData(AirspeedData_t &data) = 0;
};