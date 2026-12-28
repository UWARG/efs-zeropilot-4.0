#pragma once

#include <cstdint>
#include "zp_error.h"

#define PARAM_MAX_IDENTIFIER_LEN 17

// Function pointer signature for parameter callbacks
typedef ZP_Error (*ParamSetterCb_t)(void* context, float newValue);
// Function pointer signature for parameter persistence callbacks
typedef void (*ParamPersistCb_t)(void* context,uint16_t index);
typedef struct {
    char paramId[PARAM_MAX_IDENTIFIER_LEN];
    float paramValue;
    uint8_t paramType;
    
    // Callback routing
    void* context;        // Pointer to the object instance
    ParamSetterCb_t setter; // Function pointer to trigger when updated
} Param_t;

// Enumeration for indexing into the global parameter array
enum class ZP_PARAM_ID : uint16_t { // NOLINT
    SERVO1_TRIM = 0,
    SERVO1_MIN,
    SERVO1_MAX,
    SERVO1_REVERSED,
    SERVO1_FUNCTION,
    SERVO2_TRIM,
    SERVO2_MIN,
    SERVO2_MAX,
    SERVO2_REVERSED,
    SERVO2_FUNCTION,
    SERVO3_TRIM,
    SERVO3_MIN,
    SERVO3_MAX,
    SERVO3_REVERSED,
    SERVO3_FUNCTION,
    SERVO4_TRIM,
    SERVO4_MIN,
    SERVO4_MAX,
    SERVO4_REVERSED,
    SERVO4_FUNCTION,
    SERVO5_TRIM,
    SERVO5_MIN,
    SERVO5_MAX,
    SERVO5_REVERSED,
    SERVO5_FUNCTION,
    SERVO6_TRIM,
    SERVO6_MIN,
    SERVO6_MAX,
    SERVO6_REVERSED,
    SERVO6_FUNCTION,
    SERVO7_TRIM,
    SERVO7_MIN,
    SERVO7_MAX,
    SERVO7_REVERSED,
    SERVO7_FUNCTION,
    SERVO8_TRIM,
    SERVO8_MIN,
    SERVO8_MAX,
    SERVO8_REVERSED,
    SERVO8_FUNCTION,
    SERVO9_TRIM,
    SERVO9_MIN,
    SERVO9_MAX,
    SERVO9_REVERSED,
    SERVO9_FUNCTION,
    SERVO10_TRIM,
    SERVO10_MIN,
    SERVO10_MAX,
    SERVO10_REVERSED,
    SERVO10_FUNCTION,
    SERVO11_TRIM,
    SERVO11_MIN,
    SERVO11_MAX,
    SERVO11_REVERSED,
    SERVO11_FUNCTION,
    SERVO12_TRIM,
    SERVO12_MIN,
    SERVO12_MAX,
    SERVO12_REVERSED,
    SERVO12_FUNCTION,
    MOT_PWM_TYPE,
    #ifdef PLANE
    RLL2SRV_P,
    RLL2SRV_I,
    RLL2SRV_D,
    RLL2SRV_TAU,
    RLL2SRV_IMAX,
    RLL2SRV_FF,
    PTCH2SRV_P,
    PTCH2SRV_I,
    PTCH2SRV_D,
    PTCH2SRV_TAU,
    PTCH2SRV_IMAX,
    PTCH2SRV_FF,
    KFF_RDDRMIX,
    ROLL_LIMIT_DEG,
    PTCH_LIM_MAX_DEG,
    PTCH_LIM_MIN_DEG,
    #endif
    #ifdef QUADCOPTER
    ATC_RAT_RLL_P,
    ATC_RAT_RLL_I,
    ATC_RAT_RLL_D,
    ATC_RAT_RLL_TAU,
    ATC_RAT_RLL_IMAX,
    ATC_RAT_PIT_P,
    ATC_RAT_PIT_I,
    ATC_RAT_PIT_D,
    ATC_RAT_PIT_TAU,
    ATC_RAT_PIT_IMAX,
    ATC_RAT_YAW_P,
    ATC_RAT_YAW_I,
    ATC_RAT_YAW_D,
    ATC_RAT_YAW_TAU,
    ATC_RAT_YAW_IMAX,
    ACRO_RP_RATE,
    ACRO_Y_RATE,
    ATC_ANG_RLL_P,
    ATC_ANG_RLL_I,
    ATC_ANG_RLL_D,
    ATC_ANG_RLL_TAU,
    ATC_ANG_RLL_IMAX,
    ATC_ANG_PTCH_P,
    ATC_ANG_PTCH_I,
    ATC_ANG_PTCH_D,
    ATC_ANG_PTCH_TAU,
    ATC_ANG_PTCH_IMAX,
    ATC_ANGLE_MAX,
    MOT_SPIN_MIN,
    MOT_SPIN_MAX,
    MOT_SPIN_ARM,
    #endif
    FLTMODE1,
    FLTMODE2,
    FLTMODE3,
    FLTMODE4,
    FLTMODE5,
    FLTMODE6,
    RC_FS_TIMEOUT,
    BATT_LOW_VOLT,
    BATT_CRT_VOLT,
    BATT_CAPACITY,
    BATT_LOW_TIMER,
    RC1_REVERSED,
    RC2_REVERSED,
    RC3_REVERSED,
    RC4_REVERSED,
    BATT_N_CELLS,
    FFT_ENABLE,
    FFT_WINDOW_LEN,
    FFT_MINHZ,
    INS_HNTCH_BW,
    INS_HNTCH_ATT,
    INS_HNTCH_HMNCS,
    RNGFND_ENABLE,
    RNGFND_MIN,
    RNGFND_MAX,
    MAG_I2C_ADDR,
    PARAM_COUNT
};

namespace ZP_PARAM {
    // Initialize the registry (call once during system boot)
    ZP_Error init();

    // Bind a callback to a specific parameter
    ZP_Error bindCallbackInternal(ZP_PARAM_ID id, void* context, ParamSetterCb_t setter);

    // Templated wrapper for bindCallbackInternal
    template <typename T>
    ZP_Error bindCallback(ZP_PARAM_ID id, T* context, ZP_Error (*setter)(T*, float)) {
        return bindCallbackInternal(id, static_cast<void*>(context), reinterpret_cast<ParamSetterCb_t>(setter));
    }

    ZP_Error setPersistHookInternal(void* context, ParamPersistCb_t cb);

    template <typename T>
    ZP_Error setPersistHook(T* context, void (*hook) (T*, uint16_t)) {
        return setPersistHookInternal(static_cast<void*>(context), reinterpret_cast<ParamPersistCb_t>(hook));
    }

    // Get current config value
    ZP_Error get(ZP_PARAM_ID id, float& out_value);

    // MAVLink/Telemetry interaction
    ZP_Error setParamById(const char* paramId, float new_value);
    
    // Accessors
    ZP_Error getParamByIndex(uint16_t index, Param_t*& out_param);
    ZP_Error getIndexById(const char* paramId, int16_t& out_index);
    uint16_t getCount();
}
