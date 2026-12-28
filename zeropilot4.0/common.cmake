# Attitude manager files
set(AM_SRC
    "src/attitude_manager/acro_mapping.cpp"
    "src/attitude_manager/attitude_manager.cpp"
    "src/attitude_manager/am_param_setup.cpp"
    "src/attitude_manager/direct_mapping.cpp"
    "src/attitude_manager/fbwa_mapping.cpp"
    "src/attitude_manager/fft_harmonic_notch.cpp"
    "src/attitude_manager/mag_cal.cpp"
    "src/attitude_manager/pid.cpp"
    "src/attitude_manager/MahonyAHRS.cpp"
    "src/attitude_manager/motor_mixing.cpp"
    "src/attitude_manager/stabilize_mapping.cpp"
    "src/attitude_manager/ahrs_ekf.cpp"
)
set(AM_INC
    "include/attitude_manager/"
)

# System manager files
set(SM_SRC
    "src/system_manager/system_manager.cpp"
    "src/system_manager/logger.cpp"
    "src/system_manager/sm_param_setup.cpp"
    "src/system_manager/soc_estimation.cpp"
)
set(SM_INC
    "include/system_manager/"
)

# Telemetry manager files
set(TM_SRC
    "src/telemetry_manager/telemetry_manager.cpp"
    "src/telemetry_manager/tm_param_setup.cpp"
)
set(TM_INC
    "include/telemetry_manager/"
    "include/thread_msgs/"
)

# zp param files
set(ZP_PARAM_SRC
    "src/zp_param/zp_params.cpp"
    "src/zp_param/param_persist.cpp"
)
set(ZP_PARAM_INC
    "include/zp_param/"
)

set(ZP_ERROR_INC
    "include/zp_error/"
)

set(ZP_BIT_SRC
    "src/zp_bit/zp_bit.cpp"
)
set(ZP_BIT_INC
    "include/zp_bit/"
)

# External library files (does not apply compiler warnings)
set(EXTERNAL_INC
    "../external/c_library_v2/all/"
)

# Combined files
set(ZP_SRC
    ${AM_SRC}
    ${SM_SRC}
    ${TM_SRC}
    ${ZP_PARAM_SRC}
    ${ZP_BIT_SRC}
)
set(ZP_INC
    "include/driver_ifaces/"
    "include/thread_msgs/"
    ${AM_INC}
    ${SM_INC}
    ${TM_INC}
    ${ZP_PARAM_INC}
    ${ZP_ERROR_INC}
    ${ZP_BIT_INC}
)
