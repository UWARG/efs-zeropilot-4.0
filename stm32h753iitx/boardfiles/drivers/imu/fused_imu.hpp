#pragma once

#include "imu_iface.hpp"
#include "imu.hpp"

class FusedIMU : public IIMU {
    public:
        FusedIMU(IMU *imu0, IMU *imu1);

        ZP_Error init() override;

        ZP_Error readRawData(RawImuBatch_t &rawDataBatch) override;

        ZP_Error scaleIMUData(const RawImuBatch_t &rawDataBatch, ScaledImuBatch_t &scaledDataBatch) override;

        // Called by ISpi in an ISR once a DMA transfer ends
        void txRxCallback(ZP_Error status);

        float getODRHz() override; // Change when using a different ODR

        GyroBias_t getGyroStartupBias(uint8_t imuId) override;

    private:
        static constexpr uint8_t NUM_IMU = 2;
        static constexpr uint16_t MAX_FUSED_PACKET_SIZE = IMU::MAX_PACKETS * NUM_IMU;

        IMU *imu[NUM_IMU] = {};

        volatile uint8_t active_imu;

        RawImuBatch_t rawImuBatch[NUM_IMU] = {};
        ScaledImuBatch_t scaledImuBatch[NUM_IMU] = {};

        RawImu_t rawFusedImuData[MAX_FUSED_PACKET_SIZE] = {};
		RawImuBatch_t rawFusedImuBatch = {};
		ScaledImu_t scaledFusedImuData[MAX_FUSED_PACKET_SIZE] = {};
        ScaledImuBatch_t scaledFusedImuBatch = {};

        volatile bool imuFilled[NUM_IMU] = {};

        uint32_t lastEmittedTimestamp = 0;
        bool haveEmitted = false;
};
