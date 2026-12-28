#include "direct_mapping.hpp"
#include "drivers.hpp"
#include "managers.hpp"

// Pre-allocated static storage (global, not stack)
alignas(AttitudeManager) static uint8_t amHandleStorage[sizeof(AttitudeManager)];
alignas(SystemManager) static uint8_t smHandleStorage[sizeof(SystemManager)];
alignas(TelemetryManager) static uint8_t tmHandleStorage[sizeof(TelemetryManager)];
alignas(SDManager) static uint8_t sdmHandleStorage[sizeof(SDManager)];
alignas(ParamPersist) static uint8_t paramPersistHandleStorage[sizeof(ParamPersist)];

// Manager handles
AttitudeManager *amHandle = nullptr;
SystemManager *smHandle = nullptr;
TelemetryManager *tmHandle = nullptr;
SDManager *sdmHandle = nullptr;
ParamPersist *paramPersistHandle = nullptr;

void initManagers()
{
    // AM initialization
    amHandle = new (&amHandleStorage) AttitudeManager(
        systemUtilsHandle,
        mathUtilsHandle,
        gpsHandle,
        imuHandle,
        magHandle,
        fftHandle,
        rangefinderHandle,
        barometerHandle,
        amRCQueueHandle, 
        tmQueueHandle, 
        &mainMotorGroup
    );

    // SM initialization
    smHandle = new (&smHandleStorage) SystemManager(
        systemUtilsHandle, 
        iwdgHandle,
        sdFileSystemHandle,
        nullptr, // safetySwitchHandle: No safety switch on L5, pass nullptr
        rcHandle,
        pmHandle,
        amRCQueueHandle,
        tmQueueHandle
    );

    // TM initialization
    tmHandle = new (&tmHandleStorage) TelemetryManager(
        systemUtilsHandle,
        telemLinkHandle,
        tmQueueHandle,
        amRCQueueHandle,
        messageBufferHandle
    );

    // SDM initialization
    sdmHandle = new (&sdmHandleStorage) SDManager(
        systemUtilsHandle,
        sdRequestQueueHandle,
        sdBufferQueueHandle,
        sdResponseQueuesHandle
    );

    // ParamPersist initialization
    paramPersistHandle = new (&paramPersistHandleStorage) ParamPersist(sdFileSystemHandle);
    (void) paramPersistHandle->attach();
}
