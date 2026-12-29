#include "param_persist.hpp"
#include "filesystem_iface.hpp"
#include <cstdio>
#include <cstdint>
#include <cstring>

ParamPersist::ParamPersist(IFileSystem *fs) {
    this->fs = fs;
}

uint32_t ParamPersist::serializeLine(const Param_t *param, char *out, uint32_t outCap) {
    int result = std::snprintf(out, outCap, "%s,%.9g\n", param->paramId, param->paramValue);
    if (result < 0) return 0;
    if (static_cast<uint32_t>(result) < outCap) return static_cast<uint32_t>(result);
    return 0; // error, truncated
}

static void callbackWrapper(ParamPersist* context, uint16_t index) {
    context->onParamUpdated(index);
}

ZP_Error ParamPersist::attach() {
    return ZP_PARAM::setPersistHook(this, callbackWrapper);
}

ZP_Error ParamPersist::detach() {
    return ZP_PARAM::setPersistHook(static_cast<void*>(nullptr), static_cast<void(*)(void *, uint16_t)>(nullptr));
}

void ParamPersist::onParamUpdated(uint16_t) {
    dirty = true;
}

ZP_Error ParamPersist::tick() {
    if (!dirty) return ZP_ERROR_OK;
    return flush();
}

ZP_Error ParamPersist::flush() {
    ZP_Error result = atomicWrite();
    if (result == ZP_ERROR_OK) dirty = false;
    return result;
}

ZP_Error ParamPersist::atomicWrite() {
    if (!fs) return ZP_ERROR_NULLPTR;
    if (!fs->available()) return ZP_ERROR_NOT_READY;
    ZP_Error result = ZP_ERROR_OK;
    result |= fs->open(&tempFile, TEMP_PATH, "w");
    if (result != ZP_ERROR_OK) return result;
    result |= writeAllRecords(&tempFile);
    result |= fs->close(MANAGER_ID, &tempFile, ReqOptions_e::ASYNC);
    if (result != ZP_ERROR_OK) return result;
    result |= fs->rename(MANAGER_ID, TEMP_PATH, ACTIVE_PATH, ReqOptions_e::ASYNC);
    return result;
}

ZP_Error ParamPersist::writeAllRecords(File *fp) {
    // write in MAX_RW_BUFFER_SIZE-sized chunks to avoid overflowing SD request queue
    Param_t* param = nullptr;
    uint16_t used = 0;
    ZP_Error result = ZP_ERROR_OK;
    char lineBuf[MAX_RW_BUFFER_SIZE]={};
    for (uint16_t i = 0; i < ZP_PARAM::getCount(); i++) {
        result |= ZP_PARAM::getParamByIndex(i, param);
        if (result != ZP_ERROR_OK) return result;
        uint16_t lineLength = serializeLine(param, lineBuf, MAX_RW_BUFFER_SIZE);
        if (lineLength == 0) {
            // Line was too long, truncated
            return ZP_ERROR_RANGE;
        }
        if (used+lineLength > MAX_RW_BUFFER_SIZE) {
            result |= fs->write(MANAGER_ID, fp, buffer, used, nullptr, ReqOptions_e::ASYNC_NO_RESP);
            if (result != ZP_ERROR_OK) return result;
            used=0;
        }
        std::memcpy(buffer + used, lineBuf, lineLength);
        used += lineLength;
    }
    if (used != 0) {
        result |= fs->write(MANAGER_ID, fp, buffer, used, nullptr, ReqOptions_e::ASYNC_NO_RESP);
        if (result != ZP_ERROR_OK) return result;
    }
    result |= fs->sync(MANAGER_ID, fp, ReqOptions_e::ASYNC);
    return result;
}
