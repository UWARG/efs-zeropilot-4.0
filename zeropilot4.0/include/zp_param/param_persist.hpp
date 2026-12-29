#pragma once

#include "filesystem_iface.hpp"
#include "zp_params.hpp"

class ParamPersist {
public:
    explicit ParamPersist(IFileSystem* fs);
    ZP_Error attach();
    ZP_Error detach();
    void onParamUpdated(uint16_t index);
    ZP_Error tick();
    ZP_Error flush();
    bool isDirty() const { return dirty; }

    static constexpr const char* ACTIVE_PATH = "params.param";
    static constexpr const char* TEMP_PATH = "params.tmp";

    static uint32_t serializeLine(const Param_t* param, char* out, uint32_t outCap);
private:
    static constexpr ManagerId_e MANAGER_ID = ManagerId_e::TELEMRETRY;
    ZP_Error atomicWrite();
    ZP_Error writeAllRecords(File* fp);
    IFileSystem* fs;
    bool dirty = false;
    File tempFile = {};
    char buffer[MAX_RW_BUFFER_SIZE] = {};
};