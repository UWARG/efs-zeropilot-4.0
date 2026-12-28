#pragma once

#include "filesystem_datatypes.hpp"

struct SdReqMsg {
    ManagerId_e id;
    ReqType_e type;
    File* fp = nullptr;
    uint32_t totalSize; // For write operations
    uint64_t offset;    // For lseek operation
    uint8_t modeFlags = 0;
    bool sendResp = true;

    // for rename operation
    char srcPath[MAX_RENAME_PATH_LEN + 1];
    char dstPath[MAX_RENAME_PATH_LEN + 1];
};

struct SdReqBuf {
    ManagerId_e id;
    ReqType_e type;
    char buff[MAX_RW_BUFFER_SIZE];
    uint32_t size;
};
