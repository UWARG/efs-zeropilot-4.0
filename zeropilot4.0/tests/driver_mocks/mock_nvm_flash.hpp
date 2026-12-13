#pragma once

#include <gmock/gmock.h>
#include "nvm_flash_iface.hpp"
#include "nvm_flash_message.hpp"

class MockNvmFlash : public INvmFlash {
public:
	MOCK_METHOD(int, format, (), (override));
	MOCK_METHOD(int, mount, (), (override));
	MOCK_METHOD(int, init, (), (override));
	MOCK_METHOD(int, enqueue, (ManagerId_e caller, NvmOpType_e op, AbstractMessage *msg), (override));
	MOCK_METHOD(bool, poll, (ManagerId_e caller, NvmRxMsg *out), (override));
	MOCK_METHOD(void, ftlUpdate, (), (override));
};
