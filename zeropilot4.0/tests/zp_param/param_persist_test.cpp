#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include <map>
#include <string>
#include "mock_filesystem.hpp"
#include "param_persist.hpp"
#include "zp_params.hpp"

using ::testing::_;
using ::testing::NiceMock;
using ::testing::Return;
using ::testing::InSequence;
using ::testing::StrEq;
using ::testing::AtLeast;

class ParamPersistTest : public ::testing::Test {
protected:
    std::map<std::string, std::string> disk;
    std::string openPath;

    NiceMock<MockFileSystem> mockFileSystem;
    ParamPersist persist = ParamPersist(&mockFileSystem);

    void SetUp() override {
        ON_CALL(mockFileSystem, available()).WillByDefault(Return(true));
        ON_CALL(mockFileSystem, open(_, _, _)).WillByDefault(
            [this](File* fp, const char* path, const char* mode) {
                openPath = path;
                disk[path]=""; // assume mode="w", truncate
                return ZP_ERROR_OK;
            });
        ON_CALL(mockFileSystem, write(_, _, _, _, _, _)).WillByDefault(
            [this](ManagerId_e id, File* fp, const void* buff, uint32_t bytesToWrite, uint32_t* bytesWritten, ReqOptions_e options) {
                disk[openPath].append(reinterpret_cast<const char*>(buff), bytesToWrite);
                return ZP_ERROR_OK;
            });
        ON_CALL(mockFileSystem, sync(_, _, _)).WillByDefault(Return(ZP_ERROR_OK));
        ON_CALL(mockFileSystem, close(_, _, _)).WillByDefault(Return(ZP_ERROR_OK));
        ON_CALL(mockFileSystem, rename(_, _, _, _)).WillByDefault(
            [this](ManagerId_e id, const char* srcPath, const char* dstPath, ReqOptions_e options) {
                auto it = disk.find(srcPath);
                if (it == disk.end()) {
                    return ZP_ERROR_FAIL | ZP_ERROR_EXT_API;
                }
                disk[dstPath]=std::move(it->second);
                disk.erase(it);
                return ZP_ERROR_OK;
            });
    }

    void TearDown() override {
        (void) persist.detach();
    }
};

TEST_F(ParamPersistTest, BasicPersistTest) {
    // Checks that serialized records match latest state
    ASSERT_EQ(ZP_PARAM::init(), ZP_ERROR_OK);
    ASSERT_EQ(ZP_ERROR_OK, ZP_PARAM::setParamById("SERVO1_TRIM", 1234));
    ASSERT_EQ(persist.flush(), ZP_ERROR_OK);
    const std::string& result = disk[ParamPersist::ACTIVE_PATH];
    std::size_t index=0;
    std::size_t commaIndex;
    std::size_t newLineIndex;
    Param_t* param = nullptr;
    for (uint16_t i = 0; i < ZP_PARAM::getCount(); i++) {
        ASSERT_LE(index, result.size());
        ASSERT_EQ(ZP_PARAM::getParamByIndex(i, param), ZP_ERROR_OK);
        commaIndex = result.find(',', index);
        ASSERT_NE(commaIndex, std::string::npos);
        newLineIndex = result.find('\n', index);
        ASSERT_NE(newLineIndex, std::string::npos);
        ASSERT_LE(commaIndex+1, newLineIndex);

        std::string name = result.substr(index, commaIndex - index);
        float value = std::stof(result.substr(commaIndex+1, newLineIndex-commaIndex-1));
        ASSERT_EQ(name, std::string(param->paramId));
        ASSERT_EQ(value, param->paramValue);
        index = newLineIndex + 1;
    }
    ASSERT_EQ(index, result.size());
}

TEST_F(ParamPersistTest, AtomicWriteTest) {
    // Checks that atomicWrite ordering is correct
    ASSERT_EQ(ZP_PARAM::init(), ZP_ERROR_OK);
    {
        InSequence seq;
        EXPECT_CALL(mockFileSystem, open(_, StrEq(ParamPersist::TEMP_PATH), _)).WillRepeatedly(Return(ZP_ERROR_OK));
        EXPECT_CALL(mockFileSystem, write(_, _, _, _, _, _)).Times(AtLeast(1)).WillRepeatedly(Return(ZP_ERROR_OK));
        EXPECT_CALL(mockFileSystem, sync(_, _, _)).WillRepeatedly(Return(ZP_ERROR_OK));
        EXPECT_CALL(mockFileSystem, close(_, _, _)).WillRepeatedly(Return(ZP_ERROR_OK));
        EXPECT_CALL(mockFileSystem, rename(_, StrEq(ParamPersist::TEMP_PATH), StrEq(ParamPersist::ACTIVE_PATH), _)).WillRepeatedly(Return(ZP_ERROR_OK));
    }
    EXPECT_CALL(mockFileSystem, open(_, StrEq(ParamPersist::ACTIVE_PATH), _)).Times(0);
    ASSERT_EQ(persist.flush(), ZP_ERROR_OK);
}

TEST_F(ParamPersistTest, NonFatalPersistFailure) {
    // If an error is encountered during persistence, ZP_PARAM::get still returns the requested value
    ASSERT_EQ(ZP_PARAM::init(), ZP_ERROR_OK);
    EXPECT_CALL(mockFileSystem, available()).WillRepeatedly(Return(false)); // force error condition
    ASSERT_EQ(ZP_ERROR_OK, ZP_PARAM::setParamById("SERVO1_TRIM", 1234));
    ASSERT_EQ(persist.flush(), ZP_ERROR_NOT_READY);
    float output;
    ASSERT_EQ(ZP_PARAM::get(ZP_PARAM_ID::SERVO1_TRIM, output), ZP_ERROR_OK);
    ASSERT_EQ(output, 1234);
}

enum class FailStep { Open, Write, Sync, Close };
class ParamPersistFailStepTest
    : public ParamPersistTest,
      public ::testing::WithParamInterface<FailStep> {};

TEST_P(ParamPersistFailStepTest, PreCommitFailureLeavesFileIntact) {
    // If an error at any step prevents a successful commit, previous contents are left intact
    ASSERT_EQ(ZP_PARAM::init(), ZP_ERROR_OK);
    disk[ParamPersist::ACTIVE_PATH] = "<intact>";

    constexpr ZP_Error err = ZP_ERROR_FAIL | ZP_ERROR_EXT_API;
    switch (GetParam()) {
        case FailStep::Open:
            EXPECT_CALL(mockFileSystem, open(_, _, _)).WillOnce(Return(err));
            break;
        case FailStep::Write:
            EXPECT_CALL(mockFileSystem, write(_, _, _, _, _, _)).WillOnce(Return(err));
            break;
        case FailStep::Sync:
            EXPECT_CALL(mockFileSystem, sync(_, _, _)).WillOnce(Return(err));
            break;
        case FailStep::Close:
            EXPECT_CALL(mockFileSystem, close(_, _, _)).WillOnce(Return(err));
            break;
    }
    EXPECT_CALL(mockFileSystem, rename(_, _, _, _)).Times(0);

    EXPECT_NE(persist.flush(), ZP_ERROR_OK);
    EXPECT_EQ(disk[ParamPersist::ACTIVE_PATH], "<intact>");
}

INSTANTIATE_TEST_SUITE_P(ParamPersistTest, ParamPersistFailStepTest,
    ::testing::Values(FailStep::Open, FailStep::Write, FailStep::Sync, FailStep::Close));

TEST_F(ParamPersistTest, UpdateTriggersPersist) {
    // Persist is flagged as dirty upon param update, then cleared by tick()
    ASSERT_EQ(ZP_PARAM::init(), ZP_ERROR_OK);
    ASSERT_EQ(ZP_ERROR_OK, persist.attach());
    EXPECT_CALL(mockFileSystem, write(_, _, _, _, _, _)).Times(AtLeast(1));

    ASSERT_EQ(ZP_ERROR_OK, ZP_PARAM::setParamById("SERVO1_TRIM", 1234));
    EXPECT_TRUE(persist.isDirty());
    ASSERT_EQ(ZP_ERROR_OK, persist.tick());
    EXPECT_FALSE(persist.isDirty());
}

TEST_F(ParamPersistTest, FailedUpdateTriggersNoPersist) {
    // No persist happens if the param update fails
    ASSERT_EQ(ZP_PARAM::init(), ZP_ERROR_OK);
    ASSERT_EQ(ZP_ERROR_OK, persist.attach());
    EXPECT_CALL(mockFileSystem, write(_, _, _, _, _, _)).Times(0);

    EXPECT_NE(ZP_ERROR_OK, ZP_PARAM::setParamById("FAKE_PARAM", 1.0f));
    EXPECT_FALSE(persist.isDirty());
    ASSERT_EQ(ZP_ERROR_OK, persist.tick());  // clean -> no write
}

TEST(ParamPersistSerialize, ValueRoundTrip) {
    // Check that values survive round-trip serialization
    const float cases[] = {
        0.0f, -0.0f, 1.0f, -1.0f, 0.0025f, 0.123456789f,
        3.4028235e38f,
        1.1754944e-38f,
        1e-40f,
        -45.678f, 123456.78f,
    };
    for (float v : cases) {
        Param_t p{};
        std::strncpy(p.paramId, "TEST", sizeof(p.paramId));
        p.paramValue = v;
        char buf[64];
        uint32_t n = ParamPersist::serializeLine(&p,buf,64);
        ASSERT_GT(n, 0u);
        const char* comma = std::strchr(buf, ',');
        ASSERT_NE(comma, nullptr);
        float parsed = std::strtof(comma + 1, nullptr);
        EXPECT_EQ(parsed, v) << "failed for " << v;
    }
}