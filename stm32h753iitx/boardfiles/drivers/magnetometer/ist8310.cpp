/**
 * @file ist8310.cpp
 * @brief I2C driver for the iSentek IST8310 three-axis magnetometer.
 */
#include "ist8310.hpp"
#include "utils.hpp"

namespace {
    constexpr uint32_t kI2cTimeoutMilliseconds = 100U;
    constexpr uint32_t kResetDelayMilliseconds = 50U;
    constexpr uint32_t kConversionTimeoutMilliseconds = 100U;
    constexpr uint32_t kTransferTimeoutMilliseconds = 100U;
}  // namespace

Ist8310::Ist8310(I2C_HandleTypeDef *i2c, uint8_t address)
    : i2c_handle(i2c),
      address(address),
      ready(false),
      state(ReadState_e::Idle),
      sample_ready(false),
      pending_error(0U),
      conversion_start_ms(0U),
      transfer_start_ms(0U),
      status_buffer(0U),
      tx_buffer{0},
      rx_buffer{0},
      mag_data{} {}

ZP_Error Ist8310::init() {
    ready = false;

    if (i2c_handle == nullptr) {
        return ZP_ERROR_NULLPTR;
    }

    ZP_Error error = probe();
    if (error != ZP_ERROR_OK) {
        return error;
    }

    error = writeRegister(REG_CONTROL2, SOFT_RESET);
    if (error != ZP_ERROR_OK) {
        return error;
    }
    HAL_Delay(kResetDelayMilliseconds);

    uint8_t who_am_i = 0U;
    error = readRegister(REG_WHO_AM_I, &who_am_i);
    if (error != ZP_ERROR_OK) {
        return error;
    }
    if (who_am_i != WHO_AM_I_VALUE) {
        return ZP_ERROR_INVALID_DATA;
    }

    error = configure();
    if (error != ZP_ERROR_OK) {
        return error;
    }

    state = ReadState_e::Idle;
    sample_ready = false;
    pending_error = 0U;
    mag_data = {};
    ready = true;
    return ZP_ERROR_OK;
}

ZP_Error Ist8310::readData(MagData_t &data) {
    if (!ready) {
        mag_data.isNew = false;
        data = mag_data;
        return ZP_ERROR_NOT_READY;
    }

    ZP_Error error(pending_error);
    pending_error = 0U;

    if (sample_ready) {
        sample_ready = false;
        decode();
        mag_data.isNew = true;
    } else {
        mag_data.isNew = false;
    }

    switch (state) {
        case ReadState_e::Idle:
            error |= startMeasurement();
            break;

        case ReadState_e::PollStatus:
            // Retry once per readData() call without extending the conversion timeout.
            if (HAL_GetTick() - conversion_start_ms >= kConversionTimeoutMilliseconds) {
                state = ReadState_e::Idle;
                error |= ZP_ERROR_TIMEOUT;
            } else {
                error |= startRegisterRead(REG_STATUS1);
            }
            break;

        case ReadState_e::ReadMeasurement:
            error |= startRegisterRead(REG_DATA_X_LOW);
            break;

        case ReadState_e::StartTx:
        case ReadState_e::StatusPointerTx:
        case ReadState_e::StatusRx:
        case ReadState_e::PointerTx:
        case ReadState_e::DataRx:
            // A transfer is in flight. If it has not finished in time, the bus is
            // stuck (the HAL can stay busy forever), so reset the peripheral and retry.
            if (HAL_GetTick() - transfer_start_ms > kTransferTimeoutMilliseconds) {
                error |= resetBus();
                state = ReadState_e::Idle;
                error |= ZP_ERROR_TIMEOUT;
            }
            break;
    }

    data = mag_data;
    return error;
}

ZP_Error Ist8310::getAddress(uint8_t *out_address) const {
    if (out_address == nullptr) {
        return ZP_ERROR_NULLPTR;
    }
    *out_address = address;
    return ZP_ERROR_OK;
}

ZP_Error Ist8310::isReady(bool &out_ready) const {
    out_ready = ready;
    return ZP_ERROR_OK;
}

ZP_Error Ist8310::probe() {
    constexpr uint8_t kCandidateAddresses[] = {0x0E, 0x0C, 0x0D, 0x0F};

    const uint8_t preferred_address = address;
    uint8_t who_am_i = 0U;
    if (readRegister(REG_WHO_AM_I, &who_am_i) == ZP_ERROR_OK && who_am_i == WHO_AM_I_VALUE) {
        return ZP_ERROR_OK;
    }

    for (uint8_t candidate : kCandidateAddresses) {
        if (candidate == preferred_address) {
            continue;
        }

        address = candidate;

        who_am_i = 0U;
        if (readRegister(REG_WHO_AM_I, &who_am_i) == ZP_ERROR_OK && who_am_i == WHO_AM_I_VALUE) {
            return ZP_ERROR_OK;
        }
    }

    address = DEFAULT_ADDRESS;
    return ZP_ERROR_EXT_API | ZP_ERROR_NACK;
}

ZP_Error Ist8310::configure() {
    ZP_Error error = writeRegister(REG_AVERAGE_CONTROL, AVERAGE16);
    if (error != ZP_ERROR_OK) {
        return error;
    }
    return writeRegister(REG_PULSE_DURATION_CONTROL, NORMAL_PULSE_DIRECTION);
}

ZP_Error Ist8310::startMeasurement() {
    tx_buffer[0] = REG_CONTROL1;
    tx_buffer[1] = SINGLE_MEASUREMENT;
    transfer_start_ms = HAL_GetTick();
    state = ReadState_e::StartTx;

    const ZP_Error status = halToZpError(HAL_I2C_Master_Transmit_IT(
        i2c_handle, static_cast<uint16_t>(address) << 1U, tx_buffer, 2U));
    if (status != ZP_ERROR_OK) {
        state = ReadState_e::Idle;
    }
    return status;
}

ZP_Error Ist8310::startRegisterRead(IST8310_Register_e reg) {
    tx_buffer[0] = reg;
    transfer_start_ms = HAL_GetTick();
    state = reg == REG_STATUS1 ? ReadState_e::StatusPointerTx : ReadState_e::PointerTx;

    const ZP_Error status = halToZpError(HAL_I2C_Master_Transmit_IT(
        i2c_handle, static_cast<uint16_t>(address) << 1U, tx_buffer, 1U));
    if (status != ZP_ERROR_OK) {
        state = ReadState_e::Idle;
    }
    return status;
}

ZP_Error Ist8310::resetBus() {
    ZP_Error error = halToZpError(HAL_I2C_DeInit(i2c_handle));
    error |= halToZpError(HAL_I2C_Init(i2c_handle));
    return error;
}

void Ist8310::masterTxCpltCallback() {
    switch (state) {
        case ReadState_e::StartTx:
            conversion_start_ms = HAL_GetTick();
            state = ReadState_e::PollStatus;
            break;

        case ReadState_e::StatusPointerTx:
        case ReadState_e::PointerTx: {
            const bool reading_status = state == ReadState_e::StatusPointerTx;
            state = reading_status ? ReadState_e::StatusRx : ReadState_e::DataRx;
            if (HAL_I2C_Master_Receive_IT(i2c_handle,
                                          static_cast<uint16_t>(address) << 1U,
                                          reading_status ? &status_buffer : rx_buffer,
                                          reading_status ? 1U : DATA_BYTES) != HAL_OK) {
                state = ReadState_e::Idle;
                pending_error |= (ZP_ERROR_EXT_API | ZP_ERROR_FAIL).raw();
            }
            break;
        }

        default:
            break;
    }
}

void Ist8310::masterRxCpltCallback() {
    if (state == ReadState_e::StatusRx) {
        state = (status_buffer & STATUS_DATA_READY) != 0U ? ReadState_e::ReadMeasurement : ReadState_e::PollStatus;
    } else if (state == ReadState_e::DataRx) {
        sample_ready = true;
        state = ReadState_e::Idle;
    }
}

void Ist8310::errorCallback() {
    // The bus can be shared, so only react when one of our transfers is in flight
    if (state != ReadState_e::StartTx && state != ReadState_e::StatusPointerTx &&
        state != ReadState_e::StatusRx && state != ReadState_e::PointerTx &&
        state != ReadState_e::DataRx) {
        return;
    }

    if ((HAL_I2C_GetError(i2c_handle) & HAL_I2C_ERROR_AF) != 0U) {
        pending_error |= (ZP_ERROR_EXT_API | ZP_ERROR_NACK).raw();
    } else {
        pending_error |= (ZP_ERROR_EXT_API | ZP_ERROR_FAIL).raw();
    }
    state = ReadState_e::Idle;
}

void Ist8310::decode() {
    // Little endian pairs, 2's complement: X_L X_H Y_L Y_H Z_L Z_H
    const int16_t raw_x = static_cast<int16_t>((rx_buffer[1] << 8U) | rx_buffer[0]);
    const int16_t raw_y = static_cast<int16_t>((rx_buffer[3] << 8U) | rx_buffer[2]);
    const int16_t raw_z = static_cast<int16_t>((rx_buffer[5] << 8U) | rx_buffer[4]);

    mag_data.rawX = raw_x;
    mag_data.rawY = raw_y;
    mag_data.rawZ = raw_z;
    mag_data.x = static_cast<float>(raw_x) * MICROTESLA_PER_LSB;
    mag_data.y = static_cast<float>(raw_y) * MICROTESLA_PER_LSB;
    mag_data.z = static_cast<float>(raw_z) * MICROTESLA_PER_LSB;
    mag_data.timestamp = HAL_GetTick();
    mag_data.isNew = true;
}

I2C_HandleTypeDef *Ist8310::getI2C() {
    return i2c_handle;
}

ZP_Error Ist8310::writeRegister(uint8_t reg, uint8_t value) {
    return halToZpError(HAL_I2C_Mem_Write(
        i2c_handle, static_cast<uint16_t>(address) << 1U, reg,
        I2C_MEMADD_SIZE_8BIT, &value, 1U, kI2cTimeoutMilliseconds));
}

ZP_Error Ist8310::readRegister(uint8_t reg, uint8_t *value) const {
    return readRegisters(reg, value, 1U);
}

ZP_Error Ist8310::readRegisters(uint8_t reg, uint8_t *data, uint16_t length) const {
    if (data == nullptr) {
        return ZP_ERROR_NULLPTR;
    }
    if (length == 0U) {
        return ZP_ERROR_INVALID_ARG;
    }
    return halToZpError(HAL_I2C_Mem_Read(
        i2c_handle, static_cast<uint16_t>(address) << 1U, reg,
        I2C_MEMADD_SIZE_8BIT, data, length, kI2cTimeoutMilliseconds));
}
