#include "mag_cal.hpp"
#include "zp_params.hpp"
#include "unit_conversions.hpp"

#include <cmath>

/*
 * Identity until calibrated, since MagCal can't assume any one board's distortion.
 *
 * For reference, the fit measured on the ZP4.0 MLX90393 bench unit was
 *   hardIron {-9.946797043, -25.11398367, 3.1675524} uT
 *   softIron diag {1.00266659, 1.35954797, 0.78919065}
 *   fieldStrength 53.5 uT
 */
static constexpr MagCalConstants_t DEFAULT_CAL_CONSTANTS = {
    {0.0f, 0.0f, 0.0f},

    {1.0f, 0.0f, 0.0f,
     0.0f, 1.0f, 0.0f,
     0.0f, 0.0f, 1.0f},

    50.0f, // nominal Earth field, which ranges roughly 25-65 uT
    // need to have default calibrations in ZPParams measured from outdoors
};

MagCal::MagCal(IMagnetometer *magDriver, IMathUtils *mathUtils)
    : magDriver(magDriver),
      mathUtils(mathUtils),
      constants(DEFAULT_CAL_CONSTANTS),
      state(MAG_CAL_STATE_IDLE),
      error(MAG_CAL_ERR_NONE),
      startMs(0),
      lastSampleMs(0),
      haveStartMs(false),
      sampleCount(0),
      normalMatrix{0},
      normalVector{0},
      axisMin{0},
      axisMax{0} {}

ZP_Error MagCal::update(MagData_t &data) {
    data.isNew = false;
    if (magDriver == nullptr) {
        return ZP_ERROR_NULLPTR;
    }

    MagData_t sample = {};
    ZP_Error status = magDriver->readData(sample);

    if (status != ZP_ERROR_OK || !sample.isNew) {
        return status;
    }

    float field[3] = {sample.x, sample.y, sample.z};

    // The fit models the distortion of the uncorrected field, so accumulate
    // before applying the correction.
    
    if (state == MAG_CAL_STATE_COLLECTING) {
        addSample(field, sample.timestamp);
    }

    applyCorrection(field);

    sample.x = field[0];
    sample.y = field[1];
    sample.z = field[2];

    ZP_Error headingStatus = calculateHeading(sample.x, sample.y, sample.heading);
    if (headingStatus != ZP_ERROR_OK) {
        return headingStatus;
    }
    
    data = sample;

    return ZP_ERROR_OK;
}

ZP_Error MagCal::calculateHeading(float x_microtesla, float y_microtesla, float &out_heading) {
    float yawOffsetDegrees = 0.0f;
    ZP_Error status = ZP_PARAM::get(ZP_PARAM_ID::MAG_YAW_OFFSET, yawOffsetDegrees);
    if (status != ZP_ERROR_OK) {
        return status;
    }

    // The magnetometer's axes are mirrored relative to the body, so the field
    // angle is taken as is and the mounting offset is subtracted. Using
    // atan2(-y, x) + offset gives a heading that turns the wrong way.
    float heading = ZP_UNITS::rad2deg(std::atan2(y_microtesla, x_microtesla));
    heading = std::fmod(heading - yawOffsetDegrees, 360.0f);
    if (heading < 0.0f) {
        heading += 360.0f;
    }
    if (heading >= 360.0f) {
        heading -= 360.0f;
    }
    out_heading = heading;
    return ZP_ERROR_OK;
}

ZP_Error MagCal::startCalibration() {
    if (state == MAG_CAL_STATE_COLLECTING) {
        return ZP_ERROR_BUSY;
    }

    resetAccumulators();
    error = MAG_CAL_ERR_NONE;
    state = MAG_CAL_STATE_COLLECTING;
    return ZP_ERROR_OK;
}

ZP_Error MagCal::cancelCalibration() {
    if (state != MAG_CAL_STATE_COLLECTING) {
        return ZP_ERROR_OK;
    }

    resetAccumulators();
    state = MAG_CAL_STATE_IDLE;
    return ZP_ERROR_OK;
}

ZP_Error MagCal::getStatus(MagCalStatus_t &outStatus) const {
    outStatus = {};
    outStatus.state = state;
    outStatus.error = error;
    outStatus.sampleCount = sampleCount;

    if (state != MAG_CAL_STATE_COLLECTING) {
        outStatus.progressPercent = (state == MAG_CAL_STATE_SUCCESS) ? 100 : 0;
        return ZP_ERROR_OK;
    }

    // The window opens on the first sample, so there is no progress to report
    // until one has landed.
    if (!haveStartMs) {
        outStatus.progressPercent = 0;
        return ZP_ERROR_OK;
    }

    const uint32_t ELAPSED = lastSampleMs - startMs;
    outStatus.progressPercent = (ELAPSED >= COLLECT_DURATION_MS)
                                    ? 100
                                    : static_cast<uint8_t>((ELAPSED * 100U) / COLLECT_DURATION_MS);
    return ZP_ERROR_OK;
}

ZP_Error MagCal::getConstants(MagCalConstants_t &outConstants) const {
    outConstants = constants;
    return ZP_ERROR_OK;
}

ZP_Error MagCal::setConstants(const MagCalConstants_t &newConstants) {
    constants = newConstants;
    error = MAG_CAL_ERR_NONE;
    state = MAG_CAL_STATE_IDLE;
    return ZP_ERROR_OK;
}

ZP_Error MagCal::resetToDefaults() {
    return setConstants(DEFAULT_CAL_CONSTANTS);
}

void MagCal::applyCorrection(float field[3]) const {
    const float CENTERED[3] = {
        field[0] - constants.hardIron[0],
        field[1] - constants.hardIron[1],
        field[2] - constants.hardIron[2],
    };

    for (uint8_t row = 0; row < 3; row++) {
        field[row] = constants.softIron[row * 3 + 0] * CENTERED[0] +
                     constants.softIron[row * 3 + 1] * CENTERED[1] +
                     constants.softIron[row * 3 + 2] * CENTERED[2];
    }
}

void MagCal::resetAccumulators() {
    for (uint8_t i = 0; i < 16; i++) {
        normalMatrix[i] = 0.0f;
    }
    for (uint8_t i = 0; i < 4; i++) {
        normalVector[i] = 0.0f;
    }
    for (uint8_t i = 0; i < 3; i++) {
        axisMin[i] = 1e9f;
        axisMax[i] = -1e9f;
    }
    sampleCount = 0;
    startMs = 0;
    lastSampleMs = 0;
    haveStartMs = false;
}

void MagCal::addSample(const float field[3], uint32_t nowMs) {
    if (state != MAG_CAL_STATE_COLLECTING) {
        return;
    }

    // The window is measured in sensor time rather than against a clock this
    // class does not own, so it opens on the first sample.
    if (!haveStartMs) {
        startMs = nowMs;
        haveStartMs = true;
    }
    lastSampleMs = nowMs;

    const float X = field[0];
    const float Y = field[1];
    const float Z = field[2];
    const float R2 = X * X + Y * Y + Z * Z;

    normalMatrix[0] += X * X;
    normalMatrix[1] += X * Y;
    normalMatrix[2] += X * Z;
    normalMatrix[3] += X;

    normalMatrix[4] += X * Y;
    normalMatrix[5] += Y * Y;
    normalMatrix[6] += Y * Z;
    normalMatrix[7] += Y;

    normalMatrix[8] += X * Z;
    normalMatrix[9] += Y * Z;
    normalMatrix[10] += Z * Z;
    normalMatrix[11] += Z;

    normalMatrix[12] += X;
    normalMatrix[13] += Y;
    normalMatrix[14] += Z;
    normalMatrix[15] += 1.0f;

    normalVector[0] += X * R2;
    normalVector[1] += Y * R2;
    normalVector[2] += Z * R2;
    normalVector[3] += R2;

    if (X < axisMin[0]) axisMin[0] = X;
    if (X > axisMax[0]) axisMax[0] = X;
    if (Y < axisMin[1]) axisMin[1] = Y;
    if (Y > axisMax[1]) axisMax[1] = Y;
    if (Z < axisMin[2]) axisMin[2] = Z;
    if (Z > axisMax[2]) axisMax[2] = Z;

    sampleCount++;

    if (nowMs - startMs < COLLECT_DURATION_MS) {
        return;
    }

    state = (solve() == ZP_ERROR_OK) ? MAG_CAL_STATE_SUCCESS : MAG_CAL_STATE_FAILED;
}

ZP_Error MagCal::solve() {
    if (sampleCount < MIN_SAMPLES) {
        error = MAG_CAL_ERR_TOO_FEW_SAMPLES;
        return ZP_ERROR_INVALID_DATA;
    }

    float radius[3];
    for (uint8_t i = 0; i < 3; i++) {
        radius[i] = 0.5f * (axisMax[i] - axisMin[i]);
    }

    float radiusMax = radius[0];
    for (uint8_t i = 1; i < 3; i++) {
        if (radius[i] > radiusMax) radiusMax = radius[i];
    }

    if (radiusMax < MIN_AXIS_SPAN_UT ||
        radius[0] < MIN_SPAN_RATIO * radiusMax ||
        radius[1] < MIN_SPAN_RATIO * radiusMax ||
        radius[2] < MIN_SPAN_RATIO * radiusMax) {
        error = MAG_CAL_ERR_POOR_COVERAGE;
        return ZP_ERROR_INVALID_DATA;
    }

    if (mathUtils == nullptr) {
        error = MAG_CAL_ERR_SINGULAR;
        return ZP_ERROR_NULLPTR;
    }

    // matrixInverse may overwrite its input. That is safe here because
    // startCalibration() rebuilds the accumulators before the next fit.
    float inverse[16];
    if (mathUtils->matrixInverse(normalMatrix, 4, inverse) != ZP_ERROR_OK) {
        error = MAG_CAL_ERR_SINGULAR;
        return ZP_ERROR_INVALID_DATA;
    }

    float beta[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    for (uint8_t row = 0; row < 4; row++) {
        for (uint8_t col = 0; col < 4; col++) {
            beta[row] += inverse[row * 4 + col] * normalVector[col];
        }
    }

    // beta = [2b, |B|^2 - |b|^2], NXP AN4246
    const float BX = 0.5f * beta[0];
    const float BY = 0.5f * beta[1];
    const float BZ = 0.5f * beta[2];
    const float FIELD_SQUARED = beta[3] + BX * BX + BY * BY + BZ * BZ;

    if (FIELD_SQUARED <= 0.0f) {
        error = MAG_CAL_ERR_IMPLAUSIBLE_FIELD;
        return ZP_ERROR_RANGE;
    }

    const float FIELD = sqrtf(FIELD_SQUARED);
    if (FIELD < MIN_FIELD_UT || FIELD > MAX_FIELD_UT) {
        error = MAG_CAL_ERR_IMPLAUSIBLE_FIELD;
        return ZP_ERROR_RANGE;
    }

    constants.hardIron[0] = BX;
    constants.hardIron[1] = BY;
    constants.hardIron[2] = BZ;
    constants.fieldStrength = FIELD;

    const float RADIUS_MEAN = (radius[0] + radius[1] + radius[2]) / 3.0f;
    for (uint8_t i = 0; i < 9; i++) {
        constants.softIron[i] = 0.0f;
    }
    constants.softIron[0] = RADIUS_MEAN / radius[0];
    constants.softIron[4] = RADIUS_MEAN / radius[1];
    constants.softIron[8] = RADIUS_MEAN / radius[2];

    error = MAG_CAL_ERR_NONE;
    return ZP_ERROR_OK;
}
