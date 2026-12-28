// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Humanplus Intelligent Robotics Technology Co.,Ltd. All rights reserved.

#include "movesense/Simou3CameraSettings.h"

#include "Simou3Internal.h"
#include "Simou3Log.h"

#include <cmath>
#include <cstring>

#define CMD_TYPE_GET_CAMERA_TYPE 0x0019
#define CMD_TYPE_GET_DEPTH_UNIT 0x001C
#define CMD_TYPE_SET_DUAL_EXPOSURE_ENABLED 0x2073
#define CMD_TYPE_GET_DUAL_EXPOSURE_ENABLED 0x2074
#define CMD_TYPE_SET_DUAL_EXPOSURE_CONFIG 0x2075
#define CMD_TYPE_GET_DUAL_EXPOSURE_CONFIG 0x2076

#define CMD_TYPE_SET_IP 0x0009
#define CMD_TYPE_GET_IP 0x000A
#define CMD_TYPE_GET_MAC 0x000C


#define CMD_TYPE_GET_APP_VERSION 0x0010

#define CMD_TYPE_SET_CAMERA_SN 0x0011
#define CMD_TYPE_GET_CAMERA_SN 0x0012
#define CMD_TYPE_GET_FPGA_VERSION 0x0014
#define CMD_TYPE_GET_HARDWARE_VERSION 0x0016
#define CMD_TYPE_GET_PRODUCT_MODEL_VERSION 0x0018

#define CMD_TYPE_AE_SWITCH_STEREO 0x2021
#define CMD_TYPE_AE_DESIRED_BIN_STEREO 0x2022
#define CMD_TYPE_SET_EXPOSURE_STEREO 0x2023
#define CMD_TYPE_GET_EXPOSURE_STEREO 0x2024
#define CMD_TYPE_SET_GAIN_STEREO 0x2025
#define CMD_TYPE_GET_GAIN_STEREO 0x2026
#define CMD_TYPE_GET_AE_DESIRED_BIN_STEREO 0x2027

#define CMD_TYPE_SET_MAX_EXPOSURE_STEREO 0x2028
#define CMD_TYPE_SET_MIN_EXPOSURE_STEREO 0x2029
#define CMD_TYPE_SET_MAX_GAIN_STEREO 0x202A
#define CMD_TYPE_SET_MIN_GAIN_STEREO 0x202B
#define CMD_TYPE_GET_MAX_EXPOSURE_STEREO 0x202C
#define CMD_TYPE_GET_MIN_EXPOSURE_STEREO 0x202D
#define CMD_TYPE_GET_MAX_GAIN_STEREO 0x202E
#define CMD_TYPE_GET_MIN_GAIN_STEREO 0x202F

#define CMD_TYPE_AE_SWITCH_RGB 0x2041
#define CMD_TYPE_AE_DESIRED_BIN_RGB 0x2042
#define CMD_TYPE_SET_EXPOSURE_RGB 0x2043
#define CMD_TYPE_GET_EXPOSURE_RGB 0x2044
#define CMD_TYPE_SET_GAIN_RGB 0x2045
#define CMD_TYPE_GET_GAIN_RGB 0x2046
#define CMD_TYPE_GET_AE_DESIRED_BIN_RGB 0x2047

#define CMD_TYPE_SET_MAX_EXPOSURE_RGB 0x2048
#define CMD_TYPE_SET_MIN_EXPOSURE_RGB 0x204A
#define CMD_TYPE_SET_MAX_GAIN_RGB 0x204C
#define CMD_TYPE_SET_MIN_GAIN_RGB 0x204E
#define CMD_TYPE_GET_MAX_EXPOSURE_RGB 0x2049
#define CMD_TYPE_GET_MIN_EXPOSURE_RGB 0x204B
#define CMD_TYPE_GET_MAX_GAIN_RGB 0x204D
#define CMD_TYPE_GET_MIN_GAIN_RGB 0x204F

#define CMD_TYPE_SET_DEPTH_DOWNSAMPLE 0x2061
#define CMD_TYPE_SET_DOWNSAMPLE_MODE 0x206D
#define CMD_TYPE_SET_RGB_DOWNSAMPLE 0x2063
#define CMD_TYPE_SET_STEREO_DOWNSAMPLE 0x2069
#define CMD_TYPE_SET_CHUNK_SIZE 0x206B

#define CMD_TYPE_SET_FRAME_RATE 0x3005
#define CMD_TYPE_GET_FRAME_RATE 0x3006
#define CMD_TYPE_SET_TRIGGER_MODE 0x3008
#define CMD_TYPE_GET_TRIGGER_MODE 0x3009
#define CMD_TYPE_SET_TRIGGER_OUT 0x300A
#define CMD_TYPE_GET_TRIGGER_OUT 0x300B
#define CMD_TYPE_TRIGGER_FRAME 0x300C

#define CMD_TYPE_SET_STEREO_CALIB_DATA 0x4001
#define CMD_TYPE_GET_STEREO_CALIB_DATA 0x4002
#define CMD_TYPE_SET_RGB_CALIB_DATA 0x4003
#define CMD_TYPE_GET_RGB_CALIB_DATA 0x4004

#define CMD_TYPE_SET_ROI 0x2071
#define CMD_TYPE_GET_ROI 0x2072

#define CMD_TYPE_SET_COLOR_ADJUST_STEREO 0x2031
#define CMD_TYPE_GET_COLOR_ADJUST_STEREO 0x2032
#define CMD_TYPE_SET_COLOR_ADJUST_RGB 0x2051
#define CMD_TYPE_GET_COLOR_ADJUST_RGB 0x2052
#define CMD_TYPE_SET_SHARPEN_STEREO 0x2033
#define CMD_TYPE_GET_SHARPEN_STEREO 0x2034
#define CMD_TYPE_SET_SHARPEN_RGB 0x2053
#define CMD_TYPE_GET_SHARPEN_RGB 0x2054
#define CMD_TYPE_SET_WB_AUTO_STEREO 0x2035
#define CMD_TYPE_GET_WB_AUTO_STEREO 0x2036
#define CMD_TYPE_SET_WB_AUTO_RGB 0x2055
#define CMD_TYPE_GET_WB_AUTO_RGB 0x2056
#define CMD_TYPE_SET_WB_GAIN_STEREO 0x2037
#define CMD_TYPE_GET_WB_GAIN_STEREO 0x2038
#define CMD_TYPE_SET_WB_GAIN_RGB 0x2057
#define CMD_TYPE_GET_WB_GAIN_RGB 0x2058

#define CMD_TYPE_SET_DOE_POWER 0x5001
#define CMD_TYPE_GET_DOE_POWER 0x5002

#define CMD_TYPE_SET_REGISTRATION_SWITCH 0x7002
#define CMD_TYPE_GET_REGISTRATION_SWITCH 0x7007

namespace movesense {

static constexpr unsigned short kSetModelType = 0x2081;
static constexpr unsigned short kGetModelType = 0x2082;

namespace {

void PackImuIntrinsics(const calib::ImuCalibration& imu, float* values)
{
    memcpy(values, imu.accelM, 9 * sizeof(float));
    memcpy(values + 9, imu.gyroM, 9 * sizeof(float));
    memcpy(values + 18, imu.gyroA, 9 * sizeof(float));
    memcpy(values + 27, imu.gyroC, 9 * sizeof(float));
}

bool IsCalibrationRotation(const float* matrix)
{
    for (int row = 0; row < 3; row++) {
        for (int col = 0; col < 3; col++) {
            double dot = 0.0;
            for (int index = 0; index < 3; index++) {
                dot += static_cast<double>(matrix[row * 3 + index]) * matrix[col * 3 + index];
            }
            if (!std::isfinite(dot) || std::fabs(dot - (row == col ? 1.0 : 0.0)) > 1e-3) {
                return false;
            }
        }
    }
    const double determinant = static_cast<double>(matrix[0]) * (matrix[4] * matrix[8] - matrix[5] * matrix[7]) -
                               static_cast<double>(matrix[1]) * (matrix[3] * matrix[8] - matrix[5] * matrix[6]) +
                               static_cast<double>(matrix[2]) * (matrix[3] * matrix[7] - matrix[4] * matrix[6]);
    return std::isfinite(determinant) && std::fabs(determinant - 1.0) <= 1e-3;
}

bool IsValidImuIntrinsics(const float* values)
{
    for (int index = 0; index < calib::kImuIntrinsicsFloats; index++) {
        if (!std::isfinite(values[index])) {
            return false;
        }
    }
    for (int matrixIndex = 0; matrixIndex < 2; matrixIndex++) {
        const float* matrix = values + matrixIndex * 9;
        const double minimum = matrixIndex == 0 ? 0.95 : 0.90;
        const double maximum = matrixIndex == 0 ? 1.05 : 1.10;
        for (int row = 0; row < 3; row++) {
            for (int col = 0; col < 3; col++) {
                const double value = matrix[row * 3 + col];
                if ((row == col && (value < minimum || value > maximum)) || (col > row && value != 0.0) || (row > col && std::fabs(value) > 0.05)) {
                    return false;
                }
            }
        }
    }
    for (int index = 18; index < 27; index++) {
        if (std::fabs(values[index]) > 0.02) {
            return false;
        }
    }
    const float* rotation = values + 27;
    const double cosine = (static_cast<double>(rotation[0]) + rotation[4] + rotation[8] - 1.0) / 2.0;
    return IsCalibrationRotation(rotation) && cosine >= std::cos(2.0 * 3.14159265358979323846 / 180.0);
}

bool IsValidImuSegment(const float* values)
{
    for (int index = 0; index < calib::kImuSegmentFloats; index++) {
        if (!std::isfinite(values[index])) {
            return false;
        }
    }
    return values[0] > 0.0f && values[1] > 0.0f && values[2] > 0.0f && values[3] > 0.0f && IsCalibrationRotation(values + 5);
}

unsigned clampIspLevel(unsigned v)
{
    return (v > kIspLevelMax) ? kIspLevelMax : v;
}

float clampIspWbGain(float v)
{
    if (!(v > kIspWbGainMin)) {
        return kIspWbGainMin;
    }
    if (v > kIspWbGainMax) {
        return kIspWbGainMax;
    }
    return v;
}

constexpr auto kReconnectInterval = std::chrono::seconds(8);

} // namespace

Simou3CameraSettings::Simou3CameraSettings(std::string ip, int port) : mIP(ip), mPort(port) {}

int Simou3CameraSettings::connectToCamera()
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    mAutoReconnect = mSock.connectTcp(mIP, mPort);
    mNextReconnect = std::chrono::steady_clock::time_point();
    return mAutoReconnect ? 1 : -1;
}
int Simou3CameraSettings::disconnectCamera()
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    mAutoReconnect = false;
    mSock.closeSock();
    return 0;
}

int Simou3CameraSettings::setTriggerMode(int mode)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    if (mode != kTriggerModeAuto && mode != kTriggerModeSoft && mode != kTriggerModeExternal) {
        return SIMOU3_ERR_TRIGGER_MODE_INVALID;
    }

    unsigned short cmdType = CMD_TYPE_SET_TRIGGER_MODE;
    unsigned short cmdLen = sizeof(int);
    int ret = sendCmd(cmdType, cmdLen, &mode);
    if (ret <= 0) {
        return ret;
    }

    int current = -1;
    ret = mSock.recvBlock(&current, cmdLen);
    if (ret <= 0) {
        return ret;
    }
    if (current != mode) {
        return SIMOU3_ERR_TRIGGER_REJECTED;
    }
    return ret;
}
int Simou3CameraSettings::getTriggerMode(int& mode)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    return ReadTriggerMode(mode);
}

int Simou3CameraSettings::ReadTriggerMode(int& mode)
{
    unsigned short cmdType = CMD_TYPE_GET_TRIGGER_MODE;
    unsigned short cmdLen = sizeof(int);
    int ret = sendGetCmd(cmdType, cmdLen);
    if (ret <= 0) {
        return ret;
    }

    ret = mSock.recvBlock(&mode, cmdLen);
    return ret;
}

int Simou3CameraSettings::getCameraType(int& type)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    unsigned short cmdType = CMD_TYPE_GET_CAMERA_TYPE;
    unsigned short cmdLen = sizeof(unsigned);
    int ret = sendGetCmd(cmdType, cmdLen);
    if (ret <= 0) {
        return ret;
    }

    ret = mSock.recvBlock(&type, cmdLen);
    return ret;
}

int Simou3CameraSettings::setModelType(ModelType type)
{
    if (type != ModelType::Detection && type != ModelType::Segmentation) {
        return SIMOU3_ERR_CONFIG_INVALID;
    }
    int32_t words[2] = { 0, static_cast<int32_t>(type) };
    const int result = ExchangeParameter(kSetModelType, reinterpret_cast<unsigned char*>(words), sizeof(words));
    if (result > 0 && words[1] != static_cast<int32_t>(type)) {
        return SIMOU3_ERR_CONFIG_APPLY_FAILED;
    }
    return result;
}

int Simou3CameraSettings::getModelType(ModelType& type)
{
    int32_t words[2] = {};
    const int result = ExchangeParameter(kGetModelType, reinterpret_cast<unsigned char*>(words), sizeof(words));
    if (result > 0) {
        const auto current = static_cast<ModelType>(words[1]);
        if (current != ModelType::Detection && current != ModelType::Segmentation) {
            return SIMOU3_ERR_CONFIG_INVALID;
        }
        type = current;
    }
    return result;
}

int Simou3CameraSettings::getDepthUnitMm(double& unitMm)
{
    unsigned char data[12] = {};
    int result = ExchangeParameter(CMD_TYPE_GET_DEPTH_UNIT, data, sizeof(data));
    if (result <= 0) {
        return result;
    }

    double value = 0.0;
    memcpy(&value, data + 4, sizeof(value));
    if (!(value > 0.0)) {
        return SIMOU3_ERR_INFO_UNAVAILABLE;
    }

    unitMm = value;
    return result;
}

int Simou3CameraSettings::ExchangeStatusWords(unsigned short command, int32_t (&data)[6])
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    const unsigned short length = sizeof(data);
    int result = sendCmd(command, length, data);
    if (result != length + 7) {
        return result <= 0 ? result : -1;
    }
    result = mSock.recvBlock(data, length);
    if (result != length) {
        return result <= 0 ? result : -1;
    }
    if (data[0] == 0) {
        return SIMOU3_ERR_NOT_SUPPORTED;
    }
    return data[0] == 1 ? result : (data[0] < 0 ? data[0] : -1);
}

int Simou3CameraSettings::setDualExposureEnabled(bool enable)
{
    int32_t data[6] = { 0, enable ? 1 : 0 };
    return ExchangeStatusWords(CMD_TYPE_SET_DUAL_EXPOSURE_ENABLED, data);
}

int Simou3CameraSettings::getDualExposureEnabled(bool& enable)
{
    int32_t data[6] = {};
    const int result = ExchangeStatusWords(CMD_TYPE_GET_DUAL_EXPOSURE_ENABLED, data);
    if (result > 0) {
        if (data[1] != 0 && data[1] != 1) {
            return SIMOU3_ERR_INFO_UNAVAILABLE;
        }
        enable = (data[1] == 1);
    }
    return result;
}

static constexpr int32_t kDualExposureHighReference = 1;
static constexpr int32_t kDualExposureFusionEnabled = 2;

static bool ValidDualExposureConfig(const DualExposureConfig& config)
{
    return config.lowExposureUs >= 1 && config.highExposureUs <= 65535 && config.highExposureUs > config.lowExposureUs &&
           config.lowGain >= 128 && config.lowGain <= 2048 && config.highGain >= 128 && config.highGain <= 2048 &&
           config.highExposureUs * config.highGain > config.lowExposureUs * config.lowGain;
}

int Simou3CameraSettings::setDualExposureConfig(const DualExposureConfig& config)
{
    if (!ValidDualExposureConfig(config)) {
        return SIMOU3_ERR_CONFIG_INVALID;
    }

    const int32_t flags = (config.highReference ? kDualExposureHighReference : 0) |
                          (config.fusionEnabled ? kDualExposureFusionEnabled : 0);
    int32_t data[6] = { 0, flags, static_cast<int32_t>(config.highExposureUs), static_cast<int32_t>(config.highGain),
        static_cast<int32_t>(config.lowExposureUs), static_cast<int32_t>(config.lowGain) };
    return ExchangeStatusWords(CMD_TYPE_SET_DUAL_EXPOSURE_CONFIG, data);
}

int Simou3CameraSettings::getDualExposureConfig(DualExposureConfig& config)
{
    int32_t data[6] = {};
    const int result = ExchangeStatusWords(CMD_TYPE_GET_DUAL_EXPOSURE_CONFIG, data);
    if (result <= 0) {
        return result;
    }

    DualExposureConfig current;
    current.highReference = (data[1] & kDualExposureHighReference) != 0;
    current.fusionEnabled = (data[1] & kDualExposureFusionEnabled) != 0;
    current.highExposureUs = static_cast<uint32_t>(data[2]);
    current.highGain = static_cast<uint32_t>(data[3]);
    current.lowExposureUs = static_cast<uint32_t>(data[4]);
    current.lowGain = static_cast<uint32_t>(data[5]);
    if ((data[1] & ~(kDualExposureHighReference | kDualExposureFusionEnabled)) != 0 || !ValidDualExposureConfig(current)) {
        return SIMOU3_ERR_INFO_UNAVAILABLE;
    }

    config = current;
    return result;
}

static constexpr unsigned short kGetDepthConfig = 0x30E0;
static constexpr unsigned short kSetDepthConfig = 0x30E1;
static constexpr unsigned short kDepthConfigBytes = 44;
static constexpr int32_t kDepthConfigVersion = 1;
static constexpr int32_t kDepthConfigStatusOk = 1;
static constexpr int32_t kDepthConfigStatusNotSupported = 0;
static constexpr int32_t kDepthConfigStatusSaveFailed = -4;
static constexpr int32_t kDepthConfigStatusApplyFailed = -5;

static constexpr size_t kDepthVersionOffset = 0;
static constexpr size_t kDepthGroupOffset = 4;
static constexpr size_t kDepthStatusOffset = 8;
static constexpr size_t kDepthPostProcOffset = 12;
static constexpr size_t kDepthFilterDispByConfOffset = 13;
static constexpr size_t kDepthDispSubpixelOffset = 14;
static constexpr size_t kDepthMaskModeOffset = 15;
static constexpr size_t kDepthSpeedAccuracyModeOffset = 16;
static constexpr size_t kDepthBgModeOffset = 17;
static constexpr size_t kDepthOptiModeOffset = 18;
static constexpr size_t kDepthDispNumOffset = 20;
static constexpr size_t kDepthDispStartPosOffset = 22;
static constexpr size_t kDepthFirstPenaltyCoefOffset = 24;
static constexpr size_t kDepthSecondPenaltyCoefOffset = 26;
static constexpr size_t kDepthFgInitCostZeroThrOffset = 28;
static constexpr size_t kDepthLocalFeatureOffset = 29;
static constexpr size_t kDepthConfFilterDispThrOffset = 30;
static constexpr size_t kDepthAggregateCoefOffset = 31;
static constexpr size_t kDepthUniqueRatioOffset = 32;
static constexpr size_t kDepthMinZOffset = 36;
static constexpr size_t kDepthMaxZOffset = 40;

static bool ValidDepthMatchGroup(DepthMatchGroup group)
{
    return group == DepthMatchGroup::PreDownsample || group == DepthMatchGroup::FullResolution;
}

static bool ValidDepthMatchModes(const DepthMatchConfig& config)
{
    return static_cast<uint8_t>(config.maskMode) <= static_cast<uint8_t>(DepthMaskMode::Mask17x17) &&
           static_cast<uint8_t>(config.speedAccuracyMode) <= static_cast<uint8_t>(DepthSpeedAccuracyMode::Accuracy) &&
           static_cast<uint8_t>(config.bgMode) <= static_cast<uint8_t>(DepthBackgroundMode::HighLight) &&
           static_cast<uint8_t>(config.optiMode) <= static_cast<uint8_t>(DepthOptimizationMode::Adaptive);
}

static bool InDepthRange(int value, int minimum, int maximum)
{
    return value >= minimum && value <= maximum;
}

static bool ValidDepthDispNum(int value)
{
    static const int kDispNums[] = { 16, 32, 48, 64, 80, 96, 112, 128, 160, 192, 224 };
    for (int dispNum : kDispNums) {
        if (value == dispNum) {
            return true;
        }
    }
    return false;
}

static bool ValidDepthMatchValues(const DepthMatchConfig& config)
{
    return ValidDepthDispNum(config.dispNum) && InDepthRange(config.dispStartPos, -224, 224) && config.dispStartPos % 2 == 0 &&
           InDepthRange(config.firstPenaltyCoef, 0, 127) && InDepthRange(config.secondPenaltyCoef, 0, 127) &&
           InDepthRange(config.fgInitCostZeroThr, 1, 16) && InDepthRange(config.localFeature, 0, 8) &&
           InDepthRange(config.confFilterDispThr, 0, 15) && InDepthRange(config.aggregateCoef, 0, 8) && InDepthRange(config.uniqueRatio, 0, 31) &&
           InDepthRange(config.minZ, 0, 65534) && InDepthRange(config.maxZ, 1, 65535) && config.maxZ > config.minZ;
}

static void WriteDepthInt16(unsigned char* data, size_t offset, int value)
{
    const int16_t wireValue = static_cast<int16_t>(value);
    memcpy(data + offset, &wireValue, sizeof(wireValue));
}

static void WriteDepthInt32(unsigned char* data, size_t offset, int32_t value)
{
    memcpy(data + offset, &value, sizeof(value));
}

static int16_t ReadDepthInt16(const unsigned char* data, size_t offset)
{
    int16_t value = 0;
    memcpy(&value, data + offset, sizeof(value));
    return value;
}

static int32_t ReadDepthInt32(const unsigned char* data, size_t offset)
{
    int32_t value = 0;
    memcpy(&value, data + offset, sizeof(value));
    return value;
}

static void PackDepthMatchConfig(DepthMatchGroup group, const DepthMatchConfig& config, unsigned char* data)
{
    memset(data, 0, kDepthConfigBytes);
    WriteDepthInt32(data, kDepthVersionOffset, kDepthConfigVersion);
    WriteDepthInt32(data, kDepthGroupOffset, static_cast<int32_t>(group));

    data[kDepthPostProcOffset] = config.isPostProc ? 1 : 0;
    data[kDepthFilterDispByConfOffset] = config.isFilterDispByConf ? 1 : 0;
    data[kDepthDispSubpixelOffset] = config.isEnableDispSubpixel ? 1 : 0;
    data[kDepthMaskModeOffset] = static_cast<unsigned char>(config.maskMode);
    data[kDepthSpeedAccuracyModeOffset] = static_cast<unsigned char>(config.speedAccuracyMode);
    data[kDepthBgModeOffset] = static_cast<unsigned char>(config.bgMode);
    data[kDepthOptiModeOffset] = static_cast<unsigned char>(config.optiMode);

    WriteDepthInt16(data, kDepthDispNumOffset, config.dispNum);
    WriteDepthInt16(data, kDepthDispStartPosOffset, config.dispStartPos);
    WriteDepthInt16(data, kDepthFirstPenaltyCoefOffset, config.firstPenaltyCoef);
    WriteDepthInt16(data, kDepthSecondPenaltyCoefOffset, config.secondPenaltyCoef);

    data[kDepthFgInitCostZeroThrOffset] = static_cast<unsigned char>(config.fgInitCostZeroThr);
    data[kDepthLocalFeatureOffset] = static_cast<unsigned char>(config.localFeature);
    data[kDepthConfFilterDispThrOffset] = static_cast<unsigned char>(config.confFilterDispThr);
    data[kDepthAggregateCoefOffset] = static_cast<unsigned char>(config.aggregateCoef);
    data[kDepthUniqueRatioOffset] = static_cast<unsigned char>(config.uniqueRatio);

    WriteDepthInt32(data, kDepthMinZOffset, config.minZ);
    WriteDepthInt32(data, kDepthMaxZOffset, config.maxZ);
}

static int DepthConfigStatusToError(int32_t status)
{
    if (status == kDepthConfigStatusSaveFailed) {
        return SIMOU3_ERR_STORAGE_FAILED;
    }
    if (status == kDepthConfigStatusApplyFailed) {
        return SIMOU3_ERR_CONFIG_APPLY_FAILED;
    }
    return SIMOU3_ERR_CONFIG_INVALID;
}

static bool UnpackDepthMatchConfig(const unsigned char* data, DepthMatchConfig& config)
{
    DepthMatchConfig current;
    current.isPostProc = data[kDepthPostProcOffset] != 0;
    current.isFilterDispByConf = data[kDepthFilterDispByConfOffset] != 0;
    current.isEnableDispSubpixel = data[kDepthDispSubpixelOffset] != 0;
    current.maskMode = static_cast<DepthMaskMode>(data[kDepthMaskModeOffset]);
    current.speedAccuracyMode = static_cast<DepthSpeedAccuracyMode>(data[kDepthSpeedAccuracyModeOffset]);
    current.bgMode = static_cast<DepthBackgroundMode>(data[kDepthBgModeOffset]);
    current.optiMode = static_cast<DepthOptimizationMode>(data[kDepthOptiModeOffset]);

    current.dispNum = ReadDepthInt16(data, kDepthDispNumOffset);
    current.dispStartPos = ReadDepthInt16(data, kDepthDispStartPosOffset);
    current.firstPenaltyCoef = ReadDepthInt16(data, kDepthFirstPenaltyCoefOffset);
    current.secondPenaltyCoef = ReadDepthInt16(data, kDepthSecondPenaltyCoefOffset);

    current.fgInitCostZeroThr = data[kDepthFgInitCostZeroThrOffset];
    current.localFeature = data[kDepthLocalFeatureOffset];
    current.confFilterDispThr = data[kDepthConfFilterDispThrOffset];
    current.aggregateCoef = data[kDepthAggregateCoefOffset];
    current.uniqueRatio = data[kDepthUniqueRatioOffset];

    current.minZ = ReadDepthInt32(data, kDepthMinZOffset);
    current.maxZ = ReadDepthInt32(data, kDepthMaxZOffset);
    if (!ValidDepthMatchModes(current)) {
        return false;
    }

    config = current;
    return true;
}

int Simou3CameraSettings::ExchangeDepthConfig(unsigned short command, DepthMatchGroup group, unsigned char* data)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    int result = sendCmd(command, kDepthConfigBytes, data);
    if (result != kDepthConfigBytes + 7) {
        return result <= 0 ? result : -1;
    }
    result = mSock.recvBlock(data, kDepthConfigBytes);
    if (result != kDepthConfigBytes) {
        return result <= 0 ? result : -1;
    }

    const int32_t status = ReadDepthInt32(data, kDepthStatusOffset);
    if (status == kDepthConfigStatusNotSupported) {
        simou3_log("depth config: command not supported by camera firmware");
        return SIMOU3_ERR_NOT_SUPPORTED;
    }
    if (status != kDepthConfigStatusOk) {
        simou3_log("depth config: camera returned status " + std::to_string(status));
        return DepthConfigStatusToError(status);
    }
    if (ReadDepthInt32(data, kDepthVersionOffset) != kDepthConfigVersion || ReadDepthInt32(data, kDepthGroupOffset) != static_cast<int32_t>(group)) {
        simou3_log("depth config: reply version or group mismatch");
        return SIMOU3_ERR_INFO_UNAVAILABLE;
    }
    return result;
}

int Simou3CameraSettings::setDepthConfig(DepthMatchGroup group, const DepthMatchConfig& config)
{
    if (!ValidDepthMatchGroup(group) || !ValidDepthMatchModes(config) || !ValidDepthMatchValues(config)) {
        simou3_log("depth config: invalid group or parameter value");
        return SIMOU3_ERR_CONFIG_INVALID;
    }

    unsigned char data[kDepthConfigBytes] = {};
    PackDepthMatchConfig(group, config, data);
    return ExchangeDepthConfig(kSetDepthConfig, group, data);
}

int Simou3CameraSettings::getDepthConfig(DepthMatchGroup group, DepthMatchConfig& config)
{
    if (!ValidDepthMatchGroup(group)) {
        return SIMOU3_ERR_CONFIG_INVALID;
    }

    unsigned char data[kDepthConfigBytes] = {};
    WriteDepthInt32(data, kDepthVersionOffset, kDepthConfigVersion);
    WriteDepthInt32(data, kDepthGroupOffset, static_cast<int32_t>(group));
    const int result = ExchangeDepthConfig(kGetDepthConfig, group, data);
    if (result <= 0) {
        return result;
    }
    if (!UnpackDepthMatchConfig(data, config)) {
        return SIMOU3_ERR_INFO_UNAVAILABLE;
    }
    return result;
}

static constexpr unsigned short kSetRgbCompression = 0x2077;
static constexpr unsigned short kGetRgbCompression = 0x2078;
static constexpr unsigned short kSetStereoCompression = 0x2079;
static constexpr unsigned short kGetStereoCompression = 0x207A;

int Simou3CameraSettings::SetCompression(unsigned short command, bool enabled, CompressionCodec codec)
{
    if (codec != CompressionCodec::Jpeg) {
        return SIMOU3_ERR_CONFIG_INVALID;
    }
    uint32_t data[3] = {0, enabled ? 1u : 0u, static_cast<uint32_t>(codec)};
    return ExchangeParameter(command, reinterpret_cast<unsigned char*>(data), sizeof(data));
}

int Simou3CameraSettings::GetCompression(unsigned short command, bool& enabled, CompressionCodec& codec)
{
    uint32_t data[3] = {};
    const int result = ExchangeParameter(command, reinterpret_cast<unsigned char*>(data), sizeof(data));
    if (result > 0) {
        if (data[1] > 1 || data[2] != static_cast<uint32_t>(CompressionCodec::Jpeg)) {
            return SIMOU3_ERR_CONFIG_INVALID;
        }
        enabled = data[1] != 0;
        codec = CompressionCodec::Jpeg;
    }
    return result;
}

int Simou3CameraSettings::setRgbCompression(bool enabled, CompressionCodec codec)
{
    return SetCompression(kSetRgbCompression, enabled, codec);
}

int Simou3CameraSettings::getRgbCompression(bool& enabled, CompressionCodec& codec)
{
    return GetCompression(kGetRgbCompression, enabled, codec);
}

int Simou3CameraSettings::setStereoCompression(bool enabled, CompressionCodec codec)
{
    return SetCompression(kSetStereoCompression, enabled, codec);
}

int Simou3CameraSettings::getStereoCompression(bool& enabled, CompressionCodec& codec)
{
    return GetCompression(kGetStereoCompression, enabled, codec);
}

int Simou3CameraSettings::setTriggerOut(int out)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    if (out != 0 && out != 1) {
        return SIMOU3_ERR_CONFIG_INVALID;
    }

    const unsigned short cmdLen = sizeof(out);
    int ret = sendCmd(CMD_TYPE_SET_TRIGGER_OUT, cmdLen, &out);
    if (ret <= 0) {
        return ret;
    }

    int current = -1;
    ret = mSock.recvBlock(&current, cmdLen);
    if (ret <= 0) {
        return ret;
    }
    if (current == out) {
        return ret;
    }
    if (out == 1 && current == 0) {
        int mode = -1;
        int modeRet = ReadTriggerMode(mode);
        if (modeRet > 0 && mode == kTriggerModeExternal) {
            return ret;
        }
    }
    return SIMOU3_ERR_TRIGGER_REJECTED;
}

int Simou3CameraSettings::getTriggerOut(int& out)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    const unsigned short cmdLen = sizeof(out);
    int ret = sendGetCmd(CMD_TYPE_GET_TRIGGER_OUT, cmdLen);
    if (ret <= 0) {
        return ret;
    }

    int current = -1;
    ret = mSock.recvBlock(&current, cmdLen);
    if (ret <= 0) {
        return ret;
    }
    if (current != 0 && current != 1) {
        return SIMOU3_ERR_TRIGGER_REJECTED;
    }
    out = current;
    return ret;
}

int Simou3CameraSettings::triggerFrame()
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    unsigned short cmdType = CMD_TYPE_TRIGGER_FRAME;
    unsigned short cmdLen = sizeof(int);
    int ret = sendGetCmd(cmdType, cmdLen);
    if (ret <= 0) {
        return ret;
    }

    int fired = 0;
    ret = mSock.recvBlock(&fired, cmdLen);
    if (ret <= 0) {
        return ret;
    }
    if (fired != 1) {
        return SIMOU3_ERR_TRIGGER_REJECTED;
    }
    return ret;
}

int Simou3CameraSettings::setStereoExposure(unsigned expus)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    unsigned short cmdType = CMD_TYPE_SET_EXPOSURE_STEREO;
    unsigned short cmdLen = sizeof(unsigned);

    int ret = sendCmd(cmdType, cmdLen, &expus);
    if (ret <= 0) {
        return ret;
    }

    unsigned expusReal;
    ret = mSock.recvBlock(&expusReal, cmdLen);
    return ret;
}

int Simou3CameraSettings::getStereoExposure(unsigned& expus)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    unsigned short cmdType = CMD_TYPE_GET_EXPOSURE_STEREO;
    unsigned short cmdLen = sizeof(unsigned);
    int ret = sendGetCmd(cmdType, cmdLen);
    if (ret <= 0) {
        return ret;
    }

    ret = mSock.recvBlock(&expus, cmdLen);
    return ret;
}

int Simou3CameraSettings::setStereoGain(float gain)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    unsigned short cmdType = CMD_TYPE_SET_GAIN_STEREO;
    unsigned short cmdLen = sizeof(float);
    int ret = sendCmd(cmdType, cmdLen, &gain);
    if (ret <= 0) {
        return ret;
    }

    ret = mSock.recvBlock(&gain, cmdLen);
    return ret;
}
int Simou3CameraSettings::getStereoGain(float& gain)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    unsigned short cmdType = CMD_TYPE_GET_GAIN_STEREO;
    unsigned short cmdLen = sizeof(float);
    int ret = sendGetCmd(cmdType, cmdLen);
    if (ret <= 0) {
        return ret;
    }

    ret = mSock.recvBlock(&gain, cmdLen);
    return ret;
}

int Simou3CameraSettings::setStereoMaxExposure(unsigned expus)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    unsigned short cmdType = CMD_TYPE_SET_MAX_EXPOSURE_STEREO;
    unsigned short cmdLen = sizeof(unsigned);
    int ret = sendCmd(cmdType, cmdLen, &expus);
    if (ret <= 0) {
        return ret;
    }
    ret = mSock.recvBlock(&expus, cmdLen);
    return ret;
}
int Simou3CameraSettings::getStereoMaxExposure(unsigned& expus)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    unsigned short cmdType = CMD_TYPE_GET_MAX_EXPOSURE_STEREO;
    unsigned short cmdLen = sizeof(unsigned);
    int ret = sendGetCmd(cmdType, cmdLen);
    if (ret <= 0) {
        return ret;
    }

    ret = mSock.recvBlock(&expus, cmdLen);
    return ret;
}

int Simou3CameraSettings::setStereoMinExposure(unsigned expus)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    unsigned short cmdType = CMD_TYPE_SET_MIN_EXPOSURE_STEREO;
    unsigned short cmdLen = sizeof(unsigned);
    int ret = sendCmd(cmdType, cmdLen, &expus);
    if (ret <= 0) {
        return ret;
    }
    ret = mSock.recvBlock(&expus, cmdLen);
    return ret;
}
int Simou3CameraSettings::getStereoMinExposure(unsigned& expus)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    unsigned short cmdType = CMD_TYPE_GET_MIN_EXPOSURE_STEREO;
    unsigned short cmdLen = sizeof(unsigned);
    int ret = sendGetCmd(cmdType, cmdLen);
    if (ret <= 0) {
        return ret;
    }

    ret = mSock.recvBlock(&expus, cmdLen);
    return ret;
}

int Simou3CameraSettings::setStereoMaxGain(float gain)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    unsigned short cmdType = CMD_TYPE_SET_MAX_GAIN_STEREO;
    unsigned short cmdLen = sizeof(float);
    int ret = sendCmd(cmdType, cmdLen, &gain);
    if (ret <= 0) {
        return ret;
    }
    ret = mSock.recvBlock(&gain, cmdLen);
    return ret;
}
int Simou3CameraSettings::getStereoMaxGain(float& gain)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    unsigned short cmdType = CMD_TYPE_GET_MAX_GAIN_STEREO;
    unsigned short cmdLen = sizeof(float);
    int ret = sendGetCmd(cmdType, cmdLen);
    if (ret <= 0) {
        return ret;
    }

    ret = mSock.recvBlock(&gain, cmdLen);
    return ret;
}

int Simou3CameraSettings::setStereoMinGain(float gain)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    unsigned short cmdType = CMD_TYPE_SET_MIN_GAIN_STEREO;
    unsigned short cmdLen = sizeof(float);
    int ret = sendCmd(cmdType, cmdLen, &gain);
    if (ret <= 0) {
        return ret;
    }
    ret = mSock.recvBlock(&gain, cmdLen);
    return ret;
}
int Simou3CameraSettings::getStereoMinGain(float& gain)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    unsigned short cmdType = CMD_TYPE_GET_MIN_GAIN_STEREO;
    unsigned short cmdLen = sizeof(float);
    int ret = sendGetCmd(cmdType, cmdLen);
    if (ret <= 0) {
        return ret;
    }

    ret = mSock.recvBlock(&gain, cmdLen);
    return ret;
}

int Simou3CameraSettings::setStereoAutoExpo(int onoff)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    unsigned short cmdType = CMD_TYPE_AE_SWITCH_STEREO;
    unsigned short cmdLen = sizeof(unsigned);
    int ret = sendCmd(cmdType, cmdLen, &onoff);
    if (ret <= 0) {
        return ret;
    }
    ret = mSock.recvBlock(&onoff, cmdLen);
    return ret;
}
int Simou3CameraSettings::setStereoAutoExpoDesiredBin(int brightness)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    unsigned short cmdType = CMD_TYPE_AE_DESIRED_BIN_STEREO;
    unsigned short cmdLen = sizeof(unsigned);
    int ret = sendCmd(cmdType, cmdLen, &brightness);
    if (ret <= 0) {
        return ret;
    }
    ret = mSock.recvBlock(&brightness, cmdLen);
    return ret;
}
int Simou3CameraSettings::GetAutoExpoDesiredBin(unsigned short command, int& brightness)
{
    int32_t data[6] = {};
    const int result = ExchangeStatusWords(command, data);
    if (result <= 0) {
        return result;
    }
    if (data[1] < 0 || data[1] > 255) {
        return SIMOU3_ERR_INFO_UNAVAILABLE;
    }
    brightness = data[1];
    return result;
}

int Simou3CameraSettings::getStereoAutoExpoDesiredBin(int& brightness)
{
    return GetAutoExpoDesiredBin(CMD_TYPE_GET_AE_DESIRED_BIN_STEREO, brightness);
}

int Simou3CameraSettings::setRGBAutoExpo(int onoff)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    unsigned short cmdType = CMD_TYPE_AE_SWITCH_RGB;
    unsigned short cmdLen = sizeof(unsigned);
    int ret = sendCmd(cmdType, cmdLen, &onoff);
    if (ret <= 0) {
        return ret;
    }

    ret = mSock.recvBlock(&onoff, cmdLen);
    return ret;
}
int Simou3CameraSettings::setRGBAutoExpoDesiredBin(int brighness)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    unsigned short cmdType = CMD_TYPE_AE_DESIRED_BIN_RGB;
    unsigned short cmdLen = sizeof(unsigned);
    int ret = sendCmd(cmdType, cmdLen, &brighness);
    if (ret <= 0) {
        return ret;
    }

    ret = mSock.recvBlock(&brighness, cmdLen);
    return ret;
}
int Simou3CameraSettings::getRGBAutoExpoDesiredBin(int& brightness)
{
    return GetAutoExpoDesiredBin(CMD_TYPE_GET_AE_DESIRED_BIN_RGB, brightness);
}

int Simou3CameraSettings::setRGBExposure(unsigned expus)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    unsigned short cmdType = CMD_TYPE_SET_EXPOSURE_RGB;
    unsigned short cmdLen = sizeof(float);
    int ret = sendCmd(cmdType, cmdLen, &expus);
    if (ret <= 0) {
        return ret;
    }

    ret = mSock.recvBlock(&expus, cmdLen);
    return ret;
}
int Simou3CameraSettings::getRGBExposure(unsigned& expus)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    unsigned short cmdType = CMD_TYPE_GET_EXPOSURE_RGB;
    unsigned short cmdLen = sizeof(unsigned);
    int ret = sendGetCmd(cmdType, cmdLen);
    if (ret <= 0) {
        return ret;
    }

    ret = mSock.recvBlock(&expus, cmdLen);
    return ret;
}
int Simou3CameraSettings::setRGBGain(float gain)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    unsigned short cmdType = CMD_TYPE_SET_GAIN_RGB;
    unsigned short cmdLen = sizeof(unsigned);
    int ret = sendCmd(cmdType, cmdLen, &gain);
    if (ret <= 0) {
        return ret;
    }

    ret = mSock.recvBlock(&gain, cmdLen);
    return ret;
}
int Simou3CameraSettings::getRGBGain(float& gain)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    unsigned short cmdType = CMD_TYPE_GET_GAIN_RGB;
    unsigned short cmdLen = sizeof(unsigned);
    int ret = sendGetCmd(cmdType, cmdLen);
    if (ret <= 0) {
        return ret;
    }

    ret = mSock.recvBlock(&gain, cmdLen);
    return ret;
}
int Simou3CameraSettings::setRGBMaxExposure(unsigned expus)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    unsigned short cmdType = CMD_TYPE_SET_MAX_EXPOSURE_RGB;
    unsigned short cmdLen = sizeof(unsigned);
    int ret = sendCmd(cmdType, cmdLen, &expus);
    if (ret <= 0) {
        return ret;
    }
    ret = mSock.recvBlock(&expus, cmdLen);
    return ret;
}
int Simou3CameraSettings::getRGBMaxExposure(unsigned& expus)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    unsigned short cmdType = CMD_TYPE_GET_MAX_EXPOSURE_RGB;
    unsigned short cmdLen = sizeof(unsigned);
    int ret = sendGetCmd(cmdType, cmdLen);
    if (ret <= 0) {
        return ret;
    }

    ret = mSock.recvBlock(&expus, cmdLen);
    return ret;
}
int Simou3CameraSettings::setRGBMinExposure(unsigned expus)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    unsigned short cmdType = CMD_TYPE_SET_MIN_EXPOSURE_RGB;
    unsigned short cmdLen = sizeof(unsigned);
    int ret = sendCmd(cmdType, cmdLen, &expus);
    if (ret <= 0) {
        return ret;
    }
    ret = mSock.recvBlock(&expus, cmdLen);
    return ret;
}
int Simou3CameraSettings::getRGBMinExposure(unsigned& expus)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    unsigned short cmdType = CMD_TYPE_GET_MIN_EXPOSURE_RGB;
    unsigned short cmdLen = sizeof(unsigned);
    int ret = sendGetCmd(cmdType, cmdLen);
    if (ret <= 0) {
        return ret;
    }

    ret = mSock.recvBlock(&expus, cmdLen);
    return ret;
}
int Simou3CameraSettings::setRGBMaxGain(float gain)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    unsigned short cmdType = CMD_TYPE_SET_MAX_GAIN_RGB;
    unsigned short cmdLen = sizeof(float);
    int ret = sendCmd(cmdType, cmdLen, &gain);
    if (ret <= 0) {
        return ret;
    }
    ret = mSock.recvBlock(&gain, cmdLen);
    return ret;
}
int Simou3CameraSettings::getRGBMaxGain(float& gain)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    unsigned short cmdType = CMD_TYPE_GET_MAX_GAIN_RGB;
    unsigned short cmdLen = sizeof(float);
    int ret = sendGetCmd(cmdType, cmdLen);
    if (ret <= 0) {
        return ret;
    }

    ret = mSock.recvBlock(&gain, cmdLen);
    return ret;
}
int Simou3CameraSettings::setRGBMinGain(float gain)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    unsigned short cmdType = CMD_TYPE_SET_MIN_GAIN_RGB;
    unsigned short cmdLen = sizeof(float);
    int ret = sendCmd(cmdType, cmdLen, &gain);
    if (ret <= 0) {
        return ret;
    }
    ret = mSock.recvBlock(&gain, cmdLen);
    return ret;
}
int Simou3CameraSettings::getRGBMinGain(float& gain)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    unsigned short cmdType = CMD_TYPE_GET_MIN_GAIN_RGB;
    unsigned short cmdLen = sizeof(float);
    int ret = sendGetCmd(cmdType, cmdLen);
    if (ret <= 0) {
        return ret;
    }

    ret = mSock.recvBlock(&gain, cmdLen);
    return ret;
}

int Simou3CameraSettings::setDOEPower(unsigned power)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    if (power > 255) {
        power = 255;
    }
    unsigned short cmdType = CMD_TYPE_SET_DOE_POWER;
    unsigned short cmdLen = sizeof(unsigned);
    int ret = sendCmd(cmdType, cmdLen, &power);
    if (ret <= 0) {
        return ret;
    }

    ret = mSock.recvBlock(&power, cmdLen);
    return ret;
}
int Simou3CameraSettings::getDOEPower(unsigned& power)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    unsigned short cmdType = CMD_TYPE_GET_DOE_POWER;
    unsigned short cmdLen = sizeof(unsigned);
    int ret = sendGetCmd(cmdType, cmdLen);
    if (ret <= 0) {
        return ret;
    }

    ret = mSock.recvBlock(&power, cmdLen);
    return ret;
}

int Simou3CameraSettings::checkRoi(unsigned x1, unsigned y1, unsigned x2, unsigned y2)
{
    if (x1 > 65535u || y1 > 65535u || x2 > 65535u || y2 > 65535u) {
        return SIMOU3_ERR_ROI_INVALID;
    }
    if (x2 <= x1 || y2 <= y1) {
        return SIMOU3_ERR_ROI_INVALID;
    }
    if ((x2 - x1) < 16u || (y2 - y1) < 16u) {
        return SIMOU3_ERR_ROI_INVALID;
    }
    if (((x1 | y1 | x2 | y2) & 1u) != 0) {
        return SIMOU3_ERR_ROI_INVALID;
    }
    return 1;
}

int Simou3CameraSettings::setRoi(unsigned stream, bool enable, unsigned x1, unsigned y1, unsigned x2, unsigned y2)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    if (stream > 5u) {
        return SIMOU3_ERR_NOT_SUPPORTED;
    }
    if (enable) {
        int chk = checkRoi(x1, y1, x2, y2);
        if (chk <= 0) {
            return chk;
        }
    } else {
        x1 = y1 = x2 = y2 = 0;
    }
    uint32_t req[6] = { stream, enable ? 1u : 0u, x1, y1, x2, y2 };
    uint32_t rep[6] = { 0, 0, 0, 0, 0, 0 };
    unsigned short cmdType = CMD_TYPE_SET_ROI;
    unsigned short cmdLen = sizeof(req);
    int ret = sendCmd(cmdType, cmdLen, req);
    if (ret <= 0) {
        return ret;
    }
    ret = mSock.recvBlock(rep, cmdLen);
    if (ret <= 0) {
        return ret;
    }
    if (memcmp(req, rep, sizeof(req)) != 0) {
        return SIMOU3_ERR_ROI_REJECTED;
    }
    return ret;
}

int Simou3CameraSettings::getRoi(unsigned stream, bool& enable, unsigned& x1, unsigned& y1, unsigned& x2, unsigned& y2)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    if (stream > 5u) {
        return SIMOU3_ERR_NOT_SUPPORTED;
    }
    uint32_t req[6] = { stream, 0, 0, 0, 0, 0 };
    uint32_t rep[6] = { 0, 0, 0, 0, 0, 0 };
    unsigned short cmdType = CMD_TYPE_GET_ROI;
    unsigned short cmdLen = sizeof(req);
    int ret = sendCmd(cmdType, cmdLen, req);
    if (ret <= 0) {
        return ret;
    }
    ret = mSock.recvBlock(rep, cmdLen);
    if (ret <= 0) {
        return ret;
    }
    enable = (rep[1] != 0);
    x1 = rep[2];
    y1 = rep[3];
    x2 = rep[4];
    y2 = rep[5];
    return ret;
}

static constexpr unsigned short kSetStereoExposureRoi = 0x207B;
static constexpr unsigned short kGetStereoExposureRoi = 0x207C;
static constexpr unsigned short kSetRgbExposureRoi = 0x207D;
static constexpr unsigned short kGetRgbExposureRoi = 0x207E;
static constexpr unsigned short kSetRgbExposureRoiProjection = 0x207F;
static constexpr unsigned short kGetRgbExposureRoiProjection = 0x2080;

int Simou3CameraSettings::SetExposureRoi(unsigned short command, bool enable, unsigned x1, unsigned y1, unsigned x2, unsigned y2)
{
    int32_t data[6] = {};
    if (enable) {
        if (x1 >= x2 || y1 >= y2 || x2 > INT32_MAX || y2 > INT32_MAX) {
            return SIMOU3_ERR_CONFIG_INVALID;
        }
        data[1] = 1;
        data[2] = static_cast<int32_t>(x1);
        data[3] = static_cast<int32_t>(y1);
        data[4] = static_cast<int32_t>(x2);
        data[5] = static_cast<int32_t>(y2);
    }
    return ExchangeStatusWords(command, data);
}

int Simou3CameraSettings::GetExposureRoi(unsigned short command, bool& enable, unsigned& x1, unsigned& y1, unsigned& x2, unsigned& y2)
{
    int32_t data[6] = {};
    const int result = ExchangeStatusWords(command, data);
    if (result <= 0) {
        return result;
    }
    if ((data[1] != 0 && data[1] != 1) || (data[1] == 1 && (data[2] < 0 || data[3] < 0 || data[2] >= data[4] || data[3] >= data[5]))) {
        return SIMOU3_ERR_CONFIG_INVALID;
    }

    enable = data[1] == 1;
    x1 = enable ? static_cast<unsigned>(data[2]) : 0;
    y1 = enable ? static_cast<unsigned>(data[3]) : 0;
    x2 = enable ? static_cast<unsigned>(data[4]) : 0;
    y2 = enable ? static_cast<unsigned>(data[5]) : 0;
    return result;
}

int Simou3CameraSettings::setStereoExposureRoi(bool enable, unsigned x1, unsigned y1, unsigned x2, unsigned y2)
{
    return SetExposureRoi(kSetStereoExposureRoi, enable, x1, y1, x2, y2);
}

int Simou3CameraSettings::getStereoExposureRoi(bool& enable, unsigned& x1, unsigned& y1, unsigned& x2, unsigned& y2)
{
    return GetExposureRoi(kGetStereoExposureRoi, enable, x1, y1, x2, y2);
}

int Simou3CameraSettings::setRgbExposureRoi(bool enable, unsigned x1, unsigned y1, unsigned x2, unsigned y2)
{
    return SetExposureRoi(kSetRgbExposureRoi, enable, x1, y1, x2, y2);
}

int Simou3CameraSettings::getRgbExposureRoi(bool& enable, unsigned& x1, unsigned& y1, unsigned& x2, unsigned& y2)
{
    return GetExposureRoi(kGetRgbExposureRoi, enable, x1, y1, x2, y2);
}

int Simou3CameraSettings::setRgbExposureRoiProjection(bool enable, double distanceM)
{
    if (!std::isfinite(distanceM) || distanceM <= 0.0) {
        return SIMOU3_ERR_CONFIG_INVALID;
    }

    int32_t data[6] = { 0, enable ? 1 : 0 };
    memcpy(data + 2, &distanceM, sizeof(distanceM));
    return ExchangeStatusWords(kSetRgbExposureRoiProjection, data);
}

int Simou3CameraSettings::getRgbExposureRoiProjection(bool& enable, double& distanceM)
{
    int32_t data[6] = {};
    const int result = ExchangeStatusWords(kGetRgbExposureRoiProjection, data);
    if (result <= 0) {
        return result;
    }

    double distance = 0.0;
    memcpy(&distance, data + 2, sizeof(distance));
    if ((data[1] != 0 && data[1] != 1) || !std::isfinite(distance) || distance <= 0.0) {
        return SIMOU3_ERR_INFO_UNAVAILABLE;
    }

    enable = (data[1] == 1);
    distanceM = distance;
    return result;
}


int Simou3CameraSettings::getColorAdjust(
    IspChannel channel, bool& enable, unsigned& brightness, unsigned& contrast, unsigned& saturation, unsigned& hue)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    uint32_t req[5] = { 0, 0, 0, 0, 0 };
    uint32_t rep[5] = { 0, 0, 0, 0, 0 };
    unsigned short cmdType = (channel == IspChannel::Rgb) ? CMD_TYPE_GET_COLOR_ADJUST_RGB : CMD_TYPE_GET_COLOR_ADJUST_STEREO;
    unsigned short cmdLen = sizeof(req);
    int ret = sendCmd(cmdType, cmdLen, req);
    if (ret <= 0) {
        return ret;
    }
    ret = mSock.recvBlock(rep, cmdLen);
    if (ret <= 0) {
        return ret;
    }
    enable = (rep[0] != 0);
    brightness = rep[1];
    contrast = rep[2];
    saturation = rep[3];
    hue = rep[4];
    return ret;
}

int Simou3CameraSettings::getSharpen(IspChannel channel, bool& enable, unsigned& strength, unsigned& textureStrength, unsigned& edgeStrength)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    uint32_t req[4] = { 0, 0, 0, 0 };
    uint32_t rep[4] = { 0, 0, 0, 0 };
    unsigned short cmdType = (channel == IspChannel::Rgb) ? CMD_TYPE_GET_SHARPEN_RGB : CMD_TYPE_GET_SHARPEN_STEREO;
    unsigned short cmdLen = sizeof(req);
    int ret = sendCmd(cmdType, cmdLen, req);
    if (ret <= 0) {
        return ret;
    }
    ret = mSock.recvBlock(rep, cmdLen);
    if (ret <= 0) {
        return ret;
    }
    enable = (rep[0] != 0);
    strength = rep[1];
    textureStrength = rep[2];
    edgeStrength = rep[3];
    return ret;
}

int Simou3CameraSettings::getWhiteBalanceAuto(IspChannel channel, bool& autoMode)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    uint32_t req[1] = { 0 };
    uint32_t rep[1] = { 0 };
    unsigned short cmdType = (channel == IspChannel::Rgb) ? CMD_TYPE_GET_WB_AUTO_RGB : CMD_TYPE_GET_WB_AUTO_STEREO;
    unsigned short cmdLen = sizeof(req);
    int ret = sendCmd(cmdType, cmdLen, req);
    if (ret <= 0) {
        return ret;
    }
    ret = mSock.recvBlock(rep, cmdLen);
    if (ret <= 0) {
        return ret;
    }
    autoMode = (rep[0] != 0);
    return ret;
}

int Simou3CameraSettings::getWhiteBalanceGain(IspChannel channel, float& rGain, float& gGain, float& bGain)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    uint32_t req[3] = { 0, 0, 0 };
    uint32_t rep[3] = { 0, 0, 0 };
    unsigned short cmdType = (channel == IspChannel::Rgb) ? CMD_TYPE_GET_WB_GAIN_RGB : CMD_TYPE_GET_WB_GAIN_STEREO;
    unsigned short cmdLen = sizeof(req);
    int ret = sendCmd(cmdType, cmdLen, req);
    if (ret <= 0) {
        return ret;
    }
    ret = mSock.recvBlock(rep, cmdLen);
    if (ret <= 0) {
        return ret;
    }
    memcpy(&rGain, &rep[0], sizeof(float));
    memcpy(&gGain, &rep[1], sizeof(float));
    memcpy(&bGain, &rep[2], sizeof(float));
    return ret;
}

int Simou3CameraSettings::setColorAdjust(IspChannel channel, bool enable, unsigned brightness, unsigned contrast, unsigned saturation, unsigned hue)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    uint32_t req[5] = { enable ? 1u : 0u, clampIspLevel(brightness), clampIspLevel(contrast), clampIspLevel(saturation), clampIspLevel(hue) };
    uint32_t rep[5] = { 0, 0, 0, 0, 0 };
    unsigned short cmdType = (channel == IspChannel::Rgb) ? CMD_TYPE_SET_COLOR_ADJUST_RGB : CMD_TYPE_SET_COLOR_ADJUST_STEREO;
    unsigned short cmdLen = sizeof(req);
    int ret = sendCmd(cmdType, cmdLen, req);
    if (ret <= 0) {
        return ret;
    }
    ret = mSock.recvBlock(rep, cmdLen);
    return ret;
}

int Simou3CameraSettings::setSharpen(IspChannel channel, bool enable, unsigned strength)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    uint32_t req[4] = { enable ? 1u : 0u, clampIspLevel(strength), 0, 0 };
    uint32_t rep[4] = { 0, 0, 0, 0 };
    unsigned short cmdType = (channel == IspChannel::Rgb) ? CMD_TYPE_SET_SHARPEN_RGB : CMD_TYPE_SET_SHARPEN_STEREO;
    unsigned short cmdLen = sizeof(req);
    int ret = sendCmd(cmdType, cmdLen, req);
    if (ret <= 0) {
        return ret;
    }
    ret = mSock.recvBlock(rep, cmdLen);
    return ret;
}

int Simou3CameraSettings::setWhiteBalanceAuto(IspChannel channel, bool autoMode)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    uint32_t req[1] = { autoMode ? 1u : 0u };
    uint32_t rep[1] = { 0 };
    unsigned short cmdType = (channel == IspChannel::Rgb) ? CMD_TYPE_SET_WB_AUTO_RGB : CMD_TYPE_SET_WB_AUTO_STEREO;
    unsigned short cmdLen = sizeof(req);
    int ret = sendCmd(cmdType, cmdLen, req);
    if (ret <= 0) {
        return ret;
    }
    ret = mSock.recvBlock(rep, cmdLen);
    return ret;
}

int Simou3CameraSettings::setWhiteBalanceGain(IspChannel channel, float rGain, float gGain, float bGain)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    uint32_t req[3] = { 0, 0, 0 };
    uint32_t rep[3] = { 0, 0, 0 };
    const float r = clampIspWbGain(rGain);
    const float g = clampIspWbGain(gGain);
    const float b = clampIspWbGain(bGain);
    memcpy(&req[0], &r, sizeof(float));
    memcpy(&req[1], &g, sizeof(float));
    memcpy(&req[2], &b, sizeof(float));
    unsigned short cmdType = (channel == IspChannel::Rgb) ? CMD_TYPE_SET_WB_GAIN_RGB : CMD_TYPE_SET_WB_GAIN_STEREO;
    unsigned short cmdLen = sizeof(req);
    int ret = sendCmd(cmdType, cmdLen, req);
    if (ret <= 0) {
        return ret;
    }
    ret = mSock.recvBlock(rep, cmdLen);
    return ret;
}

int Simou3CameraSettings::setStereoCalibData(unsigned char* data, int len)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    unsigned short cmdType = CMD_TYPE_SET_STEREO_CALIB_DATA;
    unsigned short cmdLen = len;
    int ret = sendCmd(cmdType, cmdLen, data);
    if (ret <= 0) {
        return ret;
    }

    ret = mSock.recvBlock(data, cmdLen);
    return ret;
}
int Simou3CameraSettings::getStereoCalibData(unsigned char* data, int len)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    unsigned short cmdType = CMD_TYPE_GET_STEREO_CALIB_DATA;
    unsigned short cmdLen = len;
    int ret = sendGetCmd(cmdType, cmdLen);
    if (ret <= 0) {
        return ret;
    }

    ret = mSock.recvBlock(data, cmdLen);
    return ret;
}

int Simou3CameraSettings::setRGBCalibData(unsigned char* data, int len)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    unsigned short cmdType = CMD_TYPE_SET_RGB_CALIB_DATA;
    unsigned short cmdLen = len;
    int ret = sendCmd(cmdType, cmdLen, data);
    if (ret <= 0) {
        return ret;
    }

    ret = mSock.recvBlock(data, cmdLen);
    return ret;
}
int Simou3CameraSettings::getRGBCalibData(unsigned char* data, int len)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    unsigned short cmdType = CMD_TYPE_GET_RGB_CALIB_DATA;
    unsigned short cmdLen = len;
    int ret = sendGetCmd(cmdType, cmdLen);
    if (ret <= 0) {
        return ret;
    }

    ret = mSock.recvBlock(data, cmdLen);
    return ret;
}

int Simou3CameraSettings::setStereoCalibData(unsigned char* data, int len, const calib::ImuCalibration* imu, const calib::ImuBias& bias)
{
    return WriteCalibration(CMD_TYPE_SET_STEREO_CALIB_DATA, CMD_TYPE_GET_STEREO_CALIB_DATA,
                            data, len, calib::kStereoCalibBytes, imu, &bias);
}

int Simou3CameraSettings::getStereoCalibData(unsigned char* data, int len, calib::ImuCalibration* imu, calib::ImuBias& bias)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    return ReadCalibration(CMD_TYPE_GET_STEREO_CALIB_DATA, data, len, calib::kStereoCalibBytes, imu, &bias, false);
}

int Simou3CameraSettings::setRGBCalibData(unsigned char* data, int len, const calib::ImuCalibration* imu, const calib::ImuBias& bias)
{
    return WriteCalibration(CMD_TYPE_SET_RGB_CALIB_DATA, CMD_TYPE_GET_RGB_CALIB_DATA,
                            data, len, calib::kRgbCalibBytes, imu, &bias);
}

int Simou3CameraSettings::getRGBCalibData(unsigned char* data, int len, calib::ImuCalibration* imu, calib::ImuBias& bias)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    return ReadCalibration(CMD_TYPE_GET_RGB_CALIB_DATA, data, len, calib::kRgbCalibBytes, imu, &bias, false);
}

int Simou3CameraSettings::GetCalibrationData(unsigned short command, unsigned char* data, int length, int prefixBytes, calib::ImuCalibration* imu)
{
    return ReadCalibration(command, data, length, prefixBytes, imu, nullptr, false);
}

static bool ValidImuBias(const calib::ImuBias& bias)
{
    for (int axis = 0; axis < 3; ++axis) {
        if (!std::isfinite(bias.accelBias[axis]) || !std::isfinite(bias.gyroBias[axis])) {
            return false;
        }
    }
    return bias.valid;
}

int Simou3CameraSettings::ReadCalibration(unsigned short command, unsigned char* data, int length, int prefixBytes,
                                          calib::ImuCalibration* imu, calib::ImuBias* bias, bool requireBiasSupport)
{
    if (bias) {
        *bias = {};
    }
    if (!data || !imu || length != prefixBytes) {
        return SIMOU3_ERR_CONFIG_INVALID;
    }

    *imu = calib::ImuCalibration();
    const int packetBytes = prefixBytes + calib::kImuExtensionHeaderBytes + calib::kImuIntrinsicsFloats * 4;
    std::vector<unsigned char> packet(packetBytes, 0);
    uint32_t tag = 0;
    int32_t status = 0;
    const auto exchange = [&]() {
        const auto bytes = static_cast<unsigned short>(packet.size());
        if (bias) {
            memcpy(packet.data() + prefixBytes, &calib::kImuBiasTag, sizeof(tag));
        }
        int result = sendCmd(command, bytes, packet.data());
        if (result != bytes + 7) {
            return result <= 0 ? result : -1;
        }
        result = mSock.recvBlock(packet.data(), bytes);
        if (result != bytes) {
            return result <= 0 ? result : -1;
        }
        memcpy(&tag, packet.data() + prefixBytes, sizeof(tag));
        memcpy(&status, packet.data() + prefixBytes + sizeof(tag), sizeof(status));
        return status < 0 ? static_cast<int>(status) : static_cast<int>(bytes);
    };
    int result = exchange();
    if (result <= 0) {
        return result;
    }
    const bool supported = bias && tag == calib::kImuBiasTag;
    if (supported) {
        packet.assign(packetBytes + calib::kImuBiasBytes, 0);
        result = exchange();
        if (result <= 0) {
            return result;
        }
        if (tag != calib::kImuBiasTag) {
            return SIMOU3_ERR_CONFIG_INVALID;
        }
    } else if (requireBiasSupport || tag != calib::kImuExtensionTag) {
        return SIMOU3_ERR_NOT_SUPPORTED;
    }
    const bool hasBias = supported && status == calib::kImuWithBias;
    if (!hasBias && status != 0 && status != 1) {
        return SIMOU3_ERR_CONFIG_INVALID;
    }

    float prefix[calib::kRgbCalibFloats] = {};
    memcpy(prefix, packet.data(), prefixBytes);
    const int imuOffset = prefixBytes == calib::kStereoCalibBytes ? calib::kStereoImuSegment : calib::kRgbImuSegment;
    const float* segment = prefix + imuOffset;
    if (status == 1 || hasBias) {
        float values[calib::kImuIntrinsicsFloats];
        memcpy(values, packet.data() + prefixBytes + calib::kImuExtensionHeaderBytes, sizeof(values));
        if (!IsValidImuIntrinsics(values) || !IsValidImuSegment(segment)) {
            return SIMOU3_ERR_CONFIG_INVALID;
        }
        memcpy(imu->accelM, values, 9 * sizeof(float));
        memcpy(imu->gyroM, values + 9, 9 * sizeof(float));
        memcpy(imu->gyroA, values + 18, 9 * sizeof(float));
        memcpy(imu->gyroC, values + 27, 9 * sizeof(float));
        if (hasBias) {
            calib::ImuBias decoded;
            memcpy(decoded.accelBias, packet.data() + packetBytes, sizeof(decoded.accelBias));
            memcpy(decoded.gyroBias, packet.data() + packetBytes + sizeof(decoded.accelBias), sizeof(decoded.gyroBias));
            decoded.valid = true;
            if (!ValidImuBias(decoded)) {
                return SIMOU3_ERR_CONFIG_INVALID;
            }
            *bias = decoded;
        }
        imu->hasIntrinsics = true;
    }
    imu->gyroNoiseDensity = segment[0];
    imu->gyroRandomWalk = segment[1];
    imu->accelNoiseDensity = segment[2];
    imu->accelRandomWalk = segment[3];
    imu->timeshiftMs = segment[4];
    memcpy(imu->rotation, segment + 5, sizeof(imu->rotation));
    memcpy(imu->translationMm, segment + 14, sizeof(imu->translationMm));
    memcpy(data, packet.data(), prefixBytes);
    return prefixBytes;
}

int Simou3CameraSettings::SetCalibrationData(
    unsigned short setCommand, unsigned short getCommand, unsigned char* data, int length, int prefixBytes, const calib::ImuCalibration* imu)
{
    return WriteCalibration(setCommand, getCommand, data, length, prefixBytes, imu, nullptr);
}

int Simou3CameraSettings::WriteCalibration(unsigned short setCommand, unsigned short getCommand, unsigned char* data, int length,
                                           int prefixBytes, const calib::ImuCalibration* imu, const calib::ImuBias* bias)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    if (!data || !imu || !imu->hasIntrinsics || length != prefixBytes || (bias && !ValidImuBias(*bias))) {
        return SIMOU3_ERR_CONFIG_INVALID;
    }
    float values[calib::kImuIntrinsicsFloats];
    PackImuIntrinsics(*imu, values);
    float prefix[calib::kRgbCalibFloats] = {};
    memcpy(prefix, data, prefixBytes);
    const int imuOffset = prefixBytes == calib::kStereoCalibBytes ? calib::kStereoImuSegment : calib::kRgbImuSegment;
    if (!IsValidImuIntrinsics(values) || !IsValidImuSegment(prefix + imuOffset)) {
        return SIMOU3_ERR_CONFIG_INVALID;
    }

    std::vector<unsigned char> previous(prefixBytes, 0);
    calib::ImuCalibration previousImu;
    calib::ImuBias current;
    int result = ReadCalibration(getCommand, previous.data(), prefixBytes, prefixBytes, &previousImu, bias ? &current : nullptr, bias != nullptr);
    if (result <= 0) {
        return result;
    }

    const int biasOffset = prefixBytes + calib::kImuExtensionHeaderBytes + sizeof(values);
    const int packetBytes = biasOffset + (bias ? calib::kImuBiasBytes : 0);
    std::vector<unsigned char> packet(packetBytes, 0);
    memcpy(packet.data(), data, prefixBytes);
    const uint32_t tag = bias ? calib::kImuBiasTag : calib::kImuExtensionTag;
    const int32_t requestedStatus = bias ? calib::kImuWithBias : 1;
    if (bias) {
        memcpy(packet.data() + biasOffset, bias->accelBias, sizeof(bias->accelBias));
        memcpy(packet.data() + biasOffset + sizeof(bias->accelBias), bias->gyroBias, sizeof(bias->gyroBias));
    }
    memcpy(packet.data() + prefixBytes, &tag, 4);
    memcpy(packet.data() + prefixBytes + 4, &requestedStatus, 4);
    memcpy(packet.data() + prefixBytes + calib::kImuExtensionHeaderBytes, values, sizeof(values));
    result = sendCmd(setCommand, static_cast<unsigned short>(packetBytes), packet.data());
    if (result != packetBytes + 7) {
        return result <= 0 ? result : -1;
    }
    result = mSock.recvBlock(packet.data(), packetBytes);
    if (result != packetBytes) {
        return result <= 0 ? result : -1;
    }
    uint32_t replyTag = 0;
    int32_t status = 0;
    memcpy(&replyTag, packet.data() + prefixBytes, 4);
    memcpy(&status, packet.data() + prefixBytes + 4, 4);
    if (replyTag != tag || status != requestedStatus) {
        return status < 0 ? status : SIMOU3_ERR_STORAGE_FAILED;
    }

    std::vector<unsigned char> readBack(prefixBytes, 0);
    calib::ImuCalibration readImu;
    result = ReadCalibration(getCommand, readBack.data(), prefixBytes, prefixBytes, &readImu, bias ? &current : nullptr, bias != nullptr);
    if (result <= 0) {
        return result;
    }
    if (bias && (!current.valid || memcmp(current.accelBias, bias->accelBias, sizeof(current.accelBias)) != 0 ||
                 memcmp(current.gyroBias, bias->gyroBias, sizeof(current.gyroBias)) != 0)) {
        return SIMOU3_ERR_STORAGE_FAILED;
    }
    float readValues[calib::kImuIntrinsicsFloats];
    PackImuIntrinsics(readImu, readValues);
    if (!readImu.hasIntrinsics || memcmp(readBack.data(), data, prefixBytes) != 0 || memcmp(values, readValues, sizeof(values)) != 0) {
        return SIMOU3_ERR_STORAGE_FAILED;
    }
    return prefixBytes;
}

int Simou3CameraSettings::setStereoCalibData(unsigned char* data, int len, const calib::ImuCalibration* imu)
{
    if (imu && !imu->hasIntrinsics) {
        const int geometryBytes = calib::kStereoImuSegment * 4;
        if (!data || len < geometryBytes || len > calib::kStereoCalibBytes) {
            return SIMOU3_ERR_CONFIG_INVALID;
        }
        return setStereoCalibData(data, geometryBytes);
    }
    if (!imu) {
        return setStereoCalibData(data, len);
    }
    return SetCalibrationData(CMD_TYPE_SET_STEREO_CALIB_DATA, CMD_TYPE_GET_STEREO_CALIB_DATA, data, len, calib::kStereoCalibBytes, imu);
}

int Simou3CameraSettings::getStereoCalibData(unsigned char* data, int len, calib::ImuCalibration* imu)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    return GetCalibrationData(CMD_TYPE_GET_STEREO_CALIB_DATA, data, len, calib::kStereoCalibBytes, imu);
}

int Simou3CameraSettings::setRGBCalibData(unsigned char* data, int len, const calib::ImuCalibration* imu)
{
    if (imu && !imu->hasIntrinsics) {
        const int geometryBytes = calib::kRgbImuSegment * 4;
        if (!data || len < geometryBytes || len > calib::kRgbCalibBytes) {
            return SIMOU3_ERR_CONFIG_INVALID;
        }
        return setRGBCalibData(data, geometryBytes);
    }
    if (!imu) {
        return setRGBCalibData(data, len);
    }
    return SetCalibrationData(CMD_TYPE_SET_RGB_CALIB_DATA, CMD_TYPE_GET_RGB_CALIB_DATA, data, len, calib::kRgbCalibBytes, imu);
}

int Simou3CameraSettings::getRGBCalibData(unsigned char* data, int len, calib::ImuCalibration* imu)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    return GetCalibrationData(CMD_TYPE_GET_RGB_CALIB_DATA, data, len, calib::kRgbCalibBytes, imu);
}

int Simou3CameraSettings::setFrameRate(int fps)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    unsigned short cmdType = CMD_TYPE_SET_FRAME_RATE;
    unsigned short cmdLen = sizeof(int);
    int ret = sendCmd(cmdType, cmdLen, &fps);
    if (ret <= 0) {
        return ret;
    }

    ret = mSock.recvBlock(&fps, cmdLen);
    return ret;
}
int Simou3CameraSettings::setDownsampleMode(int mode)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    unsigned short cmdType = CMD_TYPE_SET_DOWNSAMPLE_MODE;
    unsigned short cmdLen = sizeof(int);
    int ret = sendCmd(cmdType, cmdLen, &mode);
    if (ret <= 0) {
        return ret;
    }
    ret = mSock.recvBlock(&mode, cmdLen);
    return ret;
}
int Simou3CameraSettings::getFrameRate(int& fps)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    unsigned short cmdType = CMD_TYPE_GET_FRAME_RATE;
    unsigned short cmdLen = sizeof(int);
    int ret = sendGetCmd(cmdType, cmdLen);
    if (ret <= 0) {
        return ret;
    }

    ret = mSock.recvBlock(&fps, cmdLen);
    return ret;
}

int Simou3CameraSettings::setDepthDownsample(bool onoff)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    int downsample = onoff ? 1 : 0;
    unsigned short cmdType = CMD_TYPE_SET_DEPTH_DOWNSAMPLE;
    unsigned short cmdLen = sizeof(int);
    int ret = sendCmd(cmdType, cmdLen, &downsample);
    if (ret <= 0) {
        return ret;
    }
    ret = mSock.recvBlock(&downsample, cmdLen);
    return ret;
}
int Simou3CameraSettings::setRGBDownsample(bool onoff)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    int downsample = onoff ? 1 : 0;
    unsigned short cmdType = CMD_TYPE_SET_RGB_DOWNSAMPLE;
    unsigned short cmdLen = sizeof(int);
    int ret = sendCmd(cmdType, cmdLen, &downsample);
    if (ret <= 0) {
        return ret;
    }
    ret = mSock.recvBlock(&downsample, cmdLen);
    return ret;
}

int Simou3CameraSettings::setStereoDownsample(bool onoff)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    int downsample = onoff ? 1 : 0;
    unsigned short cmdType = CMD_TYPE_SET_STEREO_DOWNSAMPLE;
    unsigned short cmdLen = sizeof(int);
    int ret = sendCmd(cmdType, cmdLen, &downsample);
    if (ret <= 0) {
        return ret;
    }
    ret = mSock.recvBlock(&downsample, cmdLen);
    return ret;
}

int Simou3CameraSettings::setChunkSize(int bytes)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    unsigned int sz = static_cast<unsigned int>(bytes);
    unsigned short cmdType = CMD_TYPE_SET_CHUNK_SIZE;
    unsigned short cmdLen = sizeof(unsigned int);
    int ret = sendCmd(cmdType, cmdLen, &sz);
    if (ret <= 0) {
        return ret;
    }
    ret = mSock.recvBlock(&sz, cmdLen);
    return ret;
}

int Simou3CameraSettings::ExchangeParameter(unsigned short command, unsigned char* data, unsigned short length)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    int result = sendCmd(command, length, data);
    if (result != length + 7) {
        return result <= 0 ? result : -1;
    }
    result = mSock.recvBlock(data, length);
    if (result != length) {
        return result <= 0 ? result : -1;
    }
    int32_t status = 0;
    memcpy(&status, data, 4);
    if (status == 0 && (command == CMD_TYPE_GET_MAC || command == kSetModelType || command == kGetModelType ||
                        (command >= kSetRgbCompression && command <= kGetStereoCompression))) {
        return SIMOU3_ERR_NOT_SUPPORTED;
    }
    return status == 1 ? result : (status < 0 ? status : -1);
}

int Simou3CameraSettings::ReadTextParameter(unsigned short command, std::string& value)
{
    unsigned char data[68] = {};
    int result = ExchangeParameter(command, data, sizeof(data));
    if (result <= 0) {
        return result;
    }
    const char* text = reinterpret_cast<const char*>(data + 4);
    const void* end = memchr(text, 0, 64);
    if (!end || text[0] == 0) {
        return SIMOU3_ERR_INFO_UNAVAILABLE;
    }
    value.assign(text, static_cast<const char*>(end) - text);
    return result;
}

int Simou3CameraSettings::getAppVersion(std::string& app)
{
    return ReadTextParameter(CMD_TYPE_GET_APP_VERSION, app);
}

int Simou3CameraSettings::getCameraSN(std::string& sn)
{
    return ReadTextParameter(CMD_TYPE_GET_CAMERA_SN, sn);
}

int Simou3CameraSettings::setCameraSN(const std::string& sn)
{
    if (sn.empty() || sn.size() >= 64) {
        return SIMOU3_ERR_CONFIG_INVALID;
    }
    for (unsigned char ch : sn) {
        if (!((ch >= '0' && ch <= '9') || (ch >= 'A' && ch <= 'Z') || (ch >= 'a' && ch <= 'z') || ch == '-' || ch == '_')) {
            return SIMOU3_ERR_CONFIG_INVALID;
        }
    }
    unsigned char data[68] = {};
    memcpy(data + 4, sn.data(), sn.size());
    return ExchangeParameter(CMD_TYPE_SET_CAMERA_SN, data, sizeof(data));
}

int Simou3CameraSettings::getHardwareVersion(std::string& hardware)
{
    return ReadTextParameter(CMD_TYPE_GET_HARDWARE_VERSION, hardware);
}

int Simou3CameraSettings::getProductModelVersion(std::string& product)
{
    return ReadTextParameter(CMD_TYPE_GET_PRODUCT_MODEL_VERSION, product);
}

int Simou3CameraSettings::GetKernelVersion(std::string& version)
{
    return ReadTextParameter(0x001A, version);
}

int Simou3CameraSettings::GetCameraLibVersion(std::string& version)
{
    return ReadTextParameter(0x001B, version);
}

static constexpr unsigned short kNetworkBytes = 16;
static constexpr unsigned short kNetworkMacBytes = 6;
static constexpr unsigned short kNetworkWithMacBytes = kNetworkBytes + kNetworkMacBytes;

static int MacHexDigit(char value)
{
    if (value >= '0' && value <= '9') {
        return value - '0';
    }
    if (value >= 'A' && value <= 'F') {
        return value - 'A' + 10;
    }
    if (value >= 'a' && value <= 'f') {
        return value - 'a' + 10;
    }
    return -1;
}

static bool ParseNetworkMac(const std::string& text, unsigned char* mac)
{
    if (text.size() != 17) {
        return false;
    }
    bool nonzero = false;
    for (size_t index = 0; index < 6; ++index) {
        const size_t offset = index * 3;
        const int high = MacHexDigit(text[offset]);
        const int low = MacHexDigit(text[offset + 1]);
        if (high < 0 || low < 0 || (index < 5 && text[offset + 2] != ':')) {
            return false;
        }
        mac[index] = static_cast<unsigned char>((high << 4) | low);
        nonzero = nonzero || mac[index] != 0;
    }
    return nonzero && (mac[0] & 1u) == 0;
}

int Simou3CameraSettings::SetNetworkConfig(const NetworkConfig& config)
{
    uint32_t addresses[3] = {};
    if (inet_pton(AF_INET, config.ip.c_str(), &addresses[0]) != 1 || inet_pton(AF_INET, config.netmask.c_str(), &addresses[1]) != 1 ||
        inet_pton(AF_INET, config.gateway.c_str(), &addresses[2]) != 1) {
        return SIMOU3_ERR_CONFIG_INVALID;
    }
    uint32_t ip = ntohl(addresses[0]);
    uint32_t mask = ntohl(addresses[1]);
    uint32_t gateway = ntohl(addresses[2]);
    uint32_t inverse = ~mask;
    auto validHost = [mask](uint32_t address) {
        uint32_t host = address & ~mask;
        return (address >> 24) != 0 && (address >> 24) != 127 && (address >> 24) < 224 && host != 0 && host != ~mask;
    };
    if (mask == 0 || inverse == 0 || (inverse & (inverse + 1)) != 0 || !validHost(ip) ||
        (gateway != 0 && (!validHost(gateway) || (gateway & mask) != (ip & mask) || gateway == ip))) {
        return SIMOU3_ERR_CONFIG_INVALID;
    }
    unsigned char data[kNetworkWithMacBytes] = {};
    memcpy(data + 4, addresses, sizeof(addresses));
    if (config.mac.empty()) {
        return ExchangeParameter(CMD_TYPE_SET_IP, data, kNetworkBytes);
    }
    if (!ParseNetworkMac(config.mac, data + kNetworkBytes)) {
        return SIMOU3_ERR_CONFIG_INVALID;
    }
    return ExchangeParameter(CMD_TYPE_SET_IP, data, sizeof(data));
}

int Simou3CameraSettings::GetNetworkConfig(NetworkConfig& config)
{
    unsigned char data[kNetworkBytes] = {};
    const int result = ExchangeParameter(CMD_TYPE_GET_IP, data, sizeof(data));
    if (result <= 0) {
        return result;
    }
    char ip[INET_ADDRSTRLEN];
    char mask[INET_ADDRSTRLEN];
    char gateway[INET_ADDRSTRLEN];
    if (!inet_ntop(AF_INET, data + 4, ip, sizeof(ip)) || !inet_ntop(AF_INET, data + 8, mask, sizeof(mask)) ||
        !inet_ntop(AF_INET, data + 12, gateway, sizeof(gateway))) {
        return -1;
    }
    unsigned char macReply[4 + kNetworkMacBytes] = {};
    const int macResult = ExchangeParameter(CMD_TYPE_GET_MAC, macReply, sizeof(macReply));
    if (macResult <= 0 && macResult != SIMOU3_ERR_NOT_SUPPORTED && macResult != SIMOU3_ERR_INFO_UNAVAILABLE) {
        return macResult;
    }

    config.ip = ip;
    config.netmask = mask;
    config.gateway = gateway;
    config.mac.clear();
    if (macResult > 0) {
        const unsigned char* mac = macReply + 4;
        char text[18];
        snprintf(text, sizeof(text), "%02x:%02x:%02x:%02x:%02x:%02x", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
        config.mac = text;
        return kNetworkWithMacBytes;
    }
    return result;
}

int Simou3CameraSettings::setRegistrationSwitch(bool onoff)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    unsigned short cmdType = CMD_TYPE_SET_REGISTRATION_SWITCH;
    unsigned short cmdLen = sizeof(int);
    int onoffLocal = onoff ? 1 : 0;
    int ret = sendCmd(cmdType, cmdLen, &onoffLocal);
    if (ret <= 0) {
        return ret;
    }
    ret = mSock.recvBlock(&onoffLocal, cmdLen);
    return ret;
}

int Simou3CameraSettings::getRegistrationSwitch(bool& onoff)
{
    std::lock_guard<std::mutex> lock(mCommandMutex);
    int32_t response[2] = {};
    const int sent = sendGetCmd(CMD_TYPE_GET_REGISTRATION_SWITCH, sizeof(response));
    if (sent <= 0) {
        return sent;
    }
    const int received = mSock.recvBlock(response, sizeof(response));
    if (received != sizeof(response)) {
        return received <= 0 ? received : -1;
    }
    if (response[0] == 0) {
        return SIMOU3_ERR_NOT_SUPPORTED;
    }
    if (response[0] != 1 || (response[1] != 0 && response[1] != 1)) {
        return response[0] < 0 ? response[0] : SIMOU3_ERR_CONFIG_INVALID;
    }
    onoff = response[1] != 0;
    return received;
}

int Simou3CameraSettings::sendGetCmd(unsigned short cmdType, unsigned short len)
{
    std::vector<unsigned char> zero(len, 0);
    return sendCmd(cmdType, len, zero.data());
}

int Simou3CameraSettings::sendCmd(unsigned short cmdType, unsigned short len, const void* data)
{
    if (mSock.valid()) {
        mNextReconnect = std::chrono::steady_clock::time_point();
    } else {
        const auto now = std::chrono::steady_clock::now();
        if (!mAutoReconnect || now < mNextReconnect) {
            return -1;
        }

        mNextReconnect = now + kReconnectInterval;
        if (!mSock.connectTcp(mIP, mPort)) {
            return -1;
        }
        simou3_log("settings channel reconnected");
    }

    std::vector<unsigned char> sendBufV(7 + len);
    unsigned char* sendBuf = sendBufV.data();
    sendBuf[0] = 'C';
    sendBuf[1] = 'M';
    sendBuf[2] = 'D';

    unsigned short cmdTypeLocal = cmdType;
    unsigned short cmdLenLocal = len;
    memcpy(sendBuf + 3, &cmdTypeLocal, 2);
    memcpy(sendBuf + 5, &cmdLenLocal, 2);
    memcpy(sendBuf + 7, data, len);
    int ret = mSock.sendBlock(sendBuf, 7 + len);
    if (ret <= 0) {
        return ret;
    }
    return ret;
}

} // namespace movesense
