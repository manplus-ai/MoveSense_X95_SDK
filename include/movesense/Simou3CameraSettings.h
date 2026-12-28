// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Humanplus Intelligent Robotics Technology Co.,Ltd. All rights reserved.

#pragma once
#include "Simou3CalibLayout.h"
#include "Simou3Net.h"
#include "Simou3Types.h"

#include <chrono>
#include <cstdint>
#include <mutex>
#include <string>

namespace movesense {

class Simou3CameraSettings {
public:
    Simou3CameraSettings(std::string ip = "192.168.1.70", int port = 5002);

    int connectToCamera();
    int disconnectCamera();

    int setTriggerMode(int mode);
    int getTriggerMode(int& mode);

    int setTriggerOut(int out);
    int getTriggerOut(int& out);

    int triggerFrame();
    int getCameraType(int& type);
    int getDepthUnitMm(double& unitMm);
    int setDualExposureEnabled(bool enable);
    int getDualExposureEnabled(bool& enable);
    int setModelType(ModelType type);
    int getModelType(ModelType& type);
    int setDualExposureConfig(const DualExposureConfig& config);
    int getDualExposureConfig(DualExposureConfig& config);
    int setDepthConfig(DepthMatchGroup group, const DepthMatchConfig& config);
    int getDepthConfig(DepthMatchGroup group, DepthMatchConfig& config);
    int setRgbCompression(bool enabled, CompressionCodec codec = CompressionCodec::Jpeg);
    int getRgbCompression(bool& enabled, CompressionCodec& codec);
    int setStereoCompression(bool enabled, CompressionCodec codec = CompressionCodec::Jpeg);
    int getStereoCompression(bool& enabled, CompressionCodec& codec);

    int setStereoExposure(unsigned expus);
    int getStereoExposure(unsigned& expus);

    int setStereoGain(float gain);
    int getStereoGain(float& gain);

    int setStereoMaxExposure(unsigned expus);
    int getStereoMaxExposure(unsigned& expus);
    int setStereoMinExposure(unsigned expus);
    int getStereoMinExposure(unsigned& expus);
    int setStereoMaxGain(float gain);
    int getStereoMaxGain(float& gain);
    int setStereoMinGain(float gain);
    int getStereoMinGain(float& gain);

    int setStereoAutoExpo(int onoff);
    int setStereoAutoExpoDesiredBin(int brightness);
    int getStereoAutoExpoDesiredBin(int& brightness);

    int setRGBAutoExpo(int onoff);
    int setRGBAutoExpoDesiredBin(int brighness);
    int getRGBAutoExpoDesiredBin(int& brightness);
    int setRGBExposure(unsigned expus);
    int getRGBExposure(unsigned& expus);
    int setRGBGain(float gain);
    int getRGBGain(float& gain);
    int setRGBMaxExposure(unsigned expus);
    int getRGBMaxExposure(unsigned& expus);
    int setRGBMinExposure(unsigned expus);
    int getRGBMinExposure(unsigned& expus);
    int setRGBMaxGain(float gain);
    int getRGBMaxGain(float& gain);
    int setRGBMinGain(float gain);
    int getRGBMinGain(float& gain);

    int setDOEPower(unsigned power);
    int getDOEPower(unsigned& power);
    int setRoi(unsigned stream, bool enable, unsigned x1, unsigned y1, unsigned x2, unsigned y2);
    int getRoi(unsigned stream, bool& enable, unsigned& x1, unsigned& y1, unsigned& x2, unsigned& y2);
    int setStereoExposureRoi(bool enable, unsigned x1, unsigned y1, unsigned x2, unsigned y2);
    int getStereoExposureRoi(bool& enable, unsigned& x1, unsigned& y1, unsigned& x2, unsigned& y2);
    int setRgbExposureRoi(bool enable, unsigned x1, unsigned y1, unsigned x2, unsigned y2);
    int getRgbExposureRoi(bool& enable, unsigned& x1, unsigned& y1, unsigned& x2, unsigned& y2);
    int setRgbExposureRoiProjection(bool enable, double distanceM);
    int getRgbExposureRoiProjection(bool& enable, double& distanceM);

    int setColorAdjust(IspChannel channel, bool enable, unsigned brightness, unsigned contrast, unsigned saturation, unsigned hue);
    int getColorAdjust(IspChannel channel, bool& enable, unsigned& brightness, unsigned& contrast, unsigned& saturation, unsigned& hue);
    int setSharpen(IspChannel channel, bool enable, unsigned strength);
    int getSharpen(IspChannel channel, bool& enable, unsigned& strength, unsigned& textureStrength, unsigned& edgeStrength);
    int setWhiteBalanceAuto(IspChannel channel, bool autoMode);
    int getWhiteBalanceAuto(IspChannel channel, bool& autoMode);
    int setWhiteBalanceGain(IspChannel channel, float rGain, float gGain, float bGain);
    int getWhiteBalanceGain(IspChannel channel, float& rGain, float& gGain, float& bGain);
    static int checkRoi(unsigned x1, unsigned y1, unsigned x2, unsigned y2);

    int setStereoCalibData(unsigned char* data, int len = calib::kStereoCalibBytes);
    int getStereoCalibData(unsigned char* data, int len = calib::kStereoCalibBytes);

    int setRGBCalibData(unsigned char* data, int len = calib::kRgbCalibBytes);
    int getRGBCalibData(unsigned char* data, int len = calib::kRgbCalibBytes);

    int setStereoCalibData(unsigned char* data, int len, const calib::ImuCalibration* imu);
    int getStereoCalibData(unsigned char* data, int len, calib::ImuCalibration* imu);
    int setRGBCalibData(unsigned char* data, int len, const calib::ImuCalibration* imu);
    int getRGBCalibData(unsigned char* data, int len, calib::ImuCalibration* imu);

    int setStereoCalibData(unsigned char* data, int len, const calib::ImuCalibration* imu, const calib::ImuBias& bias);
    int getStereoCalibData(unsigned char* data, int len, calib::ImuCalibration* imu, calib::ImuBias& bias);
    int setRGBCalibData(unsigned char* data, int len, const calib::ImuCalibration* imu, const calib::ImuBias& bias);
    int getRGBCalibData(unsigned char* data, int len, calib::ImuCalibration* imu, calib::ImuBias& bias);

    int setFrameRate(int fps);
    int getFrameRate(int& fps);
    int setDownsampleMode(int mode);

    int setDepthDownsample(bool onoff);
    int setRGBDownsample(bool onoff);
    int setStereoDownsample(bool onoff);

    int setChunkSize(int bytes);

    int setRegistrationSwitch(bool onoff);
    int getRegistrationSwitch(bool& onoff);

    int SetNetworkConfig(const NetworkConfig& config);
    int GetNetworkConfig(NetworkConfig& config);
    int getAppVersion(std::string& app);
    int setCameraSN(const std::string& sn);
    int getCameraSN(std::string& sn);
    int getHardwareVersion(std::string& hardware);
    int getProductModelVersion(std::string& product);
    int GetKernelVersion(std::string& version);
    int GetCameraLibVersion(std::string& version);

public:
    std::string mIP;
    int mPort;

private:
    int SetCalibrationData(
        unsigned short setCommand, unsigned short getCommand, unsigned char* data, int length, int prefixBytes, const calib::ImuCalibration* imu);
    int GetCalibrationData(unsigned short command, unsigned char* data, int length, int prefixBytes, calib::ImuCalibration* imu);
    int ReadCalibration(unsigned short command, unsigned char* data, int length, int prefixBytes,
                        calib::ImuCalibration* imu, calib::ImuBias* bias, bool requireBiasSupport);
    int WriteCalibration(unsigned short setCommand, unsigned short getCommand, unsigned char* data, int length, int prefixBytes,
                         const calib::ImuCalibration* imu, const calib::ImuBias* bias);
    int ExchangeParameter(unsigned short command, unsigned char* data, unsigned short length);
    int SetCompression(unsigned short command, bool enabled, CompressionCodec codec);
    int GetCompression(unsigned short command, bool& enabled, CompressionCodec& codec);
    int ExchangeStatusWords(unsigned short command, int32_t (&data)[6]);
    int ExchangeDepthConfig(unsigned short command, DepthMatchGroup group, unsigned char* data);
    int ReadTriggerMode(int& mode);
    int GetAutoExpoDesiredBin(unsigned short command, int& brightness);
    int SetExposureRoi(unsigned short command, bool enable, unsigned x1, unsigned y1, unsigned x2, unsigned y2);
    int GetExposureRoi(unsigned short command, bool& enable, unsigned& x1, unsigned& y1, unsigned& x2, unsigned& y2);
    int ReadTextParameter(unsigned short command, std::string& value);
    Simou3Net mSock;
    std::mutex mCommandMutex;
    bool mAutoReconnect = false;
    std::chrono::steady_clock::time_point mNextReconnect;
    int sendCmd(unsigned short cmdType, unsigned short len, const void* data);
    int sendGetCmd(unsigned short cmdType, unsigned short len);
};

} // namespace movesense
