// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Humanplus Intelligent Robotics Technology Co.,Ltd. All rights reserved.

#pragma once
#include "Simou3CalibLayout.h"
#include "Simou3CameraScan.h"
#include "Simou3CameraSettings.h"
#include "Simou3CameraTransfer.h"
#include "Simou3Types.h"

#include <mutex>
#include <string>
#include <vector>

namespace movesense {

class Simou3Camera {
public:
    Simou3Camera(std::string ip = "192.168.1.70");
    ~Simou3Camera();

    bool isCameraOnline();
    int openCamera(int mode);
    int subscribe(int mode);
    int closeCamera();

    bool getFrame(MovesenseFrame& out);
    bool getFrame(MovesenseFrame& out, int timeoutMs);
    Simou3Stats getStats();
    void setDropDegradedFrame(bool onoff);
    int getIMU(std::vector<Imu>& out, int num = 200);
    int alignTimeToHost();

    int openCameraSettings();
    int closeCameraSettings();

    int setTriggerMode(int mode);
    int getTriggerMode(int& mode);
    int setTriggerOut(int out);
    int getTriggerOut(int& out);
    int triggerFrame();

    int setModelType(ModelType type);
    int getModelType(ModelType& type);
    bool isStreaming() const;
    int getCameraType(int& type);
    int getDepthUnitMm(double& unitMm);
    int setDualExposureEnabled(bool enable);
    int getDualExposureEnabled(bool& enable);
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

    int setRoi(RoiStream stream, bool enable, unsigned x1, unsigned y1, unsigned x2, unsigned y2);
    int getRoi(RoiStream stream, bool& enable, unsigned& x1, unsigned& y1, unsigned& x2, unsigned& y2);
    int setStereoExposureRoi(bool enable, unsigned x1, unsigned y1, unsigned x2, unsigned y2);
    int getStereoExposureRoi(bool& enable, unsigned& x1, unsigned& y1, unsigned& x2, unsigned& y2);
    int setRgbExposureRoi(bool enable, unsigned x1, unsigned y1, unsigned x2, unsigned y2);
    int getRgbExposureRoi(bool& enable, unsigned& x1, unsigned& y1, unsigned& x2, unsigned& y2);
    int setRgbExposureRoiProjection(bool enable, double distanceM = 1.0);
    int getRgbExposureRoiProjection(bool& enable, double& distanceM);

    int setStereoColorAdjust(bool enable, unsigned brightness, unsigned contrast, unsigned saturation, unsigned hue);
    int getStereoColorAdjust(bool& enable, unsigned& brightness, unsigned& contrast, unsigned& saturation, unsigned& hue);
    int setRGBColorAdjust(bool enable, unsigned brightness, unsigned contrast, unsigned saturation, unsigned hue);
    int getRGBColorAdjust(bool& enable, unsigned& brightness, unsigned& contrast, unsigned& saturation, unsigned& hue);

    int setStereoSharpen(bool enable, unsigned strength);
    int getStereoSharpen(bool& enable, unsigned& strength, unsigned& textureStrength, unsigned& edgeStrength);
    int setRGBSharpen(bool enable, unsigned strength);
    int getRGBSharpen(bool& enable, unsigned& strength, unsigned& textureStrength, unsigned& edgeStrength);

    int setStereoAutoWb(bool autoMode);
    int getStereoAutoWb(bool& autoMode);
    int setRGBAutoWb(bool autoMode);
    int getRGBAutoWb(bool& autoMode);

    int setStereoWbGain(float rGain, float gGain, float bGain);
    int getStereoWbGain(float& rGain, float& gGain, float& bGain);
    int setRGBWbGain(float rGain, float gGain, float bGain);
    int getRGBWbGain(float& rGain, float& gGain, float& bGain);

    int setStereoCalibData(unsigned char* data, int len = calib::kStereoCalibBytes);
    int getStereoCalibData(unsigned char* data, int len = calib::kStereoCalibBytes);

    int setRGBCalibData(unsigned char* data, int len = calib::kRgbCalibBytes);
    int getRGBCalibData(unsigned char* data, int len = calib::kRgbCalibBytes);

    int setStereoCalibData(unsigned char* data, int len, const calib::ImuCalibration* imu);
    int getStereoCalibData(unsigned char* data, int len, calib::ImuCalibration* imu);
    int setRGBCalibData(unsigned char* data, int len, const calib::ImuCalibration* imu);
    int getRGBCalibData(unsigned char* data, int len, calib::ImuCalibration* imu);

    int setStereoCalibData(const calib::StereoCalibration& calibration);
    int getStereoCalibData(calib::StereoCalibration& calibration);

    int setRGBCalibData(const calib::RgbCalibration& calibration);
    int getRGBCalibData(calib::RgbCalibration& calibration);

    int setStereoCalibData(const calib::StereoCalibration& calibration, const calib::ImuBias& bias);
    int getStereoCalibData(calib::StereoCalibration& calibration, calib::ImuBias& bias);
    int setRGBCalibData(const calib::RgbCalibration& calibration, const calib::ImuBias& bias);
    int getRGBCalibData(calib::RgbCalibration& calibration, calib::ImuBias& bias);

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

    int getAppVersion(std::string& version);
    int setCameraSN(const std::string& sn);
    int getCameraSN(std::string& sn);
    int getHardwareVersion(std::string& hardware);
    int getProductModelVersion(std::string& product);
    int GetKernelVersion(std::string& version);
    int GetCameraLibVersion(std::string& version);

    bool isCameraOnline(std::string ip);

    int scanSingleCamera(std::string ip, CameraInfo& cameraInfo);

    std::vector<CameraInfo> scanAllCameras(std::string broadcastIP = "255.255.255.255");

    std::vector<CameraInfo> scanAllNetworkInterfaces();

    void setScanTimeout(int timeoutMS);

    void setScanPort(int port);

    static std::vector<CameraInfo> scanCameras(std::string broadcastIP = "255.255.255.255", int port = 5004, int timeoutMS = 2000);

    static std::vector<CameraInfo> scanCamerasAllInterfaces(int port = 5004, int timeoutMS = 2000);

private:
    int WriteStereoCalibration(const calib::StereoCalibration& calibration, const calib::ImuBias* bias);
    int ReadStereoCalibration(calib::StereoCalibration& calibration, calib::ImuBias* bias);
    int WriteRgbCalibration(const calib::RgbCalibration& calibration, const calib::ImuBias* bias);
    int ReadRgbCalibration(calib::RgbCalibration& calibration, calib::ImuBias* bias);
    int OpenStreamLocked(int mode);
    int OpenSettings();
    int CloseSettings();
    void ApplyDualExposureFilter();
    bool RefreshDualExposureFilter();

    Simou3CameraTransfer mSimou3CameraTransfer;
    Simou3CameraSettings mSimou3CameraSettings;
    Simou3CameraScan mSimou3CameraScan;

    std::string mIp;
    int mTransferMode;
    std::mutex mSettingsStateMutex;
    bool mAutoTrigger = false;
    bool mDualExposureEnabled = false;
    bool mHasOpenedStream = false;
    bool mSettingsOpen = false;
};

void simou3_get_version(int* major, int* minor, int* patch);
const char* simou3_get_version_string();

} // namespace movesense
