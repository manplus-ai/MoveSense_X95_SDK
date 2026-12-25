// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Humanplus Intelligent Robotics Technology Co.,Ltd. All rights reserved.

#pragma once
#include <cstdint>
#include <string>
#include <vector>

#ifdef _WIN32
#include <Winsock2.h>
typedef SOCKET socket_t;
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
typedef int socket_t;
#endif

#define SIMOU3_ERR_NOT_SUPPORTED (-100)
#define SIMOU3_ERR_ROI_INVALID (-101)
#define SIMOU3_ERR_ROI_REJECTED (-102)
#define SIMOU3_ERR_TRIGGER_MODE_INVALID (-103)
#define SIMOU3_ERR_TRIGGER_REJECTED (-104)
#define SIMOU3_ERR_CONFIG_INVALID (-105)
#define SIMOU3_ERR_STORAGE_FAILED (-106)
#define SIMOU3_ERR_INFO_UNAVAILABLE (-107)
#define SIMOU3_ERR_CONFIG_BUSY (-108)
#define SIMOU3_ERR_CONFIG_APPLY_FAILED (-109)

namespace movesense {

struct NetworkConfig {
    std::string ip;
    std::string netmask;
    std::string gateway;
    std::string mac;
};

struct CameraInfo {
    std::string ip;
    int port;
    uint32_t mode;
    uint32_t len;
    std::string mac;
    std::string gateway;
    std::string netmask;
    bool isX95 = false;

    CameraInfo() : ip(""), port(0), mode(0), len(0), mac(""), gateway(""), netmask("") {}
};
struct NetworkInterface {
    std::string name;
    std::string ip;
    std::string netmask;
    std::string broadcast;

    NetworkInterface() : name(""), ip(""), netmask(""), broadcast("") {}
};

enum class PFormat : uint8_t { PF_Y8 = 0, PF_NV21 = 1, PF_DEPTH16 = 2, PF_JPEG = 4 };
enum class CompressionCodec : uint8_t { Jpeg = 1 };
enum class RoiStream : uint32_t { LeftRaw = 0, RightRaw = 1, RgbRaw = 2, LeftRect = 3, RightRect = 4, RgbRect = 5 };

enum class IspChannel : uint32_t { Stereo = 0, Rgb = 1 };

enum class DualExposurePhase : uint8_t { Unknown = 0, Low = 1, High = 2 };

struct DualExposureConfig {
    bool highReference = true;
    uint32_t highExposureUs = 10000;
    uint32_t highGain = 128;
    uint32_t lowExposureUs = 2000;
    uint32_t lowGain = 128;
    bool fusionEnabled = false;
};

enum class DepthMatchGroup : int32_t { PreDownsample = 0, FullResolution = 1 };

enum class DepthMaskMode : uint8_t {
    Mask1x1 = 0,
    Mask3x3 = 1,
    Mask5x5 = 2,
    Mask7x7 = 3,
    Mask9x9 = 4,
    Mask11x11 = 5,
    Mask13x13 = 6,
    Mask15x15 = 7,
    Mask17x17 = 8
};

enum class DepthSpeedAccuracyMode : uint8_t { Speed = 0, Accuracy = 1 };

enum class DepthBackgroundMode : uint8_t { None = 0, LowLight = 1, NormalLight = 2, HighLight = 3 };

enum class DepthOptimizationMode : uint8_t { Default = 0, Adaptive = 1 };

struct DepthMatchConfig {
    bool isPostProc = false;
    bool isFilterDispByConf = false;
    bool isEnableDispSubpixel = false;
    DepthMaskMode maskMode = DepthMaskMode::Mask9x9;
    DepthSpeedAccuracyMode speedAccuracyMode = DepthSpeedAccuracyMode::Speed;
    DepthBackgroundMode bgMode = DepthBackgroundMode::None;
    DepthOptimizationMode optiMode = DepthOptimizationMode::Default;
    int dispNum = 0;
    int dispStartPos = 0;
    int firstPenaltyCoef = 0;
    int secondPenaltyCoef = 0;
    int fgInitCostZeroThr = 0;
    int localFeature = 0;
    int confFilterDispThr = 0;
    int aggregateCoef = 0;
    int uniqueRatio = 0;
    int minZ = 0;
    int maxZ = 0;
};

constexpr unsigned kIspLevelMin = 0;
constexpr unsigned kIspLevelMax = 100;
constexpr float kIspWbGainMin = 0.0f;
constexpr float kIspWbGainMax = 4095.0f / 256.0f;

constexpr int kTriggerModeAuto = 0;
constexpr int kTriggerModeSoft = 1;
constexpr int kTriggerModeExternal = 2;

#pragma pack(push, 1)
struct DetectionBox {
    float x1, y1, x2, y2;
    float score;
    int32_t classId;
};
#pragma pack(pop)

enum class ModelType : uint32_t { Unknown = 0, Detection = 1, Segmentation = 2 };

struct SegmentationResult : DetectionBox {
    SegmentationResult() : DetectionBox {} {}
    int maskX = 0;
    int maskY = 0;
    int maskWidth = 0;
    int maskHeight = 0;
    int maskStride = 0;
    std::vector<uint8_t> mask;
    const uint8_t* maskData() const;
    bool maskAt(int x, int y) const;
};

class MovesenseFrame {
public:
    struct Plane {
        bool has = false;
        uint8_t status = 0;
        uint16_t width = 0, height = 0;
        PFormat format = PFormat::PF_Y8;
        uint64_t pts = 0, tsend = 0;
        uint64_t recvStart = 0, recvEnd = 0;
        std::vector<uint8_t> data;
        uint32_t totalLen = 0, recvBytes = 0;
        bool complete() const
        {
            return has && (status != 0 || recvBytes == totalLen);
        }
        bool degraded() const
        {
            return has && status != 0;
        }
    };
    enum { L_RAW = 0, R_RAW, RGB_RAW, L_RECT, R_RECT, RGB_RECT, DEPTH, SEG, PLANE_N };

    // The frame counter may be inaccurate. Use Plane::pts instead.
    uint32_t frameCnt() const
    {
        return m_frameCnt;
    }
    DualExposurePhase exposurePhase() const
    {
        return m_exposurePhase;
    }
    const Plane& leftRaw() const
    {
        return m_planes[L_RAW];
    }
    const Plane& rightRaw() const
    {
        return m_planes[R_RAW];
    }
    const Plane& rgbRaw() const
    {
        return m_planes[RGB_RAW];
    }
    const Plane& leftRect() const
    {
        return m_planes[L_RECT];
    }
    const Plane& rightRect() const
    {
        return m_planes[R_RECT];
    }
    const Plane& rgbRect() const
    {
        return m_planes[RGB_RECT];
    }
    const Plane& depth() const
    {
        return m_planes[DEPTH];
    }
    const Plane& seg() const
    {
        return m_planes[SEG];
    }

    ModelType modelType() const;
    std::vector<SegmentationResult> segmentations() const;
    const std::vector<DetectionBox>& detections() const
    {
        return m_detections;
    }

    int detCoordW() const
    {
        return m_detCoordW;
    }
    
    int detCoordH() const
    {
        return m_detCoordH;
    }

    static int labelToIdx(uint8_t label)
    {
        switch (label) {
            case 0:
                return L_RAW;
            case 1:
                return R_RAW;
            case 2:
                return RGB_RAW;
            case 3:
                return L_RECT;
            case 4:
                return R_RECT;
            case 5:
                return RGB_RECT;
            case 10:
                return DEPTH;
            case 20:
                return SEG;
            default:
                return -1;
        }
    }
    static int idxToLabel(int idx)
    {
        static const int L[PLANE_N] = { 0, 1, 2, 3, 4, 5, 10, 20 };
        return L[idx];
    }

    uint32_t m_frameCnt = 0;
    bool m_degraded = false;
    DualExposurePhase m_exposurePhase = DualExposurePhase::Unknown;
    Plane m_planes[PLANE_N];
    std::vector<DetectionBox> m_detections;
    int m_detCoordW = 0, m_detCoordH = 0;
};

struct Imu {
    int16_t ax, ay, az;
    int16_t gx, gy, gz;
    int16_t temp;
    uint64_t timestampUs;
};

struct Simou3Stats {
    uint64_t emptyPkt = 0;
    uint64_t abnormalPkt = 0;
    uint64_t incompleteDrop = 0;
    uint64_t overwrite = 0;
    uint64_t corrupt = 0;
};

} // namespace movesense
