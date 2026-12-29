// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Humanplus Intelligent Robotics Technology Co.,Ltd. All rights reserved.

#include "movesense/Simou3CameraTransfer.h"
#include "movesense/Simou3Camera.h"

#include "Simou3Internal.h"
#include "Simou3Log.h"
#include "movesense/transfer_mode_def.h"

#include <algorithm>
#include <limits>
#include <cmath>
#include <cstring>

namespace movesense {

static constexpr uint8_t kWireJpegY8 = 4;
static constexpr uint8_t kWireJpegNv21 = 5;
static constexpr int64_t kSubscriptionGraceUs = 5000000;
static constexpr uint32_t kImageMask = TRANSFER_MODE_L_ORIGN | TRANSFER_MODE_R_ORIGN | TRANSFER_MODE_RGB_ORIGN |
    TRANSFER_MODE_L_RECTIFIED | TRANSFER_MODE_R_RECTIFIED | TRANSFER_MODE_RGB_RECTIFIED | TRANSFER_MODE_DEPTH | TRANSFER_MODE_SEG;

struct Simou3ChunkHdr {
    uint32_t fc = 0, chunkStart = 0, chunkEnd = 0, totalLen = 0;
    uint8_t label = 0, flags = 0, status = 0, fmt = 0;
    DualExposurePhase exposurePhase = DualExposurePhase::Unknown;
    uint16_t w = 0, h = 0;
    uint64_t tsend = 0, pts = 0, recvNow = 0;
    bool isHead = false;
};

static int64_t SteadyTimeUs()
{
    return std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

static uint64_t simou3_now_us()
{
    static const int64_t kEpochOffsetUs = std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count() - SteadyTimeUs();
    return static_cast<uint64_t>(SteadyTimeUs() + kEpochOffsetUs);
}

class Simou3CameraTransfer::TimeSync
{
public:
    explicit TimeSync(Simou3CameraTransfer& transfer) : m_transfer(transfer) {}

    void OnStreamStopped();
    int Align();
    void SetFixedOffset(int64_t offsetUs);
    int64_t GetOffset() const;

    std::mutex m_mutex;
    int64_t m_emptyDeadlineUs = 0;

private:
    int64_t OffsetAt(int64_t nowUs) const;

    Simou3CameraTransfer& m_transfer;
    std::mutex m_probeMutex;
    uint32_t m_sequence = 0;
    bool m_hasAligned = false;
    uint64_t m_generation = 0;
    int64_t m_offsetUs = 0;
    int64_t m_targetUs = 0;
    int64_t m_offsetSetUs = 0;
};

void Simou3CameraTransfer::TimeSync::OnStreamStopped()
{
    std::lock_guard<std::mutex> lock(m_mutex);
    ++m_generation;
}

int Simou3CameraTransfer::TimeSync::Align()
{
    constexpr int kPort = 5000;
    constexpr int kProbes = 16;
    constexpr int kMaxDelayUs = 5000;
    constexpr uint32_t kMagic = 0x53335453;
    struct SampleSet {
        int accepted = 0;
        int64_t delayUs = kMaxDelayUs + 1;
        int64_t offsetUs = 0;
    };

    std::lock_guard<std::mutex> probeLock(m_probeMutex);
    uint64_t generation = 0;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        generation = m_generation;
    }

    SampleSet legacy, echoed;
    for (int i = 0; i < kProbes; ++i) {
        Simou3Net net;
        if (!net.openUdp(50)) {
            return -1;
        }

        unsigned char request[16] = {};
        const uint32_t sequence = ++m_sequence;
        const int64_t t1 = static_cast<int64_t>(simou3_now_us());
        memcpy(request, &kMagic, sizeof(kMagic));
        memcpy(request + 4, &sequence, sizeof(sequence));
        memcpy(request + 8, &t1, sizeof(t1));
        if (net.sendTo(m_transfer.mIP, kPort, request, sizeof(request)) != sizeof(request)) {
            continue;
        }

        unsigned char reply[64];
        std::string sender;
        int port = 0;
        const int size = net.recvFrom(reply, sizeof(reply), &sender, &port);
        const int64_t t4 = static_cast<int64_t>(simou3_now_us());
        if (sender != m_transfer.mIP || port != kPort || (size != 16 && size != 32)) {
            continue;
        }
        const bool echo = size == 32;
        if (echo && memcmp(reply, request, sizeof(request)) != 0) {
            continue;
        }

        int64_t t2 = 0;
        int64_t t3 = 0;
        const unsigned char* timestamps = reply + (echo ? sizeof(request) : 0);
        memcpy(&t2, timestamps, sizeof(t2));
        memcpy(&t3, timestamps + sizeof(t2), sizeof(t3));
        if (t2 <= 0 || t3 < t2 || t4 < t1 || t3 - t2 > t4 - t1) {
            continue;
        }
        const int64_t delay = (t4 - t1) - (t3 - t2);
        if (delay > kMaxDelayUs) {
            continue;
        }

        SampleSet& samples = echo ? echoed : legacy;
        ++samples.accepted;
        if (delay < samples.delayUs) {
            samples.delayUs = delay;
            samples.offsetUs = (t1 - t2) / 2 + (t4 - t3) / 2;
        }
    }

    const SampleSet& samples = echoed.accepted != 0 ? echoed : legacy;
    if (samples.accepted < 3) {
        simou3_log("alignTimeToHost: not enough valid replies");
        return -1;
    }

    std::lock_guard<std::mutex> lock(m_mutex);
    if (generation != m_generation) {
        return -1;
    }
    const int64_t now = SteadyTimeUs();
    m_offsetUs = m_hasAligned ? OffsetAt(now) : samples.offsetUs;
    m_hasAligned = true;
    m_targetUs = samples.offsetUs;
    m_offsetSetUs = now;
    simou3_log("alignTimeToHost: offset=" + std::to_string(m_targetUs) +
               "us, delay=" + std::to_string(samples.delayUs) + "us, valid probes=" +
               std::to_string(samples.accepted));
    return 1;
}

void Simou3CameraTransfer::TimeSync::SetFixedOffset(int64_t offsetUs)
{
    std::lock_guard<std::mutex> lock(m_mutex);
    m_offsetUs = offsetUs;
    m_targetUs = offsetUs;
    m_offsetSetUs = SteadyTimeUs();
}

int64_t Simou3CameraTransfer::TimeSync::OffsetAt(int64_t nowUs) const
{
    const int64_t limitUs = (nowUs - m_offsetSetUs) / 5000;
    return m_offsetUs + (std::max)(-limitUs, (std::min)(limitUs, m_targetUs - m_offsetUs));
}

int64_t Simou3CameraTransfer::TimeSync::GetOffset() const
{
    return m_hasAligned ? OffsetAt(SteadyTimeUs()) : m_offsetUs;
}

static uint64_t ShiftTime(uint64_t pts, int64_t offsetUs)
{
    if (pts == 0 || pts > static_cast<uint64_t>((std::numeric_limits<int64_t>::max)())) {
        return pts;
    }
    if (offsetUs > 0 && pts > static_cast<uint64_t>((std::numeric_limits<int64_t>::max)() - offsetUs)) {
        return 0;
    }
    const int64_t mapped = static_cast<int64_t>(pts) + offsetUs;
    return mapped > 0 ? static_cast<uint64_t>(mapped) : 0;
}

Simou3CameraTransfer::Simou3CameraTransfer(std::string ip, int port)
    : m_timeSync { std::unique_ptr<TimeSync>(new TimeSync(*this)) }
{
    mIP = ip;
    mPort = port;
}

Simou3CameraTransfer::~Simou3CameraTransfer()
{
    stopChunkRecv();
}

bool Simou3CameraTransfer::connectToCamera(int mode)
{
    if (!mSock.connectTcp(mIP, mPort)) {
        return false;
    }
    mTransferMode = mode;
    return true;
}

bool Simou3CameraTransfer::SendMode(uint32_t mask)
{
    unsigned char msg[8] = { 'M', 'O', 'D', 'E' };
    std::memcpy(msg + 4, &mask, sizeof(mask));
    if (mSock.SendStream(msg, sizeof(msg)) != sizeof(msg)) {
        simou3_log("SendMode: send MODE failed");
        return false;
    }
    return true;
}

bool Simou3CameraTransfer::Subscribe(int mode)
{
    const uint32_t mask = static_cast<uint32_t>(mode);
    if (mask == 0 || (mask & ~(kImageMask | TRANSFER_MODE_IMU)) != 0) {
        simou3_log("subscribe: invalid stream mask");
        return false;
    }
    std::lock_guard<std::mutex> lock(mBmtx);
    if (!mRunning.load()) {
        simou3_log("subscribe: stream is not running");
        return false;
    }
    if (!SendMode(mask)) {
        mSock.shutdownSock();
        return false;
    }
    if ((mask ^ mSubMask) & kImageMask) {
        mBuckets.clear();
    }
    mTransferMode = mode;
    mSubMask = mask;
    m_timeSync.state->m_emptyDeadlineUs = (mask & kImageMask) ? SteadyTimeUs() + kSubscriptionGraceUs : 0;
    return true;
}

bool Simou3CameraTransfer::startChunkRecv()
{
    if (mRunning.load()) {
        return true;
    }
    if (!SendMode(static_cast<uint32_t>(mTransferMode))) {
        return false;
    }
    mSubMask = static_cast<uint32_t>(mTransferMode);
    mNewestFc = 0;
    mStIncomplete.store(0);
    mSlotFull.store(false);
    mRunning.store(true);
    mRecvChunkThread = std::thread(&Simou3CameraTransfer::recvLoop, this);
    return true;
}

void Simou3CameraTransfer::stopChunkRecv()
{
    mRunning.store(false);
    mSlotCv.notify_all();
    mSock.shutdownSock();
    if (mRecvChunkThread.joinable())
        mRecvChunkThread.join();
    m_timeSync.state->OnStreamStopped();
    mSock.closeSock();
    {
        std::lock_guard<std::mutex> lk(mBmtx);
        mBuckets.clear();
        m_timeSync.state->m_emptyDeadlineUs = 0;
        mNewestFc = 0;
    }
    {
        std::lock_guard<std::mutex> lk(mSlotMtx);
        mSlot = MovesenseFrame();
        mSlotFull.store(false);
    }
    {
        std::lock_guard<std::mutex> lk(mImuMtx);
        mImuQ.clear();
    }
}

namespace {
constexpr uint32_t kYdrMagic = 0x31524459u;
constexpr uint32_t kYsrMagic = 0x32525359u;
constexpr unsigned kMaxSegments = 32;
constexpr unsigned kMaxDetections = 300;
constexpr unsigned kMaskAlignment = 4;
constexpr uint32_t kMaxSegBytes = 32 + kMaxSegments * (40 + 640 * 480 / 8);

#pragma pack(push, 1)
struct ResultHeader {
    uint32_t magic;
    uint16_t version, headerBytes;
    uint32_t totalBytes;
    uint16_t coordW, coordH, count, recordBytes;
    uint32_t recordsOffset;
};
struct SegHeader {
    ResultHeader common;
    uint32_t masksOffset, maskBytes;
};
struct SegRecord {
    DetectionBox box;
    uint16_t width, height, stride;
    uint8_t codec, flags;
    uint32_t offset, bytes;
};
#pragma pack(pop)

static_assert(sizeof(ResultHeader) == 24 && sizeof(SegHeader) == 32 && sizeof(SegRecord) == 40, "Unexpected SEG layout");

int MaskOrigin(float coordinate, int limit)
{
    const int value = static_cast<int>((std::max)(0.f, (std::min)(coordinate, static_cast<float>(limit - 1))));
    return value / kMaskAlignment * kMaskAlignment;
}

bool ValidBox(const DetectionBox& box)
{
    return std::isfinite(box.x1) && std::isfinite(box.y1) && std::isfinite(box.x2) && std::isfinite(box.y2) &&
        std::isfinite(box.score) && box.x1 <= box.x2 && box.y1 <= box.y2;
}

ModelType ReadResult(const MovesenseFrame::Plane& plane, ResultHeader& h)
{
    const auto& data = plane.data;
    if (!plane.complete() || plane.degraded() || data.size() < sizeof(h) || data.size() > kMaxSegBytes) {
        return ModelType::Unknown;
    }
    memcpy(&h, data.data(), sizeof(h));
    const bool detection = h.magic == kYdrMagic && h.version == 1;
    const bool segment = h.magic == kYsrMagic && h.version == 2;
    if ((!detection && !segment) || !h.coordW || !h.coordH || h.totalBytes != data.size() ||
        h.headerBytes != (detection ? sizeof(h) : sizeof(SegHeader)) || h.recordsOffset != h.headerBytes ||
        h.recordBytes != (detection ? sizeof(DetectionBox) : sizeof(SegRecord)) ||
        h.count > (detection ? kMaxDetections : kMaxSegments)) {
        return ModelType::Unknown;
    }
    const size_t end = h.recordsOffset + static_cast<size_t>(h.count) * h.recordBytes;
    if (end > data.size()) {
        return ModelType::Unknown;
    }
    if (detection) {
        if (end != data.size()) {
            return ModelType::Unknown;
        }
        for (unsigned i = 0; i < h.count; ++i) {
            DetectionBox box = {};
            memcpy(&box, data.data() + h.recordsOffset + i * sizeof(box), sizeof(box));
            if (!ValidBox(box)) {
                return ModelType::Unknown;
            }
        }
        return ModelType::Detection;
    }

    SegHeader header = {};
    memcpy(&header, data.data(), sizeof(header));
    if (header.masksOffset != end || header.maskBytes != data.size() - end) {
        return ModelType::Unknown;
    }
    size_t offset = end;
    for (unsigned i = 0; i < h.count; ++i) {
        SegRecord record = {};
        memcpy(&record, data.data() + h.recordsOffset + i * sizeof(record), sizeof(record));
        if (!ValidBox(record.box)) {
            return ModelType::Unknown;
        }
        if (!record.bytes && !record.offset && !record.width && !record.height && !record.stride) {
            continue;
        }
        if (!record.width || !record.height || record.codec != 1 || record.offset != offset ||
            MaskOrigin(record.box.x1, h.coordW) + record.width > h.coordW ||
            MaskOrigin(record.box.y1, h.coordH) + record.height > h.coordH ||
            record.stride != (record.width + 7u) / 8u ||
            record.bytes != static_cast<size_t>(record.stride) * record.height || record.bytes > data.size() - offset) {
            return ModelType::Unknown;
        }
        offset += record.bytes;
    }
    return offset == data.size() ? ModelType::Segmentation : ModelType::Unknown;
}

void fillDetections(MovesenseFrame& f)
{
    f.m_detections.clear();
    f.m_detCoordW = 0;
    f.m_detCoordH = 0;
    ResultHeader h = {};
    const ModelType type = ReadResult(f.seg(), h);
    if (type == ModelType::Unknown) {
        return;
    }
    f.m_detCoordW = h.coordW;
    f.m_detCoordH = h.coordH;
    if (type == ModelType::Detection && h.count) {
        f.m_detections.resize(h.count);
        memcpy(f.m_detections.data(), f.seg().data.data() + h.recordsOffset, h.count * sizeof(DetectionBox));
    }
}
}

ModelType MovesenseFrame::modelType() const
{
    ResultHeader h = {};
    return ReadResult(seg(), h);
}

const uint8_t* SegmentationResult::maskData() const
{
    return mask.empty() ? nullptr : mask.data();
}

bool SegmentationResult::maskAt(int x, int y) const
{
    if (x < 0 || y < 0 || x >= maskWidth || y >= maskHeight || maskStride <= 0) {
        return false;
    }
    const size_t index = static_cast<size_t>(y) * maskStride + (x >> 3);
    return index < mask.size() && (mask[index] & (1u << (x & 7))) != 0;
}

std::vector<SegmentationResult> MovesenseFrame::segmentations() const
{
    ResultHeader h = {};
    if (ReadResult(seg(), h) != ModelType::Segmentation) {
        return {};
    }
    const auto& data = seg().data;
    std::vector<SegmentationResult> result(h.count);
    for (unsigned i = 0; i < h.count; ++i) {
        SegRecord record = {};
        memcpy(&record, data.data() + h.recordsOffset + i * sizeof(record), sizeof(record));
        auto& item = result[i];
        static_cast<DetectionBox&>(item) = record.box;
        item.maskX = MaskOrigin(record.box.x1, h.coordW);
        item.maskY = MaskOrigin(record.box.y1, h.coordH);
        item.maskWidth = record.width;
        item.maskHeight = record.height;
        item.maskStride = record.stride;
        if (record.bytes) {
            item.mask.assign(data.begin() + record.offset, data.begin() + record.offset + record.bytes);
        }
    }
    return result;
}

bool Simou3CameraTransfer::getFrame(MovesenseFrame& out)
{
    if (!mSlotFull.load(std::memory_order_acquire)) {
        return false;
    }

    std::lock_guard<std::mutex> lk(mSlotMtx);
    if (!mSlotFull.load(std::memory_order_relaxed)) {
        return false;
    }

    out = std::move(mSlot);
    fillDetections(out);
    mSlotFull.store(false, std::memory_order_release);
    return true;
}

bool Simou3CameraTransfer::getFrame(MovesenseFrame& out, int timeoutMs)
{
    std::unique_lock<std::mutex> lk(mSlotMtx);
    auto ready = [this] { return mSlotFull.load(std::memory_order_relaxed) || !mRunning.load(); };
    if (timeoutMs < 0) {
        mSlotCv.wait(lk, ready);
    } else if (timeoutMs > 0) {
        mSlotCv.wait_for(lk, std::chrono::milliseconds(timeoutMs), ready);
    }

    if (!mSlotFull.load(std::memory_order_relaxed)) {
        return false;
    }

    out = std::move(mSlot);
    fillDetections(out);
    mSlotFull.store(false, std::memory_order_release);
    return true;
}

Simou3Stats Simou3CameraTransfer::getStats() const
{
    Simou3Stats s;
    s.emptyPkt = mStEmpty.load();
    s.abnormalPkt = mStAbn.load();
    s.incompleteDrop = mStIncomplete.load();
    s.overwrite = mStOverwrite.load();
    s.corrupt = mStCorrupt.load();
    return s;
}

void Simou3CameraTransfer::stashIMU(std::vector<uint8_t>&& buf)
{
    if (buf.empty()) {
        return;
    }
    Imu s {};
    if (static_cast<int>(buf.size()) >= IMU_SAMPLE_BYTES) {
        const uint8_t* p = buf.data();
        std::memcpy(&s.ax, p, 14);
        std::memcpy(&s.timestampUs, p + 16, 8);
    }

    std::lock_guard<std::mutex> streamLock(mBmtx);
    if (!(mSubMask & TRANSFER_MODE_IMU)) {
        return;
    }
    std::lock_guard<std::mutex> timeLock(m_timeSync.state->m_mutex);
    const int64_t offset = m_timeSync.state->GetOffset();
    s.timestampUs = ShiftTime(s.timestampUs, offset);

    std::lock_guard<std::mutex> lk(mImuMtx);
    if (static_cast<int>(mImuQ.size()) >= IMU_CAP) {
        mImuQ.pop_front();
    }
    mImuQ.push_back(std::move(s));
}

void Simou3CameraTransfer::setPtsOffset(int64_t offsetUs)
{
    m_timeSync.state->SetFixedOffset(offsetUs);
}

int Simou3Camera::alignTimeToHost()
{
    return mSimou3CameraTransfer.m_timeSync.state->Align();
}

int Simou3CameraTransfer::getIMU(std::vector<Imu>& out, int num)
{
    if (!mRunning.load()) {
        return -1;
    }

    if (num < 0) {
        num = 0;
    }
    if (num > IMU_CAP) {
        num = IMU_CAP;
    }

    int got = 0;
    std::lock_guard<std::mutex> lk(mImuMtx);
    while (got < num && !mImuQ.empty()) {
        out.push_back(mImuQ.front());
        mImuQ.pop_front();
        got++;
    }
    return got;
}

bool Simou3CameraTransfer::frameComplete(const MovesenseFrame& f) const
{
    for (int i = 0; i < MovesenseFrame::PLANE_N; i++) {
        int label = MovesenseFrame::idxToLabel(i);
        if (!((mSubMask >> label) & 1u)) {
            continue;
        }

        if (!f.m_planes[i].complete()) {
            return false;
        }
    }
    return true;
}

void Simou3CameraTransfer::publish(MovesenseFrame&& f)
{
    int64_t& deadline = m_timeSync.state->m_emptyDeadlineUs;
    if (deadline != 0 && SteadyTimeUs() >= deadline) {
        deadline = 0;
        simou3_log("subscribe: empty packet grace period expired");
    }
    if (f.m_degraded) {
        mStIncomplete.fetch_add(1);
        if (mDropDegraded.load(std::memory_order_relaxed)) {
            if (deadline == 0) {
                return;
            }
            for (const auto& plane : f.m_planes) {
                if (plane.degraded() && plane.status != 2) {
                    return;
                }
            }
        }
    }

    std::lock_guard<std::mutex> timeLock(m_timeSync.state->m_mutex);
    const int64_t offset = m_timeSync.state->GetOffset();
    if (offset != 0) {
        for (auto& plane : f.m_planes) {
            if (plane.has) {
                plane.pts = ShiftTime(plane.pts, offset);
            }
        }
    }

    std::lock_guard<std::mutex> lk(mSlotMtx);
    if (mRequireKnownExposure && f.exposurePhase() == DualExposurePhase::Unknown) {
        return;
    }
    if (!f.m_degraded) {
        deadline = 0;
    }
    if (mSlotFull.load(std::memory_order_relaxed))
        mStOverwrite.fetch_add(1);
    mSlot = std::move(f);
    mSlotFull.store(true, std::memory_order_release);
    mSlotCv.notify_one();
}

void Simou3CameraTransfer::SetRequireKnownExposure(bool enabled)
{
    std::lock_guard<std::mutex> lock(mSlotMtx);
    if (mRequireKnownExposure == enabled) {
        return;
    }
    mRequireKnownExposure = enabled;
    mSlotFull.store(false, std::memory_order_release);
}

void Simou3CameraTransfer::setDropDegradedFrame(bool onoff)
{
    mDropDegraded.store(onoff, std::memory_order_relaxed);
}

void Simou3CameraTransfer::stashChunk(const Simou3ChunkHdr& c, std::vector<uint8_t>&& buf)
{
    std::lock_guard<std::mutex> lk(mBmtx);
    if (c.label >= 32 || !(mSubMask & (1u << c.label))) {
        return;
    }
    if (c.fc > mNewestFc) {
        mNewestFc = c.fc;
    }

    int idx = MovesenseFrame::labelToIdx(c.label);
    if (idx < 0) {
        return;
    }

    if (!c.isHead) {
        const auto bucket = mBuckets.find(c.fc);
        if (bucket == mBuckets.end() || !bucket->second.m_planes[idx].has) {
            return;
        }
    }
    MovesenseFrame& f = mBuckets[c.fc];
    f.m_frameCnt = c.fc;
    MovesenseFrame::Plane& p = f.m_planes[idx];

    if (c.isHead) {
        if (c.status == 0 && (c.exposurePhase == DualExposurePhase::Low || c.exposurePhase == DualExposurePhase::High)) {
            f.m_exposurePhase = c.exposurePhase;
        }
        p.has = true;
        p.recvStart = c.recvNow;
        p.pts = c.pts;
        p.tsend = c.tsend;
        p.status = c.status;
        p.totalLen = c.totalLen;
        if (idx != MovesenseFrame::SEG) {
            const bool jpeg = c.fmt == kWireJpegY8 || c.fmt == kWireJpegNv21;
            p.format = jpeg ? PFormat::PF_JPEG : static_cast<PFormat>(c.fmt);
            p.width = c.w;
            p.height = c.h;
        }
        if (c.status == 1) {
            mStAbn.fetch_add(1);
        }

        if (c.status == 2) {
            mStEmpty.fetch_add(1);
        }

        if (c.status != 0) {
            f.m_degraded = true;
        } else {
            p.data.resize(c.totalLen);
        }
    }
    if (c.status == 0 && !buf.empty()) {
        if (c.chunkStart <= p.data.size() && buf.size() <= p.data.size() - c.chunkStart &&
            (idx != MovesenseFrame::SEG || c.chunkStart == p.recvBytes)) {
            memcpy(p.data.data() + c.chunkStart, buf.data(), buf.size());
            p.recvBytes += static_cast<uint32_t>(buf.size());
            if (p.recvBytes == p.totalLen) {
                p.recvEnd = c.recvNow;
            }
        } else {
            mStCorrupt.fetch_add(1);
        }
    }

    if (frameComplete(f)) {
        publish(std::move(f));
        mBuckets.erase(c.fc);
    }

    const uint32_t AGE_WIN = 8;
    while (!mBuckets.empty()) {
        auto it = mBuckets.begin();
        if (mNewestFc >= AGE_WIN && it->first <= mNewestFc - AGE_WIN) {
            mBuckets.erase(it);
            mStIncomplete.fetch_add(1);
        } else {
            break;
        }
    }
}

void Simou3CameraTransfer::recvLoop()
{
    while (mRunning.load()) {
        unsigned char lb;
        if (mSock.recvStream(&lb, 1, mRunning) <= 0) {
            break;
        }

        if (lb == 30) {
            unsigned char cb[2];
            if (mSock.recvStream(cb, 2, mRunning) <= 0) {
                break;
            }

            uint16_t cnt = static_cast<uint16_t>(static_cast<uint16_t>(cb[0]) | (static_cast<uint16_t>(cb[1]) << 8));
            uint32_t plen = static_cast<uint32_t>(cnt) * IMU_SAMPLE_BYTES;
            std::vector<uint8_t> ibuf(plen);
            if (plen && mSock.recvStream(ibuf.data(), plen, mRunning) <= 0) {
                break;
            }
            for (uint16_t i = 0; i < cnt; i++) {
                stashIMU(std::vector<uint8_t>(
                    ibuf.begin() + static_cast<size_t>(i) * IMU_SAMPLE_BYTES, ibuf.begin() + static_cast<size_t>((i + 1)) * IMU_SAMPLE_BYTES));
            }
            continue;
        }

        unsigned char pre[14];
        pre[0] = lb;
        if (mSock.recvStream(pre + 1, 13, mRunning) <= 0) {
            break;
        }

        Simou3ChunkHdr c;
        c.label = lb;
        memcpy(&c.fc, pre + 1, 4);
        c.flags = pre[5];
        memcpy(&c.chunkStart, pre + 6, 4);
        memcpy(&c.chunkEnd, pre + 10, 4);
        c.isHead = (c.flags & 0x02) != 0;

        if (c.isHead) {
            unsigned char ext[27];
            if (mSock.recvStream(ext, 27, mRunning) <= 0) {
                break;
            }

            memcpy(&c.tsend, ext, 8);
            memcpy(&c.pts, ext + 8, 8);
            c.status = ext[16];
            c.fmt = ext[17];
            c.exposurePhase = static_cast<DualExposurePhase>(ext[18]);
            memcpy(&c.w, ext + 19, 2);
            memcpy(&c.h, ext + 21, 2);
            memcpy(&c.totalLen, ext + 23, 4);
        }

        if (MovesenseFrame::labelToIdx(c.label) < 0 || c.chunkEnd < c.chunkStart || (c.isHead && c.chunkEnd > c.totalLen) ||
            (MovesenseFrame::labelToIdx(c.label) == MovesenseFrame::SEG &&
                (c.totalLen > kMaxSegBytes || c.chunkEnd > kMaxSegBytes || (c.isHead && c.chunkStart != 0)))) {
            mStCorrupt.fetch_add(1);
            simou3_log("recvLoop: corrupt chunk -> disconnect");
            break;
        }

        uint32_t clen = c.chunkEnd - c.chunkStart;
        std::vector<uint8_t> buf(clen);
        if (clen && mSock.recvStream(buf.data(), clen, mRunning) <= 0) {
            break;
        }
        c.recvNow = simou3_now_us();
        stashChunk(c, std::move(buf));
    }
    {
        std::lock_guard<std::mutex> lock(mSlotMtx);
        mRunning.store(false);
    }
    mSlotCv.notify_all();
}

} // namespace movesense
