# MoveSense X95 SDK API Reference

This document covers the interfaces declared in the public header `include/movesense/Simou3Camera.h`.

## Conventions

### Return values

For interfaces that return `int`, check the result as documented for each interface.

| Return value | Meaning |
| --- | --- |
| `> 0` | Success. The value may be a status, byte count, or sample count. |
| `0` | See the interface description. |
| `< 0` | Failure |
| `-100` `SIMOU3_ERR_NOT_SUPPORTED` | Interface not supported yet |
| `-101` `SIMOU3_ERR_ROI_INVALID` | Invalid ROI arguments (rejected by local SDK validation) |
| `-102` `SIMOU3_ERR_ROI_REJECTED` | ROI rejected by the camera |
| `-103` `SIMOU3_ERR_TRIGGER_MODE_INVALID` | Invalid trigger mode (rejected by local SDK validation) |
| `-104` `SIMOU3_ERR_TRIGGER_REJECTED` | Trigger request rejected by the camera |
| `-105` `SIMOU3_ERR_CONFIG_INVALID` | Invalid argument (network config, SN, trigger output value, etc.) |
| `-106` `SIMOU3_ERR_STORAGE_FAILED` | The camera failed to persist the setting |
| `-107` `SIMOU3_ERR_INFO_UNAVAILABLE` | Requested information is unavailable |
| `-108` `SIMOU3_ERR_CONFIG_BUSY` | The camera is changing its network; retry later |
| `-109` `SIMOU3_ERR_CONFIG_APPLY_FAILED` | Camera failed to apply settings |

### Timeouts

TCP connect, send and receive time out after 5 seconds.

- Control channel (5002): calls are synchronous and thread-safe. A failed call returns `<= 0` and the next call reconnects automatically; if that also fails, calls within 8 seconds fail immediately. There is no reconnection after `closeCameraSettings`. A command that timed out may still have been executed, so read the value back.
- Data channel (5001): waits for data until you call `closeCamera` or the camera disconnects.

### Call order

- The following example opens the stream once and reads 10 consecutive depth frames from a camera in auto trigger mode. Each read waits up to two seconds. Replace the example IP with your camera address and see the [README](../README.md#use-it-in-your-project) for build instructions.

```cpp
#include <movesense/Simou3Camera.h>
#include <movesense/transfer_mode_def.h>

#include <iostream>

int main()
{
    movesense::Simou3Camera camera("192.168.1.70");
    if (camera.openCamera(TRANSFER_MODE_DEPTH) <= 0) {
        std::cerr << "Failed to open the depth stream.\n";
        return 1;
    }

    constexpr int kFrameCount = 10;
    constexpr int kFrameTimeoutMs = 2000;
    movesense::MovesenseFrame frame;
    int captured = 0;
    for (; captured < kFrameCount; ++captured) {
        if (!camera.getFrame(frame, kFrameTimeoutMs)) {
            std::cerr << "Failed to receive frame " << captured + 1 << ".\n";
            break;
        }

        const auto& depth = frame.depth();
        if (!depth.has || depth.data.empty()) {
            std::cerr << "Frame " << captured + 1 << " has no depth image.\n";
            break;
        }

        std::cout << "Depth frame " << captured + 1 << ": "
                  << depth.width << " x " << depth.height << '\n';
    }

    camera.closeCamera();
    return captured == kFrameCount ? 0 : 1;
}
```


### Channels

`Stereo` refers to the stereo pair, with one parameter set shared by the left and right cameras; `RGB` refers to the color camera.
A **passive P-type unit** has no RGB camera: `setRGB*` has no effect on the hardware and the values returned by `getRGB*` are meaningless.

## 1. Connection and streaming

| Interface | Function | Parameters | Returns |
| --- | --- | --- | --- |
| `Simou3Camera(std::string ip)` | Construct a camera object | `ip` camera address, default `192.168.1.70` | — |
| `isCameraOnline()` | Probe whether the camera is online | none | `true` if online |
| `isCameraOnline(std::string ip)` | Probe whether the camera at a given address is online | `ip` target address | `true` if online |
| `openCamera(int mode)` | Open the data stream and start receiving | `mode` subscription mask, OR-ed from the mask macros in `transfer_mode_def.h`, e.g. `TRANSFER_MODE_L_RECTIFIED \| TRANSFER_MODE_DEPTH` (same as `(1u << TRANSFER_MODE_*_BIT)`; the `*_BIT` macros are kept) | `1` on success, `-1` on failure |
| `subscribe(int mode)` | Replace the subscription on an active stream. Requires firmware with live switching support. Use `openCamera()` for older firmware. | `mode` is the full mask. Empty packets are allowed until the first complete frame or 5 seconds, whichever comes first. The user setting then applies. | `1` if sent, `-1` on failure |
| `closeCamera()` | Close the data stream | none | `1` on success |
| `openCameraSettings()` | Open the control channel (port 5002) | none | `1` on success, `-1` on failure |
| `closeCameraSettings()` | Close the control channel | none | `0` on success |

## 2. Frames and IMU

| Interface | Function | Parameters | Returns |
| --- | --- | --- | --- |
| `getFrame(MovesenseFrame& out)` | Fetch one frame (non-blocking) | `out` output frame | `true` if a frame was received, `false` otherwise |
| `getFrame(MovesenseFrame& out, int timeoutMs)` | Fetch one frame (explicit timeout) | `out` output frame; `timeoutMs` timeout in ms, `0` does not wait, `<0` waits until a frame arrives or the stream is closed | `true` if a frame was received, `false` otherwise |
| `getStats()` | Read receive statistics | none | `Simou3Stats` struct |
| `setDropDegradedFrame(bool onoff)` | Set whether incomplete frames are discarded | `onoff` `true` drops partial frames | none |
| `getIMU(std::vector<Imu>& out, int num)` | Fetch IMU samples | `out` output vector; `num` max samples, default 200; the SDK keeps only the latest 200 samples, so a slow reader loses the oldest | `>0` sample count, `0` no samples read, `-1` receiver not running |
| `alignTimeToHost()` | Align the camera clock to the host | none | `1` on success, `-1` on failure |

### Models and SEG results

Use the settings channel to read or set the model. Both calls return a positive value on success. Subscribe to `TRANSFER_MODE_SEG` and call `getFrame()` for results.

| API | Description |
|---|---|
| `camera.setModelType(type)` | Save `ModelType::Detection` (1, default) or `ModelType::Segmentation` (2). Switching during streaming attempts to resume the same subscription. |
| `camera.getModelType(type)` | Read the configured model into `type`. |
| `frame.modelType()` | Return the model for this frame, or `ModelType::Unknown` (0) if no valid result is available. |
| `frame.detections()` / `frame.segmentations()` | Return boxes or instances with masks, respectively. An empty scene or a model mismatch gives an empty list. |
| `frame.seg().data` | Raw SEG bytes. |
| `frame.detCoordW()` / `frame.detCoordH()` | Return the inference width and height. |
| `item.maskAt(x, y)` | Test a local mask pixel relative to `(maskX, maskY)`. |

### 2.1 Imu Structure

`movesense::Imu` is defined in `include/movesense/Simou3Types.h`. Include `TRANSFER_MODE_IMU` in the subscription mask, then obtain samples through `getIMU`.

| Field | Type | Meaning |
| --- | --- | --- |
| `ax` / `ay` / `az` | `int16_t` | Signed raw accelerometer counts along the x / y / z axes |
| `gx` / `gy` / `gz` | `int16_t` | Signed raw gyroscope counts along the x / y / z axes |
| `temp` | `int16_t` | Raw temperature count |
| `timestampUs` | `uint64_t` | IMU sample timestamp in µs |

### 2.2 Converting Raw Six-Axis Values to SI Units

The current X95 IMU configuration uses an accelerometer range of ±16 g and a gyroscope range of ±2000 °/s, with sensitivities of 2048 LSB/g and 16.4 LSB/(°/s), respectively. Using standard gravity `g0 = 9.80665 m/s²`, convert as follows:

```text
a_measured = (9.80665 / 2048.0) · [ax, ay, az]ᵀ
w_measured = (π / (180.0 · 16.4)) · [gx, gy, gz]ᵀ
timestamp_s = 1e-6 · timestampUs
```

`a_measured` is in m/s², `w_measured` is in rad/s, and `timestamp_s` is in s.

These converted measurements have not yet been corrected using IMU intrinsics. The accelerometer measures specific force; its magnitude at rest is normally close to gravitational acceleration, and gravity has not been removed. To correct these measurements using calibration parameters, see Section 5.2 of [Calibration Parameters](CALIBRATION_EN.md). The SDK does not automatically apply calibration parameters to the raw six-axis values returned by `getIMU`.

## 3. Trigger

| Interface | Function | Parameters | Returns |
| --- | --- | --- | --- |
| `setTriggerMode(int mode)` | Set the trigger mode | `mode` `kTriggerModeAuto` (`0`) auto trigger: the camera streams continuously at the `setFrameRate` rate; `kTriggerModeSoft` (`1`) soft trigger: one frame per `triggerFrame()` call; `kTriggerModeExternal` (`2`) external trigger: this camera outputs no trigger signal and captures on the master camera's trigger signal | `>0` success / `-103` invalid value / `-104` rejected by the camera |
| `getTriggerMode(int& mode)` | Read the current trigger mode | `mode` output, same values as above | `>0` success |
| `setTriggerOut(int out)` | Enable or disable trigger pulse output | `out` `0` disables output, `1` enables output; in external trigger mode the request is accepted but the effective value is always `0` | `>0` success / `-105` invalid value / `-104` rejected by the camera |
| `getTriggerOut(int& out)` | Read the effective trigger pulse output state | `out` output, `0` or `1`; external trigger mode always reports `0` | `>0` success |
| `triggerFrame()` | Soft-trigger one frame | none | `>0` success / `-104` rejected by the camera |

> Switching the trigger mode discards frames the camera has not sent yet.
>
> In soft trigger mode, fetch the corresponding frame with `getFrame` after each successful `triggerFrame()` call.
> Two `triggerFrame()` calls must be at least one frame period apart, i.e. `1000 / fps` ms (40 ms at 25 fps), so in soft trigger mode `setFrameRate` sets the highest allowed trigger rate.
>
> `triggerFrame()` returns `-104` when: the camera is not in soft trigger mode; less than one frame period has passed since the last successful trigger; or the camera is not streaming yet (before the first `openCamera`).
> `setTriggerOut(0)` disables pulse output in auto and soft trigger modes. In soft trigger mode, `triggerFrame()` is rejected while output is disabled. External trigger mode always keeps pulse output disabled, regardless of the requested value.
>
> Multi-camera sync: wire the cameras' trigger lines together, with one master and the others as slaves. Set the master to auto trigger (`0`) or soft trigger (`1`) and every slave to external trigger (`2`).
> With the master in auto trigger, all cameras stream in sync at the master's frame rate; with the master in soft trigger, each successful `triggerFrame()` on the master makes every camera capture one frame at the same time.
> Slaves must also call `setFrameRate` with the same frame rate as the master: the camera caps exposure time from the frame rate, so a slave set to a lower rate may expose longer than the master's trigger period and miss frames.

## 4. Device information

| API | Function | Return |
| --- | --- | --- |
| getCameraType(int& type) | Read the camera type, 0=A, 1=P, 2=AP | >0 success |
| getDepthUnitMm(double& unitMm) | Read the depth unit: millimetres represented by one depth count, taken from the camera config `Dpu.depth_unit_mm` | >0 success, -107 unavailable |
| getAppVersion(std::string& version) | Read LocalApp version | >0 success |
| GetKernelVersion(std::string& version) | Read running Linux kernel version | >0 success |
| GetCameraLibVersion(std::string& version) | Read libMoveSenseCamera.so version | >0 success |
| getHardwareVersion(std::string& hardware) | Read production hardware version | >0 success, -107 unavailable |
| getProductModelVersion(std::string& product) | Read production product model | >0 success, -107 unavailable |
| getCameraSN(std::string& sn) | Read complete serial number | >0 success |
| setCameraSN(const std::string& sn) | Validate and persist SN without disconnecting | >0 success |

SN accepts 1 to 63 ASCII letters, digits, underscores or hyphens without truncation. Hardware version and product model are read-only device information, with up to 63 bytes per value.

## 5. Stereo exposure and gain

| Interface | Function | Parameters | Returns |
| --- | --- | --- | --- |
| `setStereoAutoExpo(int onoff)` | Toggle stereo auto exposure | `onoff` `1` on / `0` off | `>0` success |
| `setStereoAutoExpoDesiredBin(int brightness)` | Set the auto-exposure target brightness | `brightness` target brightness value | `>0` success |
| `getStereoAutoExpoDesiredBin(int& brightness)` | Read the auto-exposure target brightness | `brightness` receives the current target in the range 0–255 | `>0` success |
| `setStereoExposure(unsigned expus)` | Set stereo exposure time | `expus` microseconds, clamped into the valid range | `>0` success |
| `getStereoExposure(unsigned& expus)` | Read stereo exposure time | `expus` output in microseconds | `>0` success |
| `setStereoGain(float gain)` | Set stereo gain | `gain` in gain_128 units: `128` = 1x, `2048` = 16x | `>0` success |
| `getStereoGain(float& gain)` | Read stereo gain | `gain` output, same unit | `>0` success |
| `setStereoMaxExposure(unsigned expus)` | Set the exposure upper bound | `expus` microseconds, clamped to `[1, 65535]`; the actual exposure never exceeds the limit allowed by the current frame rate | `>0` success |
| `getStereoMaxExposure(unsigned& expus)` | Read the exposure upper bound | `expus` output in microseconds | `>0` success |
| `setStereoMinExposure(unsigned expus)` | Set the exposure lower bound | `expus` microseconds | `>0` success |
| `getStereoMinExposure(unsigned& expus)` | Read the exposure lower bound | `expus` output in microseconds | `>0` success |
| `setStereoMaxGain(float gain)` | Set the gain upper bound | `gain` clamped to `[128, 2048]` | `>0` success |
| `getStereoMaxGain(float& gain)` | Read the gain upper bound | `gain` output | `>0` success |
| `setStereoMinGain(float gain)` | Set the gain lower bound | `gain` clamped to `[128, 2048]` | `>0` success |
| `getStereoMinGain(float& gain)` | Read the gain lower bound | `gain` output | `>0` success |

### 5.1 Dual exposure

| Interface | Function | Parameters | Returns |
| --- | --- | --- | --- |
| `setDualExposureEnabled(bool enable)` | Set the dual-exposure switch | `true` enables it, `false` disables it | `>0` success |
| `getDualExposureEnabled(bool& enable)` | Read the dual-exposure switch | Writes the configured switch state to `enable` | `>0` success |
| `setDualExposureConfig(const DualExposureConfig& config)` | Set dual-exposure presets | `highReference` selects the high preset as the reference when `true` and the low preset when `false`; `fusionEnabled` merges each high/low pair into one depth result when `true` and outputs the two phases alternately when `false` (default) | `>0` success / `-105` invalid parameters |
| `getDualExposureConfig(DualExposureConfig& config)` | Read dual-exposure presets | Outputs the reference preset, exposure times, and gains | `>0` success |

Exposure times range from 1 to 65535 µs. Gain codes range from 128 to 2048, with 128 representing 1× gain. The high preset must have a longer exposure time and a greater product of exposure time and gain than the low preset. The camera may be unable to distinguish the two phases when the exposure times are too close.

The high exposure time must not exceed the stereo exposure upper bound or the limit allowed by the current frame rate, and the low exposure time must not be below the stereo exposure lower bound. Otherwise `setDualExposureConfig` and `setDualExposureEnabled(true)` return `-105`.

`MovesenseFrame::exposurePhase()` returns the exposure phase of the completed frame. The values are `DualExposurePhase::Unknown`, `Low` and `High`. Read the phase after a successful frame fetch.

With dual exposure enabled in auto trigger mode, `getFrame` does not return `Unknown` frames. RGB-only streams have no exposure phase, so `getFrame` waits until the timeout and returns `false`.

## 6. RGB exposure and gain

| Interface | Function | Parameters | Returns |
| --- | --- | --- | --- |
| `setRGBAutoExpo(int onoff)` | Toggle RGB auto exposure | `onoff` `1` on / `0` off | `>0` success |
| `setRGBAutoExpoDesiredBin(int brightness)` | Set the auto-exposure target brightness | `brightness` target brightness value | `>0` success |
| `getRGBAutoExpoDesiredBin(int& brightness)` | Read the auto-exposure target brightness | `brightness` receives the current target in the range 0–255 | `>0` success |
| `setRGBExposure(unsigned expus)` | Set RGB exposure time | `expus` microseconds | `>0` success |
| `getRGBExposure(unsigned& expus)` | Read RGB exposure time | `expus` output in microseconds | `>0` success |
| `setRGBGain(float gain)` | Set RGB gain | `gain` in gain_128 units | `>0` success |
| `getRGBGain(float& gain)` | Read RGB gain | `gain` output | `>0` success |
| `setRGBMaxExposure(unsigned expus)` | Set the exposure upper bound | `expus` microseconds | `>0` success |
| `getRGBMaxExposure(unsigned& expus)` | Read the exposure upper bound | `expus` output | `>0` success |
| `setRGBMinExposure(unsigned expus)` | Set the exposure lower bound | `expus` microseconds | `>0` success |
| `getRGBMinExposure(unsigned& expus)` | Read the exposure lower bound | `expus` output | `>0` success |
| `setRGBMaxGain(float gain)` | Set the gain upper bound | `gain` clamped to `[128, 2048]` | `>0` success |
| `getRGBMaxGain(float& gain)` | Read the gain upper bound | `gain` output | `>0` success |
| `setRGBMinGain(float gain)` | Set the gain lower bound | `gain` clamped to `[128, 2048]` | `>0` success |
| `getRGBMinGain(float& gain)` | Read the gain lower bound | `gain` output | `>0` success |

## 7. Image quality

### 7.1 Color adjustment

| Interface | Function | Parameters | Returns |
| --- | --- | --- | --- |
| `setStereoColorAdjust(bool enable, unsigned brightness, unsigned contrast, unsigned saturation, unsigned hue)` | Set stereo brightness / contrast / saturation / hue | `enable` master switch for color adjustment; the other four are `[0,100]` with `50` as neutral | `>0` success |
| `getStereoColorAdjust(bool& enable, unsigned& brightness, unsigned& contrast, unsigned& saturation, unsigned& hue)` | Read stereo color parameters | five outputs | `>0` success |
| `setRGBColorAdjust(...)` | Set RGB color parameters | same as above | `>0` success |
| `getRGBColorAdjust(...)` | Read RGB color parameters | same as above | `>0` success |

### 7.2 Sharpening

| Interface | Function | Parameters | Returns |
| --- | --- | --- | --- |
| `setStereoSharpen(bool enable, unsigned strength)` | Set stereo sharpening | `enable` sharpening switch; `strength` in `[0,100]`, where **`50` = the factory-tuned strength**, `0` no sharpening, `100` roughly twice the factory value | `>0` success |
| `getStereoSharpen(bool& enable, unsigned& strength, unsigned& textureStrength, unsigned& edgeStrength)` | Read stereo sharpening | first two as above; `textureStrength` / `edgeStrength` are diagnostic values for the actual texture / edge sharpening strength | `>0` success |
| `setRGBSharpen(bool enable, unsigned strength)` | Set RGB sharpening | same as above | `>0` success |
| `getRGBSharpen(...)` | Read RGB sharpening | same as above | `>0` success |

> Sharpening is disabled by default.

### 7.3 White balance

| Interface | Function | Parameters | Returns |
| --- | --- | --- | --- |
| `setStereoAutoWb(bool autoMode)` | Switch stereo white balance auto/manual | `autoMode` `true` automatic (AWB), `false` manual | `>0` success |
| `getStereoAutoWb(bool& autoMode)` | Read the stereo white balance mode | `autoMode` output | `>0` success |
| `setStereoWbGain(float rGain, float gGain, float bGain)` | Set stereo white balance gains | three gains as **multipliers**: `1.0f` = 1x. Range `[0, 15.996]` | `>0` success |
| `getStereoWbGain(float& rGain, float& gGain, float& bGain)` | Read stereo white balance gains | three outputs, as multipliers | `>0` success |
| `setRGBAutoWb(bool autoMode)` | Switch RGB white balance auto/manual | same as above | `>0` success |
| `getRGBAutoWb(bool& autoMode)` | Read the RGB white balance mode | same as above | `>0` success |
| `setRGBWbGain(float rGain, float gGain, float bGain)` | Set RGB white balance gains | same as above | `>0` success |
| `getRGBWbGain(...)` | Read RGB white balance gains | same as above | `>0` success |

## 8. Calibration data

See [Calibration Parameters](CALIBRATION_EN.md) for the calibration interfaces, parameter meanings, units, and coordinate relationships.

## 9. Frame rate and downsampling

| Interface | Function | Parameters | Returns |
| --- | --- | --- | --- |
| `setFrameRate(int fps)` | Set the frame rate | `fps` target rate, valid range `[5,25]`; values outside it are ignored by the camera and the old value is kept (still returns success); the effective ceiling is bounded by the subscription and the downsampling state | `>0` success |
| `getFrameRate(int& fps)` | Read the frame rate | `fps` output | `>0` success |
| `setDownsampleMode(int mode)` | Select the downsampling stage | `0` pre-downsample (before the algorithm) / `1` post-downsample (resize before sending) | `>0` success |
| `setDepthDownsample(bool onoff)` | Toggle depth downsampling | `onoff` `true` enables | `>0` success |
| `setRGBDownsample(bool onoff)` | Toggle RGB downsampling | `onoff` `true` enables | `>0` success |
| `setStereoDownsample(bool onoff)` | Toggle stereo downsampling | `onoff` `true` enables | `>0` success |
| `setChunkSize(int bytes)` | Set the TCP chunk size | `bytes` clamped to `[1024, 262144]` | `>0` success |
| `setRegistrationSwitch(bool onoff)` | Toggle depth-to-color registration | `onoff` `true` enables registration | `>0` success |
| `getRegistrationSwitch(bool& onoff)` | Read the camera's current depth registration switch | Writes the switch state to `onoff` | `>0` success |

### 9.1 Image compression

Open the settings channel first. Stereo and RGB compression can be enabled independently, and both are off by factory default. For raw images, disable compression on the relevant channel before starting the stream.

| Method | Description | Parameters | Return value |
| --- | --- | --- | --- |
| `setRgbCompression(bool enabled, CompressionCodec codec = CompressionCodec::Jpeg)` | Set RGB compression | `true` enables it, `false` disables it | `>0` success |
| `getRgbCompression(bool& enabled, CompressionCodec& codec)` | Read RGB compression | Outputs the configured switch and codec | `>0` success |
| `setStereoCompression(bool enabled, CompressionCodec codec = CompressionCodec::Jpeg)` | Set stereo compression | `true` enables it, `false` disables it | `>0` success |
| `getStereoCompression(bool& enabled, CompressionCodec& codec)` | Read stereo compression | Outputs the configured switch and codec | `>0` success |

The SDK supports `CompressionCodec::Jpeg`.

### 9.2 Depth matching parameters

Open the settings channel first. `DepthMatchGroup::PreDownsample` (`0`) is the pre-downsampling group and `DepthMatchGroup::FullResolution` (`1`) is the full-resolution group. Each group is stored separately.

| Method | Description | Parameters | Return value |
| --- | --- | --- | --- |
| `setDepthConfig(DepthMatchGroup group, const DepthMatchConfig& config)` | Write one group of depth matching parameters | `config` holds the 18 parameters of the group | `>0` success / `-100` not supported by the camera firmware / `-105` invalid parameter / `-106` camera save failed / `-109` camera apply failed |
| `getDepthConfig(DepthMatchGroup group, DepthMatchConfig& config)` | Read one group of depth matching parameters | Outputs the current parameters of the group | `>0` success / `-100` not supported by the camera firmware |

The allowed values of each `DepthMatchConfig` field are listed below. "Camera config field" is the item of the same name under `Dpu.match_params` (pre-downsampling group) or `Dpu.match_params_full` (full-resolution group) in `RuntimeConfig.json`.

| Field | Type | Allowed values | Camera config field |
| --- | --- | --- | --- |
| `isPostProc` | `bool` | `true` / `false` | `is_post_proc` |
| `isFilterDispByConf` | `bool` | `true` / `false` | `is_filter_disp_by_conf` |
| `isEnableDispSubpixel` | `bool` | `true` / `false` | `is_enable_disp_subpixel` |
| `maskMode` | `DepthMaskMode` | `Mask1x1`, `Mask3x3`, `Mask5x5`, `Mask7x7`, `Mask9x9`, `Mask11x11`, `Mask13x13`, `Mask15x15`, `Mask17x17` (`0` to `8`) | `mask_mode` |
| `speedAccuracyMode` | `DepthSpeedAccuracyMode` | `Speed` (`0`), `Accuracy` (`1`) | `speed_accuracy_mode` |
| `bgMode` | `DepthBackgroundMode` | `None` (`0`), `LowLight` (`1`), `NormalLight` (`2`), `HighLight` (`3`) | `bg_mode` |
| `optiMode` | `DepthOptimizationMode` | `Default` (`0`), `Adaptive` (`1`) | `opti_mode` |
| `dispNum` | `int` | 16, 32, 48, 64, 80, 96, 112, 128, 160, 192, 224 | `disp_num` |
| `dispStartPos` | `int` | Even number in `[-224, 224]`; `dispStartPos + dispNum` must be less than the image width of the group | `disp_start_pos` |
| `firstPenaltyCoef` | `int` | `[0, 127]` | `first_penalty_coef` |
| `secondPenaltyCoef` | `int` | `[0, 127]` | `second_penalty_coef` |
| `fgInitCostZeroThr` | `int` | `[1, 16]` | `fg_init_cost_zero_thr` |
| `localFeature` | `int` | `[0, 8]` | `local_feature` |
| `confFilterDispThr` | `int` | `[0, 15]` | `conf_filter_disp_thr` |
| `aggregateCoef` | `int` | `[0, 8]` | `aggregate_coef` |
| `uniqueRatio` | `int` | `[0, 31]` | `unique_ratio` |
| `minZ` | `int` | `[0, 65534]` millimeters, less than `maxZ` | `min_z` |
| `maxZ` | `int` | `[1, 65535]` millimeters, greater than `minZ` | `max_z` |

`dispNum` is a multiple of 16 below 128 and a multiple of 32 from 128 up.

`setDepthConfig` checks the group and every value in the table before sending. If any value is invalid it returns `-105` and sends nothing to the camera. The camera checks `dispStartPos + dispNum` against the image width. The camera checks the values again on receipt; if any is invalid it returns `-105` and changes neither the current parameters nor `RuntimeConfig.json`. A change to the group in use takes effect immediately with a brief image interruption; otherwise it takes effect at the next downsampling mode switch.

## 10. ROI

| Interface | Function | Parameters | Returns |
| --- | --- | --- | --- |
| `setRoi(RoiStream stream, bool enable, unsigned x1, unsigned y1, unsigned x2, unsigned y2)` | Set the crop window of one stream | `stream` one of the six `RoiStream` values; coordinates are ignored when `enable` is `false`; coordinates are **0-based, top-left inclusive, bottom-right exclusive**, must be even, and the window must not be smaller than 16x16 | `>0` success / `-101` invalid arguments / `-102` rejected by the camera |
| `getRoi(RoiStream stream, bool& enable, unsigned& x1, unsigned& y1, unsigned& x2, unsigned& y2)` | Read the crop window of one stream | outputs the values currently in effect | `>0` success |

> Depth does not support ROI.
> Detection boxes (SEG) use full-image coordinates.

### 10.1 Auto-exposure metering region

| Interface | Function | Returns |
| --- | --- | --- |
| `setStereoExposureRoi(bool enable, unsigned x1, unsigned y1, unsigned x2, unsigned y2)` | Set the stereo metering region using the right master ISP | `>0` on success |
| `getStereoExposureRoi(bool& enable, unsigned& x1, unsigned& y1, unsigned& x2, unsigned& y2)` | Read the effective stereo metering region | `>0` on success |
| `setRgbExposureRoi(bool enable, unsigned x1, unsigned y1, unsigned x2, unsigned y2)` | Set the RGB metering region | `>0` on success |
| `getRgbExposureRoi(bool& enable, unsigned& x1, unsigned& y1, unsigned& x2, unsigned& y2)` | Read the RGB metering region | `>0` on success |
| `setRgbExposureRoiProjection(bool enable, double distanceM = 1.0)` | Configure RGB-to-stereo metering projection | `>0` on success |
| `getRgbExposureRoiProjection(bool& enable, double& distanceM)` | Read the projection switch and reference distance | `>0` on success |

The metering region takes effect in auto-exposure mode.

Projection returns `-100` if unsupported, `-105` for invalid parameters or no valid projected region (for example, the ROI is too small), and `-109` if calibration is unavailable or the result cannot be applied or saved. Reading the projection state returns `-107` if the response contains invalid values. While projection is enabled, setting the stereo ROI manually returns `-102` and reading it returns the effective region.

## 11. DOE projector

| Interface | Function | Parameters | Returns |
| --- | --- | --- | --- |
| `setDOEPower(unsigned power)` | Set the DOE power | `power` in `[0,255]`, values above are treated as `255`; `0` turns it off, otherwise every 32 is one step, 8 steps in total, and a higher step opens more channels | `>0` success |
| `getDOEPower(unsigned& power)` | Read the DOE power | `power` output, the last value set in `[0,255]` | `>0` success |

> A passive P-type unit has no DOE.

## 12. Network configuration

| API | Function | Return |
| --- | --- | --- |
| GetNetworkConfig(NetworkConfig& config) | Read current eth0 IPv4 address, mask, gateway and MAC | >0 success |
| SetNetworkConfig(const NetworkConfig& config) | Validate, save and apply the network configuration in one request | >0 accepted and saved |

Errors: -105 invalid input, -106 storage failure, -107 unavailable information, -108 configuration busy. Connection errors retain the <=0 convention. A timeout or disconnection is not proof of application; verify at the new address.

## 13. Camera discovery

| Interface | Function | Parameters | Returns |
| --- | --- | --- | --- |
| `scanSingleCamera(std::string ip, CameraInfo& cameraInfo)` | Probe the camera at a given address | `ip` target; `cameraInfo` output (ip, mac, gateway, netmask) | `0` success, `<0` failure (timeout or no reply) |
| `scanAllCameras(std::string broadcastIP)` | Scan one broadcast domain | `broadcastIP` broadcast address, default `255.255.255.255` | array of camera info |
| `scanAllNetworkInterfaces()` | Scan across every local network interface | none | array of camera info |
| `setScanTimeout(int timeoutMS)` | Set the scan timeout | `timeoutMS` milliseconds | none |
| `setScanPort(int port)` | Set the scan port | `port`, default 5004 | none |
| `scanCameras(...)` (static) | Static broadcast scan | `broadcastIP` / `port` / `timeoutMS` | array of camera info |
| `scanCamerasAllInterfaces(...)` (static) | Static all-interface scan | `port` / `timeoutMS` | array of camera info |

> On a multi-homed machine prefer `scanAllNetworkInterfaces()`: it broadcasts from each interface in turn, so it does not only find cameras on the default-route subnet.

`CameraInfo::isX95` is `true` when the reply carries the `X95` tag and `false` otherwise, including replies from older X95 firmware. The scan list includes all valid replies.

A positive broadcast scan timeout sets a fixed response window for each broadcast. The window starts when the request is sent.

## 14. SDK version

| Interface | Function | Parameters | Returns |
| --- | --- | --- | --- |
| `simou3_get_version(int* major, int* minor, int* patch)` | Read the SDK version numbers | three outputs; any of them may be `nullptr` | none |
| `simou3_get_version_string()` | Read the SDK version string | none | Version string of the linked SDK |
