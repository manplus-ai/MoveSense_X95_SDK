# MoveSense X95 SDK 接口说明

本文档覆盖公开头 `include/movesense/Simou3Camera.h` 的接口。

## 通用约定

### 返回值

返回 `int` 的接口以各自的返回值说明为准。

| 返回值                                       | 含义                                       |
| -------------------------------------------- | ------------------------------------------ |
| `> 0`                                      | 成功，具体数值可能是状态值、字节数或样本数 |
| `0`                                        | 含义见各接口说明                           |
| `< 0`                                      | 失败                                       |
| `-100` `SIMOU3_ERR_NOT_SUPPORTED`        | 该接口暂不支持                             |
| `-101` `SIMOU3_ERR_ROI_INVALID`          | ROI 参数非法(SDK 本地校验未通过)           |
| `-102` `SIMOU3_ERR_ROI_REJECTED`         | ROI 被相机拒绝                             |
| `-103` `SIMOU3_ERR_TRIGGER_MODE_INVALID` | 触发模式取值非法(SDK 本地校验未通过)       |
| `-104` `SIMOU3_ERR_TRIGGER_REJECTED`     | 触发请求被相机拒绝                         |
| `-105` `SIMOU3_ERR_CONFIG_INVALID`       | 参数非法(网络配置、SN、触发输出取值等)     |
| `-106` `SIMOU3_ERR_STORAGE_FAILED`       | 相机持久保存失败                           |
| `-107` `SIMOU3_ERR_INFO_UNAVAILABLE`     | 所需信息不可用                             |
| `-108` `SIMOU3_ERR_CONFIG_BUSY`          | 相机正在改网,稍后重试                      |
| `-109` `SIMOU3_ERR_CONFIG_APPLY_FAILED`  | 相机应用配置失败                           |

### 超时

TCP 连接和收发超时均为 5 秒。

- 控制通道(5002):同步执行,支持多线程调用。失败返回 `<= 0`,下次调用时自动重连;重连后仍失败,8 秒内的调用直接返回失败。`closeCameraSettings` 后不再重连。超时的命令可能已执行,请回读确认。
- 数据通道(5001):没有数据时一直等待,直到调用 `closeCamera` 或相机断开。

### 调用顺序

- 以下示例从自动触发模式的相机连续获取 10 帧深度图。只开流一次，每帧最多等待 2 秒。将示例 IP 改为相机的实际地址，编译方法见 [README](../README_CN.md#在你的工程里使用)。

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

### 通道概念

`Stereo` 指双目，左右目共用一套参数；`RGB` 指彩色相机。
**被动式 P 型机**没有 RGB 相机:`setRGB*` 不会作用到硬件,`getRGB*` 的返回值没有实际意义。

## 一、连接与数据流

| 接口名称                           | 功能                       | 参数含义                                                                                                                                                                  | 返回值                  |
| ---------------------------------- | -------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ----------------------- |
| `Simou3Camera(std::string ip)`   | 构造相机对象               | `ip` 相机 IP,默认 `192.168.1.70`                                                                                                                                      | —                      |
| `isCameraOnline()`               | 探测相机是否在线           | 无                                                                                                                                                                        | `true` 在线           |
| `isCameraOnline(std::string ip)` | 探测指定 IP 的相机是否在线 | `ip` 目标 IP                                                                                                                                                            | `true` 在线           |
| `openCamera(int mode)`           | 打开数据流并开始接收       | `mode` 订阅掩码,由 `transfer_mode_def.h` 的掩码宏按位或组成,如 `TRANSFER_MODE_L_RECTIFIED \| TRANSFER_MODE_DEPTH`(等价于 `(1u << TRANSFER_MODE_*_BIT)`,位宏仍保留) | `1` 成功，`-1` 失败 |
| `subscribe(int mode)` | 在已开流的连接上替换订阅，需要支持热切换的固件。旧固件请继续使用 `openCamera()` | `mode` 为完整订阅掩码。切换时允许空包，首个完整帧到达或满 5 秒后恢复原设置 | `1` 表示指令已发送，`-1` 表示失败 |
| `closeCamera()`                  | 关闭数据流                 | 无                                                                                                                                                                        | `1` 成功              |
| `openCameraSettings()`           | 打开控制通道(端口 5002)    | 无                                                                                                                                                                        | `1` 成功，`-1` 失败 |
| `closeCameraSettings()`          | 关闭控制通道               | 无                                                                                                                                                                        | `0` 成功              |

## 二、取图与 IMU

| 接口名称                                         | 功能                 | 参数含义                                                                              | 返回值                                               |
| ------------------------------------------------ | -------------------- | ------------------------------------------------------------------------------------- | ---------------------------------------------------- |
| `getFrame(MovesenseFrame& out)`                | 取一帧(非阻塞)       | `out` 输出帧                                                                        | `true` 取到帧，`false` 未取到帧                  |
| `getFrame(MovesenseFrame& out, int timeoutMs)` | 取一帧(指定超时)     | `out` 输出帧;`timeoutMs` 超时毫秒,`0` 不等待,`<0` 一直等到有帧或关闭          | `true` 取到帧，`false` 未取到帧                  |
| `getStats()`                                   | 取收流统计           | 无                                                                                    | `Simou3Stats` 结构                                 |
| `setDropDegradedFrame(bool onoff)`             | 设置是否丢弃不完整帧 | `onoff` `true` 丢弃残帧                                                           | 无                                                   |
| `getIMU(std::vector<Imu>& out, int num)`       | 取 IMU 数据          | `out` 输出数组;`num` 最多取几条,默认 200;SDK 最多缓存最近 200 条,取得慢会丢最旧的 | `>0` 实际条数，`0` 未取到样本，`-1` 接收未运行 |
| `alignTimeToHost()`                            | 将相机时间对齐到主机 | 无                                                                                    | `1` 成功，`-1` 失败                              |

### 模型与 SEG 结果

通过设置通道读写模型，成功返回正数。订阅 `TRANSFER_MODE_SEG` 后用 `getFrame()` 取结果。

| 接口 | 说明 |
|---|---|
| `camera.setModelType(type)` | 选择并保存 `ModelType::Detection`（1，默认）或 `ModelType::Segmentation`（2）。开流中切换会尝试恢复原订阅。 |
| `camera.getModelType(type)` | 读相机配置，`type` 为输出参数。 |
| `frame.modelType()` | 读本帧类型，无有效结果返回 `ModelType::Unknown`（0）。 |
| `frame.detections()` / `frame.segmentations()` | 分别返回检测框列表、带掩码的实例列表。类型不匹配或无目标时返回空列表。 |
| `frame.seg().data` | 原始 SEG 字节流。 |
| `frame.detCoordW()` / `frame.detCoordH()` | 返回推理坐标系宽、高。 |
| `item.maskAt(x, y)` | 查询实例掩码内的像素，局部原点为 `(maskX, maskY)`。 |

### 2.1 Imu 结构体

`movesense::Imu` 定义于 `include/movesense/Simou3Types.h`。订阅模式须包含 `TRANSFER_MODE_IMU`，再通过 `getIMU` 获取样本。

| 字段                     | 类型         | 含义                                |
| ------------------------ | ------------ | ----------------------------------- |
| `ax` / `ay` / `az` | `int16_t`  | 加速度计 x / y / z 轴有符号原始计数 |
| `gx` / `gy` / `gz` | `int16_t`  | 陀螺仪 x / y / z 轴有符号原始计数   |
| `temp`                 | `int16_t`  | 温度原始计数                        |
| `timestampUs`          | `uint64_t` | IMU 样本时间戳，单位 µs            |

### 2.2 六轴原始值换算为 SI 单位

当前 X95 的 IMU 配置为加速度计 ±16 g、陀螺仪 ±2000 °/s，对应灵敏度分别为 2048 LSB/g 和 16.4 LSB/(°/s)。以 `g0 = 9.80665 m/s²` 作为标准重力加速度，换算公式为：

```text
a_measured = (9.80665 / 2048.0) · [ax, ay, az]ᵀ
w_measured = (π / (180.0 · 16.4)) · [gx, gy, gz]ᵀ
timestamp_s = 1e-6 · timestampUs
```

`a_measured` 单位为 m/s²，`w_measured` 单位为 rad/s，`timestamp_s` 单位为 s。

换算后仍为未经过内参矫正的量测；加速度计量测为比力，静止时模长通常接近重力加速度，尚未去除重力。使用标定参数矫正这些量测，详见[标定参数说明](CALIBRATION_CN.md)第 5.2 节。SDK 不会自动将标定参数应用到 `getIMU` 返回的六轴原始值。

## 三、触发

| 接口名称                      | 功能                     | 参数含义                                                                                                                                                                                                                                   | 返回值                                                |
| ----------------------------- | ------------------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ | ----------------------------------------------------- |
| `setTriggerMode(int mode)`  | 设触发模式               | `mode` `kTriggerModeAuto`(`0`)自动触发:相机按 `setFrameRate` 的帧率连续出图;`kTriggerModeSoft`(`1`)软触发:每调一次 `triggerFrame()` 出一帧;`kTriggerModeExternal`(`2`)外触发:本机不出触发信号,由主相机的触发信号驱动出图 | `>0` 成功 / `-103` 取值非法 / `-104` 被相机拒绝 |
| `getTriggerMode(int& mode)` | 读当前触发模式           | `mode` 输出,取值同上                                                                                                                                                                                                                     | `>0` 成功                                           |
| `setTriggerOut(int out)`    | 设置触发脉冲输出         | `out` `0`关闭输出,`1`开启输出;外触发模式下请求仍会被接受,但有效值始终为 `0`                                                                                                                                                        | `>0` 成功 / `-105` 取值非法 / `-104` 被相机拒绝 |
| `getTriggerOut(int& out)`   | 读取有效触发脉冲输出状态 | `out` 输出,取值为 `0` 或 `1`;外触发模式始终返回 `0`                                                                                                                                                                                | `>0` 成功                                           |
| `triggerFrame()`            | 软触发出一帧             | 无                                                                                                                                                                                                                                         | `>0` 成功 / `-104` 被相机拒绝                     |

> 切换触发模式时,相机会丢弃尚未发出的帧。
>
> 软触发下相机不会主动出图:每次 `triggerFrame()` 成功后,用 `getFrame` 取到对应帧。
> 两次 `triggerFrame()` 的间隔不得小于一帧时间,即 `1000 / 帧率` 毫秒(25 fps 时为 40 ms),所以软触发下 `setFrameRate` 设定的就是允许的最高触发频率。
>
> `triggerFrame()` 返回 `-104` 的情况:当前不是软触发模式;距上次成功触发不足一帧时间;相机尚未开流(首次 `openCamera` 之前)。
> `setTriggerOut(0)` 会在自动和软触发模式下关闭脉冲输出。软触发模式下关闭输出后,`triggerFrame()` 会被拒绝。外触发模式始终关闭脉冲输出,无论请求值是 `0` 还是 `1`。
>
> 多相机同步:各相机的触发线接在一起,一台作主相机,其余作从相机。主相机设为自动触发(`0`)或软触发(`1`),从相机设为外触发(`2`)。
> 主相机自动触发时,所有相机按主相机的帧率同步连续出图;主相机软触发时,主相机每次 `triggerFrame()` 成功,所有相机同时各出一帧。
> 从相机也要调用 `setFrameRate`,并设为与主相机相同的帧率:相机按帧率限制曝光时间上限,从相机帧率设低了,曝光可能超过主相机的触发周期,导致漏帧。

## 四、设备信息

| 接口                                         | 功能                                                                       | 返回值               |
| -------------------------------------------- | -------------------------------------------------------------------------- | -------------------- |
| getCameraType(int& type)                     | 读取机型，0=A，1=P，2=AP                                                   | >0 成功              |
| getDepthUnitMm(double& unitMm)               | 读取深度单位：每个深度计数代表的毫米数，取自相机配置 `Dpu.depth_unit_mm` | >0 成功，-107 无数据 |
| getAppVersion(std::string& version)          | 读取 LocalApp 版本                                                         | >0 成功              |
| GetKernelVersion(std::string& version)       | 读取运行中的 Linux 内核版本                                                | >0 成功              |
| GetCameraLibVersion(std::string& version)    | 读取 libMoveSenseCamera.so 版本                                            | >0 成功              |
| getHardwareVersion(std::string& hardware)    | 读取生产配置硬件版本                                                       | >0 成功，-107 无数据 |
| getProductModelVersion(std::string& product) | 读取生产配置产品型号                                                       | >0 成功，-107 无数据 |
| getCameraSN(std::string& sn)                 | 读取完整 SN                                                                | >0 成功              |
| setCameraSN(const std::string& sn)           | 校验并持久保存 SN，无需断开                                                | >0 成功              |

SN 为 1～63 个 ASCII 字母、数字、下划线或连字符，不截断。硬件版本与产品型号为只读设备信息，每项最多 63 字节。

## 五、双目曝光与增益

| 接口名称                                        | 功能               | 参数含义                                               | 返回值      |
| ----------------------------------------------- | ------------------ | ------------------------------------------------------ | ----------- |
| `setStereoAutoExpo(int onoff)`                | 双目自动曝光开关   | `onoff` `1` 开 / `0` 关                          | `>0` 成功 |
| `setStereoAutoExpoDesiredBin(int brightness)` | 设自动曝光目标亮度 | `brightness` 目标亮度值                              | `>0` 成功 |
| `getStereoAutoExpoDesiredBin(int& brightness)` | 读自动曝光目标亮度 | `brightness` 输出当前目标亮度，范围 0～255 | `>0` 成功 |
| `setStereoExposure(unsigned expus)`           | 设双目曝光时间     | `expus` 微秒，按有效范围限制                         | `>0` 成功 |
| `getStereoExposure(unsigned& expus)`          | 读双目曝光时间     | `expus` 输出微秒                                     | `>0` 成功 |
| `setStereoGain(float gain)`                   | 设双目增益         | `gain` 单位 gain_128:`128` = 1 倍,`2048` = 16 倍 | `>0` 成功 |
| `getStereoGain(float& gain)`                  | 读双目增益         | `gain` 输出,同上单位                                 | `>0` 成功 |
| `setStereoMaxExposure(unsigned expus)`        | 设曝光上限         | `expus` 微秒,钳进 `[1, 65535]`;实际曝光不超过当前帧率允许的上限 | `>0` 成功 |
| `getStereoMaxExposure(unsigned& expus)`       | 读曝光上限         | `expus` 输出微秒                                     | `>0` 成功 |
| `setStereoMinExposure(unsigned expus)`        | 设曝光下限         | `expus` 微秒                                         | `>0` 成功 |
| `getStereoMinExposure(unsigned& expus)`       | 读曝光下限         | `expus` 输出微秒                                     | `>0` 成功 |
| `setStereoMaxGain(float gain)`                | 设增益上限         | `gain` 钳进 `[128, 2048]`                          | `>0` 成功 |
| `getStereoMaxGain(float& gain)`               | 读增益上限         | `gain` 输出                                          | `>0` 成功 |
| `setStereoMinGain(float gain)`                | 设增益下限         | `gain` 钳进 `[128, 2048]`                          | `>0` 成功 |
| `getStereoMinGain(float& gain)`               | 读增益下限         | `gain` 输出                                          | `>0` 成功 |

### 5.1 高低曝光

| 接口                                                        | 功能             | 参数                                                                              | 返回值      |
| ----------------------------------------------------------- | ---------------- | --------------------------------------------------------------------------------- | ----------- |
| `setDualExposureEnabled(bool enable)`                     | 设置高低曝光开关 | `true` 开启，`false` 关闭                                                     | `>0` 成功 |
| `getDualExposureEnabled(bool& enable)`                    | 读取高低曝光开关 | `enable` 输出开关状态                                                           | `>0` 成功 |
| `setDualExposureConfig(const DualExposureConfig& config)` | 设置高低曝光配置 | `highReference` 为 `true` 时以高曝光档为参考，为 `false` 时以低曝光档为参考；`fusionEnabled` 为 `true` 时每对高低曝光帧融合成一个深度结果，为 `false` 时两档交替输出，默认 `false` | `>0` 成功 / `-105` 参数非法 |
| `getDualExposureConfig(DualExposureConfig& config)`       | 读取高低曝光配置 | 输出参考曝光档和两档曝光、增益                                                    | `>0` 成功 |

曝光时间以微秒（µs）为单位，范围为 1～65535。增益用 128～2048 的编码值表示，128 对应 1 倍增益。高档的曝光时间和曝光时间乘增益的乘积都须大于低档。两档曝光过于接近时，相机可能无法区分高低曝光帧。

高档的曝光时间不能超过双目曝光上限和当前帧率允许的上限，低档的曝光时间不能小于双目曝光下限。不满足时，`setDualExposureConfig` 和 `setDualExposureEnabled(true)` 返回 `-105`。

`MovesenseFrame::exposurePhase()` 返回整帧的曝光档位。`DualExposurePhase::Unknown` 为未知，`Low` 为低曝光，`High` 为高曝光。取图成功后读取档位。

开启高低曝光且为自动触发时，`getFrame` 不返回 `Unknown` 帧。只订阅 RGB 时没有曝光档位，`getFrame` 会等到超时并返回 `false`。

## 六、RGB 曝光与增益

| 接口名称                                     | 功能               | 参数含义                      | 返回值      |
| -------------------------------------------- | ------------------ | ----------------------------- | ----------- |
| `setRGBAutoExpo(int onoff)`                | RGB 自动曝光开关   | `onoff` `1` 开 / `0` 关 | `>0` 成功 |
| `setRGBAutoExpoDesiredBin(int brightness)` | 设自动曝光目标亮度 | `brightness` 目标亮度值     | `>0` 成功 |
| `getRGBAutoExpoDesiredBin(int& brightness)` | 读自动曝光目标亮度 | `brightness` 输出当前目标亮度，范围 0～255 | `>0` 成功 |
| `setRGBExposure(unsigned expus)`           | 设 RGB 曝光时间     | `expus` 微秒                | `>0` 成功 |
| `getRGBExposure(unsigned& expus)`          | 读 RGB 曝光时间     | `expus` 输出微秒            | `>0` 成功 |
| `setRGBGain(float gain)`                   | 设 RGB 增益         | `gain` 单位 gain_128        | `>0` 成功 |
| `getRGBGain(float& gain)`                  | 读 RGB 增益         | `gain` 输出                 | `>0` 成功 |
| `setRGBMaxExposure(unsigned expus)`        | 设曝光上限         | `expus` 微秒                | `>0` 成功 |
| `getRGBMaxExposure(unsigned& expus)`       | 读曝光上限         | `expus` 输出                | `>0` 成功 |
| `setRGBMinExposure(unsigned expus)`        | 设曝光下限         | `expus` 微秒                | `>0` 成功 |
| `getRGBMinExposure(unsigned& expus)`       | 读曝光下限         | `expus` 输出                | `>0` 成功 |
| `setRGBMaxGain(float gain)`                | 设增益上限         | `gain` 钳进 `[128, 2048]` | `>0` 成功 |
| `getRGBMaxGain(float& gain)`               | 读增益上限         | `gain` 输出                 | `>0` 成功 |
| `setRGBMinGain(float gain)`                | 设增益下限         | `gain` 钳进 `[128, 2048]` | `>0` 成功 |
| `getRGBMinGain(float& gain)`               | 读增益下限         | `gain` 输出                 | `>0` 成功 |

## 七、画质调节

### 7.1 色彩调节

| 接口名称                                                                                                              | 功能                          | 参数含义                                                         | 返回值      |
| --------------------------------------------------------------------------------------------------------------------- | ----------------------------- | ---------------------------------------------------------------- | ----------- |
| `setStereoColorAdjust(bool enable, unsigned brightness, unsigned contrast, unsigned saturation, unsigned hue)`      | 设双目亮度/对比度/饱和度/色调 | `enable` 色彩调节总开关;其余四项范围 `[0,100]`,`50` 为中性 | `>0` 成功 |
| `getStereoColorAdjust(bool& enable, unsigned& brightness, unsigned& contrast, unsigned& saturation, unsigned& hue)` | 读双目色彩参数                | 五项输出                                                         | `>0` 成功 |
| `setRGBColorAdjust(...)`                                                                                            | 设 RGB 色彩参数                | 同上                                                             | `>0` 成功 |
| `getRGBColorAdjust(...)`                                                                                            | 读 RGB 色彩参数                | 同上                                                             | `>0` 成功 |

### 7.2 锐化

| 接口名称                                                                                                  | 功能       | 参数含义                                                                                                                     | 返回值      |
| --------------------------------------------------------------------------------------------------------- | ---------- | ---------------------------------------------------------------------------------------------------------------------------- | ----------- |
| `setStereoSharpen(bool enable, unsigned strength)`                                                      | 设双目锐化 | `enable` 锐化开关;`strength` 范围 `[0,100]`,**`50` = 相机出厂调优强度**,`0` 不锐化,`100` 约为出厂值的 2 倍 | `>0` 成功 |
| `getStereoSharpen(bool& enable, unsigned& strength, unsigned& textureStrength, unsigned& edgeStrength)` | 读双目锐化 | 前两项同上；`textureStrength` / `edgeStrength` 为实际纹理 / 边缘锐化强度诊断值                                           | `>0` 成功 |
| `setRGBSharpen(bool enable, unsigned strength)`                                                         | 设 RGB 锐化 | 同上                                                                                                                         | `>0` 成功 |
| `getRGBSharpen(...)`                                                                                    | 读 RGB 锐化 | 同上                                                                                                                         | `>0` 成功 |

> 出厂默认锐化为关闭状态。

### 7.3 白平衡

| 接口名称                                                      | 功能                | 参数含义                                                          | 返回值      |
| ------------------------------------------------------------- | ------------------- | ----------------------------------------------------------------- | ----------- |
| `setStereoAutoWb(bool autoMode)`                            | 双目白平衡自动/手动 | `autoMode` `true` 自动(AWB),`false` 手动                    | `>0` 成功 |
| `getStereoAutoWb(bool& autoMode)`                           | 读双目白平衡模式    | `autoMode` 输出                                                 | `>0` 成功 |
| `setStereoWbGain(float rGain, float gGain, float bGain)`    | 设双目白平衡增益    | 三路增益,单位**倍数**:`1.0f` = 1 倍。范围 `[0, 15.996]` | `>0` 成功 |
| `getStereoWbGain(float& rGain, float& gGain, float& bGain)` | 读双目白平衡增益    | 三项输出,单位倍数                                                 | `>0` 成功 |
| `setRGBAutoWb(bool autoMode)`                               | RGB 白平衡自动/手动 | 同上                                                              | `>0` 成功 |
| `getRGBAutoWb(bool& autoMode)`                              | 读 RGB 白平衡模式    | 同上                                                              | `>0` 成功 |
| `setRGBWbGain(float rGain, float gGain, float bGain)`       | 设 RGB 白平衡增益    | 同上                                                              | `>0` 成功 |
| `getRGBWbGain(...)`                                         | 读 RGB 白平衡增益    | 同上                                                              | `>0` 成功 |

## 八、标定数据

标定接口、参数含义、单位和坐标关系见[标定参数说明](CALIBRATION_CN.md)。

## 九、帧率与降采样

| 接口名称                               | 功能                       | 参数含义                                                                                                     | 返回值      |
| -------------------------------------- | -------------------------- | ------------------------------------------------------------------------------------------------------------ | ----------- |
| `setFrameRate(int fps)`              | 设帧率                     | `fps` 目标帧率,有效范围 `[5,25]`,范围外相机忽略并保持原值(仍返回成功);实际上限受订阅内容与降采样状态约束 | `>0` 成功 |
| `getFrameRate(int& fps)`             | 读帧率                     | `fps` 输出                                                                                                 | `>0` 成功 |
| `setDownsampleMode(int mode)`        | 设降采样方式               | `0` 前降采样(算法前降分辨率)/ `1` 后降采样(发送前缩图)                                                   | `>0` 成功 |
| `setDepthDownsample(bool onoff)`     | 深度图降采样开关           | `onoff` `true` 开启                                                                                      | `>0` 成功 |
| `setRGBDownsample(bool onoff)`       | RGB 降采样开关             | `onoff` `true` 开启                                                                                      | `>0` 成功 |
| `setStereoDownsample(bool onoff)`    | 双目降采样开关             | `onoff` `true` 开启                                                                                      | `>0` 成功 |
| `setChunkSize(int bytes)`            | 设 TCP 分包大小            | `bytes` 钳进 `[1024, 262144]`                                                                            | `>0` 成功 |
| `setRegistrationSwitch(bool onoff)`  | 深度到彩色的配准开关       | `onoff` `true` 开启配准                                                                                  | `>0` 成功 |
| `getRegistrationSwitch(bool& onoff)` | 读取相机当前的深度配准开关 | `onoff` 输出开关状态                                                                                       | `>0` 成功 |

### 9.1 图像压缩

先打开参数通道。双目与 RGB 的开关相互独立，出厂默认均为关闭。需要原始图像时，在开流前关闭对应通道的压缩。

| 方法                                                                                    | 说明          | 参数                          | 返回值      |
| --------------------------------------------------------------------------------------- | ------------- | ----------------------------- | ----------- |
| `setRgbCompression(bool enabled, CompressionCodec codec = CompressionCodec::Jpeg)`    | 设置 RGB 压缩 | `true` 开启，`false` 关闭 | `>0` 成功 |
| `getRgbCompression(bool& enabled, CompressionCodec& codec)`                           | 读取 RGB 压缩 | 输出配置的开关和格式          | `>0` 成功 |
| `setStereoCompression(bool enabled, CompressionCodec codec = CompressionCodec::Jpeg)` | 设置双目压缩  | `true` 开启，`false` 关闭 | `>0` 成功 |
| `getStereoCompression(bool& enabled, CompressionCodec& codec)`                        | 读取双目压缩  | 输出配置的开关和格式          | `>0` 成功 |

目前支持 `CompressionCodec::Jpeg`。

### 9.2 深度匹配参数

先打开参数通道。`DepthMatchGroup::PreDownsample`（`0`）为前降采样组，`DepthMatchGroup::FullResolution`（`1`）为全分辨率组，两组参数分别保存。

| 方法 | 说明 | 参数 | 返回值 |
| --- | --- | --- | --- |
| `setDepthConfig(DepthMatchGroup group, const DepthMatchConfig& config)` | 写入一组深度匹配参数 | `config` 为该组 18 项参数 | `>0` 成功 / `-100` 相机固件不支持 / `-105` 参数非法 / `-106` 相机保存失败 / `-109` 相机应用失败 |
| `getDepthConfig(DepthMatchGroup group, DepthMatchConfig& config)` | 读取一组深度匹配参数 | 输出该组当前参数 | `>0` 成功 / `-100` 相机固件不支持 |

`DepthMatchConfig` 各字段的允许值如下，“相机配置字段”为 `RuntimeConfig.json` 中 `Dpu.match_params`（前降采样组）或 `Dpu.match_params_full`（全分辨率组）下的同名项。

| 字段 | 类型 | 允许值 | 相机配置字段 |
| --- | --- | --- | --- |
| `isPostProc` | `bool` | `true` / `false` | `is_post_proc` |
| `isFilterDispByConf` | `bool` | `true` / `false` | `is_filter_disp_by_conf` |
| `isEnableDispSubpixel` | `bool` | `true` / `false` | `is_enable_disp_subpixel` |
| `maskMode` | `DepthMaskMode` | `Mask1x1`、`Mask3x3`、`Mask5x5`、`Mask7x7`、`Mask9x9`、`Mask11x11`、`Mask13x13`、`Mask15x15`、`Mask17x17`（`0`～`8`） | `mask_mode` |
| `speedAccuracyMode` | `DepthSpeedAccuracyMode` | `Speed`（`0`）、`Accuracy`（`1`） | `speed_accuracy_mode` |
| `bgMode` | `DepthBackgroundMode` | `None`（`0`）、`LowLight`（`1`）、`NormalLight`（`2`）、`HighLight`（`3`） | `bg_mode` |
| `optiMode` | `DepthOptimizationMode` | `Default`（`0`）、`Adaptive`（`1`） | `opti_mode` |
| `dispNum` | `int` | 16、32、48、64、80、96、112、128、160、192、224 | `disp_num` |
| `dispStartPos` | `int` | `[-224, 224]` 内的偶数，且 `dispStartPos + dispNum` 小于该组图像宽度 | `disp_start_pos` |
| `firstPenaltyCoef` | `int` | `[0, 127]` | `first_penalty_coef` |
| `secondPenaltyCoef` | `int` | `[0, 127]` | `second_penalty_coef` |
| `fgInitCostZeroThr` | `int` | `[1, 16]` | `fg_init_cost_zero_thr` |
| `localFeature` | `int` | `[0, 8]` | `local_feature` |
| `confFilterDispThr` | `int` | `[0, 15]` | `conf_filter_disp_thr` |
| `aggregateCoef` | `int` | `[0, 8]` | `aggregate_coef` |
| `uniqueRatio` | `int` | `[0, 31]` | `unique_ratio` |
| `minZ` | `int` | `[0, 65534]`，单位毫米，且小于 `maxZ` | `min_z` |
| `maxZ` | `int` | `[1, 65535]`，单位毫米，且大于 `minZ` | `max_z` |

`dispNum` 小于 128 时为 16 的倍数，不小于 128 时为 32 的倍数。

`setDepthConfig` 在发送前检查组别和上表全部取值，任一项不合法即返回 `-105`，不向相机发送。`dispStartPos + dispNum` 与图像宽度的关系由相机检查。相机收到后再次检查，不合法时返回 `-105`，当前参数和 `RuntimeConfig.json` 都不修改。所改组正在使用时立即生效，图像短暂中断；否则在下次切换降采样方式时生效。

## 十、ROI

| 接口名称                                                                                           | 功能           | 参数含义                                                                                                                                | 返回值                                                |
| -------------------------------------------------------------------------------------------------- | -------------- | --------------------------------------------------------------------------------------------------------------------------------------- | ----------------------------------------------------- |
| `setRoi(RoiStream stream, bool enable, unsigned x1, unsigned y1, unsigned x2, unsigned y2)`      | 设某一路的裁窗 | `stream` 见 `RoiStream` 枚举(六路);`enable` `false` 时坐标忽略;坐标为**0 基、左上闭、右下开**,须为偶数且窗口不小于 16×16 | `>0` 成功 / `-101` 参数非法 / `-102` 被相机拒绝 |
| `getRoi(RoiStream stream, bool& enable, unsigned& x1, unsigned& y1, unsigned& x2, unsigned& y2)` | 读某一路的裁窗 | 输出当前生效值                                                                                                                          | `>0` 成功                                           |

> 深度图不支持 ROI。
> 检测框(SEG)坐标以完整图像为基准。

### 10.1 自动曝光测光区域

| 接口                                                                                           | 功能                           | 返回值      |
| ---------------------------------------------------------------------------------------------- | ------------------------------ | ----------- |
| `setStereoExposureRoi(bool enable, unsigned x1, unsigned y1, unsigned x2, unsigned y2)`      | 设置双目测光矩形，取右目主 ISP | `>0` 成功 |
| `getStereoExposureRoi(bool& enable, unsigned& x1, unsigned& y1, unsigned& x2, unsigned& y2)` | 读取当前生效的双目测光矩形 | `>0` 成功 |
| `setRgbExposureRoi(bool enable, unsigned x1, unsigned y1, unsigned x2, unsigned y2)`         | 设置 RGB 测光矩形              | `>0` 成功 |
| `getRgbExposureRoi(bool& enable, unsigned& x1, unsigned& y1, unsigned& x2, unsigned& y2)`    | 读取 RGB 测光矩形              | `>0` 成功 |
| `setRgbExposureRoiProjection(bool enable, double distanceM = 1.0)` | 设置 RGB 到双目的测光区域投影 | `>0` 成功 |
| `getRgbExposureRoiProjection(bool& enable, double& distanceM)` | 读取投影开关和基准距离 | `>0` 成功 |

测光区域在自动曝光时生效。

投影返回 `-100` 表示相机不支持，`-105` 表示参数无效或没有有效投影区域（例如 ROI 太小），`-109` 表示标定不可用或应用、保存投影结果失败。投影状态回包内容无效时返回 `-107`。投影开启时，手动设置双目 ROI 返回 `-102`，读取接口返回当前生效的选区。

## 十一、DOE 投射器

| 接口名称                         | 功能        | 参数含义                                                                                      | 返回值      |
| -------------------------------- | ----------- | --------------------------------------------------------------------------------------------- | ----------- |
| `setDOEPower(unsigned power)`  | 设 DOE 功率 | `power` `[0,255]`,超出按 `255`;`0` 关闭,其余每 32 为一档,共 8 档,档位越高开的通道越多 | `>0` 成功 |
| `getDOEPower(unsigned& power)` | 读 DOE 功率 | `power` 输出,为最近一次设置的 `[0,255]` 值                                                | `>0` 成功 |

> 被动式 P 型机没有 DOE。

## 十二、网络配置

| 接口                                          | 功能                                | 返回值          |
| --------------------------------------------- | ----------------------------------- | --------------- |
| GetNetworkConfig(NetworkConfig& config)       | 读取 eth0 当前 IP、掩码、网关和 MAC | >0 成功         |
| SetNetworkConfig(const NetworkConfig& config) | 一次校验、保存并动态应用网络配置    | >0 已接受并保存 |

错误：-105 参数非法，-106 持久保存失败，-107 信息不可用，-108 改网忙。所有连接类错误保留 <=0 返回约定。不得把超时或断开当作应用成功，需通过新地址回读确认。

## 十三、相机发现

| 接口名称                                                     | 功能                 | 参数含义                                                       | 返回值                               |
| ------------------------------------------------------------ | -------------------- | -------------------------------------------------------------- | ------------------------------------ |
| `scanSingleCamera(std::string ip, CameraInfo& cameraInfo)` | 探测指定 IP 的相机   | `ip` 目标;`cameraInfo` 输出信息(ip、mac、gateway、netmask) | `0` 成功,`<0` 失败(超时或无回应) |
| `scanAllCameras(std::string broadcastIP)`                  | 在指定广播域扫描     | `broadcastIP` 广播地址,默认 `255.255.255.255`              | 相机信息数组                         |
| `scanAllNetworkInterfaces()`                               | 遍历本机所有网卡扫描 | 无                                                             | 相机信息数组                         |
| `setScanTimeout(int timeoutMS)`                            | 设扫描超时           | `timeoutMS` 毫秒                                             | 无                                   |
| `setScanPort(int port)`                                    | 设扫描端口           | `port` 默认 5004                                             | 无                                   |
| `scanCameras(...)`(静态)                                   | 静态版广播扫描       | `broadcastIP` / `port` / `timeoutMS`                     | 相机信息数组                         |
| `scanCamerasAllInterfaces(...)`(静态)                      | 静态版全网卡扫描     | `port` / `timeoutMS`                                       | 相机信息数组                         |

> 多网卡机器建议用 `scanAllNetworkInterfaces()`,它会逐个网卡发广播,避免只扫到默认路由所在网段。

扫描结果的 `CameraInfo::isX95` 在回包带有 `X95` 标识时为 `true`，其他回包（含旧版 X95 固件）为 `false`。扫描列表保留全部有效响应。

广播扫描的超时大于 0 时，每次发出广播后开始一个固定的收包窗口，收到回包不会延长窗口。

## 十四、SDK 版本

| 接口名称                                                   | 功能              | 参数含义                               | 返回值                    |
| ---------------------------------------------------------- | ----------------- | -------------------------------------- | ------------------------- |
| `simou3_get_version(int* major, int* minor, int* patch)` | 读 SDK 版本号     | 三个输出,可传 `nullptr` 忽略其中某项 | 无                        |
| `simou3_get_version_string()`                            | 读 SDK 版本字符串 | 无                                     | 当前链接的 SDK 版本字符串 |
