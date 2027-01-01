// SPDX-FileCopyrightText: 2026 The LineageOS Project
// SPDX-License-Identifier: Apache-2.0

#include <charconv>
#include <chrono>
#include <cstring>
#include <dirent.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>
#include <unistd.h>

#include <aidl/android/hardware/camera/common/CameraDeviceStatus.h>
#include <aidl/android/hardware/camera/common/Status.h>
#include <aidl/android/hardware/camera/common/TorchModeStatus.h>
#include <aidl/android/hardware/camera/device/BnCameraDevice.h>
#include <aidl/android/hardware/camera/device/BnCameraDeviceSession.h>
#include <aidl/android/hardware/camera/device/BufferStatus.h>
#include <aidl/android/hardware/camera/device/ErrorCode.h>
#include <aidl/android/hardware/camera/device/ErrorMsg.h>
#include <aidl/android/hardware/camera/device/ICameraDeviceCallback.h>
#include <aidl/android/hardware/camera/device/NotifyMsg.h>
#include <aidl/android/hardware/camera/device/ShutterMsg.h>
#include <aidl/android/hardware/camera/device/StreamRotation.h>
#include <aidl/android/hardware/camera/device/StreamType.h>
#include <aidl/android/hardware/camera/provider/BnCameraProvider.h>
#include <aidl/android/hardware/camera/provider/ICameraProviderCallback.h>
#include <aidl/android/hardware/common/NativeHandle.h>
#include <aidl/android/hardware/graphics/common/BufferUsage.h>
#include <aidl/android/hardware/graphics/common/Dataspace.h>
#include <aidl/android/hardware/graphics/common/PixelFormat.h>

#include <android/binder_manager.h>
#include <android/binder_process.h>
#include <cutils/native_handle.h>
#include <fmq/AidlMessageQueue.h>
#include <hardware/camera3.h>
#include <hardware/camera_common.h>
#include <hardware/gralloc.h>
#include <hardware/hardware.h>
#include <android-base/file.h>
#include <android-base/strings.h>
#include <log/log.h>
#include <system/camera_metadata.h>

namespace {

using aidl::android::hardware::camera::common::CameraDeviceStatus;
using aidl::android::hardware::camera::common::CameraResourceCost;
using aidl::android::hardware::camera::common::Status;
using aidl::android::hardware::camera::common::TorchModeStatus;
using aidl::android::hardware::camera::common::VendorTagSection;
using aidl::android::hardware::camera::device::BnCameraDevice;
using aidl::android::hardware::camera::device::BnCameraDeviceSession;
using aidl::android::hardware::camera::device::BufferCache;
using aidl::android::hardware::camera::device::BufferStatus;
using aidl::android::hardware::camera::device::CameraMetadata;
using aidl::android::hardware::camera::device::CameraOfflineSessionInfo;
using aidl::android::hardware::camera::device::CaptureRequest;
using aidl::android::hardware::camera::device::CaptureResult;
using aidl::android::hardware::camera::device::ConfigureStreamsRet;
using aidl::android::hardware::camera::device::ErrorCode;
using aidl::android::hardware::camera::device::ErrorMsg;
using aidl::android::hardware::camera::device::HalStream;
using aidl::android::hardware::camera::device::ICameraDevice;
using aidl::android::hardware::camera::device::ICameraDeviceCallback;
using aidl::android::hardware::camera::device::ICameraDeviceSession;
using aidl::android::hardware::camera::device::ICameraInjectionSession;
using aidl::android::hardware::camera::device::ICameraOfflineSession;
using aidl::android::hardware::camera::device::NotifyMsg;
using aidl::android::hardware::camera::device::RequestTemplate;
using aidl::android::hardware::camera::device::ShutterMsg;
using aidl::android::hardware::camera::device::Stream;
using aidl::android::hardware::camera::device::StreamBuffer;
using aidl::android::hardware::camera::device::StreamConfiguration;
using aidl::android::hardware::camera::device::StreamRotation;
using aidl::android::hardware::camera::device::StreamType;
using aidl::android::hardware::camera::provider::BnCameraProvider;
using aidl::android::hardware::camera::provider::CameraIdAndStreamCombination;
using aidl::android::hardware::camera::provider::ConcurrentCameraIdCombination;
using aidl::android::hardware::camera::provider::ICameraProviderCallback;
using aidl::android::hardware::common::NativeHandle;
using aidl::android::hardware::common::fmq::MQDescriptor;
using aidl::android::hardware::common::fmq::SynchronizedReadWrite;
using aidl::android::hardware::graphics::common::BufferUsage;
using aidl::android::hardware::graphics::common::Dataspace;
using aidl::android::hardware::graphics::common::PixelFormat;
using ndk::ScopedAStatus;

using MetadataQueue = android::AidlMessageQueue<int8_t, SynchronizedReadWrite>;

constexpr size_t kMetadataQueueSize = 1024 * 1024;
constexpr char kDevicePrefix[] = "device@1.1/internal/";

ScopedAStatus statusError(Status s) {
    return (s == Status::OK)
                   ? ScopedAStatus::ok()
                   : ScopedAStatus::fromServiceSpecificError(static_cast<int32_t>(s));
}

void copyMetadataToAidl(const camera_metadata_t* src, CameraMetadata* dst) {
    dst->metadata.clear();
    if (!src) return;
    size_t sz = get_camera_metadata_size(src);
    if (sz == 0) return;
    const auto* p = reinterpret_cast<const uint8_t*>(src);
    dst->metadata.assign(p, p + sz);
}

native_handle_t* cloneAidlNativeHandle(const NativeHandle& nh) {
    if (nh.fds.empty() && nh.ints.empty()) {
        return nullptr;
    }
    native_handle_t* h = native_handle_create(
            static_cast<int>(nh.fds.size()), static_cast<int>(nh.ints.size()));
    if (!h) return nullptr;

    for (size_t i = 0; i < nh.fds.size(); ++i) {
        int dupFd = ::fcntl(nh.fds[i].get(), F_DUPFD_CLOEXEC, 0);
        if (dupFd < 0) {
            for (size_t j = 0; j < i; ++j) ::close(h->data[j]);
            native_handle_delete(h);
            return nullptr;
        }
        h->data[i] = dupFd;
    }
    for (size_t i = 0; i < nh.ints.size(); ++i) {
        h->data[nh.fds.size() + i] = nh.ints[i];
    }
    return h;
}

int dupAidlFenceFd(const NativeHandle& nh) {
    if (nh.fds.size() == 1 && nh.ints.empty()) {
        int fd = nh.fds[0].get();
        if (fd >= 0) {
            return ::fcntl(fd, F_DUPFD_CLOEXEC, 0);
        }
    }
    return -1;
}

struct CachedBufferSlot {
    int32_t streamId = -1;
    int64_t bufferId = 0;
    native_handle_t* rawHandle = nullptr;
    buffer_handle_t handlePtr = nullptr;

    CachedBufferSlot(int32_t sid, int64_t bid, native_handle_t* h)
        : streamId(sid), bufferId(bid), rawHandle(h), handlePtr(h) {}

    ~CachedBufferSlot() {
        if (rawHandle) {
            native_handle_close(rawHandle);
            native_handle_delete(rawHandle);
            rawHandle = nullptr;
            handlePtr = nullptr;
        }
    }
};

class LibcameraDevice;

class LibcameraDeviceSession : public BnCameraDeviceSession, private camera3_callback_ops_t {
public:
    LibcameraDeviceSession(std::shared_ptr<LibcameraDevice> parent,
                           camera3_device_t* dev3,
                           std::shared_ptr<ICameraDeviceCallback> cb)
        : mParent(std::move(parent)),
          mDev3(dev3),
          mCallback(std::move(cb)),
          mReqQueue(kMetadataQueueSize, false),
          mResQueue(kMetadataQueueSize, false) {
        camera3_callback_ops_t::process_capture_result = &LibcameraDeviceSession::sProcessCaptureResult;
        camera3_callback_ops_t::notify = &LibcameraDeviceSession::sNotify;
    }

    int initHal() {
        return mDev3->ops->initialize(mDev3, static_cast<camera3_callback_ops_t*>(this));
    }

    ~LibcameraDeviceSession() override {
        closeInternal();
    }

    camera3_device_t* rawDev3() const { return mDev3; }
    bool isClosed() const { return mClosed; }

    ScopedAStatus close() override;
    ScopedAStatus configureStreams(const StreamConfiguration& cfg,
                                   std::vector<HalStream>* out) override;
    ScopedAStatus configureStreamsV2(const StreamConfiguration& cfg,
                                     ConfigureStreamsRet* out) override {
        return configureStreams(cfg, &out->halStreams);
    }
    ScopedAStatus constructDefaultRequestSettings(RequestTemplate type,
                                                  CameraMetadata* out) override;
    ScopedAStatus flush() override;
    ScopedAStatus getCaptureRequestMetadataQueue(
            MQDescriptor<int8_t, SynchronizedReadWrite>* out) override {
        *out = mReqQueue.dupeDesc();
        return ScopedAStatus::ok();
    }
    ScopedAStatus getCaptureResultMetadataQueue(
            MQDescriptor<int8_t, SynchronizedReadWrite>* out) override {
        *out = mResQueue.dupeDesc();
        return ScopedAStatus::ok();
    }
    ScopedAStatus isReconfigurationRequired(const CameraMetadata&,
                                            const CameraMetadata&,
                                            bool* out) override {
        *out = false;
        return ScopedAStatus::ok();
    }
    ScopedAStatus processCaptureRequest(const std::vector<CaptureRequest>& requests,
                                        const std::vector<BufferCache>& cachesToRemove,
                                        int32_t* outCount) override;
    ScopedAStatus signalStreamFlush(const std::vector<int32_t>&, int32_t) override {
        return ScopedAStatus::ok();
    }
    ScopedAStatus switchToOffline(const std::vector<int32_t>&,
                                  CameraOfflineSessionInfo*,
                                  std::shared_ptr<ICameraOfflineSession>*) override {
        return statusError(Status::OPERATION_NOT_SUPPORTED);
    }
    ScopedAStatus repeatingRequestEnd(int32_t, const std::vector<int32_t>&) override {
        return ScopedAStatus::ok();
    }

private:
    static void sProcessCaptureResult(const camera3_callback_ops_t* ops,
                                      const camera3_capture_result_t* result) {
        auto* self = const_cast<LibcameraDeviceSession*>(
                static_cast<const LibcameraDeviceSession*>(ops));
        self->onProcessCaptureResult(result);
    }

    static void sNotify(const camera3_callback_ops_t* ops,
                        const camera3_notify_msg_t* msg) {
        auto* self = const_cast<LibcameraDeviceSession*>(
                static_cast<const LibcameraDeviceSession*>(ops));
        self->onNotify(msg);
    }

    void onProcessCaptureResult(const camera3_capture_result_t* result);
    void onNotify(const camera3_notify_msg_t* msg);
    void closeInternal();

    std::shared_ptr<LibcameraDevice> mParent;
    camera3_device_t* mDev3 = nullptr;
    std::shared_ptr<ICameraDeviceCallback> mCallback;
    MetadataQueue mReqQueue;
    MetadataQueue mResQueue;

    std::mutex mSessionLock;
    std::mutex mBufferLock;
    std::mutex mCallbackLock;
    bool mClosed = false;

    std::map<int32_t, std::unique_ptr<camera3_stream_t>> mStreams;
    std::map<const camera3_stream_t*, int32_t> mStreamPtrToId;
    std::map<std::pair<int32_t, int64_t>, std::unique_ptr<CachedBufferSlot>> mBufferCache;
    std::map<const buffer_handle_t*, std::pair<int32_t, int64_t>> mPtrToBufferKey;
};


class TorchController {
public:
    static constexpr int32_t kMaxLevel = 5;
    static constexpr int32_t kDefaultLevel = 3;

    void registerBackCamera(int cameraId) {
        std::lock_guard<std::mutex> l(mMutex);
        mBackCameraIds.insert(cameraId);
    }

    bool isBackCamera(int cameraId) const {
        std::lock_guard<std::mutex> l(mMutex);
        return mBackCameraIds.count(cameraId) > 0;
    }

    void setProviderCallback(const std::shared_ptr<ICameraProviderCallback>& cb) {
        std::vector<int> ids;
        TorchModeStatus st = TorchModeStatus::NOT_AVAILABLE;
        bool hasSysfs = hasTorchNode();
        {
            std::lock_guard<std::mutex> l(mMutex);
            mCallback = cb;
            if (!hasSysfs || !cb) return;
            ids.assign(mBackCameraIds.begin(), mBackCameraIds.end());
            if (!mOpenBackCameras.empty()) {
                st = TorchModeStatus::NOT_AVAILABLE;
            } else {
                st = mTorchEnabled ? TorchModeStatus::AVAILABLE_ON : TorchModeStatus::AVAILABLE_OFF;
            }
        }
        for (int id : ids) {
            cb->torchModeStatusChange(std::string(kDevicePrefix) + std::to_string(id), st);
        }
    }

    void onCameraSessionOpened(int cameraId) {
        std::shared_ptr<ICameraProviderCallback> cb;
        std::vector<int> ids;
        {
            std::lock_guard<std::mutex> l(mMutex);
            if (mBackCameraIds.count(cameraId) == 0) return;
            bool wasIdle = mOpenBackCameras.empty();
            mOpenBackCameras.insert(cameraId);
            if (mTorchEnabled) {
                writeBrightnessLocked(0);
                mTorchEnabled = false;
                mStrengthLevel = kDefaultLevel;
            }
            if (!wasIdle || !mCallback || !hasTorchNode()) return;
            cb = mCallback;
            ids.assign(mBackCameraIds.begin(), mBackCameraIds.end());
        }
        for (int id : ids) {
            cb->torchModeStatusChange(std::string(kDevicePrefix) + std::to_string(id),
                                      TorchModeStatus::NOT_AVAILABLE);
        }
    }

    void onCameraSessionClosed(int cameraId) {
        std::shared_ptr<ICameraProviderCallback> cb;
        std::vector<int> ids;
        {
            std::lock_guard<std::mutex> l(mMutex);
            if (mBackCameraIds.count(cameraId) == 0) return;
            mOpenBackCameras.erase(cameraId);
            if (!mOpenBackCameras.empty()) return;
            writeBrightnessLocked(0);
            mTorchEnabled = false;
            mStrengthLevel = kDefaultLevel;
            if (!mCallback || !hasTorchNode()) return;
            cb = mCallback;
            ids.assign(mBackCameraIds.begin(), mBackCameraIds.end());
        }
        for (int id : ids) {
            cb->torchModeStatusChange(std::string(kDevicePrefix) + std::to_string(id),
                                      TorchModeStatus::AVAILABLE_OFF);
        }
    }

    Status setTorchMode(int cameraId, bool enabled) {
        return setTorchInternal(cameraId, enabled, kDefaultLevel);
    }

    Status turnOnWithStrength(int cameraId, int32_t level) {
        if (level < 1 || level > kMaxLevel) {
            return Status::ILLEGAL_ARGUMENT;
        }
        return setTorchInternal(cameraId, true, level);
    }

    Status getStrengthLevel(int cameraId, int32_t* outLevel) const {
        std::lock_guard<std::mutex> l(mMutex);
        if (mBackCameraIds.count(cameraId) == 0 || !hasTorchNode()) {
            return Status::OPERATION_NOT_SUPPORTED;
        }
        *outLevel = mTorchEnabled ? mStrengthLevel : kDefaultLevel;
        return Status::OK;
    }

private:
    static constexpr const char* kBrightnessPath = "/sys/class/leds/white:flash/brightness";
    static constexpr const char* kMaxBrightnessPath = "/sys/class/leds/white:flash/max_brightness";

    static bool hasTorchNode() {
        return ::access(kBrightnessPath, R_OK | W_OK) == 0;
    }

    static int readMaxBrightness() {
        std::string raw;
        if (android::base::ReadFileToString(kMaxBrightnessPath, &raw)) {
            int val = std::atoi(android::base::Trim(raw).c_str());
            if (val > 0) return val;
        }
        return 255;
    }

    bool writeBrightnessLocked(int value) {
        return android::base::WriteStringToFile(std::to_string(value), kBrightnessPath);
    }

    Status setTorchInternal(int cameraId, bool enabled, int32_t level) {
        std::shared_ptr<ICameraProviderCallback> cb;
        std::vector<int> ids;
        TorchModeStatus st = TorchModeStatus::AVAILABLE_OFF;
        {
            std::lock_guard<std::mutex> l(mMutex);
            if (mBackCameraIds.count(cameraId) == 0 || !hasTorchNode()) {
                return Status::OPERATION_NOT_SUPPORTED;
            }
            if (!mOpenBackCameras.empty()) {
                return Status::CAMERA_IN_USE;
            }
            int targetHw = 0;
            if (enabled) {
                int maxHw = readMaxBrightness();
                targetHw = std::max(1, (maxHw * level) / kMaxLevel);
            }
            if (!writeBrightnessLocked(targetHw)) {
                ALOGE("Failed to write %d to %s", targetHw, kBrightnessPath);
                return Status::INTERNAL_ERROR;
            }
            mTorchEnabled = enabled;
            mStrengthLevel = enabled ? level : kDefaultLevel;
            st = enabled ? TorchModeStatus::AVAILABLE_ON : TorchModeStatus::AVAILABLE_OFF;
            cb = mCallback;
            ids.assign(mBackCameraIds.begin(), mBackCameraIds.end());
        }
        if (cb) {
            for (int id : ids) {
                cb->torchModeStatusChange(std::string(kDevicePrefix) + std::to_string(id), st);
            }
        }
        return Status::OK;
    }

    mutable std::mutex mMutex;
    std::set<int> mBackCameraIds;
    std::set<int> mOpenBackCameras;
    std::shared_ptr<ICameraProviderCallback> mCallback;
    bool mTorchEnabled = false;
    int32_t mStrengthLevel = kDefaultLevel;
};

class LibcameraDevice : public BnCameraDevice {
public:
    LibcameraDevice(camera_module_t* module, int cameraId,
                    std::shared_ptr<TorchController> torch)
        : mModule(module),
          mCameraId(cameraId),
          mIdStr(std::to_string(cameraId)),
          mTorch(std::move(torch)) {}

    void setSelf(std::shared_ptr<LibcameraDevice> self) { mSelf = self; }

    void onSessionClosed(LibcameraDeviceSession* sess) {
        bool notifyTorch = false;
        {
            std::lock_guard<std::mutex> l(mLock);
            auto cur = mActiveSession.lock();
            if (cur.get() == sess) {
                mActiveSession.reset();
                notifyTorch = true;
            }
        }
        if (notifyTorch && mTorch) {
            mTorch->onCameraSessionClosed(mCameraId);
        }
    }

    ScopedAStatus getCameraCharacteristics(CameraMetadata* out) override {
        camera_info info{};
        int ret = mModule->get_camera_info(mCameraId, &info);
        if (ret != 0 || !info.static_camera_characteristics) {
            return statusError(Status::INTERNAL_ERROR);
        }
        copyMetadataToAidl(info.static_camera_characteristics, out);
        return ScopedAStatus::ok();
    }

    ScopedAStatus getPhysicalCameraCharacteristics(const std::string&,
                                                   CameraMetadata*) override {
        return statusError(Status::ILLEGAL_ARGUMENT);
    }

    ScopedAStatus getResourceCost(CameraResourceCost* out) override {
        camera_info info{};
        int ret = mModule->get_camera_info(mCameraId, &info);
        if (ret != 0) {
            return statusError(Status::INTERNAL_ERROR);
        }
        out->resourceCost = (info.resource_cost > 0) ? info.resource_cost : 100;
        out->conflictingDevices.clear();
        return ScopedAStatus::ok();
    }

    ScopedAStatus isStreamCombinationSupported(const StreamConfiguration& streams,
                                               bool* out) override {
        *out = false;
        if (streams.streams.empty() || streams.streams.size() > 3) {
            return ScopedAStatus::ok();
        }
        for (const auto& s : streams.streams) {
            if (s.streamType == StreamType::INPUT || s.width <= 0 || s.height <= 0) {
                return ScopedAStatus::ok();
            }
            if (s.format != PixelFormat::IMPLEMENTATION_DEFINED &&
                s.format != PixelFormat::YCBCR_420_888 &&
                s.format != PixelFormat::BLOB) {
                return ScopedAStatus::ok();
            }
        }
        *out = true;
        return ScopedAStatus::ok();
    }

    ScopedAStatus isStreamCombinationWithSettingsSupported(const StreamConfiguration& streams,
                                                           bool* out) override {
        return isStreamCombinationSupported(streams, out);
    }

    ScopedAStatus open(const std::shared_ptr<ICameraDeviceCallback>& callback,
                       std::shared_ptr<ICameraDeviceSession>* out) override {
        if (!callback) {
            return statusError(Status::ILLEGAL_ARGUMENT);
        }
        std::lock_guard<std::mutex> l(mLock);
        if (auto existing = mActiveSession.lock(); existing && !existing->isClosed()) {
            return statusError(Status::CAMERA_IN_USE);
        }

        hw_device_t* hwDev = nullptr;
        int ret = mModule->common.methods->open(&mModule->common, mIdStr.c_str(), &hwDev);
        if (ret != 0 || !hwDev) {
            ALOGE("Failed to open camera %d: %d", mCameraId, ret);
            return statusError((ret == -EBUSY || ret == -EUSERS)
                                       ? Status::CAMERA_IN_USE
                                       : Status::INTERNAL_ERROR);
        }

        auto* dev3 = reinterpret_cast<camera3_device_t*>(hwDev);
        auto session = ndk::SharedRefBase::make<LibcameraDeviceSession>(
                mSelf.lock(), dev3, callback);
        ret = session->initHal();
        if (ret != 0) {
            ALOGE("Failed to initialize camera3 device %d: %d", mCameraId, ret);
            hwDev->close(hwDev);
            return statusError(Status::INTERNAL_ERROR);
        }

        mActiveSession = session;
        if (mTorch) {
            mTorch->onCameraSessionOpened(mCameraId);
        }
        *out = session;
        return ScopedAStatus::ok();
    }

    ScopedAStatus openInjectionSession(const std::shared_ptr<ICameraDeviceCallback>&,
                                       std::shared_ptr<ICameraInjectionSession>*) override {
        return statusError(Status::OPERATION_NOT_SUPPORTED);
    }

    ScopedAStatus setTorchMode(bool enabled) override {
        if (!mTorch) return statusError(Status::OPERATION_NOT_SUPPORTED);
        return statusError(mTorch->setTorchMode(mCameraId, enabled));
    }

    ScopedAStatus turnOnTorchWithStrengthLevel(int32_t torchStrength) override {
        if (!mTorch) return statusError(Status::OPERATION_NOT_SUPPORTED);
        return statusError(mTorch->turnOnWithStrength(mCameraId, torchStrength));
    }

    ScopedAStatus getTorchStrengthLevel(int32_t* strength) override {
        if (!strength) return statusError(Status::ILLEGAL_ARGUMENT);
        if (!mTorch) return statusError(Status::OPERATION_NOT_SUPPORTED);
        return statusError(mTorch->getStrengthLevel(mCameraId, strength));
    }

    ScopedAStatus constructDefaultRequestSettings(RequestTemplate type,
                                                  CameraMetadata* out) override {
        std::lock_guard<std::mutex> l(mLock);
        if (auto sess = mActiveSession.lock(); sess && !sess->isClosed()) {
            const camera_metadata_t* raw = sess->rawDev3()->ops->construct_default_request_settings(
                    sess->rawDev3(), static_cast<int>(type));
            if (!raw) return statusError(Status::ILLEGAL_ARGUMENT);
            copyMetadataToAidl(raw, out);
            return ScopedAStatus::ok();
        }

        hw_device_t* hwDev = nullptr;
        int ret = mModule->common.methods->open(&mModule->common, mIdStr.c_str(), &hwDev);
        if (ret != 0 || !hwDev) {
            return statusError(Status::INTERNAL_ERROR);
        }
        auto* dev3 = reinterpret_cast<camera3_device_t*>(hwDev);
        const camera_metadata_t* raw = dev3->ops->construct_default_request_settings(
                dev3, static_cast<int>(type));
        if (raw) {
            copyMetadataToAidl(raw, out);
        }
        hwDev->close(hwDev);
        return raw ? ScopedAStatus::ok() : statusError(Status::ILLEGAL_ARGUMENT);
    }

    ScopedAStatus getSessionCharacteristics(const StreamConfiguration&,
                                            CameraMetadata* out) override {
        float zoomRange[2] = {1.0f, 1.0f};
        float maxZoom = 1.0f;

        camera_info info{};
        if (mModule->get_camera_info(mCameraId, &info) == 0 && info.static_camera_characteristics) {
            camera_metadata_ro_entry_t entry{};
            if (find_camera_metadata_ro_entry(info.static_camera_characteristics,
                                              ANDROID_SCALER_AVAILABLE_MAX_DIGITAL_ZOOM,
                                              &entry) == 0 &&
                entry.count >= 1) {
                maxZoom = entry.data.f[0];
                zoomRange[1] = maxZoom;
            }
            if (find_camera_metadata_ro_entry(info.static_camera_characteristics,
                                              ANDROID_CONTROL_ZOOM_RATIO_RANGE,
                                              &entry) == 0 &&
                entry.count >= 2) {
                zoomRange[0] = entry.data.f[0];
                zoomRange[1] = entry.data.f[1];
            }
        }

        camera_metadata_t* meta = allocate_camera_metadata(4, 32);
        if (!meta) return statusError(Status::INTERNAL_ERROR);
        add_camera_metadata_entry(meta, ANDROID_CONTROL_ZOOM_RATIO_RANGE, zoomRange, 2);
        add_camera_metadata_entry(meta, ANDROID_SCALER_AVAILABLE_MAX_DIGITAL_ZOOM, &maxZoom, 1);
        copyMetadataToAidl(meta, out);
        free_camera_metadata(meta);
        return ScopedAStatus::ok();
    }

private:
    camera_module_t* mModule = nullptr;
    int mCameraId = 0;
    std::string mIdStr;
    std::weak_ptr<LibcameraDevice> mSelf;
    std::mutex mLock;
    std::weak_ptr<LibcameraDeviceSession> mActiveSession;
    std::shared_ptr<TorchController> mTorch;
};

void LibcameraDeviceSession::closeInternal() {
    std::lock_guard<std::mutex> l(mSessionLock);
    if (mClosed) return;
    mClosed = true;

    if (mDev3) {
        mDev3->common.close(&mDev3->common);
        mDev3 = nullptr;
    }
    {
        std::lock_guard<std::mutex> bl(mBufferLock);
        mPtrToBufferKey.clear();
        mBufferCache.clear();
    }
    mStreamPtrToId.clear();
    mStreams.clear();
    if (mParent) {
        mParent->onSessionClosed(this);
    }
}

ScopedAStatus LibcameraDeviceSession::close() {
    closeInternal();
    return ScopedAStatus::ok();
}

ScopedAStatus LibcameraDeviceSession::constructDefaultRequestSettings(RequestTemplate type,
                                                                      CameraMetadata* out) {
    std::lock_guard<std::mutex> l(mSessionLock);
    if (mClosed || !mDev3) return statusError(Status::INTERNAL_ERROR);
    const camera_metadata_t* raw =
            mDev3->ops->construct_default_request_settings(mDev3, static_cast<int>(type));
    if (!raw) return statusError(Status::ILLEGAL_ARGUMENT);
    copyMetadataToAidl(raw, out);
    return ScopedAStatus::ok();
}

ScopedAStatus LibcameraDeviceSession::flush() {
    if (mClosed || !mDev3) return statusError(Status::INTERNAL_ERROR);
    int ret = mDev3->ops->flush(mDev3);
    return (ret == 0) ? ScopedAStatus::ok() : statusError(Status::INTERNAL_ERROR);
}

ScopedAStatus LibcameraDeviceSession::configureStreams(const StreamConfiguration& cfg,
                                                       std::vector<HalStream>* out) {
    std::lock_guard<std::mutex> l(mSessionLock);
    if (mClosed || !mDev3) return statusError(Status::INTERNAL_ERROR);
    if (cfg.streams.empty()) return statusError(Status::ILLEGAL_ARGUMENT);

    std::set<int32_t> activeIds;
    std::vector<camera3_stream_t*> streamPtrs;
    streamPtrs.reserve(cfg.streams.size());

    for (const Stream& s : cfg.streams) {
        if (s.streamType == StreamType::INPUT || s.width <= 0 || s.height <= 0) {
            return statusError(Status::ILLEGAL_ARGUMENT);
        }
        activeIds.insert(s.id);
        auto& slot = mStreams[s.id];
        if (!slot) {
            slot = std::make_unique<camera3_stream_t>();
            std::memset(slot.get(), 0, sizeof(camera3_stream_t));
        }
        slot->stream_type = CAMERA3_STREAM_OUTPUT;
        slot->width = static_cast<uint32_t>(s.width);
        slot->height = static_cast<uint32_t>(s.height);
        slot->format = static_cast<int>(s.format);
        slot->usage = static_cast<uint32_t>(s.usage) |
                      GRALLOC_USAGE_SW_WRITE_OFTEN |
                      GRALLOC_USAGE_HW_CAMERA_WRITE;
        slot->data_space = static_cast<android_dataspace_t>(s.dataSpace);
        switch (s.rotation) {
            case StreamRotation::ROTATION_90:
                slot->rotation = CAMERA3_STREAM_ROTATION_90;
                break;
            case StreamRotation::ROTATION_180:
                slot->rotation = CAMERA3_STREAM_ROTATION_180;
                break;
            case StreamRotation::ROTATION_270:
                slot->rotation = CAMERA3_STREAM_ROTATION_270;
                break;
            case StreamRotation::ROTATION_0:
            default:
                slot->rotation = CAMERA3_STREAM_ROTATION_0;
                break;
        }
        mStreamPtrToId[slot.get()] = s.id;
        streamPtrs.push_back(slot.get());
    }

    for (auto it = mStreams.begin(); it != mStreams.end();) {
        if (activeIds.count(it->first) == 0) {
            int32_t deadId = it->first;
            mStreamPtrToId.erase(it->second.get());
            {
                std::lock_guard<std::mutex> bl(mBufferLock);
                for (auto bit = mBufferCache.begin(); bit != mBufferCache.end();) {
                    if (bit->first.first == deadId) {
                        mPtrToBufferKey.erase(&bit->second->handlePtr);
                        bit = mBufferCache.erase(bit);
                    } else {
                        ++bit;
                    }
                }
            }
            it = mStreams.erase(it);
        } else {
            ++it;
        }
    }

    camera3_stream_configuration_t c3cfg{};
    c3cfg.num_streams = static_cast<uint32_t>(streamPtrs.size());
    c3cfg.streams = streamPtrs.data();
    c3cfg.operation_mode = static_cast<uint32_t>(cfg.operationMode);
    if (!cfg.sessionParams.metadata.empty()) {
        c3cfg.session_parameters =
                reinterpret_cast<const camera_metadata_t*>(cfg.sessionParams.metadata.data());
    }

    int ret = mDev3->ops->configure_streams(mDev3, &c3cfg);
    if (ret != 0) {
        ALOGE("configure_streams failed: %d", ret);
        return statusError(Status::ILLEGAL_ARGUMENT);
    }

    out->clear();
    out->reserve(cfg.streams.size());
    for (const Stream& s : cfg.streams) {
        camera3_stream_t* c3s = mStreams[s.id].get();
        HalStream hs{};
        hs.id = s.id;
        hs.overrideFormat = static_cast<PixelFormat>(c3s->format);
        hs.producerUsage = static_cast<BufferUsage>(
                static_cast<uint64_t>(c3s->usage) |
                GRALLOC_USAGE_SW_WRITE_OFTEN |
                GRALLOC_USAGE_HW_CAMERA_WRITE);
        hs.consumerUsage = static_cast<BufferUsage>(0);
        hs.maxBuffers = std::max<int32_t>(static_cast<int32_t>(c3s->max_buffers), 4);
        hs.overrideDataSpace = static_cast<Dataspace>(c3s->data_space);
        hs.physicalCameraId = s.physicalCameraId;
        hs.supportOffline = false;
        out->push_back(std::move(hs));
    }
    return ScopedAStatus::ok();
}

ScopedAStatus LibcameraDeviceSession::processCaptureRequest(
        const std::vector<CaptureRequest>& requests,
        const std::vector<BufferCache>& cachesToRemove,
        int32_t* outCount) {
    *outCount = 0;
    std::lock_guard<std::mutex> l(mSessionLock);
    if (mClosed || !mDev3) return statusError(Status::INTERNAL_ERROR);

    {
        std::lock_guard<std::mutex> bl(mBufferLock);
        for (const BufferCache& bc : cachesToRemove) {
            auto key = std::make_pair(bc.streamId, bc.bufferId);
            auto it = mBufferCache.find(key);
            if (it != mBufferCache.end()) {
                mPtrToBufferKey.erase(&it->second->handlePtr);
                mBufferCache.erase(it);
            }
        }
    }

    for (const CaptureRequest& req : requests) {
        if (req.outputBuffers.empty()) {
            return statusError(Status::ILLEGAL_ARGUMENT);
        }

        std::vector<uint8_t> settingsBuf;
        const camera_metadata_t* settingsPtr = nullptr;
        if (req.fmqSettingsSize > 0) {
            settingsBuf.resize(static_cast<size_t>(req.fmqSettingsSize));
            if (!mReqQueue.read(reinterpret_cast<int8_t*>(settingsBuf.data()),
                                static_cast<size_t>(req.fmqSettingsSize))) {
                ALOGE("Failed to read request settings from FMQ");
                return statusError(Status::INTERNAL_ERROR);
            }
            settingsPtr = reinterpret_cast<const camera_metadata_t*>(settingsBuf.data());
        } else if (!req.settings.metadata.empty()) {
            settingsPtr = reinterpret_cast<const camera_metadata_t*>(req.settings.metadata.data());
        }

        std::vector<camera3_stream_buffer_t> outBufs;
        outBufs.reserve(req.outputBuffers.size());

        {
            std::lock_guard<std::mutex> bl(mBufferLock);
            for (const StreamBuffer& sb : req.outputBuffers) {
                auto sit = mStreams.find(sb.streamId);
                if (sit == mStreams.end()) {
                    return statusError(Status::ILLEGAL_ARGUMENT);
                }

                auto key = std::make_pair(sb.streamId, sb.bufferId);
                auto bit = mBufferCache.find(key);
                if (!sb.buffer.fds.empty() || !sb.buffer.ints.empty()) {
                    native_handle_t* cloned = cloneAidlNativeHandle(sb.buffer);
                    if (!cloned) {
                        return statusError(Status::ILLEGAL_ARGUMENT);
                    }
                    if (bit != mBufferCache.end()) {
                        mPtrToBufferKey.erase(&bit->second->handlePtr);
                        mBufferCache.erase(bit);
                    }
                    auto slot = std::make_unique<CachedBufferSlot>(
                            sb.streamId, sb.bufferId, cloned);
                    mPtrToBufferKey[&slot->handlePtr] = key;
                    bit = mBufferCache.emplace(key, std::move(slot)).first;
                } else if (bit == mBufferCache.end()) {
                    ALOGE("Buffer cache miss stream=%d bufferId=%lld",
                          sb.streamId, static_cast<long long>(sb.bufferId));
                    return statusError(Status::ILLEGAL_ARGUMENT);
                }

                camera3_stream_buffer_t c3b{};
                c3b.stream = sit->second.get();
                c3b.buffer = &bit->second->handlePtr;
                c3b.status = CAMERA3_BUFFER_STATUS_OK;
                c3b.acquire_fence = dupAidlFenceFd(sb.acquireFence);
                c3b.release_fence = -1;
                outBufs.push_back(c3b);
            }
        }

        camera3_capture_request_t c3req{};
        c3req.frame_number = static_cast<uint32_t>(req.frameNumber);
        c3req.settings = settingsPtr;
        c3req.input_buffer = nullptr;
        c3req.num_output_buffers = static_cast<uint32_t>(outBufs.size());
        c3req.output_buffers = outBufs.data();

        int ret = mDev3->ops->process_capture_request(mDev3, &c3req);
        if (ret != 0) {
            for (auto& b : outBufs) {
                if (b.acquire_fence >= 0) ::close(b.acquire_fence);
            }
            ALOGE("process_capture_request failed: %d", ret);
            return statusError(Status::INTERNAL_ERROR);
        }
        ++(*outCount);
    }

    return ScopedAStatus::ok();
}

void LibcameraDeviceSession::onProcessCaptureResult(const camera3_capture_result_t* result) {
    if (!result || !mCallback) return;

    CaptureResult cr{};
    cr.frameNumber = static_cast<int32_t>(result->frame_number);
    cr.partialResult = static_cast<int32_t>(result->partial_result);
    cr.inputBuffer.streamId = -1;
    cr.inputBuffer.bufferId = 0;

    std::lock_guard<std::mutex> cl(mCallbackLock);

    if (result->result) {
        size_t sz = get_camera_metadata_size(result->result);
        if (sz > 0) {
            if (mResQueue.write(reinterpret_cast<const int8_t*>(result->result), sz)) {
                cr.fmqResultSize = static_cast<int64_t>(sz);
            } else {
                copyMetadataToAidl(result->result, &cr.result);
                cr.fmqResultSize = 0;
            }
        }
    }

    cr.outputBuffers.reserve(result->num_output_buffers);
    {
        std::lock_guard<std::mutex> bl(mBufferLock);
        for (uint32_t i = 0; i < result->num_output_buffers; ++i) {
            const camera3_stream_buffer_t& src = result->output_buffers[i];
            StreamBuffer dst{};
            auto sit = mStreamPtrToId.find(src.stream);
            dst.streamId = (sit != mStreamPtrToId.end()) ? sit->second : -1;
            auto kit = mPtrToBufferKey.find(src.buffer);
            dst.bufferId = (kit != mPtrToBufferKey.end()) ? kit->second.second : 0;
            dst.status = (src.status == CAMERA3_BUFFER_STATUS_OK)
                                 ? BufferStatus::OK
                                 : BufferStatus::ERROR;
            if (src.release_fence >= 0) {
                dst.releaseFence.fds.emplace_back(src.release_fence);
            }
            cr.outputBuffers.push_back(std::move(dst));
        }
    }

    std::vector<CaptureResult> results;
    results.push_back(std::move(cr));
    mCallback->processCaptureResult(results);
}

void LibcameraDeviceSession::onNotify(const camera3_notify_msg_t* msg) {
    if (!msg || !mCallback) return;

    NotifyMsg aidlMsg{};
    if (msg->type == CAMERA3_MSG_SHUTTER) {
        ShutterMsg sm{};
        sm.frameNumber = static_cast<int32_t>(msg->message.shutter.frame_number);
        sm.timestamp = static_cast<int64_t>(msg->message.shutter.timestamp);
        sm.readoutTimestamp = sm.timestamp;
        aidlMsg.set<NotifyMsg::Tag::shutter>(sm);
    } else if (msg->type == CAMERA3_MSG_ERROR) {
        ErrorMsg em{};
        em.frameNumber = static_cast<int32_t>(msg->message.error.frame_number);
        em.errorStreamId = -1;
        if (msg->message.error.error_stream) {
            auto sit = mStreamPtrToId.find(msg->message.error.error_stream);
            if (sit != mStreamPtrToId.end()) em.errorStreamId = sit->second;
        }
        switch (msg->message.error.error_code) {
            case CAMERA3_MSG_ERROR_DEVICE:
                em.errorCode = ErrorCode::ERROR_DEVICE;
                break;
            case CAMERA3_MSG_ERROR_REQUEST:
                em.errorCode = ErrorCode::ERROR_REQUEST;
                break;
            case CAMERA3_MSG_ERROR_RESULT:
                em.errorCode = ErrorCode::ERROR_RESULT;
                break;
            case CAMERA3_MSG_ERROR_BUFFER:
            default:
                em.errorCode = ErrorCode::ERROR_BUFFER;
                break;
        }
        aidlMsg.set<NotifyMsg::Tag::error>(em);
    } else {
        return;
    }

    std::vector<NotifyMsg> msgs;
    msgs.push_back(std::move(aidlMsg));
    mCallback->notify(msgs);
}

class LibcameraProvider : public BnCameraProvider, private camera_module_callbacks_t {
public:
    explicit LibcameraProvider(camera_module_t* module) : mModule(module) {
        camera_module_callbacks_t::camera_device_status_change =
                &LibcameraProvider::sCameraDeviceStatusChange;
        camera_module_callbacks_t::torch_mode_status_change =
                &LibcameraProvider::sTorchModeStatusChange;

        if (mModule->init) {
            int ret = mModule->init();
            ALOGI("camera_module_t->init() returned %d", ret);
        }
        int count = mModule->get_number_of_cameras();
        ALOGI("libcamera reported %d internal camera(s)", count);
        mTorch = std::make_shared<TorchController>();
        for (int i = 0; i < count; ++i) {
            camera_info info{};
            if (mModule->get_camera_info(i, &info) == 0 && info.facing == CAMERA_FACING_BACK) {
                mTorch->registerBackCamera(i);
            }
            auto dev = ndk::SharedRefBase::make<LibcameraDevice>(mModule, i, mTorch);
            dev->setSelf(dev);
            mDevices[i] = dev;
        }
        if (mModule->set_callbacks) {
            mModule->set_callbacks(static_cast<camera_module_callbacks_t*>(this));
        }
    }

    ScopedAStatus setCallback(const std::shared_ptr<ICameraProviderCallback>& callback) override {
        if (!callback) return statusError(Status::ILLEGAL_ARGUMENT);
        {
            std::lock_guard<std::mutex> l(mCbLock);
            mCallback = callback;
        }
        if (mTorch) {
            mTorch->setProviderCallback(callback);
        }
        return ScopedAStatus::ok();
    }

    ScopedAStatus getVendorTags(std::vector<VendorTagSection>* out) override {
        out->clear();
        return ScopedAStatus::ok();
    }

    ScopedAStatus getCameraIdList(std::vector<std::string>* out) override {
        out->clear();
        for (const auto& [id, unused] : mDevices) {
            out->push_back(std::string(kDevicePrefix) + std::to_string(id));
        }
        return ScopedAStatus::ok();
    }

    ScopedAStatus getCameraDeviceInterface(const std::string& name,
                                           std::shared_ptr<ICameraDevice>* out) override {
        constexpr size_t prefixLen = sizeof(kDevicePrefix) - 1;
        if (name.size() <= prefixLen || name.compare(0, prefixLen, kDevicePrefix) != 0) {
            return statusError(Status::ILLEGAL_ARGUMENT);
        }
        int id = -1;
        auto res = std::from_chars(name.data() + prefixLen, name.data() + name.size(), id);
        if (res.ec != std::errc() || res.ptr != name.data() + name.size()) {
            return statusError(Status::ILLEGAL_ARGUMENT);
        }
        auto it = mDevices.find(id);
        if (it == mDevices.end()) {
            return statusError(Status::ILLEGAL_ARGUMENT);
        }
        *out = it->second;
        return ScopedAStatus::ok();
    }

    ScopedAStatus notifyDeviceStateChange(int64_t) override {
        return ScopedAStatus::ok();
    }

    ScopedAStatus getConcurrentCameraIds(
            std::vector<ConcurrentCameraIdCombination>* out) override {
        out->clear();
        return ScopedAStatus::ok();
    }

    ScopedAStatus isConcurrentStreamCombinationSupported(
            const std::vector<CameraIdAndStreamCombination>&, bool* out) override {
        *out = false;
        return ScopedAStatus::ok();
    }

private:
    static void sCameraDeviceStatusChange(const camera_module_callbacks_t* cbs,
                                          int cameraId,
                                          int newStatus) {
        auto* self = const_cast<LibcameraProvider*>(static_cast<const LibcameraProvider*>(cbs));
        std::shared_ptr<ICameraProviderCallback> cb;
        {
            std::lock_guard<std::mutex> l(self->mCbLock);
            cb = self->mCallback;
        }
        if (!cb) return;
        CameraDeviceStatus st = CameraDeviceStatus::NOT_PRESENT;
        if (newStatus == CAMERA_DEVICE_STATUS_PRESENT) st = CameraDeviceStatus::PRESENT;
        else if (newStatus == CAMERA_DEVICE_STATUS_ENUMERATING) st = CameraDeviceStatus::ENUMERATING;
        cb->cameraDeviceStatusChange(std::string(kDevicePrefix) + std::to_string(cameraId), st);
    }

    static void sTorchModeStatusChange(const camera_module_callbacks_t*, const char*, int) {}

    camera_module_t* mModule = nullptr;
    std::map<int, std::shared_ptr<LibcameraDevice>> mDevices;
    std::mutex mCbLock;
    std::shared_ptr<ICameraProviderCallback> mCallback;
    std::shared_ptr<TorchController> mTorch;
};

int countV4lSubdevs() {
    DIR* d = ::opendir("/dev");
    if (!d) return 0;
    int count = 0;
    while (struct dirent* ent = ::readdir(d)) {
        if (std::strncmp(ent->d_name, "v4l-subdev", 10) == 0) {
            ++count;
        }
    }
    ::closedir(d);
    return count;
}

void waitForCamssReady() {
    for (int i = 0; i < 75; ++i) {
        if (::access("/dev/media0", R_OK | W_OK) == 0 && countV4lSubdevs() >= 10) {
            ALOGI("CAMSS media graph ready (%d v4l-subdev nodes)", countV4lSubdevs());
            return;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
    ALOGW("Proceeding with CAMSS init (%d v4l-subdev nodes found)", countV4lSubdevs());
}

}  // namespace

int main() {
    ABinderProcess_setThreadPoolMaxThreadCount(6);
    ABinderProcess_startThreadPool();

    waitForCamssReady();

    const hw_module_t* rawModule = nullptr;
    int ret = hw_get_module_by_class(CAMERA_HARDWARE_MODULE_ID, "libcamera", &rawModule);
    if (ret != 0 || !rawModule) {
        ret = hw_get_module(CAMERA_HARDWARE_MODULE_ID, &rawModule);
    }
    if (ret != 0 || !rawModule) {
        void* handle = ::dlopen("/vendor/lib64/hw/camera.libcamera.so", RTLD_NOW);
        if (handle) {
            rawModule = reinterpret_cast<const hw_module_t*>(
                    ::dlsym(handle, HAL_MODULE_INFO_SYM_AS_STR));
            if (rawModule) {
                ret = 0;
            }
        } else {
            ALOGE("dlopen camera.libcamera.so failed: %s", ::dlerror());
        }
    }
    if (ret != 0 || !rawModule) {
        ALOGE("Failed to load camera.libcamera module: %d", ret);
        return EXIT_FAILURE;
    }

    auto* camModule = reinterpret_cast<camera_module_t*>(const_cast<hw_module_t*>(rawModule));
    auto provider = ndk::SharedRefBase::make<LibcameraProvider>(camModule);

    const std::string instance = std::string(LibcameraProvider::descriptor) + "/internal/0";
    binder_status_t status = AServiceManager_addService(provider->asBinder().get(),
                                                        instance.c_str());
    if (status != STATUS_OK) {
        ALOGE("Failed to register %s: %d", instance.c_str(), status);
        return EXIT_FAILURE;
    }

    ALOGI("Registered %s successfully", instance.c_str());
    ABinderProcess_joinThreadPool();
    return EXIT_FAILURE;
}
