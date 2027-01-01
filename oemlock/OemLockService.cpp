//
// SPDX-FileCopyrightText: 2026 The LineageOS Project
// SPDX-License-Identifier: Apache-2.0
//

#define LOG_TAG "android.hardware.oemlock-service.lenovo"

#include <mutex>
#include <string>
#include <vector>

#include <aidl/android/hardware/oemlock/BnOemLock.h>
#include <aidl/android/hardware/oemlock/OemLockSecureStatus.h>
#include <android-base/logging.h>
#include <android-base/properties.h>
#include <android/binder_manager.h>
#include <android/binder_process.h>

namespace {

using aidl::android::hardware::oemlock::BnOemLock;
using aidl::android::hardware::oemlock::OemLockSecureStatus;

constexpr const char* kPropDeviceAllowed = "persist.vendor.oem_unlock_allowed";

class LenovoOemLock final : public BnOemLock {
  public:
    LenovoOemLock() {
        std::string existing = android::base::GetProperty(kPropDeviceAllowed, "");
        if (!existing.empty()) {
            allowed_by_device_ = (existing == "1" || existing == "true");
        } else {
            bool unlocked = (android::base::GetProperty("ro.boot.flash.locked", "1") == "0") ||
                            (android::base::GetProperty("ro.boot.verifiedbootstate", "") == "orange");
            allowed_by_device_ = unlocked;
        }
    }

    ndk::ScopedAStatus getName(std::string* out_name) override {
        *out_name = "lenovo-j716f-oemlock";
        return ndk::ScopedAStatus::ok();
    }

    ndk::ScopedAStatus isOemUnlockAllowedByCarrier(bool* out_allowed) override {
        std::lock_guard<std::mutex> lk(mutex_);
        *out_allowed = allowed_by_carrier_;
        return ndk::ScopedAStatus::ok();
    }

    ndk::ScopedAStatus isOemUnlockAllowedByDevice(bool* out_allowed) override {
        std::lock_guard<std::mutex> lk(mutex_);
        *out_allowed = allowed_by_device_;
        return ndk::ScopedAStatus::ok();
    }

    ndk::ScopedAStatus setOemUnlockAllowedByCarrier(bool in_allowed,
                                                    const std::vector<uint8_t>&,
                                                    OemLockSecureStatus* out_status) override {
        std::lock_guard<std::mutex> lk(mutex_);
        allowed_by_carrier_ = in_allowed;
        *out_status = OemLockSecureStatus::OK;
        return ndk::ScopedAStatus::ok();
    }

    ndk::ScopedAStatus setOemUnlockAllowedByDevice(bool in_allowed) override {
        std::lock_guard<std::mutex> lk(mutex_);
        allowed_by_device_ = in_allowed;
        android::base::SetProperty(kPropDeviceAllowed, in_allowed ? "1" : "0");
        return ndk::ScopedAStatus::ok();
    }

  private:
    std::mutex mutex_;
    bool allowed_by_carrier_ = true;
    bool allowed_by_device_ = false;
};

}  // namespace

int main() {
    ABinderProcess_setThreadPoolMaxThreadCount(0);
    auto svc = ndk::SharedRefBase::make<LenovoOemLock>();
    const std::string instance = std::string(LenovoOemLock::descriptor) + "/default";
    CHECK_EQ(AServiceManager_addService(svc->asBinder().get(), instance.c_str()), STATUS_OK);
    LOG(INFO) << "Lenovo IOemLock AIDL service started.";
    ABinderProcess_joinThreadPool();
    return EXIT_FAILURE;
}
