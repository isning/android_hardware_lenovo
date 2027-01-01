//
// SPDX-FileCopyrightText: 2026 The LineageOS Project
// SPDX-License-Identifier: Apache-2.0
//

#define LOG_TAG "vendor.lineage.livedisplay-service.lenovo"

#include <algorithm>
#include <cstdio>
#include <string>
#include <vector>

#include <aidl/vendor/lineage/livedisplay/BnDisplayColorCalibration.h>
#include <aidl/vendor/lineage/livedisplay/BnReadingEnhancement.h>
#include <android-base/logging.h>
#include <android-base/properties.h>
#include <android/binder_manager.h>
#include <android/binder_process.h>

namespace {

using aidl::vendor::lineage::livedisplay::BnDisplayColorCalibration;
using aidl::vendor::lineage::livedisplay::BnReadingEnhancement;

constexpr const char* kPropRgb = "persist.vendor.livedisplay.rgb";
constexpr const char* kPropReading = "persist.vendor.livedisplay.reading";

constexpr int32_t kMinRgb = 3276;
constexpr int32_t kMaxRgb = 32768;

class DisplayColorCalibration final : public BnDisplayColorCalibration {
  public:
    ndk::ScopedAStatus getMaxValue(int32_t* out) override {
        *out = kMaxRgb;
        return ndk::ScopedAStatus::ok();
    }

    ndk::ScopedAStatus getMinValue(int32_t* out) override {
        *out = kMinRgb;
        return ndk::ScopedAStatus::ok();
    }

    ndk::ScopedAStatus getCalibration(std::vector<int32_t>* out) override {
        std::string raw = android::base::GetProperty(kPropRgb, "32768 32768 32768");
        int r = kMaxRgb, g = kMaxRgb, b = kMaxRgb;
        std::sscanf(raw.c_str(), "%d %d %d", &r, &g, &b);
        *out = {
            std::clamp(r, kMinRgb, kMaxRgb),
            std::clamp(g, kMinRgb, kMaxRgb),
            std::clamp(b, kMinRgb, kMaxRgb),
        };
        return ndk::ScopedAStatus::ok();
    }

    ndk::ScopedAStatus setCalibration(const std::vector<int32_t>& rgb) override {
        if (rgb.size() < 3) {
            return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_ARGUMENT);
        }
        int r = std::clamp(rgb[0], kMinRgb, kMaxRgb);
        int g = std::clamp(rgb[1], kMinRgb, kMaxRgb);
        int b = std::clamp(rgb[2], kMinRgb, kMaxRgb);
        char buf[64];
        std::snprintf(buf, sizeof(buf), "%d %d %d", r, g, b);
        android::base::SetProperty(kPropRgb, buf);
        return ndk::ScopedAStatus::ok();
    }
};

class ReadingEnhancement final : public BnReadingEnhancement {
  public:
    ndk::ScopedAStatus getEnabled(bool* out) override {
        *out = android::base::GetBoolProperty(kPropReading, false);
        return ndk::ScopedAStatus::ok();
    }

    ndk::ScopedAStatus setEnabled(bool enabled) override {
        android::base::SetProperty(kPropReading, enabled ? "1" : "0");
        return ndk::ScopedAStatus::ok();
    }
};

}  // namespace

int main() {
    ABinderProcess_setThreadPoolMaxThreadCount(0);

    auto dcc = ndk::SharedRefBase::make<DisplayColorCalibration>();
    auto re = ndk::SharedRefBase::make<ReadingEnhancement>();

    CHECK_EQ(AServiceManager_addService(
                     dcc->asBinder().get(),
                     (std::string(DisplayColorCalibration::descriptor) + "/default").c_str()),
             STATUS_OK);
    CHECK_EQ(AServiceManager_addService(
                     re->asBinder().get(),
                     (std::string(ReadingEnhancement::descriptor) + "/default").c_str()),
             STATUS_OK);

    LOG(INFO) << "LiveDisplay HAL service started (DCC, ReadingEnhancement).";
    ABinderProcess_joinThreadPool();
    return EXIT_FAILURE;
}
