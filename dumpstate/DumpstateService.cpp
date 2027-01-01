//
// SPDX-FileCopyrightText: 2026 The LineageOS Project
// SPDX-License-Identifier: Apache-2.0
//

#define LOG_TAG "android.hardware.dumpstate-service.lenovo"

#include <dirent.h>
#include <cstdio>
#include <string>
#include <vector>

#include <aidl/android/hardware/dumpstate/BnDumpstateDevice.h>
#include <aidl/android/hardware/dumpstate/IDumpstateDevice.h>
#include <android-base/file.h>
#include <android-base/logging.h>
#include <android-base/properties.h>
#include <android-base/strings.h>
#include <android/binder_manager.h>
#include <android/binder_process.h>

namespace {

using aidl::android::hardware::dumpstate::BnDumpstateDevice;
using aidl::android::hardware::dumpstate::IDumpstateDevice;

constexpr const char* kVerboseProp = "persist.vendor.dumpstate.verbose";

void DumpFile(int fd, const char* title, const std::string& path) {
    std::string content;
    dprintf(fd, "--- %s (%s) ---\n", title, path.c_str());
    if (android::base::ReadFileToString(path, &content)) {
        dprintf(fd, "%s\n", android::base::Trim(content).c_str());
    } else {
        dprintf(fd, "<unavailable>\n");
    }
}

void DumpDirFiles(int fd, const char* section, const char* dir_path) {
    dprintf(fd, "\n=== %s (%s) ===\n", section, dir_path);
    DIR* d = ::opendir(dir_path);
    if (!d) {
        dprintf(fd, "<directory unavailable>\n");
        return;
    }
    while (struct dirent* ent = ::readdir(d)) {
        if (ent->d_name[0] == '.') continue;
        std::string full = std::string(dir_path) + "/" + ent->d_name;
        std::string val;
        if (android::base::ReadFileToString(full, &val)) {
            dprintf(fd, "%s: %s\n", ent->d_name, android::base::Trim(val).c_str());
        }
    }
    ::closedir(d);
}

class LenovoDumpstate final : public BnDumpstateDevice {
  public:
    ndk::ScopedAStatus dumpstateBoard(const std::vector<ndk::ScopedFileDescriptor>& in_fds,
                                      DumpstateMode in_mode,
                                      int64_t /*in_timeoutMillis*/) override {
        if (in_fds.empty() || in_fds[0].get() < 0) {
            return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_ARGUMENT);
        }
        if (in_mode == DumpstateMode::WEAR || in_mode == DumpstateMode::PROTO) {
            return ndk::ScopedAStatus::fromServiceSpecificError(ERROR_UNSUPPORTED_MODE);
        }
        int fd = in_fds[0].get();
        bool verbose = android::base::GetBoolProperty(kVerboseProp, false);
        dprintf(fd, "=== Lenovo TB-J716F (SM8250) Board Dumpstate (mode=%d, verbose=%d) ===\n",
                static_cast<int>(in_mode), verbose ? 1 : 0);

        if (in_mode == DumpstateMode::WIFI || in_mode == DumpstateMode::CONNECTIVITY) {
            DumpDirFiles(fd, "Wi-Fi wlan0 netdev", "/sys/class/net/wlan0/statistics");
            return ndk::ScopedAStatus::ok();
        }

        DumpDirFiles(fd, "USB Type-C port0", "/sys/class/typec/port0");
        DumpFile(fd, "Battery uevent", "/sys/class/power_supply/bq27541-0/uevent");
        DumpFile(fd, "PM8150B Charger uevent", "/sys/class/power_supply/pm8150b-charger/uevent");
        DumpFile(fd, "SMB1390 Charger uevent", "/sys/class/power_supply/smb1390-charger/uevent");
        DumpDirFiles(fd, "UFS Health Descriptor",
                     "/sys/devices/platform/soc@0/1d84000.ufshc/health_descriptor");
        DumpDirFiles(fd, "System Suspend Stats", "/sys/power/suspend_stats");
        DumpFile(fd, "AMOLED Backlight Brightness",
                 "/sys/class/backlight/ae94000.dsi.0/brightness");
        DumpFile(fd, "GPU Devfreq Cur Freq", "/sys/class/devfreq/3d00000.gpu/cur_freq");
        DumpFile(fd, "UFS Devfreq Cur Freq", "/sys/class/devfreq/1d84000.ufshc/cur_freq");
        DumpDirFiles(fd, "Wi-Fi wlan0 statistics", "/sys/class/net/wlan0/statistics");
        return ndk::ScopedAStatus::ok();
    }

    ndk::ScopedAStatus getVerboseLoggingEnabled(bool* out) override {
        *out = android::base::GetBoolProperty(kVerboseProp, false);
        return ndk::ScopedAStatus::ok();
    }

    ndk::ScopedAStatus setVerboseLoggingEnabled(bool in_enable) override {
        android::base::SetProperty(kVerboseProp, in_enable ? "true" : "false");
        return ndk::ScopedAStatus::ok();
    }
};

}  // namespace

int main() {
    ABinderProcess_setThreadPoolMaxThreadCount(0);
    auto svc = ndk::SharedRefBase::make<LenovoDumpstate>();
    const std::string instance = std::string(LenovoDumpstate::descriptor) + "/default";
    CHECK_EQ(AServiceManager_addService(svc->asBinder().get(), instance.c_str()), STATUS_OK);
    LOG(INFO) << "Lenovo IDumpstateDevice AIDL service started.";
    ABinderProcess_joinThreadPool();
    return EXIT_FAILURE;
}
