//
// SPDX-FileCopyrightText: 2026 The LineageOS Project
// SPDX-License-Identifier: Apache-2.0
//

#define LOG_TAG "android.hardware.power.stats-service.lenovo"

#include <dirent.h>
#include <time.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <mutex>
#include <set>
#include <string>
#include <vector>

#include <aidl/android/hardware/power/stats/BnPowerStats.h>
#include <android-base/file.h>
#include <android-base/logging.h>
#include <android-base/strings.h>
#include <android/binder_manager.h>
#include <android/binder_process.h>

namespace {

using aidl::android::hardware::power::stats::BnPowerStats;
using aidl::android::hardware::power::stats::Channel;
using aidl::android::hardware::power::stats::EnergyConsumer;
using aidl::android::hardware::power::stats::EnergyConsumerResult;
using aidl::android::hardware::power::stats::EnergyConsumerType;
using aidl::android::hardware::power::stats::EnergyMeasurement;
using aidl::android::hardware::power::stats::PowerEntity;
using aidl::android::hardware::power::stats::State;
using aidl::android::hardware::power::stats::StateResidency;
using aidl::android::hardware::power::stats::StateResidencyResult;

int64_t NowClockMs(clockid_t clk) {
    struct timespec ts{};
    if (::clock_gettime(clk, &ts) != 0) return 0;
    return static_cast<int64_t>(ts.tv_sec) * 1000LL + ts.tv_nsec / 1000000LL;
}

int64_t ReadInt64(const std::string& path, int64_t fallback = 0) {
    std::string raw;
    if (!android::base::ReadFileToString(path, &raw)) return fallback;
    raw = android::base::Trim(raw);
    if (raw.empty()) return fallback;
    char* end = nullptr;
    long long v = std::strtoll(raw.c_str(), &end, 10);
    return (end != raw.c_str()) ? static_cast<int64_t>(v) : fallback;
}

struct CpuClusterSpec {
    int32_t entity_id;
    const char* name;
    int cpu;
};

constexpr CpuClusterSpec kClusters[] = {
    {1, "CPUCluster0-Silver", 0},
    {2, "CPUCluster1-Gold", 4},
    {3, "CPUCluster2-Prime", 7},
};

class LenovoPowerStats final : public BnPowerStats {
  public:
    LenovoPowerStats() {
        last_sample_boottime_ms_ = NowClockMs(CLOCK_BOOTTIME);
        BuildEntities();
    }

    ndk::ScopedAStatus getPowerEntityInfo(std::vector<PowerEntity>* out) override {
        *out = entities_;
        return ndk::ScopedAStatus::ok();
    }

    ndk::ScopedAStatus getStateResidency(const std::vector<int32_t>& ids,
                                         std::vector<StateResidencyResult>* out) override {
        out->clear();
        std::set<int32_t> filter(ids.begin(), ids.end());
        if (!filter.empty()) {
            for (int32_t id : filter) {
                if (id < 0 || id >= static_cast<int32_t>(entities_.size())) {
                    return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_ARGUMENT);
                }
            }
        }

        const int64_t boot_ms = NowClockMs(CLOCK_BOOTTIME);
        const int64_t mono_ms = NowClockMs(CLOCK_MONOTONIC);
        const int64_t sleep_ms = std::max<int64_t>(0, boot_ms - mono_ms);

        for (const auto& entity : entities_) {
            if (!filter.empty() && filter.count(entity.id) == 0) continue;

            StateResidencyResult res{};
            res.id = entity.id;
            if (entity.id == 0) {
                int64_t ok_cnt = ReadInt64("/sys/power/suspend_stats/success", 0);
                StateResidency active{};
                active.id = 0;
                active.totalTimeInStateMs = mono_ms;
                active.totalStateEntryCount = ok_cnt + 1;
                active.lastEntryTimestampMs = boot_ms;

                StateResidency asleep{};
                asleep.id = 1;
                asleep.totalTimeInStateMs = sleep_ms;
                asleep.totalStateEntryCount = ok_cnt;
                asleep.lastEntryTimestampMs = (ok_cnt > 0) ? sleep_ms : 0;

                res.stateResidencyData = {active, asleep};
            } else {
                int cpu = kClusters[entity.id - 1].cpu;
                for (const auto& st : entity.states) {
                    std::string base = "/sys/devices/system/cpu/cpu" + std::to_string(cpu) +
                                       "/cpuidle/state" + std::to_string(st.id);
                    StateResidency sr{};
                    sr.id = st.id;
                    sr.totalTimeInStateMs = ReadInt64(base + "/time", 0) / 1000LL;
                    sr.totalStateEntryCount = ReadInt64(base + "/usage", 0);
                    sr.lastEntryTimestampMs = 0;
                    res.stateResidencyData.push_back(sr);
                }
            }
            out->push_back(std::move(res));
        }
        return ndk::ScopedAStatus::ok();
    }

    ndk::ScopedAStatus getEnergyConsumerInfo(std::vector<EnergyConsumer>* out) override {
        EnergyConsumer display{};
        display.id = 0;
        display.ordinal = 0;
        display.type = EnergyConsumerType::DISPLAY;
        display.name = "RM69380-AMOLED";

        EnergyConsumer soc{};
        soc.id = 1;
        soc.ordinal = 0;
        soc.type = EnergyConsumerType::OTHER;
        soc.name = "SM8250-System";

        *out = {display, soc};
        return ndk::ScopedAStatus::ok();
    }

    ndk::ScopedAStatus getEnergyConsumed(const std::vector<int32_t>& ids,
                                         std::vector<EnergyConsumerResult>* out) override {
        out->clear();
        for (int32_t id : ids) {
            if (id != 0 && id != 1) {
                return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_ARGUMENT);
            }
        }
        SampleEnergy();

        int64_t now_ms = NowClockMs(CLOCK_BOOTTIME);
        int64_t disp_uws = 0;
        int64_t total_uws = 0;
        {
            std::lock_guard<std::mutex> lk(energy_mutex_);
            disp_uws = display_energy_uws_;
            total_uws = total_energy_uws_;
        }

        auto want = [&](int32_t id) {
            return ids.empty() || std::find(ids.begin(), ids.end(), id) != ids.end();
        };
        if (want(0)) {
            EnergyConsumerResult r{};
            r.id = 0;
            r.timestampMs = now_ms;
            r.energyUWs = disp_uws;
            out->push_back(std::move(r));
        }
        if (want(1)) {
            EnergyConsumerResult r{};
            r.id = 1;
            r.timestampMs = now_ms;
            r.energyUWs = total_uws;
            out->push_back(std::move(r));
        }
        return ndk::ScopedAStatus::ok();
    }

    ndk::ScopedAStatus getEnergyMeterInfo(std::vector<Channel>* out) override {
        Channel batt{};
        batt.id = 0;
        batt.name = "BQ27541-Battery";
        batt.subsystem = "Battery";
        *out = {batt};
        return ndk::ScopedAStatus::ok();
    }

    ndk::ScopedAStatus readEnergyMeter(const std::vector<int32_t>& channelIds,
                                       std::vector<EnergyMeasurement>* out) override {
        out->clear();
        for (int32_t id : channelIds) {
            if (id != 0) {
                return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_ARGUMENT);
            }
        }
        SampleEnergy();
        int64_t now_ms = NowClockMs(CLOCK_BOOTTIME);
        EnergyMeasurement m{};
        m.id = 0;
        m.timestampMs = now_ms;
        m.durationMs = now_ms;
        {
            std::lock_guard<std::mutex> lk(energy_mutex_);
            m.energyUWs = total_energy_uws_;
        }
        out->push_back(m);
        return ndk::ScopedAStatus::ok();
    }

  private:
    void BuildEntities() {
        PowerEntity sys{};
        sys.id = 0;
        sys.name = "SystemSuspend";
        State s0{}; s0.id = 0; s0.name = "Active";
        State s1{}; s1.id = 1; s1.name = "Suspend";
        sys.states = {s0, s1};
        entities_.push_back(std::move(sys));

        for (const auto& cl : kClusters) {
            PowerEntity pe{};
            pe.id = cl.entity_id;
            pe.name = cl.name;
            for (int st = 0; st < 8; ++st) {
                std::string name_path = "/sys/devices/system/cpu/cpu" + std::to_string(cl.cpu) +
                                        "/cpuidle/state" + std::to_string(st) + "/name";
                std::string st_name;
                if (!android::base::ReadFileToString(name_path, &st_name)) break;
                State s{};
                s.id = st;
                s.name = android::base::Trim(st_name);
                pe.states.push_back(std::move(s));
            }
            if (pe.states.empty()) {
                State idle{}; idle.id = 0; idle.name = "WFI";
                pe.states.push_back(idle);
            }
            entities_.push_back(std::move(pe));
        }
    }

    void SampleEnergy() {
        std::lock_guard<std::mutex> lk(energy_mutex_);
        int64_t now_ms = NowClockMs(CLOCK_BOOTTIME);
        int64_t dt_ms = std::max<int64_t>(0, now_ms - last_sample_boottime_ms_);
        last_sample_boottime_ms_ = now_ms;
        if (dt_ms == 0) return;

        int64_t v_uv = ReadInt64("/sys/class/power_supply/bq27541-0/voltage_now", 3850000);
        int64_t i_ua = std::abs(ReadInt64("/sys/class/power_supply/bq27541-0/current_now", 250000));
        // Power (uW) = (v_uv * i_ua) / 1e6; Energy (uWs) = Power (uW) * dt_ms / 1000
        int64_t p_uw = (v_uv / 1000LL) * (i_ua / 1000LL);
        total_energy_uws_ += (p_uw * dt_ms) / 1000LL;

        int64_t bl = ReadInt64("/sys/class/backlight/ae94000.dsi.0/brightness", 0);
        int64_t bl_power = ReadInt64("/sys/class/backlight/ae94000.dsi.0/bl_power", 0);
        if (bl > 0 && bl_power == 0) {
            // 11.5" RM69380 AMOLED panel power model: 450 mW base + up to 3150 mW at peak HBM
            int64_t disp_uw = 450000LL + (3150000LL * std::min<int64_t>(bl, 4095)) / 4095LL;
            display_energy_uws_ += (disp_uw * dt_ms) / 1000LL;
        }
    }

    std::vector<PowerEntity> entities_;
    std::mutex energy_mutex_;
    int64_t last_sample_boottime_ms_ = 0;
    int64_t total_energy_uws_ = 0;
    int64_t display_energy_uws_ = 0;
};

}  // namespace

int main() {
    ABinderProcess_setThreadPoolMaxThreadCount(0);
    auto svc = ndk::SharedRefBase::make<LenovoPowerStats>();
    const std::string instance = std::string(LenovoPowerStats::descriptor) + "/default";
    CHECK_EQ(AServiceManager_addService(svc->asBinder().get(), instance.c_str()), STATUS_OK);
    LOG(INFO) << "Lenovo IPowerStats V2 AIDL service started.";
    ABinderProcess_joinThreadPool();
    return EXIT_FAILURE;
}
