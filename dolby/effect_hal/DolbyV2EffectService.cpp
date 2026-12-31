/*
 * SPDX-FileCopyrightText: 2026 The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#define LOG_TAG "DolbyV2EffectService"

#include <dlfcn.h>
#include <sched.h>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <aidl/android/hardware/audio/effect/BnFactory.h>
#include <aidl/android/media/audio/common/AudioStreamType.h>
#include <aidl/android/media/audio/common/AudioUuid.h>
#include <android-base/logging.h>
#include <android/binder_ibinder_platform.h>
#include <android/binder_manager.h>
#include <android/binder_process.h>
#include <system/thread_defs.h>

namespace {

using ::aidl::android::hardware::audio::effect::BnFactory;
using ::aidl::android::hardware::audio::effect::Descriptor;
using ::aidl::android::hardware::audio::effect::IEffect;
using ::aidl::android::hardware::audio::effect::Processing;
using ::aidl::android::media::audio::common::AudioStreamType;
using ::aidl::android::media::audio::common::AudioUuid;

using EffectCreateFn = binder_exception_t (*)(const AudioUuid*, std::shared_ptr<IEffect>*);
using EffectDestroyFn = binder_exception_t (*)(const std::shared_ptr<IEffect>&);
using EffectQueryFn = binder_exception_t (*)(const AudioUuid*, Descriptor*);

bool ParseUuid(const char* str, AudioUuid* out) {
    unsigned int tLow = 0, tMid = 0, tHi = 0, clkHi = 0, clkLo = 0;
    unsigned int n0 = 0, n1 = 0, n2 = 0, n3 = 0, n4 = 0, n5 = 0;
    if (std::sscanf(str, "%8x-%4x-%4x-%2x%2x-%2x%2x%2x%2x%2x%2x",
                    &tLow, &tMid, &tHi, &clkHi, &clkLo,
                    &n0, &n1, &n2, &n3, &n4, &n5) != 11) {
        return false;
    }
    out->timeLow = static_cast<int32_t>(tLow);
    out->timeMid = static_cast<int32_t>(tMid);
    out->timeHiAndVersion = static_cast<int32_t>(tHi);
    out->clockSeq = static_cast<int32_t>((clkHi << 8) | clkLo);
    out->node = {
        static_cast<uint8_t>(n0), static_cast<uint8_t>(n1), static_cast<uint8_t>(n2),
        static_cast<uint8_t>(n3), static_cast<uint8_t>(n4), static_cast<uint8_t>(n5),
    };
    return true;
}

struct DolbyPluginSpec {
    const char* name;
    const char* uuid_str;
    const char* so_path;
    std::optional<AudioStreamType> postproc_stream;
};

constexpr DolbyPluginSpec kSpecs[] = {
    {"dap", "9d4921da-8225-4f29-aefa-39537a04bcaa",
     "/vendor/lib64/soundfx/libswdapaidl.so", std::nullopt},
    {"gamedap", "3783c334-d3a0-4d13-874f-0032e5fb80e2",
     "/vendor/lib64/soundfx/libswgamedapaidl.so", std::nullopt},
    {"spatializer", "ccd4cf09-a79d-46c2-9aae-06a1698d6c8f",
     "/vendor/lib64/soundfx/libswspatializeraidl.so", std::nullopt},
    {"dlb_music_listener", "40f66c8b-5aa5-4345-8919-53ec431aaa98",
     "/vendor/lib64/soundfx/libdlbvolaidl.so", AudioStreamType::MUSIC},
    {"dlb_ring_listener", "21d14087-558a-4f21-94a9-5002dce64bce",
     "/vendor/lib64/soundfx/libdlbvolaidl.so", AudioStreamType::RING},
    {"dlb_alarm_listener", "6aff229c-30c6-4cc8-9957-dbfe5c1bd7f6",
     "/vendor/lib64/soundfx/libdlbvolaidl.so", AudioStreamType::ALARM},
    {"dlb_notification_listener", "1f0091e3-6ad8-40fe-9b09-5948f9a26e7e",
     "/vendor/lib64/soundfx/libdlbvolaidl.so", AudioStreamType::NOTIFICATION},
};

struct LoadedLib {
    void* handle = nullptr;
    EffectCreateFn create_fn = nullptr;
    EffectDestroyFn destroy_fn = nullptr;
    EffectQueryFn query_fn = nullptr;
};

struct EffectSlot {
    AudioUuid impl_uuid;
    Descriptor desc;
    std::shared_ptr<LoadedLib> lib;
    std::optional<AudioStreamType> postproc_stream;
};

class DolbyV2Factory final : public BnFactory {
  public:
    DolbyV2Factory() {
        std::map<std::string, std::shared_ptr<LoadedLib>> libs;
        for (const auto& spec : kSpecs) {
            AudioUuid uuid;
            if (!ParseUuid(spec.uuid_str, &uuid)) {
                continue;
            }
            auto& lib = libs[spec.so_path];
            if (!lib) {
                void* h = dlopen(spec.so_path, RTLD_NOW | RTLD_LOCAL);
                if (!h) {
                    LOG(ERROR) << "dlopen failed for " << spec.so_path << ": " << dlerror();
                    continue;
                }
                auto loaded = std::make_shared<LoadedLib>();
                loaded->handle = h;
                loaded->create_fn = reinterpret_cast<EffectCreateFn>(dlsym(h, "createEffect"));
                loaded->destroy_fn = reinterpret_cast<EffectDestroyFn>(dlsym(h, "destroyEffect"));
                loaded->query_fn = reinterpret_cast<EffectQueryFn>(dlsym(h, "queryEffect"));
                if (!loaded->create_fn || !loaded->destroy_fn || !loaded->query_fn) {
                    LOG(ERROR) << "missing AIDL effect symbols in " << spec.so_path;
                    dlclose(h);
                    continue;
                }
                lib = std::move(loaded);
            }
            Descriptor desc;
            if (lib->query_fn(&uuid, &desc) != EX_NONE) {
                LOG(WARNING) << "queryEffect rejected " << spec.name << " (" << spec.uuid_str << ")";
                continue;
            }
            LOG(INFO) << "Loaded Dolby V2 effect " << spec.name << " (" << spec.uuid_str << ")";
            slots_.push_back(EffectSlot{uuid, std::move(desc), lib, spec.postproc_stream});
        }
    }

    ndk::ScopedAStatus queryEffects(const std::optional<AudioUuid>& in_type,
                                    const std::optional<AudioUuid>& in_impl,
                                    const std::optional<AudioUuid>& in_proxy,
                                    std::vector<Descriptor>* out) override {
        if (!out) {
            return ndk::ScopedAStatus::fromExceptionCode(EX_NULL_POINTER);
        }
        std::lock_guard<std::mutex> lock(mutex_);
        for (const auto& slot : slots_) {
            const auto& id = slot.desc.common.id;
            if (in_type.has_value() && id.type != in_type.value()) continue;
            if (in_impl.has_value() && id.uuid != in_impl.value()) continue;
            if (in_proxy.has_value() &&
                (!id.proxy.has_value() || id.proxy.value() != in_proxy.value())) {
                continue;
            }
            out->push_back(slot.desc);
        }
        return ndk::ScopedAStatus::ok();
    }

    ndk::ScopedAStatus queryProcessing(const std::optional<Processing::Type>& in_type,
                                       std::vector<Processing>* out) override {
        if (!out) {
            return ndk::ScopedAStatus::fromExceptionCode(EX_NULL_POINTER);
        }
        std::lock_guard<std::mutex> lock(mutex_);
        for (const auto& slot : slots_) {
            if (!slot.postproc_stream.has_value()) continue;
            Processing::Type ptype =
                    Processing::Type::make<Processing::Type::streamType>(*slot.postproc_stream);
            if (in_type.has_value() && in_type.value() != ptype) continue;
            Processing proc;
            proc.type = ptype;
            proc.ids.push_back(slot.desc);
            out->push_back(std::move(proc));
        }
        return ndk::ScopedAStatus::ok();
    }

    ndk::ScopedAStatus createEffect(const AudioUuid& in_impl_uuid,
                                    std::shared_ptr<IEffect>* out) override {
        if (!out) {
            return ndk::ScopedAStatus::fromExceptionCode(EX_NULL_POINTER);
        }
        std::lock_guard<std::mutex> lock(mutex_);
        for (const auto& slot : slots_) {
            if (slot.impl_uuid == in_impl_uuid) {
                std::shared_ptr<IEffect> inst;
                binder_exception_t err = slot.lib->create_fn(&in_impl_uuid, &inst);
                if (err != EX_NONE || !inst) {
                    LOG(ERROR) << "createEffect failed err=" << err;
                    return ndk::ScopedAStatus::fromExceptionCode(
                            err != EX_NONE ? err : EX_TRANSACTION_FAILED);
                }
                ndk::SpAIBinder binder = inst->asBinder();
                AIBinder_setMinSchedulerPolicy(binder.get(), SCHED_NORMAL, ANDROID_PRIORITY_AUDIO);
                AIBinder_setInheritRt(binder.get(), true);
                live_.push_back(LiveInstance{slot.lib, inst, std::move(binder)});
                *out = std::move(inst);
                return ndk::ScopedAStatus::ok();
            }
        }
        return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_ARGUMENT);
    }

    ndk::ScopedAStatus destroyEffect(const std::shared_ptr<IEffect>& in_handle) override {
        if (!in_handle) {
            return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_ARGUMENT);
        }
        std::lock_guard<std::mutex> lock(mutex_);
        AIBinder* target = in_handle->asBinder().get();
        for (auto it = live_.begin(); it != live_.end(); ++it) {
            if (it->binder.get() == target) {
                binder_exception_t err = it->lib->destroy_fn(it->instance);
                live_.erase(it);
                return err == EX_NONE ? ndk::ScopedAStatus::ok()
                                      : ndk::ScopedAStatus::fromExceptionCode(err);
            }
        }
        return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_ARGUMENT);
    }

    size_t count() const { return slots_.size(); }

  private:
    struct LiveInstance {
        std::shared_ptr<LoadedLib> lib;
        std::shared_ptr<IEffect> instance;
        ndk::SpAIBinder binder;
    };

    std::mutex mutex_;
    std::vector<EffectSlot> slots_;
    std::vector<LiveInstance> live_;
};

}  // namespace

int main() {
    ABinderProcess_setThreadPoolMaxThreadCount(8);
    ABinderProcess_startThreadPool();

    auto factory = ndk::SharedRefBase::make<DolbyV2Factory>();
    constexpr const char* kServiceName = "vendor.dolby.audio.effect.IFactory/default";
    binder_status_t status = AServiceManager_addService(factory->asBinder().get(), kServiceName);
    if (status != STATUS_OK) {
        LOG(FATAL) << "Failed to register " << kServiceName << ": " << status;
        return EXIT_FAILURE;
    }
    LOG(INFO) << "Registered " << kServiceName << " with " << factory->count() << " Dolby effects";

    ABinderProcess_joinThreadPool();
    return EXIT_FAILURE;
}
