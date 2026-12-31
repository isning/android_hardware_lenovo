/*
 * SPDX-FileCopyrightText: 2026 The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#define LOG_TAG "FederatedEffectService"

#include <dlfcn.h>
#include <sched.h>
#include <unistd.h>

#include <algorithm>
#include <cstdlib>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <aidl/android/hardware/audio/effect/BnFactory.h>
#include <android-base/logging.h>
#include <android/binder_ibinder_platform.h>
#include <android/binder_manager.h>
#include <android/binder_process.h>
#include <system/audio_config.h>
#include <system/thread_defs.h>

#include "effect-impl/EffectTypes.h"
#include "effectFactory-impl/EffectConfig.h"

namespace {

using ::aidl::android::hardware::audio::effect::BnFactory;
using ::aidl::android::hardware::audio::effect::Descriptor;
using ::aidl::android::hardware::audio::effect::EffectConfig;
using ::aidl::android::hardware::audio::effect::IEffect;
using ::aidl::android::hardware::audio::effect::IFactory;
using ::aidl::android::hardware::audio::effect::Processing;
using ::aidl::android::media::audio::common::AudioUuid;

constexpr const char* kDolbyV2ServiceName = "vendor.dolby.audio.effect.IFactory/default";

std::string ResolveConfigPath() {
    for (const char* name : {"audio_effects_config.xml", "audio_effects.xml"}) {
        std::string path = ::android::audio_find_readable_configuration_file(name);
        if (!path.empty()) {
            LOG(INFO) << "Using effect config: " << path;
            return path;
        }
    }
    return "/vendor/etc/audio_effects_config.xml";
}

std::string FindSoundfxPath(const std::string& filename) {
    if (!filename.empty() && filename[0] == '/') {
        return access(filename.c_str(), R_OK) == 0 ? filename : "";
    }
    for (const char* dir : {"/odm/lib64/soundfx/", "/vendor/lib64/soundfx/", "/system/lib64/soundfx/"}) {
        std::string candidate = std::string(dir) + filename;
        if (access(candidate.c_str(), R_OK) == 0) {
            return candidate;
        }
    }
    return "";
}

struct LoadedV4Lib {
    void* handle = nullptr;
    EffectCreateFunctor create_fn = nullptr;
    EffectDestroyFunctor destroy_fn = nullptr;
    EffectQueryFunctor query_fn = nullptr;
};

struct LocalEffectSlot {
    AudioUuid impl_uuid;
    std::optional<AudioUuid> proxy_uuid;
    Descriptor desc;
    std::shared_ptr<LoadedV4Lib> lib;
};

class FederatedFactory final : public BnFactory {
  public:
    explicit FederatedFactory(const std::string& config_path) : config_(config_path) {
        const auto lib_map = config_.getLibraryMap();
        std::map<std::string, std::shared_ptr<LoadedV4Lib>> handles;

        for (const auto& [effect_name, effect_libs] : config_.getEffectsMap()) {
            std::optional<AudioUuid> proxy_uuid;
            if (effect_libs.proxyLibrary.has_value()) {
                proxy_uuid = effect_libs.proxyLibrary->uuid;
            }
            for (const auto& lib_entry : effect_libs.libraries) {
                auto it = lib_map.find(lib_entry.name);
                if (it == lib_map.end()) {
                    continue;
                }
                std::string full_path = FindSoundfxPath(it->second);
                if (full_path.empty()) {
                    LOG(WARNING) << "Skipping missing V4 effect lib " << it->second;
                    continue;
                }
                auto& loaded = handles[full_path];
                if (!loaded) {
                    void* h = dlopen(full_path.c_str(), RTLD_NOW | RTLD_LOCAL);
                    if (!h) {
                        LOG(ERROR) << "dlopen failed for " << full_path << ": " << dlerror();
                        continue;
                    }
                    auto l = std::make_shared<LoadedV4Lib>();
                    l->handle = h;
                    l->create_fn = reinterpret_cast<EffectCreateFunctor>(dlsym(h, "createEffect"));
                    l->destroy_fn =
                            reinterpret_cast<EffectDestroyFunctor>(dlsym(h, "destroyEffect"));
                    l->query_fn = reinterpret_cast<EffectQueryFunctor>(dlsym(h, "queryEffect"));
                    if (!l->create_fn || !l->destroy_fn || !l->query_fn) {
                        LOG(ERROR) << "Missing AIDL effect entrypoints in " << full_path;
                        dlclose(h);
                        continue;
                    }
                    loaded = std::move(l);
                }
                Descriptor desc;
                if (loaded->query_fn(&lib_entry.uuid, &desc) != EX_NONE) {
                    LOG(WARNING) << "queryEffect failed for " << effect_name;
                    continue;
                }
                desc.common.id.proxy = proxy_uuid;
                local_slots_.push_back(
                        LocalEffectSlot{lib_entry.uuid, proxy_uuid, std::move(desc), loaded});
            }
        }
        LOG(INFO) << "Loaded " << local_slots_.size() << " local V4 audio effects";
    }

    ndk::ScopedAStatus queryEffects(const std::optional<AudioUuid>& in_type,
                                    const std::optional<AudioUuid>& in_impl,
                                    const std::optional<AudioUuid>& in_proxy,
                                    std::vector<Descriptor>* out) override {
        if (!out) {
            return ndk::ScopedAStatus::fromExceptionCode(EX_NULL_POINTER);
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            for (const auto& slot : local_slots_) {
                const auto& id = slot.desc.common.id;
                if (in_type.has_value() && id.type != in_type.value()) continue;
                if (in_impl.has_value() && id.uuid != in_impl.value()) continue;
                if (in_proxy.has_value() &&
                    (!id.proxy.has_value() || id.proxy.value() != in_proxy.value())) {
                    continue;
                }
                out->push_back(slot.desc);
            }
        }
        if (auto remote = GetDolbyFactory()) {
            std::vector<Descriptor> remote_descs;
            if (remote->queryEffects(in_type, in_impl, in_proxy, &remote_descs).isOk()) {
                for (auto& d : remote_descs) {
                    RememberRemoteUuid(d.common.id.uuid);
                    out->push_back(std::move(d));
                }
            } else {
                ResetDolbyFactory();
            }
        }
        return ndk::ScopedAStatus::ok();
    }

    ndk::ScopedAStatus queryProcessing(const std::optional<Processing::Type>& in_type,
                                       std::vector<Processing>* out) override {
        if (!out) {
            return ndk::ScopedAStatus::fromExceptionCode(EX_NULL_POINTER);
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            for (const auto& [ptype, libs_vec] : config_.getProcessingMap()) {
                if (in_type.has_value() && in_type.value() != ptype) continue;
                Processing proc{.type = ptype};
                for (const auto& elibs : libs_vec) {
                    for (const auto& lib : elibs.libraries) {
                        for (const auto& slot : local_slots_) {
                            if (slot.impl_uuid == lib.uuid) {
                                Descriptor d = slot.desc;
                                if (elibs.proxyLibrary.has_value()) {
                                    d.common.id.proxy = elibs.proxyLibrary->uuid;
                                }
                                proc.ids.push_back(std::move(d));
                                break;
                            }
                        }
                    }
                }
                if (!proc.ids.empty()) {
                    out->push_back(std::move(proc));
                }
            }
        }
        if (auto remote = GetDolbyFactory()) {
            std::vector<Processing> remote_procs;
            if (remote->queryProcessing(in_type, &remote_procs).isOk()) {
                for (auto& rp : remote_procs) {
                    for (const auto& d : rp.ids) {
                        RememberRemoteUuid(d.common.id.uuid);
                    }
                    auto it = std::find_if(out->begin(), out->end(),
                                           [&](const Processing& p) { return p.type == rp.type; });
                    if (it != out->end()) {
                        it->ids.insert(it->ids.end(), rp.ids.begin(), rp.ids.end());
                    } else {
                        out->push_back(std::move(rp));
                    }
                }
            } else {
                ResetDolbyFactory();
            }
        }
        return ndk::ScopedAStatus::ok();
    }

    ndk::ScopedAStatus createEffect(const AudioUuid& in_impl_uuid,
                                    std::shared_ptr<IEffect>* out) override {
        if (!out) {
            return ndk::ScopedAStatus::fromExceptionCode(EX_NULL_POINTER);
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            for (const auto& slot : local_slots_) {
                if (slot.impl_uuid == in_impl_uuid) {
                    std::shared_ptr<IEffect> inst;
                    binder_exception_t err = slot.lib->create_fn(&in_impl_uuid, &inst);
                    if (err != EX_NONE || !inst) {
                        return ndk::ScopedAStatus::fromExceptionCode(
                                err != EX_NONE ? err : EX_TRANSACTION_FAILED);
                    }
                    ndk::SpAIBinder binder = inst->asBinder();
                    AIBinder_setMinSchedulerPolicy(binder.get(), SCHED_NORMAL,
                                                   ANDROID_PRIORITY_AUDIO);
                    AIBinder_setInheritRt(binder.get(), true);
                    local_live_.push_back(LocalLive{slot.lib, inst, std::move(binder)});
                    *out = std::move(inst);
                    return ndk::ScopedAStatus::ok();
                }
            }
        }
        if (auto remote = GetDolbyFactory()) {
            auto st = remote->createEffect(in_impl_uuid, out);
            if (st.isOk() && *out) {
                RememberRemoteUuid(in_impl_uuid);
                std::lock_guard<std::mutex> lock(mutex_);
                remote_binders_.push_back((*out)->asBinder());
                return st;
            }
            if (!st.isOk() && st.getExceptionCode() == EX_TRANSACTION_FAILED) {
                ResetDolbyFactory();
            }
            return st;
        }
        return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_ARGUMENT);
    }

    ndk::ScopedAStatus destroyEffect(const std::shared_ptr<IEffect>& in_handle) override {
        if (!in_handle) {
            return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_ARGUMENT);
        }
        AIBinder* target = in_handle->asBinder().get();
        bool is_remote = false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            for (auto it = local_live_.begin(); it != local_live_.end(); ++it) {
                if (it->binder.get() == target) {
                    binder_exception_t err = it->lib->destroy_fn(it->instance);
                    local_live_.erase(it);
                    return err == EX_NONE ? ndk::ScopedAStatus::ok()
                                          : ndk::ScopedAStatus::fromExceptionCode(err);
                }
            }
            for (auto it = remote_binders_.begin(); it != remote_binders_.end(); ++it) {
                if (it->get() == target) {
                    remote_binders_.erase(it);
                    is_remote = true;
                    break;
                }
            }
        }
        if (is_remote) {
            if (auto remote = GetDolbyFactory()) {
                return remote->destroyEffect(in_handle);
            }
            return ndk::ScopedAStatus::ok();
        }
        return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_ARGUMENT);
    }

  private:
    struct LocalLive {
        std::shared_ptr<LoadedV4Lib> lib;
        std::shared_ptr<IEffect> instance;
        ndk::SpAIBinder binder;
    };

    std::shared_ptr<IFactory> GetDolbyFactory() {
        std::lock_guard<std::mutex> lock(mutex_);
        if (dolby_factory_) {
            return dolby_factory_;
        }
        ndk::SpAIBinder binder(AServiceManager_checkService(kDolbyV2ServiceName));
        if (!binder.get()) {
            return nullptr;
        }
        dolby_factory_ = IFactory::fromBinder(binder);
        return dolby_factory_;
    }

    void ResetDolbyFactory() {
        std::lock_guard<std::mutex> lock(mutex_);
        dolby_factory_.reset();
    }

    void RememberRemoteUuid(const AudioUuid& uuid) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (std::find(remote_uuids_.begin(), remote_uuids_.end(), uuid) == remote_uuids_.end()) {
            remote_uuids_.push_back(uuid);
        }
    }

    EffectConfig config_;
    std::mutex mutex_;
    std::vector<LocalEffectSlot> local_slots_;
    std::vector<LocalLive> local_live_;
    std::shared_ptr<IFactory> dolby_factory_;
    std::vector<AudioUuid> remote_uuids_;
    std::vector<ndk::SpAIBinder> remote_binders_;
};

}  // namespace

int main() {
    ABinderProcess_setThreadPoolMaxThreadCount(16);
    ABinderProcess_startThreadPool();

    for (int i = 0; i < 30 && !AServiceManager_checkService(kDolbyV2ServiceName); ++i) {
        usleep(100000);
    }

    auto factory = ndk::SharedRefBase::make<FederatedFactory>(ResolveConfigPath());
    const std::string fqn = std::string(IFactory::descriptor) + "/default";
    binder_status_t status = AServiceManager_addService(factory->asBinder().get(), fqn.c_str());
    if (status != STATUS_OK) {
        LOG(FATAL) << "Failed to register " << fqn << ": " << status;
        return EXIT_FAILURE;
    }
    LOG(INFO) << "Registered federated V4 " << fqn;

    ABinderProcess_joinThreadPool();
    return EXIT_FAILURE;
}
