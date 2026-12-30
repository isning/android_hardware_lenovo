// SPDX-FileCopyrightText: 2022 The Android Open Source Project
// SPDX-FileCopyrightText: 2026 The LineageOS Project
// SPDX-License-Identifier: Apache-2.0

#define LOG_TAG "android.hardware.bluetooth-service.lenovo"

#include "BluetoothHci.h"

#include <cutils/properties.h>
#include <fcntl.h>
#include <log/log.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <utility>

namespace {
int SetTerminalRaw(int fd) {
    termios terminal_settings;
    int rval = tcgetattr(fd, &terminal_settings);
    if (rval < 0) {
        return rval;
    }
    cfmakeraw(&terminal_settings);
    return tcsetattr(fd, TCSANOW, &terminal_settings);
}
}  // namespace

using ::aidl::android::hardware::bluetooth::Status;
using ::android::hardware::bluetooth::hci::H4Protocol;
using ::android::hardware::bluetooth::hci::PacketType;

namespace aidl::android::hardware::bluetooth::impl {

void OnDeath(void* cookie);

class BluetoothDeathRecipient {
  public:
    explicit BluetoothDeathRecipient(BluetoothHci* hci)
        : mHci(hci), mDeathRecipient(AIBinder_DeathRecipient_new(OnDeath)) {
        AIBinder_DeathRecipient_setOnUnlinked(mDeathRecipient, [](void* /* cookie */) {});
    }

    ~BluetoothDeathRecipient() {
        UnlinkToDeath();
        AIBinder_DeathRecipient_delete(mDeathRecipient);
    }

    void LinkToDeath(const std::shared_ptr<IBluetoothHciCallbacks>& cb) {
        {
            std::lock_guard<std::mutex> guard(mMutex);
            mCb = cb;
            mHasDied = false;
        }
        binder_status_t status = AIBinder_linkToDeath(cb->asBinder().get(), mDeathRecipient, this);
        LOG_ALWAYS_FATAL_IF(status != STATUS_OK, "Unable to link to death recipient");
    }

    void UnlinkToDeath() {
        std::shared_ptr<IBluetoothHciCallbacks> cb;
        {
            std::lock_guard<std::mutex> guard(mMutex);
            cb = std::move(mCb);
        }
        if (cb != nullptr && AIBinder_isAlive(cb->asBinder().get())) {
            AIBinder_unlinkToDeath(cb->asBinder().get(), mDeathRecipient, this);
        }
    }

    void serviceDied() {
        std::shared_ptr<IBluetoothHciCallbacks> cb;
        {
            std::lock_guard<std::mutex> guard(mMutex);
            cb = mCb;
        }
        if (cb == nullptr || AIBinder_isAlive(cb->asBinder().get())) {
            return;
        }
        ALOGE("Bluetooth remote service has died");
        {
            std::lock_guard<std::mutex> guard(mMutex);
            mHasDied = true;
        }
        mHci->close();
    }

    bool getHasDied() {
        std::lock_guard<std::mutex> guard(mMutex);
        return mHasDied;
    }

  private:
    BluetoothHci* mHci;
    AIBinder_DeathRecipient* mDeathRecipient;
    std::mutex mMutex;
    std::shared_ptr<IBluetoothHciCallbacks> mCb;
    bool mHasDied{false};
};

void OnDeath(void* cookie) {
    auto* death_recipient = static_cast<BluetoothDeathRecipient*>(cookie);
    death_recipient->serviceDied();
}

BluetoothHci::BluetoothHci(const std::string& dev_path) {
    char property_bytes[PROPERTY_VALUE_MAX];
    property_get("vendor.ser.bt-uart", property_bytes, dev_path.c_str());
    mDevPath = std::string(property_bytes);
    mDeathRecipient = std::make_shared<BluetoothDeathRecipient>(this);
}

int BluetoothHci::getFdFromDevPath() {
    int fd = open(mDevPath.c_str(), O_RDWR | O_CLOEXEC);
    if (fd < 0) {
        ALOGE("Could not connect to bt: %s (%s)", mDevPath.c_str(), strerror(errno));
        return fd;
    }
    int ret = SetTerminalRaw(fd);
    if (ret < 0) {
        ALOGI("Could not make %s a raw terminal %d (%s)", mDevPath.c_str(), ret, strerror(errno));
    }
    return fd;
}

ndk::ScopedAStatus BluetoothHci::initialize(const std::shared_ptr<IBluetoothHciCallbacks>& cb) {
    ALOGI(__func__);

    if (cb == nullptr) {
        ALOGE("cb == nullptr! -> Unable to call initializationComplete(ERR)");
        return ndk::ScopedAStatus::fromServiceSpecificError(STATUS_BAD_VALUE);
    }

    HalState old_state = HalState::READY;
    {
        std::lock_guard<std::mutex> guard(mStateMutex);
        if (mState != HalState::READY) {
            old_state = mState;
        } else {
            mState = HalState::INITIALIZING;
        }
    }

    if (old_state != HalState::READY) {
        ALOGE("initialize: Unexpected State %d", static_cast<int>(old_state));
        close();
        cb->initializationComplete(Status::ALREADY_INITIALIZED);
        return ndk::ScopedAStatus::ok();
    }

    mCb = cb;
    management_ = std::make_unique<NetBluetoothMgmt>();
    mFd = management_->openHci();
    if (mFd < 0) {
        management_.reset();

        ALOGI("Unable to open Linux HCI interface, trying fallback path");
        mFd = getFdFromDevPath();
        if (mFd < 0) {
            {
                std::lock_guard<std::mutex> guard(mStateMutex);
                mState = HalState::READY;
            }
            mCb = nullptr;
            cb->initializationComplete(Status::UNABLE_TO_OPEN_INTERFACE);
            return ndk::ScopedAStatus::ok();
        }
    }

    mDeathRecipient->LinkToDeath(mCb);

    mH4 = std::make_shared<H4Protocol>(
            mFd,
            [](const std::vector<uint8_t>& /* raw_command */) {
                LOG_ALWAYS_FATAL("Unexpected command!");
            },
            [this](const std::vector<uint8_t>& raw_acl) { mCb->aclDataReceived(raw_acl); },
            [this](const std::vector<uint8_t>& raw_sco) { mCb->scoDataReceived(raw_sco); },
            [this](const std::vector<uint8_t>& raw_event) { mCb->hciEventReceived(raw_event); },
            [this](const std::vector<uint8_t>& raw_iso) { mCb->isoDataReceived(raw_iso); },
            [this]() {
                ALOGI("HCI socket device disconnected");
                mFdWatcher.StopWatchingFileDescriptors();
            });
    mFdWatcher.WatchFdForNonBlockingReads(mFd, [this](int) { mH4->OnDataReady(); });

    {
        std::lock_guard<std::mutex> guard(mStateMutex);
        mState = HalState::ONE_CLIENT;
    }
    ALOGI("initialization complete");
    auto status = mCb->initializationComplete(Status::SUCCESS);
    if (!status.isOk()) {
        if (!mDeathRecipient->getHasDied()) {
            ALOGE("Error sending init callback, but no death notification");
        }
        close();
        return ndk::ScopedAStatus::fromServiceSpecificError(STATUS_FAILED_TRANSACTION);
    }

    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus BluetoothHci::close() {
    ALOGI(__func__);
    {
        std::lock_guard<std::mutex> guard(mStateMutex);
        if (mState != HalState::ONE_CLIENT) {
            ALOGI("Already closed (state=%d)", static_cast<int>(mState));
            return ndk::ScopedAStatus::ok();
        }
        mState = HalState::CLOSING;
    }

    mFdWatcher.StopWatchingFileDescriptors();
    mDeathRecipient->UnlinkToDeath();

    if (management_) {
        management_->closeHci();
        management_.reset();
    } else if (mFd >= 0) {
        ::close(mFd);
    }
    mFd = -1;

    {
        std::lock_guard<std::mutex> guard(mStateMutex);
        mH4 = nullptr;
        mCb = nullptr;
        mState = HalState::READY;
    }
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus BluetoothHci::sendHciCommand(const std::vector<uint8_t>& packet) {
    return send(PacketType::COMMAND, packet);
}

ndk::ScopedAStatus BluetoothHci::sendAclData(const std::vector<uint8_t>& packet) {
    return send(PacketType::ACL_DATA, packet);
}

ndk::ScopedAStatus BluetoothHci::sendScoData(const std::vector<uint8_t>& packet) {
    return send(PacketType::SCO_DATA, packet);
}

ndk::ScopedAStatus BluetoothHci::sendIsoData(const std::vector<uint8_t>& packet) {
    return send(PacketType::ISO_DATA, packet);
}

ndk::ScopedAStatus BluetoothHci::send(PacketType type, const std::vector<uint8_t>& v) {
    if (v.empty()) {
        ALOGE("Packet is empty, no data was found to be sent");
        return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_ARGUMENT);
    }

    std::lock_guard<std::mutex> guard(mStateMutex);
    if (mH4 == nullptr) {
        return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_STATE);
    }

    mH4->Send(type, v);
    return ndk::ScopedAStatus::ok();
}

}  // namespace aidl::android::hardware::bluetooth::impl
