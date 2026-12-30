// SPDX-FileCopyrightText: 2022 The Android Open Source Project
// SPDX-FileCopyrightText: 2026 The LineageOS Project
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <aidl/android/hardware/bluetooth/BnBluetoothHci.h>
#include <aidl/android/hardware/bluetooth/IBluetoothHciCallbacks.h>

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "async_fd_watcher.h"
#include "h4_protocol.h"
#include "net_bluetooth_mgmt.h"

namespace aidl::android::hardware::bluetooth::impl {

class BluetoothDeathRecipient;

class BluetoothHci : public BnBluetoothHci {
  public:
    explicit BluetoothHci(const std::string& dev_path = "/dev/hvc5");

    ndk::ScopedAStatus initialize(const std::shared_ptr<IBluetoothHciCallbacks>& cb) override;
    ndk::ScopedAStatus sendHciCommand(const std::vector<uint8_t>& packet) override;
    ndk::ScopedAStatus sendAclData(const std::vector<uint8_t>& packet) override;
    ndk::ScopedAStatus sendScoData(const std::vector<uint8_t>& packet) override;
    ndk::ScopedAStatus sendIsoData(const std::vector<uint8_t>& packet) override;
    ndk::ScopedAStatus close() override;

  private:
    int getFdFromDevPath();
    [[nodiscard]] ndk::ScopedAStatus send(::android::hardware::bluetooth::hci::PacketType type,
                                          const std::vector<uint8_t>& packet);

    int mFd{-1};
    std::shared_ptr<IBluetoothHciCallbacks> mCb{nullptr};
    std::shared_ptr<::android::hardware::bluetooth::hci::H4Protocol> mH4;
    std::shared_ptr<BluetoothDeathRecipient> mDeathRecipient;
    std::string mDevPath;
    ::android::hardware::bluetooth::async::AsyncFdWatcher mFdWatcher;
    std::unique_ptr<NetBluetoothMgmt> management_{};

    std::mutex mStateMutex;
    enum class HalState {
        READY,
        INITIALIZING,
        ONE_CLIENT,
        CLOSING,
    } mState{HalState::READY};
};

}  // namespace aidl::android::hardware::bluetooth::impl
