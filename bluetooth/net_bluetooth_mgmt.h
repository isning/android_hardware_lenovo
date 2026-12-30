// SPDX-FileCopyrightText: 2022 The Android Open Source Project
// SPDX-FileCopyrightText: 2026 The LineageOS Project
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <unistd.h>

namespace aidl::android::hardware::bluetooth::impl {

class NetBluetoothMgmt {
  public:
    NetBluetoothMgmt() = default;
    ~NetBluetoothMgmt() {
        if (bt_fd_ >= 0) {
            ::close(bt_fd_);
            bt_fd_ = -1;
        }
        if (rfkill_fd_ >= 0) {
            ::close(rfkill_fd_);
            rfkill_fd_ = -1;
        }
    }

    int openHci(int hci_interface = 0);
    void closeHci();

  private:
    int waitHciDev(int hci_interface, int timeout_ms);
    int openRfkill();
    int rfkill(int block);

    int rfkill_bt_index_{-1};
    int rfkill_fd_{-1};
    int bt_fd_{-1};
};

}  // namespace aidl::android::hardware::bluetooth::impl
