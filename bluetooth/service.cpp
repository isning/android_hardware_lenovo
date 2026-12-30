// SPDX-FileCopyrightText: 2022 The Android Open Source Project
// SPDX-FileCopyrightText: 2026 The LineageOS Project
// SPDX-License-Identifier: Apache-2.0

#define LOG_TAG "android.hardware.bluetooth-service.lenovo"

#include <aidl/android/hardware/bluetooth/IBluetoothHci.h>
#include <android/binder_manager.h>
#include <android/binder_process.h>
#include <log/log.h>

#include <string>

#include "BluetoothHci.h"

using ::aidl::android::hardware::bluetooth::impl::BluetoothHci;

int main(int /* argc */, char** /* argv */) {
    ALOGI("Bluetooth HAL starting");
    if (!ABinderProcess_setThreadPoolMaxThreadCount(0)) {
        ALOGE("failed to set thread pool max thread count");
        return 1;
    }

    std::shared_ptr<BluetoothHci> service = ndk::SharedRefBase::make<BluetoothHci>();
    std::string instance = std::string() + BluetoothHci::descriptor + "/default";
    binder_status_t result =
            AServiceManager_addService(service->asBinder().get(), instance.c_str());
    if (result != STATUS_OK) {
        ALOGE("Could not register as a service");
        return 1;
    }

    ABinderProcess_joinThreadPool();
    return 0;
}
