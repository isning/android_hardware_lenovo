//
// SPDX-FileCopyrightText: 2026 The LineageOS Project
// SPDX-License-Identifier: Apache-2.0
//

#define LOG_TAG "android.hardware.usb-service.lenovo"

#include <poll.h>
#include <unistd.h>
#include <atomic>
#include <chrono>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <aidl/android/hardware/usb/AltModeCommonData.h>
#include <aidl/android/hardware/usb/AltModeData.h>
#include <aidl/android/hardware/usb/Bc12Type.h>
#include <aidl/android/hardware/usb/BnUsb.h>
#include <aidl/android/hardware/usb/Capability.h>
#include <aidl/android/hardware/usb/ConnectorType.h>
#include <aidl/android/hardware/usb/ContaminantDetectionStatus.h>
#include <aidl/android/hardware/usb/ContaminantProtectionMode.h>
#include <aidl/android/hardware/usb/ContaminantProtectionStatus.h>
#include <aidl/android/hardware/usb/DisplayLinkSpeed.h>
#include <aidl/android/hardware/usb/HorizontalPosition.h>
#include <aidl/android/hardware/usb/IUsbCallback.h>
#include <aidl/android/hardware/usb/Panel.h>
#include <aidl/android/hardware/usb/PhysicalLocation.h>
#include <aidl/android/hardware/usb/PlugOrientation.h>
#include <aidl/android/hardware/usb/PortDataRole.h>
#include <aidl/android/hardware/usb/PortMode.h>
#include <aidl/android/hardware/usb/PortPartnerStatus.h>
#include <aidl/android/hardware/usb/PortPowerRole.h>
#include <aidl/android/hardware/usb/PortRole.h>
#include <aidl/android/hardware/usb/PortStatus.h>
#include <aidl/android/hardware/usb/PowerBrickStatus.h>
#include <aidl/android/hardware/usb/StaticPortInformation.h>
#include <aidl/android/hardware/usb/Status.h>
#include <aidl/android/hardware/usb/UsbDataStatus.h>
#include <aidl/android/hardware/usb/UsbSpeed.h>
#include <aidl/android/hardware/usb/VerticalPosition.h>
#include <android-base/file.h>
#include <android-base/logging.h>
#include <android-base/strings.h>
#include <android/binder_manager.h>
#include <android/binder_process.h>
#include <cutils/uevent.h>

namespace {

using aidl::android::hardware::usb::Bc12Type;
using aidl::android::hardware::usb::BnUsb;
using aidl::android::hardware::usb::Capability;
using aidl::android::hardware::usb::ConnectorType;
using aidl::android::hardware::usb::ContaminantDetectionStatus;
using aidl::android::hardware::usb::ContaminantProtectionMode;
using aidl::android::hardware::usb::ContaminantProtectionStatus;
using aidl::android::hardware::usb::DisplayLinkSpeed;
using aidl::android::hardware::usb::HorizontalPosition;
using aidl::android::hardware::usb::IUsbCallback;
using aidl::android::hardware::usb::Panel;
using aidl::android::hardware::usb::PhysicalLocation;
using aidl::android::hardware::usb::PlugOrientation;
using aidl::android::hardware::usb::PortDataRole;
using aidl::android::hardware::usb::PortMode;
using aidl::android::hardware::usb::PortPartnerStatus;
using aidl::android::hardware::usb::PortPowerRole;
using aidl::android::hardware::usb::PortRole;
using aidl::android::hardware::usb::PortStatus;
using aidl::android::hardware::usb::PowerBrickStatus;
using aidl::android::hardware::usb::StaticPortInformation;
using aidl::android::hardware::usb::Status;
using aidl::android::hardware::usb::UsbDataStatus;
using aidl::android::hardware::usb::UsbSpeed;
using aidl::android::hardware::usb::VerticalPosition;

constexpr const char* kPortName = "port0";
constexpr const char* kPortDir = "/sys/class/typec/port0";
constexpr const char* kPartnerDir = "/sys/class/typec/port0-partner";
constexpr const char* kChargerUsbType = "/sys/class/power_supply/pm8150b-charger/usb_type";

std::string ExtractBracketed(const std::string& raw) {
    std::string s = android::base::Trim(raw);
    auto l = s.find('[');
    auto r = s.find(']');
    if (l != std::string::npos && r != std::string::npos && r > l + 1) {
        return s.substr(l + 1, r - l - 1);
    }
    return s;
}

std::string ReadActiveToken(const std::string& path) {
    std::string raw;
    if (!android::base::ReadFileToString(path, &raw)) return "";
    return ExtractBracketed(raw);
}

Bc12Type ReadBc12Type() {
    std::string tok = ReadActiveToken(kChargerUsbType);
    if (tok == "SDP") return Bc12Type::SDP;
    if (tok == "CDP") return Bc12Type::CDP;
    if (tok == "DCP") return Bc12Type::DCP;
    return Bc12Type::UNKNOWN;
}

class LenovoUsb final : public BnUsb {
  public:
    LenovoUsb() {
        uevent_thread_ = std::thread([this]() { UeventLoop(); });
    }

    ~LenovoUsb() override {
        running_.store(false);
        if (uevent_thread_.joinable()) {
            uevent_thread_.join();
        }
    }

    ndk::ScopedAStatus setCallback(const std::shared_ptr<IUsbCallback>& in_callback) override {
        {
            std::lock_guard<std::mutex> lk(cb_mutex_);
            callback_ = in_callback;
        }
        if (in_callback) {
            NotifyPortStatus();
        }
        return ndk::ScopedAStatus::ok();
    }

    ndk::ScopedAStatus queryPortStatus(int64_t in_transactionId) override {
        std::shared_ptr<IUsbCallback> cb = GetCallback();
        std::vector<PortStatus> statuses = {BuildPortStatus()};
        if (cb) {
            cb->notifyQueryPortStatus(kPortName, Status::SUCCESS, in_transactionId);
            cb->notifyPortStatusChange(statuses, Status::SUCCESS);
        }
        return ndk::ScopedAStatus::ok();
    }

    ndk::ScopedAStatus queryStaticPortInformation(const std::string& in_portName,
                                                  int64_t in_transactionId) override {
        std::shared_ptr<IUsbCallback> cb = GetCallback();
        if (!cb) return ndk::ScopedAStatus::ok();

        StaticPortInformation info{};
        if (in_portName != kPortName) {
            cb->notifyQueryStaticPortInformation(in_portName, info, Status::INVALID_ARGUMENT,
                                                 in_transactionId);
            return ndk::ScopedAStatus::ok();
        }

        info.portName = kPortName;
        info.sysfsPath = kPortDir;
        info.connectorType = ConnectorType::C;
        PhysicalLocation loc{};
        loc.panel = Panel::RIGHT;
        loc.horizontalPosition = HorizontalPosition::RIGHT;
        loc.verticalPosition = VerticalPosition::CENTER;
        loc.lid = false;
        info.physicalLocation = loc;
        info.capabilities = {Capability::HOST_MODE, Capability::DEVICE_MODE};
        info.powerRolesSupported = {PortPowerRole::SOURCE, PortPowerRole::SINK};
        info.dataRolesSupported = {PortDataRole::HOST, PortDataRole::DEVICE};
        info.linkedPowerSupplyPaths = {"/sys/class/power_supply/pm8150b-charger"};
        info.usbRootHubSpeedsSupported = {
            UsbSpeed::USB2_480_MBITPS,
            UsbSpeed::USB3_5_GBITPS,
            UsbSpeed::USB3_10_GBITPS,
        };
        info.displayLinkSpeedsSupported = {
            DisplayLinkSpeed::RBR_1P62,
            DisplayLinkSpeed::HBR_2P7,
            DisplayLinkSpeed::HBR2_5P4,
            DisplayLinkSpeed::HBR3_8P1,
        };

        cb->notifyQueryStaticPortInformation(in_portName, info, Status::SUCCESS, in_transactionId);
        return ndk::ScopedAStatus::ok();
    }

    ndk::ScopedAStatus switchRole(const std::string& in_portName,
                                  const PortRole& in_role,
                                  int64_t in_transactionId) override {
        std::lock_guard<std::mutex> rlk(role_mutex_);
        std::shared_ptr<IUsbCallback> cb = GetCallback();
        if (in_portName != kPortName) {
            if (cb) cb->notifyRoleSwitchStatus(in_portName, in_role, Status::INVALID_ARGUMENT,
                                               in_transactionId);
            return ndk::ScopedAStatus::ok();
        }

        std::string target_file;
        std::string target_val;
        switch (in_role.getTag()) {
            case PortRole::dataRole:
                target_file = std::string(kPortDir) + "/data_role";
                if (in_role.get<PortRole::dataRole>() == PortDataRole::HOST) target_val = "host";
                else if (in_role.get<PortRole::dataRole>() == PortDataRole::DEVICE)
                    target_val = "device";
                break;
            case PortRole::powerRole:
                target_file = std::string(kPortDir) + "/power_role";
                if (in_role.get<PortRole::powerRole>() == PortPowerRole::SOURCE)
                    target_val = "source";
                else if (in_role.get<PortRole::powerRole>() == PortPowerRole::SINK)
                    target_val = "sink";
                break;
            case PortRole::mode:
                target_file = std::string(kPortDir) + "/port_type";
                if (in_role.get<PortRole::mode>() == PortMode::DFP) target_val = "source";
                else if (in_role.get<PortRole::mode>() == PortMode::UFP) target_val = "sink";
                else if (in_role.get<PortRole::mode>() == PortMode::DRP) target_val = "dual";
                break;
        }

        if (target_file.empty() || target_val.empty()) {
            if (cb) cb->notifyRoleSwitchStatus(in_portName, in_role, Status::UNRECOGNIZED_ROLE,
                                               in_transactionId);
            return ndk::ScopedAStatus::ok();
        }

        bool ok = android::base::WriteStringToFile(target_val, target_file);
        if (ok) {
            std::this_thread::sleep_for(std::chrono::milliseconds(150));
            ok = (ReadActiveToken(target_file) == target_val);
        }
        if (cb) {
            cb->notifyRoleSwitchStatus(in_portName, in_role,
                                       ok ? Status::SUCCESS : Status::ERROR,
                                       in_transactionId);
        }
        NotifyPortStatus();
        return ndk::ScopedAStatus::ok();
    }

    ndk::ScopedAStatus enableUsbData(const std::string& in_portName,
                                     bool in_enable,
                                     int64_t in_transactionId) override {
        usb_data_enabled_.store(in_enable);
        if (auto cb = GetCallback()) {
            cb->notifyEnableUsbDataStatus(in_portName, in_enable, Status::SUCCESS,
                                          in_transactionId);
        }
        NotifyPortStatus();
        return ndk::ScopedAStatus::ok();
    }

    ndk::ScopedAStatus enableUsbDataWhileDocked(const std::string& in_portName,
                                                int64_t in_transactionId) override {
        if (auto cb = GetCallback()) {
            cb->notifyEnableUsbDataWhileDockedStatus(in_portName, Status::NOT_SUPPORTED,
                                                     in_transactionId);
        }
        return ndk::ScopedAStatus::ok();
    }

    ndk::ScopedAStatus enableContaminantPresenceDetection(const std::string& in_portName,
                                                          bool in_enable,
                                                          int64_t in_transactionId) override {
        if (auto cb = GetCallback()) {
            cb->notifyContaminantEnabledStatus(in_portName, in_enable, Status::NOT_SUPPORTED,
                                               in_transactionId);
        }
        return ndk::ScopedAStatus::ok();
    }

    ndk::ScopedAStatus limitPowerTransfer(const std::string& in_portName,
                                          bool in_limit,
                                          int64_t in_transactionId) override {
        if (auto cb = GetCallback()) {
            cb->notifyLimitPowerTransferStatus(in_portName, in_limit, Status::NOT_SUPPORTED,
                                               in_transactionId);
        }
        return ndk::ScopedAStatus::ok();
    }

    ndk::ScopedAStatus resetUsbPort(const std::string& in_portName,
                                    int64_t in_transactionId) override {
        if (auto cb = GetCallback()) {
            cb->notifyResetUsbPortStatus(in_portName, Status::NOT_SUPPORTED, in_transactionId);
        }
        return ndk::ScopedAStatus::ok();
    }

  private:
    std::shared_ptr<IUsbCallback> GetCallback() {
        std::lock_guard<std::mutex> lk(cb_mutex_);
        return callback_;
    }

    PortStatus BuildPortStatus() {
        PortStatus st{};
        st.portName = kPortName;
        st.supportedModes = {PortMode::DRP, PortMode::UFP, PortMode::DFP};
        st.supportedContaminantProtectionModes = {ContaminantProtectionMode::NONE};
        st.supportsEnableContaminantPresenceProtection = false;
        st.contaminantProtectionStatus = ContaminantProtectionStatus::NONE;
        st.supportsEnableContaminantPresenceDetection = false;
        st.contaminantDetectionStatus = ContaminantDetectionStatus::NOT_SUPPORTED;
        st.usbDataStatus = {usb_data_enabled_.load() ? UsbDataStatus::ENABLED
                                                     : UsbDataStatus::DISABLED_FORCE};
        st.powerTransferLimited = false;
        st.supportsComplianceWarnings = false;
        st.supportsPartnerBc12Type = true;

        const bool partner_present = (::access(kPartnerDir, F_OK) == 0);
        const std::string data_tok = ReadActiveToken(std::string(kPortDir) + "/data_role");
        const std::string power_tok = ReadActiveToken(std::string(kPortDir) + "/power_role");
        const std::string orient_tok = ReadActiveToken(std::string(kPortDir) + "/orientation");

        if (!partner_present) {
            st.currentDataRole = PortDataRole::NONE;
            st.currentPowerRole = PortPowerRole::NONE;
            st.currentMode = PortMode::NONE;
            st.canChangeMode = true;
            st.canChangeDataRole = false;
            st.canChangePowerRole = false;
            st.powerBrickStatus = PowerBrickStatus::NOT_CONNECTED;
            st.plugOrientation = PlugOrientation::UNPLUGGED;
            return st;
        }

        if (data_tok == "host") {
            st.currentDataRole = PortDataRole::HOST;
            st.currentMode = PortMode::DFP;
        } else if (data_tok == "device") {
            st.currentDataRole = PortDataRole::DEVICE;
            st.currentMode = PortMode::UFP;
        } else {
            st.currentDataRole = PortDataRole::NONE;
            st.currentMode = PortMode::DRP;
        }

        if (power_tok == "source") {
            st.currentPowerRole = PortPowerRole::SOURCE;
        } else if (power_tok == "sink") {
            st.currentPowerRole = PortPowerRole::SINK;
        } else {
            st.currentPowerRole = PortPowerRole::NONE;
        }

        const bool pd_capable =
                (ReadActiveToken(std::string(kPartnerDir) + "/supports_usb_power_delivery") ==
                 "yes");
        st.canChangeMode = true;
        st.canChangeDataRole = pd_capable;
        st.canChangePowerRole = pd_capable;

        Bc12Type bc12 = ReadBc12Type();
        st.powerBrickStatus = (bc12 == Bc12Type::DCP) ? PowerBrickStatus::CONNECTED
                                                      : PowerBrickStatus::NOT_CONNECTED;

        if (orient_tok == "normal") {
            st.plugOrientation = PlugOrientation::PLUGGED_NORMAL;
        } else if (orient_tok == "reverse") {
            st.plugOrientation = PlugOrientation::PLUGGED_FLIPPED;
        } else {
            st.plugOrientation = PlugOrientation::PLUGGED_UNKNOWN;
        }

        PortPartnerStatus partner{};
        partner.bc12Type = bc12;
        partner.activePowerRole = (st.currentPowerRole == PortPowerRole::SOURCE)
                                          ? PortPowerRole::SINK
                                          : (st.currentPowerRole == PortPowerRole::SINK
                                                     ? PortPowerRole::SOURCE
                                                     : PortPowerRole::NONE);
        partner.activeDataRole = (st.currentDataRole == PortDataRole::HOST)
                                         ? PortDataRole::DEVICE
                                         : (st.currentDataRole == PortDataRole::DEVICE
                                                    ? PortDataRole::HOST
                                                    : PortDataRole::NONE);
        st.partnerStatus = partner;
        return st;
    }

    void NotifyPortStatus() {
        auto cb = GetCallback();
        if (!cb) return;
        std::vector<PortStatus> statuses = {BuildPortStatus()};
        cb->notifyPortStatusChange(statuses, Status::SUCCESS);
    }

    void UeventLoop() {
        int ufd = uevent_open_socket(256 * 1024, true);
        if (ufd < 0) {
            PLOG(ERROR) << "uevent_open_socket failed";
            return;
        }
        char msg[2048 + 2];
        while (running_.load()) {
            struct pollfd pfd = {ufd, POLLIN, 0};
            int prc = ::poll(&pfd, 1, 1000);
            if (prc <= 0 || !(pfd.revents & POLLIN)) continue;

            int n = uevent_kernel_multicast_recv(ufd, msg, 2048);
            if (n <= 0) continue;
            msg[n] = '\0';
            msg[n + 1] = '\0';

            bool relevant = false;
            for (const char* cp = msg; *cp; cp += std::strlen(cp) + 1) {
                if (std::strstr(cp, "SUBSYSTEM=typec") ||
                    std::strstr(cp, "SUBSYSTEM=power_supply")) {
                    relevant = true;
                    break;
                }
            }
            if (relevant) {
                NotifyPortStatus();
            }
        }
        ::close(ufd);
    }

    std::mutex cb_mutex_;
    std::mutex role_mutex_;
    std::shared_ptr<IUsbCallback> callback_;
    std::atomic<bool> usb_data_enabled_{true};
    std::atomic<bool> running_{true};
    std::thread uevent_thread_;
};

}  // namespace

int main() {
    ABinderProcess_setThreadPoolMaxThreadCount(1);
    ABinderProcess_startThreadPool();
    auto svc = ndk::SharedRefBase::make<LenovoUsb>();
    const std::string instance = std::string(LenovoUsb::descriptor) + "/default";
    CHECK_EQ(AServiceManager_addService(svc->asBinder().get(), instance.c_str()), STATUS_OK);
    LOG(INFO) << "Lenovo IUsb V4 Type-C DRP HAL service started.";
    ABinderProcess_joinThreadPool();
    return EXIT_FAILURE;
}
