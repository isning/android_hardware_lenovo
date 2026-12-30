// SPDX-FileCopyrightText: 2022 The Android Open Source Project
// SPDX-FileCopyrightText: 2026 The LineageOS Project
// SPDX-License-Identifier: Apache-2.0

#define LOG_TAG "android.hardware.bluetooth-service.lenovo"

#include "net_bluetooth_mgmt.h"

#include <fcntl.h>
#include <log/log.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <thread>

#define BTPROTO_HCI 1

#define HCI_CHANNEL_USER 1
#define HCI_CHANNEL_CONTROL 3
#define HCI_DEV_NONE 0xffff

struct sockaddr_hci {
    sa_family_t hci_family;
    unsigned short hci_dev;
    unsigned short hci_channel;
};

#define MGMT_OP_READ_INDEX_LIST 0x0003
#define MGMT_EV_INDEX_ADDED 0x0004
#define MGMT_EV_CMD_COMPLETE 0x0001
#define MGMT_PKT_SIZE_MAX 1024
#define MGMT_INDEX_NONE 0xFFFF

struct mgmt_pkt {
    uint16_t opcode;
    uint16_t index;
    uint16_t len;
    uint8_t data[MGMT_PKT_SIZE_MAX];
} __attribute__((packed));

struct mgmt_ev_read_index_list {
    uint16_t opcode;
    uint8_t status;
    uint16_t num_controllers;
    uint16_t index[];
} __attribute__((packed));

#define RFKILL_TYPE_BLUETOOTH 2

#define RFKILL_OP_ADD 0
#define RFKILL_OP_CHANGE 2

struct rfkill_event {
    uint32_t idx;
    uint8_t type;
    uint8_t op;
    uint8_t soft;
    uint8_t hard;
} __attribute__((packed));

namespace aidl::android::hardware::bluetooth::impl {

namespace {
constexpr int kWaitHciTimeoutMs = 8000;
constexpr int kOpenHciMaxAttempts = 3;
constexpr int kPowerCycleDelayMs = 200;
}  // namespace

int NetBluetoothMgmt::waitHciDev(int hci_interface, int timeout_ms) {
    ALOGI("waiting for hci interface %d", hci_interface);

    int ret = -1;
    struct mgmt_pkt cmd;
    struct pollfd pollfd;
    const auto deadline =
            std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    struct sockaddr_hci hci_addr = {
            .hci_family = AF_BLUETOOTH,
            .hci_dev = HCI_DEV_NONE,
            .hci_channel = HCI_CHANNEL_CONTROL,
    };

    int fd = socket(PF_BLUETOOTH, SOCK_RAW | SOCK_CLOEXEC, BTPROTO_HCI);
    if (fd < 0) {
        ALOGE("unable to open raw bluetooth socket: %s", strerror(errno));
        return -1;
    }

    if (bind(fd, reinterpret_cast<struct sockaddr*>(&hci_addr), sizeof(hci_addr)) < 0) {
        ALOGE("unable to bind bluetooth control channel: %s", strerror(errno));
        ::close(fd);
        return -1;
    }

    cmd = {
            .opcode = MGMT_OP_READ_INDEX_LIST,
            .index = MGMT_INDEX_NONE,
            .len = 0,
    };

    if (write(fd, &cmd, 6) != 6) {
        ALOGE("error writing mgmt command: %s", strerror(errno));
        ::close(fd);
        return -1;
    }

    for (;;) {
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline) {
            ALOGE("timed out waiting for hci interface %d", hci_interface);
            ret = -1;
            break;
        }
        const auto rem_ms =
                std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count();
        const int wait_ms = rem_ms > 500 ? 500 : static_cast<int>(rem_ms);

        do {
            pollfd = {.fd = fd, .events = POLLIN, .revents = 0};
            ret = poll(&pollfd, 1, wait_ms);
        } while (ret == -1 && (errno == EINTR || errno == EAGAIN));

        if (ret == -1) {
            ALOGE("poll error: %s", strerror(errno));
            break;
        }

        if (ret == 0) {
            if (write(fd, &cmd, 6) != 6) {
                ALOGE("error writing mgmt command: %s", strerror(errno));
                ret = -1;
                break;
            }
            continue;
        }

        if ((pollfd.revents & POLLIN) == 0) {
            continue;
        }

        struct mgmt_pkt ev{};
        ssize_t n = read(fd, &ev, sizeof(ev));
        if (n < 0) {
            ALOGE("error reading mgmt event: %s", strerror(errno));
            ret = -1;
            break;
        }

        if (ev.opcode == MGMT_EV_CMD_COMPLETE) {
            auto* data = reinterpret_cast<struct mgmt_ev_read_index_list*>(ev.data);
            for (int i = 0; i < data->num_controllers; i++) {
                if (data->index[i] == hci_interface) {
                    ALOGI("hci interface %d found", data->index[i]);
                    ::close(fd);
                    return data->index[i];
                }
            }
            for (int i = 0; i < data->num_controllers; i++) {
                if (data->index[i] >= hci_interface) {
                    ALOGI("hci interface %d found", data->index[i]);
                    ::close(fd);
                    return data->index[i];
                }
            }
        } else if (ev.opcode == MGMT_EV_INDEX_ADDED && ev.index == hci_interface) {
            ALOGI("hci interface %d added", hci_interface);
            ::close(fd);
            return hci_interface;
        }
    }

    ::close(fd);
    return ret;
}

int NetBluetoothMgmt::openRfkill() {
    int fd = open("/dev/rfkill", O_RDWR | O_CLOEXEC);
    if (fd < 0) {
        ALOGE("unable to open /dev/rfkill: %s", strerror(errno));
        return -1;
    }

    if (fcntl(fd, F_SETFL, O_NONBLOCK) < 0) {
        ALOGE("unable to set rfkill control device to non-blocking: %s", strerror(errno));
        ::close(fd);
        return -1;
    }

    for (;;) {
        struct rfkill_event event{};
        ssize_t res = read(fd, &event, sizeof(event));
        if (res < 0) {
            if (errno != EAGAIN && errno != EWOULDBLOCK) {
                ALOGE("error reading rfkill events: %s", strerror(errno));
            }
            break;
        }

        if (event.op == RFKILL_OP_ADD && event.type == RFKILL_TYPE_BLUETOOTH) {
            rfkill_bt_index_ = static_cast<int>(event.idx);
            rfkill_fd_ = fd;
            return 0;
        }
    }

    ::close(fd);
    return -1;
}

int NetBluetoothMgmt::rfkill(int block) {
    if (rfkill_fd_ == -1) {
        openRfkill();
    }

    if (rfkill_fd_ == -1) {
        ALOGE("rfkill unavailable");
        return -1;
    }

    struct rfkill_event event = {
            .idx = static_cast<uint32_t>(rfkill_bt_index_),
            .type = RFKILL_TYPE_BLUETOOTH,
            .op = RFKILL_OP_CHANGE,
            .soft = static_cast<uint8_t>(block),
            .hard = 0,
    };

    if (write(rfkill_fd_, &event, sizeof(event)) < 0) {
        ALOGE("error writing rfkill command: %s", strerror(errno));
        return -1;
    }

    return 0;
}

int NetBluetoothMgmt::openHci(int hci_interface) {
    for (int attempt = 0; attempt < kOpenHciMaxAttempts; ++attempt) {
        if (attempt > 0) {
            ALOGW("retrying hci interface %d bringup (attempt %d/%d)", hci_interface, attempt + 1,
                  kOpenHciMaxAttempts);
            rfkill(1);
            std::this_thread::sleep_for(std::chrono::milliseconds(kPowerCycleDelayMs));
        }

        rfkill(0);

        int hci = waitHciDev(hci_interface, kWaitHciTimeoutMs);
        if (hci < 0) {
            continue;
        }

        int fd = socket(AF_BLUETOOTH, SOCK_RAW | SOCK_CLOEXEC, BTPROTO_HCI);
        if (fd < 0) {
            ALOGE("unable to open raw bluetooth socket: %s", strerror(errno));
            continue;
        }

        struct sockaddr_hci hci_addr = {
                .hci_family = AF_BLUETOOTH,
                .hci_dev = static_cast<uint16_t>(hci),
                .hci_channel = HCI_CHANNEL_USER,
        };

        if (bind(fd, reinterpret_cast<struct sockaddr*>(&hci_addr), sizeof(hci_addr)) < 0) {
            ALOGE("unable to bind bluetooth user channel (attempt %d): %s", attempt + 1,
                  strerror(errno));
            ::close(fd);
            continue;
        }

        ALOGI("hci interface %d ready", hci);
        bt_fd_ = fd;
        return fd;
    }

    rfkill(1);
    return -1;
}

void NetBluetoothMgmt::closeHci() {
    if (bt_fd_ >= 0) {
        ::close(bt_fd_);
        bt_fd_ = -1;
    }

    rfkill(1);
}

}  // namespace aidl::android::hardware::bluetooth::impl
