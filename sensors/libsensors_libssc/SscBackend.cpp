/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#define LOG_TAG "MainlineSensorsSsc"

#include "SscBackend.h"

#include <android-base/logging.h>
#include <android-base/strings.h>
#include <libsensors_common/SensorEvents.h>
#include <libsensors_common/Settings.h>

#include <linux/qrtr.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstring>
#include <thread>

namespace aidl::android::hardware::sensors::mainline {

namespace {

constexpr int kDiscoveryRetryMs = 1000;
constexpr uint32_t kQmiServiceSsc = 0x190;

const SscSensorKind kAllKinds[] = {
        SscSensorKind::kAccelerometer, SscSensorKind::kGyroscope, SscSensorKind::kMagnetometer,
        SscSensorKind::kLight,         SscSensorKind::kProximity, SscSensorKind::kCompass,
};

std::vector<SscSensorKind> ConfiguredKinds() {
    std::vector<SscSensorKind> kinds;
    std::string configured = Settings::Get().GetString("ssc.sensors", "");
    if (configured.empty()) {
        kinds.assign(std::begin(kAllKinds), std::end(kAllKinds));
        return kinds;
    }
    for (const auto& token : ::android::base::Split(configured, ",")) {
        std::string name = ::android::base::Trim(token);
        bool found = false;
        for (SscSensorKind kind : kAllKinds) {
            if (::android::base::EqualsIgnoreCase(name, SscSensorKindName(kind))) {
                kinds.push_back(kind);
                found = true;
                break;
            }
        }
        if (!found && !name.empty()) {
            LOG(WARNING) << "ssc.sensors: unknown sensor kind '" << name << "'";
        }
    }
    return kinds;
}

}  // namespace

DEFINE_SENSOR_BACKEND(SscBackend, 0)

SscBackend::SscBackend() = default;

SscBackend::~SscBackend() {
    Deinitialize();
}

std::string SscBackend::GetName() const {
    return "ssc";
}

void SscBackend::OnEvent(const Event& event, bool wakeup) {
    // Runs on the GLib worker thread. post_events_ is only written while the
    // worker is stopped, so no lock is needed here; taking mutex_ would
    // deadlock with Activate(), which holds it while waiting for the worker.
    if (paused_.load() || !post_events_) {
        return;
    }
    post_events_({event}, wakeup);
}

void SscBackend::DiscoverSensors() {
    // Runs on the GLib worker thread. The sensor DSP may still be booting
    // when the HAL starts; optionally keep trying for a while.
    const int64_t wait_ms = Settings::Get().GetInt("ssc.discovery_wait_ms", 0);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(wait_ms);
    std::vector<SscSensorKind> kinds = ConfiguredKinds();

    while (true) {
        for (SscSensorKind kind : kinds) {
            bool already = false;
            for (const auto& [handle, sensor] : sensors_) {
                if (sensor->GetKind() == kind) already = true;
            }
            if (already) {
                continue;
            }
            std::unique_ptr<SscSensor> sensor = SscSensor::Create(kind, next_handle_);
            if (!sensor) {
                continue;
            }
            next_handle_++;
            sensor->SetCallback(
                    [this](const Event& event, bool wakeup) { OnEvent(event, wakeup); });
            LOG(INFO) << "SSC sensor discovered: " << sensor->Describe();
            sensors_[sensor->GetHandle()] = std::move(sensor);
        }
        if (sensors_.size() == kinds.size() || std::chrono::steady_clock::now() >= deadline) {
            break;
        }
        LOG(INFO) << "Waiting for the sensor DSP (" << sensors_.size() << "/" << kinds.size()
                  << " sensors found)";
        std::this_thread::sleep_for(std::chrono::milliseconds(kDiscoveryRetryMs));
    }
}

int32_t SscBackend::Initialize(const PostEventsCallback& callback) {
    post_events_ = callback;
    worker_.Start();
    worker_.Invoke([this]() {
        DiscoverSensors();
        if (!sensors_.empty()) {
            StartQrtrWatch();
        }
        return 0;
    });
    std::lock_guard<std::mutex> lock(mutex_);
    LOG(INFO) << "SSC backend initialized with " << sensors_.size() << " sensor(s)";
    if (sensors_.empty()) {
        worker_.Stop();
    }
    return 0;
}

void SscBackend::Deinitialize() {
    if (worker_.IsRunning()) {
        worker_.Invoke([this]() {
            StopQrtrWatch();
            for (auto& [handle, sensor] : sensors_) {
                if (sensor->IsActive()) {
                    sensor->Activate(false);
                }
            }
            // GObjects must be released on the thread owning the main context.
            sensors_.clear();
            return 0;
        });
        worker_.Stop();
    }
    // Leave a clean slate: Initialize() may be called again to retry
    // discovery while the frontend waits for late sensors.
    std::lock_guard<std::mutex> lock(mutex_);
    sensors_.clear();
    next_handle_ = 1;
    post_events_ = nullptr;
    LOG(INFO) << "SSC backend deinitialized";
}

void SscBackend::StartQrtrWatch() {
    if (qrtr_fd_ >= 0) {
        return;
    }
    int fd = socket(AF_QIPCRTR, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (fd < 0) {
        LOG(WARNING) << "Failed to open QRTR monitor socket: " << strerror(errno);
        return;
    }
    struct sockaddr_qrtr addr = {};
    socklen_t addr_len = sizeof(addr);
    if (getsockname(fd, reinterpret_cast<struct sockaddr*>(&addr), &addr_len) < 0 ||
        addr_len != sizeof(addr)) {
        LOG(WARNING) << "Failed to query QRTR monitor socket address: " << strerror(errno);
        close(fd);
        return;
    }
    addr.sq_port = QRTR_PORT_CTRL;

    struct qrtr_ctrl_pkt pkt = {};
    pkt.cmd = GUINT32_TO_LE(QRTR_TYPE_NEW_LOOKUP);
    pkt.server.service = GUINT32_TO_LE(kQmiServiceSsc);
    if (sendto(fd, &pkt, sizeof(pkt), 0, reinterpret_cast<const struct sockaddr*>(&addr),
               sizeof(addr)) < 0) {
        LOG(WARNING) << "Failed to register QRTR SSC service lookup: " << strerror(errno);
        close(fd);
        return;
    }

    qrtr_fd_ = fd;
    ssc_server_lost_ = false;
    GIOChannel* channel = g_io_channel_unix_new(qrtr_fd_);
    qrtr_watch_id_ = g_io_add_watch(
            channel, static_cast<GIOCondition>(G_IO_IN | G_IO_HUP | G_IO_ERR), OnQrtrEvent, this);
    g_io_channel_unref(channel);
    LOG(INFO) << "Monitoring QRTR SSC service (0x190) for SLPI restarts";
}

void SscBackend::StopQrtrWatch() {
    if (qrtr_reconnect_idle_id_ != 0) {
        g_source_remove(qrtr_reconnect_idle_id_);
        qrtr_reconnect_idle_id_ = 0;
    }
    if (qrtr_watch_id_ != 0) {
        g_source_remove(qrtr_watch_id_);
        qrtr_watch_id_ = 0;
    }
    if (qrtr_fd_ >= 0) {
        close(qrtr_fd_);
        qrtr_fd_ = -1;
    }
    ssc_server_lost_ = false;
    reconnecting_ = false;
}

gboolean SscBackend::OnQrtrReconnectIdle(gpointer user_data) {
    auto* self = static_cast<SscBackend*>(user_data);
    self->qrtr_reconnect_idle_id_ = 0;
    if (!self->ssc_server_lost_ || self->reconnecting_) {
        return G_SOURCE_REMOVE;
    }
    self->ssc_server_lost_ = false;
    self->reconnecting_ = true;
    for (auto& [handle, sensor] : self->sensors_) {
        sensor->ReconnectIfActive();
    }
    self->reconnecting_ = false;
    return G_SOURCE_REMOVE;
}

gboolean SscBackend::OnQrtrEvent(GIOChannel* /* source */, GIOCondition condition,
                                 gpointer user_data) {
    auto* self = static_cast<SscBackend*>(user_data);
    if (condition & (G_IO_HUP | G_IO_ERR)) {
        LOG(WARNING) << "QRTR monitor channel closed unexpectedly";
        self->qrtr_watch_id_ = 0;
        if (self->qrtr_fd_ >= 0) {
            close(self->qrtr_fd_);
            self->qrtr_fd_ = -1;
        }
        return G_SOURCE_REMOVE;
    }
    self->HandleQrtrReadable();
    return G_SOURCE_CONTINUE;
}

void SscBackend::HandleQrtrReadable() {
    struct qrtr_ctrl_pkt pkt = {};
    while (qrtr_fd_ >= 0) {
        ssize_t n = recv(qrtr_fd_, &pkt, sizeof(pkt), MSG_DONTWAIT);
        if (n < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                break;
            }
            LOG(WARNING) << "QRTR monitor recv failed: " << strerror(errno);
            break;
        }
        if (static_cast<size_t>(n) < sizeof(pkt)) {
            continue;
        }
        const uint32_t cmd = GUINT32_FROM_LE(pkt.cmd);
        const uint32_t service = GUINT32_FROM_LE(pkt.server.service);
        const uint32_t node = GUINT32_FROM_LE(pkt.server.node);
        const uint32_t port = GUINT32_FROM_LE(pkt.server.port);

        if (cmd == QRTR_TYPE_DEL_SERVER && service == kQmiServiceSsc) {
            LOG(WARNING) << "QRTR SSC service disappeared (node=" << node << " port=" << port
                         << "), marking sensors for reconnect";
            ssc_server_lost_ = true;
            for (auto& [handle, sensor] : sensors_) {
                sensor->MarkServerLost();
            }
        } else if (cmd == QRTR_TYPE_NEW_SERVER && service == kQmiServiceSsc &&
                   (node != 0 || port != 0)) {
            if (ssc_server_lost_ && !reconnecting_ && qrtr_reconnect_idle_id_ == 0) {
                LOG(INFO) << "QRTR SSC service reappeared (node=" << node << " port=" << port
                          << "), scheduling active sensor reconnect";
                qrtr_reconnect_idle_id_ = g_idle_add(OnQrtrReconnectIdle, this);
            }
        }
    }
}

std::vector<SensorInfo> SscBackend::GetSensorsList() {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<SensorInfo> list;
    for (const auto& [handle, sensor] : sensors_) {
        list.push_back(sensor->GetInfo());
    }
    return list;
}

SscSensor* SscBackend::FindSensor(int32_t handle) {
    auto it = sensors_.find(handle);
    return it == sensors_.end() ? nullptr : it->second.get();
}

int32_t SscBackend::Activate(int32_t sensor_handle, bool enabled) {
    std::lock_guard<std::mutex> lock(mutex_);
    SscSensor* sensor = FindSensor(sensor_handle);
    if (sensor == nullptr) {
        return -EINVAL;
    }
    int32_t ret = worker_.Invoke([sensor, enabled]() { return sensor->Activate(enabled); });
    LOG(INFO) << "SSC sensor " << sensor_handle << (enabled ? " activated" : " deactivated")
              << " -> " << ret;
    return ret;
}

int32_t SscBackend::Batch(int32_t sensor_handle, int64_t sampling_period_ns,
                          int64_t /* max_report_latency_ns */) {
    std::lock_guard<std::mutex> lock(mutex_);
    SscSensor* sensor = FindSensor(sensor_handle);
    if (sensor == nullptr) {
        return -EINVAL;
    }
    // The DSP rate is fixed; the requested period is honoured by decimation.
    sensor->SetPeriodNs(sampling_period_ns);
    LOG(DEBUG) << "SSC sensor " << sensor_handle << " period " << sampling_period_ns / 1000
               << " us";
    return 0;
}

int32_t SscBackend::Flush(int32_t sensor_handle) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (FindSensor(sensor_handle) == nullptr) {
        return -EINVAL;
    }
    return kFlushHandledByFrontend;
}

int32_t SscBackend::SetOperationMode(OperationMode mode) {
    paused_.store(mode != OperationMode::NORMAL);
    LOG(INFO) << "SSC backend operation mode " << toString(mode);
    return 0;
}

}  // namespace aidl::android::hardware::sensors::mainline
