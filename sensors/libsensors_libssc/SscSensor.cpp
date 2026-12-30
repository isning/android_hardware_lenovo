/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#define LOG_TAG "MainlineSensorsSsc"

#include "SscSensor.h"

#include <android-base/logging.h>
#include <android-base/stringprintf.h>
#include <libsensors_common/SensorEvents.h>
#include <libsensors_common/SensorTypes.h>
#include <libsensors_common/Settings.h>

#include <libssc-sensor-magnetometer.h>
#include <libssc.h>

#include <algorithm>
#include <cerrno>

namespace aidl::android::hardware::sensors::mainline {

namespace {

constexpr int64_t kDefaultPeriodNs = 100LL * 1000 * 1000;
constexpr int32_t kOneSecondUs = 1000 * 1000;
// The DSP streams at its fixed rate; do not advertise faster than this.
constexpr int32_t kMinDelayFloorUs = 5000;
constexpr float kProximityNearCm = 0.0f;
constexpr float kProximityFarCm = 5.0f;
constexpr guint kReconnectRetryMs = 250;
constexpr uint32_t kMaxReconnectAttempts = 60;

struct KindInfo {
    SscSensorKind kind;
    const char* name;
    SensorType android_type;
};

const KindInfo kKinds[] = {
        {SscSensorKind::kAccelerometer, "accel", SensorType::ACCELEROMETER},
        {SscSensorKind::kGyroscope, "gyro", SensorType::GYROSCOPE},
        {SscSensorKind::kMagnetometer, "magn", SensorType::MAGNETIC_FIELD},
        {SscSensorKind::kLight, "light", SensorType::LIGHT},
        {SscSensorKind::kProximity, "proximity", SensorType::PROXIMITY},
        // libssc reduces the DSP rotation vector to an azimuth in degrees;
        // ORIENTATION (azimuth, pitch, roll) is the closest Android type.
        {SscSensorKind::kCompass, "compass", SensorType::ORIENTATION},
};

const KindInfo& GetKindInfo(SscSensorKind kind) {
    for (const auto& info : kKinds) {
        if (info.kind == kind) {
            return info;
        }
    }
    return kKinds[0];
}

std::string ReadStringProperty(GObject* object, const char* name) {
    gchar* value = nullptr;
    g_object_get(object, name, &value, nullptr);
    std::string result = value != nullptr ? value : "";
    g_free(value);
    return result;
}

float ReadFloatProperty(GObject* object, const char* name) {
    gfloat value = 0.0f;
    g_object_get(object, name, &value, nullptr);
    return value;
}

std::string ErrorMessage(GError* error) {
    return error != nullptr && error->message != nullptr ? error->message : "unknown error";
}

SSCSensor* CreateSscObject(SscSensorKind kind, GError** error) {
    switch (kind) {
        case SscSensorKind::kAccelerometer:
            return SSC_SENSOR(ssc_sensor_accelerometer_new_sync(nullptr, error));
        case SscSensorKind::kGyroscope:
            return SSC_SENSOR(ssc_sensor_gyroscope_new_sync(nullptr, error));
        case SscSensorKind::kMagnetometer:
            return SSC_SENSOR(ssc_sensor_magnetometer_new_sync(nullptr, error));
        case SscSensorKind::kLight:
            return SSC_SENSOR(ssc_sensor_light_new_sync(nullptr, error));
        case SscSensorKind::kProximity:
            return SSC_SENSOR(ssc_sensor_proximity_new_sync(nullptr, error));
        case SscSensorKind::kCompass:
            return SSC_SENSOR(ssc_sensor_compass_new_sync(nullptr, error));
    }
    return nullptr;
}

gboolean OpenSscObject(SscSensorKind kind, SSCSensor* sensor, GError** error) {
    switch (kind) {
        case SscSensorKind::kAccelerometer:
            return ssc_sensor_accelerometer_open_sync(SSC_SENSOR_ACCELEROMETER(sensor), nullptr,
                                                      error);
        case SscSensorKind::kGyroscope:
            return ssc_sensor_gyroscope_open_sync(SSC_SENSOR_GYROSCOPE(sensor), nullptr, error);
        case SscSensorKind::kMagnetometer:
            return ssc_sensor_magnetometer_open_sync(SSC_SENSOR_MAGNETOMETER(sensor), nullptr,
                                                     error);
        case SscSensorKind::kLight:
            return ssc_sensor_light_open_sync(SSC_SENSOR_LIGHT(sensor), nullptr, error);
        case SscSensorKind::kProximity:
            return ssc_sensor_proximity_open_sync(SSC_SENSOR_PROXIMITY(sensor), nullptr, error);
        case SscSensorKind::kCompass:
            return ssc_sensor_compass_open_sync(SSC_SENSOR_COMPASS(sensor), nullptr, error);
    }
    return FALSE;
}

void ReleaseSscObject(SSCSensor* sensor) {
    if (sensor == nullptr) {
        return;
    }
    // Upstream libssc subclasses (e.g. SSCSensorLight) leak a reference to their
    // SSCClient in open() and leave a raw-pointer "report" signal handler attached
    // if close() was skipped across an SLPI restart. Disconnect any handlers keyed
    // on `sensor` before dropping our reference.
    GObject* client = nullptr;
    g_object_get(G_OBJECT(sensor), SSC_SENSOR_CLIENT, &client, nullptr);
    if (client != nullptr) {
        g_signal_handlers_disconnect_by_data(client, sensor);
        g_object_unref(client);
    }
    g_object_unref(sensor);
}

}  // namespace

const char* SscSensorKindName(SscSensorKind kind) {
    return GetKindInfo(kind).name;
}

SscSensor::SscSensor(SscSensorKind kind, int32_t handle, SSCSensor* sensor)
    : kind_(kind), sensor_(sensor), period_ns_(kDefaultPeriodNs) {
    info_.sensorHandle = handle;
    info_.type = GetKindInfo(kind).android_type;
    config_key_ = std::string("ssc.") + GetKindInfo(kind).name;
    DeriveSensorInfo();
}

SscSensor::~SscSensor() {
    active_.store(false);
    CancelRetryTimer();
    Disconnect();
    if (sensor_ != nullptr) {
        ReleaseSscObject(sensor_);
    }
}

std::unique_ptr<SscSensor> SscSensor::Create(SscSensorKind kind, int32_t handle) {
    GError* error = nullptr;
    SSCSensor* sensor = CreateSscObject(kind, &error);
    if (sensor == nullptr) {
        LOG(INFO) << "SSC " << SscSensorKindName(kind) << " not available: " << ErrorMessage(error);
        g_clear_error(&error);
        return nullptr;
    }
    return std::unique_ptr<SscSensor>(new SscSensor(kind, handle, sensor));
}

void SscSensor::DeriveSensorInfo() {
    ApplySensorTypeDefaults(&info_);
    info_.version = 1;

    GObject* object = G_OBJECT(sensor_);
    const std::string name = ReadStringProperty(object, SSC_SENSOR_NAME);
    const std::string vendor = ReadStringProperty(object, SSC_SENSOR_VENDOR);
    const float sample_rate = ReadFloatProperty(object, SSC_SENSOR_SAMPLE_RATE);

    auto traits = GetSensorTypeTraits(info_.type);
    const std::string label = traits ? std::string(traits->label) : toString(info_.type);
    info_.name = name.empty() ? "SSC " + label : name + " " + label;
    info_.vendor = vendor.empty() ? "Qualcomm" : vendor;

    if (GetReportingMode(info_.flags) == ReportingMode::kContinuous) {
        // The DSP streams at one fixed rate; slower rates are obtained by
        // decimation in this backend.
        if (sample_rate > 0.0f) {
            info_.minDelayUs =
                    std::max(static_cast<int32_t>(1.0e6f / sample_rate), kMinDelayFloorUs);
        }
        info_.maxDelayUs = std::max(kOneSecondUs, info_.minDelayUs);
    }
    if (kind_ == SscSensorKind::kProximity) {
        info_.maxRange = kProximityFarCm;
        info_.resolution = kProximityFarCm;
    }
    if (kind_ == SscSensorKind::kCompass) {
        info_.maxRange = 360.0f;
        info_.resolution = 1.0f;
    }

    // Optional configuration overrides.
    Settings& settings = Settings::Get();
    auto name_override = settings.GetString(config_key_ + ".name");
    if (name_override.has_value() && !name_override->empty()) info_.name = *name_override;
    auto vendor_override = settings.GetString(config_key_ + ".vendor");
    if (vendor_override.has_value() && !vendor_override->empty()) {
        info_.vendor = *vendor_override;
    }
    auto power = settings.GetDouble(config_key_ + ".power");
    if (power.has_value() && *power >= 0.0) info_.power = static_cast<float>(*power);
    auto max_range = settings.GetDouble(config_key_ + ".max_range");
    if (max_range.has_value() && *max_range > 0.0) info_.maxRange = static_cast<float>(*max_range);
    auto resolution = settings.GetDouble(config_key_ + ".resolution");
    if (resolution.has_value() && *resolution > 0.0) {
        info_.resolution = static_cast<float>(*resolution);
    }
    auto min_delay = settings.GetInt(config_key_ + ".min_delay_us");
    if (min_delay.has_value()) info_.minDelayUs = static_cast<int32_t>(*min_delay);
    auto max_delay = settings.GetInt(config_key_ + ".max_delay_us");
    if (max_delay.has_value()) info_.maxDelayUs = static_cast<int32_t>(*max_delay);
    auto wake_up = settings.GetBool(config_key_ + ".wake_up");
    if (wake_up.has_value()) {
        if (*wake_up) {
            info_.flags |= SensorInfo::SENSOR_FLAG_BITS_WAKE_UP;
        } else {
            info_.flags &= ~SensorInfo::SENSOR_FLAG_BITS_WAKE_UP;
        }
    }
    // libssc already applies the mount matrix reported by the DSP; this one is
    // applied on top for boards where that matrix is wrong.
    auto matrix_text = settings.GetString(config_key_ + ".mount_matrix");
    if (matrix_text.has_value()) {
        auto matrix = MountMatrix::Parse(*matrix_text);
        if (matrix.has_value()) {
            extra_mount_matrix_ = *matrix;
            LOG(INFO) << info_.name << ": extra mount matrix [" << matrix->ToString() << "]";
        } else {
            LOG(WARNING) << info_.name << ": invalid " << config_key_ << ".mount_matrix '"
                         << *matrix_text << "'";
        }
    }

    LOG(INFO) << "SSC " << SscSensorKindName(kind_) << ": name='" << name << "' vendor='" << vendor
              << "' sample_rate=" << sample_rate << " Hz";
}

void SscSensor::SetPeriodNs(int64_t period_ns) {
    period_ns_.store(period_ns > 0 ? period_ns : kDefaultPeriodNs);
}

void SscSensor::Connect() {
    if (signal_id_ != 0) {
        return;
    }
    switch (kind_) {
        case SscSensorKind::kAccelerometer:
        case SscSensorKind::kGyroscope:
        case SscSensorKind::kMagnetometer:
            signal_id_ = g_signal_connect(sensor_, "measurement", G_CALLBACK(OnVec3), this);
            break;
        case SscSensorKind::kLight:
        case SscSensorKind::kCompass:
            signal_id_ = g_signal_connect(sensor_, "measurement", G_CALLBACK(OnScalar), this);
            break;
        case SscSensorKind::kProximity:
            signal_id_ = g_signal_connect(sensor_, "measurement", G_CALLBACK(OnNear), this);
            break;
    }
}

void SscSensor::Disconnect() {
    if (signal_id_ != 0 && sensor_ != nullptr) {
        g_signal_handler_disconnect(sensor_, signal_id_);
    }
    signal_id_ = 0;
}

void SscSensor::ScheduleRetry() {
    if (!active_.load() || retry_timer_id_ != 0 || retry_attempts_ >= kMaxReconnectAttempts) {
        return;
    }
    retry_timer_id_ = g_timeout_add(kReconnectRetryMs, OnRetryTimer, this);
}

void SscSensor::CancelRetryTimer() {
    if (retry_timer_id_ != 0) {
        g_source_remove(retry_timer_id_);
        retry_timer_id_ = 0;
    }
    retry_attempts_ = 0;
}

gboolean SscSensor::OnRetryTimer(gpointer user_data) {
    auto* self = static_cast<SscSensor*>(user_data);
    self->retry_timer_id_ = 0;
    if (!self->active_.load()) {
        self->retry_attempts_ = 0;
        return G_SOURCE_REMOVE;
    }
    self->retry_attempts_++;
    if (!self->ReconnectIfActive() && self->active_.load()) {
        if (self->retry_attempts_ >= kMaxReconnectAttempts) {
            LOG(ERROR) << "Giving up re-opening SSC " << SscSensorKindName(self->kind_)
                       << " after " << self->retry_attempts_ << " attempts";
        }
    }
    return G_SOURCE_REMOVE;
}

void SscSensor::MarkServerLost() {
    server_lost_ = true;
    Disconnect();
    if (active_.load()) {
        retry_attempts_ = 0;
        ScheduleRetry();
    }
}

bool SscSensor::ReconnectIfActive() {
    if (!active_.load()) {
        CancelRetryTimer();
        return false;
    }
    if (reconnecting_) {
        return false;
    }
    if (!server_lost_ && sensor_ != nullptr && signal_id_ != 0) {
        CancelRetryTimer();
        return true;
    }
    reconnecting_ = true;
    Disconnect();
    GError* error = nullptr;
    SSCSensor* fresh = CreateSscObject(kind_, &error);
    if (fresh == nullptr) {
        LOG(WARNING) << "Deferred recreate of SSC " << SscSensorKindName(kind_)
                     << " after SLPI restart: " << ErrorMessage(error);
        g_clear_error(&error);
        server_lost_ = true;
        reconnecting_ = false;
        ScheduleRetry();
        return false;
    }
    if (sensor_ != nullptr) {
        ReleaseSscObject(sensor_);
    }
    sensor_ = fresh;
    server_lost_ = false;
    last_emit_ns_ = 0;
    last_event_.reset();
    Connect();
    if (!OpenSscObject(kind_, sensor_, &error)) {
        LOG(WARNING) << "Deferred re-open of SSC " << SscSensorKindName(kind_)
                     << " after SLPI restart: " << ErrorMessage(error);
        g_clear_error(&error);
        Disconnect();
        server_lost_ = true;
        reconnecting_ = false;
        ScheduleRetry();
        return false;
    }
    CancelRetryTimer();
    reconnecting_ = false;
    LOG(INFO) << "SSC " << SscSensorKindName(kind_) << " transparently re-opened after SLPI restart";
    return true;
}

int32_t SscSensor::Activate(bool enabled) {
    if (active_.load() == enabled) {
        return 0;
    }
    GError* error = nullptr;
    gboolean ok = FALSE;
    if (enabled) {
        last_emit_ns_ = 0;
        last_event_.reset();
        bool recreate_tried = false;
        if (server_lost_ || sensor_ == nullptr) {
            Disconnect();
            recreate_tried = true;
            SSCSensor* fresh = CreateSscObject(kind_, &error);
            if (fresh != nullptr) {
                if (sensor_ != nullptr) {
                    ReleaseSscObject(sensor_);
                }
                sensor_ = fresh;
                server_lost_ = false;
            }
        }
        if (sensor_ != nullptr && !server_lost_) {
            // Connect before opening so that the first report is not missed.
            Connect();
            ok = OpenSscObject(kind_, sensor_, &error);
            if (!ok && !recreate_tried) {
                // If SLPI restarted, the cached QRTR endpoint on sensor_ is stale;
                // recreate the SSCSensor proxy preserving our sensor handle and retry.
                LOG(WARNING) << "Initial open of SSC " << SscSensorKindName(kind_)
                             << " failed (" << ErrorMessage(error)
                             << "), attempting QRTR endpoint reconnect";
                g_clear_error(&error);
                Disconnect();
                GError* recreate_err = nullptr;
                SSCSensor* fresh = CreateSscObject(kind_, &recreate_err);
                if (fresh != nullptr) {
                    ReleaseSscObject(sensor_);
                    sensor_ = fresh;
                    server_lost_ = false;
                    Connect();
                    ok = OpenSscObject(kind_, sensor_, &error);
                } else {
                    error = recreate_err;
                }
            }
        }
        if (!ok) {
            LOG(WARNING) << "Deferred open of SSC " << SscSensorKindName(kind_) << " ("
                         << ErrorMessage(error)
                         << "); arming background SSR reconnect timer";
            g_clear_error(&error);
            Disconnect();
            active_.store(true);
            server_lost_ = true;
            retry_attempts_ = 0;
            ScheduleRetry();
            return 0;
        }
        CancelRetryTimer();
        server_lost_ = false;
        active_.store(true);
        LOG(INFO) << "SSC " << SscSensorKindName(kind_) << " opened";
        return 0;
    }

    active_.store(false);
    CancelRetryTimer();
    Disconnect();
    if (server_lost_ || sensor_ == nullptr || reconnecting_) {
        LOG(INFO) << "SSC " << SscSensorKindName(kind_) << " closed locally (SLPI offline)";
        return 0;
    }
    switch (kind_) {
        case SscSensorKind::kAccelerometer:
            ok = ssc_sensor_accelerometer_close_sync(SSC_SENSOR_ACCELEROMETER(sensor_), nullptr,
                                                     &error);
            break;
        case SscSensorKind::kGyroscope:
            ok = ssc_sensor_gyroscope_close_sync(SSC_SENSOR_GYROSCOPE(sensor_), nullptr, &error);
            break;
        case SscSensorKind::kMagnetometer:
            ok = ssc_sensor_magnetometer_close_sync(SSC_SENSOR_MAGNETOMETER(sensor_), nullptr,
                                                    &error);
            break;
        case SscSensorKind::kLight:
            ok = ssc_sensor_light_close_sync(SSC_SENSOR_LIGHT(sensor_), nullptr, &error);
            break;
        case SscSensorKind::kProximity:
            ok = ssc_sensor_proximity_close_sync(SSC_SENSOR_PROXIMITY(sensor_), nullptr, &error);
            break;
        case SscSensorKind::kCompass:
            ok = ssc_sensor_compass_close_sync(SSC_SENSOR_COMPASS(sensor_), nullptr, &error);
            break;
    }
    if (!ok) {
        LOG(WARNING) << "Failed to close SSC " << SscSensorKindName(kind_) << ": "
                     << ErrorMessage(error);
        g_clear_error(&error);
    }
    LOG(INFO) << "SSC " << SscSensorKindName(kind_) << " closed";
    return 0;
}

void SscSensor::Emit(Event event) {
    if (!active_.load() || !callback_) {
        return;
    }
    if (GetReportingMode(info_.flags) == ReportingMode::kContinuous) {
        const int64_t period = period_ns_.load();
        if (last_emit_ns_ != 0 && event.timestamp - last_emit_ns_ < period - period / 10) {
            return;
        }
    } else if (last_event_.has_value() && HaveSamePayload(*last_event_, event)) {
        return;
    }
    last_emit_ns_ = event.timestamp;
    last_event_ = event;
    LOG(VERBOSE) << "SSC event: " << EventToString(event);
    callback_(event, IsWakeUpSensor(info_.flags));
}

void SscSensor::OnVec3(SSCSensor* /* sensor */, gfloat x, gfloat y, gfloat z, gpointer user_data) {
    auto* self = static_cast<SscSensor*>(user_data);
    float fx = x;
    float fy = y;
    float fz = z;
    self->extra_mount_matrix_.Apply(&fx, &fy, &fz);
    self->Emit(MakeVec3Event(self->GetHandle(), self->info_.type, GetBootTimeNs(), fx, fy, fz));
}

void SscSensor::OnScalar(SSCSensor* /* sensor */, gfloat value, gpointer user_data) {
    auto* self = static_cast<SscSensor*>(user_data);
    if (self->kind_ == SscSensorKind::kCompass) {
        // ORIENTATION: azimuth, pitch, roll. Only the azimuth is known.
        self->Emit(MakeVec3Event(self->GetHandle(), self->info_.type, GetBootTimeNs(), value, 0.0f,
                                 0.0f));
        return;
    }
    self->Emit(MakeScalarEvent(self->GetHandle(), self->info_.type, GetBootTimeNs(), value));
}

void SscSensor::OnNear(SSCSensor* /* sensor */, gboolean near, gpointer user_data) {
    auto* self = static_cast<SscSensor*>(user_data);
    self->Emit(MakeScalarEvent(self->GetHandle(), self->info_.type, GetBootTimeNs(),
                               near ? kProximityNearCm : kProximityFarCm));
}

std::string SscSensor::Describe() const {
    return ::android::base::StringPrintf("%s [ssc %s]", SensorInfoToString(info_).c_str(),
                                         SscSensorKindName(kind_));
}

}  // namespace aidl::android::hardware::sensors::mainline
