/*
 * SPDX-FileCopyrightText: 2026 The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#include <cutils/properties.h>
#include <math/mat3.h>
#include <algorithm>
#include <cstdio>
#include <ui/ColorSpace.h>

#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <utility>
#include <vector>

#include "backend/BackendDisplayCapabilities.h"
#include "backend/BackendManager.h"
#include "backend/GenericBackend.h"
#include "compositor/DisplayInfo.h"
#include "compositor/LayerToPlaneJoiningPlan.h"
#include "drm/AtomicCommitSink.h"
#include "drm/AtomicStateManager.h"
#include "drm/CommitStatus.h"
#include "drm/DrmConnector.h"
#include "drm/DrmDisplayPipeline.h"
#include "utils/ColorUtil.h"

namespace android::drm_hwcomposer {
namespace {

struct InternalPipelineRegistry {
  std::mutex mutex;
  std::set<AtomicStateManager *> internal_managers;

  void Register(AtomicStateManager *mgr) {
    if (!mgr) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex);
    internal_managers.insert(mgr);
  }

  bool Contains(AtomicStateManager *mgr) {
    std::lock_guard<std::mutex> lock(mutex);
    return internal_managers.count(mgr) != 0;
  }
};

std::shared_ptr<const HalColorTransformMatrix> Mat3ToHalCtmPtr(
    const android::mat3 &m) {
  HalColorTransformMatrix out = kIdentityMatrix;
  for (int col = 0; col < 3; ++col) {
    for (int row = 0; row < 3; ++row) {
      out[(col * 4) + row] = m[col][row];
    }
  }
  return std::make_shared<const HalColorTransformMatrix>(out);
}

const std::shared_ptr<const HalColorTransformMatrix> &
GetSrgbToDisplayP3CtmPtr() {
  static const auto kPtr = Mat3ToHalCtmPtr(
      android::ColorSpaceConnector(android::ColorSpace::sRGB(),
                                   android::ColorSpace::DisplayP3())
          .getTransform());
  return kPtr;
}

const std::shared_ptr<const HalColorTransformMatrix> &
GetBt2020ToDisplayP3CtmPtr() {
  static const auto kPtr = Mat3ToHalCtmPtr(
      android::ColorSpaceConnector(android::ColorSpace::BT2020(),
                                   android::ColorSpace::DisplayP3())
          .getTransform());
  return kPtr;
}

/*
 * HwcDisplay::SetColorTransformMatrix pre-linearizes the framework's non-linear
 * colorTransform (e.g. Night Light, Extra Dim) using ToColorGamut(mode).getEOTF(),
 * where upstream ColorUtil maps kDciP3 -> SMPTE DCIP3 (gamma 2.6) and
 * kDefault/kBt709 -> Rec.709 (0.081 toe, 1/0.45 gamma), whereas msm_dpu DSPP
 * executes linear-light CTM framed by IEC 61966-2-1 sRGB EOTF/OETF LUTs.
 * Invert the mode-dependent EOTF back to the original non-linear entries and
 * re-apply exact sRGB EOTF so DEVICE and SkiaRenderEngine CLIENT paths match.
 */
std::shared_ptr<const HalColorTransformMatrix> NormalizeToSrgbLinearCtm(
    const HalColorTransformMatrix &in, HwcColorspace linearized_cs) {
  if (linearized_cs == HwcColorspace::kBt601) {
    return std::make_shared<const HalColorTransformMatrix>(in);
  }

  const auto &srgb_eotf = android::ColorSpace::sRGB().getEOTF();
  android::ColorSpace::transfer_function inv_eotf;
  switch (linearized_cs) {
    case HwcColorspace::kDciP3:
      inv_eotf = android::ColorSpace::DCIP3().getOETF();
      break;
    case HwcColorspace::kBt2020:
      inv_eotf = android::ColorSpace::BT2020().getOETF();
      break;
    case HwcColorspace::kBt709:
    case HwcColorspace::kDefault:
      inv_eotf = android::ColorSpace::BT709().getOETF();
      break;
    case HwcColorspace::kBt601:
      return std::make_shared<const HalColorTransformMatrix>(in);
  }

  HalColorTransformMatrix out = in;
  for (int col = 0; col < 3; ++col) {
    for (int row = 0; row < 3; ++row) {
      const int idx = (col * 4) + row;
      out[idx] = srgb_eotf(inv_eotf(in[idx]));
    }
  }
  return std::make_shared<const HalColorTransformMatrix>(out);
}


std::shared_ptr<const HalColorTransformMatrix> GetLiveDisplayCtmPtr() {
  char rgb_buf[PROPERTY_VALUE_MAX] = {};
  char read_buf[PROPERTY_VALUE_MAX] = {};
  property_get("persist.vendor.livedisplay.rgb", rgb_buf, "32768 32768 32768");
  property_get("persist.vendor.livedisplay.reading", read_buf, "0");

  int r = 32768, g = 32768, b = 32768;
  std::sscanf(rgb_buf, "%d %d %d", &r, &g, &b);
  r = std::clamp(r, 3276, 32768);
  g = std::clamp(g, 3276, 32768);
  b = std::clamp(b, 3276, 32768);
  const bool reading = (read_buf[0] == '1' || read_buf[0] == 't');

  if (r == 32768 && g == 32768 && b == 32768 && !reading) {
    return nullptr;
  }

  const auto &srgb_eotf = android::ColorSpace::sRGB().getEOTF();
  const float lr = srgb_eotf(static_cast<float>(r) / 32768.0f);
  const float lg = srgb_eotf(static_cast<float>(g) / 32768.0f);
  const float lb = srgb_eotf(static_cast<float>(b) / 32768.0f);

  // Column-major android::mat3: m[col][row]
  android::mat3 m(1.0f);
  if (reading) {
    // CIE BT.709 linear-light luminance grayscale matrix
    constexpr float kWr = 0.2126f;
    constexpr float kWg = 0.7152f;
    constexpr float kWb = 0.0722f;
    m[0][0] = kWr * lr; m[0][1] = kWr * lg; m[0][2] = kWr * lb;
    m[1][0] = kWg * lr; m[1][1] = kWg * lg; m[1][2] = kWg * lb;
    m[2][0] = kWb * lr; m[2][1] = kWb * lg; m[2][2] = kWb * lb;
  } else {
    m[0][0] = lr;
    m[1][1] = lg;
    m[2][2] = lb;
  }
  return Mat3ToHalCtmPtr(m);
}

class MsmDpuDisplayCapabilities : public BackendDisplayCapabilities {
 public:
  std::optional<std::vector<ColorMode>> GetColorModeOverrides() const override {
    return std::vector<ColorMode>{
        ColorMode::kNative,
        ColorMode::kSrgb,
        ColorMode::kDisplayP3,
    };
  }
};

class MsmDpuCommitSink : public AtomicCommitSink {
 public:
  MsmDpuCommitSink(std::unique_ptr<AtomicCommitSink> inner,
                   std::shared_ptr<InternalPipelineRegistry> registry)
      : inner_(std::move(inner)), registry_(std::move(registry)) {
  }

  CommitStatus TestAtomicCommit(
      const std::vector<std::pair<AtomicStateManager *, AtomicCommitArgs>>
          &args) const override {
    auto adjusted = AdjustArgs(args);
    return inner_->TestAtomicCommit(adjusted);
  }

  CommitStatusOr<
      std::vector<std::pair<AtomicStateManager *, AtomicCommitResult>>>
  ExecuteAtomicCommit(
      const std::vector<std::pair<AtomicStateManager *, AtomicCommitArgs>>
          &args) override {
    auto adjusted = AdjustArgs(args);
    return inner_->ExecuteAtomicCommit(adjusted);
  }

 private:
  std::vector<std::pair<AtomicStateManager *, AtomicCommitArgs>> AdjustArgs(
      const std::vector<std::pair<AtomicStateManager *, AtomicCommitArgs>>
          &args) const {
    auto out = args;
    for (auto &[mgr, arg] : out) {
      if (registry_ && registry_->Contains(mgr)) {
        AdjustInternalCommitArg(arg);
      }
    }
    return out;
  }

  void AdjustInternalCommitArg(AtomicCommitArgs &arg) const {
    if (!arg.colorspace.has_value()) {
      return;
    }

    const HwcColorspace mode_cs = *arg.colorspace;
    const bool has_layers =
        arg.composition && !arg.composition->plan.empty();
    const HwcColorspace layer_cs =
        has_layers ? arg.composition->plan.front().layer.colorspace
                   : HwcColorspace::kDefault;

    std::shared_ptr<const HalColorTransformMatrix> norm_ctm;
    if (!arg.color_matrix || arg.color_matrix == GetIdentityCtmPtr()) {
      norm_ctm = GetIdentityCtmPtr();
    } else if (arg.color_matrix == GetBoostedCTMPtr()) {
      norm_ctm = GetBoostedCTMPtr();
    } else {
      std::lock_guard<std::mutex> lock(mutex_);
      if (arg.color_matrix.get() != cached_ctm_ptr_) {
        cached_ctm_ptr_ = arg.color_matrix.get();
        cached_norm_ctm_ = NormalizeToSrgbLinearCtm(*arg.color_matrix, mode_cs);
      }
      norm_ctm = cached_norm_ctm_;
    }

    // Physical internal OLED panel native gamut is Display P3 (CIE D65, sRGB EOTF).
    std::shared_ptr<const HalColorTransformMatrix> gamut_ctm =
        GetIdentityCtmPtr();
    if (mode_cs != HwcColorspace::kDefault && has_layers) {
      switch (layer_cs) {
        case HwcColorspace::kDciP3:
          gamut_ctm = GetIdentityCtmPtr();
          break;
        case HwcColorspace::kBt2020:
          gamut_ctm = GetBt2020ToDisplayP3CtmPtr();
          break;
        case HwcColorspace::kBt601:
        case HwcColorspace::kBt709:
        case HwcColorspace::kDefault:
          gamut_ctm = GetSrgbToDisplayP3CtmPtr();
          break;
      }
    }

    if (mode_cs == HwcColorspace::kDciP3) {
      // In DISPLAY_P3 composition, SkiaRenderEngine converts layer gamut to
      // Display P3 first and applies colorTransform in Display P3 second.
      arg.color_matrix = ColorUtil::Multiply(norm_ctm, gamut_ctm);
    } else {
      // In sRGB composition, SkiaRenderEngine applies colorTransform in sRGB
      // first, followed by sRGB -> Display P3 panel gamut mapping.
      arg.color_matrix = ColorUtil::Multiply(gamut_ctm, norm_ctm);
    }

    if (auto ld_ctm = GetLiveDisplayCtmPtr()) {
      arg.color_matrix = ColorUtil::Multiply(ld_ctm, arg.color_matrix);
    }

    // Match arg.colorspace to layer_cs so DrmAtomicStateManager::SetCtmIfNeeded
    // forwards arg.color_matrix verbatim without invoking SMPTE DCIP3().
    arg.colorspace = layer_cs;
  }

  std::unique_ptr<AtomicCommitSink> inner_;
  std::shared_ptr<InternalPipelineRegistry> registry_;
  mutable std::mutex mutex_;
  mutable const HalColorTransformMatrix *cached_ctm_ptr_ = nullptr;
  mutable std::shared_ptr<const HalColorTransformMatrix> cached_norm_ctm_ =
      GetIdentityCtmPtr();
};

class MsmDpuBackend : public GenericBackend {
 public:
  explicit MsmDpuBackend(DrmDevice &drm)
      : GenericBackend(drm),
        registry_(std::make_shared<InternalPipelineRegistry>()) {
  }

  std::unique_ptr<DrmDisplayPipeline> CreatePipeline(
      DrmConnector &connector) override {
    auto pipeline = GenericBackend::CreatePipeline(connector);
    if (pipeline && connector.IsInternal()) {
      pipeline->capabilities = std::make_unique<MsmDpuDisplayCapabilities>();
      registry_->Register(pipeline->atomic_state_manager.get());
    }
    return pipeline;
  }

  std::unique_ptr<AtomicCommitSink> CreateAtomicCommitSink() override {
    return std::make_unique<MsmDpuCommitSink>(
        GenericBackend::CreateAtomicCommitSink(), registry_);
  }

 private:
  std::shared_ptr<InternalPipelineRegistry> registry_;
};

const BackendManager::RegisterBackend<MsmDpuBackend> kRegisterMsm("msm");

}  // namespace
}  // namespace android::drm_hwcomposer
