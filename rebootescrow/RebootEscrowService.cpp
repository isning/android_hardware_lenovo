//
// SPDX-FileCopyrightText: 2019 The Android Open Source Project
// SPDX-FileCopyrightText: 2026 The LineageOS Project
// SPDX-License-Identifier: Apache-2.0
//

#define LOG_TAG "android.hardware.rebootescrow-service.lenovo"

#include <fcntl.h>
#include <unistd.h>
#include <cstdint>
#include <string>
#include <vector>

#include <aidl/android/hardware/rebootescrow/BnRebootEscrow.h>
#include <android-base/file.h>
#include <android-base/logging.h>
#include <android-base/unique_fd.h>
#include <android/binder_manager.h>
#include <android/binder_process.h>

namespace {

using aidl::android::hardware::rebootescrow::BnRebootEscrow;
using android::base::unique_fd;

constexpr const char* kDevicePath = "/dev/reboot_escrow";
constexpr size_t kByteLength = 8u;
constexpr size_t kCodewordBytes = 2u;
constexpr size_t kCodewordBits = kCodewordBytes * kByteLength;
constexpr uint32_t kCodeK = kCodewordBits - 1;
constexpr uint32_t kEncodeLength = 1u << kCodeK;
constexpr size_t kKeyCodewordBytes = 2u;
constexpr size_t kKeyCodewords = kKeyCodewordBytes * kByteLength;
constexpr size_t kKeySizeInBytes = kKeyCodewords * kCodewordBytes;       // 32 B
constexpr size_t kOutputSizeBytes = kEncodeLength * kKeyCodewordBytes;   // 64 KiB

constexpr uint64_t kRngModulus = 0x7fffffffULL;
constexpr uint64_t kRngMul = 742938285ULL;
constexpr uint64_t kRngSeed = 20170705ULL;
constexpr uint64_t kRngInvMul = 1413043504ULL;
constexpr uint64_t kRngInvSeed = 1173538311ULL;

inline uint8_t ReadBit(const std::vector<uint8_t>& input, size_t bit) {
    return (input[bit >> 3] >> (bit & 7)) & 1u;
}

void CondCopy(uint32_t ctl, void* dest, const void* src, size_t len) {
    auto* cdest = reinterpret_cast<uint8_t*>(dest);
    const auto* csrc = reinterpret_cast<const uint8_t*>(src);
    for (size_t i = 0; i < len; ++i) {
        uint32_t d = cdest[i];
        uint32_t s = csrc[i];
        cdest[i] = static_cast<uint8_t>(d ^ (-ctl & (s ^ d)));
    }
}

struct CodewordWinner {
    uint16_t codeword;
    int32_t score;
};

void CopyWinner(CodewordWinner* dest, const CodewordWinner& src) {
    CondCopy(static_cast<uint32_t>(dest->score - src.score) >> 31, dest, &src,
             sizeof(CodewordWinner));
}

std::vector<uint8_t> EncodeKey(const std::vector<uint8_t>& input) {
    std::vector<uint8_t> result(kOutputSizeBytes, 0);
    uint16_t wordmatrix[kCodewordBits] = {};
    for (size_t i = 0; i < kCodewordBits; ++i) {
        uint16_t word = 0;
        for (size_t j = 0; j < kKeyCodewords; ++j) {
            word |= static_cast<uint16_t>(ReadBit(input, i + j * kCodewordBits) << j);
        }
        wordmatrix[i] = word;
    }
    uint16_t val = wordmatrix[kCodewordBits - 1];
    size_t ix = 0;
    for (size_t i = 0; i < kEncodeLength; ++i) {
        for (size_t b = 0; b < kCodewordBits; ++b) {
            if (i & (1u << b)) {
                ix ^= (1u << b);
                val ^= wordmatrix[b];
                break;
            }
        }
        result[ix * kKeyCodewordBytes] = static_cast<uint8_t>(val & 0xffu);
        result[ix * kKeyCodewordBytes + 1] = static_cast<uint8_t>(val >> 8u);
    }
    uint64_t rng_state = kRngInvSeed;
    for (size_t i = kOutputSizeBytes - 1; i > 0; --i) {
        size_t j = rng_state % (i + 1);
        std::swap(result[i], result[j]);
        rng_state = (rng_state * kRngInvMul) % kRngModulus;
    }
    return result;
}

uint16_t DecodeWord(size_t word, const std::vector<uint8_t>& encoded) {
    std::vector<int32_t> scores;
    scores.reserve(kEncodeLength);
    for (uint32_t i = 0; i < kEncodeLength; ++i) {
        scores.push_back(1 - 2 * static_cast<int32_t>(ReadBit(encoded, i * kKeyCodewords + word)));
    }
    for (uint32_t i = 0; i < kCodeK; ++i) {
        uint32_t step = 1u << i;
        for (uint32_t j = 0; j < kEncodeLength; j += 2 * step) {
            for (uint32_t k = j; k < j + step; ++k) {
                int32_t a0 = scores[k];
                int32_t a1 = scores[k + step];
                scores[k] = a0 + a1;
                scores[k + step] = a0 - a1;
            }
        }
    }
    CodewordWinner best{0, -static_cast<int32_t>(kEncodeLength + 1)};
    for (size_t i = 0; i < kEncodeLength; ++i) {
        CopyWinner(&best, CodewordWinner{static_cast<uint16_t>(i), scores[i]});
        CopyWinner(&best, CodewordWinner{static_cast<uint16_t>(i | (1u << kCodeK)), -scores[i]});
    }
    return best.codeword;
}

std::vector<uint8_t> DecodeKey(const std::vector<uint8_t>& shuffled) {
    std::vector<uint8_t> encoded(kOutputSizeBytes, 0);
    encoded[0] = shuffled[0];
    uint64_t rng_state = kRngSeed;
    for (size_t i = 1; i < kOutputSizeBytes; ++i) {
        size_t j = rng_state % (i + 1);
        encoded[i] = encoded[j];
        encoded[j] = shuffled[i];
        rng_state = (rng_state * kRngMul) % kRngModulus;
    }
    std::vector<uint8_t> result(kKeySizeInBytes, 0);
    for (size_t i = 0; i < kKeyCodewords; ++i) {
        uint16_t val = DecodeWord(i, encoded);
        result[i * kCodewordBytes] = static_cast<uint8_t>(val & 0xffu);
        result[i * kCodewordBytes + 1] = static_cast<uint8_t>(val >> 8u);
    }
    return result;
}

class LenovoRebootEscrow final : public BnRebootEscrow {
  public:
    ndk::ScopedAStatus storeKey(const std::vector<uint8_t>& kek) override {
        if (kek.size() != kKeySizeInBytes) {
            return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_ARGUMENT);
        }
        unique_fd fd(TEMP_FAILURE_RETRY(::open(kDevicePath, O_WRONLY | O_NOFOLLOW | O_CLOEXEC)));
        if (fd.get() < 0) {
            PLOG(ERROR) << "Failed to open " << kDevicePath << " for storeKey";
            return ndk::ScopedAStatus::fromExceptionCode(EX_UNSUPPORTED_OPERATION);
        }
        auto encoded = EncodeKey(kek);
        if (!android::base::WriteFully(fd, encoded.data(), encoded.size())) {
            PLOG(ERROR) << "Failed to write Hadamard key to " << kDevicePath;
            return ndk::ScopedAStatus::fromExceptionCode(EX_UNSUPPORTED_OPERATION);
        }
        return ndk::ScopedAStatus::ok();
    }

    ndk::ScopedAStatus retrieveKey(std::vector<uint8_t>* out) override {
        unique_fd fd(TEMP_FAILURE_RETRY(::open(kDevicePath, O_RDONLY | O_NOFOLLOW | O_CLOEXEC)));
        if (fd.get() < 0) {
            PLOG(ERROR) << "Failed to open " << kDevicePath << " for retrieveKey";
            return ndk::ScopedAStatus::fromExceptionCode(EX_UNSUPPORTED_OPERATION);
        }
        std::vector<uint8_t> encoded(kOutputSizeBytes, 0);
        if (!android::base::ReadFully(fd, encoded.data(), encoded.size())) {
            PLOG(ERROR) << "Failed to read Hadamard key from " << kDevicePath;
            return ndk::ScopedAStatus::fromExceptionCode(EX_UNSUPPORTED_OPERATION);
        }
        *out = DecodeKey(encoded);
        return ndk::ScopedAStatus::ok();
    }
};

}  // namespace

int main() {
    ABinderProcess_setThreadPoolMaxThreadCount(0);
    auto svc = ndk::SharedRefBase::make<LenovoRebootEscrow>();
    const std::string instance = std::string(LenovoRebootEscrow::descriptor) + "/default";
    CHECK_EQ(AServiceManager_addService(svc->asBinder().get(), instance.c_str()), STATUS_OK);
    LOG(INFO) << "Lenovo IRebootEscrow AIDL service started on /dev/reboot_escrow.";
    ABinderProcess_joinThreadPool();
    return EXIT_FAILURE;
}
