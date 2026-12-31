/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * converter_swisp.cpp - CPU RAW10/RAW8 Bayer -> NV12 ISP & multi-stream scaler
 */

#include "libcamera/internal/converter/converter_swisp.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>

#include <libyuv/scale.h>

#include <libcamera/base/log.h>
#include <libcamera/base/message.h>
#include <libcamera/formats.h>
#include <libcamera/framebuffer.h>

#include "libcamera/internal/framebuffer.h"
#include "libcamera/internal/mapped_framebuffer.h"

namespace libcamera {

LOG_DECLARE_CATEGORY(Converter)

namespace {

enum class BayerOrder {
	BGGR,
	GBRG,
	GRBG,
	RGGB,
};

enum class RawPacking {
	CSI2P_10,
	UNPACKED_10,
	RAW_8,
	NV12_PASSTHROUGH,
	UNSUPPORTED,
};

struct InputFormatDesc {
	RawPacking packing;
	BayerOrder order;
};

InputFormatDesc describeInputFormat(const PixelFormat &fmt)
{
	if (fmt == formats::SBGGR10_CSI2P)
		return { RawPacking::CSI2P_10, BayerOrder::BGGR };
	if (fmt == formats::SGBRG10_CSI2P)
		return { RawPacking::CSI2P_10, BayerOrder::GBRG };
	if (fmt == formats::SGRBG10_CSI2P)
		return { RawPacking::CSI2P_10, BayerOrder::GRBG };
	if (fmt == formats::SRGGB10_CSI2P)
		return { RawPacking::CSI2P_10, BayerOrder::RGGB };

	if (fmt == formats::SBGGR10)
		return { RawPacking::UNPACKED_10, BayerOrder::BGGR };
	if (fmt == formats::SGBRG10)
		return { RawPacking::UNPACKED_10, BayerOrder::GBRG };
	if (fmt == formats::SGRBG10)
		return { RawPacking::UNPACKED_10, BayerOrder::GRBG };
	if (fmt == formats::SRGGB10)
		return { RawPacking::UNPACKED_10, BayerOrder::RGGB };

	if (fmt == formats::SBGGR8)
		return { RawPacking::RAW_8, BayerOrder::BGGR };
	if (fmt == formats::SGBRG8)
		return { RawPacking::RAW_8, BayerOrder::GBRG };
	if (fmt == formats::SGRBG8)
		return { RawPacking::RAW_8, BayerOrder::GRBG };
	if (fmt == formats::SRGGB8)
		return { RawPacking::RAW_8, BayerOrder::RGGB };

	if (fmt == formats::NV12)
		return { RawPacking::NV12_PASSTHROUGH, BayerOrder::RGGB };

	return { RawPacking::UNSUPPORTED, BayerOrder::RGGB };
}

inline uint8_t clampU8(int v)
{
	return static_cast<uint8_t>(v < 0 ? 0 : (v > 255 ? 255 : v));
}

inline void rgbToYuvBT601(uint8_t r, uint8_t g, uint8_t b,
			  uint8_t &y, uint8_t &u, uint8_t &v)
{
	int ri = r, gi = g, bi = b;
	y = clampU8(((66 * ri + 129 * gi + 25 * bi + 128) >> 8) + 16);
	u = clampU8(((-38 * ri - 74 * gi + 112 * bi + 128) >> 8) + 128);
	v = clampU8(((112 * ri - 94 * gi - 18 * bi + 128) >> 8) + 128);
}

inline uint8_t rgbToYBT601(uint8_t r, uint8_t g, uint8_t b)
{
	int ri = r, gi = g, bi = b;
	return clampU8(((66 * ri + 129 * gi + 25 * bi + 128) >> 8) + 16);
}

} /* namespace */

class SwIspWorker : public Object
{
public:
	explicit SwIspWorker(SwIspConverter *parent)
		: parent_(parent)
	{
	}

	void enqueue(FrameBuffer *input, std::map<unsigned int, FrameBuffer *> outputs)
	{
		parent_->processJob(input, std::move(outputs));
	}

	void stopOnWorker(Thread *targetThread)
	{
		moveToThread(targetThread);
	}

private:
	SwIspConverter *parent_;
};

SwIspConverter::SwIspConverter(MediaDevice *media)
	: Converter(media)
{
}

SwIspConverter::~SwIspConverter()
{
	stop();
}

std::vector<PixelFormat> SwIspConverter::formats(PixelFormat input)
{
	if (describeInputFormat(input).packing == RawPacking::UNSUPPORTED)
		return {};

	return { formats::NV12 };
}

SizeRange SwIspConverter::sizes(const Size &input)
{
	unsigned int maxW = input.width & ~1u;
	unsigned int maxH = input.height & ~1u;
	if (maxW < 160 || maxH < 120)
		return SizeRange(Size(maxW, maxH), Size(maxW, maxH));

	return SizeRange(Size(160, 120), Size(maxW, maxH), 2, 2);
}

std::tuple<unsigned int, unsigned int>
SwIspConverter::strideAndFrameSize(const PixelFormat &pixelFormat, const Size &size)
{
	if (pixelFormat != formats::NV12)
		return std::make_tuple(0, 0);

	unsigned int stride = (size.width + 127u) & ~127u;
	unsigned int alignedH = (size.height + 1u) & ~1u;
	unsigned int frameSize = stride * alignedH + stride * (alignedH / 2u);
	return std::make_tuple(stride, frameSize);
}

int SwIspConverter::configure(const StreamConfiguration &inputCfg,
			      const std::vector<std::reference_wrapper<StreamConfiguration>> &outputCfgs)
{
	if (describeInputFormat(inputCfg.pixelFormat).packing == RawPacking::UNSUPPORTED)
		return -EINVAL;

	inputCfg_ = inputCfg;
	outputCfgs_.clear();
	outputCfgs_.reserve(outputCfgs.size());
	for (const StreamConfiguration &cfg : outputCfgs) {
		if (cfg.pixelFormat != formats::NV12)
			return -EINVAL;
		outputCfgs_.push_back(cfg);
	}

	{
		MutexLocker lock(paramMutex_);
		cropRegion_ = Rectangle(0, 0, inputCfg_.size);
		afWindow_ = Rectangle{};
	}

	return 0;
}

void SwIspConverter::setCropRegion(const Rectangle &crop)
{
	MutexLocker lock(paramMutex_);
	cropRegion_ = crop;
}

void SwIspConverter::setAfWindow(const Rectangle &afWin)
{
	MutexLocker lock(paramMutex_);
	afWindow_ = afWin;
}

int SwIspConverter::exportBuffers(unsigned int output, unsigned int count,
				  std::vector<std::unique_ptr<FrameBuffer>> *buffers)
{
	if (output >= outputCfgs_.size())
		return -EINVAL;

	const StreamConfiguration &cfg = outputCfgs_[output];
	unsigned int stride = (cfg.size.width + 127u) & ~127u;
	unsigned int alignedH = (cfg.size.height + 1u) & ~1u;
	return dmaHeap_.exportBuffers(count,
				      { stride * alignedH, stride * (alignedH / 2u) },
				      buffers,
				      DmaHeap::System);
}

int SwIspConverter::start()
{
	if (running_.load())
		return 0;

	worker_ = std::make_unique<SwIspWorker>(this);
	worker_->moveToThread(&workerThread_);
	running_.store(true);
	workerThread_.start();
	return 0;
}

void SwIspConverter::stop()
{
	if (!running_.exchange(false))
		return;

	if (worker_) {
		worker_->invokeMethod(&SwIspWorker::stopOnWorker,
				      ConnectionTypeBlocking, thread());
	}
	workerThread_.exit();
	workerThread_.wait();
	worker_.reset();
	thread()->dispatchMessages(Message::Type::InvokeMessage);
}

int SwIspConverter::queueBuffers(FrameBuffer *input,
				 const std::map<unsigned int, FrameBuffer *> &outputs)
{
	if (!running_.load() || !input || outputs.empty())
		return -EINVAL;

	worker_->invokeMethod(&SwIspWorker::enqueue, ConnectionTypeQueued,
			      input, outputs);
	return 0;
}

void SwIspConverter::finishJob(FrameBuffer *input, std::vector<FrameBuffer *> outputs)
{
	for (FrameBuffer *out : outputs)
		outputBufferReady.emit(out);
	inputBufferReady.emit(input);
}

void SwIspConverter::processJob(FrameBuffer *input,
				std::map<unsigned int, FrameBuffer *> outputs)
{
	std::vector<FrameBuffer *> completedOutputs;
	completedOutputs.reserve(outputs.size());
	for (auto &[idx, outFb] : outputs) {
		if (outFb)
			completedOutputs.push_back(outFb);
	}

	if (!running_.load()) {
		invokeMethod(&SwIspConverter::finishJob, ConnectionTypeQueued,
			     input, completedOutputs);
		return;
	}

	const InputFormatDesc fmtDesc = describeInputFormat(inputCfg_.pixelFormat);
	const unsigned int srcW = inputCfg_.size.width & ~1u;
	const unsigned int srcH = inputCfg_.size.height & ~1u;
	const unsigned int srcStride = inputCfg_.stride;

	Rectangle reqCrop;
	Rectangle reqAfWin;
	{
		MutexLocker lock(paramMutex_);
		reqCrop = cropRegion_;
		reqAfWin = afWindow_;
	}

	if (!input->planes().empty())
		dmaHeap_.sync(input->planes()[0].fd.get(), DmaHeap::Start, DmaHeap::SyncRead);

	MappedFrameBuffer mappedIn(input, MappedFrameBuffer::MapFlag::Read);
	if (!mappedIn.isValid() || mappedIn.planes().empty() || srcW < 4 || srcH < 4) {
		if (!input->planes().empty())
			dmaHeap_.sync(input->planes()[0].fd.get(), DmaHeap::End, DmaHeap::SyncRead);
		invokeMethod(&SwIspConverter::finishJob, ConnectionTypeQueued,
			     input, completedOutputs);
		return;
	}

	/* 2-pixel aligned Bayer crop region so CFA phase stays invariant */
	const unsigned int minCropW = std::min(srcW, std::max(64u, (srcW / 8u) & ~1u));
	const unsigned int minCropH = std::min(srcH, std::max(48u, (srcH / 8u) & ~1u));
	unsigned int cropW = (reqCrop.width >= minCropW && reqCrop.width <= srcW)
				     ? (reqCrop.width & ~1u)
				     : ((reqCrop.width > 0 && reqCrop.width < minCropW) ? minCropW : srcW);
	unsigned int cropH = (reqCrop.height >= minCropH && reqCrop.height <= srcH)
				     ? (reqCrop.height & ~1u)
				     : ((reqCrop.height > 0 && reqCrop.height < minCropH) ? minCropH : srcH);
	unsigned int cropX = std::min<unsigned int>(
		static_cast<unsigned int>(std::max(0, reqCrop.x)) & ~1u, srcW - cropW);
	unsigned int cropY = std::min<unsigned int>(
		static_cast<unsigned int>(std::max(0, reqCrop.y)) & ~1u, srcH - cropH);

	unsigned int maxOutW = 0, maxOutH = 0;
	for (auto &[idx, outFb] : outputs) {
		if (idx < outputCfgs_.size() && outFb) {
			maxOutW = std::max(maxOutW, outputCfgs_[idx].size.width);
			maxOutH = std::max(maxOutH, outputCfgs_[idx].size.height);
		}
	}

	const uint8_t *srcBase = mappedIn.planes()[0].data();
	unsigned int ispW = cropW;
	unsigned int ispH = cropH;
	unsigned int ispStride = cropW;
	const uint8_t *scaleSrcY = nullptr;
	const uint8_t *scaleSrcUV = nullptr;

	if (fmtDesc.packing == RawPacking::NV12_PASSTHROUGH && mappedIn.planes().size() >= 2) {
		nv12Y_.resize(static_cast<size_t>(srcW) * srcH);
		nv12UV_.resize(static_cast<size_t>(srcW) * (srcH / 2u));
		for (unsigned int y = 0; y < srcH; ++y)
			std::memcpy(&nv12Y_[static_cast<size_t>(y) * srcW], srcBase + y * srcStride, srcW);
		const uint8_t *srcUV = mappedIn.planes()[1].data();
		for (unsigned int y = 0; y < srcH / 2u; ++y)
			std::memcpy(&nv12UV_[static_cast<size_t>(y) * srcW], srcUV + y * srcStride, srcW);

		ispW = cropW;
		ispH = cropH;
		ispStride = srcW;
		scaleSrcY = nv12Y_.data() + static_cast<size_t>(cropY) * srcW + cropX;
		scaleSrcUV = nv12UV_.data() + static_cast<size_t>(cropY / 2u) * srcW + cropX;
	} else {
		/* Unpack only the needed vertical rows [roiY0..roiY1) covering both crop and AF window */
		unsigned int afW = 0, afH = 0, afX = 0, afY = 0;
		if (reqAfWin.width >= 32 && reqAfWin.height >= 32) {
			afW = std::min(srcW, std::max(32u, reqAfWin.width & ~1u));
			afH = std::min(srcH, std::max(32u, reqAfWin.height & ~1u));
			afX = std::min<unsigned int>(
				static_cast<unsigned int>(std::max(0, reqAfWin.x)) & ~1u, srcW - afW);
			afY = std::min<unsigned int>(
				static_cast<unsigned int>(std::max(0, reqAfWin.y)) & ~1u, srcH - afH);
		} else {
			afW = std::max(32u, (cropW / 4u) & ~1u);
			afH = std::max(32u, (cropH / 4u) & ~1u);
			if (afW > cropW) afW = cropW;
			if (afH > cropH) afH = cropH;
			afX = (cropX + (cropW - afW) / 2u) & ~1u;
			afY = (cropY + (cropH - afH) / 2u) & ~1u;
		}

		raw10_.resize(static_cast<size_t>(srcW) * srcH);
		constexpr int kBlackLevel10 = 64;

		const unsigned int unpackY0 = ( std::min(cropY, afY) >= 2u ) ? (std::min(cropY, afY) - 2u) : 0u;
		const unsigned int unpackY1 = std::min(srcH, std::max(cropY + cropH, afY + afH) + 2u);

		for (unsigned int y = unpackY0; y < unpackY1; ++y) {
			const uint8_t *row = srcBase + static_cast<size_t>(y) * srcStride;
			uint16_t *dst = &raw10_[static_cast<size_t>(y) * srcW];

			if (fmtDesc.packing == RawPacking::CSI2P_10) {
				unsigned int x = 0;
				const uint8_t *p = row;
				for (; x + 3 < srcW; x += 4, p += 5) {
					uint8_t lsbs = p[4];
					int v0 = ((static_cast<int>(p[0]) << 2) | ((lsbs >> 0) & 3)) - kBlackLevel10;
					int v1 = ((static_cast<int>(p[1]) << 2) | ((lsbs >> 2) & 3)) - kBlackLevel10;
					int v2 = ((static_cast<int>(p[2]) << 2) | ((lsbs >> 4) & 3)) - kBlackLevel10;
					int v3 = ((static_cast<int>(p[3]) << 2) | ((lsbs >> 6) & 3)) - kBlackLevel10;
					dst[x + 0] = static_cast<uint16_t>(std::clamp(v0, 0, 1023));
					dst[x + 1] = static_cast<uint16_t>(std::clamp(v1, 0, 1023));
					dst[x + 2] = static_cast<uint16_t>(std::clamp(v2, 0, 1023));
					dst[x + 3] = static_cast<uint16_t>(std::clamp(v3, 0, 1023));
				}
			} else if (fmtDesc.packing == RawPacking::UNPACKED_10) {
				const uint16_t *p16 = reinterpret_cast<const uint16_t *>(row);
				for (unsigned int x = 0; x < srcW; ++x) {
					int v = static_cast<int>(p16[x] & 0x3ff) - kBlackLevel10;
					dst[x] = static_cast<uint16_t>(std::clamp(v, 0, 1023));
				}
			} else {
				for (unsigned int x = 0; x < srcW; ++x) {
					int v = (static_cast<int>(row[x]) << 2) - kBlackLevel10;
					dst[x] = static_cast<uint16_t>(std::clamp(v, 0, 1023));
				}
			}
		}

		/* Same-channel (+2 stride) Tenengrad CDAF sharpness normalized by ROI luminance */
		{
			uint64_t gradEnergy = 0;
			uint64_t lumSum = 0;
			uint64_t samples = 0;
			const unsigned int step = (afW > 512u || afH > 512u) ? 4u : 2u;
			for (unsigned int y = afY; y + 2u < afY + afH && y + 2u < srcH; y += step) {
				const uint16_t *r0 = &raw10_[static_cast<size_t>(y) * srcW];
				const uint16_t *r1 = &raw10_[static_cast<size_t>(y + 1u) * srcW];
				const uint16_t *r2 = &raw10_[static_cast<size_t>(y + 2u) * srcW];
				const uint16_t *r3 = (y + 3u < srcH) ? &raw10_[static_cast<size_t>(y + 3u) * srcW] : r1;
				for (unsigned int x = afX; x + 2u < afX + afW && x + 2u < srcW; x += step) {
					int dx0 = std::abs(static_cast<int>(r0[x + 2u]) - static_cast<int>(r0[x]));
					int dy0 = std::abs(static_cast<int>(r2[x]) - static_cast<int>(r0[x]));
					int dx1 = std::abs(static_cast<int>(r1[x + 3u < srcW ? x + 3u : x + 1u]) -
							   static_cast<int>(r1[x + 1u]));
					int dy1 = std::abs(static_cast<int>(r3[x + 1u]) - static_cast<int>(r1[x + 1u]));
					int gx = std::max(0, ((dx0 + dx1) >> 1) - 6);
					int gy = std::max(0, ((dy0 + dy1) >> 1) - 6);
					gradEnergy += static_cast<uint64_t>(gx * gx + gy * gy);
					lumSum += (static_cast<uint32_t>(r0[x]) + r1[x + 1u]) >> 1;
					++samples;
				}
			}
			uint32_t score = 0;
			if (samples > 0) {
				uint64_t meanLum = (lumSum / samples) + 48ULL;
				uint64_t norm = (gradEnergy * 256ULL) / (samples * meanLum);
				score = static_cast<uint32_t>(std::min<uint64_t>(norm, 0xffffffffULL));
			}
			lastSharpness_.store(score, std::memory_order_relaxed);
			lastSharpnessSeq_.fetch_add(1u, std::memory_order_release);
		}

		/* Subsampled Gray-World AWB (excluding clipped highlights) & AE metering */
		uint64_t sumG = 0, countBlocks = 0;
		uint64_t awbR = 0, awbG = 0, awbB = 0, awbBlocks = 0;
		const unsigned int meterStep = std::max(2u, ((cropW > 1024u) ? 8u : 4u));
		for (unsigned int y = cropY; y + 1u < cropY + cropH; y += meterStep) {
			const uint16_t *r0 = &raw10_[static_cast<size_t>(y) * srcW];
			const uint16_t *r1 = &raw10_[static_cast<size_t>(y + 1u) * srcW];
			for (unsigned int x = cropX; x + 1u < cropX + cropW; x += meterStep) {
				uint16_t c00 = r0[x], c01 = r0[x + 1u], c10 = r1[x], c11 = r1[x + 1u];
				uint32_t r = 0, g = 0, b = 0;
				switch (fmtDesc.order) {
				case BayerOrder::BGGR:
					b = c00; g = (c01 + c10) >> 1; r = c11; break;
				case BayerOrder::GBRG:
					g = (c00 + c11) >> 1; b = c01; r = c10; break;
				case BayerOrder::GRBG:
					g = (c00 + c11) >> 1; r = c01; b = c10; break;
				case BayerOrder::RGGB:
					r = c00; g = (c01 + c10) >> 1; b = c11; break;
				}
				sumG += g;
				++countBlocks;
				if (g >= 8u && r < 920u && g < 920u && b < 920u) {
					awbR += r;
					awbG += g;
					awbB += b;
					++awbBlocks;
				}
			}
		}

		float avgG = countBlocks ? static_cast<float>(sumG) / static_cast<float>(countBlocks) : 128.0f;
		if (awbBlocks >= 16) {
			float midG = static_cast<float>(awbG) / static_cast<float>(awbBlocks);
			float midR = static_cast<float>(awbR) / static_cast<float>(awbBlocks);
			float midB = static_cast<float>(awbB) / static_cast<float>(awbBlocks);
			if (midG > 6.0f) {
				float targetRGain = std::clamp(midG / std::max(midR, 1.0f), 0.65f, 2.75f);
				float targetBGain = std::clamp(midG / std::max(midB, 1.0f), 0.65f, 2.75f);
				rGain_ = 0.82f * rGain_ + 0.18f * targetRGain;
				bGain_ = 0.82f * bGain_ + 0.18f * targetBGain;
			}
		}

		/* Report pre-digital-gain linear brightness mapped to [0..255] for sensor AE */
		float normLuma = std::clamp(avgG / 959.0f, 0.0f, 1.0f);
		uint8_t srgbMeanLuma = static_cast<uint8_t>(
			std::clamp(std::pow(normLuma, 1.0f / 2.2f) * 255.0f, 0.0f, 255.0f));
		lastMeanLuma_.store(srgbMeanLuma, std::memory_order_relaxed);

		/* Mild digital makeup gain (1.0x..2.5x) only when sensor reaches dark floor */
		float digitalGain = 1.0f;
		if (srgbMeanLuma < 85 && srgbMeanLuma > 1)
			digitalGain = std::clamp(105.0f / static_cast<float>(srgbMeanLuma), 1.0f, 2.5f);

		/* Build IEC 61966-2-1 sRGB OETF LUT over linear [0..1023] */
		const float inv1023 = 1.0f / 1023.0f;
		for (int i = 0; i < 1024; ++i) {
			float lin = static_cast<float>(i) * inv1023;
			float enc = (lin <= 0.0031308f)
					    ? (12.92f * lin)
					    : (1.055f * std::pow(lin, 1.0f / 2.4f) - 0.055f);
			lutG_[i] = static_cast<uint8_t>(std::clamp(enc * 255.0f + 0.5f, 0.0f, 255.0f));
		}

		const float scaleTo1023 = (1023.0f / 959.0f) * digitalGain;
		const int32_t rGainQ10 = static_cast<int32_t>(std::lround(rGain_ * scaleTo1023 * 1024.0f));
		const int32_t gGainQ10 = static_cast<int32_t>(std::lround(scaleTo1023 * 1024.0f));
		const int32_t bGainQ10 = static_cast<int32_t>(std::lround(bGain_ * scaleTo1023 * 1024.0f));

		/*
		 * Neutral-preserving 3x3 linear sRGB CCM in Q8 (each row sums to 256):
		 *   [ 1.359  -0.258  -0.102 ]
		 *   [-0.160   1.301  -0.141 ]
		 *   [-0.059  -0.262   1.320 ]
		 */
		auto wbCcmSrgb = [&](uint32_t r10, uint32_t g10, uint32_t b10,
				     uint8_t &r8, uint8_t &g8, uint8_t &b8) {
			int32_t rw = std::clamp<int32_t>((static_cast<int32_t>(r10) * rGainQ10) >> 10, 0, 1023);
			int32_t gw = std::clamp<int32_t>((static_cast<int32_t>(g10) * gGainQ10) >> 10, 0, 1023);
			int32_t bw = std::clamp<int32_t>((static_cast<int32_t>(b10) * bGainQ10) >> 10, 0, 1023);
			int32_t rc = std::clamp<int32_t>((348 * rw - 66 * gw - 26 * bw + 128) >> 8, 0, 1023);
			int32_t gc = std::clamp<int32_t>((-41 * rw + 333 * gw - 36 * bw + 128) >> 8, 0, 1023);
			int32_t bc = std::clamp<int32_t>((-15 * rw - 67 * gw + 338 * bw + 128) >> 8, 0, 1023);
			r8 = lutG_[rc];
			g8 = lutG_[gc];
			b8 = lutG_[bc];
		};

		const bool useHalfBin = (maxOutW <= (cropW / 2u) && maxOutH <= (cropH / 2u) &&
					 (cropW / 2u) >= 320u && (cropH / 2u) >= 240u);

		if (useHalfBin) {
			ispW = (cropW / 2u) & ~1u;
			ispH = (cropH / 2u) & ~1u;
			ispStride = ispW;
			nv12Y_.resize(static_cast<size_t>(ispW) * ispH);
			nv12UV_.resize(static_cast<size_t>(ispW) * (ispH / 2u));

			for (unsigned int by = 0; by < ispH; ++by) {
				const unsigned int sy = cropY + by * 2u;
				const uint16_t *r0 = &raw10_[static_cast<size_t>(sy) * srcW + cropX];
				const uint16_t *r1 = &raw10_[static_cast<size_t>(sy + 1u) * srcW + cropX];
				uint8_t *yOut = &nv12Y_[static_cast<size_t>(by) * ispW];
				uint8_t *uvOut = &nv12UV_[static_cast<size_t>(by / 2u) * ispW];
				const bool chromaRow = ((by & 1u) == 0u);

				for (unsigned int bx = 0; bx < ispW; ++bx) {
					uint16_t c00 = r0[bx * 2u], c01 = r0[bx * 2u + 1u];
					uint16_t c10 = r1[bx * 2u], c11 = r1[bx * 2u + 1u];
					uint16_t r10 = 0, g10 = 0, b10 = 0;
					switch (fmtDesc.order) {
					case BayerOrder::BGGR:
						b10 = c00; g10 = (c01 + c10) >> 1; r10 = c11; break;
					case BayerOrder::GBRG:
						g10 = (c00 + c11) >> 1; b10 = c01; r10 = c10; break;
					case BayerOrder::GRBG:
						g10 = (c00 + c11) >> 1; r10 = c01; b10 = c10; break;
					case BayerOrder::RGGB:
						r10 = c00; g10 = (c01 + c10) >> 1; b10 = c11; break;
					}
					uint8_t r8, g8, b8;
					wbCcmSrgb(r10, g10, b10, r8, g8, b8);
					if (chromaRow && ((bx & 1u) == 0u)) {
						uint8_t y8, u8, v8;
						rgbToYuvBT601(r8, g8, b8, y8, u8, v8);
						yOut[bx] = y8;
						uvOut[bx] = u8;
						uvOut[bx + 1u] = v8;
					} else {
						yOut[bx] = rgbToYBT601(r8, g8, b8);
					}
				}
			}
			scaleSrcY = nv12Y_.data();
			scaleSrcUV = nv12UV_.data();
		} else {
			/* Full-resolution 1:1 bilinear Bayer demosaic over active crop window */
			ispW = cropW;
			ispH = cropH;
			ispStride = ispW;
			nv12Y_.resize(static_cast<size_t>(ispW) * ispH);
			nv12UV_.resize(static_cast<size_t>(ispW) * (ispH / 2u));

			auto colorAt = [&](unsigned int x, unsigned int y) -> int {
				/* returns 0=R, 1=G, 2=B (cropX/cropY are even so parity matches sensor) */
				unsigned int parity = ((y & 1u) << 1u) | (x & 1u);
				switch (fmtDesc.order) {
				case BayerOrder::BGGR:
					return (parity == 0u) ? 2 : ((parity == 3u) ? 0 : 1);
				case BayerOrder::GBRG:
					return (parity == 1u) ? 2 : ((parity == 2u) ? 0 : 1);
				case BayerOrder::GRBG:
					return (parity == 1u) ? 0 : ((parity == 2u) ? 2 : 1);
				case BayerOrder::RGGB:
					return (parity == 0u) ? 0 : ((parity == 3u) ? 2 : 1);
				}
				return 1;
			};

			for (unsigned int y = 0; y < ispH; ++y) {
				const unsigned int sy = cropY + y;
				const unsigned int sym = (sy > 0u) ? (sy - 1u) : (sy + 1u);
				const unsigned int syp = (sy + 1u < srcH) ? (sy + 1u) : (sy - 1u);
				const uint16_t *rPrev = &raw10_[static_cast<size_t>(sym) * srcW];
				const uint16_t *rCur = &raw10_[static_cast<size_t>(sy) * srcW];
				const uint16_t *rNext = &raw10_[static_cast<size_t>(syp) * srcW];
				uint8_t *yOut = &nv12Y_[static_cast<size_t>(y) * ispW];
				uint8_t *uvOut = &nv12UV_[static_cast<size_t>(y / 2u) * ispW];
				const bool chromaRow = ((y & 1u) == 0u);

				for (unsigned int x = 0; x < ispW; ++x) {
					const unsigned int sx = cropX + x;
					const unsigned int sxm = (sx > 0u) ? (sx - 1u) : (sx + 1u);
					const unsigned int sxp = (sx + 1u < srcW) ? (sx + 1u) : (sx - 1u);
					int c = colorAt(sx, sy);
					uint32_t r10 = 0, g10 = 0, b10 = 0;
					if (c == 0) {
						r10 = rCur[sx];
						g10 = (static_cast<uint32_t>(rCur[sxm]) + rCur[sxp] + rPrev[sx] + rNext[sx]) >> 2;
						b10 = (static_cast<uint32_t>(rPrev[sxm]) + rPrev[sxp] + rNext[sxm] + rNext[sxp]) >> 2;
					} else if (c == 2) {
						b10 = rCur[sx];
						g10 = (static_cast<uint32_t>(rCur[sxm]) + rCur[sxp] + rPrev[sx] + rNext[sx]) >> 2;
						r10 = (static_cast<uint32_t>(rPrev[sxm]) + rPrev[sxp] + rNext[sxm] + rNext[sxp]) >> 2;
					} else {
						g10 = rCur[sx];
						int cHoriz = colorAt(sxm, sy);
						uint32_t hAvg = (static_cast<uint32_t>(rCur[sxm]) + rCur[sxp]) >> 1;
						uint32_t vAvg = (static_cast<uint32_t>(rPrev[sx]) + rNext[sx]) >> 1;
						if (cHoriz == 0) {
							r10 = hAvg;
							b10 = vAvg;
						} else {
							b10 = hAvg;
							r10 = vAvg;
						}
					}
					uint8_t r8, g8, b8;
					wbCcmSrgb(r10 & 1023u, g10 & 1023u, b10 & 1023u, r8, g8, b8);
					if (chromaRow && ((x & 1u) == 0u)) {
						uint8_t y8, u8, v8;
						rgbToYuvBT601(r8, g8, b8, y8, u8, v8);
						yOut[x] = y8;
						uvOut[x] = u8;
						uvOut[x + 1u] = v8;
					} else {
						yOut[x] = rgbToYBT601(r8, g8, b8);
					}
				}
			}
			scaleSrcY = nv12Y_.data();
			scaleSrcUV = nv12UV_.data();
		}
	}

	if (!input->planes().empty())
		dmaHeap_.sync(input->planes()[0].fd.get(), DmaHeap::End, DmaHeap::SyncRead);

	/* Scale/copy NV12 into each requested output stream */
	for (auto &[idx, outFb] : outputs) {
		if (!outFb || idx >= outputCfgs_.size() || !scaleSrcY || !scaleSrcUV)
			continue;

		const Size &dstSize = outputCfgs_[idx].size;
		const unsigned int dstW = dstSize.width & ~1u;
		const unsigned int dstH = dstSize.height & ~1u;
		if (dstW == 0 || dstH == 0 || outFb->planes().size() < 2)
			continue;

		int fd0 = outFb->planes()[0].fd.get();
		int fd1 = outFb->planes()[1].fd.get();
		dmaHeap_.sync(fd0, DmaHeap::Start, DmaHeap::SyncWrite);
		if (fd1 != fd0)
			dmaHeap_.sync(fd1, DmaHeap::Start, DmaHeap::SyncWrite);

		{
			MappedFrameBuffer mappedOut(outFb, MappedFrameBuffer::MapFlag::ReadWrite);
			if (mappedOut.isValid() && mappedOut.planes().size() >= 2) {
				unsigned int dstStrideY = std::max(outputCfgs_[idx].stride, dstW);
				unsigned int dstStrideUV = dstStrideY;
				const size_t minYBytes =
					static_cast<size_t>(dstStrideY) * (dstH - 1u) + dstW;
				const size_t minUVBytes =
					static_cast<size_t>(dstStrideUV) * ((dstH / 2u) - 1u) + dstW;
				if (mappedOut.planes()[0].size() < minYBytes && dstH > 0) {
					dstStrideY = static_cast<unsigned int>(
						mappedOut.planes()[0].size() / dstH);
					dstStrideUV = dstStrideY;
				}
				if (dstStrideY >= dstW &&
				    mappedOut.planes()[0].size() >=
					    static_cast<size_t>(dstStrideY) * (dstH - 1u) + dstW &&
				    mappedOut.planes()[1].size() >=
					    static_cast<size_t>(dstStrideUV) * ((dstH / 2u) - 1u) + dstW) {
					libyuv::NV12Scale(scaleSrcY, static_cast<int>(ispStride),
							  scaleSrcUV, static_cast<int>(ispStride),
							  static_cast<int>(ispW), static_cast<int>(ispH),
							  mappedOut.planes()[0].data(), static_cast<int>(dstStrideY),
							  mappedOut.planes()[1].data(), static_cast<int>(dstStrideUV),
							  static_cast<int>(dstW), static_cast<int>(dstH),
							  libyuv::kFilterBilinear);
				}
			}
		}

		dmaHeap_.sync(fd0, DmaHeap::End, DmaHeap::SyncWrite);
		if (fd1 != fd0)
			dmaHeap_.sync(fd1, DmaHeap::End, DmaHeap::SyncWrite);

		FrameMetadata &meta = outFb->_d()->metadata();
		meta.status = FrameMetadata::FrameSuccess;
		meta.sequence = input->metadata().sequence;
		meta.timestamp = input->metadata().timestamp;
		if (meta.planes().size() >= 2) {
			meta.planes()[0].bytesused = outFb->planes()[0].length;
			meta.planes()[1].bytesused = outFb->planes()[1].length;
		}
	}

	invokeMethod(&SwIspConverter::finishJob, ConnectionTypeQueued,
		     input, completedOutputs);
}

} /* namespace libcamera */
