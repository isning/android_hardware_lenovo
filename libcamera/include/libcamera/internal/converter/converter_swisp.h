/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * converter_swisp.h - CPU RAW10/RAW8 Bayer -> NV12 ISP & multi-stream scaler
 */

#pragma once

#include <atomic>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <tuple>
#include <vector>

#include <libcamera/base/mutex.h>
#include <libcamera/base/object.h>
#include <libcamera/base/thread.h>

#include <libcamera/geometry.h>
#include <libcamera/pixel_format.h>
#include <libcamera/stream.h>

#include "libcamera/internal/converter.h"
#include "libcamera/internal/dma_heaps.h"

namespace libcamera {

class SwIspWorker;

class SwIspConverter : public Converter, public Object
{
public:
	explicit SwIspConverter(MediaDevice *media);
	~SwIspConverter() override;

	int loadConfiguration([[maybe_unused]] const std::string &filename) override { return 0; }
	bool isValid() const override { return dmaHeap_.isValid(); }

	std::vector<PixelFormat> formats(PixelFormat input) override;
	SizeRange sizes(const Size &input) override;

	std::tuple<unsigned int, unsigned int>
	strideAndFrameSize(const PixelFormat &pixelFormat, const Size &size) override;

	int configure(const StreamConfiguration &inputCfg,
		      const std::vector<std::reference_wrapper<StreamConfiguration>> &outputCfgs) override;
	int exportBuffers(unsigned int output, unsigned int count,
			  std::vector<std::unique_ptr<FrameBuffer>> *buffers) override;

	int start() override;
	void stop() override;

	int queueBuffers(FrameBuffer *input,
			 const std::map<unsigned int, FrameBuffer *> &outputs) override;

	void setCropRegion(const Rectangle &crop);
	void setAfWindow(const Rectangle &afWin);

	uint8_t lastMeanLuma() const { return lastMeanLuma_.load(std::memory_order_relaxed); }
	uint32_t lastSharpness() const { return lastSharpness_.load(std::memory_order_relaxed); }
	uint32_t lastSharpnessSeq() const { return lastSharpnessSeq_.load(std::memory_order_acquire); }

private:
	friend class SwIspWorker;

	void processJob(FrameBuffer *input, std::map<unsigned int, FrameBuffer *> outputs);
	void finishJob(FrameBuffer *input, std::vector<FrameBuffer *> outputs);

	DmaHeap dmaHeap_;
	StreamConfiguration inputCfg_;
	std::vector<StreamConfiguration> outputCfgs_;

	Mutex paramMutex_;
	Rectangle cropRegion_;
	Rectangle afWindow_;

	Thread workerThread_;
	std::unique_ptr<SwIspWorker> worker_;
	std::atomic<bool> running_{ false };

	/* ISP working buffers (accessed only on workerThread_) */
	std::vector<uint16_t> raw10_;
	std::vector<uint8_t> nv12Y_;
	std::vector<uint8_t> nv12UV_;
	float rGain_ = 1.45f;
	float bGain_ = 1.35f;
	uint8_t lutR_[1024]{};
	uint8_t lutG_[1024]{};
	uint8_t lutB_[1024]{};
	std::atomic<uint8_t> lastMeanLuma_{ 118 };
	std::atomic<uint32_t> lastSharpness_{ 0 };
	std::atomic<uint32_t> lastSharpnessSeq_{ 0 };
};

} /* namespace libcamera */
