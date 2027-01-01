/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2020, Laurent Pinchart
 * Copyright (C) 2019, Martijn Braam
 *
 * simple.cpp - Pipeline handler for simple pipelines
 */

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iterator>
#include <list>
#include <map>
#include <memory>
#include <queue>
#include <set>
#include <string>
#include <string.h>
#include <unordered_map>
#include <utility>
#include <vector>

#include <linux/media-bus-format.h>
#include <linux/v4l2-controls.h>

#include <libcamera/base/log.h>

#include <libcamera/camera.h>
#include <libcamera/control_ids.h>
#include <libcamera/property_ids.h>
#include <libcamera/request.h>
#include <libcamera/stream.h>

#include "libcamera/internal/camera.h"
#include "libcamera/internal/camera_lens.h"
#include "libcamera/internal/camera_sensor.h"
#include "libcamera/internal/converter.h"
#include "libcamera/internal/converter/converter_swisp.h"
#include "libcamera/internal/device_enumerator.h"
#include "libcamera/internal/media_device.h"
#include "libcamera/internal/pipeline_handler.h"
#include "libcamera/internal/v4l2_subdevice.h"
#include "libcamera/internal/v4l2_videodevice.h"


namespace libcamera {

LOG_DEFINE_CATEGORY(SimplePipeline)

/* -----------------------------------------------------------------------------
 *
 * Overview
 * --------
 *
 * The SimplePipelineHandler relies on generic kernel APIs to control a camera
 * device, without any device-specific code and with limited device-specific
 * static data.
 *
 * To qualify for support by the simple pipeline handler, a device shall
 *
 * - be supported by V4L2 drivers, exposing the Media Controller API, the V4L2
 *   subdev APIs and the media bus format-based enumeration extension for the
 *   VIDIOC_ENUM_FMT ioctl ;
 * - not expose any device-specific API from drivers to userspace ;
 * - include one or more camera sensor media entities and one or more video
 *   capture devices ;
 * - have a capture pipeline with linear paths from the camera sensors to the
 *   video capture devices ; and
 * - have an optional memory-to-memory device to perform format conversion
 *   and/or scaling, exposed as a V4L2 M2M device.
 *
 * As devices that require a specific pipeline handler may still match the
 * above characteristics, the simple pipeline handler doesn't attempt to
 * automatically determine which devices it can support. It instead relies on
 * an explicit list of supported devices, provided in the supportedDevices
 * array.
 *
 * When matching a device, the pipeline handler enumerates all camera sensors
 * and attempts, for each of them, to find a path to a video capture video node.
 * It does so by using a breadth-first search to find the shortest path from the
 * sensor device to a valid capture device. This is guaranteed to produce a
 * valid path on devices with one only option and is a good heuristic on more
 * complex devices to skip paths that aren't suitable for the simple pipeline
 * handler. For instance, on the IPU-based i.MX6, the shortest path will skip
 * encoders and image converters, and it will end in a CSI capture device.
 * A more complex graph search algorithm could be implemented if a device that
 * would otherwise be compatible with the pipeline handler isn't correctly
 * handled by this heuristic.
 *
 * Once the camera data instances have been created, the match() function
 * creates a V4L2VideoDevice or V4L2Subdevice instance for each entity used by
 * any of the cameras and stores them in SimplePipelineHandler::entities_,
 * accessible by the SimpleCameraData class through the
 * SimplePipelineHandler::subdev() and SimplePipelineHandler::video() functions.
 * This avoids duplication of subdev instances between different cameras when
 * the same entity is used in multiple paths.
 *
 * Finally, all camera data instances are initialized to gather information
 * about the possible pipeline configurations for the corresponding camera. If
 * valid pipeline configurations are found, a Camera is registered for the
 * SimpleCameraData instance.
 *
 * Pipeline Traversal
 * ------------------
 *
 * During the breadth-first search, the pipeline is traversed from entity to
 * entity, by following media graph links from source to sink, starting at the
 * camera sensor.
 *
 * When reaching an entity (on its sink side), if the entity is a V4L2 subdev
 * that supports the streams API, the subdev internal routes are followed to
 * find the connected source pads. Otherwise all of the entity's source pads
 * are considered to continue the graph traversal. The pipeline handler
 * currently considers the default internal routes only and doesn't attempt to
 * setup custom routes. This can be extended if needed.
 *
 * The shortest path between the camera sensor and a video node is stored in
 * SimpleCameraData::entities_ as a list of SimpleCameraData::Entity structures,
 * ordered along the data path from the camera sensor to the video node. The
 * Entity structure stores a pointer to the MediaEntity, as well as information
 * about how it is connected in that particular path for later usage when
 * configuring the pipeline.
 *
 * Pipeline Configuration
 * ----------------------
 *
 * The simple pipeline handler configures the pipeline by propagating V4L2
 * subdev formats from the camera sensor to the video node. The format is first
 * set on the camera sensor's output, picking a resolution supported by the
 * sensor that best matches the needs of the requested streams. Then, on every
 * link in the pipeline, the format is retrieved on the link source and set
 * unmodified on the link sink.
 *
 * The best sensor resolution is selected using a heuristic that tries to
 * minimize the required bus and memory bandwidth, as the simple pipeline
 * handler is typically used on smaller, less powerful systems. To avoid the
 * need to upscale, the pipeline handler picks the smallest sensor resolution
 * large enough to accommodate the need of all streams. Resolutions that
 * significantly restrict the field of view are ignored.
 *
 * When initializating the camera data, the above format propagation procedure
 * is repeated for every media bus format and size supported by the camera
 * sensor. Upon reaching the video node, the pixel formats compatible with the
 * media bus format are enumerated. Each combination of the input media bus
 * format, output pixel format and output size are recorded in an instance of
 * the SimpleCameraData::Configuration structure, stored in the
 * SimpleCameraData::configs_ vector.
 *
 * Format Conversion and Scaling
 * -----------------------------
 *
 * The capture pipeline isn't expected to include a scaler, and if a scaler is
 * available, it is ignored when configuring the pipeline. However, the simple
 * pipeline handler supports optional memory-to-memory converters to scale the
 * image and convert it to a different pixel format. If such a converter is
 * present, the pipeline handler enumerates, for each pipeline configuration,
 * the pixel formats and sizes that the converter can produce for the output of
 * the capture video node, and stores the information in the outputFormats and
 * outputSizes of the SimpleCameraData::Configuration structure.
 *
 * Concurrent Access to Cameras
 * ----------------------------
 *
 * The cameras created by the same pipeline handler instance may share hardware
 * resources. For instances, a platform may have multiple CSI-2 receivers but a
 * single DMA engine, prohibiting usage of multiple cameras concurrently. This
 * depends heavily on the hardware architecture, which the simple pipeline
 * handler has no a priori knowledge of. The pipeline handler thus implements a
 * heuristic to handle sharing of hardware resources in a generic fashion.
 *
 * Two cameras are considered to be mutually exclusive if their share common
 * pads along the pipeline from the camera sensor to the video node. An entity
 * can thus be used concurrently by multiple cameras, as long as pads are
 * distinct.
 *
 * A resource reservation mechanism is implemented by the SimplePipelineHandler
 * acquirePipeline() and releasePipeline() functions to manage exclusive access
 * to pads. A camera reserves all the pads present in its pipeline when it is
 * started, and the start() function returns an error if any of the required
 * pads is already in use. When the camera is stopped, the pads it has reserved
 * are released.
 */

class SimplePipelineHandler;

struct SimplePipelineInfo {
	const char *driver;
	/*
	 * Each converter in the list contains the name
	 * and the number of streams it supports.
	 */
	std::vector<std::pair<const char *, unsigned int>> converters;
};

namespace {

static const SimplePipelineInfo supportedDevices[] = {
	{ "dcmipp", {} },
	{ "imx7-csi", { { "pxp", 1 } } },
	{ "j721e-csi2rx", {} },
	{ "mxc-isi", {} },
	{ "qcom-camss", {} },
	{ "sun6i-csi", {} },
};

} /* namespace */

class SimpleCameraData : public Camera::Private
{
public:
	SimpleCameraData(SimplePipelineHandler *pipe,
			 unsigned int numStreams,
			 MediaEntity *sensor);

	bool isValid() const { return sensor_ != nullptr; }
	SimplePipelineHandler *pipe();

	int init();
	int setupLinks();
	int setupFormats(V4L2SubdeviceFormat *format,
			 V4L2Subdevice::Whence whence,
			 Transform transform = Transform::Identity);
	void bufferReady(FrameBuffer *buffer);

	unsigned int streamIndex(const Stream *stream) const
	{
		return stream - &streams_.front();
	}

	struct Entity {
		/* The media entity, always valid. */
		MediaEntity *entity;
		/*
		 * Whether or not the entity is a subdev that supports the
		 * routing API.
		 */
		bool supportsRouting;
		/*
		 * The local sink pad connected to the upstream entity, null for
		 * the camera sensor at the beginning of the pipeline.
		 */
		const MediaPad *sink;
		/*
		 * The local source pad connected to the downstream entity, null
		 * for the video node at the end of the pipeline.
		 */
		const MediaPad *source;
		/*
		 * The link on the source pad, to the downstream entity, null
		 * for the video node at the end of the pipeline.
		 */
		MediaLink *sourceLink;
	};

	struct Configuration {
		uint32_t code;
		Size sensorSize;
		PixelFormat captureFormat;
		Size captureSize;
		std::vector<PixelFormat> outputFormats;
		SizeRange outputSizes;
	};

	std::vector<Stream> streams_;

	/*
	 * All entities in the pipeline, from the camera sensor to the video
	 * node.
	 */
	std::list<Entity> entities_;
	std::unique_ptr<CameraSensor> sensor_;
	V4L2VideoDevice *video_;

	std::vector<Configuration> configs_;
	std::map<PixelFormat, std::vector<const Configuration *>> formats_;

	std::unique_ptr<Converter> converter_;
	SwIspConverter *swIsp_ = nullptr;
	std::vector<std::unique_ptr<FrameBuffer>> converterBuffers_;
	bool useConverter_;
	std::queue<std::map<unsigned int, FrameBuffer *>> converterQueue_;

	void initAutoExposure();
	void updateAutoExposure();
	int32_t aeExpMin_ = 0, aeExpMax_ = 0, aeExpCur_ = 0;
	int32_t aeGainMin_ = 0, aeGainMax_ = 0, aeGainCur_ = 0;
	unsigned int aeFrameCounter_ = 0;

	void initZoomAndAfControls();
	void resetZoomAndAfForSession(const Size &captureSize);
	void applyRequestControls(Request *request);
	void updateAutoFocus();
	void populateFrameMetadata(Request *request);
	void setLensPosition(int32_t pos);
	void startAfSweep(bool activeTrigger, bool fullRange);
	Rectangle scaleActiveToCapture(const Rectangle &activeRect) const;

	Rectangle activeSensorRect_;
	Size activeSensorSize_;
	Size currentCaptureSize_;
	Rectangle minScalerCrop_;
	Rectangle activeScalerCrop_;
	Rectangle activeAfWindow_;

	bool hasAf_ = false;
	int32_t vcmMin_ = 0, vcmMax_ = 1023, vcmInf_ = 80, vcmMacro_ = 880;
	int32_t vcmPos_ = 220;
	float focusDistanceDiopters_ = 0.0f;
	int32_t afMode_ = 0;
	int32_t afState_ = 0;
	int32_t lensState_ = 0;
	int lensMovingFrames_ = 0;

	enum class AfSweepStage {
		Idle,
		Coarse,
		Fine,
	};
	AfSweepStage afSweepStage_ = AfSweepStage::Idle;
	bool afSweepLockOnDone_ = false;
	bool afFullRange_ = true;
	bool afWindowDirty_ = false;
	unsigned int afSettleFrames_ = 0;
	uint32_t lastSeenSharpSeq_ = 0;
	std::vector<int32_t> afSweepCandidates_;
	size_t afSweepIndex_ = 0;
	uint32_t afBestSharpness_ = 0;
	int32_t afBestPos_ = 220;
	uint32_t afBaselineSharpness_ = 0;
	uint8_t afBaselineLuma_ = 118;
	int afDriftFrames_ = 0;
	int afCooldownFrames_ = 0;

private:
	void tryPipeline(unsigned int code, const Size &size);
	static std::vector<const MediaPad *> routedSourcePads(MediaPad *sink);

	void converterInputDone(FrameBuffer *buffer);
	void converterOutputDone(FrameBuffer *buffer);
};

class SimpleCameraConfiguration : public CameraConfiguration
{
public:
	SimpleCameraConfiguration(Camera *camera, SimpleCameraData *data);

	Status validate() override;

	const SimpleCameraData::Configuration *pipeConfig() const
	{
		return pipeConfig_;
	}

	bool needConversion() const { return needConversion_; }
	const Transform &combinedTransform() const { return combinedTransform_; }

private:
	/*
	 * The SimpleCameraData instance is guaranteed to be valid as long as
	 * the corresponding Camera instance is valid. In order to borrow a
	 * reference to the camera data, store a new reference to the camera.
	 */
	std::shared_ptr<Camera> camera_;
	SimpleCameraData *data_;

	const SimpleCameraData::Configuration *pipeConfig_;
	bool needConversion_;
	Transform combinedTransform_;
};

class SimplePipelineHandler : public PipelineHandler
{
public:
	SimplePipelineHandler(CameraManager *manager);

	std::unique_ptr<CameraConfiguration> generateConfiguration(Camera *camera,
								   Span<const StreamRole> roles) override;
	int configure(Camera *camera, CameraConfiguration *config) override;

	int exportFrameBuffers(Camera *camera, Stream *stream,
			       std::vector<std::unique_ptr<FrameBuffer>> *buffers) override;

	int start(Camera *camera, const ControlList *controls) override;
	void stopDevice(Camera *camera) override;

	bool match(DeviceEnumerator *enumerator) override;

	V4L2VideoDevice *video(const MediaEntity *entity);
	V4L2Subdevice *subdev(const MediaEntity *entity);
	MediaDevice *converter() { return converter_; }
	MediaDevice *media() { return media_; }
	bool useSwConverter() const { return useSwConverter_; }

protected:
	int queueRequestDevice(Camera *camera, Request *request) override;

private:
	static constexpr unsigned int kNumInternalBuffers = 3;

	struct EntityData {
		std::unique_ptr<V4L2VideoDevice> video;
		std::unique_ptr<V4L2Subdevice> subdev;
		std::map<const MediaPad *, SimpleCameraData *> owners;
	};

	SimpleCameraData *cameraData(Camera *camera)
	{
		return static_cast<SimpleCameraData *>(camera->_d());
	}

	std::vector<MediaEntity *> locateSensors();
	static int resetRoutingTable(V4L2Subdevice *subdev);

	const MediaPad *acquirePipeline(SimpleCameraData *data);
	void releasePipeline(SimpleCameraData *data);

	MediaDevice *media_;
	std::map<const MediaEntity *, EntityData> entities_;

	MediaDevice *converter_;
	bool useSwConverter_ = false;
};

/* -----------------------------------------------------------------------------
 * Camera Data
 */

SimpleCameraData::SimpleCameraData(SimplePipelineHandler *pipe,
				   unsigned int numStreams,
				   MediaEntity *sensor)
	: Camera::Private(pipe), streams_(numStreams)
{
	int ret;

	/*
	 * Find the shortest path from the camera sensor to a video capture
	 * device using the breadth-first search algorithm. This heuristic will
	 * be most likely to skip paths that aren't suitable for the simple
	 * pipeline handler on more complex devices, and is guaranteed to
	 * produce a valid path on all devices that have a single option.
	 *
	 * For instance, on the IPU-based i.MX6Q, the shortest path will skip
	 * encoders and image converters, and will end in a CSI capture device.
	 */
	std::unordered_set<MediaEntity *> visited;
	std::queue<std::tuple<MediaEntity *, MediaPad *>> queue;

	/* Remember at each entity where we came from. */
	std::unordered_map<MediaEntity *, Entity> parents;
	MediaEntity *entity = nullptr;
	MediaEntity *video = nullptr;
	MediaPad *sinkPad;

	queue.push({ sensor, nullptr });

	while (!queue.empty()) {
		std::tie(entity, sinkPad) = queue.front();
		queue.pop();

		/* Found the capture device. */
		if (entity->function() == MEDIA_ENT_F_IO_V4L) {
			LOG(SimplePipeline, Debug)
				<< "Found capture device " << entity->name();
			video = entity;
			break;
		}

		visited.insert(entity);

		/*
		 * Add direct downstream entities to the search queue. If the
		 * current entity supports the subdev internal routing API,
		 * restrict the search to downstream entities reachable through
		 * active routes.
		 */

		std::vector<const MediaPad *> pads;
		bool supportsRouting = false;

		if (sinkPad) {
			pads = routedSourcePads(sinkPad);
			if (!pads.empty())
				supportsRouting = true;
		}

		if (pads.empty()) {
			for (const MediaPad *pad : entity->pads()) {
				if (!(pad->flags() & MEDIA_PAD_FL_SOURCE))
					continue;
				pads.push_back(pad);
			}
		}

		for (const MediaPad *pad : pads) {
			for (MediaLink *link : pad->links()) {
				MediaEntity *next = link->sink()->entity();
				if (visited.find(next) == visited.end()) {
					queue.push({ next, link->sink() });

					Entity e{ entity, supportsRouting, sinkPad, pad, link };
					parents.insert({ next, e });
				}
			}
		}
	}

	if (!video)
		return;

	/*
	 * With the parents, we can follow back our way from the capture device
	 * to the sensor. Store all the entities in the pipeline, from the
	 * camera sensor to the video node, in entities_.
	 */
	entities_.push_front({ entity, false, sinkPad, nullptr, nullptr });

	for (auto it = parents.find(entity); it != parents.end();
	     it = parents.find(entity)) {
		const Entity &e = it->second;
		entities_.push_front(e);
		entity = e.entity;
	}

	/* Finally also remember the sensor. */
	sensor_ = std::make_unique<CameraSensor>(sensor);
	ret = sensor_->init();
	if (ret) {
		sensor_.reset();
		return;
	}

	LOG(SimplePipeline, Debug)
		<< "Found pipeline: "
		<< utils::join(entities_, " -> ",
			       [](const Entity &e) {
				       std::string s = "[";
				       if (e.sink)
					       s += std::to_string(e.sink->index()) + "|";
				       s += e.entity->name();
				       if (e.source)
					       s += "|" + std::to_string(e.source->index());
				       s += "]";
				       return s;
			       });
}

SimplePipelineHandler *SimpleCameraData::pipe()
{
	return static_cast<SimplePipelineHandler *>(Camera::Private::pipe());
}

int SimpleCameraData::init()
{
	SimplePipelineHandler *pipe = SimpleCameraData::pipe();
	int ret;

	/* Open the converter, if any. */
	MediaDevice *converter = pipe->converter();
	if (converter) {
		converter_ = ConverterFactoryBase::create(converter);
		if (!converter_) {
			LOG(SimplePipeline, Warning)
				<< "Failed to create converter, disabling format conversion";
			converter_.reset();
		} else {
			converter_->inputBufferReady.connect(this, &SimpleCameraData::converterInputDone);
			converter_->outputBufferReady.connect(this, &SimpleCameraData::converterOutputDone);
		}
	} else if (pipe->useSwConverter()) {
		auto swIsp = std::make_unique<SwIspConverter>(pipe->media());
		if (swIsp->isValid()) {
			swIsp_ = swIsp.get();
			converter_ = std::move(swIsp);
			converter_->inputBufferReady.connect(this, &SimpleCameraData::converterInputDone);
			converter_->outputBufferReady.connect(this, &SimpleCameraData::converterOutputDone);
		} else {
			LOG(SimplePipeline, Warning)
				<< "Failed to initialize SwIspConverter";
		}
	}

	video_ = pipe->video(entities_.back().entity);
	ASSERT(video_);

	/*
	 * Setup links first as some subdev drivers take active links into
	 * account to propagate TRY formats. Such is life :-(
	 */
	ret = setupLinks();
	if (ret < 0)
		return ret;

	/*
	 * Generate the list of possible pipeline configurations by trying each
	 * media bus format and size supported by the sensor.
	 */
	for (unsigned int code : sensor_->mbusCodes()) {
		for (const Size &size : sensor_->sizes(code))
			tryPipeline(code, size);
	}

	if (configs_.empty()) {
		LOG(SimplePipeline, Error) << "No valid configuration found";
		return -EINVAL;
	}

	/* Map the pixel formats to configurations. */
	for (const Configuration &config : configs_) {
		formats_[config.captureFormat].push_back(&config);

		for (PixelFormat fmt : config.outputFormats)
			formats_[fmt].push_back(&config);
	}

	properties_ = sensor_->properties();
	initZoomAndAfControls();

	return 0;
}

/*
 * Generate a list of supported pipeline configurations for a sensor media bus
 * code and size.
 *
 * First propagate the media bus code and size through the pipeline from the
 * camera sensor to the video node. Then, query the video node for all supported
 * pixel formats compatible with the media bus code. For each pixel format, store
 * a full pipeline configuration in the configs_ vector.
 */
void SimpleCameraData::tryPipeline(unsigned int code, const Size &size)
{
	/*
	 * Propagate the format through the pipeline, and enumerate the
	 * corresponding possible V4L2 pixel formats on the video node.
	 */
	V4L2SubdeviceFormat format{};
	format.mbus_code = code;
	format.size = size;

	int ret = setupFormats(&format, V4L2Subdevice::TryFormat);
	if (ret < 0) {
		/* Pipeline configuration failed, skip this configuration. */
		format.mbus_code = code;
		format.size = size;
		LOG(SimplePipeline, Debug)
			<< "Sensor format " << format
			<< " not supported for this pipeline";
		return;
	}

	V4L2VideoDevice::Formats videoFormats = video_->formats(format.mbus_code);

	LOG(SimplePipeline, Debug)
		<< "Adding configuration for " << format.size
		<< " in pixel formats [ "
		<< utils::join(videoFormats, ", ",
			       [](const auto &f) {
				       return f.first.toString();
			       })
		<< " ]";

	for (const auto &videoFormat : videoFormats) {
		PixelFormat pixelFormat = videoFormat.first.toPixelFormat();
		if (!pixelFormat)
			continue;

		Configuration config;
		config.code = code;
		config.sensorSize = size;
		config.captureFormat = pixelFormat;
		config.captureSize = format.size;

		if (!converter_) {
			config.outputFormats = { pixelFormat };
			config.outputSizes = config.captureSize;
		} else {
			config.outputFormats = converter_->formats(pixelFormat);
			config.outputSizes = converter_->sizes(format.size);
		}

		configs_.push_back(config);
	}
}

int SimpleCameraData::setupLinks()
{
	int ret;

	/*
	 * Configure all links along the pipeline. Some entities may not allow
	 * multiple sink links to be enabled together, even on different sink
	 * pads. We must thus start by disabling all sink links (but the one we
	 * want to enable) before enabling the pipeline link.
	 *
	 * The entities_ list stores entities along with their source link. We
	 * need to process the link in the context of the sink entity, so
	 * record the source link of the current entity as the sink link of the
	 * next entity, and skip the first entity in the loop.
	 */
	MediaLink *sinkLink = nullptr;

	for (SimpleCameraData::Entity &e : entities_) {
		if (!sinkLink) {
			sinkLink = e.sourceLink;
			continue;
		}

		for (MediaPad *pad : e.entity->pads()) {
			/*
			 * If the entity supports the V4L2 internal routing API,
			 * assume that it may carry multiple independent streams
			 * concurrently, and only disable links on the sink and
			 * source pads used by the pipeline.
			 */
			if (e.supportsRouting && pad != e.sink && pad != e.source)
				continue;

			for (MediaLink *link : pad->links()) {
				if (link == sinkLink)
					continue;

				if ((link->flags() & MEDIA_LNK_FL_ENABLED) &&
				    !(link->flags() & MEDIA_LNK_FL_IMMUTABLE)) {
					ret = link->setEnabled(false);
					if (ret < 0)
						return ret;
				}
			}
		}

		if (!(sinkLink->flags() & MEDIA_LNK_FL_ENABLED)) {
			ret = sinkLink->setEnabled(true);
			if (ret < 0)
				return ret;
		}

		sinkLink = e.sourceLink;
	}

	return 0;
}

int SimpleCameraData::setupFormats(V4L2SubdeviceFormat *format,
				   V4L2Subdevice::Whence whence,
				   Transform transform)
{
	SimplePipelineHandler *pipe = SimpleCameraData::pipe();
	int ret;

	/*
	 * Configure the format on the sensor output and propagate it through
	 * the pipeline.
	 */
	ret = sensor_->setFormat(format, transform);
	if (ret < 0)
		return ret;

	for (const Entity &e : entities_) {
		if (!e.sourceLink)
			break;

		MediaLink *link = e.sourceLink;
		MediaPad *source = link->source();
		MediaPad *sink = link->sink();

		if (source->entity() != sensor_->entity()) {
			V4L2Subdevice *subdev = pipe->subdev(source->entity());
			ret = subdev->getFormat(source->index(), format, whence);
			if (ret < 0)
				return ret;
		}

		if (sink->entity()->function() != MEDIA_ENT_F_IO_V4L) {
			V4L2SubdeviceFormat sourceFormat = *format;

			V4L2Subdevice *subdev = pipe->subdev(sink->entity());
			ret = subdev->setFormat(sink->index(), format, whence);
			if (ret < 0)
				return ret;

			if (format->mbus_code != sourceFormat.mbus_code ||
			    format->size != sourceFormat.size) {
				LOG(SimplePipeline, Debug)
					<< "Source '" << source->entity()->name()
					<< "':" << source->index()
					<< " produces " << sourceFormat
					<< ", sink '" << sink->entity()->name()
					<< "':" << sink->index()
					<< " requires " << *format;
				return -EINVAL;
			}
		}

		LOG(SimplePipeline, Debug)
			<< "Link '" << source->entity()->name()
			<< "':" << source->index()
			<< " -> '" << sink->entity()->name()
			<< "':" << sink->index()
			<< " configured with format " << *format;
	}

	return 0;
}

void SimpleCameraData::bufferReady(FrameBuffer *buffer)
{
	SimplePipelineHandler *pipe = SimpleCameraData::pipe();

	/*
	 * If an error occurred during capture, or if the buffer was cancelled,
	 * complete the request, even if the converter is in use as there's no
	 * point converting an erroneous buffer.
	 */
	if (buffer->metadata().status != FrameMetadata::FrameSuccess) {
		if (!useConverter_) {
			/* No conversion, just complete the request. */
			Request *request = buffer->request();
			pipe->completeBuffer(request, buffer);
			pipe->completeRequest(request);
			return;
		}

		/*
		 * The converter is in use. Requeue the internal buffer for
		 * capture (unless the stream is being stopped), and complete
		 * the request with all the user-facing buffers.
		 */
		if (buffer->metadata().status != FrameMetadata::FrameCancelled)
			video_->queueBuffer(buffer);

		if (converterQueue_.empty())
			return;

		Request *request = nullptr;
		for (auto &item : converterQueue_.front()) {
			FrameBuffer *outputBuffer = item.second;
			request = outputBuffer->request();
			pipe->completeBuffer(request, outputBuffer);
		}
		converterQueue_.pop();

		if (request)
			pipe->completeRequest(request);
		return;
	}

	/*
	 * Record the sensor's timestamp in the request metadata. The request
	 * needs to be obtained from the user-facing buffer, as internal
	 * buffers are free-wheeling and have no request associated with them.
	 *
	 * \todo The sensor timestamp should be better estimated by connecting
	 * to the V4L2Device::frameStart signal if the platform provides it.
	 */
	Request *request = buffer->request();

	if (useConverter_ && !converterQueue_.empty()) {
		const std::map<unsigned int, FrameBuffer *> &outputs =
			converterQueue_.front();
		if (!outputs.empty()) {
			FrameBuffer *outputBuffer = outputs.begin()->second;
			if (outputBuffer)
				request = outputBuffer->request();
		}
	}

	if (request)
		request->metadata().set(controls::SensorTimestamp,
					buffer->metadata().timestamp);

	/*
	 * Queue the captured and the request buffer to the converter if format
	 * conversion is needed. If there's no queued request, just requeue the
	 * captured buffer for capture.
	 */
	if (useConverter_) {
		if (converterQueue_.empty()) {
			video_->queueBuffer(buffer);
			return;
		}

		converter_->queueBuffers(buffer, converterQueue_.front());
		converterQueue_.pop();
		return;
	}

	/* Otherwise simply complete the request. */
	populateFrameMetadata(request);
	pipe->completeBuffer(request, buffer);
	pipe->completeRequest(request);
}

void SimpleCameraData::initAutoExposure()
{
	if (!sensor_)
		return;
	const ControlInfoMap &ctrls = sensor_->controls();
	auto expIt = ctrls.find(V4L2_CID_EXPOSURE);
	auto gainIt = ctrls.find(V4L2_CID_ANALOGUE_GAIN);
	ControlList setCtrls(ctrls);
	bool any = false;

	if (expIt != ctrls.end()) {
		aeExpMin_ = expIt->second.min().get<int32_t>();
		aeExpMax_ = expIt->second.max().get<int32_t>();
		int32_t defExp = expIt->second.def().get<int32_t>();
		aeExpCur_ = std::clamp(std::max(defExp, (aeExpMax_ * 2) / 3), aeExpMin_, aeExpMax_);
		setCtrls.set(V4L2_CID_EXPOSURE, aeExpCur_);
		any = true;
	}
	if (gainIt != ctrls.end()) {
		aeGainMin_ = gainIt->second.min().get<int32_t>();
		aeGainMax_ = gainIt->second.max().get<int32_t>();
		aeGainCur_ = std::clamp(aeGainMin_ + (aeGainMax_ - aeGainMin_) / 6,
					aeGainMin_, aeGainMax_);
		setCtrls.set(V4L2_CID_ANALOGUE_GAIN, aeGainCur_);
		any = true;
	}
	aeFrameCounter_ = 0;
	if (any)
		sensor_->setControls(&setCtrls);
}

void SimpleCameraData::updateAutoExposure()
{
	if (!swIsp_ || !sensor_ || aeExpMax_ <= aeExpMin_)
		return;
	if ((++aeFrameCounter_ % 3u) != 0u)
		return;

	int luma = static_cast<int>(swIsp_->lastMeanLuma());
	if (luma >= 96 && luma <= 142)
		return;

	float ratio = 118.0f / static_cast<float>(std::max(luma, 12));
	ratio = std::clamp(ratio, 0.72f, 1.45f);

	int32_t newExp = aeExpCur_;
	int32_t newGain = aeGainCur_;
	if (ratio > 1.0f) {
		if (newExp < aeExpMax_) {
			newExp = std::clamp(static_cast<int32_t>(newExp * ratio), aeExpMin_, aeExpMax_);
		} else if (aeGainMax_ > aeGainMin_) {
			newGain = std::clamp(static_cast<int32_t>(newGain * ratio), aeGainMin_, aeGainMax_);
		}
	} else {
		if (aeGainMax_ > aeGainMin_ && newGain > aeGainMin_) {
			newGain = std::clamp(static_cast<int32_t>(newGain * ratio), aeGainMin_, aeGainMax_);
		} else {
			newExp = std::clamp(static_cast<int32_t>(newExp * ratio), aeExpMin_, aeExpMax_);
		}
	}

	if (newExp != aeExpCur_ || newGain != aeGainCur_) {
		ControlList setCtrls(sensor_->controls());
		if (newExp != aeExpCur_) {
			aeExpCur_ = newExp;
			setCtrls.set(V4L2_CID_EXPOSURE, aeExpCur_);
		}
		if (newGain != aeGainCur_ && aeGainMax_ > aeGainMin_) {
			aeGainCur_ = newGain;
			setCtrls.set(V4L2_CID_ANALOGUE_GAIN, aeGainCur_);
		}
		sensor_->setControls(&setCtrls);
	}
}

void SimpleCameraData::initZoomAndAfControls()
{
	Size maxCaptureSize;
	for (const Configuration &cfg : configs_)
		maxCaptureSize.expandTo(cfg.captureSize);

	const Span<const Rectangle> activeRects =
		properties_.get(properties::PixelArrayActiveAreas)
			.value_or(Span<const Rectangle>{});
	if (!activeRects.empty() && !activeRects[0].size().isNull()) {
		activeSensorRect_ = activeRects[0];
		activeSensorSize_ = activeRects[0].size();
	} else {
		Size propSize = properties_.get(properties::PixelArraySize)
					.value_or(maxCaptureSize);
		activeSensorSize_ = propSize.isNull() ? maxCaptureSize : propSize;
		if (activeSensorSize_.isNull())
			activeSensorSize_ = Size(1920, 1080);
		activeSensorRect_ = Rectangle(0, 0, activeSensorSize_);
	}

	currentCaptureSize_ = maxCaptureSize.isNull() ? activeSensorSize_ : maxCaptureSize;

	ControlInfoMap::Map ctrls;
	if (swIsp_) {
		unsigned int minW = std::max(64u, (activeSensorSize_.width / 8u) & ~1u);
		unsigned int minH = std::max(48u, (activeSensorSize_.height / 8u) & ~1u);
		minW = std::min(minW, activeSensorSize_.width);
		minH = std::min(minH, activeSensorSize_.height);
		minScalerCrop_ = Rectangle(activeSensorRect_.x, activeSensorRect_.y, minW, minH);
		Rectangle maxCrop = activeSensorRect_;
		activeScalerCrop_ = maxCrop;
		ctrls[&controls::ScalerCrop] = ControlInfo(minScalerCrop_, maxCrop, maxCrop);
	}

	CameraLens *lens = sensor_ ? sensor_->focusLens() : nullptr;
	if (lens && swIsp_) {
		hasAf_ = true;
		const ControlInfoMap &lensCtrls = lens->controls();
		auto focusIt = lensCtrls.find(V4L2_CID_FOCUS_ABSOLUTE);
		if (focusIt != lensCtrls.end()) {
			vcmMin_ = focusIt->second.min().get<int32_t>();
			vcmMax_ = focusIt->second.max().get<int32_t>();
		}
		if (vcmMax_ <= vcmMin_) {
			vcmMin_ = 0;
			vcmMax_ = 1023;
		}
		int32_t span = vcmMax_ - vcmMin_;
		vcmInf_ = vcmMin_;
		vcmMacro_ = vcmMin_ + (span * 92) / 100;
		vcmPos_ = vcmMin_ + (span * 22) / 100;
		afBestPos_ = vcmPos_;
		afMode_ = 4; /* ANDROID_CONTROL_AF_MODE_CONTINUOUS_PICTURE */
		afState_ = 0;

		Rectangle maxCrop = activeSensorRect_;
		ctrls[&controls::draft::LensFocusDistance] = ControlInfo(0.0f, 10.0f, 0.0f);
		ctrls[&controls::AfMode] = ControlInfo(0, 5, 4);
		ctrls[&controls::AfTrigger] = ControlInfo(0, 2, 0);
		ctrls[&controls::AfWindows] = ControlInfo(Rectangle{}, maxCrop, Rectangle{});
	}

	if (!ctrls.empty())
		controlInfo_ = ControlInfoMap(std::move(ctrls), controls::controls);
}

Rectangle SimpleCameraData::scaleActiveToCapture(const Rectangle &r) const
{
	if (activeSensorSize_.width == 0 || activeSensorSize_.height == 0 ||
	    currentCaptureSize_.width == 0 || currentCaptureSize_.height == 0 ||
	    r.width == 0 || r.height == 0)
		return Rectangle{};

	int relX = std::max(0, r.x - activeSensorRect_.x);
	int relY = std::max(0, r.y - activeSensorRect_.y);
	int x = static_cast<int>(
		(static_cast<int64_t>(relX) * currentCaptureSize_.width) /
		activeSensorSize_.width) & ~1;
	int y = static_cast<int>(
		(static_cast<int64_t>(relY) * currentCaptureSize_.height) /
		activeSensorSize_.height) & ~1;
	unsigned int w = static_cast<unsigned int>(
		(static_cast<uint64_t>(r.width) * currentCaptureSize_.width) /
		activeSensorSize_.width) & ~1u;
	unsigned int h = static_cast<unsigned int>(
		(static_cast<uint64_t>(r.height) * currentCaptureSize_.height) /
		activeSensorSize_.height) & ~1u;

	if (w == 0) w = 2;
	if (h == 0) h = 2;
	if (w > currentCaptureSize_.width) w = currentCaptureSize_.width & ~1u;
	if (h > currentCaptureSize_.height) h = currentCaptureSize_.height & ~1u;
	if (static_cast<unsigned int>(x) + w > currentCaptureSize_.width)
		x = static_cast<int>((currentCaptureSize_.width - w) & ~1u);
	if (static_cast<unsigned int>(y) + h > currentCaptureSize_.height)
		y = static_cast<int>((currentCaptureSize_.height - h) & ~1u);

	return Rectangle(x, y, w, h);
}

void SimpleCameraData::setLensPosition(int32_t pos)
{
	if (!hasAf_ || !sensor_ || !sensor_->focusLens())
		return;

	int32_t clamped = std::clamp(pos, vcmMin_, vcmMax_);
	if (clamped != vcmPos_) {
		sensor_->focusLens()->setFocusPosition(clamped);
		vcmPos_ = clamped;
		lensState_ = 1; /* ANDROID_LENS_STATE_MOVING */
		lensMovingFrames_ = 2;
		afSettleFrames_ = 2;
	} else {
		afSettleFrames_ = 0;
	}

	float span = static_cast<float>(std::max(1, vcmMacro_ - vcmInf_));
	focusDistanceDiopters_ = std::clamp(
		(static_cast<float>(vcmPos_ - vcmInf_) / span) * 10.0f, 0.0f, 10.0f);
}

void SimpleCameraData::resetZoomAndAfForSession(const Size &captureSize)
{
	currentCaptureSize_ = captureSize.isNull() ? activeSensorSize_ : captureSize;
	activeScalerCrop_ = activeSensorRect_;
	activeAfWindow_ = Rectangle{};
	if (swIsp_) {
		swIsp_->setCropRegion(Rectangle(0, 0, currentCaptureSize_));
		swIsp_->setAfWindow(Rectangle{});
		lastSeenSharpSeq_ = swIsp_->lastSharpnessSeq();
	}

	afSweepStage_ = AfSweepStage::Idle;
	afSweepCandidates_.clear();
	afSweepIndex_ = 0;
	afSweepLockOnDone_ = false;
	afFullRange_ = true;
	afWindowDirty_ = false;
	afSettleFrames_ = 0;
	afDriftFrames_ = 0;
	afCooldownFrames_ = 0;
	lensState_ = 0;
	lensMovingFrames_ = 0;

	if (hasAf_ && sensor_ && sensor_->focusLens()) {
		sensor_->focusLens()->setFocusPosition(vcmPos_);
		if (afMode_ == 3 || afMode_ == 4)
			startAfSweep(false, true);
		else
			afState_ = 0;
	}
}

void SimpleCameraData::startAfSweep(bool activeTrigger, bool fullRange)
{
	if (!hasAf_ || !swIsp_)
		return;

	afSweepCandidates_.clear();
	const int32_t span = std::max(128, vcmMacro_ - vcmInf_);
	const int32_t coarseStep = std::max(40, span / 10);
	int32_t lo = vcmInf_;
	int32_t hi = vcmMacro_;
	if (!fullRange) {
		lo = std::max(vcmInf_, vcmPos_ - coarseStep * 3);
		hi = std::min(vcmMacro_, vcmPos_ + coarseStep * 3);
	}
	for (int32_t p = lo; p <= hi; p += coarseStep)
		afSweepCandidates_.push_back(p);
	if (afSweepCandidates_.empty() || afSweepCandidates_.back() < hi)
		afSweepCandidates_.push_back(hi);

	afSweepStage_ = AfSweepStage::Coarse;
	afSweepIndex_ = 0;
	afBestSharpness_ = 0;
	afBestPos_ = vcmPos_;
	afSweepLockOnDone_ = activeTrigger;
	afFullRange_ = fullRange;
	afWindowDirty_ = false;
	afState_ = activeTrigger ? 3 /* ACTIVE_SCAN */ : 1 /* PASSIVE_SCAN */;
	lensState_ = 1; /* MOVING */

	setLensPosition(afSweepCandidates_[0]);
}

void SimpleCameraData::applyRequestControls(Request *request)
{
	if (!request)
		return;

	const ControlList &ctrls = request->controls();

	if (swIsp_ && ctrls.contains(controls::SCALER_CROP)) {
		const auto &cropOpt = ctrls.get(controls::ScalerCrop);
		if (cropOpt) {
			Rectangle req = *cropOpt;
			unsigned int w = std::clamp(req.width,
						    minScalerCrop_.width,
						    activeSensorSize_.width) & ~1u;
			unsigned int h = std::clamp(req.height,
						    minScalerCrop_.height,
						    activeSensorSize_.height) & ~1u;
			int minX = activeSensorRect_.x;
			int maxX = activeSensorRect_.x + static_cast<int>(activeSensorSize_.width - w);
			int minY = activeSensorRect_.y;
			int maxY = activeSensorRect_.y + static_cast<int>(activeSensorSize_.height - h);
			int x = std::clamp(req.x, minX, maxX);
			int y = std::clamp(req.y, minY, maxY);
			activeScalerCrop_ = Rectangle(x, y, w, h);
			swIsp_->setCropRegion(scaleActiveToCapture(activeScalerCrop_));
		}
	}

	if (!hasAf_)
		return;

	if (ctrls.contains(controls::AF_WINDOWS)) {
		const auto &winsOpt = ctrls.get(controls::AfWindows);
		if (winsOpt && !winsOpt->empty()) {
			const Rectangle &w0 = (*winsOpt)[0];
			Rectangle nextWin{};
			if (w0.width >= 16 && w0.height >= 16 &&
			    (w0.width < activeSensorSize_.width - 4 ||
			     w0.height < activeSensorSize_.height - 4)) {
				unsigned int rw = std::min(w0.width, activeSensorSize_.width);
				unsigned int rh = std::min(w0.height, activeSensorSize_.height);
				int minX = activeSensorRect_.x;
				int maxX = activeSensorRect_.x + static_cast<int>(activeSensorSize_.width - rw);
				int minY = activeSensorRect_.y;
				int maxY = activeSensorRect_.y + static_cast<int>(activeSensorSize_.height - rh);
				int rx = std::clamp(w0.x, minX, maxX);
				int ry = std::clamp(w0.y, minY, maxY);
				nextWin = Rectangle(rx, ry, rw, rh);
			}
			if (nextWin != activeAfWindow_) {
				bool hadCustom = activeAfWindow_.width > 0 && activeAfWindow_.height > 0;
				activeAfWindow_ = nextWin;
				if (swIsp_)
					swIsp_->setAfWindow(scaleActiveToCapture(activeAfWindow_));
				if (activeAfWindow_.width > 0 && activeAfWindow_.height > 0)
					afWindowDirty_ = true;
				else if (hadCustom)
					afCooldownFrames_ = 0;
			}
		}
	}

	const int32_t trig = ctrls.contains(controls::AF_TRIGGER)
			   ? ctrls.get(controls::AfTrigger).value_or(0)
			   : 0;

	if (ctrls.contains(controls::AF_MODE)) {
		int32_t newMode = ctrls.get(controls::AfMode).value_or(afMode_);
		if (newMode != afMode_) {
			afMode_ = newMode;
			if (afMode_ == 0) {
				/* ANDROID_CONTROL_AF_MODE_OFF (manual focus) */
				afSweepStage_ = AfSweepStage::Idle;
				afSweepLockOnDone_ = false;
				afState_ = 0; /* INACTIVE */
				lensState_ = 0;
			} else if (afMode_ == 3 || afMode_ == 4) {
				/* CONTINUOUS_VIDEO / CONTINUOUS_PICTURE */
				afSweepLockOnDone_ = false;
				if (afSweepStage_ != AfSweepStage::Idle) {
					afState_ = 1; /* PASSIVE_SCAN */
				} else if (afBaselineSharpness_ > 0 && !afWindowDirty_) {
					afState_ = 2; /* PASSIVE_FOCUSED */
					lensState_ = 0;
					afDriftFrames_ = 0;
					afCooldownFrames_ = 0;
				} else {
					startAfSweep(false, true);
				}
			} else {
				/*
				 * AUTO / MACRO: preserve an already-triggered active sweep or
				 * completed focus lock when Camera2/CameraX pipelines the
				 * repeating AF_MODE switch right after AF_TRIGGER_START.
				 */
				if (trig != 2 && afSweepStage_ != AfSweepStage::Idle && afSweepLockOnDone_) {
					afState_ = 3; /* ACTIVE_SCAN */
				} else if (trig != 2 && afState_ == 4 && !afWindowDirty_) {
					lensState_ = 0;
				} else {
					afSweepStage_ = AfSweepStage::Idle;
					afSweepLockOnDone_ = false;
					afState_ = 0; /* INACTIVE */
					lensState_ = 0;
				}
			}
		}
	}

	if (afMode_ == 0 && ctrls.contains(controls::draft::LENS_FOCUS_DISTANCE)) {
		float diopters = std::clamp(
			ctrls.get(controls::draft::LensFocusDistance).value_or(0.0f),
			0.0f, 10.0f);
		int32_t targetPos = vcmInf_ + static_cast<int32_t>(
			std::lround((diopters / 10.0f) * (vcmMacro_ - vcmInf_)));
		setLensPosition(targetPos);
		focusDistanceDiopters_ = diopters;
	}

	if (trig == 1 /* ANDROID_CONTROL_AF_TRIGGER_START */) {
		if (afMode_ == 1 || afMode_ == 2) {
			if (afSweepStage_ != AfSweepStage::Idle && !afWindowDirty_) {
				afSweepLockOnDone_ = true;
				afState_ = 3; /* ACTIVE_SCAN */
			} else {
				startAfSweep(true, true);
			}
		} else if (afMode_ == 3 || afMode_ == 4) {
			if (afWindowDirty_ || afBaselineSharpness_ == 0) {
				startAfSweep(true, true);
			} else if (afSweepStage_ != AfSweepStage::Idle) {
				afSweepLockOnDone_ = true;
				afState_ = 3; /* ACTIVE_SCAN */
			} else {
				afState_ = 4; /* FOCUSED_LOCKED */
				lensState_ = 0;
			}
		}
	} else if (trig == 2 /* ANDROID_CONTROL_AF_TRIGGER_CANCEL */) {
		afSweepStage_ = AfSweepStage::Idle;
		afSweepLockOnDone_ = false;
		lensState_ = 0;
		if (afMode_ == 3 || afMode_ == 4) {
			afState_ = (afBaselineSharpness_ > 0) ? 2 /* PASSIVE_FOCUSED */ : 0;
		} else {
			afState_ = 0; /* INACTIVE */
		}
	} else if (afWindowDirty_ && (afMode_ == 3 || afMode_ == 4) && afState_ != 4) {
		startAfSweep(false, true);
	}
}

void SimpleCameraData::updateAutoFocus()
{
	if (!hasAf_ || !swIsp_)
		return;

	uint32_t seq = swIsp_->lastSharpnessSeq();
	if (seq == lastSeenSharpSeq_)
		return;
	lastSeenSharpSeq_ = seq;

	if (lensMovingFrames_ > 0) {
		--lensMovingFrames_;
		if (lensMovingFrames_ == 0 && afSweepStage_ == AfSweepStage::Idle)
			lensState_ = 0;
	}

	if (afMode_ == 0) {
		afState_ = 0;
		return;
	}

	const uint32_t sharp = swIsp_->lastSharpness();
	const uint8_t luma = swIsp_->lastMeanLuma();

	if (afSweepStage_ != AfSweepStage::Idle) {
		lensState_ = 1;
		if (afSettleFrames_ > 0) {
			--afSettleFrames_;
			return;
		}

		if (sharp >= afBestSharpness_) {
			afBestSharpness_ = sharp;
			afBestPos_ = afSweepCandidates_[afSweepIndex_];
		}

		bool earlyStop = false;
		if (afSweepStage_ == AfSweepStage::Coarse &&
		    afSweepIndex_ >= 2 &&
		    afBestSharpness_ > 60 &&
		    afSweepCandidates_[afSweepIndex_] > afBestPos_ &&
		    sharp < (afBestSharpness_ * 72u) / 100u) {
			earlyStop = true;
		}

		if (!earlyStop && afSweepIndex_ + 1 < afSweepCandidates_.size()) {
			++afSweepIndex_;
			setLensPosition(afSweepCandidates_[afSweepIndex_]);
			return;
		}

		if (afSweepStage_ == AfSweepStage::Coarse) {
			const int32_t span = std::max(128, vcmMacro_ - vcmInf_);
			const int32_t coarseStep = std::max(40, span / 10);
			if (!afFullRange_ && !earlyStop && !afSweepCandidates_.empty()) {
				if (afBestPos_ == afSweepCandidates_.front() && afBestPos_ > vcmInf_) {
					for (int32_t p = afBestPos_ - coarseStep; p > vcmInf_; p -= coarseStep)
						afSweepCandidates_.push_back(p);
					afSweepCandidates_.push_back(vcmInf_);
					afFullRange_ = true;
					++afSweepIndex_;
					setLensPosition(afSweepCandidates_[afSweepIndex_]);
					return;
				}
				if (afBestPos_ == afSweepCandidates_.back() && afBestPos_ < vcmMacro_) {
					for (int32_t p = afBestPos_ + coarseStep; p < vcmMacro_; p += coarseStep)
						afSweepCandidates_.push_back(p);
					afSweepCandidates_.push_back(vcmMacro_);
					afFullRange_ = true;
					++afSweepIndex_;
					setLensPosition(afSweepCandidates_[afSweepIndex_]);
					return;
				}
			}

			const int32_t fineStep = std::max(14, span / 32);
			int32_t center = afBestPos_;
			afSweepCandidates_.clear();
			for (int d = -2; d <= 2; ++d) {
				if (d == 0)
					continue;
				int32_t cand = std::clamp(center + d * fineStep, vcmInf_, vcmMacro_);
				if (std::find(afSweepCandidates_.begin(), afSweepCandidates_.end(), cand) ==
				    afSweepCandidates_.end())
					afSweepCandidates_.push_back(cand);
			}
			if (!afSweepCandidates_.empty()) {
				afSweepStage_ = AfSweepStage::Fine;
				afSweepIndex_ = 0;
				setLensPosition(afSweepCandidates_[0]);
				return;
			}
		}

		/* Sweep completed: move lens to peak contrast position */
		afSweepStage_ = AfSweepStage::Idle;
		setLensPosition(afBestPos_);
		afSettleFrames_ = 0;
		LOG(SimplePipeline, Debug)
			<< "AF converged at VCM " << afBestPos_
			<< " (sharpness=" << afBestSharpness_
			<< ", active=" << afSweepLockOnDone_ << ")";
		afBaselineSharpness_ = std::max(1u, afBestSharpness_);
		afBaselineLuma_ = luma;
		afDriftFrames_ = 0;
		afCooldownFrames_ = 15;
		lensState_ = 0;
		lensMovingFrames_ = 0;
		afState_ = afSweepLockOnDone_ ? 4 /* FOCUSED_LOCKED */ : 2 /* PASSIVE_FOCUSED */;
		afSweepLockOnDone_ = false;
		return;
	}

	/* Continuous AF scene-change monitor when unlocked */
	if ((afMode_ == 3 || afMode_ == 4) && afState_ != 4 /* FOCUSED_LOCKED */) {
		if (afCooldownFrames_ > 0) {
			--afCooldownFrames_;
			afBaselineSharpness_ = (afBaselineSharpness_ * 3u + std::max(1u, sharp)) / 4u;
			afBaselineLuma_ = static_cast<uint8_t>((static_cast<int>(afBaselineLuma_) * 3 + luma) / 4);
			return;
		}

		bool sharpChanged = (sharp < (afBaselineSharpness_ * 72u) / 100u) ||
				    (sharp > (afBaselineSharpness_ * 138u) / 100u + 16u);
		bool lumaChanged = std::abs(static_cast<int>(luma) - static_cast<int>(afBaselineLuma_)) > 28;
		if (sharpChanged || lumaChanged) {
			if (++afDriftFrames_ >= 5) {
				afDriftFrames_ = 0;
				startAfSweep(false, false);
			}
		} else {
			afDriftFrames_ = 0;
		}
	}
}

void SimpleCameraData::populateFrameMetadata(Request *request)
{
	if (!request)
		return;

	ControlList &meta = request->metadata();
	if (swIsp_ && !activeScalerCrop_.isNull())
		meta.set(controls::ScalerCrop, activeScalerCrop_);

	if (hasAf_) {
		meta.set(controls::AfState, afState_);
		meta.set(controls::draft::LensState, lensState_);
		meta.set(controls::draft::LensFocusDistance, focusDistanceDiopters_);
	}
}

void SimpleCameraData::converterInputDone(FrameBuffer *buffer)
{
	updateAutoExposure();
	updateAutoFocus();
	/* Queue the input buffer back for capture. */
	video_->queueBuffer(buffer);
}

void SimpleCameraData::converterOutputDone(FrameBuffer *buffer)
{
	SimplePipelineHandler *pipe = SimpleCameraData::pipe();

	/* Complete the buffer and the request. */
	Request *request = buffer->request();
	populateFrameMetadata(request);
	if (pipe->completeBuffer(request, buffer)) {
		pipe->completeRequest(request);
	}
}

/* Retrieve all source pads connected to a sink pad through active routes. */
std::vector<const MediaPad *> SimpleCameraData::routedSourcePads(MediaPad *sink)
{
	MediaEntity *entity = sink->entity();
	std::unique_ptr<V4L2Subdevice> subdev =
		std::make_unique<V4L2Subdevice>(entity);

	int ret = subdev->open();
	if (ret < 0)
		return {};

	V4L2Subdevice::Routing routing = {};
	ret = subdev->getRouting(&routing, V4L2Subdevice::ActiveFormat);
	if (ret < 0)
		return {};

	std::vector<const MediaPad *> pads;

	for (const struct v4l2_subdev_route &route : routing) {
		if (sink->index() != route.sink_pad ||
		    !(route.flags & V4L2_SUBDEV_ROUTE_FL_ACTIVE))
			continue;

		const MediaPad *pad = entity->getPadByIndex(route.source_pad);
		if (!pad) {
			LOG(SimplePipeline, Warning)
				<< "Entity " << entity->name()
				<< " has invalid route source pad "
				<< route.source_pad;
		}

		pads.push_back(pad);
	}

	return pads;
}

/* -----------------------------------------------------------------------------
 * Camera Configuration
 */

SimpleCameraConfiguration::SimpleCameraConfiguration(Camera *camera,
						     SimpleCameraData *data)
	: CameraConfiguration(), camera_(camera->shared_from_this()),
	  data_(data), pipeConfig_(nullptr)
{
}

CameraConfiguration::Status SimpleCameraConfiguration::validate()
{
	const CameraSensor *sensor = data_->sensor_.get();
	Status status = Valid;

	if (config_.empty())
		return Invalid;

	Transform requestedTransform = transform;
	combinedTransform_ = sensor->validateTransform(&transform);
	if (transform != requestedTransform)
		status = Adjusted;

	/* Cap the number of entries to the available streams. */
	if (config_.size() > data_->streams_.size()) {
		config_.resize(data_->streams_.size());
		status = Adjusted;
	}

	/* Find the largest stream size. */
	Size maxStreamSize;
	for (const StreamConfiguration &cfg : config_)
		maxStreamSize.expandTo(cfg.size);

	LOG(SimplePipeline, Debug)
		<< "Largest stream size is " << maxStreamSize;

	/*
	 * Find the best configuration for the pipeline using a heuristic.
	 * First select the pixel format based on the streams (which are
	 * considered ordered from highest to lowest priority). Default to the
	 * first pipeline configuration if no streams request a supported pixel
	 * format.
	 */
	const std::vector<const SimpleCameraData::Configuration *> *configs =
		&data_->formats_.begin()->second;

	for (const StreamConfiguration &cfg : config_) {
		auto it = data_->formats_.find(cfg.pixelFormat);
		if (it != data_->formats_.end()) {
			configs = &it->second;
			break;
		}
	}

	/*
	 * \todo Pick the best sensor output media bus format when the
	 * requested pixel format can be produced from multiple sensor media
	 * bus formats.
	 */

	/*
	 * Then pick, among the possible configuration for the pixel format,
	 * the smallest sensor resolution that can accommodate all streams
	 * without upscaling.
	 */
	const SimpleCameraData::Configuration *maxPipeConfig = nullptr;
	pipeConfig_ = nullptr;

	for (const SimpleCameraData::Configuration *pipeConfig : *configs) {
		const Size &size = pipeConfig->captureSize;

		if (size.width >= maxStreamSize.width &&
		    size.height >= maxStreamSize.height) {
			if (!pipeConfig_ || size < pipeConfig_->captureSize)
				pipeConfig_ = pipeConfig;
		}

		if (!maxPipeConfig || maxPipeConfig->captureSize < size)
			maxPipeConfig = pipeConfig;
	}

	/* If no configuration was large enough, select the largest one. */
	if (!pipeConfig_)
		pipeConfig_ = maxPipeConfig;

	LOG(SimplePipeline, Debug)
		<< "Picked "
		<< V4L2SubdeviceFormat{ pipeConfig_->code, pipeConfig_->sensorSize, {} }
		<< " -> " << pipeConfig_->captureSize
		<< "-" << pipeConfig_->captureFormat
		<< " for max stream size " << maxStreamSize;

	/*
	 * Adjust the requested streams.
	 *
	 * Enable usage of the converter when producing multiple streams, as
	 * the video capture device can't capture to multiple buffers.
	 *
	 * It is possible to produce up to one stream without conversion
	 * (provided the format and size match), at the expense of more complex
	 * buffer handling (including allocation of internal buffers to be used
	 * when a request doesn't contain a buffer for the stream that doesn't
	 * require any conversion, similar to raw capture use cases). This is
	 * left as a future improvement.
	 */
	needConversion_ = config_.size() > 1;

	for (unsigned int i = 0; i < config_.size(); ++i) {
		StreamConfiguration &cfg = config_[i];

		/* Adjust the pixel format and size. */
		auto it = std::find(pipeConfig_->outputFormats.begin(),
				    pipeConfig_->outputFormats.end(),
				    cfg.pixelFormat);
		if (it == pipeConfig_->outputFormats.end())
			it = pipeConfig_->outputFormats.begin();

		PixelFormat pixelFormat = *it;
		if (cfg.pixelFormat != pixelFormat) {
			LOG(SimplePipeline, Debug) << "Adjusting pixel format";
			cfg.pixelFormat = pixelFormat;
			status = Adjusted;
		}

		if (!pipeConfig_->outputSizes.contains(cfg.size)) {
			LOG(SimplePipeline, Debug)
				<< "Adjusting size from " << cfg.size
				<< " to " << pipeConfig_->captureSize;
			cfg.size = pipeConfig_->captureSize;
			status = Adjusted;
		}

		/* \todo Create a libcamera core class to group format and size */
		if (cfg.pixelFormat != pipeConfig_->captureFormat ||
		    cfg.size != pipeConfig_->captureSize)
			needConversion_ = true;

		/* Set the stride, frameSize and bufferCount. */
		if (needConversion_) {
			std::tie(cfg.stride, cfg.frameSize) =
				data_->converter_->strideAndFrameSize(cfg.pixelFormat,
								      cfg.size);
			if (cfg.stride == 0)
				return Invalid;
		} else {
			V4L2DeviceFormat format;
			format.fourcc = data_->video_->toV4L2PixelFormat(cfg.pixelFormat);
			format.size = cfg.size;

			int ret = data_->video_->tryFormat(&format);
			if (ret < 0)
				return Invalid;

			cfg.stride = format.planes[0].bpl;
			cfg.frameSize = format.planes[0].size;
		}

		cfg.bufferCount = 3;
	}

	return status;
}

/* -----------------------------------------------------------------------------
 * Pipeline Handler
 */

SimplePipelineHandler::SimplePipelineHandler(CameraManager *manager)
	: PipelineHandler(manager), converter_(nullptr)
{
}

std::unique_ptr<CameraConfiguration>
SimplePipelineHandler::generateConfiguration(Camera *camera, Span<const StreamRole> roles)
{
	SimpleCameraData *data = cameraData(camera);
	std::unique_ptr<CameraConfiguration> config =
		std::make_unique<SimpleCameraConfiguration>(camera, data);

	if (roles.empty())
		return config;

	/* Create the formats map. */
	std::map<PixelFormat, std::vector<SizeRange>> formats;

	for (const SimpleCameraData::Configuration &cfg : data->configs_) {
		for (PixelFormat format : cfg.outputFormats)
			formats[format].push_back(cfg.outputSizes);
	}

	/* Sort the sizes and merge any consecutive overlapping ranges. */
	for (auto &[format, sizes] : formats) {
		std::sort(sizes.begin(), sizes.end(),
			  [](SizeRange &a, SizeRange &b) {
				  return a.min != b.min ? a.min < b.min : a.max < b.max;
			  });

		auto cur = sizes.begin();
		auto next = cur;

		while (++next != sizes.end()) {
			if (cur->max.width >= next->min.width &&
			    cur->max.height >= next->min.height)
				cur->max.expandTo(next->max);
			else if (++cur != next)
				*cur = *next;
		}

		sizes.erase(++cur, sizes.end());
	}

	/*
	 * Create the stream configurations. Take the first entry in the formats
	 * map as the default, for lack of a better option.
	 *
	 * \todo Implement a better way to pick the default format
	 */
	for ([[maybe_unused]] StreamRole role : roles) {
		StreamConfiguration cfg{ StreamFormats{ formats } };
		cfg.pixelFormat = formats.begin()->first;
		cfg.size = formats.begin()->second[0].max;

		config->addConfiguration(cfg);
	}

	config->validate();

	return config;
}

int SimplePipelineHandler::configure(Camera *camera, CameraConfiguration *c)
{
	SimpleCameraConfiguration *config =
		static_cast<SimpleCameraConfiguration *>(c);
	SimpleCameraData *data = cameraData(camera);
	V4L2VideoDevice *video = data->video_;
	int ret;

	/*
	 * Configure links on the pipeline and propagate formats from the
	 * sensor to the video node.
	 */
	ret = data->setupLinks();
	if (ret < 0)
		return ret;

	const SimpleCameraData::Configuration *pipeConfig = config->pipeConfig();
	V4L2SubdeviceFormat format{};
	format.mbus_code = pipeConfig->code;
	format.size = pipeConfig->sensorSize;

	ret = data->setupFormats(&format, V4L2Subdevice::ActiveFormat,
				 config->combinedTransform());
	if (ret < 0)
		return ret;

	/* Configure the video node. */
	V4L2PixelFormat videoFormat = video->toV4L2PixelFormat(pipeConfig->captureFormat);

	V4L2DeviceFormat captureFormat;
	captureFormat.fourcc = videoFormat;
	captureFormat.size = pipeConfig->captureSize;

	ret = video->setFormat(&captureFormat);
	if (ret)
		return ret;

	if (captureFormat.planesCount != 1) {
		LOG(SimplePipeline, Error)
			<< "Planar formats using non-contiguous memory not supported";
		return -EINVAL;
	}

	if (captureFormat.fourcc != videoFormat ||
	    captureFormat.size != pipeConfig->captureSize) {
		LOG(SimplePipeline, Error)
			<< "Unable to configure capture in "
			<< pipeConfig->captureSize << "-" << videoFormat
			<< " (got " << captureFormat << ")";
		return -EINVAL;
	}

	/* Configure the converter if needed. */
	std::vector<std::reference_wrapper<StreamConfiguration>> outputCfgs;
	data->useConverter_ = config->needConversion();

	for (unsigned int i = 0; i < config->size(); ++i) {
		StreamConfiguration &cfg = config->at(i);

		cfg.setStream(&data->streams_[i]);

		if (data->useConverter_)
			outputCfgs.push_back(cfg);
	}

	data->resetZoomAndAfForSession(pipeConfig->captureSize);

	if (outputCfgs.empty())
		return 0;

	StreamConfiguration inputCfg;
	inputCfg.pixelFormat = pipeConfig->captureFormat;
	inputCfg.size = pipeConfig->captureSize;
	inputCfg.stride = captureFormat.planes[0].bpl;
	inputCfg.bufferCount = kNumInternalBuffers;

	return data->converter_->configure(inputCfg, outputCfgs);
}

int SimplePipelineHandler::exportFrameBuffers(Camera *camera, Stream *stream,
					      std::vector<std::unique_ptr<FrameBuffer>> *buffers)
{
	SimpleCameraData *data = cameraData(camera);
	unsigned int count = stream->configuration().bufferCount;

	/*
	 * Export buffers on the converter or capture video node, depending on
	 * whether the converter is used or not.
	 */
	if (data->useConverter_)
		return data->converter_->exportBuffers(data->streamIndex(stream),
						       count, buffers);
	else
		return data->video_->exportBuffers(count, buffers);
}

int SimplePipelineHandler::start(Camera *camera, [[maybe_unused]] const ControlList *controls)
{
	SimpleCameraData *data = cameraData(camera);
	V4L2VideoDevice *video = data->video_;
	int ret;

	const MediaPad *pad = acquirePipeline(data);
	if (pad) {
		LOG(SimplePipeline, Info)
			<< "Failed to acquire pipeline, entity "
			<< pad->entity()->name() << " in use";
		return -EBUSY;
	}

	if (data->useConverter_) {
		/*
		 * When using the converter allocate a fixed number of internal
		 * buffers.
		 */
		ret = video->allocateBuffers(kNumInternalBuffers,
					     &data->converterBuffers_);
	} else {
		/* Otherwise, prepare for using buffers from the only stream. */
		Stream *stream = &data->streams_[0];
		ret = video->importBuffers(stream->configuration().bufferCount);
	}
	if (ret < 0) {
		releasePipeline(data);
		return ret;
	}

	video->bufferReady.connect(data, &SimpleCameraData::bufferReady);

	data->initAutoExposure();
	if (data->hasAf_ && data->sensor_ && data->sensor_->focusLens()) {
		data->sensor_->focusLens()->setFocusPosition(data->vcmPos_);
		if (data->afMode_ == 3 || data->afMode_ == 4)
			data->startAfSweep(false, true);
	}

	ret = video->streamOn();
	if (ret < 0) {
		stop(camera);
		return ret;
	}

	if (data->useConverter_) {
		ret = data->converter_->start();
		if (ret < 0) {
			stop(camera);
			return ret;
		}

		/* Queue all internal buffers for capture. */
		for (std::unique_ptr<FrameBuffer> &buffer : data->converterBuffers_)
			video->queueBuffer(buffer.get());
	}

	return 0;
}

void SimplePipelineHandler::stopDevice(Camera *camera)
{
	SimpleCameraData *data = cameraData(camera);
	V4L2VideoDevice *video = data->video_;

	if (data->useConverter_)
		data->converter_->stop();

	video->streamOff();
	video->releaseBuffers();

	video->bufferReady.disconnect(data, &SimpleCameraData::bufferReady);

	data->converterBuffers_.clear();

	releasePipeline(data);
}

int SimplePipelineHandler::queueRequestDevice(Camera *camera, Request *request)
{
	SimpleCameraData *data = cameraData(camera);
	int ret;

	data->applyRequestControls(request);

	std::map<unsigned int, FrameBuffer *> buffers;

	for (auto &[stream, buffer] : request->buffers()) {
		/*
		 * If conversion is needed, push the buffer to the converter
		 * queue, it will be handed to the converter in the capture
		 * completion handler.
		 */
		if (data->useConverter_) {
			buffers.emplace(data->streamIndex(stream), buffer);
		} else {
			ret = data->video_->queueBuffer(buffer);
			if (ret < 0)
				return ret;
		}
	}

	if (data->useConverter_)
		data->converterQueue_.push(std::move(buffers));

	return 0;
}

/* -----------------------------------------------------------------------------
 * Match and Setup
 */

std::vector<MediaEntity *> SimplePipelineHandler::locateSensors()
{
	std::vector<MediaEntity *> entities;

	/*
	 * Gather all the camera sensor entities based on the function they
	 * expose.
	 */
	for (MediaEntity *entity : media_->entities()) {
		if (entity->function() == MEDIA_ENT_F_CAM_SENSOR)
			entities.push_back(entity);
	}

	if (entities.empty())
		return {};

	/*
	 * Sensors can be made of multiple entities. For instance, a raw sensor
	 * can be connected to an ISP, and the combination of both should be
	 * treated as one sensor. To support this, as a crude heuristic, check
	 * the downstream entity from the camera sensor, and if it is an ISP,
	 * use it instead of the sensor.
	 */
	std::vector<MediaEntity *> sensors;

	for (MediaEntity *entity : entities) {
		/*
		 * Locate the downstream entity by following the first link
		 * from a source pad.
		 */
		const MediaLink *link = nullptr;

		for (const MediaPad *pad : entity->pads()) {
			if ((pad->flags() & MEDIA_PAD_FL_SOURCE) &&
			    !pad->links().empty()) {
				link = pad->links()[0];
				break;
			}
		}

		if (!link)
			continue;

		MediaEntity *remote = link->sink()->entity();
		if (remote->function() == MEDIA_ENT_F_PROC_VIDEO_ISP)
			sensors.push_back(remote);
		else
			sensors.push_back(entity);
	}

	/*
	 * Remove duplicates, in case multiple sensors are connected to the
	 * same ISP, filter out parked IR subdevs, and order Main Back (0) ->
	 * Main Front (1) -> Ultrawide Back (2) deterministically.
	 */
	std::sort(sensors.begin(), sensors.end());
	auto last = std::unique(sensors.begin(), sensors.end());
	sensors.erase(last, sensors.end());

	sensors.erase(std::remove_if(sensors.begin(), sensors.end(),
				     [](MediaEntity *e) {
					     return e->name().find("002d") != std::string::npos ||
						    e->name().find("s5k4h7-ir") != std::string::npos;
				     }),
		      sensors.end());

	auto sensorRank = [](const MediaEntity *e) -> int {
		const std::string &n = e->name();
		if (n.find("ov13b10") != std::string::npos)
			return 0;
		if (n.find("s5k4h7") != std::string::npos)
			return 1;
		if (n.find("gc5035") != std::string::npos)
			return 2;
		return 3;
	};
	std::stable_sort(sensors.begin(), sensors.end(),
			 [&](const MediaEntity *a, const MediaEntity *b) {
				 return sensorRank(a) < sensorRank(b);
			 });

	return sensors;
}

int SimplePipelineHandler::resetRoutingTable(V4L2Subdevice *subdev)
{
	/* Reset the media entity routing table to its default state. */
	V4L2Subdevice::Routing routing = {};

	int ret = subdev->getRouting(&routing, V4L2Subdevice::TryFormat);
	if (ret)
		return ret;

	ret = subdev->setRouting(&routing, V4L2Subdevice::ActiveFormat);
	if (ret)
		return ret;

	/*
	 * If the routing table is empty we won't be able to meaningfully use
	 * the subdev.
	 */
	if (routing.empty()) {
		LOG(SimplePipeline, Error)
			<< "Default routing table of " << subdev->deviceNode()
			<< " is empty";
		return -EINVAL;
	}

	LOG(SimplePipeline, Debug)
		<< "Routing table of " << subdev->deviceNode()
		<< " reset to " << routing.toString();

	return 0;
}

bool SimplePipelineHandler::match(DeviceEnumerator *enumerator)
{
	const SimplePipelineInfo *info = nullptr;
	unsigned int numStreams = 1;

	for (const SimplePipelineInfo &inf : supportedDevices) {
		DeviceMatch dm(inf.driver);
		media_ = acquireMediaDevice(enumerator, dm);
		if (media_) {
			info = &inf;
			break;
		}
	}

	if (!media_)
		return false;

	for (const auto &[name, streams] : info->converters) {
		DeviceMatch converterMatch(name);
		converter_ = acquireMediaDevice(enumerator, converterMatch);
		if (converter_) {
			numStreams = streams;
			break;
		}
	}

	if (!converter_ && strcmp(info->driver, "qcom-camss") == 0) {
		useSwConverter_ = true;
		numStreams = 4;
	}

	/* Locate the sensors. */
	std::vector<MediaEntity *> sensors = locateSensors();
	if (sensors.empty()) {
		LOG(SimplePipeline, Error) << "No sensor found";
		return false;
	}

	/*
	 * Create one camera data instance for each sensor and gather all
	 * entities in all pipelines.
	 */
	std::vector<std::unique_ptr<SimpleCameraData>> pipelines;
	std::set<MediaEntity *> entities;

	pipelines.reserve(sensors.size());

	for (MediaEntity *sensor : sensors) {
		std::unique_ptr<SimpleCameraData> data =
			std::make_unique<SimpleCameraData>(this, numStreams, sensor);
		if (!data->isValid()) {
			LOG(SimplePipeline, Error)
				<< "No valid pipeline for sensor '"
				<< sensor->name() << "', skipping";
			continue;
		}

		for (SimpleCameraData::Entity &entity : data->entities_)
			entities.insert(entity.entity);

		pipelines.push_back(std::move(data));
	}

	if (entities.empty())
		return false;

	/*
	 * Insert all entities in the global entities list. Create and open
	 * V4L2VideoDevice and V4L2Subdevice instances for the corresponding
	 * entities.
	 */
	for (MediaEntity *entity : entities) {
		std::unique_ptr<V4L2VideoDevice> video;
		std::unique_ptr<V4L2Subdevice> subdev;
		int ret;

		switch (entity->type()) {
		case MediaEntity::Type::V4L2VideoDevice:
			video = std::make_unique<V4L2VideoDevice>(entity);
			ret = video->open();
			if (ret < 0) {
				LOG(SimplePipeline, Error)
					<< "Failed to open " << video->deviceNode()
					<< ": " << strerror(-ret);
				return false;
			}
			break;

		case MediaEntity::Type::V4L2Subdevice:
			subdev = std::make_unique<V4L2Subdevice>(entity);
			ret = subdev->open();
			if (ret < 0) {
				LOG(SimplePipeline, Error)
					<< "Failed to open " << subdev->deviceNode()
					<< ": " << strerror(-ret);
				return false;
			}

			if (subdev->caps().hasStreams()) {
				/*
				 * Reset the routing table to its default state
				 * to make sure entities are enumerate according
				 * to the defaul routing configuration.
				 */
				ret = resetRoutingTable(subdev.get());
				if (ret) {
					LOG(SimplePipeline, Error)
						<< "Failed to reset routes for "
						<< subdev->deviceNode() << ": "
						<< strerror(-ret);
					return false;
				}
			}

			break;

		default:
			break;
		}

		entities_[entity] = { std::move(video), std::move(subdev), {} };
	}

	/* Initialize each pipeline and register a corresponding camera. */
	bool registered = false;

	for (std::unique_ptr<SimpleCameraData> &data : pipelines) {
		int ret = data->init();
		if (ret < 0)
			continue;

		std::set<Stream *> streams;
		std::transform(data->streams_.begin(), data->streams_.end(),
			       std::inserter(streams, streams.end()),
			       [](Stream &stream) { return &stream; });

		const std::string &id = data->sensor_->id();
		std::shared_ptr<Camera> camera =
			Camera::create(std::move(data), id, streams);
		registerCamera(std::move(camera));
		registered = true;
	}

	return registered;
}

V4L2VideoDevice *SimplePipelineHandler::video(const MediaEntity *entity)
{
	auto iter = entities_.find(entity);
	if (iter == entities_.end())
		return nullptr;

	return iter->second.video.get();
}

V4L2Subdevice *SimplePipelineHandler::subdev(const MediaEntity *entity)
{
	auto iter = entities_.find(entity);
	if (iter == entities_.end())
		return nullptr;

	return iter->second.subdev.get();
}

/**
 * \brief Acquire all resources needed by the camera pipeline
 * \return nullptr on success, a pointer to the contended pad on error
 */
const MediaPad *SimplePipelineHandler::acquirePipeline(SimpleCameraData *data)
{
	for (const SimpleCameraData::Entity &entity : data->entities_) {
		const EntityData &edata = entities_[entity.entity];

		if (entity.sink) {
			auto iter = edata.owners.find(entity.sink);
			if (iter != edata.owners.end() && iter->second != data)
				return entity.sink;
		}

		if (entity.source) {
			auto iter = edata.owners.find(entity.source);
			if (iter != edata.owners.end() && iter->second != data)
				return entity.source;
		}
	}

	for (const SimpleCameraData::Entity &entity : data->entities_) {
		EntityData &edata = entities_[entity.entity];

		if (entity.sink)
			edata.owners[entity.sink] = data;
		if (entity.source)
			edata.owners[entity.source] = data;
	}

	return nullptr;
}

void SimplePipelineHandler::releasePipeline(SimpleCameraData *data)
{
	for (const SimpleCameraData::Entity &entity : data->entities_) {
		EntityData &edata = entities_[entity.entity];

		if (entity.sink) {
			auto iter = edata.owners.find(entity.sink);
			ASSERT(iter->second == data);
			edata.owners.erase(iter);
		}

		if (entity.source) {
			auto iter = edata.owners.find(entity.source);
			ASSERT(iter->second == data);
			edata.owners.erase(iter);
		}
	}
}

REGISTER_PIPELINE_HANDLER(SimplePipelineHandler)

} /* namespace libcamera */
