/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Pipeline handler for the Qualcomm CAMSS VFE 4.6 hardware ISP (MSM8994)
 *
 * Each sensor runs through its own csiphy -> csid -> ispif -> VFE PIX line,
 * which debayers, processes, scales and writes NV12 to the PIX video node.
 * The ISP blocks are programmed through the VFE parameters node and report
 * statistics through the VFE statistics node, both driven by the camss IPA.
 */

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <map>
#include <memory>
#include <queue>
#include <set>
#include <string>
#include <tuple>
#include <unordered_map>
#include <vector>

#include <linux/media-bus-format.h>
#include <linux/media.h>
#include <linux/qcom-camss-vfe46.h>
#include <linux/v4l2-controls.h>
#include <linux/videodev2.h>

#include <libcamera/base/log.h>
#include <libcamera/base/utils.h>

#include <libcamera/camera.h>
#include <libcamera/control_ids.h>
#include <libcamera/controls.h>
#include <libcamera/formats.h>
#include <libcamera/geometry.h>
#include <libcamera/stream.h>

#include <libcamera/ipa/camss_ipa_interface.h>
#include <libcamera/ipa/camss_ipa_proxy.h>
#include <libcamera/ipa/core_ipa_interface.h>

#include "libcamera/internal/bayer_format.h"
#include "libcamera/internal/camera.h"
#include "libcamera/internal/mapped_framebuffer.h"
#include "libcamera/internal/camera_lens.h"
#include "libcamera/internal/camera_sensor.h"
#include "libcamera/internal/camera_sensor_properties.h"
#include "libcamera/internal/delayed_controls.h"
#include "libcamera/internal/device_enumerator.h"
#include "libcamera/internal/framebuffer.h"
#include "libcamera/internal/media_device.h"
#include "libcamera/internal/pipeline_handler.h"
#include "libcamera/internal/request.h"
#include "libcamera/internal/v4l2_subdevice.h"
#include "libcamera/internal/v4l2_videodevice.h"

namespace libcamera {

LOG_DEFINE_CATEGORY(Camss)

namespace {

/* Params and stats buffers per camera, and the most requests in flight */
constexpr unsigned int kCamssBufferCount = 8;

constexpr unsigned int kCamssNumVfe = 2;

constexpr Size kCamssMinSize = { 160, 120 };

/* The PIX write master writes lines in multiples of 16 pixels */
constexpr unsigned int kCamssWidthAlign = 16;
constexpr unsigned int kCamssHeightAlign = 2;

/* Largest downscale of the PIX scaler, per direction */
constexpr unsigned int kCamssScalerRatioMax = 16;

constexpr unsigned int kCamssStatsBufferSize = 0x17e000;

/* camss entity pads */
constexpr unsigned int kSinkPad = 0;
constexpr unsigned int kSourcePad = 1;

constexpr unsigned int kPixOutputCode = MEDIA_BUS_FMT_YUYV8_1_5X8;

constexpr unsigned int divRoundUp(uint64_t num, uint64_t den)
{
	return (num + den - 1) / den;
}

} /* namespace */

struct CamssFrameInfo {
	Request *request;
	FrameBuffer *paramsBuffer;
	FrameBuffer *statsBuffer;

	bool paramsDone;
	bool metadataDone;
};

class CamssCameraData : public Camera::Private
{
public:
	CamssCameraData(PipelineHandler *pipe, unsigned int index)
		: Camera::Private(pipe), index_(index), running_(false),
		  videoStreaming_(false)
	{
	}

	int init(MediaDevice *media, MediaEntity *sensor, MediaEntity *csiphy);
	int loadIPA();

	unsigned int bayerCode() const;
	Size sensorSizeFor(const Size &output, unsigned int code) const;
	Size maxOutputSize() const;

	int enableRoute();
	void updateControls(const ControlInfoMap &ipaControls);

	CamssFrameInfo *prepareFrameInfo(Request *request);
	CamssFrameInfo *findFrameInfo(Request *request);
	CamssFrameInfo *findFrameInfo(FrameBuffer *buffer);
	void tryComplete(CamssFrameInfo *info, bool cancelled = false);
	void cancelPending();

	void imageBufferReady(FrameBuffer *buffer);
	void paramsBufferReady(FrameBuffer *buffer);
	void statsBufferReady(FrameBuffer *buffer);

	void paramsComputed(unsigned int frame, uint32_t bytesused);
	void metadataReady(unsigned int frame, const ControlList &metadata);
	void setSensorControls(unsigned int frame, const ControlList &sensorControls,
			       const ControlList &lensControls);

	unsigned int index_;

	std::unique_ptr<CameraSensor> sensor_;
	std::unique_ptr<V4L2Subdevice> csiphy_;
	std::unique_ptr<V4L2Subdevice> csid_;
	std::unique_ptr<V4L2Subdevice> ispif_;
	std::unique_ptr<V4L2Subdevice> pix_;
	std::unique_ptr<V4L2VideoDevice> video_;
	std::unique_ptr<V4L2VideoDevice> params_;
	std::unique_ptr<V4L2VideoDevice> stats_;

	/* csiphy -> csid -> ispif -> vfe pix, disabled at probe */
	std::vector<MediaLink *> route_;

	Stream stream_;

	std::unique_ptr<ipa::camss::IPAProxyCamss> ipa_;
	std::unique_ptr<DelayedControls> delayedCtrls_;

	std::vector<std::unique_ptr<FrameBuffer>> paramsBuffers_;
	std::vector<std::unique_ptr<FrameBuffer>> statsBuffers_;
	/* CPU mappings of the statistics buffers, to read their frame number */
	std::map<const FrameBuffer *, MappedFrameBuffer> statsMaps_;
	std::queue<FrameBuffer *> availableParamsBuffers_;
	std::queue<FrameBuffer *> availableStatsBuffers_;
	std::vector<IPABuffer> ipaBuffers_;

	std::map<unsigned int, CamssFrameInfo> frameInfos_;

	bool running_;
	bool videoStreaming_;
};

class CamssCameraConfiguration : public CameraConfiguration
{
public:
	CamssCameraConfiguration(CamssCameraData *data)
		: CameraConfiguration(), data_(data)
	{
	}

	Status validate() override;

	V4L2SubdeviceFormat sensorFormat_;
	Transform combinedTransform_;

private:
	const CamssCameraData *data_;
};

class PipelineHandlerCamss : public PipelineHandler
{
public:
	PipelineHandlerCamss(CameraManager *manager);

	std::unique_ptr<CameraConfiguration>
	generateConfiguration(Camera *camera, std::span<const StreamRole> roles) override;
	int configure(Camera *camera, CameraConfiguration *config) override;

	int exportFrameBuffers(Camera *camera, Stream *stream,
			       std::vector<std::unique_ptr<FrameBuffer>> *buffers) override;

	int start(Camera *camera, const ControlList *controls) override;
	void stopDevice(Camera *camera) override;

	int queueRequestDevice(Camera *camera, Request *request) override;

	bool match(DeviceEnumerator *enumerator) override;

private:
	CamssCameraData *cameraData(Camera *camera)
	{
		return static_cast<CamssCameraData *>(camera->_d());
	}

	int allocateBuffers(Camera *camera);
	void freeBuffers(Camera *camera);

	std::shared_ptr<MediaDevice> media_;
};

/* -----------------------------------------------------------------------------
 * Camera data
 */

int CamssCameraData::init(MediaDevice *media, MediaEntity *sensor,
			  MediaEntity *csiphy)
{
	const std::string i = std::to_string(index_);
	const std::string vfe = "msm_vfe" + i;

	sensor_ = CameraSensorFactoryBase::create(sensor);
	if (!sensor_)
		return -ENODEV;

	csiphy_ = std::make_unique<V4L2Subdevice>(csiphy);
	csid_ = V4L2Subdevice::fromEntityName(media, "msm_csid" + i);
	ispif_ = V4L2Subdevice::fromEntityName(media, "msm_ispif" + i);
	pix_ = V4L2Subdevice::fromEntityName(media, vfe + "_pix");
	video_ = V4L2VideoDevice::fromEntityName(media, vfe + "_video3");
	params_ = V4L2VideoDevice::fromEntityName(media, vfe + "_isp_params");
	stats_ = V4L2VideoDevice::fromEntityName(media, vfe + "_isp_stats");
	if (!csid_ || !ispif_ || !pix_ || !video_ || !params_ || !stats_) {
		LOG(Camss, Error) << "Missing entities for " << vfe;
		return -ENODEV;
	}

	for (V4L2Subdevice *sd : { csiphy_.get(), csid_.get(), ispif_.get(), pix_.get() }) {
		int ret = sd->open();
		if (ret)
			return ret;
	}

	for (V4L2VideoDevice *vd : { video_.get(), params_.get(), stats_.get() }) {
		int ret = vd->open();
		if (ret)
			return ret;
	}

	const std::pair<const MediaEntity *, const MediaEntity *> hops[] = {
		{ csiphy_->entity(), csid_->entity() },
		{ csid_->entity(), ispif_->entity() },
		{ ispif_->entity(), pix_->entity() },
	};
	for (const auto &[source, sink] : hops) {
		MediaLink *link = media->link(source->name(), kSourcePad,
					      sink->name(), kSinkPad);
		if (!link) {
			LOG(Camss, Error) << "No link " << source->name()
					  << " -> " << sink->name();
			return -ENODEV;
		}
		route_.push_back(link);
	}

	properties_ = sensor_->properties();

	const CameraSensorProperties::SensorDelays &delays = sensor_->sensorDelays();
	std::unordered_map<uint32_t, DelayedControls::ControlParams> params = {
		{ V4L2_CID_ANALOGUE_GAIN, { delays.gainDelay, false } },
		{ V4L2_CID_EXPOSURE, { delays.exposureDelay, false } },
	};
	/* A new frame length bounds the exposure: write it first */
	if (sensor_->controls().count(V4L2_CID_VBLANK))
		params[V4L2_CID_VBLANK] = { delays.vblankDelay, true };
	if (sensor_->controls().count(V4L2_CID_HBLANK))
		params[V4L2_CID_HBLANK] = { delays.hblankDelay, false };

	delayedCtrls_ = std::make_unique<DelayedControls>(sensor_->device(), params);

	video_->bufferReady.connect(this, &CamssCameraData::imageBufferReady);
	params_->bufferReady.connect(this, &CamssCameraData::paramsBufferReady);
	stats_->bufferReady.connect(this, &CamssCameraData::statsBufferReady);
	/* Sensor controls are clocked by the PIX line frame starts */
	pix_->frameStart.connect(delayedCtrls_.get(), &DelayedControls::applyControls);

	return 0;
}

int CamssCameraData::loadIPA()
{
	ipa_ = pipe()->createIPA<ipa::camss::IPAProxyCamss>(1, 1);
	if (!ipa_)
		return -ENOENT;

	ipa_->paramsComputed.connect(this, &CamssCameraData::paramsComputed);
	ipa_->metadataReady.connect(this, &CamssCameraData::metadataReady);
	ipa_->setSensorControls.connect(this, &CamssCameraData::setSensorControls);

	std::string tuningFile = ipa_->configurationFile(sensor_->model() + ".yaml",
							 "uncalibrated.yaml");

	IPACameraSensorInfo sensorInfo;
	int ret = sensor_->sensorInfo(&sensorInfo);
	if (ret)
		return ret;

	CameraLens *lens = sensor_->focusLens();
	ControlInfoMap lensControls = lens ? lens->controls() : ControlInfoMap{};

	ControlInfoMap ipaControls;
	ret = ipa_->init({ tuningFile, sensor_->model() }, sensorInfo,
			 sensor_->controls(), lensControls, &ipaControls);
	if (ret) {
		LOG(Camss, Error) << "Failed to initialise the camss IPA";
		return ret;
	}

	updateControls(ipaControls);

	return 0;
}

/* The sensor's Bayer code the PIX line debayers, deepest first */
unsigned int CamssCameraData::bayerCode() const
{
	unsigned int best = 0;
	unsigned int bestDepth = 0;

	for (unsigned int code : sensor_->mbusCodes()) {
		const BayerFormat &bayer = BayerFormat::fromMbusCode(code);
		if (!bayer.isValid() || bayer.packing != BayerFormat::Packing::None)
			continue;
		if (bayer.bitDepth > 12)
			continue;
		if (bayer.bitDepth > bestDepth) {
			best = code;
			bestDepth = bayer.bitDepth;
		}
	}

	return best;
}

/*
 * Sensor mode for an output size. 4:3 (and narrower) outputs take the full
 * array. Wider outputs take the smallest mode of about the same aspect ratio
 * that covers them, so 1080p comes from a native 16:9 mode; failing that, the
 * full array cropped.
 */
Size CamssCameraData::sensorSizeFor(const Size &output, unsigned int code) const
{
	std::vector<Size> sizes = sensor_->sizes(code);
	if (sizes.empty())
		return {};

	Size full = *std::max_element(sizes.begin(), sizes.end(),
				      [](const Size &a, const Size &b) {
					      return a.width * a.height < b.width * b.height;
				      });

	double outputRatio = static_cast<double>(output.width) / output.height;
	if (outputRatio < 1.5)
		return full;

	Size best;
	for (const Size &size : sizes) {
		if (size.width < output.width || size.height < output.height)
			continue;

		double ratio = static_cast<double>(size.width) / size.height;
		if (std::abs(ratio / outputRatio - 1.0) > 0.05)
			continue;

		if (best.isNull() || size.width * size.height < best.width * best.height)
			best = size;
	}

	return best.isNull() ? full : best;
}

Size CamssCameraData::maxOutputSize() const
{
	return sensor_->resolution().alignedDownTo(kCamssWidthAlign,
						   kCamssHeightAlign);
}

/*
 * Enable this camera's csiphy -> csid -> ispif -> pix links, and drop any
 * other link into those sink pads. The other camera runs on its own csid,
 * ispif and VFE, so it is not affected.
 */
int CamssCameraData::enableRoute()
{
	for (MediaLink *link : route_) {
		for (MediaLink *other : link->sink()->links()) {
			if (other == link || !(other->flags() & MEDIA_LNK_FL_ENABLED))
				continue;
			if (other->flags() & MEDIA_LNK_FL_IMMUTABLE)
				continue;

			int ret = other->setEnabled(false);
			if (ret)
				return ret;
		}

		if (link->flags() & MEDIA_LNK_FL_ENABLED)
			continue;

		int ret = link->setEnabled(true);
		if (ret) {
			LOG(Camss, Error)
				<< "Failed to enable " << link->source()->entity()->name()
				<< " -> " << link->sink()->entity()->name();
			return ret;
		}
	}

	return 0;
}

void CamssCameraData::updateControls(const ControlInfoMap &ipaControls)
{
	ControlInfoMap::Map controls;

	for (const auto &[id, info] : ipaControls)
		controls.emplace(id, info);

	controlInfo_ = ControlInfoMap(std::move(controls), controls::controls);
}

CamssFrameInfo *CamssCameraData::prepareFrameInfo(Request *request)
{
	if (availableParamsBuffers_.empty() || availableStatsBuffers_.empty()) {
		LOG(Camss, Error) << "Params or stats buffer underrun";
		return nullptr;
	}

	CamssFrameInfo &info = frameInfos_[request->sequence()];
	info.request = request;
	info.paramsBuffer = availableParamsBuffers_.front();
	availableParamsBuffers_.pop();
	info.statsBuffer = availableStatsBuffers_.front();
	availableStatsBuffers_.pop();
	info.paramsDone = false;
	info.metadataDone = false;

	return &info;
}

CamssFrameInfo *CamssCameraData::findFrameInfo(Request *request)
{
	for (auto &[frame, info] : frameInfos_) {
		if (info.request == request)
			return &info;
	}

	return nullptr;
}

CamssFrameInfo *CamssCameraData::findFrameInfo(FrameBuffer *buffer)
{
	for (auto &[frame, info] : frameInfos_) {
		if (info.paramsBuffer == buffer || info.statsBuffer == buffer)
			return &info;
	}

	return nullptr;
}

void CamssCameraData::tryComplete(CamssFrameInfo *info, bool cancelled)
{
	if (!cancelled && (!info->paramsDone || !info->metadataDone))
		return;

	Request *request = info->request;
	if (request->hasPendingBuffers())
		return;

	availableParamsBuffers_.push(info->paramsBuffer);
	availableStatsBuffers_.push(info->statsBuffer);

	frameInfos_.erase(request->sequence());

	pipe()->completeRequest(request);
}

/* Requests whose image buffer never reached the video node */
void CamssCameraData::cancelPending()
{
	while (!frameInfos_.empty()) {
		auto it = frameInfos_.begin();
		Request *request = it->second.request;

		availableParamsBuffers_.push(it->second.paramsBuffer);
		availableStatsBuffers_.push(it->second.statsBuffer);
		frameInfos_.erase(it);

		pipe()->cancelRequest(request);
	}
}

void CamssCameraData::imageBufferReady(FrameBuffer *buffer)
{
	Request *request = buffer->request();
	CamssFrameInfo *info = findFrameInfo(request);
	if (!info)
		return;

	bool cancelled = buffer->metadata().status == FrameMetadata::FrameCancelled;

	/* The VFE stamps buffers at write-master done, the end of the frame */
	if (!cancelled)
		request->_d()->metadata().set(controls::SensorTimestamp,
					      buffer->metadata().timestamp);

	if (pipe()->completeBuffer(request, buffer))
		tryComplete(info, cancelled);
}

void CamssCameraData::paramsBufferReady(FrameBuffer *buffer)
{
	CamssFrameInfo *info = findFrameInfo(buffer);
	if (!info)
		return;

	info->paramsDone = true;
	tryComplete(info);
}

void CamssCameraData::statsBufferReady(FrameBuffer *buffer)
{
	CamssFrameInfo *info = findFrameInfo(buffer);
	if (!info)
		return;

	if (buffer->metadata().status != FrameMetadata::FrameSuccess) {
		info->metadataDone = true;
		tryComplete(info);
		return;
	}

	/*
	 * The statistics header carries the frame number in the numbering of
	 * the PIX line frame start events that clock the sensor controls
	 * (the V4L2 buffer sequence is rebased to the first buffer dequeued).
	 */
	uint32_t sequence = buffer->metadata().sequence;
	auto map = statsMaps_.find(buffer);
	if (map != statsMaps_.end() && !map->second.planes().empty() &&
	    map->second.planes()[0].size() >= sizeof(struct camss_vfe46_stats)) {
		const auto *hdr = reinterpret_cast<const struct camss_vfe46_stats *>(
			map->second.planes()[0].data());
		sequence = hdr->frame_sequence;
	}
	ControlList sensorControls = delayedCtrls_->get(sequence);

	ipa_->processStats(info->request->sequence(), buffer->cookie(),
			   sensorControls);
}

void CamssCameraData::paramsComputed(unsigned int frame, uint32_t bytesused)
{
	auto it = frameInfos_.find(frame);
	if (it == frameInfos_.end())
		return;

	/* Late results from before stop() */
	if (!running_)
		return;

	CamssFrameInfo &info = it->second;
	Request *request = info.request;
	int ret;

	/* A buffer the driver refuses never completes: do not wait for it */
	if (bytesused > CAMSS_VFE46_PARAMS_MAX_SIZE) {
		LOG(Camss, Error) << "Parameters of frame " << frame
				  << " overflow the buffer";
		info.paramsDone = true;
	} else {
		info.paramsBuffer->_d()->metadata().planes()[0].bytesused = bytesused;
		ret = params_->queueBuffer(info.paramsBuffer);
		if (ret) {
			LOG(Camss, Error) << "Parameters of frame " << frame
					  << " rejected: " << strerror(-ret);
			info.paramsDone = true;
		}
	}

	ret = stats_->queueBuffer(info.statsBuffer);
	if (ret) {
		LOG(Camss, Error) << "Failed to queue the statistics of frame "
				  << frame;
		info.metadataDone = true;
	}

	FrameBuffer *buffer = request->findBuffer(&stream_);
	ret = video_->queueBuffer(buffer);
	if (ret) {
		LOG(Camss, Error) << "Failed to queue the image of frame " << frame;
		buffer->_d()->cancel();
		pipe()->completeBuffer(request, buffer);
		tryComplete(&info);
		return;
	}

	/*
	 * The PIX line starts with the parameters queued so far as its
	 * initial state, so the image node is only started once the first
	 * request's parameters are in.
	 */
	if (!videoStreaming_) {
		ret = video_->streamOn();
		if (ret) {
			LOG(Camss, Error) << "Failed to start the PIX video node";
			return;
		}
		videoStreaming_ = true;
	}
}

void CamssCameraData::metadataReady(unsigned int frame, const ControlList &metadata)
{
	auto it = frameInfos_.find(frame);
	if (it == frameInfos_.end())
		return;

	CamssFrameInfo &info = it->second;
	info.request->_d()->metadata().merge(metadata);
	info.metadataDone = true;

	tryComplete(&info);
}

void CamssCameraData::setSensorControls(unsigned int frame,
					const ControlList &sensorControls,
					const ControlList &lensControls)
{
	if (!delayedCtrls_->push(sensorControls))
		LOG(Camss, Error) << "Sensor controls of frame " << frame
				  << " dropped: only exposure, analogue gain,"
				  << " vblank and hblank are delayed";

	CameraLens *lens = sensor_->focusLens();
	if (!lens || !lensControls.contains(V4L2_CID_FOCUS_ABSOLUTE))
		return;

	const ControlValue &focus = lensControls.get(V4L2_CID_FOCUS_ABSOLUTE);
	lens->setFocusPosition(focus.get<int32_t>());
}

/* -----------------------------------------------------------------------------
 * Camera configuration
 */

CameraConfiguration::Status CamssCameraConfiguration::validate()
{
	Status status = Valid;

	if (config_.empty())
		return Invalid;

	Orientation requestedOrientation = orientation;
	combinedTransform_ = data_->sensor_->computeTransform(&orientation);
	if (orientation != requestedOrientation)
		status = Adjusted;

	/* One processed stream, from the PIX encoder output */
	if (config_.size() > 1) {
		config_.resize(1);
		status = Adjusted;
	}

	StreamConfiguration &cfg = config_[0];

	if (cfg.pixelFormat != formats::NV12) {
		LOG(Camss, Debug) << "Format adjusted to " << formats::NV12;
		cfg.pixelFormat = formats::NV12;
		status = Adjusted;
	}

	Size size = cfg.size.expandedTo(kCamssMinSize)
			    .boundedTo(data_->maxOutputSize())
			    .alignedDownTo(kCamssWidthAlign, kCamssHeightAlign);
	if (size != cfg.size) {
		LOG(Camss, Debug) << "Size adjusted to " << size;
		cfg.size = size;
		status = Adjusted;
	}

	unsigned int code = data_->bayerCode();
	if (!code) {
		LOG(Camss, Error) << "Sensor has no Bayer format";
		return Invalid;
	}

	sensorFormat_.code = code;
	sensorFormat_.size = data_->sensorSizeFor(cfg.size, code);
	if (sensorFormat_.size.isNull())
		return Invalid;

	V4L2DeviceFormat format;
	format.fourcc = data_->video_->toV4L2PixelFormat(cfg.pixelFormat);
	format.size = cfg.size;
	format.planesCount = 1;

	int ret = data_->video_->tryFormat(&format);
	if (ret)
		return Invalid;

	cfg.stride = format.planes[0].bpl;
	cfg.frameSize = format.planes[0].size;

	if (!cfg.bufferCount)
		cfg.bufferCount = 4;

	cfg.setStream(const_cast<Stream *>(&data_->stream_));

	LOG(Camss, Debug) << "Output " << cfg.toString()
			  << " from sensor " << sensorFormat_;

	return status;
}

/* -----------------------------------------------------------------------------
 * Pipeline handler
 */

PipelineHandlerCamss::PipelineHandlerCamss(CameraManager *manager)
	: PipelineHandler(manager, kCamssBufferCount)
{
}

std::unique_ptr<CameraConfiguration>
PipelineHandlerCamss::generateConfiguration(Camera *camera,
					    std::span<const StreamRole> roles)
{
	CamssCameraData *data = cameraData(camera);
	auto config = std::make_unique<CamssCameraConfiguration>(data);

	if (roles.empty())
		return config;

	if (roles.size() > 1) {
		LOG(Camss, Error) << "Only one stream is supported";
		return nullptr;
	}

	Size maxSize = data->maxOutputSize();
	Size size;

	switch (roles[0]) {
	case StreamRole::StillCapture:
		size = maxSize;
		break;

	case StreamRole::VideoRecording:
	case StreamRole::Viewfinder:
		size = Size{ 1920, 1080 }.boundedTo(maxSize);
		break;

	default:
		LOG(Camss, Error) << "Stream role " << roles[0] << " not supported";
		return nullptr;
	}

	std::map<PixelFormat, std::vector<SizeRange>> streamFormats = {
		{ formats::NV12, { SizeRange(kCamssMinSize, maxSize,
					     kCamssWidthAlign, kCamssHeightAlign) } },
	};

	StreamConfiguration cfg{ StreamFormats{ streamFormats } };
	cfg.pixelFormat = formats::NV12;
	cfg.size = size;
	cfg.bufferCount = 4;

	config->addConfiguration(cfg);

	if (config->validate() == CameraConfiguration::Invalid)
		return nullptr;

	return config;
}

int PipelineHandlerCamss::configure(Camera *camera, CameraConfiguration *c)
{
	CamssCameraData *data = cameraData(camera);
	CamssCameraConfiguration *config = static_cast<CamssCameraConfiguration *>(c);
	const StreamConfiguration &cfg = config->at(0);
	const Size output = cfg.size;
	int ret;

	ret = data->enableRoute();
	if (ret)
		return ret;

	/* Bayer from the sensor, unchanged up to the PIX sink */
	V4L2SubdeviceFormat format = config->sensorFormat_;
	ret = data->sensor_->setFormat(&format, config->combinedTransform_);
	if (ret)
		return ret;

	const unsigned int bayer = format.code;
	const Size sensorSize = format.size;

	for (V4L2Subdevice *sd : { data->csiphy_.get(), data->csid_.get(),
				   data->ispif_.get() }) {
		ret = sd->setFormat(kSinkPad, &format);
		if (ret)
			return ret;

		ret = sd->getFormat(kSourcePad, &format);
		if (ret)
			return ret;

		if (format.code != bayer || format.size != sensorSize) {
			LOG(Camss, Error) << sd->entity()->name()
					  << " does not pass " << config->sensorFormat_
					  << " through, gives " << format;
			return -EINVAL;
		}
	}

	ret = data->pix_->setFormat(kSinkPad, &format);
	if (ret)
		return ret;

	if (format.code != bayer || format.size != sensorSize) {
		LOG(Camss, Error) << "PIX sink does not take " << format;
		return -EINVAL;
	}

	/*
	 * Scale to the smallest size of the sensor's aspect ratio that covers
	 * the output, then crop the output from its centre. The scaler does
	 * not upscale and downscales at most 16 times.
	 */
	Size compose;
	if (static_cast<uint64_t>(sensorSize.width) * output.height >=
	    static_cast<uint64_t>(output.width) * sensorSize.height) {
		compose.height = output.height;
		compose.width = divRoundUp(static_cast<uint64_t>(sensorSize.width) * output.height,
						  sensorSize.height);
	} else {
		compose.width = output.width;
		compose.height = divRoundUp(static_cast<uint64_t>(sensorSize.height) * output.width,
						   sensorSize.width);
	}
	compose.expandTo({ divRoundUp(sensorSize.width, kCamssScalerRatioMax),
			   divRoundUp(sensorSize.height, kCamssScalerRatioMax) });
	compose = compose.alignedUpTo(2, 2).boundedTo(sensorSize);
	compose.width &= ~1U;

	Rectangle composeRect{ 0, 0, compose };
	ret = data->pix_->setSelection(kSinkPad, V4L2_SEL_TGT_COMPOSE, &composeRect);
	if (ret)
		return ret;

	if (composeRect.size() != compose) {
		LOG(Camss, Error) << "PIX scaler gives " << composeRect
				  << " for " << compose;
		return -EINVAL;
	}

	if (compose.width < output.width || compose.height < output.height) {
		LOG(Camss, Error) << "PIX scaler output " << compose
				  << " does not cover " << output;
		return -EINVAL;
	}

	Rectangle crop{ static_cast<int>((compose.width - output.width) / 2),
			static_cast<int>((compose.height - output.height) / 2),
			output };
	Rectangle cropRect = crop;
	ret = data->pix_->setSelection(kSourcePad, V4L2_SEL_TGT_CROP, &cropRect);
	if (ret)
		return ret;

	if (cropRect.size() != output) {
		LOG(Camss, Error) << "PIX crop gives " << cropRect
				  << " for " << crop;
		return -EINVAL;
	}

	V4L2SubdeviceFormat pixFormat;
	pixFormat.code = kPixOutputCode;
	pixFormat.size = output;
	ret = data->pix_->setFormat(kSourcePad, &pixFormat);
	if (ret)
		return ret;

	if (pixFormat.code != kPixOutputCode || pixFormat.size != output) {
		LOG(Camss, Error) << "PIX source gives " << pixFormat;
		return -EINVAL;
	}

	V4L2DeviceFormat videoFormat;
	videoFormat.fourcc = data->video_->toV4L2PixelFormat(cfg.pixelFormat);
	videoFormat.size = output;
	videoFormat.planesCount = 1;
	ret = data->video_->setFormat(&videoFormat);
	if (ret)
		return ret;

	if (videoFormat.size != output ||
	    videoFormat.fourcc != data->video_->toV4L2PixelFormat(cfg.pixelFormat)) {
		LOG(Camss, Error) << "PIX video node gives " << videoFormat;
		return -EINVAL;
	}

	V4L2DeviceFormat metaFormat;
	metaFormat.fourcc = V4L2PixelFormat(V4L2_META_FMT_QCOM_VFE46_PARAMS);
	ret = data->params_->setFormat(&metaFormat);
	if (ret)
		return ret;
	if (metaFormat.fourcc != V4L2PixelFormat(V4L2_META_FMT_QCOM_VFE46_PARAMS) ||
	    metaFormat.planes[0].size < CAMSS_VFE46_PARAMS_MAX_SIZE) {
		LOG(Camss, Error) << "Unexpected parameters format " << metaFormat;
		return -EINVAL;
	}

	metaFormat = {};
	metaFormat.fourcc = V4L2PixelFormat(V4L2_META_FMT_QCOM_VFE46_STATS);
	ret = data->stats_->setFormat(&metaFormat);
	if (ret)
		return ret;
	if (metaFormat.fourcc != V4L2PixelFormat(V4L2_META_FMT_QCOM_VFE46_STATS) ||
	    metaFormat.planes[0].size < kCamssStatsBufferSize) {
		LOG(Camss, Error) << "Unexpected statistics format " << metaFormat;
		return -EINVAL;
	}

	ipa::camss::IPAConfigInfo ipaConfig{};
	ret = data->sensor_->sensorInfo(&ipaConfig.sensorInfo);
	if (ret)
		return ret;

	ipaConfig.sensorControls = data->sensor_->controls();
	if (CameraLens *lens = data->sensor_->focusLens())
		ipaConfig.lensControls = lens->controls();
	ipaConfig.outputSize = output;
	/* The output's area in the sensor output frame */
	ipaConfig.inputCrop = crop.scaledBy(sensorSize, compose);

	ControlInfoMap ipaControls;
	ret = data->ipa_->configure(ipaConfig, &ipaControls);
	if (ret) {
		LOG(Camss, Error) << "Failed to configure the IPA";
		return ret;
	}

	data->updateControls(ipaControls);

	LOG(Camss, Info) << camera->id() << ": sensor " << format
			 << ", scaled to " << compose << ", output " << crop;

	return 0;
}

int PipelineHandlerCamss::exportFrameBuffers(Camera *camera, Stream *stream,
					     std::vector<std::unique_ptr<FrameBuffer>> *buffers)
{
	unsigned int count = stream->configuration().bufferCount;

	return cameraData(camera)->video_->exportBuffers(count, buffers);
}

int PipelineHandlerCamss::allocateBuffers(Camera *camera)
{
	CamssCameraData *data = cameraData(camera);
	unsigned int ipaBufferId = 1;
	int ret;

	auto addBuffers = [&](const std::vector<std::unique_ptr<FrameBuffer>> &buffers,
			      std::queue<FrameBuffer *> &available) {
		for (const std::unique_ptr<FrameBuffer> &buffer : buffers) {
			std::span<const FrameBuffer::Plane> planes = buffer->planes();

			buffer->setCookie(ipaBufferId++);
			data->ipaBuffers_.emplace_back(buffer->cookie(),
						       std::vector<FrameBuffer::Plane>{ planes.begin(),
											planes.end() });
			available.push(buffer.get());
		}
	};

	ret = data->params_->allocateBuffers(kCamssBufferCount, &data->paramsBuffers_);
	if (ret < 0)
		return ret;
	addBuffers(data->paramsBuffers_, data->availableParamsBuffers_);

	ret = data->stats_->allocateBuffers(kCamssBufferCount, &data->statsBuffers_);
	if (ret < 0)
		return ret;
	addBuffers(data->statsBuffers_, data->availableStatsBuffers_);
	for (const std::unique_ptr<FrameBuffer> &buffer : data->statsBuffers_)
		data->statsMaps_.emplace(buffer.get(),
					 MappedFrameBuffer(buffer.get(), MappedFrameBuffer::MapFlag::Read));

	data->ipa_->mapBuffers(data->ipaBuffers_);

	/* As many V4L2 slots as requests may be in flight */
	unsigned int count = std::max(data->stream_.configuration().bufferCount,
				      kCamssBufferCount);
	ret = data->video_->importBuffers(count);
	if (ret < 0)
		return ret;

	return 0;
}

void PipelineHandlerCamss::freeBuffers(Camera *camera)
{
	CamssCameraData *data = cameraData(camera);

	if (!data->ipaBuffers_.empty()) {
		std::vector<unsigned int> ids;
		for (const IPABuffer &buffer : data->ipaBuffers_)
			ids.push_back(buffer.id);
		data->ipa_->unmapBuffers(ids);
	}
	data->ipaBuffers_.clear();

	data->availableParamsBuffers_ = {};
	data->availableStatsBuffers_ = {};
	data->paramsBuffers_.clear();
	data->statsMaps_.clear();
	data->statsBuffers_.clear();

	if (data->video_->releaseBuffers())
		LOG(Camss, Error) << "Failed to release image buffers";
	if (data->params_->releaseBuffers())
		LOG(Camss, Error) << "Failed to release parameters buffers";
	if (data->stats_->releaseBuffers())
		LOG(Camss, Error) << "Failed to release statistics buffers";
}

int PipelineHandlerCamss::start(Camera *camera, [[maybe_unused]] const ControlList *controls)
{
	CamssCameraData *data = cameraData(camera);
	int ret;

	ret = allocateBuffers(camera);
	if (ret) {
		freeBuffers(camera);
		return ret;
	}

	ret = data->ipa_->start();
	if (ret) {
		LOG(Camss, Error) << "Failed to start the IPA";
		freeBuffers(camera);
		return ret;
	}

	data->delayedCtrls_->reset();

	ret = data->pix_->setFrameStartEnabled(true);
	if (ret)
		LOG(Camss, Warning) << "No frame start events: " << strerror(-ret);

	/*
	 * Parameters before the image node, statistics before it as well so
	 * their sequence counts from the first frame. The image node itself
	 * starts with the first request's parameters, in paramsComputed().
	 */
	ret = data->params_->streamOn();
	if (ret) {
		LOG(Camss, Error) << "Failed to start the parameters node";
		data->ipa_->stop();
		freeBuffers(camera);
		return ret;
	}

	ret = data->stats_->streamOn();
	if (ret) {
		LOG(Camss, Error) << "Failed to start the statistics node";
		data->params_->streamOff();
		data->ipa_->stop();
		freeBuffers(camera);
		return ret;
	}

	data->videoStreaming_ = false;
	data->running_ = true;

	return 0;
}

void PipelineHandlerCamss::stopDevice(Camera *camera)
{
	CamssCameraData *data = cameraData(camera);

	data->running_ = false;

	/* Image first, statistics after it, then parameters */
	data->video_->streamOff();
	data->pix_->setFrameStartEnabled(false);
	data->videoStreaming_ = false;
	data->stats_->streamOff();
	data->params_->streamOff();

	data->ipa_->stop();

	data->cancelPending();

	freeBuffers(camera);
}

int PipelineHandlerCamss::queueRequestDevice(Camera *camera, Request *request)
{
	CamssCameraData *data = cameraData(camera);

	if (!request->findBuffer(&data->stream_)) {
		LOG(Camss, Error) << "Request has no buffer for the stream";
		return -EINVAL;
	}

	CamssFrameInfo *info = data->prepareFrameInfo(request);
	if (!info)
		return -ENOBUFS;

	data->ipa_->queueRequest(request->sequence(), request->controls());
	data->ipa_->computeParams(request->sequence(), info->paramsBuffer->cookie());

	return 0;
}

bool PipelineHandlerCamss::match(DeviceEnumerator *enumerator)
{
	DeviceMatch dm("qcom-camss");
	dm.add("msm_vfe0_pix");
	dm.add("msm_vfe0_video3");
	dm.add("msm_vfe0_isp_params");
	dm.add("msm_vfe0_isp_stats");

	media_ = acquireMediaDevice(enumerator, dm);
	if (!media_)
		return false;

	/* Sensors and the csiphy each one is wired to, by csiphy index */
	std::vector<std::tuple<unsigned int, MediaEntity *, MediaEntity *>> sensors;
	const std::string csiphyPrefix = "msm_csiphy";

	for (MediaEntity *entity : media_->entities()) {
		if (entity->function() != MEDIA_ENT_F_CAM_SENSOR)
			continue;

		for (const MediaPad *pad : entity->pads()) {
			if (!(pad->flags() & MEDIA_PAD_FL_SOURCE))
				continue;

			for (MediaLink *link : pad->links()) {
				MediaEntity *csiphy = link->sink()->entity();
				const std::string &name = csiphy->name();
				if (name.compare(0, csiphyPrefix.size(), csiphyPrefix))
					continue;

				unsigned int index = std::strtoul(name.c_str() + csiphyPrefix.size(),
								  nullptr, 10);
				sensors.emplace_back(index, entity, csiphy);
			}
		}
	}

	std::sort(sensors.begin(), sensors.end(),
		  [](const auto &a, const auto &b) { return std::get<0>(a) < std::get<0>(b); });

	/* Each sensor takes the csid, ispif and VFE of its rank */
	unsigned int registered = 0;
	for (unsigned int i = 0; i < sensors.size(); i++) {
		auto [index, sensor, csiphy] = sensors[i];

		if (i >= kCamssNumVfe ||
		    !media_->getEntityByName("msm_vfe" + std::to_string(i) + "_isp_params")) {
			LOG(Camss, Warning) << "No VFE ISP left for " << sensor->name();
			continue;
		}

		auto data = std::make_unique<CamssCameraData>(this, i);
		if (data->init(media_.get(), sensor, csiphy)) {
			LOG(Camss, Error) << "Failed to set up " << sensor->name();
			continue;
		}

		if (data->loadIPA()) {
			LOG(Camss, Error) << "Failed to load the IPA for " << sensor->name();
			continue;
		}

		LOG(Camss, Info) << sensor->name() << " on msm_csiphy" << index
				 << ", msm_csid" << i << ", msm_vfe" << i;

		const std::string id = data->sensor_->id();
		std::set<Stream *> streams{ &data->stream_ };
		std::shared_ptr<Camera> camera = Camera::create(std::move(data), id, streams);
		registerCamera(std::move(camera));
		registered++;
	}

	return registered > 0;
}

REGISTER_PIPELINE_HANDLER(PipelineHandlerCamss, "camss")

} /* namespace libcamera */
