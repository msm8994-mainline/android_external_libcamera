/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm VFE 4.6 static block state
 */

#include "base.h"

#include <string.h>

#include <libcamera/base/file.h>
#include <libcamera/base/log.h>

#include <linux/qcom-camss-vfe46.h>

#include "libcamera/internal/value_node.h"

namespace libcamera {

namespace ipa::camss::algorithms {

LOG_DEFINE_CATEGORY(CamssBase)

/*
 * Tuning data:
 *
 * modes:
 *   - size: [ 4224, 3120 ]
 *     bg: [ 64, 48 ]            # BG statistics regions programmed below
 *     records: ov13860-4224x3120.bin
 *
 * The records file, next to the tuning file, is a parameters buffer
 * (struct camss_vfe46_params): YAML would take too long to parse within
 * the IPA initialisation timeout.
 */
int Base::loadRecords(const std::string &path, Mode &mode)
{
	File file(path);
	if (!file.open(File::OpenModeFlag::ReadOnly)) {
		LOG(CamssBase, Error) << "Failed to open " << path;
		return file.error();
	}

	std::vector<uint8_t> data(file.size());
	if (file.read(data) != static_cast<ssize_t>(data.size()))
		return -EIO;

	struct camss_vfe46_params header;
	if (data.size() < sizeof(header))
		return -EINVAL;
	memcpy(&header, data.data(), sizeof(header));
	if (header.version != CAMSS_VFE46_PARAMS_VERSION ||
	    header.data_size > data.size() - sizeof(header))
		return -EINVAL;

	size_t pos = sizeof(header);
	size_t end = pos + header.data_size;
	while (pos + sizeof(camss_vfe46_record) <= end) {
		struct camss_vfe46_record rec;
		memcpy(&rec, data.data() + pos, sizeof(rec));
		pos += sizeof(rec);
		if (pos + rec.count * 4 > end)
			return -EINVAL;

		Record r{ rec.type, rec.off, std::vector<uint32_t>(rec.count) };
		memcpy(r.data.data(), data.data() + pos, rec.count * 4);
		pos += rec.count * 4;
		mode.records.push_back(std::move(r));
	}

	return 0;
}

int Base::init(IPAContext &context, const ValueNode &tuningData)
{
	const ValueNode &modes = tuningData["modes"];
	if (!modes.isList()) {
		LOG(CamssBase, Error) << "No sensor modes";
		return -EINVAL;
	}

	for (const ValueNode &m : modes.asList()) {
		Mode mode;

		std::vector<uint32_t> size =
			m["size"].get<std::vector<uint32_t>>().value_or(std::vector<uint32_t>{});
		std::vector<uint32_t> bg =
			m["bg"].get<std::vector<uint32_t>>().value_or(std::vector<uint32_t>{});
		if (size.size() != 2 || bg.size() != 2) {
			LOG(CamssBase, Error) << "Invalid mode size or BG grid";
			return -EINVAL;
		}
		mode.size = { size[0], size[1] };
		mode.bgHNum = bg[0];
		mode.bgVNum = bg[1];

		std::optional<std::string> file = m["records"].get<std::string>();
		if (!file) {
			LOG(CamssBase, Error) << "No records for mode " << mode.size;
			return -EINVAL;
		}
		int ret = loadRecords(context.tuningDir + "/" + *file, mode);
		if (ret) {
			LOG(CamssBase, Error)
				<< "Invalid records file " << *file << ": " << ret;
			return ret;
		}

		modes_.push_back(std::move(mode));
	}

	return 0;
}

int Base::configure(IPAContext &context, const IPACameraSensorInfo &configInfo)
{
	mode_ = nullptr;

	/* The exact sensor mode, else the closest one with the same aspect */
	for (const Mode &mode : modes_) {
		if (mode.size == configInfo.outputSize) {
			mode_ = &mode;
			break;
		}
	}

	if (!mode_) {
		const Size &out = configInfo.outputSize;
		uint64_t best = UINT64_MAX;

		for (const Mode &mode : modes_) {
			uint64_t aspectDiff =
				std::abs(static_cast<int64_t>(mode.size.width) * out.height -
					 static_cast<int64_t>(out.width) * mode.size.height);
			if (aspectDiff < best) {
				best = aspectDiff;
				mode_ = &mode;
			}
		}

		LOG(CamssBase, Warning)
			<< "No block state for sensor mode " << out
			<< ", using " << (mode_ ? mode_->size : Size{});
	}

	if (!mode_)
		return -EINVAL;

	context.configuration.bg.hNum = mode_->bgHNum;
	context.configuration.bg.vNum = mode_->bgVNum;
	pending_ = true;

	return 0;
}

void Base::prepare([[maybe_unused]] IPAContext &context,
		   [[maybe_unused]] const uint32_t frame,
		   [[maybe_unused]] IPAFrameContext &frameContext,
		   Vfe46Params *params)
{
	if (!pending_ || !mode_)
		return;

	for (const Record &r : mode_->records) {
		switch (r.type) {
		case CAMSS_VFE46_REC_WRITE:
			params->write(r.offset, r.data);
			break;
		case CAMSS_VFE46_REC_MASK:
			if (r.data.size() == 2)
				params->mask(r.offset, r.data[0], r.data[1]);
			break;
		case CAMSS_VFE46_REC_DMI32:
			params->dmi32(r.offset & 0xff, r.data);
			break;
		case CAMSS_VFE46_REC_DMI64:
			params->dmi64(r.offset & 0xff, r.data);
			break;
		}
	}

	pending_ = false;
}

REGISTER_IPA_ALGORITHM(Base, "Base")

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
