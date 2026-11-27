/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm VFE 4.6 ISP parameters buffer writer
 */

#include "params.h"

#include <string.h>

#include <libcamera/base/log.h>

namespace libcamera {

LOG_DECLARE_CATEGORY(IPACamss)

namespace ipa::camss {

Vfe46Params::Vfe46Params(std::span<uint8_t> data)
	: header_(reinterpret_cast<struct camss_vfe46_params *>(data.data())),
	  used_(0), overflow_(false)
{
	size_t size = std::min<size_t>(data.size(), CAMSS_VFE46_PARAMS_MAX_SIZE);

	data_ = data.subspan(sizeof(*header_), size - sizeof(*header_));
	header_->version = CAMSS_VFE46_PARAMS_VERSION;
	header_->data_size = 0;
}

void Vfe46Params::record(uint32_t type, uint32_t offset,
			 std::span<const uint32_t> values)
{
	struct camss_vfe46_record rec = {
		.type = type,
		.off = offset,
		.count = static_cast<uint32_t>(values.size()),
	};
	size_t size = sizeof(rec) + values.size_bytes();

	if (!values.size() || used_ + size > data_.size()) {
		if (values.size() && !overflow_)
			LOG(IPACamss, Error) << "Parameters buffer full";
		overflow_ |= !!values.size();
		return;
	}

	memcpy(data_.data() + used_, &rec, sizeof(rec));
	memcpy(data_.data() + used_ + sizeof(rec), values.data(), values.size_bytes());
	used_ += size;
	header_->data_size = used_;
}

void Vfe46Params::write(uint32_t offset, std::span<const uint32_t> values)
{
	record(CAMSS_VFE46_REC_WRITE, offset, values);
}

void Vfe46Params::mask(uint32_t offset, uint32_t mask, uint32_t value)
{
	const uint32_t data[2] = { mask, value & mask };

	record(CAMSS_VFE46_REC_MASK, offset, data);
}

void Vfe46Params::dmi32(uint32_t bank, std::span<const uint32_t> values)
{
	record(CAMSS_VFE46_REC_DMI32, 0x100 | bank, values);
}

void Vfe46Params::dmi64(uint32_t bank, std::span<const uint32_t> values)
{
	record(CAMSS_VFE46_REC_DMI64, 0x100 | bank, values);
}

} /* namespace ipa::camss */

} /* namespace libcamera */
