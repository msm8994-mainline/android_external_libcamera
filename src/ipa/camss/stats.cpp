/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm VFE 4.6 ISP statistics buffer access
 */

#include "stats.h"

namespace libcamera {

namespace ipa::camss {

Vfe46Stats::Vfe46Stats(std::span<const uint8_t> data)
	: header_(reinterpret_cast<const struct camss_vfe46_stats *>(data.data())),
	  data_(data)
{
}

bool Vfe46Stats::valid(enum camss_vfe46_stats_type type) const
{
	if (data_.size() < sizeof(*header_) ||
	    header_->version != CAMSS_VFE46_STATS_VERSION)
		return false;
	if (!(header_->valid & (1U << type)))
		return false;
	return header_->offset[type] + header_->size[type] <= data_.size();
}

} /* namespace ipa::camss */

} /* namespace libcamera */
