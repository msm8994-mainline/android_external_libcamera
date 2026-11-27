/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm VFE 4.6 ISP statistics buffer access
 */

#pragma once

#include <stdint.h>

#include <span>

#include <linux/qcom-camss-vfe46.h>

namespace libcamera {

namespace ipa::camss {

/* One region of the Bayer grid (BG) statistics, as written by the VFE 4.6 */
struct Vfe46BgRegion {
	uint32_t rSum;
	uint32_t bSum;
	uint32_t grSum;
	uint32_t gbSum;
	uint16_t rCount;
	uint16_t bCount;
	uint16_t grCount;
	uint16_t gbCount;
	uint32_t reserved[6];
};
static_assert(sizeof(Vfe46BgRegion) == 48);

/* Bayer histogram: 4096 bins, R, B, Gr, Gb count per bin */
static constexpr unsigned int kVfe46BhistBins = 4096;

class Vfe46Stats
{
public:
	Vfe46Stats(std::span<const uint8_t> data);

	bool valid(enum camss_vfe46_stats_type type) const;
	uint32_t sequence() const { return header_->frame_sequence; }

	template<typename T>
	std::span<const T> get(enum camss_vfe46_stats_type type) const
	{
		if (!valid(type))
			return {};
		return { reinterpret_cast<const T *>(data_.data() + header_->offset[type]),
			 header_->size[type] / sizeof(T) };
	}

private:
	const struct camss_vfe46_stats *header_;
	std::span<const uint8_t> data_;
};

} /* namespace ipa::camss */

} /* namespace libcamera */
