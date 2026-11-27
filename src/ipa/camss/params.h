/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm VFE 4.6 ISP parameters buffer writer
 */

#pragma once

#include <stdint.h>

#include <span>

#include <linux/qcom-camss-vfe46.h>

namespace libcamera {

namespace ipa::camss {

/*
 * Writes register and DMI records into a parameters buffer
 * (struct camss_vfe46_params). Records are applied by the kernel in order,
 * so a later record for the same register wins.
 */
class Vfe46Params
{
public:
	Vfe46Params(std::span<uint8_t> data);

	void write(uint32_t offset, std::span<const uint32_t> values);
	void write(uint32_t offset, uint32_t value)
	{
		write(offset, std::span<const uint32_t>(&value, 1));
	}
	void mask(uint32_t offset, uint32_t mask, uint32_t value);
	void dmi32(uint32_t bank, std::span<const uint32_t> values);
	/* values: lo, hi pairs */
	void dmi64(uint32_t bank, std::span<const uint32_t> values);

	size_t bytesused() const { return sizeof(*header_) + used_; }
	bool overflow() const { return overflow_; }

private:
	void record(uint32_t type, uint32_t offset, std::span<const uint32_t> values);

	struct camss_vfe46_params *header_;
	std::span<uint8_t> data_;
	size_t used_;
	bool overflow_;
};

} /* namespace ipa::camss */

} /* namespace libcamera */
