/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm VFE 4.6 Bayer grid statistics helpers
 */

#include "bg.h"

#include <algorithm>

namespace libcamera {

namespace ipa::camss::algorithms {

BgMeans bgMeans(const IPAContext &context, const Vfe46Stats &stats,
		bool skipExtremes)
{
	std::span<const Vfe46BgRegion> bg = stats.get<Vfe46BgRegion>(CAMSS_VFE46_STATS_BG);
	unsigned int num = context.configuration.bg.hNum * context.configuration.bg.vNum;
	double r = 0, g = 0, b = 0;
	unsigned int used = 0;

	num = std::min<size_t>(num, bg.size());

	for (unsigned int i = 0; i < num; i++) {
		const Vfe46BgRegion &reg = bg[i];

		if (!reg.rCount || !reg.bCount || !reg.grCount || !reg.gbCount)
			continue;

		double rm = static_cast<double>(reg.rSum) / reg.rCount;
		double bm = static_cast<double>(reg.bSum) / reg.bCount;
		double gm = (static_cast<double>(reg.grSum) / reg.grCount +
			     static_cast<double>(reg.gbSum) / reg.gbCount) / 2;

		if (skipExtremes) {
			double hi = std::max({ rm, gm, bm });
			double lo = std::min({ rm, gm, bm });

			if (hi > 0.9 * kBgMaxValue || lo < 0.002 * kBgMaxValue)
				continue;
		}

		r += rm;
		g += gm;
		b += bm;
		used++;
	}

	if (!used)
		return { RGB<double>({ 0.0, 0.0, 0.0 }), 0 };

	double n = used * kBgMaxValue;
	return { RGB<double>({ r / n, g / n, b / n }), used };
}

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
