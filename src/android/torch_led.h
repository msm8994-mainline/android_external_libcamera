/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Torch levels of an LED class device
 */

#pragma once

#include <algorithm>
#include <fstream>
#include <string>
#include <utility>

/*
 * The {maximum, default} torch level of an LED, {0, 0} without one. The
 * default is two thirds of the maximum, like the vendor torch of the
 * OnePlus 2 (120 mA of 200 mA).
 */
inline std::pair<unsigned int, unsigned int> torchLevels(const std::string &led)
{
	unsigned int max = 0;
	if (!led.empty()) {
		std::ifstream file("/sys/class/leds/" + led + "/max_brightness");
		if (!(file >> max))
			max = 0;
	}

	return { max, max ? std::max(1u, max * 2 / 3) : 0u };
}
