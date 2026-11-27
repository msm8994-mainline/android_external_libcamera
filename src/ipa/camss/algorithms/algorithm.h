/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm CAMSS VFE 4.6 IPA algorithm base class
 */

#pragma once

#include <libipa/algorithm.h>

#include "../module.h"

namespace libcamera {

namespace ipa::camss {

class Algorithm : public libcamera::ipa::Algorithm<Module>
{
};

} /* namespace ipa::camss */

} /* namespace libcamera */
