/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm CAMSS VFE 4.6 IPA module
 */

#pragma once

#include <libcamera/ipa/core_ipa_interface.h>

#include <libipa/module.h>

#include "ipa_context.h"
#include "params.h"
#include "stats.h"

namespace libcamera {

namespace ipa::camss {

using Module = ipa::Module<IPAContext, IPAFrameContext, IPACameraSensorInfo,
			   Vfe46Params, Vfe46Stats>;

} /* namespace ipa::camss */

} /* namespace libcamera */
