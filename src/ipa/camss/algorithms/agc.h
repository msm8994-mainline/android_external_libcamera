/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm VFE 4.6 auto exposure and gain
 */

#pragma once

#include <libipa/agc.h>

#include "algorithm.h"

namespace libcamera {

namespace ipa::camss::algorithms {

class Agc : public Algorithm
{
public:
	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context,
		      const IPACameraSensorInfo &configInfo) override;
	void queueRequest(IPAContext &context, const uint32_t frame,
			  IPAFrameContext &frameContext,
			  const ControlList &controls) override;
	void prepare(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     Vfe46Params *params) override;
	void process(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     const Vfe46Stats *stats,
		     ControlList &metadata) override;

private:
	AgcAlgorithm agc_;
};

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
