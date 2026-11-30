/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm VFE 4.6 auto white balance
 */

#pragma once

#include <libipa/awb.h>
#include <libipa/fixedpoint.h>

#include "algorithm.h"

namespace libcamera {

namespace ipa::camss::algorithms {

class Awb : public Algorithm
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
	/* WB gains are Q7 in the demosaic block (9 bits) */
	AwbAlgorithm<UQ<2, 7>> awbAlgo_;
	/* Most digital gain applied through the WB gains (tuning) */
	double maxDigitalGain_ = 1.0;
};

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
