/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm VFE 4.6 auto white balance
 *
 * Grey world over the Bayer grid regions that are neither dark nor clipped,
 * on the colour temperature curve of the tuning data. The gains go to the
 * demosaic block (which uses them for its interpolation classifier) and to
 * the white balance block, as the stock camera does.
 */

#include "awb.h"

#include <algorithm>
#include <cmath>

#include <libcamera/base/log.h>

#include <libcamera/control_ids.h>

#include "bg.h"

namespace libcamera {

namespace ipa::camss::algorithms {

LOG_DEFINE_CATEGORY(CamssAwb)

static constexpr unsigned int kDefaultLux = 500;

/* Demosaic 0x5DC block: WB gains and reciprocals, Q7, 9 bits each */
static constexpr uint32_t kDemosaicWbGain = 0x5e0;
static constexpr uint32_t kDemosaicWbInvGain = 0x5e4;
/* White balance block: G, B in the first word, R in the second, Q7 12 bits */
static constexpr uint32_t kWbGain0 = 0x63c;
static constexpr uint32_t kWbGain1 = 0x640;

namespace {

class CamssAwbStats final : public AwbStats
{
public:
	CamssAwbStats(const RGB<double> &means)
		: means_(means)
	{
		double g = std::max(means.g(), 1e-6);
		rg_ = means.r() / g;
		bg_ = means.b() / g;
	}

	double computeColourError(const RGB<double> &gains) const override
	{
		double deltaR = gains.r() * rg_ - 1.0;
		double deltaB = gains.b() * bg_ - 1.0;
		return deltaR * deltaR + deltaB * deltaB;
	}

	RGB<double> rgbMeans() const override
	{
		return means_;
	}

	bool valid() const override
	{
		return means_.g() > 0.0;
	}

private:
	RGB<double> means_;
	double rg_;
	double bg_;
};

uint32_t q7(double v, unsigned int bits)
{
	long q = std::lround(v * 128.0);
	return std::clamp<long>(q, 0, (1L << bits) - 1);
}

} /* namespace */

int Awb::init(IPAContext &context, const ValueNode &tuningData)
{
	maxDigitalGain_ = tuningData["maxDigitalGain"].get<double>().value_or(1.0);

	return awbAlgo_.init(tuningData, context.ctrlMap);
}

int Awb::configure(IPAContext &context,
		   [[maybe_unused]] const IPACameraSensorInfo &configInfo)
{
	return awbAlgo_.configure(context.activeState.awb);
}

void Awb::queueRequest(IPAContext &context, const uint32_t frame,
		       IPAFrameContext &frameContext, const ControlList &controls)
{
	awbAlgo_.queueRequest(context.activeState.awb, frame, frameContext.awb,
			      controls);
}

void Awb::prepare(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext, Vfe46Params *params)
{
	awbAlgo_.prepare(context.activeState.awb, frameContext.awb);

	double r = frameContext.awb.gains.r() / frameContext.awb.gains.g();
	double b = frameContext.awb.gains.b() / frameContext.awb.gains.g();

	params->write(kDemosaicWbGain,
		      1U << 31 | q7(b, 9) << 15 | 9U << 9 | q7(r, 9));
	params->write(kDemosaicWbInvGain,
		      q7(1.0 / b, 9) << 15 | q7(1.0 / r, 9));
	/*
	 * The digital gain the AGC asks for beyond the sensor's analogue gain
	 * goes through the white balance gains, which follow the statistics
	 * the AGC measures.
	 */
	const auto &agc = context.activeState.agc;
	double d = 1.0;
	if (agc.autoExposureEnabled && agc.autoGainEnabled)
		d = std::clamp(agc.automatic.digitalGain * agc.automatic.quantizationGain,
			       1.0, maxDigitalGain_);
	else if (const auto &hold = context.activeState.agcHold;
		 hold.valid && hold.light > 0.0 &&
		 std::abs(std::log(agc.manual.exposure * agc.manual.gain /
				   hold.light)) < 0.15)
		/* AE lock: manual values that are the locked auto ones */
		d = std::clamp(hold.digital, 1.0, maxDigitalGain_);

	params->write(kWbGain0, q7(b * d, 12) << 16 | q7(d, 12));
	params->write(kWbGain1, q7(r * d, 12));
}

void Awb::process(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext, const Vfe46Stats *stats,
		  ControlList &metadata)
{
	RGB<double> means({ 0.0, 0.0, 0.0 });

	if (stats && stats->valid(CAMSS_VFE46_STATS_BG))
		means = bgMeans(context, *stats, true).rgb;

	CamssAwbStats awbStats(means);
	awbAlgo_.process(context.activeState.awb, frameContext.awb, awbStats,
			 kDefaultLux, metadata);
}

REGISTER_IPA_ALGORITHM(Awb, "Awb")

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
