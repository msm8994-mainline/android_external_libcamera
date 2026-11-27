/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Qualcomm VFE 4.6 auto exposure and gain
 *
 * Mean luminance AGC on the Bayer grid statistics, with the white balance
 * gains of the frame applied, and the green Bayer histogram for the
 * constraint modes.
 */

#include "agc.h"

#include <vector>

#include <libcamera/base/log.h>

#include <libcamera/control_ids.h>

#include "libipa/colours.h"
#include "libipa/histogram.h"

#include "bg.h"

namespace libcamera {

namespace ipa::camss::algorithms {

LOG_DEFINE_CATEGORY(CamssAgc)

/* Histogram bins handed to the AGC (the hardware has 4096) */
static constexpr unsigned int kHistBins = 256;

int Agc::init(IPAContext &context, const ValueNode &tuningData)
{
	return agc_.init(tuningData, context.camHelper.get(), {
		.sensorInfo = context.sensorInfo,
		.sensorControls = context.sensorControls,
		.ctrlMap = context.ctrlMap,
	});
}

int Agc::configure(IPAContext &context,
		   [[maybe_unused]] const IPACameraSensorInfo &configInfo)
{
	return agc_.configure(context.configuration.agc, context.activeState.agc, {
		.sensorInfo = context.sensorInfo,
		.sensorControls = context.sensorControls,
		.ctrlMap = context.ctrlMap,
	});
}

void Agc::queueRequest(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		       IPAFrameContext &frameContext, const ControlList &controls)
{
	agc_.queueRequest(context.configuration.agc, context.activeState.agc,
			  frameContext.agc, controls);
}

void Agc::prepare(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext,
		  [[maybe_unused]] Vfe46Params *params)
{
	agc_.prepare(context.activeState.agc, frameContext.agc);
}

namespace {

class AgcTraits final : public AgcMeanLuminance::Traits
{
public:
	AgcTraits(const RGB<double> &means)
		: means_(means)
	{
	}

	double estimateLuminance(double gain) const override
	{
		RGB<double> m = means_ * gain;
		return std::min(rec601LuminanceFromRGB(m.min(1.0)), 1.0);
	}

private:
	RGB<double> means_;
};

} /* namespace */

void Agc::process(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext, const Vfe46Stats *stats,
		  ControlList &metadata)
{
	if (stats && stats->valid(CAMSS_VFE46_STATS_BG)) {
		/* The image the user sees has the white balance applied */
		RGB<double> means = bgMeans(context, *stats, false).rgb;
		const RGB<double> &wb = frameContext.awb.gains;
		means = RGB<double>({ means.r() * wb.r(), means.g() * wb.g(),
				      means.b() * wb.b() });

		std::vector<uint32_t> bins(kHistBins, 0);
		std::span<const uint32_t> bh = stats->get<uint32_t>(CAMSS_VFE46_STATS_BHIST);
		if (bh.size() >= kVfe46BhistBins * 4) {
			/* Gr and Gb counts, interleaved after R and B */
			for (unsigned int i = 0; i < kVfe46BhistBins; i++)
				bins[i * kHistBins / kVfe46BhistBins] +=
					bh[i * 4 + 2] + bh[i * 4 + 3];
		} else {
			bins[0] = 1;
		}
		Histogram yHist(bins);
		AgcTraits traits(means);

		/*
		 * ProcessParams holds references, some to temporaries: build
		 * it in the call so they live until it returns.
		 */
		agc_.process(context.configuration.agc, context.activeState.agc,
			     frameContext.agc, { {
				     .traits = traits,
				     .yHist = yHist,
				     .exposure = frameContext.sensor.exposure,
				     .gain = frameContext.sensor.gain,
			     } }, metadata);
		return;
	}

	agc_.process(context.configuration.agc, context.activeState.agc,
		     frameContext.agc, std::nullopt, metadata);
}

REGISTER_IPA_ALGORITHM(Agc, "Agc")

} /* namespace ipa::camss::algorithms */

} /* namespace libcamera */
