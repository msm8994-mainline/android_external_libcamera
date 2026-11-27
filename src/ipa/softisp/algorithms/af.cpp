/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Contrast autofocus for the software ISP
 *
 * The focus measure is the per-zone green gradient energy from SwStatsCpu,
 * normalised by brightness so that exposure changes during a scan don't
 * look like focus changes. A scan walks the lens from the far end of the
 * search range towards macro in coarse steps until the measure has clearly
 * passed its peak, then refines around the best coarse position.
 *
 * Continuous mode scans once, then watches the measure at the focused
 * position and scans again when it drops for a few statistics periods.
 */

#include "af.h"

#include <algorithm>
#include <cmath>

#include <libcamera/base/log.h>

#include <libcamera/control_ids.h>

#include "libcamera/internal/software_isp/swisp_stats.h"

namespace libcamera {

namespace ipa::softisp::algorithms {

LOG_DEFINE_CATEGORY(IPASoftAf)

static constexpr unsigned int kGrid = SwIspStats::kAfGrid;

int Af::init(IPAContext &context, const ValueNode &tuningData)
{
	infinity_ = tuningData["infinity"].get<int32_t>().value_or(0);
	macro_ = tuningData["macro"].get<int32_t>().value_or(0);
	macroDioptres_ = tuningData["macroDioptres"].get<float>().value_or(10.0f);
	coarseStep_ = tuningData["coarseStep"].get<int32_t>().value_or(32);
	fineStep_ = tuningData["fineStep"].get<int32_t>().value_or(6);
	dropRatio_ = tuningData["dropRatio"].get<double>().value_or(0.8);
	rescanRatio_ = tuningData["rescanRatio"].get<double>().value_or(0.7);
	rescanFrames_ = tuningData["rescanFrames"].get<unsigned int>().value_or(3);
	minContrast_ = tuningData["minContrast"].get<double>().value_or(0.15);

	context.ctrlMap[&controls::AfMode] =
		ControlInfo(controls::AfModeValues, controls::AfModeContinuous);
	context.ctrlMap[&controls::AfTrigger] =
		ControlInfo(controls::AfTriggerValues, controls::AfTriggerStart);
	context.ctrlMap[&controls::AfMetering] =
		ControlInfo(controls::AfMeteringValues, controls::AfMeteringAuto);
	context.ctrlMap[&controls::AfWindows] =
		ControlInfo(Rectangle{}, Rectangle(65535, 65535, 65535, 65535), Rectangle{});
	context.ctrlMap[&controls::AfPause] =
		ControlInfo(controls::AfPauseValues, controls::AfPauseResume);
	context.ctrlMap[&controls::LensPosition] =
		ControlInfo(0.0f, macroDioptres_, 0.0f);

	return 0;
}

int Af::configure(IPAContext &context, const IPAConfigInfo &configInfo)
{
	enabled_ = configInfo.lensMax > configInfo.lensMin;
	lensMin_ = configInfo.lensMin;
	lensMax_ = configInfo.lensMax;
	sensorSize_ = context.sensorInfo.analogCrop.size();

	if (!enabled_) {
		LOG(IPASoftAf, Info) << "No lens, autofocus disabled";
		return 0;
	}

	if (macro_ <= infinity_) {
		infinity_ = lensMin_;
		macro_ = lensMax_;
	}

	/* Search a little past both calibration points, like the module vendor */
	int32_t span = macro_ - infinity_;
	searchMin_ = std::clamp(infinity_ - span / 4, lensMin_, lensMax_);
	searchMax_ = std::clamp(macro_ + span / 4, lensMin_, lensMax_);

	mode_ = controls::AfModeContinuous;
	state_ = controls::AfStateIdle;
	paused_ = false;
	phase_ = Phase::Idle;
	setWindow(Rectangle{});
	moveTo(context, infinity_);
	startScan(context);

	return 0;
}

void Af::setWindow(const Rectangle &window)
{
	zones_.clear();

	if (window.isNull() || !sensorSize_.width || !sensorSize_.height) {
		/* Centre-weighted default: the middle 3x3 zones */
		for (unsigned int y = 1; y < kGrid - 1; y++)
			for (unsigned int x = 1; x < kGrid - 1; x++)
				zones_.push_back(y * kGrid + x);
		return;
	}

	Point c = window.center();
	int zx = std::clamp<int>(c.x * static_cast<int>(kGrid) / static_cast<int>(sensorSize_.width), 0, kGrid - 1);
	int zy = std::clamp<int>(c.y * static_cast<int>(kGrid) / static_cast<int>(sensorSize_.height), 0, kGrid - 1);
	for (int y = std::max(zy - 1, 0); y <= std::min<int>(zy + 1, kGrid - 1); y++)
		for (int x = std::max(zx - 1, 0); x <= std::min<int>(zx + 1, kGrid - 1); x++)
			zones_.push_back(y * kGrid + x);
}

int32_t Af::clampPos(int32_t pos) const
{
	return std::clamp(pos, lensMin_, lensMax_);
}

int32_t Af::dioptresToPos(float dioptres) const
{
	return clampPos(infinity_ + std::lround((macro_ - infinity_) * dioptres / macroDioptres_));
}

float Af::posToDioptres(int32_t pos) const
{
	if (macro_ == infinity_)
		return 0.0f;
	return std::max(0.0f, static_cast<float>(pos - infinity_) * macroDioptres_ /
				      static_cast<float>(macro_ - infinity_));
}

void Af::moveTo(IPAContext &context, int32_t pos)
{
	pos = clampPos(pos);
	if (pos != pos_ || !context.activeState.lens.valid) {
		pos_ = pos;
		context.activeState.lens.position = pos;
		context.activeState.lens.changed = true;
		context.activeState.lens.valid = true;
		/* Skip the statistics of the frame that may still see the move */
		settle_ = 1;
	}
}

void Af::startScan(IPAContext &context)
{
	phase_ = Phase::Coarse;
	state_ = controls::AfStateScanning;
	best_ = 0;
	worst_ = 0;
	bestPos_ = searchMin_;
	dropCount_ = 0;
	moveTo(context, searchMin_);
}

void Af::finishScan(IPAContext &context)
{
	phase_ = Phase::Idle;
	moveTo(context, bestPos_);

	/* A flat curve means nothing in the window has detail to focus on */
	bool ok = best_ > 0 && (best_ - worst_) / best_ >= minContrast_;
	state_ = ok ? controls::AfStateFocused : controls::AfStateFailed;
	focused_ = best_;
}

double Af::measure(const SwIspStats *stats) const
{
	uint64_t sum = 0, n = 0;

	for (unsigned int z : zones_) {
		sum += stats->afSharpness[z];
		n += stats->afSamples[z];
	}
	if (!n || !stats->numPixels_)
		return 0.0;

	/* Gradient energy scales with brightness squared: divide it out */
	double mean = static_cast<double>(stats->sum_.g()) / stats->numPixels_;
	if (mean < 1.0)
		return 0.0;
	return static_cast<double>(sum) / n / (mean * mean);
}

void Af::queueRequest(IPAContext &context,
		      [[maybe_unused]] const uint32_t frame,
		      [[maybe_unused]] IPAFrameContext &frameContext,
		      const ControlList &controls)
{
	if (!enabled_)
		return;

	const auto &mode = controls.get(controls::AfMode);
	if (mode && *mode != mode_) {
		mode_ = *mode;
		phase_ = Phase::Idle;
		state_ = controls::AfStateIdle;
		if (mode_ == controls::AfModeContinuous)
			startScan(context);
	}

	const auto &metering = controls.get(controls::AfMetering);
	const auto &windows = controls.get(controls::AfWindows);
	if (metering && *metering == controls::AfMeteringAuto)
		setWindow(Rectangle{});
	else if (windows && !windows->empty())
		setWindow((*windows)[0]);

	const auto &pause = controls.get(controls::AfPause);
	if (pause) {
		/* A scan in progress always completes; pausing stops rescans */
		paused_ = *pause != controls::AfPauseResume;
		dropCount_ = 0;
	}

	if (mode_ == controls::AfModeManual) {
		const auto &lens = controls.get(controls::LensPosition);
		if (lens)
			moveTo(context, dioptresToPos(*lens));
		return;
	}

	const auto &trigger = controls.get(controls::AfTrigger);
	if (!trigger)
		return;

	if (mode_ != controls::AfModeAuto)
		return;

	if (*trigger == controls::AfTriggerStart) {
		startScan(context);
	} else if (*trigger == controls::AfTriggerCancel && phase_ != Phase::Idle) {
		phase_ = Phase::Idle;
		state_ = controls::AfStateIdle;
	}
}

void Af::process(IPAContext &context,
		 [[maybe_unused]] const uint32_t frame,
		 [[maybe_unused]] IPAFrameContext &frameContext,
		 const SwIspStats *stats,
		 ControlList &metadata)
{
	if (!enabled_)
		return;

	metadata.set(controls::AfState, state_);
	if (mode_ == controls::AfModeContinuous)
		metadata.set(controls::AfPauseState,
			     !paused_ ? controls::AfPauseStateRunning
			     : phase_ != Phase::Idle ? controls::AfPauseStatePausing
						     : controls::AfPauseStatePaused);
	metadata.set(controls::LensPosition, posToDioptres(pos_));

	if (!stats->valid)
		return;
	if (settle_) {
		settle_--;
		return;
	}

	double s = measure(stats);

	switch (phase_) {
	case Phase::Idle:
		if (mode_ != controls::AfModeContinuous || paused_ ||
		    state_ == controls::AfStateScanning)
			return;
		/* Watch for the scene going out of focus */
		if (focused_ > 0 && s < focused_ * rescanRatio_) {
			if (++dropCount_ >= rescanFrames_)
				startScan(context);
		} else {
			dropCount_ = 0;
			/* Follow slow changes so lighting drift doesn't trigger scans */
			focused_ = focused_ * 0.9 + s * 0.1;
		}
		return;

	case Phase::Coarse:
		if (s > best_) {
			best_ = s;
			bestPos_ = pos_;
		}
		if (worst_ == 0 || s < worst_)
			worst_ = s;

		/* Past the peak: the measure fell well below the best seen */
		if ((best_ > 0 && s < best_ * dropRatio_ && pos_ - bestPos_ >= 2 * coarseStep_) ||
		    pos_ >= searchMax_) {
			phase_ = Phase::Fine;
			fineEnd_ = std::min(bestPos_ + coarseStep_, searchMax_);
			int32_t start = std::max(bestPos_ - coarseStep_ + fineStep_, searchMin_);
			moveTo(context, start);
			return;
		}
		moveTo(context, pos_ + coarseStep_);
		return;

	case Phase::Fine:
		if (s > best_) {
			best_ = s;
			bestPos_ = pos_;
		}
		if (s < worst_)
			worst_ = s;
		if (pos_ + fineStep_ > fineEnd_) {
			finishScan(context);
			return;
		}
		moveTo(context, pos_ + fineStep_);
		return;
	}
}

REGISTER_IPA_ALGORITHM(Af, "Af")

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
