/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Contrast autofocus for the software ISP
 */

#pragma once

#include <vector>

#include <libcamera/geometry.h>

#include "algorithm.h"

namespace libcamera {

namespace ipa::softisp::algorithms {

class Af : public Algorithm
{
public:
	Af() = default;
	~Af() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context,
		      const IPAConfigInfo &configInfo) override;
	void queueRequest(IPAContext &context,
			  const uint32_t frame,
			  IPAFrameContext &frameContext,
			  const ControlList &controls) override;
	void process(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     const SwIspStats *stats,
		     ControlList &metadata) override;

private:
	enum class Phase {
		Idle,
		Coarse,
		Fine,
	};

	double measure(const SwIspStats *stats) const;
	void startScan(IPAContext &context);
	void moveTo(IPAContext &context, int32_t pos);
	void finishScan(IPAContext &context);
	int32_t clampPos(int32_t pos) const;
	int32_t dioptresToPos(float dioptres) const;
	float posToDioptres(int32_t pos) const;
	void setWindow(const Rectangle &window);

	/* Tuning */
	int32_t infinity_ = 0;
	int32_t macro_ = 0;
	float macroDioptres_ = 10.0f;
	int32_t coarseStep_ = 32;
	int32_t fineStep_ = 6;
	double dropRatio_ = 0.8;
	double rescanRatio_ = 0.7;
	unsigned int rescanFrames_ = 3;
	double minContrast_ = 0.15;

	/* Configuration */
	bool enabled_ = false;
	int32_t lensMin_ = 0;
	int32_t lensMax_ = 0;
	int32_t searchMin_ = 0;
	int32_t searchMax_ = 0;
	Size sensorSize_;

	/* State */
	int mode_ = 0;
	int state_ = 0;
	Phase phase_ = Phase::Idle;
	int32_t pos_ = 0;
	int32_t bestPos_ = 0;
	double best_ = 0;
	double worst_ = 0;
	int32_t fineEnd_ = 0;
	unsigned int settle_ = 0;
	double focused_ = 0;
	unsigned int dropCount_ = 0;
	bool paused_ = false;
	std::vector<unsigned int> zones_;
};

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
