#pragma once

#include "BenchFixture.h"
#include "BenchHarness.h"

namespace OSF::Locomotion::Bench
{
	void RunSuiteStartup(BenchRunner& runner, const BenchFixture& fx);
	void RunSuiteMathAndRig(BenchRunner& runner, const BenchFixture& fx);
	void RunSuiteMatching(BenchRunner& runner, const BenchFixture& fx);
	void RunSuiteMovement(BenchRunner& runner, const BenchFixture& fx);

	void RunSuiteSamplingAndBlend(BenchRunner& runner, const BenchFixture& fx);
	void RunSuitePoseWarping(BenchRunner& runner, const BenchFixture& fx);
	void RunSuiteSecondaryMotion(BenchRunner& runner, const BenchFixture& fx);
	void RunSuiteFootIK(BenchRunner& runner, const BenchFixture& fx);
	void RunSuiteAirborneAndBus(BenchRunner& runner, const BenchFixture& fx);

	void RunSuitePipelineE2E(BenchRunner& runner, const BenchFixture& fx);
}
