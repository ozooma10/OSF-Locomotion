#pragma once

#include "BenchFixture.h"
#include "BenchHarness.h"

namespace OSF::Locomotion::Bench
{
	void RunSuiteStartup(BenchRunner& a_runner, const BenchFixture& a_fx);
	void RunSuiteMathAndRig(BenchRunner& a_runner, const BenchFixture& a_fx);
	void RunSuiteMatching(BenchRunner& a_runner, const BenchFixture& a_fx);
	void RunSuiteMovement(BenchRunner& a_runner, const BenchFixture& a_fx);

	void RunSuiteSamplingAndBlend(BenchRunner& a_runner, const BenchFixture& a_fx);
	void RunSuitePoseWarping(BenchRunner& a_runner, const BenchFixture& a_fx);
	void RunSuiteSecondaryMotion(BenchRunner& a_runner, const BenchFixture& a_fx);
	void RunSuiteFootIK(BenchRunner& a_runner, const BenchFixture& a_fx);
	void RunSuiteAirborneAndBus(BenchRunner& a_runner, const BenchFixture& a_fx);

	void RunSuitePipelineE2E(BenchRunner& a_runner, const BenchFixture& a_fx);
}
