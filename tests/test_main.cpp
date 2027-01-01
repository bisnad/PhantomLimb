/** \file test_main.cpp
*   Provides main() for the test program. Tests go into their own test_*.cpp files.
*/

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include "doctest.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_leapfrog_solver.h"
#include "dab_pl_sim_spring_simulation.h"

using namespace dab::pl;

namespace
{

/// The simulations are singletons, so a test could change the settings for all following tests. This sets the
/// default values again before each test, and before each run with other subcases.
struct SettingsReset : public doctest::IReporter
{
    explicit SettingsReset(const doctest::ContextOptions&) {}

    static void reset()
    {
        SpringSimulation& springs = SpringSimulation::get();
        springs.setSpace(SimulationSpace::Spatial);
        springs.setGravity(Vectorf<3>::Zero());
        springs.setDamping(0.1f);
        springs.setViscosityScale(0.02f);
        springs.setPropulsionScale(0.02f);
        springs.setMedium(Medium::Original);
        springs.setDrag(3.0f);
        springs.setDragRatio(2.0f);
        springs.ground() = Ground();

        BodySimulation& body = BodySimulation::get();
        body.setSolver(LeapFrogSolver::get());
        body.setSpringSimStepSize(0.05f);
        body.setSpringSimStepCount(50);
        body.setContactListener(nullptr);

        BodySegment::configureSpringType(SpringType::Directed);
        BodySegment::configureSpringLength(0.05f);
        BodySegment::configureSpringLengthStiffness(0.9f);
        BodySegment::configureSpringDirStiffness(0.1f);
        BodySegment::configureSpringTwistStiffness(0.1f);
        BodySegment::configureSpringDamping(0.3f);
        BodySegment::configurePointMass(0.1f);
        BodySegment::configureWidth(0.0f);
    }

    void test_case_start(const doctest::TestCaseData&) override { reset(); }
    void test_case_reenter(const doctest::TestCaseData&) override { reset(); }

    void report_query(const doctest::QueryData&) override {}
    void test_run_start() override {}
    void test_run_end(const doctest::TestRunStats&) override {}
    void test_case_end(const doctest::CurrentTestCaseStats&) override {}
    void test_case_exception(const doctest::TestCaseException&) override {}
    void subcase_start(const doctest::SubcaseSignature&) override {}
    void subcase_end() override {}
    void log_assert(const doctest::AssertData&) override {}
    void log_message(const doctest::MessageData&) override {}
    void test_case_skipped(const doctest::TestCaseData&) override {}
};

} // namespace

REGISTER_LISTENER("settings_reset", 1, SettingsReset);
