/** \file test_spring_simulation.cpp
*/

#include "doctest.h"
#include "spring_test_tools.h"

#include <algorithm>
#include <cmath>
#include <limits>

using namespace dab::pl;
using namespace spring_test;

namespace
{

/// A solver that is defined outside of the library: the midpoint method (second order Runge-Kutta).
class MidpointSolver : public Solver
{
public:
    void solve(Vectors& pPositions, Vectors& pVelocities, const AccelerationFunction& pCalcAccelerations) const override
    {
        Vectors accelerations;
        pCalcAccelerations(pPositions, pVelocities, accelerations);

        const Vectors middlePositions = pPositions + pVelocities * 0.5f * mTimeStep;
        const Vectors middleVelocities = pVelocities + accelerations * 0.5f * mTimeStep;
        pCalcAccelerations(middlePositions, middleVelocities, accelerations);

        pPositions += middleVelocities * mTimeStep;
        pVelocities += accelerations * mTimeStep;
    }
};

/// A spring along x with one moving end of mass 1. It has a length of 1.1 at first, and a rest length of 1.
struct Oscillator
{
    explicit Oscillator(float pDamping)
    : spring(new MassPoint3D(0.0f, Vec3(0, 0, 0)), new MassPoint3D(1.0f, Vec3(1.1f, 0, 0)), 1.0f, 1.0f, pDamping)
    {
        sim.addSpring(&spring);
    }

    void step(const Solver& pSolver)
    {
        sim.solve(pSolver, [this] { sim.updateLength(); });
    }

    SpringSimulation3D sim;
    Spring3D spring;
};

/// Largest length reached by an undamped spring.
float
maxOscillation(const Solver& pSolver)
{
    Oscillator oscillator(0.0f);

    float maxLength = 0.0f;
    for (int i = 0; i < 1000; ++i)
    {
        oscillator.step(pSolver);
        maxLength = std::max(maxLength, oscillator.spring.length());
    }

    return maxLength;
}

/// Difference to the exact length of a damped spring after 4 time units.
double
oscillationError(Solver& pSolver, int pStepCount)
{
    const double damping = 0.4;
    const double time = 4.0;
    Oscillator oscillator(static_cast<float>(damping));

    pSolver.setTimeStep(static_cast<float>(time) / pStepCount);
    for (int i = 0; i < pStepCount; ++i) oscillator.step(pSolver);

    const double decay = 0.5 * damping;
    const double frequency = std::sqrt(1.0 - decay * decay);
    const double exact = 1.0 + 0.1 * std::exp(-decay * time) * (std::cos(frequency * time) + decay / frequency * std::sin(frequency * time));

    return std::abs(oscillator.spring.length() - exact);
}

} // namespace

TEST_SUITE("Solver")
{

TEST_CASE("one step with a constant force")
{
    EulerSolver euler;
    LeapFrogSolver leapFrog;
    RungeKuttaSolver rungeKutta;
    MidpointSolver midpoint;
    Solver* solver = nullptr;
    float expectedZ = 0.0f;

    // start at (1, 0, 0) with velocity (0, 2, 0), force (0, 0, 8), mass 2, time step 0.5
    SUBCASE("Euler: old velocity") { solver = &euler; expectedZ = 0.0f; }
    SUBCASE("leapfrog: new velocity") { solver = &leapFrog; expectedZ = 1.0f; }
    SUBCASE("Runge-Kutta: exact") { solver = &rungeKutta; expectedZ = 0.5f; }
    SUBCASE("a solver from outside the library") { solver = &midpoint; expectedZ = 0.5f; }

    solver->setTimeStep(0.5f);
    CHECK(solver->timeStep() == 0.5f);

    // forces that are added before the step act during the whole step
    for (bool addBefore : { false, true })
    {
        CAPTURE(addBefore);
        SpringSimulation3D sim;
        MassPoint3D point(2.0f, Vec3(1, 0, 0));
        MassPoint3D fixedPoint(0.0f, Vec3(5, 0, 0));
        sim.addMassPoint(&fixedPoint);
        sim.addMassPoint(&point);
        point.setVelocity(Vec3(0, 2, 0));

        const auto addForces = [&]
        {
            point.addForce(Vec3(0, 0, 8));
            fixedPoint.addForce(Vec3(0, 0, 8));
        };

        if (addBefore)
        {
            addForces();
            sim.solve(*solver, [] {});
        }
        else sim.solve(*solver, addForces);

        CHECK((point.position() - Vec3(1, 1, expectedZ)).norm() < 1e-6f);
        CHECK((point.velocity() - Vec3(0, 2, 2)).norm() < 1e-6f);
        CHECK(point.force() == Vec3::Zero());
        CHECK(fixedPoint.position() == Vec3(5, 0, 0));
        CHECK(fixedPoint.velocity() == Vec3::Zero());
        CHECK(fixedPoint.force() == Vec3::Zero());
    }
}

TEST_CASE("an undamped spring keeps its energy, except with Euler")
{
    EulerSolver euler;
    LeapFrogSolver leapFrog;
    RungeKuttaSolver rungeKutta;
    euler.setTimeStep(0.05f);
    leapFrog.setTimeStep(0.05f);
    rungeKutta.setTimeStep(0.05f);

    CHECK(maxOscillation(leapFrog) < 1.11f);
    CHECK(maxOscillation(rungeKutta) < 1.101f);
    CHECK(maxOscillation(euler) > 1.2f);
}

TEST_CASE("smaller time steps reduce the error as expected for each solver")
{
    EulerSolver euler;
    LeapFrogSolver leapFrog;
    RungeKuttaSolver rungeKutta;
    MidpointSolver midpoint;

    // half the time step: error / 2 for first order, / 4 for second order, / 16 for fourth order
    CHECK(oscillationError(euler, 80) / oscillationError(euler, 160) == doctest::Approx(2.0).epsilon(0.2));
    CHECK(oscillationError(leapFrog, 80) / oscillationError(leapFrog, 160) == doctest::Approx(2.0).epsilon(0.2));
    CHECK(oscillationError(midpoint, 20) / oscillationError(midpoint, 40) == doctest::Approx(4.0).epsilon(0.2));
    CHECK(oscillationError(rungeKutta, 4) / oscillationError(rungeKutta, 8) == doctest::Approx(16.0).epsilon(0.35));
}

TEST_CASE("the springs are up to date whenever the forces are calculated")
{
    // the second spring is added first, so that it is also updated first
    TestSimulation t;
    RungeKuttaSolver rungeKutta;
    rungeKutta.setTimeStep(0.5f);
    MassPoint3D* middle = new MassPoint3D(1.0f, Vec3(1, 0, 0));
    DirSpring3D* second = t.add(middle, new MassPoint3D(1.0f, Vec3(2, 0, 0)), Vec3(1, 0, 0));
    DirSpring3D* first = t.add(new MassPoint3D(0.0f, Vec3(0, 0, 0)), middle, Vec3(1, 0, 0));
    middle->setVelocity(Vec3(0, 1, 0));

    int callCount = 0;
    t.sim.solve(rungeKutta, [&]
    {
        ++callCount;
        const Vec3 dir = middle->position().normalized();
        CHECK((first->direction() - dir).norm() < 1e-6f);
        CHECK((second->worldRestDir() - dir).norm() < 1e-6f);
    });

    CHECK(callCount == 4);
    CHECK(middle->position().y() == doctest::Approx(0.5f));
    CHECK((second->worldRestDir() - middle->position().normalized()).norm() < 1e-6f);
}

TEST_CASE("the reference creature settles at the same shape with Runge-Kutta")
{
    ReferenceCreature leapFrogCreature;
    ReferenceCreature rungeKuttaCreature;
    RungeKuttaSolver rungeKutta;
    rungeKutta.setTimeStep(sTimeStep);
    rungeKuttaCreature.solver = &rungeKutta;

    SUBCASE("3D") {}
    SUBCASE("planar")
    {
        leapFrogCreature.sim.setSpace(SimulationSpace::Planar);
        rungeKuttaCreature.sim.setSpace(SimulationSpace::Planar);
    }

    for (int i = 0; i < 4000; ++i)
    {
        leapFrogCreature.step();
        rungeKuttaCreature.step();
    }

    CHECK((leapFrogCreature.tip->position() - rungeKuttaCreature.tip->position()).norm() < 0.1f * sLength);
    if (rungeKuttaCreature.sim.space() == SimulationSpace::Planar) CHECK(rungeKuttaCreature.tip->position().z() == 0.0f);
}

}

TEST_SUITE("SpringSimulation")
{

TEST_CASE("adding and removing springs keeps track of the mass points")
{
    MassPoint3D* a = new MassPoint3D(1.0f, Vec3(0, 0, 0));
    MassPoint3D* b = new MassPoint3D(1.0f, Vec3(1, 0, 0));
    MassPoint3D* c = new MassPoint3D(1.0f, Vec3(2, 0, 0));
    DirSpring3D* first = new DirSpring3D(a, b);
    DirSpring3D* second = new DirSpring3D(b, c);
    SpringSimulation3D sim;
    sim.addSpring(first);
    sim.addSpring(second);

    CHECK(sim.springs().size() == 2);
    CHECK(sim.dirSprings().size() == 2);
    CHECK(sim.massPoints().size() == 3); // b is shared

    sim.removeSpring(first);
    delete first; // also deletes a, but not b
    CHECK(sim.springs().size() == 1);
    REQUIRE(sim.massPoints().size() == 2);
    CHECK(sim.massPoints()[0] == b);
    CHECK(sim.massPoints()[1] == c);

    sim.removeSpring(second);
    delete second;
    CHECK(sim.springs().empty());
    CHECK(sim.dirSprings().empty());
    CHECK(sim.massPoints().empty());
}

TEST_CASE("a directional spring can be removed through a pointer to its base class")
{
    DirSpring3D* spring = new DirSpring3D(new MassPoint3D(1.0f, Vec3(0, 0, 0)), new MassPoint3D(1.0f, Vec3(1, 0, 0)));
    SpringSimulation3D sim;
    sim.addSpring(spring);

    Spring3D* base = spring;
    sim.removeSpring(base);
    CHECK(sim.springs().empty());
    CHECK(sim.dirSprings().empty());
    delete base;
}

TEST_CASE("a stretched spring pulls its points together with equal and opposite forces")
{
    TestSimulation t;
    DirSpring3D* spring = t.add(new MassPoint3D(1.0f, Vec3(0, 0, 0)), new MassPoint3D(1.0f, Vec3(0, 3, 0)), Vec3(1, 0, 0), 1.0f, 0.5f);
    t.sim.updateLength();

    CHECK((spring->massPoint1()->force() - Vec3(0, 1, 0)).norm() < 1e-6f); // 0.5 * (3 - 1)
    CHECK((spring->massPoint2()->force() - Vec3(0, -1, 0)).norm() < 1e-6f);
}

TEST_CASE("a spring at rest stays at rest")
{
    TestSimulation t;
    MassPoint3D* middle = new MassPoint3D(sMass, Vec3(sLength, 0, 0));
    t.add(new MassPoint3D(sMass, Vec3(0, 0, 0)), middle, Vec3(1, 0, 0));
    DirSpring3D* last = t.add(middle, new MassPoint3D(sMass, Vec3(2.0f * sLength, 0, 0)), Vec3(1, 0, 0));
    for (int i = 0; i < 1000; ++i) t.step();

    CHECK((last->massPoint2()->position() - Vec3(2.0f * sLength, 0, 0)).norm() < 1e-4f);
}

TEST_CASE("a stretched spring settles at its rest length")
{
    TestSimulation t;
    DirSpring3D* spring = t.add(new MassPoint3D(sMass, Vec3(0, 0, 0)), new MassPoint3D(sMass, Vec3(0, 2.0f * sLength, 0)), Vec3(1, 0, 0));
    for (int i = 0; i < 2000; ++i) t.step();

    CHECK(spring->length() == doctest::Approx(sLength).epsilon(0.01));
}

TEST_CASE("a bent pair of springs turns towards its rest direction")
{
    TestSimulation t;
    MassPoint3D* middle = new MassPoint3D(sMass, Vec3(sLength, 0, 0));
    t.add(new MassPoint3D(0.0f, Vec3(0, 0, 0)), middle, Vec3(1, 0, 0));
    DirSpring3D* spring = t.add(middle, new MassPoint3D(sMass, Vec3(sLength, sLength, 0)), Vec3(1, 0, 0));
    CHECK(spring->localDir().dot(spring->restDir()) < 0.01f);

    for (int i = 0; i < 2000; ++i) t.step();
    CHECK(spring->localDir().dot(spring->restDir()) > 0.99f);
}

TEST_CASE("mass points with zero mass do not move")
{
    TestSimulation t;
    t.sim.setGravity(Vec3(0, -0.01f, 0));
    DirSpring3D* spring = t.add(new MassPoint3D(0.0f, Vec3(1, 2, 3)), new MassPoint3D(sMass, Vec3(1.1f, 2, 3)), Vec3(1, 0, 0));
    for (int i = 0; i < 100; ++i) t.step();

    CHECK(spring->massPoint1()->position() == Vec3(1, 2, 3));
    CHECK(spring->massPoint1()->velocity() == Vec3::Zero());
    CHECK(spring->massPoint2()->position().y() < 2.0f);
}

TEST_CASE("an invalid force does not spoil the position")
{
    TestSimulation t;
    DirSpring3D* spring = t.add(new MassPoint3D(1.0f, Vec3(0, 0, 0)), new MassPoint3D(1.0f, Vec3(1, 0, 0)), Vec3(1, 0, 0));
    spring->massPoint2()->addForce(Vec3(std::numeric_limits<float>::quiet_NaN(), 0, 0));
    t.solve([] {});

    CHECK(spring->massPoint2()->position() == Vec3(1, 0, 0));
}

TEST_CASE("propulsion pushes a sideways moving spring along its own direction")
{
    TestSimulation t;
    DirSpring3D* spring = t.add(new MassPoint3D(1.0f, Vec3(0, 0, 0)), new MassPoint3D(1.0f, Vec3(1, 0, 0)), Vec3(1, 0, 0));
    spring->massPoint1()->setVelocity(Vec3(0, 1, 0));
    t.sim.setPropulsionScale(0.5f);
    t.sim.setViscosityScale(0.0f);
    t.sim.updatePropulsion();

    CHECK((spring->massPoint1()->force() - Vec3(-0.5f, 0, 0)).norm() < 1e-5f);
}

// The following two behaviours are unusual, but the original software has them
// and its creatures were tuned with them.

TEST_CASE("original behaviour: gravity is a force and does not depend on the mass")
{
    TestSimulation t;
    t.sim.setGravity(Vec3(0, -1, 0));
    DirSpring3D* spring = t.add(new MassPoint3D(1.0f, Vec3(0, 0, 0)), new MassPoint3D(5.0f, Vec3(1, 0, 0)), Vec3(1, 0, 0));
    t.sim.updateGravity();

    CHECK(spring->massPoint1()->force() == Vec3(0, -1, 0));
    CHECK(spring->massPoint2()->force() == Vec3(0, -1, 0));
}

TEST_CASE("original behaviour: propulsion does not depend on the spring length")
{
    Vec3 forces[2];
    const float lengths[2] = { 1.0f, 10.0f };

    for (int i = 0; i < 2; ++i)
    {
        TestSimulation t;
        DirSpring3D* spring = t.add(new MassPoint3D(1.0f, Vec3(0, 0, 0)), new MassPoint3D(1.0f, Vec3(lengths[i], 0, 0)), Vec3(1, 0, 0));
        spring->massPoint1()->setVelocity(Vec3(0, 1, 0));
        t.sim.updatePropulsion();
        forces[i] = spring->massPoint1()->force();
    }

    CHECK(forces[0].norm() > 0.0f);
    CHECK((forces[0] - forces[1]).norm() < 1e-6f);
}

// Recorded with the code as ported from the original software, before it was refactored.
// If this fails, the simulation behaves differently than before.
TEST_CASE("reference run: a creature moves as recorded")
{
    struct Record { int step; Vec3 tip; Vec3 branchTip; };
    const Record records[] =
    {
        { 20, Vec3(0.2155745f, 0.0747269f, -0.0323053f), Vec3(0.1147247f, 0.0041920f, 0.0473577f) },
        { 100, Vec3(0.1287427f, -0.0181190f, 0.0025036f), Vec3(0.0627670f, -0.0840315f, 0.0447830f) },
        { 200, Vec3(-0.0271768f, -0.2460796f, -0.0012064f), Vec3(-0.0431510f, -0.1649105f, 0.0559260f) },
        { 2000, Vec3(0.1390870f, -0.2955789f, 0.1822472f), Vec3(0.0464858f, -0.2097232f, 0.1429289f) },
    };

    ReferenceCreature creature;
    int step = 0;

    for (const Record& record : records)
    {
        for (; step < record.step; ++step) creature.step();

        CAPTURE(step);
        CHECK((creature.tip->position() - record.tip).norm() < 1e-4f);
        CHECK((creature.branchTip->position() - record.branchTip).norm() < 1e-4f);
    }
}

}
