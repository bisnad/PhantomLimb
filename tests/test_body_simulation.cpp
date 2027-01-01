/** \file test_body_simulation.cpp
*/

#include "doctest.h"
#include "spring_test_tools.h"
#include "dab_pl_sim_body_node.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_dir_motor.h"
#include "dab_pl_sim_dir_sensor.h"
#include "dab_pl_sim_length_motor.h"
#include "dab_pl_sim_length_sensor.h"
#include "dab_pl_sim_neural_simulation.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <string>
#include <vector>

using namespace dab::pl;
using spring_test::Vec3;

namespace
{

/// A complete creature: a body that is bent to both sides by a pacemaker neuron, and a branch that reacts to it.
struct Creature
{
    Creature()
    : body(BodySimulation::get())
    , springs(SpringSimulation::get())
    {
        springs.setSpace(SimulationSpace::Spatial);
        springs.setGravity(Vec3::Zero());
        springs.setDamping(0.1f);
        springs.setViscosityScale(0.02f);
        springs.setPropulsionScale(0.02f);
        body.setSpringSimStepCount(50);
        body.setSpringSimStepSize(0.05f);
        body.setSolver(LeapFrogSolver::get());

        trunk = new BodySegment("creature0_segment0", Vec3::Zero());
        for (int i = 0; i < 6; ++i) trunk->extend(Vec3(0.05f, 0, 0));
        branch = new BodySegment("creature0_segment1", trunk, 3, Vec3(0, 0.05f, 0), 0.0f, 0.0f);
        branch->extend(Vec3(0.05f, 0, 0));

        // rises by 0.05 in each frame, and drops by 1 when it reaches 1
        pacemaker = new Neuron("creature0_pacemaker", 0.0f, 0.0f, 1.0f, 0.05f, 0.0f, 1.0f, 1.0f, 0);
        output = new Neuron("creature0_output", 0.0f, 0.0f, 1.0f, 0.0f, 0.05f, 10.0f, 0.0f, 0);
        pacemaker->connect(output, 1.0f, 2);

        for (unsigned int i = 1; i < 6; ++i)
        {
            DirMotor* motor = new DirMotor("creature0_motor" + std::to_string(i), i % 2 ? "creature0_pacemaker" : "creature0_output", "creature0_segment0", i);
            motor->setMinDirection(Vec3(0, -0.5f, 0));
            motor->setMaxDirection(Vec3(0, 0.5f, 0));
        }

        // senses a spring that is also moved by a motor, and bends the branch
        new Neuron("creature0_sense", 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 10.0f, 0.0f, 0);
        DirSensor* sensor = new DirSensor("creature0_dirSensor", "creature0_sense", "creature0_segment0", 2);
        sensor->setMinDirection(Vec3(0, -0.5f, 0));
        sensor->setMaxDirection(Vec3(0, 0.5f, 0));
        DirMotor* motor = new DirMotor("creature0_branchMotor", "creature0_sense", "creature0_segment1", 1);
        motor->setMaxDirection(Vec3(0, 1, 0));
    }

    ~Creature()
    {
        body.setSolver(LeapFrogSolver::get());
        body.removeBodySegments();
        NeuralSimulation::get().removeNeurons();
        springs.setSpace(SimulationSpace::Spatial);

        CHECK(body.motorNeurons().empty());
        CHECK(springs.massPoints().empty());
    }

    std::vector<Vec3> positions() const
    {
        std::vector<Vec3> result;
        for (const MassPoint* point : springs.massPoints()) result.push_back(point->position());
        return result;
    }

    BodySimulation& body;
    SpringSimulation& springs;
    BodySegment* trunk;
    BodySegment* branch;
    Neuron* pacemaker;
    Neuron* output;
};

/// The positions of a new creature after some frames.
std::vector<Vec3>
run(int pFrameCount, const std::function<void(Creature&)>& pUpdate)
{
    Creature creature;
    for (int i = 0; i < pFrameCount; ++i) pUpdate(creature);

    return creature.positions();
}

float
largestDistance(const std::vector<Vec3>& pPositions1, const std::vector<Vec3>& pPositions2)
{
    REQUIRE(pPositions1.size() == pPositions2.size());
    float result = 0.0f;
    for (size_t i = 0; i < pPositions1.size(); ++i) result = std::max(result, (pPositions1[i] - pPositions2[i]).norm());

    return result;
}

} // namespace

TEST_SUITE("BodySimulation")
{

TEST_CASE("the default steps are those of the original software")
{
    const BodySimulation simulation;
    CHECK(simulation.springStepSize() == 0.05f);
    CHECK(simulation.springStepCount() == 50);
    CHECK(&simulation.solver() == &LeapFrogSolver::get());
}

TEST_CASE("original behaviour: update() does everything in the original order")
{
    const std::vector<Vec3> result = run(40, [](Creature& pCreature) { pCreature.body.update(); });

    const std::vector<Vec3> expected = run(40, [](Creature& pCreature)
    {
        LeapFrogSolver solver;
        solver.setTimeStep(0.05f);

        for (int i = 0; i < 50; ++i)
        {
            pCreature.springs.solve(solver, [&]
            {
                pCreature.springs.updateGravity();
                pCreature.springs.updateDamping();
                pCreature.springs.updatePropulsion();
                pCreature.springs.updateLength();
            });
            pCreature.springs.solve(solver, [&] { pCreature.springs.updateDir(); });
        }
        NeuralSimulation::get().update();
        for (SensorNeuron* sensor : pCreature.body.sensorNeurons()) sensor->update();
        for (MotorNeuron* motor : pCreature.body.motorNeurons()) motor->update();
    });

    CHECK(largestDistance(result, expected) == 0.0f);
}

TEST_CASE("a creature moves by itself")
{
    Creature creature;
    const std::vector<Vec3> start = creature.positions();
    float lowest = 0.0f;
    float highest = 0.0f;

    for (int i = 0; i < 100; ++i)
    {
        creature.body.update();
        const float side = creature.trunk->spring(1)->localDir().y();
        lowest = std::min(lowest, side);
        highest = std::max(highest, side);
    }

    // it bends to both sides, and does not fall apart
    CHECK(lowest < -0.1f);
    CHECK(highest > 0.1f);
    CHECK(largestDistance(start, creature.positions()) > 0.01f);
    for (const Spring* spring : creature.springs.springs())
    {
        CHECK(std::isfinite(spring->length()));
        CHECK(spring->length() == doctest::Approx(0.05f).epsilon(0.3));
    }
    CHECK(creature.branch->massPoint(0) == creature.trunk->massPoint(3));
}

TEST_CASE("a creature can live in two dimensions")
{
    Creature creature;
    creature.springs.setSpace(SimulationSpace::Planar);
    creature.springs.setGravity(Vec3(0, 0, 0.01f));
    for (int i = 0; i < 30; ++i) creature.body.update();

    for (const Vec3& position : creature.positions()) CHECK(position.z() == 0.0f);
    CHECK(std::abs(creature.trunk->spring(1)->localDir().y()) > 0.01f);
}

TEST_CASE("number and size of the spring steps can be changed")
{
    Creature creature;
    creature.body.removeMotorNeurons();
    creature.springs.setGravity(Vec3(0, -0.001f, 0));
    creature.springs.setDamping(0.0f);

    SUBCASE("without spring steps, only the neurons are updated")
    {
        const std::vector<Vec3> start = creature.positions();
        creature.body.setSpringSimStepCount(0);
        creature.body.update();
        CHECK(largestDistance(start, creature.positions()) == 0.0f);
        CHECK(creature.pacemaker->activity() == doctest::Approx(0.05f));
    }
    SUBCASE("the speed shows how much time has passed")
    {
        creature.body.setSpringSimStepCount(4);
        creature.body.setSpringSimStepSize(0.02f);
        creature.body.update();
        // all points fall together. Gravity only acts in the first of the two parts of each step.
        CHECK(creature.trunk->massPoint(0)->velocity().y() == doctest::Approx(-0.001f / 0.1f * 4 * 0.02f));
    }
}

TEST_CASE("other solvers can be used")
{
    const auto update = [](Creature& pCreature) { pCreature.body.update(); };
    const std::vector<Vec3> leapFrog = run(20, update);

    for (Solver* solver : { static_cast<Solver*>(&EulerSolver::get()), static_cast<Solver*>(&RungeKuttaSolver::get()) })
    {
        const std::vector<Vec3> other = run(20, [&](Creature& pCreature)
        {
            pCreature.body.setSolver(*solver);
            pCreature.body.update();
            CHECK(&pCreature.body.solver() == solver);
        });
        const float distance = largestDistance(leapFrog, other);
        CHECK(distance > 0.0f);
        CHECK(distance < 0.02f);
    }
}

TEST_CASE("the neurons see the springs at the end of the same frame, and motors react to sensors one frame later")
{
    Creature creature;
    creature.body.setSpringSimStepCount(1);
    Neuron* neuron = new Neuron("creature0_neuron", 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 10.0f, 0.0f, 0);
    LengthSensor* sensor = new LengthSensor("creature0_sensor", "creature0_neuron", "creature0_segment0", 0);
    sensor->setMaxLength(0.1f);
    LengthMotor* motor = new LengthMotor("creature0_lengthMotor", "creature0_neuron", "creature0_segment1", 1);
    motor->setMinLength(0.05f);
    motor->setMaxLength(0.1f);

    creature.trunk->spring(0)->setRestLength(5.0f); // compressed: full activity
    creature.body.update();
    CHECK(creature.branch->spring(1)->restLength() == 0.05f);
    creature.body.update();
    CHECK(neuron->activity() == 1.0f);
    CHECK(creature.branch->spring(1)->restLength() == 0.1f);
}

}
