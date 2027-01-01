/** \file test_angled_creature.cpp
*   Creatures whose body is made of angled springs.
*/

#include "doctest.h"
#include "dab_pl_evo_creature.h"
#include "dab_pl_evo_manager.h"
#include "dab_pl_evo_movement_fitness.h"
#include "dab_pl_evo_network_builder.h"
#include "dab_pl_serialize_exception.h"
#include "dab_pl_serialize_tools.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_dir_motor.h"
#include "dab_pl_sim_neural_simulation.h"
#include "dab_pl_sim_spring_simulation.h"

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

using namespace dab::pl;

namespace
{

typedef Vectorf<3> Vec3;

/// A trunk with four springs, and two legs with two springs.
struct AngledWorld
{
    explicit AngledWorld(SpringType pType = SpringType::Angled)
    : body(BodySimulation::get())
    , springs(SpringSimulation::get())
    {
        clear();
        body.setSpringSimStepCount(10); // makes the tests faster
        BodySegment::configureSpringType(pType);
        trunk = new BodySegment("creature0_trunk", Vec3::Zero(), Vec3(0.03f, 0, 0), 1.0f, 1.0f);
        for (int i = 0; i < 3; ++i) trunk->extend(Vec3(0.03f, 0, 0));
        for (float side : { 1.0f, -1.0f })
        {
            BodySegment* leg = new BodySegment(side > 0.0f ? "creature0_left" : "creature0_right", trunk, 2, Vec3(0, side * 0.03f, 0), 1.0f, 1.0f);
            leg->extend(Vec3(0.03f, 0, 0));
        }
    }

    ~AngledWorld()
    {
        clear();
        CHECK(springs.springs().empty());
        CHECK(springs.angleSprings().empty());
        CHECK(springs.massPoints().empty());
    }

    void clear()
    {
        body.removeBodySegments();
        for (Neuron* neuron : NeuralSimulation::get().neurons("")) delete neuron;
    }

    BodySimulation& body;
    SpringSimulation& springs;
    BodySegment* trunk;
};

} // namespace

TEST_SUITE("Creatures with angled springs")
{

TEST_CASE("segments create angled springs, and keep the type")
{
    AngledWorld world;
    CHECK(world.springs.angleSprings().size() == 8);
    CHECK_MESSAGE(world.springs.dirSprings().empty(), "the forces of both types must not be added up");

    BodySegment* tail = world.trunk->fracture(2, "creature0_tail");
    tail->extend(Vec3(0.03f, 0, 0));
    CHECK(tail->springs().back()->type() == SpringType::Angled);
    world.trunk->join(tail);
    CHECK(world.springs.angleSprings().size() == 9);
    CHECK(world.springs.dirSprings().empty());

    // both types in one segment
    world.trunk->setSpringType(SpringType::Directed);
    world.trunk->extend(Vec3(0.03f, 0, 0));
    CHECK(world.springs.dirSprings().size() == 1);
    world.trunk->shorten();
    world.trunk->shorten();
    CHECK(world.springs.dirSprings().empty());
    CHECK(world.springs.angleSprings().size() == 8);
}

TEST_CASE("existing springs can change their type")
{
    // the legs of this trunk leave its plane, so the frames of both types are not the same
    BodySimulation& body = BodySimulation::get();
    SpringSimulation& springs = SpringSimulation::get();
    body.removeBodySegments();
    BodySegment* trunk = new BodySegment("trunk", Vec3(0, 0, 0), Vec3(-0.1f, 0.05f, 0.0f), 1.0f, 1.0f);
    trunk->extend(Vec3(0.1f, 0.0f, 0.03f));
    trunk->extend(Vec3(0.1f, 0.02f, 0.0f));
    BodySegment* leg = new BodySegment("leg", trunk, 2, Vec3(0.0f, 0.1f, 0.05f), 1.0f, 1.0f);
    leg->extend(Vec3(0.1f, 0.0f, -0.05f));
    trunk->setSpringLengthStiffness(1, 0.77f);
    springs.update();

    const std::vector<BodySegment*> segments = { trunk, leg };
    std::vector<Vec3> directions;
    for (const BodySegment* segment : segments)
    {
        for (const DirSpring* spring : segment->springs()) directions.push_back(spring->worldRestDir());
    }
    const std::vector<MassPoint*> points = springs.massPoints();
    const auto check = [&](const std::vector<SpringType>& pTypes)
    {
        springs.update();
        CHECK(springs.massPoints() == points);
        size_t index = 0;
        for (const BodySegment* segment : segments)
        {
            for (const DirSpring* spring : segment->springs())
            {
                CHECK(springs.springs()[index] == spring); // the order stays the same
                CHECK(spring->type() == pTypes[index]);
                CHECK((spring->worldRestDir() - directions[index]).norm() < 1e-5f);
                if (const AngleSpring* angled = dynamic_cast<const AngleSpring*>(spring)) CHECK(std::abs(angled->relTwist()) < 1e-3f);
                ++index;
            }
        }
        CHECK(trunk->spring(1)->stiffness() == 0.77f);
        CHECK(springs.angleSprings().size() + springs.dirSprings().size() == 5);
    };
    const SpringType D = SpringType::Directed;
    const SpringType A = SpringType::Angled;
    trunk->setSpringType(-1, A);
    check({ A, A, A, D, D });
    leg->setSpringType(-1, A);
    check({ A, A, A, A, A });
    trunk->setSpringType(1, D); // the springs after it are angled
    check({ A, D, A, A, A });
    trunk->setSpringType(9, D);
    trunk->setSpringType(1, D);
    check({ A, D, A, A, A });
    trunk->setSpringType(-1, D);
    leg->setSpringType(-1, D);
    check({ D, D, D, D, D });
    CHECK(trunk->springType() == D);

    body.removeBodySegments();
    CHECK(springs.massPoints().empty());
    CHECK(springs.angleSprings().empty());
}

TEST_CASE("rest direction and rest angles are the same")
{
    AngledWorld world;
    AngleSpring* spring = dynamic_cast<AngleSpring*>(world.trunk->spring(1));
    REQUIRE(spring != nullptr);

    spring->setRestDir(Vec3(1, 1, std::sqrt(2.0f)));
    CHECK(spring->restAngle1() == doctest::Approx(0.785398f));
    CHECK(spring->restAngle2() == doctest::Approx(0.785398f));
    spring->setRestAngle2(0.0f);
    CHECK((spring->restDir() - Vec3(1, 1, 0).normalized()).norm() < 1e-6f);
    spring->setDirStiffness(0.7f);
    CHECK(spring->angleStiffness() == 0.7f);
}

TEST_CASE("motors bend the joints to their target")
{
    AngledWorld world;
    new Neuron("neuron", 1.0f, 0, 1, 0, 0, 2, 0, 0);
    DirMotor* motor = new DirMotor("motor", "neuron", "creature0_trunk", 2);
    motor->setMinDirection(Vec3(0.5f, 0, 0));
    motor->setMaxDirection(Vec3(1, 1, 0));
    for (int i = 0; i < 500; ++i) world.body.update();

    const AngleSpring* spring = dynamic_cast<const AngleSpring*>(world.trunk->spring(2));
    CHECK(spring->angle1() == doctest::Approx(0.785398f).epsilon(0.02));
    CHECK(std::abs(dynamic_cast<const AngleSpring*>(world.trunk->spring(3))->angle1()) < 0.02f);
}

TEST_CASE("bending can't push or turn a creature as a whole")
{
    AngledWorld world;
    const auto clearForces = [&] { for (MassPoint* point : world.springs.massPoints()) point->setForce(Vec3::Zero()); };

    bool flat = true;
    SUBCASE("flat creature") {}
    SUBCASE("single joint in three dimensions")
    {
        flat = false;
        world.clear();
        world.trunk = new BodySegment("creature0_trunk", Vec3::Zero(), Vec3(0.03f, 0, 0), 1.0f, 1.0f);
        world.trunk->extend(Vec3(0.03f, 0, 0));
    }

    float maxForce = 0.0f, maxTotalForce = 0.0f, maxTotalTorque = 0.0f;
    for (int i = 0; i < 300; ++i)
    {
        for (unsigned int sI = 1; sI < world.trunk->springs().size(); ++sI) world.trunk->spring(sI)->setRestDir(Vec3(1.0f, std::sin(0.3f * i + sI), flat ? 0.0f : 0.7f * std::cos(0.2f * i)));
        world.body.update();

        clearForces();
        world.springs.updateAngle();
        Vec3 force = Vec3::Zero(), torque = Vec3::Zero();
        for (const MassPoint* point : world.springs.massPoints())
        {
            maxForce = std::max(maxForce, point->force().norm());
            force += point->force();
            torque += point->position().cross(point->force());
        }
        clearForces();

        if (!flat)
        {
            // the rest makes the springs roll, see test_spring_twist.cpp
            const Vec3 bendingAxis = world.trunk->spring(0)->direction().cross(world.trunk->spring(1)->direction());
            if (bendingAxis.norm() < 0.1f) continue;
            torque = bendingAxis.normalized() * bendingAxis.normalized().dot(torque);
        }
        maxTotalForce = std::max(maxTotalForce, force.norm());
        maxTotalTorque = std::max(maxTotalTorque, torque.norm());
    }

    CHECK(maxForce > 1e-4f);
    CHECK(maxTotalForce < 1e-5f * maxForce);
    CHECK(maxTotalTorque < 1e-6f * maxForce); // the creature is about 0.1 long
}

TEST_CASE("files contain the type, and the creature moves on in the same way")
{
    AngledWorld world;
    world.trunk->setSpringType(SpringType::Directed);
    world.trunk->extend(Vec3(0.03f, 0, 0)); // mixed
    world.trunk->setDir(1, Vec3(1.0f, 0.5f, 0.3f));
    for (int i = 0; i < 5; ++i) world.body.update();

    SerializeTools& tools = SerializeTools::get();
    const std::string before = tools.serializeSimulation();
    for (int i = 0; i < 10; ++i) world.body.update();
    const std::string after = tools.serializeSimulation();

    world.clear();
    BodySegment::configureSpringType(SpringType::Directed);
    tools.deserializeSimulation(before);
    world.trunk = world.body.bodySegment("creature0_trunk");
    CHECK(world.springs.angleSprings().size() == 8);
    CHECK(world.springs.dirSprings().size() == 1);
    CHECK(world.trunk->springType() == SpringType::Directed);
    CHECK(world.body.bodySegment("creature0_left")->springType() == SpringType::Angled);
    for (int i = 0; i < 10; ++i) world.body.update();

    const SimulationData expected = SerializeFormat::readSimulation(after);
    const SimulationData result = SerializeFormat::readSimulation(tools.serializeSimulation());
    REQUIRE(result.mCreatures.mMassPoints.size() == expected.mCreatures.mMassPoints.size());
    for (size_t pI = 0; pI < expected.mCreatures.mMassPoints.size(); ++pI) CHECK((result.mCreatures.mMassPoints[pI].mPosition - expected.mCreatures.mMassPoints[pI].mPosition).norm() < 1e-5f);

    std::string wrong = before;
    wrong.replace(wrong.find("\"Angled\""), 8, "\"Strange\"");
    CHECK_THROWS_AS(SerializeFormat::readSimulation(wrong), SerializeException);
}

TEST_CASE("files with directed springs only don't contain the type")
{
    AngledWorld world(SpringType::Directed);
    CHECK(SerializeTools::get().serializeCreature("creature0_trunk").find("Angled") == std::string::npos);
    CHECK(SerializeTools::get().serializeCreature("creature0_trunk").find("SpringType") == std::string::npos);
}

TEST_CASE("creatures with angled springs learn to move")
{
#ifdef NDEBUG
    const size_t generationCount = 12;
    const float improvement = 1.3f;
#else
    const size_t generationCount = 2;
    const float improvement = 1.0f;
#endif
    AngledWorld world;
    EvolutionManager::destroy();
    EvolutionManager& evolution = EvolutionManager::get();
    evolution.settings().mPopulationSize = 6;
    evolution.settings().mOffsetSteps = 5;
    evolution.settings().mDurationSteps = 40;
    evolution.setSeed(1);
    evolution.fitness().add(std::unique_ptr<FitnessFunction>(new DistanceFitness()));
    NetworkBuilder::build(Creature("creature0_trunk"));
    evolution.start("creature0_trunk");
    for (int i = 0; i < 100000 && evolution.active() && evolution.results().size() < generationCount; ++i)
    {
        world.body.update();
        evolution.update();
    }

    REQUIRE(evolution.results().size() == generationCount);
    CHECK(evolution.results().front().mBestFitness > 0.0f);
    CHECK(evolution.results().back().mBestFitness >= evolution.results().front().mBestFitness * improvement);
    evolution.stop();
    CHECK(world.springs.angleSprings().size() == 8);
    EvolutionManager::destroy();
}

} // TEST_SUITE
