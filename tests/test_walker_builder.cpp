/** \file test_walker_builder.cpp
*   A creature with six legs that walks on the ground.
*/

#include "doctest.h"
#include "dab_pl_evo_creature.h"
#include "dab_pl_evo_exception.h"
#include "dab_pl_evo_manager.h"
#include "dab_pl_evo_movement_fitness.h"
#include "dab_pl_evo_walker_builder.h"
#include "dab_pl_serialize_tools.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_mass_point.h"
#include "dab_pl_sim_neural_simulation.h"
#include "dab_pl_sim_spring_simulation.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <memory>

using namespace dab;
using namespace dab::pl;

namespace
{

using Vec3 = Vectorf<3>;

/// The global simulation as the app sets it up for this creature. The settings are reset after each test.
struct WalkerWorld
{
    explicit WalkerWorld(float pGroundHeight = 0.0f)
    {
        clear();
        springs.setMedium(Medium::Physical);
        springs.setDrag(0.05f);
        springs.setGravity(Vec3(0.0f, -0.001f, 0.0f));
        springs.ground().setActive(true);
        springs.ground().setHeight(pGroundHeight);
        WalkerBuilder::buildBody("creature0_", pGroundHeight);
    }

    ~WalkerWorld() { clear(); }

    void clear()
    {
        body.removeBodySegments();
        body.removeBoundaries();
        NeuralSimulation::get().removeNeurons();
    }

    void run(int pSteps) { for (int i = 0; i < pSteps; ++i) body.update(); }

    Vec3 center() const { return Creature("creature0_segment0").center(); }

    /// Movement within the time in which an evolution measures the fitness.
    Vec3 walk()
    {
        run(132);
        const Vec3 start = center();
        run(264);
        return center() - start;
    }

    BodySimulation& body = BodySimulation::get();
    SpringSimulation& springs = SpringSimulation::get();
};

} // namespace

TEST_SUITE("walker builder")
{

TEST_CASE("the body stands on six feet, and is symmetrical")
{
    WalkerWorld world(-0.3f);
    REQUIRE(world.body.bodySegments().size() == 9);
    const Creature creature("creature0_segment0");
    CHECK(!creature.isFlat());
    CHECK(creature.springs().size() == 4 + 6 * 2 + 2 * 2);
    for (const DirSpring* spring : creature.springs()) CHECK(spring->type() == SpringType::Angled);

    for (int leg = 1; leg <= 6; leg += 2)
    {
        const Vec3 foot1 = world.body.bodySegment("creature0_segment" + std::to_string(leg))->massPoint(2)->position();
        const Vec3 foot2 = world.body.bodySegment("creature0_segment" + std::to_string(leg + 1))->massPoint(2)->position();
        CHECK(foot1.y() == doctest::Approx(-0.3f));
        CHECK(foot1.z() > 0.02f);
        CHECK(foot2.isApprox(Vec3(foot1.x(), foot1.y(), -foot1.z()), 1e-4f));
    }

    const Vec3 start = world.center();
    world.run(300);
    CHECK((world.center() - start).norm() < 0.003f); // the joints give way a little
    const Vec3 rest = world.center();
    world.run(300);
    CHECK((world.center() - rest).norm() < 1e-4f);
}

TEST_CASE("it walks straight ahead, and the trunk stays calm")
{
    WalkerWorld world;
    WalkerBuilder::buildGait("creature0_");

    const BodySegment* trunk = world.body.bodySegment("creature0_segment0");
    world.run(132);
    const Vec3 start = world.center();
    float minHeight = 1.0f, maxHeight = 0.0f;
    for (int i = 0; i < 400; ++i)
    {
        world.run(1);
        for (int pI = 0; pI <= 4; ++pI)
        {
            minHeight = std::min(minHeight, trunk->massPoint(pI)->position().y());
            maxHeight = std::max(maxHeight, trunk->massPoint(pI)->position().y());
        }
    }
    const Vec3 movement = world.center() - start;
    INFO("movement " << movement.transpose() << ", height of the trunk " << minHeight << " to " << maxHeight);
    CHECK(movement.x() > 0.6f);
    CHECK(std::abs(movement.z()) < 0.2f * movement.x());
    CHECK(minHeight > 0.025f);
    CHECK(maxHeight < 0.045f);
}

TEST_CASE("it turns to the side on which the clocks are inhibited")
{
    WalkerWorld world;
    float expected = 0.0f;
    SUBCASE("right") { expected = 1.0f; }
    SUBCASE("left") { expected = -1.0f; }
    WalkerBuilder::buildGait("creature0_");
    const std::string side = expected > 0.0f ? "right" : "left";
    Neuron* inhibitor = new Neuron("creature0_inhibitor", 1.0f, 1.0f, 1.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0);
    for (const std::string& index : { "0", "1" }) inhibitor->connect(NeuralSimulation::get().neuron("creature0_" + side + "ClockNeuron" + index), -0.05f, 0);

    const BodySegment* trunk = world.body.bodySegment("creature0_segment0");
    const auto heading = [&] { return Vec3(trunk->massPoint(3)->position() - trunk->massPoint(1)->position()); };
    world.run(200);
    const Vec3 direction = heading();
    CHECK(direction.z() * expected > 0.71f * direction.norm()); // more than 45 degrees
}

TEST_CASE("the antennae feel walls, but not the floor")
{
    WalkerWorld world;
    world.springs.ground().setActive(false);
    WalkerBuilder::buildGait("creature0_");
    Boundary* box = world.body.addBoundary(WalkerBuilder::box("box", 0.0f, 2.0f));
    world.body.addBoundaryAssignment("box");
    const MassPoint* tips[2];
    const Neuron* neurons[2];
    for (int i = 0; i < 2; ++i)
    {
        const std::string name = "creature0_antenna" + std::to_string(i + 1);
        tips[i] = world.body.bodySegment(name)->massPoint(2);
        neurons[i] = NeuralSimulation::get().neuron(name + "_touchNeuron");
        REQUIRE(neurons[i] != nullptr);
    }
    CHECK(tips[0]->position().isApprox(Vec3(tips[1]->position().x(), tips[1]->position().y(), -tips[1]->position().z()), 1e-4f));

    SUBCASE("at the front")
    {
        bool touched = false;
        for (int i = 0; i < 1000 && !touched; ++i)
        {
            world.run(1);
            float front = -1.0f;
            for (const MassPoint* point : world.springs.massPoints()) front = std::max(front, point->position().x());
            for (const MassPoint* tip : tips)
            {
                CHECK(tip->position().y() > 0.02f);
                CHECK(tip->position().y() < 0.08f);
                touched = touched || tip->touch() > 0.0f;
            }
            CHECK(touched == (front > 0.9999f)); // nothing else gets there first
        }
        CHECK(touched);
        world.run(200);
        CHECK(neurons[0]->activity() + neurons[1]->activity() > 0.0f);
    }
    SUBCASE("at one side")
    {
        for (const int sideIndex : { 0, 1 })
        {
            const float wall = std::abs(tips[0]->position().z()) - 0.001f;
            box->setDepth(sideIndex == 1 ? -wall : -1.0f, sideIndex == 0 ? wall : 1.0f);
            Creature("creature0_segment0").reset(0.0f);
            world.run(2);
            CHECK(tips[sideIndex]->touch() > 0.0f);
            CHECK(neurons[sideIndex]->activity() > 0.0f);
            CHECK(tips[1 - sideIndex]->touch() == 0.0f);
            CHECK(neurons[1 - sideIndex]->activity() == 0.0f);
            box->setDepth(-1.0f, 1.0f);
            world.run(3);
        }
    }
}

TEST_CASE("the ground moves it, not the medium or the joints")
{
    WalkerWorld world;
    WalkerBuilder::buildGait("creature0_");
    SUBCASE("without friction") { world.springs.ground().setFriction(0.0f); }
    SUBCASE("without gravity and ground")
    {
        world.springs.setGravity(Vec3::Zero());
        world.springs.ground().setActive(false);
    }
    const Vec3 movement = world.walk();
    CHECK(Vec3(movement.x(), 0.0f, movement.z()).norm() < 0.1f); // it swims a little
}

TEST_CASE("without a medium and a ground, its center of mass stays where it is")
{
    WalkerWorld world;
    WalkerBuilder::buildGait("creature0_");
    world.springs.setDrag(0.0f);
    world.springs.setGravity(Vec3::Zero());
    world.springs.ground().setActive(false);
    const auto centerOfMass = [&]
    {
        Vec3 sum = Vec3::Zero();
        float mass = 0.0f;
        for (const MassPoint* point : world.springs.massPoints())
        {
            sum += point->position() * point->mass();
            mass += point->mass();
        }
        return Vec3(sum / mass);
    };
    const Vec3 start = centerOfMass();
    world.walk();
    CHECK((centerOfMass() - start).norm() < 0.001f);
}

TEST_CASE("in a box, it walks in the same way until it reaches a wall")
{
    WalkerWorld world;
    WalkerBuilder::buildGait("creature0_");
    const Vec3 movement = world.walk();
    world.clear();

    world.springs.ground().setActive(false);
    WalkerBuilder::buildBody("creature0_", 0.0f);
    WalkerBuilder::buildGait("creature0_");
    Boundary* box = world.body.addBoundary(WalkerBuilder::box("box", 0.0f, 2.0f));
    world.body.addBoundaryAssignment("box");
    CHECK((world.walk() - movement).norm() < 0.1f * movement.norm());

    world.run(600);
    float front = -1.0f;
    for (const MassPoint* point : world.springs.massPoints())
    {
        CHECK(box->collisionPoint(point->position()).isApprox(point->position(), 1e-4f));
        front = std::max(front, point->position().x());
    }
    CHECK(front == doctest::Approx(1.0f).epsilon(0.05));
}

TEST_CASE("a saved creature walks in the same way")
{
    WalkerWorld world;
    WalkerBuilder::buildGait("creature0_");
    const std::string text = SerializeTools::get().serializeCreature("creature0_segment0");
    const Vec3 movement = world.walk();
    world.clear();
    SerializeTools::get().deserializeCreature(text);
    CHECK((world.walk() - movement).norm() < 0.1f * movement.norm());
}

TEST_CASE("the example file contains everything that is needed")
{
    WalkerWorld world;
    world.clear();
    world.springs.setMedium(Medium::Original);
    world.springs.setGravity(Vec3::Zero());
    world.springs.ground() = Ground();

    std::string file = "bin/data/simulations/walker.json"; // the tests can run in different folders
    for (int i = 0; i < 6 && !std::ifstream(file); ++i) file = "../" + file;
    SerializeTools::get().restoreSimulation(file);
    CHECK(world.body.sensorNeurons().size() == 8);
    REQUIRE(world.body.boundary("box") != nullptr);
    CHECK(world.body.boundary("box")->rubs());
    CHECK(!world.springs.ground().active());

    // the same box and the same gait as from the builder
    const Boundary box = WalkerBuilder::box("box", 0.0f);
    CHECK(world.body.boundary("box")->minDepth() == doctest::Approx(box.minDepth()));
    CHECK(world.body.boundary("box")->maxDepth() == doctest::Approx(box.maxDepth()));
    CHECK(world.walk().x() > 0.2f); // the wall is near
    world.body.removeSkeletons();
}

TEST_CASE("an evolution starts with the gait")
{
    WalkerWorld world;
    WalkerBuilder::buildGait("creature0_");

    EvolutionManager& evolution = EvolutionManager::get();
    const EvolutionSettings settings = evolution.settings();
    evolution.setFolder("");
    evolution.fitness().clear();
    evolution.fitness().add(std::make_unique<DistanceFitness>());
    evolution.settings().mPopulationSize = 4;
    evolution.settings().mOffsetSteps = 20;
    evolution.settings().mDurationSteps = 80; // 4 steps of each leg
    evolution.setSeed(1);
    evolution.start("creature0_segment0", Population::Start::Variations);
    while (evolution.active() && evolution.generation() < 1)
    {
        world.run(1);
        evolution.update();
    }
    CHECK(evolution.error() == "");
    REQUIRE(evolution.results().size() == 1);
    CHECK(evolution.results()[0].mBestFitness > 0.1f);
    evolution.stop();
    evolution.fitness().clear();
    evolution.settings() = settings;
}

TEST_CASE("ground contact as a factor rewards walking, but not hopping")
{
    WalkerWorld world;
    WalkerBuilder::buildGait("creature0_");
    const Creature creature("creature0_segment0");

    // the gait always stands on some legs, so the whole distance counts
    Fitness walking;
    walking.add(std::make_unique<DistanceFitness>());
    walking.multiply(std::make_unique<GroundContactFitness>(), 4.0f);
    GroundContactFitness contact;
    CHECK_NOTHROW(walking.check());
    world.run(132);
    const Vec3 start = world.center();
    walking.start(creature);
    contact.start(creature);
    for (int i = 0; i < 264; ++i)
    {
        world.run(1);
        walking.update(creature);
        contact.update(creature);
    }
    const Vec3 movement = world.center() - start;
    CHECK(contact.value() > 0.98f);
    CHECK(walking.value() > 0.4f);
    CHECK(walking.value() == doctest::Approx(movement.norm() * std::pow(contact.value(), 4.0f)));

    // the same distance counts less if it is in the air for half of the time
    const auto hop = [&](float pStrictness)
    {
        Fitness hopping;
        hopping.add(std::make_unique<DistanceFitness>());
        hopping.multiply(std::make_unique<GroundContactFitness>(), pStrictness);
        for (int run = 0; run < 2; ++run) // it can be used again
        {
            hopping.start(creature);
            for (int i = 0; i < 10; ++i)
            {
                for (MassPoint* point : creature.massPoints())
                {
                    point->setPosition(point->position() + Vec3(0.03f, 0.0f, 0.04f));
                    point->clearTouch();
                }
                if (i % 2 == 0)
                {
                    creature.massPoints().back()->setTouching();
                    creature.massPoints().back()->finishTouchStep(1);
                }
                hopping.update(creature);
            }
        }
        return hopping.value();
    };
    CHECK(hop(0.0f) == doctest::Approx(0.5f));
    CHECK(hop(4.0f) == doctest::Approx(0.5f / 16.0f));

    world.springs.ground().setActive(false);
    CHECK_THROWS_AS(walking.check(), EvolutionException);
    world.body.addBoundary(WalkerBuilder::box("box", 0.0f, 2.0f));
    CHECK_NOTHROW(walking.check());
}

TEST_CASE("forward, new area and path at a wall")
{
    WalkerWorld world;
    world.springs.ground().setActive(false);
    WalkerBuilder::buildGait("creature0_");
    world.body.addBoundary(WalkerBuilder::box("box", 0.0f, 2.0f));
    world.body.addBoundaryAssignment("box");
    const Creature creature("creature0_segment0");
    ForwardFitness forward;
    NewAreaFitness area;
    PathFitness path(66), everything;
    const std::vector<FitnessFunction*> functions = { &forward, &area, &path, &everything };
    const auto measure = [&]
    {
        for (FitnessFunction* function : functions) function->start(creature);
        for (int i = 0; i < 300; ++i) // not a multiple of the interval
        {
            world.run(1);
            for (FitnessFunction* function : functions) function->update(creature);
        }
    };

    world.run(132);
    const Vec3 start = world.center();
    measure();
    const float distance = (world.center() - start).norm();
    CHECK(distance > 0.4f);
    CHECK(forward.value() / distance == doctest::Approx(1.0f).epsilon(0.03));
    CHECK(path.value() / distance == doctest::Approx(1.0f).epsilon(0.03));
    CHECK(std::abs(area.value() - distance) < 0.2f); // the size of a field

    world.run(600);
    REQUIRE(world.center().x() > 0.8f);
    measure();
    CHECK(std::abs(forward.value()) < 0.1f * distance);
    CHECK(path.value() < 0.1f * distance);
    CHECK(area.value() <= 0.21f); // it can stand at the border of a field
    CHECK(everything.value() > 0.1f * distance); // it still moves its legs
}

TEST_CASE("in the default box, the gait gets to a wall in all directions")
{
    WalkerWorld world;
    world.springs.ground().setActive(false);
    WalkerBuilder::buildGait("creature0_");
    world.body.addBoundary(WalkerBuilder::box("box", 0.0f));
    world.body.addBoundaryAssignment("box");
    const Creature creature("creature0_segment0");

    for (float angle : { 0.0f, 0.8f, 2.0f, 4.0f })
    {
        CAPTURE(angle);
        creature.reset(angle, Vec3::UnitY());
        int steps = 0;
        bool wall = false;
        for (; steps < 500 && !wall; ++steps)
        {
            world.run(1);
            for (const MassPoint* point : creature.massPoints()) wall = wall || std::max(std::abs(point->position().x()), std::abs(point->position().z())) > 0.5995f;
        }
        CHECK(wall);
        CHECK(steps > 66); // it doesn't start at the wall
    }
}

TEST_CASE("it walks in the same way in all directions")
{
    WalkerWorld world;
    WalkerBuilder::buildGait("creature0_");
    const Creature creature("creature0_segment0");
    const std::string text = SerializeTools::get().serializeCreature("creature0_segment0");
    const float distance = world.walk().norm();
    for (const float angle : { 1.57079633f, 2.5f })
    {
        CAPTURE(angle);
        world.clear();
        SerializeTools::get().deserializeCreature(text);
        creature.reset(angle, Vec3::UnitY());
        const Vec3 movement = world.walk();
        const Vec3 forward(std::cos(angle), 0.0f, -std::sin(angle));
        CHECK(movement.dot(forward) > 0.9f * distance);
    }
}

TEST_CASE("the gait needs the right body")
{
    WalkerWorld world;
    CHECK_THROWS_AS(WalkerBuilder::buildGait("other_"), EvolutionException);
    world.body.bodySegment("creature0_segment3")->setSpringType(0, SpringType::Directed);
    CHECK_THROWS_AS(WalkerBuilder::buildGait("creature0_"), EvolutionException);
    CHECK(NeuralSimulation::get().neurons().empty());
}

} // TEST_SUITE
