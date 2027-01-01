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
    REQUIRE(world.body.bodySegments().size() == 7);
    const Creature creature("creature0_segment0");
    CHECK(!creature.isFlat());
    CHECK(creature.springs().size() == 4 + 6 * 2);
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
    CHECK(Vec3(movement.x(), 0.0f, movement.z()).norm() < 0.05f);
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
    Boundary* box = world.body.addBoundary(WalkerBuilder::box("box", 0.0f));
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
    CHECK(world.body.sensorNeurons().size() == 6);
    REQUIRE(world.body.boundary("box") != nullptr);
    CHECK(world.body.boundary("box")->rubs());
    CHECK(!world.springs.ground().active());
    CHECK(world.walk().x() > 0.4f);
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

TEST_CASE("the walking fitness rewards walking, but not hopping")
{
    WalkerWorld world;
    WalkerBuilder::buildGait("creature0_");
    const Creature creature("creature0_segment0");

    // the gait always stands on some legs, so the whole distance counts
    WalkingFitness walking;
    CHECK_NOTHROW(walking.check());
    world.run(132);
    const Vec3 start = world.center();
    walking.start(creature);
    for (int i = 0; i < 264; ++i)
    {
        world.run(1);
        walking.update(creature);
    }
    const Vec3 movement = world.center() - start;
    CHECK(walking.groundContact() > 0.98f);
    CHECK(walking.value() > 0.4f);
    CHECK(walking.value() == doctest::Approx(std::hypot(movement.x(), movement.z()) * std::pow(walking.groundContact(), 4.0f)));

    // the same distance counts less if it is in the air for half of the time, and rising doesn't count
    const auto hop = [&](float pStrictness)
    {
        WalkingFitness hopping(pStrictness);
        for (int run = 0; run < 2; ++run) // it can be used again
        {
            hopping.start(creature);
            for (int i = 0; i < 10; ++i)
            {
                for (MassPoint* point : creature.massPoints())
                {
                    point->setPosition(point->position() + Vec3(0.03f, 0.1f, 0.04f));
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
        CHECK(hopping.groundContact() == doctest::Approx(0.5f));
        return hopping.value();
    };
    CHECK(hop(0.0f) == doctest::Approx(0.5f));
    CHECK(hop(4.0f) == doctest::Approx(0.5f / 16.0f));

    world.springs.ground().setActive(false);
    CHECK_THROWS_AS(walking.check(), EvolutionException);
    world.body.addBoundary(WalkerBuilder::box("box", 0.0f));
    CHECK_NOTHROW(walking.check());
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
