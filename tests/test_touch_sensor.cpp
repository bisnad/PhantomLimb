/** \file test_touch_sensor.cpp
*/

#include "doctest.h"
#include "dab_pl_evo_creature.h"
#include "dab_pl_evo_genotype.h"
#include "dab_pl_evo_network_builder.h"
#include "dab_pl_evo_phenotype.h"
#include "dab_pl_evo_walker_builder.h"
#include "dab_pl_serialize_exception.h"
#include "dab_pl_serialize_tools.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_boundary.h"
#include "dab_pl_sim_mass_point.h"
#include "dab_pl_sim_neural_connection.h"
#include "dab_pl_sim_neural_simulation.h"
#include "dab_pl_sim_neuron.h"
#include "dab_pl_sim_spring_simulation.h"
#include "dab_pl_sim_touch_sensor.h"

#include <string>
#include <vector>

using namespace dab;
using namespace dab::pl;

namespace
{

using Vec3 = Vectorf<3>;

/// The settings of the simulation are reset after each test.
struct TouchWorld
{
    TouchWorld()
    {
        clear();
        springs.setMedium(Medium::Physical);
        springs.setDrag(0.05f);
        springs.setGravity(Vec3(0.0f, -0.001f, 0.0f));
        springs.ground().setActive(true);
    }

    ~TouchWorld() { clear(); }

    void clear()
    {
        body.removeBodySegments();
        body.removeBoundaries();
        NeuralSimulation::get().removeNeurons();
    }

    /// A horizontal stick with a sensor at its end.
    TouchSensor* addStick(float pHeight)
    {
        stick = new BodySegment("creature0_stick", Vec3(0.0f, pHeight, 0.0f), Vec3(0.03f, 0.0f, 0.0f), 1.0f, 1.0f);
        neuron = new Neuron("creature0_touch", 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0);
        return new TouchSensor("creature0_sensor", "creature0_touch", "creature0_stick", 0);
    }

    void run(int pSteps) { for (int i = 0; i < pSteps; ++i) body.update(); }

    BodySimulation& body = BodySimulation::get();
    SpringSimulation& springs = SpringSimulation::get();
    BodySegment* stick = nullptr;
    Neuron* neuron = nullptr;
};

} // namespace

TEST_SUITE("touch sensor")
{

TEST_CASE("it feels when a falling body lands")
{
    TouchWorld world;
    world.addStick(0.1f); // falls for 14 time units, which are less than 3 frames

    const MassPoint* point = world.stick->massPoint(1);
    world.run(1);
    CHECK(point->touch() == 0.0f);
    CHECK(world.neuron->activity() == 0.0f);

    bool landed = false;
    for (int i = 0; i < 10 && !landed; ++i)
    {
        world.run(1);
        landed = point->touch() > 0.0f;
    }
    REQUIRE(landed);
    CHECK_MESSAGE(point->touch() < 1.0f, "it landed during this frame");

    world.run(3);
    CHECK(point->touch() == 1.0f); // exactly, because many neurons only fire at 1
    CHECK(world.neuron->activity() == 1.0f);

    // and when it is lifted
    world.springs.setGravity(Vec3(0.0f, 0.001f, 0.0f));
    world.run(3);
    CHECK(point->touch() == 0.0f);
    CHECK(world.neuron->activity() == 0.0f);
}

TEST_CASE("the range can be reversed")
{
    TouchWorld world;
    TouchSensor* sensor = world.addStick(0.0f);
    sensor->setMinTouch(1.0f);
    sensor->setMaxTouch(0.0f);
    world.run(3);
    CHECK(world.neuron->activity() == doctest::Approx(0.0f));
    world.springs.ground().setActive(false);
    world.run(3);
    CHECK(world.neuron->activity() == doctest::Approx(1.0f));

    sensor->setMinTouch(0.0f); // no range
    world.springs.ground().setActive(true);
    world.neuron->setActivity(0.5f);
    world.run(3);
    CHECK(world.neuron->activity() == doctest::Approx(0.5f));
}

TEST_CASE("it feels boundaries")
{
    TouchWorld world;
    world.springs.ground().setActive(false);
    world.addStick(0.0f);
    Boundary box("box", { Vectorf<2>(-0.2f, -0.1f), Vectorf<2>(0.2f, -0.1f), Vectorf<2>(0.2f, 0.2f), Vectorf<2>(-0.2f, 0.2f) });
    box.setDepth(-1.0f, 1.0f);
    box.setOuterBoundary(true);
    box.setCollisionActive(true);
    world.body.addBoundary(box);
    world.body.addBoundaryAssignment("creature0_stick", "box");

    world.run(1);
    CHECK(world.stick->massPoint(1)->touch() == 0.0f);
    world.run(20);
    CHECK(world.stick->massPoint(1)->position().y() == doctest::Approx(-0.1f).epsilon(0.02));
    CHECK(world.stick->massPoint(1)->touch() == doctest::Approx(1.0f));
    CHECK(world.neuron->activity() == doctest::Approx(1.0f));
}

TEST_CASE("the feet of the walker touch the ground in turns")
{
    TouchWorld world;
    WalkerBuilder::buildBody("creature0_", 0.0f);
    WalkerBuilder::buildGait("creature0_");
    world.run(60);

    int apart[2] = { 0, 0 };
    for (int i = 0; i < 60; ++i)
    {
        world.run(1);
        float touch[2] = { 0.0f, 0.0f }; // of both groups
        int feet = 0;
        for (int leg = 0; leg < 6; ++leg)
        {
            const BodySegment* segment = world.body.bodySegment("creature0_segment" + std::to_string(leg + 1));
            const MassPoint* foot = segment->massPoint(2);
            if (foot->touch() == 1.0f) CHECK(foot->position().y() < 1e-4f);
            if (foot->touch() > 0.5f) ++feet;
            touch[(leg / 2 + leg % 2) % 2] += foot->touch() / 3.0f;
        }
        CHECK(feet >= 1);
        if (touch[0] > 0.9f && touch[1] < 0.3f) ++apart[0];
        if (touch[1] > 0.9f && touch[0] < 0.3f) ++apart[1];
    }
    CHECK(apart[0] >= 3); // once in each of the three cycles
    CHECK(apart[1] >= 3);
}

TEST_CASE("the sensors of the walker don't change its gait, but evolution can use them")
{
    TouchWorld world;
    const auto walk = [&](const std::string& pChange)
    {
        world.clear();
        WalkerBuilder::buildBody("creature0_", 0.0f);
        WalkerBuilder::buildGait("creature0_");
        REQUIRE(world.body.sensorNeurons().size() == 8);
        std::vector<std::string> limbs = { "antenna1", "antenna2" };
        for (int leg = 1; leg <= 6; ++leg) limbs.push_back("segment" + std::to_string(leg));
        for (const std::string& limb : limbs)
        {
            Neuron* touch = NeuralSimulation::get().neuron("creature0_" + limb + "_touchNeuron");
            if (pChange == "remove") delete touch;
            else if (pChange == "use") touch->connect(NeuralSimulation::get().neuron("creature0_rightClockNeuron0"), 0.05f, 0);
        }
        world.run(100);
        return Creature("creature0_segment0").center();
    };

    const Vec3 center = walk("");
    CHECK(walk("remove") == center);
    CHECK((walk("use") - center).norm() > 0.01f);
}

TEST_CASE("files and genes")
{
    TouchWorld world;
    TouchSensor* sensor = world.addStick(0.0f);
    sensor->setMinTouch(0.25f);
    sensor->setMaxTouch(0.75f);
    sensor->setEffectScale(0.5f);

    // genes
    const Creature creature("creature0_stick");
    const Genotype genotype = Genotype::existingNetwork(creature);
    REQUIRE(genotype.sensors().geneCount() == 1);
    CHECK(genotype.sensors().value(0, "minTouch") == 0.25f);
    CHECK(genotype.sensors().value(0, "maxTouch") == 0.75f);
    sensor->setMinTouch(0.9f);
    sensor->setMaxTouch(0.1f);
    Phenotype(creature).build(genotype);
    CHECK(sensor->minTouch() == 0.25f);
    CHECK(sensor->maxTouch() == 0.75f);

    // files
    std::string text = SerializeTools::get().serializeCreature("creature0_stick");
    world.clear();
    SerializeTools::get().deserializeCreature(text);
    const TouchSensor* copy = dynamic_cast<const TouchSensor*>(world.body.sensorNeuron("creature0_sensor"));
    REQUIRE(copy != nullptr);
    CHECK(copy->minTouch() == 0.25f);
    CHECK(copy->maxTouch() == 0.75f);
    CHECK(copy->effectScale() == 0.5f);
    CHECK(copy->spring() == world.body.bodySegment("creature0_stick")->spring(0));

    world.clear();
    text.replace(text.find("TouchSensor"), 11, "TouchMotor2");
    CHECK_THROWS_AS(SerializeTools::get().deserializeCreature(text), SerializeException);
}

TEST_CASE("new networks can have touch sensors")
{
    TouchWorld world;
    BodySegment* trunk = new BodySegment("creature0_trunk", Vec3::Zero(), Vec3(0.03f, 0.0f, 0.0f), 1.0f, 1.0f);
    trunk->extend(Vec3(0.03f, 0.0f, 0.0f), 1.0f);
    new BodySegment("creature0_leg", trunk, 1, Vec3(0.0f, 0.03f, 0.0f), 1.0f, 1.0f);
    const Creature creature("creature0_trunk");

    NetworkBuilder::build(creature);
    CHECK(world.body.sensorNeurons().size() == 3);

    NetworkBuilderSettings settings;
    settings.mTouchSensors = true;
    NetworkBuilder::build(creature, settings);
    CHECK(world.body.sensorNeurons().size() == 5);
    const SensorNeuron* sensor = world.body.sensorNeuron("creature0_trunk_touchSensor");
    REQUIRE(sensor != nullptr);
    CHECK(sensor->spring() == trunk->spring(1));
    CHECK(sensor->neuron()->outputConnectionCount() == 3); // to all hidden neurons, one per spring
}

} // TEST_SUITE
