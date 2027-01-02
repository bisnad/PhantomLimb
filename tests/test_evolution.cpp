/** \file test_evolution.cpp
*   Creatures that evolve in the simulation.
*/

#include "doctest.h"
#include "dab_pl_evo_exception.h"
#include "dab_pl_evo_manager.h"
#include "dab_pl_evo_movement_fitness.h"
#include "dab_pl_evo_network_builder.h"
#include "dab_pl_evo_skeleton_fitness.h"
#include "dab_pl_serialize_exception.h"
#include "dab_pl_serialize_tools.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_dir_motor.h"
#include "dab_pl_sim_dir_sensor.h"
#include "dab_pl_sim_dir_spring.h"
#include "dab_pl_sim_length_motor.h"
#include "dab_pl_sim_length_sensor.h"
#include "dab_pl_sim_mass_point.h"
#include "dab_pl_sim_neural_connection.h"
#include "dab_pl_sim_neural_simulation.h"
#include "dab_pl_sim_neuron.h"
#include "dab_pl_sim_skeleton.h"
#include "dab_pl_sim_spring_simulation.h"

#include <cstdio>
#include <fstream>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <vector>

#ifdef _WIN32
#include <direct.h>
#else
#include <sys/stat.h>
#include <unistd.h>
#endif

using namespace dab;
using namespace dab::pl;

namespace
{

typedef Vectorf<3> Vec3;

template<typename Type, typename... Arguments>
std::unique_ptr<FitnessFunction>
fitness(Arguments... pArguments)
{
    return std::unique_ptr<FitnessFunction>(new Type(pArguments...));
}

/// A network with few connections.
void
buildSmallNetwork()
{
    NetworkBuilderSettings settings;
    settings.mHiddenNeurons = 2;
    NetworkBuilder::build(Creature("creature0_body"), settings);
}

/// A creature in the shape of a T without a network: a body with four springs, and two arms with two springs.
struct World
{
    World()
    : body(BodySimulation::get())
    , neural(NeuralSimulation::get())
    , evolution(newManager())
    {
        clear();
        SpringSimulation::get().setGravity(Vec3::Zero());
        body.setSpringSimStepCount(10); // makes the tests faster

        BodySegment* segment = new BodySegment("creature0_body", Vec3(0.1f, 0.2f, 0.0f), Vec3(0.03f, 0.0f, 0.0f), 1.0f, 1.0f);
        for (int i = 0; i < 3; ++i) segment->extend(Vec3(0.03f, 0.0f, 0.0f), 1.0f);
        BodySegment* arm1 = new BodySegment("creature0_arm1", segment, 4, Vec3(0.0f, 0.03f, 0.0f), 1.0f, 1.0f);
        arm1->extend(Vec3(0.03f, 0.0f, 0.0f), 1.0f);
        BodySegment* arm2 = new BodySegment("creature0_arm2", segment, 4, Vec3(0.0f, -0.03f, 0.0f), 1.0f, 1.0f);
        arm2->extend(Vec3(0.03f, 0.0f, 0.0f), 1.0f);

        evolution.settings().mPopulationSize = 4;
        evolution.settings().mOffsetSteps = 5;
        evolution.settings().mDurationSteps = 10;
        evolution.setSeed(1);
        evolution.fitness().add(fitness<DistanceFitness>());
    }

    ~World()
    {
        clear();
        body.setSpringSimStepCount(50);
        EvolutionManager::destroy();
    }

    static EvolutionManager& newManager()
    {
        EvolutionManager::destroy();
        return EvolutionManager::get();
    }

    void clear()
    {
        body.removeSkeletons();
        body.removeBodySegments();
        neural.removeNeurons();
        for (Neuron* neuron : neural.neurons("")) delete neuron;
        SpringSimulation::get().setSpace(SimulationSpace::Spatial);
    }

    void step()
    {
        body.update();
        evolution.update();
    }

    /// Until this number of generations is finished.
    void evolve(size_t pGenerationCount)
    {
        for (int i = 0; i < 100000 && evolution.active() && evolution.results().size() < pGenerationCount; ++i) step();
        REQUIRE(evolution.results().size() == pGenerationCount);
    }

    std::vector<Vec3> positions() const
    {
        std::vector<Vec3> result;
        for (const MassPoint* point : Creature("creature0_body").massPoints()) result.push_back(point->position());
        return result;
    }

    BodySimulation& body;
    NeuralSimulation& neural;
    EvolutionManager& evolution;
};

SkeletonTrackData
skeletonPose(bool pSpread)
{
    SkeletonTrackData data;
    data.mValid = true;
    data.mPositions.assign(data.mPositions.size(), Vec3::Zero());
    const auto set = [&data](SkeletonJoint pJoint, float pX, float pY) { data.position(pJoint) = Vec3(pX, pY, 0.0f); };
    const float x = pSpread ? 0.2f : 0.0f;
    const float y = pSpread ? 0.0f : 0.2f;
    for (int side : { -1, 1 })
    {
        const bool left = side < 0;
        set(left ? SkeletonJoint::LeftShoulder : SkeletonJoint::RightShoulder, side * 0.1f, 0.5f);
        set(left ? SkeletonJoint::LeftElbow : SkeletonJoint::RightElbow, side * (0.1f + x), 0.5f - y);
        set(left ? SkeletonJoint::LeftHand : SkeletonJoint::RightHand, side * (0.1f + 2.0f * x), 0.5f - 2.0f * y);
        set(left ? SkeletonJoint::LeftHip : SkeletonJoint::RightHip, side * 0.05f, 0.0f);
        set(left ? SkeletonJoint::LeftKnee : SkeletonJoint::RightKnee, side * 0.05f, -0.3f);
        set(left ? SkeletonJoint::LeftFoot : SkeletonJoint::RightFoot, side * 0.05f, -0.6f);
    }
    return data;
}

} // namespace

TEST_SUITE("EvolutionCreature")
{

TEST_CASE("a creature consists of all connected segments")
{
    World world;
    new BodySegment("creature1_body", Vec3(1.0f, 0.0f, 0.0f), Vec3(0.03f, 0.0f, 0.0f), 1.0f, 1.0f);

    for (const std::string name : { "creature0_body", "creature0_arm2" })
    {
        const Creature creature(name);
        REQUIRE(creature.segments().size() == 3);
        CHECK(creature.segments()[0]->name() == "creature0_body");
        CHECK(creature.springs().size() == 8);
        CHECK_MESSAGE(creature.massPoints().size() == 9, "shared points count once");
        CHECK(creature.namePrefix() == "creature0_");
        CHECK(creature.isFlat());
    }

    CHECK_THROWS_AS(Creature("missing"), EvolutionException);
    new BodySegment("empty", Vec3(0.0f, 0.0f, 0.0f));
    CHECK_THROWS_AS(Creature("empty"), EvolutionException);
}

TEST_CASE("names of new neurons can't be mixed up with those of other creatures")
{
    World world;
    BodySegment* segment = new BodySegment("trunk", Vec3(0.0f, 0.0f, 0.0f), Vec3(0.03f, 0.0f, 0.0f), 1.0f, 1.0f);
    CHECK(Creature("trunk").namePrefix() == "trunk_");
    new BodySegment("branch_1", segment, 1, Vec3(0.0f, 0.03f, 0.0f), 1.0f, 1.0f);
    CHECK(Creature("trunk").namePrefix() == "trunk_");
}

TEST_CASE("the center, speed and stretch of a creature")
{
    World world;
    const Creature creature("creature0_body");

    // 5 points of the body, and 2 on each arm
    CHECK(creature.center().x() == doctest::Approx((5 * 0.1f + 0.03f * 10 + 4 * 0.22f) / 9).epsilon(0.001));
    CHECK(creature.center().y() == doctest::Approx(0.2f));
    CHECK(creature.speed() == 0.0f);
    CHECK(creature.stretch() == doctest::Approx(1.0f));

    world.body.bodySegment("creature0_body")->massPoint(0)->setVelocity(Vec3(0.0f, 0.9f, 0.0f));
    CHECK(creature.speed() == doctest::Approx(0.1f));

    world.body.bodySegment("creature0_body")->massPoint(0)->setPosition(Vec3(0.07f, 0.2f, 0.0f));
    SpringSimulation::get().update();
    CHECK(creature.stretch() == doctest::Approx(2.0f));

    world.body.bodySegment("creature0_body")->massPoint(0)->setPosition(Vec3(std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.0f));
    SpringSimulation::get().update();
    CHECK(creature.stretch() == std::numeric_limits<float>::infinity());
}

TEST_CASE("a spring without a rest length is not stretched as long as it keeps its length")
{
    World world;
    world.body.bodySegment("creature0_body")->springs()[1]->setRestLength(0.0f);
    const Creature creature("creature0_body");
    CHECK(creature.stretch() == doctest::Approx(1.0f));
    CHECK(creature.restLength(world.body.bodySegment("creature0_body")->springs()[1]) > 0.0f);
}

TEST_CASE("a reset restores the body, also after it exploded")
{
    World world;
    const Creature creature("creature0_body");
    const std::vector<Vec3> positions = world.positions();
    BodySegment* body = world.body.bodySegment("creature0_body");

    for (bool exploded : { false, true })
    {
        for (DirSpring* spring : creature.springs())
        {
            spring->setRestDir(Vec3(0.0f, 1.0f, 0.3f));
            spring->setRestLength(0.1f);
        }
        if (exploded) body->massPoint(1)->setPosition(Vec3::Constant(std::numeric_limits<float>::quiet_NaN()));
        for (int i = 0; i < 20; ++i) world.body.update();

        creature.reset();
        CHECK(world.positions() == positions);
        CHECK(creature.speed() == 0.0f);
        CHECK(creature.springs()[1]->restLength() == doctest::Approx(0.03f));
        CHECK(creature.springs()[1]->restDir().isApprox(Vec3(1.0f, 0.0f, 0.0f)));
        CHECK(creature.springs()[1]->worldRestDir().isApprox(Vec3(1.0f, 0.0f, 0.0f)));

        // and stays there
        for (int i = 0; i < 20; ++i) world.body.update();
        CHECK((world.positions()[8] - positions[8]).norm() < 1e-4f);
    }
}

TEST_CASE("a reset can turn the creature around its center")
{
    World world;
    const Creature creature("creature0_body");
    const std::vector<Vec3> positions = world.positions();
    const Vec3 center = creature.center();

    creature.reset(1.57079633f);
    CHECK((creature.center() - center).norm() < 1e-6f);
    const Vec3 before = positions[6] - center;
    const Vec3 after = world.positions()[6] - center;
    CHECK((after - Vec3(-before.y(), before.x(), 0.0f)).norm() < 1e-6f);

    // the first spring wants to stay in the new direction
    CHECK(creature.springs()[0]->worldRestDir().isApprox(Vec3(0.0f, 1.0f, 0.0f), 1e-4f));
    const std::vector<Vec3> turned = world.positions();
    for (int i = 0; i < 20; ++i) world.body.update();
    CHECK((world.positions()[8] - turned[8]).norm() < 1e-4f);

    creature.reset();
    CHECK((world.positions()[6] - positions[6]).norm() < 1e-6f);
}

TEST_CASE("a creature notices if its body is changed")
{
    World world;
    const Creature creature("creature0_body");
    CHECK(creature.exists());

    world.body.bodySegment("creature0_arm1")->extend(Vec3(0.03f, 0.0f, 0.0f), 1.0f);
    CHECK_FALSE(creature.exists());
    CHECK_THROWS_AS(creature.springs(), EvolutionException);
    world.body.bodySegment("creature0_arm1")->shorten();
    CHECK(creature.exists());

    world.body.removeBodySegments();
    CHECK_FALSE(creature.exists());
    CHECK_THROWS_AS(creature.reset(), EvolutionException);
}

TEST_CASE("the network builder connects every spring")
{
    World world;
    const Creature creature("creature0_body");
    NetworkBuilder::build(creature);

    CHECK(creature.sensors().size() == 8);
    CHECK(creature.motors().size() == 16);
    CHECK(creature.neurons().size() == 8 + 16 + 8);
    CHECK(creature.connections().size() == 8 * 8 + 8 * 8 + 8 * 16);

    const NeuralConnection* connection = world.neural.connection("creature0_arm1_dirSensorNeuron1", "creature0_hiddenNeuron7");
    REQUIRE(connection != nullptr);
    CHECK(connection->scale() == 0.0f);
    CHECK(world.neural.connection("creature0_hiddenNeuron7", "creature0_arm1_dirMotorNeuron1") != nullptr);

    const DirMotor* motor = dynamic_cast<const DirMotor*>(world.body.motorNeuron("creature0_arm1_dirMotor1"));
    REQUIRE(motor != nullptr);
    CHECK(motor->minDirection().isApprox(Vec3(0.4f, -0.6f, 0.0f)));
    CHECK(motor->maxDirection().isApprox(Vec3(1.6f, 0.6f, 0.0f)));
    const LengthMotor* lengthMotor = dynamic_cast<const LengthMotor*>(world.body.motorNeuron("creature0_arm1_lengthMotor1"));
    REQUIRE(lengthMotor != nullptr);
    CHECK(lengthMotor->minLength() == doctest::Approx(0.03f * 0.95f));
    CHECK(lengthMotor->maxLength() == doctest::Approx(0.03f * 1.05f));

    // building again replaces the network
    NetworkBuilderSettings settings;
    settings.mHiddenNeurons = 0;
    settings.mLengthMotors = false;
    settings.mDirectionRange = 0.1f;
    NetworkBuilder::build(creature, settings);
    NetworkBuilder::build(creature, settings);
    CHECK(world.neural.connections().empty());
    CHECK(world.body.motorNeurons().size() == 8);
    CHECK(creature.neurons().size() == 16);
    CHECK_MESSAGE(world.neural.neurons().size() == 16, "nothing is left over");
}

TEST_CASE("a network with connections to a skeleton")
{
    World world;
    world.body.addSkeletons(1);
    const size_t skeletonNeuronCount = world.neural.neurons().size();
    const Creature creature("creature0_body");

    NetworkBuilderSettings settings;
    settings.mHiddenNeurons = 2;
    settings.mInputNeurons = { Skeleton::neuronName(0, SkeletonJoint::LeftHand), "missing" };
    NetworkBuilder::build(creature, settings);

    CHECK_MESSAGE(creature.neurons().size() == 8 + 2 + 16, "the skeleton is not part of the creature");
    CHECK_MESSAGE(creature.connections().size() == (8 + 1 + 2 + 16) * 2, "but the connections are");

    creature.removeNetwork();
    CHECK(world.neural.neurons().size() == skeletonNeuronCount);
    CHECK(creature.motors().empty());
    CHECK(creature.sensors().empty());
}

TEST_CASE("a genotype contains all values of a network")
{
    World world;
    const Creature creature("creature0_body");
    NetworkBuilder::build(creature);

    Neuron* neuron = world.neural.neuron("creature0_hiddenNeuron3");
    neuron->setMinActivity(0.1f);
    neuron->setMaxActivity(0.9f);
    neuron->setGain(0.05f);
    neuron->setDecay(0.2f);
    neuron->setFireThreshold(0.6f);
    neuron->setFireDecay(0.3f);
    neuron->setRefractoryPeriod(4);
    NeuralConnection* connection = world.neural.connection("creature0_hiddenNeuron3", "creature0_hiddenNeuron4");
    connection->setScale(1.5f);
    connection->setDelay(3);
    DirSensor* sensor = dynamic_cast<DirSensor*>(world.body.sensorNeuron("creature0_arm1_dirSensor1"));
    sensor->setMinDirection(Vec3(0.1f, 0.2f, 0.0f));
    sensor->setMaxDirection(Vec3(0.3f, 0.4f, 0.0f));

    const Genotype original = Genotype::existingNetwork(creature);
    CHECK(original.neurons().geneCount() == 32);
    CHECK(original.connections().geneCount() == 256);
    CHECK(original.sensors().geneCount() == 8);
    CHECK(original.motors().geneCount() == 16);

    // change everything, and then go back
    RandomGenerator random(1);
    Genotype changed = original;
    changed.setMutationProbability(1.0f);
    for (int i = 0; i < 5; ++i) changed.mutate(random);
    const Phenotype phenotype(creature);
    phenotype.build(changed);

    CHECK(neuron->gain() != 0.05f);
    CHECK(connection->scale() != 1.5f);
    CHECK(sensor->minDirection() != Vec3(0.1f, 0.2f, 0.0f));
    CHECK_MESSAGE(sensor->minDirection().z() == 0.0f, "a flat creature stays flat");
    CHECK(dynamic_cast<const DirMotor*>(world.body.motorNeuron("creature0_arm1_dirMotor1"))->minDirection() != Vec3(0.4f, -0.6f, 0.0f));
    const LengthMotor* lengthMotor = dynamic_cast<const LengthMotor*>(world.body.motorNeuron("creature0_arm1_lengthMotor1"));
    CHECK(lengthMotor->minLength() != doctest::Approx(0.03f * 0.95f));
    CHECK(lengthMotor->minLength() >= 0.03f * 0.499f);
    CHECK(lengthMotor->maxLength() <= 0.03f * 1.501f);

    phenotype.build(original);
    CHECK(neuron->activity() == 0.0f);
    CHECK(neuron->minActivity() == 0.1f);
    CHECK(neuron->maxActivity() == 0.9f);
    CHECK(neuron->gain() == 0.05f);
    CHECK(neuron->decay() == 0.2f);
    CHECK(neuron->fireThreshold() == 0.6f);
    CHECK(neuron->fireDecay() == 0.3f);
    CHECK(neuron->refractoryPeriod() == 4);
    CHECK(connection->scale() == 1.5f);
    CHECK(connection->delay() == 3);
    CHECK(sensor->minDirection() == Vec3(0.1f, 0.2f, 0.0f));
    CHECK(sensor->maxDirection() == Vec3(0.3f, 0.4f, 0.0f));
    CHECK(lengthMotor->minLength() == doctest::Approx(0.03f * 0.95f));
    CHECK(lengthMotor->maxLength() == doctest::Approx(0.03f * 1.05f));
}

TEST_CASE("length sensors are relative to the length of their spring")
{
    World world;
    const Creature creature("creature0_body");
    NetworkBuilder::build(creature);
    LengthSensor* sensor = new LengthSensor("sensor", "creature0_hiddenNeuron0", "creature0_arm1", 1);
    sensor->setMinLength(-0.003f);
    sensor->setMaxLength(0.006f);

    Genotype genotype = Genotype::existingNetwork(creature);
    size_t index = 0;
    while (genotype.sensors().gene(index).mName != "sensor") ++index;
    CHECK(genotype.sensors().value(index, "minLength") == doctest::Approx(-0.1f));
    CHECK(genotype.sensors().value(index, "maxLength") == doctest::Approx(0.2f));

    genotype.sensors().setValue(index, "maxLength", 0.4f);
    Phenotype(creature).build(genotype);
    CHECK(sensor->maxLength() == doctest::Approx(0.012f));
}

TEST_CASE("a creature with depth can evolve in all directions")
{
    World world;
    BodySegment* segment = new BodySegment("deep_body", Vec3(0.0f, 0.0f, 0.0f), Vec3(0.03f, 0.0f, 0.02f), 1.0f, 1.0f);
    segment->extend(Vec3(0.03f, 0.0f, 0.0f), 1.0f);
    const Creature creature("deep_body");
    CHECK_FALSE(creature.isFlat());

    NetworkBuilder::build(creature);
    const Genotype genotype = Genotype::existingNetwork(creature);
    CHECK(genotype.motors().gene(0).mRanges[2].mName == "minZ");
    CHECK(genotype.motors().gene(0).mRanges[2].mMax == 1.0f);
    CHECK(dynamic_cast<const DirMotor*>(world.body.motorNeuron("deep_body_dirMotor1"))->maxDirection().z() == doctest::Approx(0.6f));
}

TEST_CASE("nothing of the previous individual is left in the network")
{
    World world;
    const Creature creature("creature0_body");
    buildSmallNetwork();
    RandomGenerator random(1);
    Genotype genotype = Genotype::existingNetwork(creature);
    genotype.randomize(random);
    const Phenotype phenotype(creature);

    phenotype.build(genotype);
    creature.reset();
    for (int i = 0; i < 30; ++i) world.body.update();
    const std::vector<Vec3> first = world.positions();

    for (int i = 0; i < 17; ++i) world.body.update();
    phenotype.build(genotype);
    creature.reset();
    for (const NeuralConnection* connection : creature.connections()) REQUIRE(connection->signalQueue().empty());
    for (int i = 0; i < 30; ++i) world.body.update();
    CHECK_MESSAGE(world.positions() == first, "exactly the same movement");
}

TEST_CASE("activity limits in the wrong order are swapped")
{
    World world;
    const Creature creature("creature0_body");
    NetworkBuilder::build(creature);
    Genotype genotype = Genotype::existingNetwork(creature);
    genotype.neurons().setValue(0, "minActivity", 0.8f);
    genotype.neurons().setValue(0, "maxActivity", 0.2f);
    Phenotype(creature).build(genotype);

    const Neuron* neuron = world.neural.neuron(genotype.neurons().gene(0).mName);
    CHECK(neuron->minActivity() == 0.2f);
    CHECK(neuron->maxActivity() == 0.8f);
}

TEST_CASE("a genotype must fit to the network")
{
    World world;
    const Creature creature("creature0_body");
    NetworkBuilder::build(creature);
    Genotype genotype = Genotype::existingNetwork(creature);
    genotype.neurons().setValue(0, "gain", 0.07f);
    const Phenotype phenotype(creature);

    delete world.body.motorNeuron("creature0_arm1_dirMotor1");
    CHECK_THROWS_WITH_AS(phenotype.build(genotype), "there is no motor creature0_arm1_dirMotor1", EvolutionException);
    CHECK_MESSAGE(world.neural.neuron(genotype.neurons().gene(0).mName)->gain() == 0.0f, "nothing has been changed");
}

}

TEST_SUITE("EvolutionNewNetwork")
{

TEST_CASE("the size of a new network depends on the body")
{
    World world;
    const Creature creature("creature0_body");
    RandomGenerator random(1);

    const Genotype genotype = Genotype::newNetwork(creature, random);
    CHECK(genotype.neurons().geneCount() == 16);
    CHECK(genotype.connections().geneCount() == 32);
    CHECK(genotype.sensors().geneCount() == 8);
    CHECK(genotype.motors().geneCount() == 8);
    CHECK(genotype.neurons().gene(3).mName == "creature0_neuron3");

    const GeneRange& neuron1 = genotype.connections().gene(0).mRanges[0];
    CHECK(neuron1.mMin == -1.0f);
    CHECK(neuron1.mMax == 15.0f);

    NetworkSize size;
    size.mNeurons = 3;
    size.mConnections = 5;
    size.mSensors = 1;
    size.mMotors = 2;
    const Genotype small = Genotype::newNetwork(creature, random, size, { "input" });
    CHECK(small.neurons().geneCount() == 3);
    CHECK(small.connections().geneCount() == 5);
    CHECK(small.sensors().geneCount() == 1);
    CHECK(small.motors().geneCount() == 2);
    CHECK_MESSAGE(small.connections().gene(0).mRanges[0].mMax == 3.0f, "also the input");
    CHECK(small.connections().gene(0).mRanges[1].mMax == 2.0f);
}

/// Two neurons, two connections, two sensors and three motors. Nothing is random.
Genotype
smallGenotype(const Creature& pCreature)
{
    RandomGenerator random(1);
    NetworkSize size;
    size.mNeurons = 2;
    size.mConnections = 3;
    size.mSensors = 2;
    size.mMotors = 3;
    Genotype genotype = Genotype::newNetwork(pCreature, random, size, { Skeleton::neuronName(0, SkeletonJoint::LeftHand) });
    genotype.motors().configure("type", 0.0f, 1.0f, 0.0f, 0.0f);

    const auto set = [](Chromosome& pChromosome, size_t pGeneIndex, const std::vector<std::pair<std::string, float>>& pValues)
    {
        for (const auto& value : pValues) pChromosome.setValue(pGeneIndex, value.first, value.second);
    };
    set(genotype.neurons(), 1, { { "gain", 0.04f }, { "refractoryPeriod", 3.0f } });
    set(genotype.connections(), 0, { { "neuron1", 0.0f }, { "neuron2", 1.0f }, { "scale", 1.5f }, { "delay", 2.0f } });
    set(genotype.connections(), 1, { { "neuron1", -1.0f }, { "neuron2", 1.0f } }); // not used
    set(genotype.connections(), 2, { { "neuron1", 2.0f }, { "neuron2", 0.0f } }); // from the skeleton
    set(genotype.sensors(), 0, { { "type", 1.0f }, { "neuron", 0.0f }, { "spring", 5.0f }, { "minX", 0.1f }, { "maxY", 0.3f } });
    set(genotype.sensors(), 1, { { "type", 0.0f }, { "neuron", 0.0f }, { "spring", 1.0f }, { "minLength", -0.2f }, { "maxLength", 0.1f } });
    set(genotype.motors(), 0, { { "type", 1.0f }, { "neuron", 1.0f }, { "spring", 7.0f }, { "minX", 0.5f }, { "maxY", -0.5f } });
    set(genotype.motors(), 1, { { "type", 0.0f }, { "neuron", 1.0f }, { "spring", 2.0f }, { "minLength", 0.8f }, { "maxLength", 1.2f } });
    set(genotype.motors(), 2, { { "type", 1.0f }, { "neuron", 1.0f }, { "spring", -1.0f } }); // not used
    return genotype;
}

TEST_CASE("a new network is built as the genes describe it")
{
    World world;
    world.body.addSkeletons(1);
    const size_t skeletonNeuronCount = world.neural.neurons().size();
    const Creature creature("creature0_body");
    NetworkBuilder::build(creature); // is replaced
    const Phenotype phenotype(creature);

    for (int i = 0; i < 2; ++i)
    {
        phenotype.build(smallGenotype(creature));

        CHECK(world.neural.neurons().size() == skeletonNeuronCount + 2);
        const Neuron* neuron = world.neural.neuron("creature0_neuron1");
        REQUIRE(neuron != nullptr);
        CHECK(neuron->gain() == 0.04f);
        CHECK(neuron->refractoryPeriod() == 3);

        CHECK(world.neural.connections().size() == 2);
        const NeuralConnection* connection = world.neural.connection("creature0_neuron0", "creature0_neuron1");
        REQUIRE(connection != nullptr);
        CHECK(connection->scale() == 1.5f);
        CHECK(connection->delay() == 2);
        CHECK(world.neural.connection(Skeleton::neuronName(0, SkeletonJoint::LeftHand), "creature0_neuron0") != nullptr);

        REQUIRE(creature.sensors().size() == 2);
        const DirSensor* dirSensor = dynamic_cast<const DirSensor*>(world.body.sensorNeuron("creature0_sensor0"));
        REQUIRE(dirSensor != nullptr);
        CHECK(dirSensor->segment()->name() == creature.segments()[1]->name());
        CHECK(dirSensor->spring() == creature.segments()[1]->spring(1));
        CHECK(dirSensor->minDirection().x() == 0.1f);
        CHECK(dirSensor->maxDirection().y() == 0.3f);
        CHECK(dirSensor->maxDirection().z() == 0.0f);
        const LengthSensor* lengthSensor = dynamic_cast<const LengthSensor*>(world.body.sensorNeuron("creature0_sensor1"));
        REQUIRE(lengthSensor != nullptr);
        CHECK(lengthSensor->minLength() == doctest::Approx(-0.006f));

        REQUIRE(creature.motors().size() == 2);
        const DirMotor* dirMotor = dynamic_cast<const DirMotor*>(world.body.motorNeuron("creature0_motor0"));
        REQUIRE(dirMotor != nullptr);
        CHECK(dirMotor->spring() == creature.segments()[2]->spring(1));
        CHECK(dirMotor->neuron() == neuron);
        CHECK(dirMotor->minDirection().x() == 0.5f);
        const LengthMotor* lengthMotor = dynamic_cast<const LengthMotor*>(world.body.motorNeuron("creature0_motor1"));
        REQUIRE(lengthMotor != nullptr);
        CHECK(lengthMotor->maxLength() == doctest::Approx(0.036f));
    }
}

TEST_CASE("connections from a missing skeleton are left out")
{
    World world;
    const Creature creature("creature0_body");
    Phenotype(creature).build(smallGenotype(creature));
    CHECK(world.neural.connections().size() == 1);
}

TEST_CASE("some springs can be kept free of motors")
{
    World world;
    const Creature creature("creature0_body");
    const Genotype genotype = smallGenotype(creature); // motors at body 2 and the last spring of the third segment
    const std::string last = creature.segments()[2]->name();
    const auto motorCount = [&](const std::vector<MotorExclusion>& pExclusions)
    {
        Phenotype(creature, pExclusions).build(genotype);
        return creature.motors().size();
    };

    CHECK(motorCount({}) == 2);
    CHECK(motorCount({ { last } }) == 1);
    CHECK(motorCount({ { last, 0 } }) == 2);
    CHECK(motorCount({ { last, 1 } }) == 1);
    CHECK(motorCount({ { last, 0, 1 } }) == 1);
    CHECK(motorCount({ { "creature0_body", 0, 1 } }) == 2);
    CHECK(motorCount({ { "", 1, 2 } }) == 0);
    CHECK(motorCount({ { last }, { "creature0_body", 2 } }) == 0);
    CHECK_MESSAGE(creature.sensors().size() == 2, "sensors are still there");
}

TEST_CASE("the neurons of other creatures are not touched")
{
    World world;
    BodySegment* other = new BodySegment("creature1_body", Vec3(1.0f, 0.0f, 0.0f), Vec3(0.03f, 0.0f, 0.0f), 1.0f, 1.0f);
    NetworkBuilder::build(Creature("creature1_body"));
    const size_t count = world.neural.neurons().size();

    const Creature creature("creature0_body");
    RandomGenerator random(1);
    const Phenotype phenotype(creature);
    NetworkSize size;
    size.mConnections = 2; // most of the neurons are not connected
    Genotype genotype;
    for (int i = 0; i < 20; ++i)
    {
        genotype = Genotype::newNetwork(creature, random, size);
        phenotype.build(genotype);
    }

    // also neurons without any connection belong to the last genotype
    for (size_t gI = 0; gI < 16; ++gI) CHECK(world.neural.neuron(genotype.neurons().gene(gI).mName)->gain() == genotype.neurons().value(gI, "gain"));

    CHECK(world.neural.neurons().size() == count + 16);
    CHECK(other->motorNeurons().size() == 2);
}

}

TEST_SUITE("EvolutionFitness")
{

/// Moves all points of the creature.
void
move(const Creature& pCreature, const Vec3& pMovement)
{
    for (MassPoint* point : pCreature.massPoints()) point->setPosition(point->position() + pMovement);
    SpringSimulation::get().update();
}

/// Right, up, and left again. The fitness function is used twice, to see whether it starts from the beginning.
float
measureMovement(FitnessFunction& pFunction, const Creature& pCreature)
{
    float value = 0.0f;
    for (int i = 0; i < 2; ++i)
    {
        pFunction.start(pCreature);
        for (const Vec3& movement : { Vec3(0.3f, 0.0f, 0.0f), Vec3(0.0f, 0.4f, 0.0f), Vec3(-0.1f, 0.0f, 0.0f) })
        {
            move(pCreature, movement);
            pFunction.update(pCreature);
        }
        value = pFunction.value();
    }
    return value;
}

TEST_CASE("movement")
{
    World world;
    const Creature creature("creature0_body");

    DistanceFitness distance;
    CHECK(measureMovement(distance, creature) == doctest::Approx(std::sqrt(0.2f * 0.2f + 0.4f * 0.4f)));
    PathFitness path;
    CHECK(measureMovement(path, creature) == doctest::Approx(0.8f));
    DirectionFitness up(Vec3(0.0f, 2.0f, 0.0f));
    CHECK(measureMovement(up, creature) == doctest::Approx(0.4f - 0.5f * 0.2f));
    DirectionFitness left(Vec3(-1.0f, 0.0f, 0.0f), 0.0f);
    CHECK(measureMovement(left, creature) == doctest::Approx(-0.2f));

    for (MassPoint* point : creature.massPoints()) point->setVelocity(Vec3(0.0f, 0.3f, 0.4f));
    ActivityFitness activity;
    CHECK(measureMovement(activity, creature) == doctest::Approx(0.5f));
}

TEST_CASE("forward, backward and to the side")
{
    World world;
    const Creature creature("creature0_body"); // along x
    CHECK(creature.direction().isApprox(Vec3(1.0f, 0.0f, 0.0f), 1e-4f));
    const auto measure = [&](const Vec3& pMovement)
    {
        ForwardFitness forward;
        for (int run = 0; run < 2; ++run)
        {
            forward.start(creature);
            for (int i = 0; i < 4; ++i)
            {
                move(creature, pMovement);
                forward.update(creature);
            }
        }
        return forward.value();
    };
    CHECK(measure(Vec3(0.1f, 0.05f, 0.0f)) == doctest::Approx(0.4f));
    CHECK(measure(Vec3(-0.1f, 0.0f, 0.0f)) == doctest::Approx(-0.4f));
    CHECK(std::abs(measure(Vec3(0.0f, 0.1f, 0.0f))) < 1e-4f);

    // the direction of the body matters, not the one of the space
    creature.reset(1.57079633f);
    CHECK(measure(Vec3(0.0f, 0.1f, 0.0f)) == doctest::Approx(0.4f));
}

TEST_CASE("only new places count as new area")
{
    World world;
    const Creature creature("creature0_body");
    NewAreaFitness area(0.1f);
    CHECK(area.value() == 0.0f);
    for (int run = 0; run < 2; ++run)
    {
        area.start(creature);
        CHECK(area.value() == 0.0f);
        for (int i = 0; i < 20; ++i) // to and fro within the first field
        {
            move(creature, Vec3(i % 2 == 0 ? 0.04f : -0.04f, 0.0f, 0.0f));
            area.update(creature);
        }
        CHECK(area.value() == 0.0f);

        // around a square, twice
        for (int i = 0; i < 24; ++i)
        {
            const int side = i / 3 % 4;
            move(creature, 0.1f * Vec3(side == 0 ? 1.0f : side == 2 ? -1.0f : 0.0f, side == 1 ? 1.0f : side == 3 ? -1.0f : 0.0f, 0.0f));
            area.update(creature);
            if (i == 5) CHECK(area.value() == doctest::Approx(0.6f));
        }
        CHECK(area.value() == doctest::Approx(1.1f)); // 12 fields, including the first one
    }
}

TEST_CASE("a path with longer intervals ignores small movements")
{
    World world;
    const Creature creature("creature0_body");
    PathFitness fine, coarse(4);
    for (int run = 0; run < 2; ++run)
    {
        fine.start(creature);
        coarse.start(creature);
        for (int i = 0; i < 10; ++i) // the last interval is not complete
        {
            move(creature, Vec3(0.1f, i % 2 == 0 ? 0.1f : -0.1f, 0.0f));
            fine.update(creature);
            coarse.update(creature);
        }
    }
    CHECK(fine.value() == doctest::Approx(10.0f * std::sqrt(0.02f)));
    CHECK(coarse.value() == doctest::Approx(1.0f));
}

TEST_CASE("factors")
{
    World world;
    const Creature creature("creature0_body");
    const auto constant = [](const std::string& pName, float pValue) { return fitness<CustomFitness>(pName, [pValue](const Creature&) { return pValue; }); };
    const auto value = [&](Fitness& pFitness)
    {
        pFitness.start(creature);
        pFitness.update(creature);
        return pFitness.value();
    };

    Fitness combined;
    combined.add(constant("a", 3.0f));
    combined.multiply(constant("c", 0.5f));
    CHECK(combined.name() == "a * c");
    CHECK(value(combined) == doctest::Approx(1.5f));
    combined.add(constant("b", 2.0f), 0.5f);
    combined.multiply(constant("d", 0.5f), 2.0f);
    CHECK(combined.name() == "(a + 0.5 b) * c * d^2");
    CHECK(value(combined) == doctest::Approx(4.0f * 0.5f * 0.25f));

    // a condition that is not fulfilled must not make a negative value better
    combined.add(constant("e", 10.0f), -1.0f);
    CHECK(value(combined) == doctest::Approx(-6.0f));

    combined.clear();
    CHECK(combined.empty());
    combined.multiply(constant("c", 0.5f), 2.0f);
    CHECK(!combined.empty());
    CHECK(combined.name() == "c^2");
    CHECK(value(combined) == doctest::Approx(0.25f));
}

TEST_CASE("your own fitness function")
{
    World world;
    const Creature creature("creature0_body");
    CustomFitness height("height", [](const Creature& pCreature) { return pCreature.center().y(); });
    CHECK(height.name() == "height");
    CHECK(height.value() == 0.0f);

    height.start(creature);
    for (int i = 0; i < 3; ++i)
    {
        move(creature, Vec3(0.0f, 0.1f, 0.0f));
        height.update(creature);
    }
    CHECK(height.value() == doctest::Approx(0.4f)); // average of 0.3, 0.4 and 0.5
}

TEST_CASE("several fitness functions can be combined")
{
    World world;
    const Creature creature("creature0_body");
    Fitness combined;
    CHECK(combined.empty());
    CHECK(combined.name() == "");
    combined.add(fitness<DistanceFitness>());
    combined.add(fitness<ActivityFitness>(), -0.5f);
    combined.add(std::unique_ptr<FitnessFunction>(new CustomFitness("one", [](const Creature&) { return 1.0f; })), 3.0f);
    CHECK_FALSE(combined.empty());
    CHECK(combined.name() == "distance - 0.5 activity + 3 one");

    for (MassPoint* point : creature.massPoints()) point->setVelocity(Vec3(0.2f, 0.0f, 0.0f));
    combined.start(creature);
    move(creature, Vec3(0.7f, 0.0f, 0.0f));
    combined.update(creature);
    CHECK(combined.value() == doctest::Approx(0.7f - 0.1f + 3.0f));

    combined.clear();
    combined.add(fitness<PathFitness>(), -1.0f);
    CHECK(combined.name() == "-path");
}

TEST_CASE("a creature spreads its springs like a person")
{
    World world;
    BodySegment* line = new BodySegment("line", Vec3(0.0f, 0.0f, 0.0f), Vec3(0.03f, 0.0f, 0.0f), 1.0f, 1.0f);
    line->extend(Vec3(0.03f, 0.0f, 0.0f), 1.0f);
    const Creature creature("line");

    SkeletonSpreadFitness spread;
    CHECK_THROWS_AS(spread.check(), EvolutionException);
    world.body.addSkeletons(1);
    CHECK_NOTHROW(spread.check());

    const auto measure = [&](bool pSpread)
    {
        world.body.updateSkeleton(skeletonPose(pSpread));
        spread.start(creature);
        spread.update(creature);
        return spread.value();
    };
    CHECK_MESSAGE(measure(false) == doctest::Approx(0.0f).epsilon(0.001), "arms, legs and the creature are straight");
    CHECK_MESSAGE(measure(true) == doctest::Approx(std::sqrt(0.5f) - 1.0f).epsilon(0.001), "half of the bones point to the side");
}

TEST_CASE("the sensors of a creature agree with those of a person")
{
    World world;
    const Creature creature("creature0_body");
    NetworkBuilder::build(creature);
    SkeletonSensorFitness sensors;
    CHECK_THROWS_AS(sensors.check(), EvolutionException);
    world.body.addSkeletons(1);
    CHECK_NOTHROW(sensors.check());

    const auto setActivities = [](const std::vector<SensorNeuron*>& pSensors, float pActivity)
    {
        for (const SensorNeuron* sensor : pSensors)
        {
            Neuron* neuron = NeuralSimulation::get().neuron(sensor->neuron()->name());
            neuron->setActivity(pActivity);
            neuron->refresh();
        }
    };
    const auto measure = [&](float pCreatureActivity, float pSkeletonActivity)
    {
        setActivities(creature.sensors(), pCreatureActivity);
        setActivities(world.body.sensorNeurons("^Skeleton0_"), pSkeletonActivity);
        sensors.start(creature);
        sensors.update(creature);
        return sensors.value();
    };
    CHECK(measure(0.3f, 0.3f) == doctest::Approx(1.0f));
    CHECK(measure(0.2f, 0.9f) == doctest::Approx(0.3f));
    CHECK(measure(0.0f, 5.0f) == doctest::Approx(0.0f));
}

TEST_CASE("a creature can have more sensors than a person")
{
    World world;
    world.body.addSkeletons(1);
    BodySegment* segment = new BodySegment("long", Vec3(0.0f, 0.0f, 0.0f), Vec3(0.03f, 0.0f, 0.0f), 1.0f, 1.0f);
    for (int i = 0; i < 29; ++i) segment->extend(Vec3(0.03f, 0.0f, 0.0f), 1.0f);
    const Creature creature("long");
    NetworkBuilderSettings settings;
    settings.mHiddenNeurons = 0;
    NetworkBuilder::build(creature, settings);

    SkeletonSensorFitness sensors;
    sensors.start(creature);
    sensors.update(creature);
    CHECK_MESSAGE(sensors.value() == doctest::Approx(1.0f), "nothing has been active yet");
}

}

TEST_SUITE("SkeletonRecorder")
{

TEST_CASE("a recording is repeated")
{
    World world;
    world.body.addSkeletons(1);
    SkeletonRecorder recorder;
    recorder.play(); // nothing happens

    for (float x : { 0.1f, 0.2f, 0.3f })
    {
        SkeletonTrackData data = skeletonPose(true);
        data.position(SkeletonJoint::Head) = Vec3(x, 0.8f, 0.0f);
        recorder.record(data);
    }
    const auto next = [&]
    {
        recorder.play();
        return world.body.skeleton(0)->jointPosition(SkeletonJoint::Head).x();
    };
    for (float x : { 0.1f, 0.2f, 0.3f, 0.1f, 0.2f }) CHECK(next() == x);
    recorder.rewind();
    CHECK(next() == 0.1f);

    const std::string text = recorder.serialize();
    SkeletonRecorder loaded;
    loaded.record(SkeletonTrackData()); // is replaced
    loaded.deserialize(text);
    REQUIRE(loaded.frames().size() == 3);
    CHECK(loaded.frames()[1].mValid);
    CHECK(loaded.frames()[1].mPositions == recorder.frames()[1].mPositions);
    CHECK_THROWS_AS(loaded.deserialize("{}"), SerializeException);
    CHECK_THROWS_AS(loaded.load("missing/file.json"), SerializeException);
    CHECK_MESSAGE(loaded.frames().size() == 3, "a failed attempt changes nothing");

    recorder.clear();
    CHECK(recorder.empty());
}

TEST_CASE("frames in a file can have any order")
{
    SkeletonRecorder recorder;
    for (float x : { 0.1f, 0.2f })
    {
        SkeletonTrackData data = skeletonPose(true);
        data.mSkeletonId = 2;
        data.position(SkeletonJoint::Head) = Vec3(x, 0.8f, 0.0f);
        recorder.record(data);
    }
    std::string text = recorder.serialize();
    text.replace(text.find("\"Index\": 0"), 10, "\"Index\": 9");
    recorder.deserialize(text);
    CHECK(recorder.frames()[0].position(SkeletonJoint::Head).x() == 0.2f);
    CHECK(recorder.frames()[0].mSkeletonId == 2);
}

}

TEST_SUITE("EvolutionManager")
{

TEST_CASE("an evolution needs a creature with motors and a fitness function")
{
    World world;
    EvolutionManager& evolution = world.evolution;
    CHECK_THROWS_AS(evolution.start("missing"), EvolutionException);
    CHECK_THROWS_WITH_AS(evolution.start("creature0_body"), "the creature has no motors", EvolutionException);

    buildSmallNetwork();
    evolution.fitness().clear();
    CHECK_THROWS_WITH_AS(evolution.start("creature0_body"), "there is no fitness function", EvolutionException);
    evolution.fitness().add(fitness<SkeletonSpreadFitness>());
    CHECK_THROWS_AS(evolution.start("creature0_body"), EvolutionException);
    CHECK_FALSE(evolution.active());
    CHECK_THROWS_AS(evolution.saveIndividual(), EvolutionException);

    evolution.fitness().clear();
    evolution.fitness().add(fitness<DistanceFitness>());
    evolution.start("creature0_body");
    CHECK(evolution.active());
    CHECK_THROWS_AS(evolution.start("creature0_body"), EvolutionException);
}

TEST_CASE("all individuals are measured under the same conditions")
{
    World world;
    EvolutionManager& evolution = world.evolution;
    buildSmallNetwork();

    // counts the steps, and remembers the start positions
    int updateCount = 0;
    evolution.fitness().clear();
    evolution.fitness().add(std::unique_ptr<FitnessFunction>(new CustomFitness("count", [&](const Creature&) { return static_cast<float>(++updateCount); })));
    const std::vector<Vec3> positions = world.positions();

    evolution.start("creature0_body");
    for (int individual = 0; individual < 4; ++individual)
    {
        CHECK(evolution.individual() == individual);
        CHECK(evolution.generation() == 0);
        CHECK(world.positions() == positions);
        for (int i = 0; i < 15; ++i)
        {
            CHECK(updateCount == individual * 10 + std::max(0, i - 5));
            world.step();
        }
        if (individual < 3) CHECK(evolution.population().fitness(individual) == doctest::Approx(individual * 10 + 5.5f));
    }

    CHECK(evolution.generation() == 1);
    CHECK(evolution.individual() == 0);
    REQUIRE(evolution.results().size() == 1);
    CHECK(evolution.results()[0].mBestFitness == doctest::Approx(35.5f));
    CHECK(evolution.results()[0].mAverageFitness == doctest::Approx(20.5f));
    CHECK(evolution.results()[0].mBestIndividual == 3);
}

TEST_CASE("the same seed leads to the same evolution")
{
    std::vector<float> fitness;
    for (int i = 0; i < 2; ++i)
    {
        World world;
        buildSmallNetwork();
        world.evolution.setSeed(7);
        world.evolution.start("creature0_body");
        world.evolve(2);
        for (const GenerationResult& result : world.evolution.results()) fitness.push_back(result.mAverageFitness);
    }
    REQUIRE(fitness.size() == 4);
    for (int i = 0; i < 2; ++i) CHECK(fitness[i] == fitness[i + 2]);
    CHECK(fitness[0] != fitness[1]);
}

TEST_CASE("creatures learn to move")
{
    // debug builds are about 100 times slower
#ifdef NDEBUG
    const size_t generationCount = 15;
    const float improvement = 1.3f;
#else
    const size_t generationCount = 2;
    const float improvement = 1.0f;
#endif

    for (bool newNetwork : { false, true })
    {
        CAPTURE(newNetwork);
        World world;
        EvolutionManager& evolution = world.evolution;
        evolution.settings().mPopulationSize = 6;
        evolution.settings().mOffsetSteps = 5;
        evolution.settings().mDurationSteps = 25;
        const Creature creature("creature0_body");

        if (newNetwork) evolution.start("creature0_body", Genotype::newNetwork(creature, evolution.random()), Population::Start::Random);
        else
        {
            buildSmallNetwork();
            evolution.start("creature0_body");
        }
        world.evolve(generationCount);

        const std::vector<GenerationResult>& results = evolution.results();
        for (size_t rI = 1; rI < results.size(); ++rI) CHECK_MESSAGE(results[rI].mBestFitness >= results[rI - 1].mBestFitness, "the best one is measured again, with the same result");
        CHECK(results.back().mBestFitness >= results.front().mBestFitness * improvement);
        CHECK(results.back().mAverageFitness >= results.front().mAverageFitness * improvement);

        // the creature keeps what it has learned
        const float bestFitness = std::max(results.back().mBestFitness, evolution.population().fitness(evolution.population().best()));
        evolution.stop();
        CHECK_FALSE(evolution.active());
        for (int i = 0; i < 5; ++i) world.body.update();
        const Vec3 start = creature.center();
        for (int i = 0; i < 25; ++i) world.body.update();
        CHECK((creature.center() - start).norm() == bestFitness);
    }
}

TEST_CASE("stopping in the middle of a generation keeps the best network so far")
{
    World world;
    EvolutionManager& evolution = world.evolution;
    buildSmallNetwork();

    // the later the better
    int updateCount = 0;
    evolution.fitness().clear();
    evolution.fitness().add(std::unique_ptr<FitnessFunction>(new CustomFitness("count", [&](const Creature&) { return static_cast<float>(++updateCount); })));
    evolution.start("creature0_body");
    world.evolve(1);
    for (int i = 0; i < 2 * 15 + 3; ++i) world.step(); // in the third individual

    const Genotype best = evolution.population().genotype(1);
    const Vec3 before = world.positions()[0];
    evolution.stop();
    CHECK(Genotype::existingNetwork(Creature("creature0_body")).connections().values() == best.connections().values());
    CHECK(world.positions()[0].isApprox(Vec3(0.1f, 0.2f, 0.0f)));
    evolution.stop(); // nothing happens
    evolution.update();
    CHECK(evolution.results().size() == 1);
}

TEST_CASE("the best network of the last generation is kept if the current one has not reached it yet")
{
    World world;
    EvolutionManager& evolution = world.evolution;
    buildSmallNetwork();

    // the later the worse
    int updateCount = 0;
    evolution.fitness().clear();
    evolution.fitness().add(std::unique_ptr<FitnessFunction>(new CustomFitness("count", [&](const Creature&) { return -static_cast<float>(++updateCount); })));
    evolution.start("creature0_body");
    const Genotype best = evolution.population().genotype(0);
    world.evolve(1);
    evolution.skipIndividual();
    for (int i = 0; i < 20; ++i) world.step(); // the second individual is now the best of this generation

    evolution.stop();
    CHECK(Genotype::existingNetwork(Creature("creature0_body")).connections().values() == best.connections().values());
}

TEST_CASE("the fitness can be measured from the beginning")
{
    World world;
    EvolutionManager& evolution = world.evolution;
    buildSmallNetwork();
    evolution.settings().mOffsetSteps = 0;
    evolution.start("creature0_body");
    const Vec3 start = Creature("creature0_body").center();
    for (int i = 0; i < 9; ++i) world.step();
    world.body.update();
    const float distance = (Creature("creature0_body").center() - start).norm();
    evolution.update();
    CHECK(evolution.individual() == 1);
    CHECK(evolution.population().fitness(0) == distance);
}

TEST_CASE("a creature that explodes gets the worst fitness")
{
    World world;
    EvolutionManager& evolution = world.evolution;
    buildSmallNetwork();
    evolution.start("creature0_body");

    world.step();
    MassPoint* point = world.body.bodySegment("creature0_body")->massPoint(0);
    SUBCASE("far away") { point->setPosition(Vec3(10.0f, 0.0f, 0.0f)); }
    SUBCASE("not a number") { point->setPosition(Vec3::Constant(std::numeric_limits<float>::quiet_NaN())); }
    SpringSimulation::get().update();
    evolution.update();

    CHECK_MESSAGE(evolution.individual() == 1, "ends immediately");
    CHECK(evolution.population().fitness(0) == Population::sWorstFitness);
    CHECK(world.positions()[0] == Vec3(0.1f, 0.2f, 0.0f));
    world.evolve(1);
    CHECK_MESSAGE(evolution.results()[0].mAverageFitness > 0.0f, "the next ones are not affected");
}

TEST_CASE("an individual can be skipped")
{
    World world;
    EvolutionManager& evolution = world.evolution;
    buildSmallNetwork();
    evolution.skipIndividual(); // nothing happens
    evolution.start("creature0_body");
    world.step();
    evolution.skipIndividual();
    CHECK(evolution.individual() == 1);
    CHECK(evolution.population().fitness(0) == Population::sWorstFitness);
    for (int i = 0; i < 3; ++i) evolution.skipIndividual();
    CHECK(evolution.generation() == 1);
}

TEST_CASE("an evolution ends if the creature disappears")
{
    World world;
    EvolutionManager& evolution = world.evolution;
    buildSmallNetwork();
    evolution.start("creature0_body");
    world.step();

    SUBCASE("the whole creature")
    {
        world.clear();
        world.step();
    }
    SUBCASE("the whole creature, and the user skips it")
    {
        world.clear();
        evolution.skipIndividual();
    }
    SUBCASE("a motor")
    {
        delete world.body.motorNeuron("creature0_arm1_dirMotor1");
        for (int i = 0; i < 20; ++i) world.step();
    }
    CHECK_FALSE(evolution.active());
    CHECK(evolution.error() != "");
}

TEST_CASE("the direction changes with each generation if this is wanted")
{
    World world;
    EvolutionManager& evolution = world.evolution;
    buildSmallNetwork();
    evolution.settings().mRandomDirection = true;
    const std::vector<Vec3> original = world.positions();

    evolution.start("creature0_body");
    const std::vector<Vec3> first = world.positions();
    evolution.skipIndividual();
    CHECK_MESSAGE(world.positions() == first, "the same for all individuals");
    for (int i = 0; i < 3; ++i) evolution.skipIndividual();
    const std::vector<Vec3> second = world.positions();

    CHECK((first[0] - original[0]).norm() > 0.01f);
    CHECK((second[0] - first[0]).norm() > 0.01f);
    evolution.stop();
    CHECK(world.positions() == original);
}

TEST_CASE("each individual can be tried out in several directions")
{
    World world;
    EvolutionManager& evolution = world.evolution;
    buildSmallNetwork();
    evolution.settings().mDirectionCount = 4;
    evolution.settings().mDirectionAxis = Vec3(0.0f, 2.0f, 0.0f);

    // the values of all directions are collected
    std::vector<float> values;
    std::vector<Vec3> directions;
    evolution.fitness().clear();
    evolution.fitness().add(fitness<CustomFitness>("test", [&](const Creature&)
    {
        values.push_back(static_cast<float>(values.size() * values.size()));
        return values.back();
    }));
    evolution.settings().mOffsetSteps = 0;
    evolution.settings().mDurationSteps = 1;
    const std::vector<Vec3> original = world.positions();

    evolution.start("creature0_body");
    for (int i = 0; i < 4; ++i)
    {
        CHECK(evolution.individual() == 0);
        CHECK(evolution.direction() == i);
        const std::vector<Vec3> positions = world.positions();
        directions.push_back(positions[1] - positions[0]);
        CHECK(directions.back().y() == doctest::Approx(original[1].y() - original[0].y()));
        world.step();
    }
    CHECK(evolution.individual() == 1);
    CHECK(evolution.direction() == 0);
    CHECK(evolution.population().fitness(0) == doctest::Approx((0.0f + 1.0f + 4.0f + 9.0f) / 4.0f));
    CHECK(directions[0].isApprox(original[1] - original[0], 1e-4f));
    for (int i = 0; i < 4; ++i) CHECK(std::abs(directions[i].dot(directions[(i + 1) % 4])) < 1e-6f); // 90 degrees
    CHECK(directions[2].isApprox(-directions[0], 1e-3f));

    world.step();
    evolution.skipIndividual(); // all its directions
    CHECK(evolution.individual() == 2);
    CHECK(evolution.direction() == 0);
    CHECK(evolution.population().fitness(1) == Population::sWorstFitness);

    world.step();
    evolution.stop();
    CHECK(world.positions() == original);
}

TEST_CASE("the skeleton moves in the same way for each individual")
{
    World world;
    world.body.addSkeletons(1);
    EvolutionManager& evolution = world.evolution;
    const Creature creature("creature0_body");
    NetworkBuilderSettings settings;
    settings.mHiddenNeurons = 3;
    settings.mInputNeurons = { Skeleton::neuronName(0, SkeletonJoint::LeftHand) };
    NetworkBuilder::build(creature, settings);
    for (int i = 0; i < 7; ++i) evolution.skeletonRecorder().record(skeletonPose(i % 3 == 0));

    // the state of this neuron must not be handed over to the next individual
    Neuron* hand = world.neural.neuron(Skeleton::neuronName(0, SkeletonJoint::LeftHand));
    hand->setGain(0.3f);
    hand->setFireThreshold(0.2f);
    hand->setRefractoryPeriod(100); // fires once per individual
    hand->setActivity(0.7f);
    hand->refresh();

    // all genotypes are equal, so their fitness must be equal, too
    Genotype genotype = Genotype::existingNetwork(creature);
    genotype.randomize(evolution.random());
    genotype.connections().configure("scale", 1.0f, 2.0f, 0.0f, 0.0f);
    genotype.connections().configure("delay", 9.0f, 9.0f, 0.0f, 0.0f);
    genotype.setMutationProbability(0.0f);
    evolution.start("creature0_body", genotype, Population::Start::Variations);
    CHECK(hand->activity() == 0.0f);
    bool fired = false;
    for (int i = 0; i < 3 * 15; ++i)
    {
        const int pose = (i % 15) % 7;
        CHECK(world.body.skeleton(0)->jointPosition(SkeletonJoint::LeftHand).isApprox(skeletonPose(pose % 3 == 0).position(SkeletonJoint::LeftHand)));
        world.step();
        fired = fired || !hand->outputConnections()[0]->signalQueue().empty();
        if (i % 15 == 13)
        {
            CHECK_MESSAGE(fired, "once in each individual");
            fired = false;
        }
    }
    CHECK(evolution.population().fitness(0) > 0.0f);
    CHECK(evolution.population().fitness(1) == evolution.population().fitness(0));
    CHECK(evolution.population().fitness(2) == evolution.population().fitness(0));
}

/// A new folder for each run, because several builds can be tested at the same time.
struct TemporaryFolder
{
    TemporaryFolder()
    : mName("./test_evolution_" + std::to_string(std::random_device()()))
    {
#ifdef _WIN32
        _mkdir(mName.c_str());
#else
        mkdir(mName.c_str(), 0777);
#endif
    }

    ~TemporaryFolder()
    {
        for (const std::string& file : mFiles) std::remove(file.c_str());
#ifdef _WIN32
        _rmdir(mName.c_str());
#else
        rmdir(mName.c_str());
#endif
    }

    /// Returns the whole path, and deletes the file at the end.
    std::string file(const std::string& pFileName)
    {
        mFiles.push_back(mName + "/" + pFileName);
        return mFiles.back();
    }

    std::string mName;
    std::vector<std::string> mFiles;
};

bool
fileExists(const std::string& pFileName)
{
    return static_cast<bool>(std::ifstream(pFileName));
}

TEST_CASE("each generation is saved, and an evolution can be continued")
{
    for (bool newNetwork : { false, true })
    {
        CAPTURE(newNetwork);
        World world;
        EvolutionManager& evolution = world.evolution;
        const Creature creature("creature0_body");
        buildSmallNetwork();
        TemporaryFolder folder;
        evolution.setFolder(folder.mName);
        if (newNetwork) evolution.start("creature0_body", Genotype::newNetwork(creature, evolution.random()), Population::Start::Random);
        else evolution.start("creature0_body");
        world.evolve(1);

        const std::string firstGeneration = folder.file("genotypes_generation0.json");
        const std::string secondGeneration = folder.file("genotypes_generation1.json");
        const std::string bestCreature = folder.file("Generation0_Phenotype" + std::to_string(evolution.results()[0].mBestIndividual) + ".json");
        const std::string handpicked = folder.file("Generation1_Phenotype0_Handpicked.json");
        CHECK(fileExists(firstGeneration));
        CHECK(fileExists(secondGeneration));
        CHECK(fileExists(bestCreature));
        CHECK(evolution.saveIndividual() == handpicked);
        CHECK(fileExists(handpicked));
        CHECK(evolution.error() == "");

        // the saved creature is at its original place, and moves like the best one
        const float bestFitness = evolution.results()[0].mBestFitness;
        const Genotype second = evolution.population().genotype(2);
        evolution.setFolder("");
        evolution.stop();
        world.clear();
        SerializeTools::get().restoreCreature(bestCreature);
        CHECK(world.positions()[0].isApprox(Vec3(0.1f, 0.2f, 0.0f)));
        for (int i = 0; i < 5; ++i) world.body.update();
        const Vec3 start = Creature("creature0_body").center();
        for (int i = 0; i < 10; ++i) world.body.update();
        CHECK((Creature("creature0_body").center() - start).norm() == doctest::Approx(bestFitness).epsilon(0.02));

        evolution.settings().mPopulationSize = 99;
        evolution.settings().mDurationSteps = 1;
        world.clear();
        SerializeTools::get().restoreCreature(bestCreature);
        CHECK_THROWS_AS(evolution.resume("missing", secondGeneration), EvolutionException);
        CHECK_MESSAGE(evolution.settings().mPopulationSize == 99, "a failed attempt changes nothing");
        CHECK_THROWS_AS(evolution.resume("creature0_body", bestCreature), SerializeException); // a creature

        evolution.resume("creature0_body", secondGeneration);
        CHECK(evolution.generation() == 1);
        CHECK(evolution.settings().mPopulationSize == 4);
        CHECK(evolution.settings().mDurationSteps == 10);
        CHECK(evolution.population().genotype(2).connections().values() == second.connections().values());
        world.evolve(1);
        CHECK(evolution.generation() == 2);
        CHECK(evolution.results()[0].mBestFitness == doctest::Approx(std::max(bestFitness, evolution.results()[0].mBestFitness)).epsilon(0.02));
    }
}

TEST_CASE("the evolution continues if files can't be saved")
{
    World world;
    EvolutionManager& evolution = world.evolution;
    buildSmallNetwork();
    evolution.setFolder("missing folder");
    evolution.start("creature0_body");
    CHECK(evolution.active());
    CHECK(evolution.error().find("missing folder") != std::string::npos);
    world.evolve(1);
    CHECK(evolution.active());
    CHECK_THROWS_AS(evolution.saveIndividual(), SerializeException);
}

TEST_CASE("creatures evolve in planar space")
{
    World world;
    SpringSimulation::get().setSpace(SimulationSpace::Planar);
    buildSmallNetwork();
    world.evolution.start("creature0_body");
    world.evolve(2);
    CHECK(world.evolution.results()[1].mBestFitness > 0.0f);
    for (const Vec3& position : world.positions()) CHECK(position.z() == 0.0f);
}

}
