/** \file test_angle_motors.cpp
*   Motors and sensors for the angles of angled springs.
*/

#include "doctest.h"
#include "dab_pl_evo_creature.h"
#include "dab_pl_evo_genotype.h"
#include "dab_pl_evo_manager.h"
#include "dab_pl_evo_movement_fitness.h"
#include "dab_pl_evo_network_builder.h"
#include "dab_pl_evo_phenotype.h"
#include "dab_pl_evo_random.h"
#include "dab_pl_serialize_tools.h"
#include "dab_pl_sim_angle_motor.h"
#include "dab_pl_sim_angle_sensor.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_dir_motor.h"
#include "dab_pl_sim_dir_sensor.h"
#include "dab_pl_sim_neural_simulation.h"
#include "dab_pl_sim_neuron.h"
#include "dab_pl_sim_spring_simulation.h"

#include <cmath>
#include <memory>
#include <string>

using namespace dab::pl;

namespace
{

typedef Vectorf<3> Vec3;

/// A trunk with four springs, and two legs with two springs, which point down unless the creature is flat.
struct World
{
    explicit World(SpringType pType = SpringType::Angled, bool pFlat = false)
    : body(BodySimulation::get())
    {
        clear();
        body.setSpringSimStepCount(10);
        BodySegment::configureSpringType(pType);
        const float down = pFlat ? 0.0f : -0.02f;
        trunk = new BodySegment("creature0_trunk", Vec3::Zero(), Vec3(0.03f, 0, 0), 1.0f, 1.0f);
        for (int i = 0; i < 3; ++i) trunk->extend(Vec3(0.03f, 0, 0));
        for (float side : { 1.0f, -1.0f })
        {
            BodySegment* leg = new BodySegment(side > 0.0f ? "creature0_left" : "creature0_right", trunk, 2, Vec3(0, side * 0.02f, down), 1.0f, 1.0f);
            leg->extend(Vec3(0.03f, 0, 0));
        }
    }

    ~World()
    {
        clear();
        CHECK(body.motorNeurons().empty());
        CHECK(body.sensorNeurons().empty());
    }

    void clear()
    {
        body.removeBodySegments();
        for (Neuron* neuron : NeuralSimulation::get().neurons("")) delete neuron;
    }

    static Neuron* addNeuron(const std::string& pName, float pActivity) { return new Neuron(pName, pActivity, 0.0f, 1.0f, 0.0f, 0.0f, 10.0f, 0.0f, 0); }

    AngleSpring* spring(int pIndex) { return dynamic_cast<AngleSpring*>(trunk->spring(pIndex)); }

    size_t angleMotorCount() const
    {
        size_t count = 0;
        for (const MotorNeuron* motor : body.motorNeurons()) count += dynamic_cast<const AngleMotor*>(motor) != nullptr ? 1 : 0;
        return count;
    }

    BodySimulation& body;
    BodySegment* trunk;
};

} // namespace

TEST_SUITE("Angle motors and sensors")
{

TEST_CASE("an angle motor sets the rest angles, and the spring follows")
{
    World world;
    world.addNeuron("neuron", 0.75f);
    AngleMotor* motor = new AngleMotor("motor", "neuron", "creature0_trunk", 3);

    world.spring(3)->setRestAngles(Vec3(0.1f, 0.2f, 0.0f));
    motor->update();
    CHECK_MESSAGE(world.spring(3)->restAngles().isApprox(Vec3(0.1f, 0.2f, 0.0f)), "no range yet");

    motor->setMinAngles(Vec3(-0.8f, 0.0f, -1.0f));
    motor->setMaxAngles(Vec3(0.8f, 0.0f, 1.0f));
    motor->setEffectScale(0.5f);
    motor->update();
    CHECK(world.spring(3)->restAngles().isApprox(Vec3(0.25f, 0.2f, 0.25f), 1e-4f)); // does not control angle 2
    motor->setEffectScale(1.0f);
    motor->update();
    CHECK(world.spring(3)->restAngles().isApprox(Vec3(0.4f, 0.2f, 0.5f), 1e-4f));

    for (int i = 0; i < 500; ++i) world.body.update();
    CHECK((world.spring(3)->angles() - Vec3(0.4f, 0.2f, 0.5f)).norm() < 0.02f);
    CHECK(world.spring(3)->relAngles().norm() < 0.02f);
    CHECK(world.spring(2)->angles().norm() < 0.02f);
}

TEST_CASE("an angle motor turns the short way")
{
    World world;
    world.addNeuron("neuron", 1.0f);
    AngleMotor* motor = new AngleMotor("motor", "neuron", "creature0_trunk", 3);
    motor->setMaxAngles(Vec3(3.3f, 0.0f, 3.3f));
    motor->setEffectScale(0.5f);
    world.spring(3)->setRestAngles(Vec3(-3.1f, 0.0f, -3.1f));
    motor->update();
    const Vec3 restAngles = world.spring(3)->restAngles();
    CHECK(std::abs(MathTools::wrapAngle(restAngles[0] - 3.2416f)) < 1e-3f); // between 3.3 and 2 pi - 3.1
    CHECK(std::abs(MathTools::wrapAngle(restAngles[2] - 3.2416f)) < 1e-3f);
}

TEST_CASE("an angle sensor measures how far the angles are from the rest angles")
{
    World world;
    Neuron* neuron = world.addNeuron("neuron", 0.0f);
    AngleSensor* sensor = new AngleSensor("sensor", "neuron", "creature0_trunk", 2);

    const auto activity = [&]
    {
        world.body.updateSensors();
        neuron->refresh();
        return neuron->activity();
    };

    for (int a = 0; a < 3; ++a)
    {
        CAPTURE(a);
        sensor->setMinAngles(-Vec3::Unit(a));
        sensor->setMaxAngles(Vec3::Unit(a));
        world.spring(2)->setRestAngles(Vec3::Zero());
        CHECK(activity() == doctest::Approx(0.5f).epsilon(1e-3));
        world.spring(2)->setRestAngles(0.5f * Vec3::Unit(a)); // rest state minus current state, as for the other sensors
        CHECK(activity() == doctest::Approx(0.75f).epsilon(1e-3));
        world.spring(2)->setRestAngles(0.5f * Vec3::Unit((a + 1) % 3));
        CHECK(activity() == doctest::Approx(0.5f).epsilon(0.05));
    }

    // added up
    sensor->setMinAngles(Vec3::Zero());
    sensor->setMaxAngles(Vec3::Ones());
    world.spring(2)->setRestAngles(Vec3(0.2f, 0.0f, 0.3f));
    CHECK(activity() == doctest::Approx(0.5f).epsilon(0.01));
}

TEST_CASE("directed springs ignore angle motors and sensors")
{
    World world(SpringType::Directed);
    Neuron* neuron = world.addNeuron("neuron", 0.7f);
    const Vec3 restDir = world.trunk->spring(2)->restDir();
    AngleMotor* motor = new AngleMotor("motor", "neuron", "creature0_trunk", 2);
    motor->setMaxAngles(Vec3::Ones());
    AngleSensor* sensor = new AngleSensor("sensor", "neuron", "creature0_trunk", 2);
    sensor->setMaxAngles(Vec3::Ones());

    motor->update();
    sensor->update();
    neuron->refresh();
    CHECK(neuron->activity() == 0.7f);
    CHECK(world.trunk->spring(2)->restDir() == restDir);
}

TEST_CASE("files contain angle motors and sensors")
{
    World world;
    world.addNeuron("creature0_neuron", 0.2f);
    AngleMotor* motor = new AngleMotor("creature0_motor", "creature0_neuron", "creature0_trunk", 2);
    motor->setMinAngles(Vec3(-0.3f, 0.1f, -0.2f));
    motor->setMaxAngles(Vec3(0.4f, 0.2f, 0.7f));
    AngleSensor* sensor = new AngleSensor("creature0_sensor", "creature0_neuron", "creature0_left", 1);
    sensor->setMinAngles(Vec3(-0.5f, 0.0f, 0.1f));
    sensor->setMaxAngles(Vec3(0.6f, 0.3f, 0.8f));

    const std::string file = SerializeTools::get().serializeSimulation();
    world.clear();
    SerializeTools::get().deserializeSimulation(file);

    const AngleMotor* newMotor = dynamic_cast<const AngleMotor*>(world.body.motorNeuron("creature0_motor"));
    REQUIRE(newMotor != nullptr);
    CHECK(newMotor->minAngles() == Vec3(-0.3f, 0.1f, -0.2f));
    CHECK(newMotor->maxAngles() == Vec3(0.4f, 0.2f, 0.7f));
    const AngleSensor* newSensor = dynamic_cast<const AngleSensor*>(world.body.sensorNeuron("creature0_sensor"));
    REQUIRE(newSensor != nullptr);
    CHECK(newSensor->segment()->name() == "creature0_left");
    CHECK(newSensor->minAngles() == Vec3(-0.5f, 0.0f, 0.1f));
    CHECK(newSensor->maxAngles() == Vec3(0.6f, 0.3f, 0.8f));
}

TEST_CASE("new networks use the motors and sensors that fit the springs")
{
    SpringType type = SpringType::Angled;
    bool flat = false;
    SUBCASE("angled springs") {}
    SUBCASE("flat creature") { flat = true; }
    SUBCASE("directed springs") { type = SpringType::Directed; }
    const bool angled = type == SpringType::Angled;

    World world(type, flat);
    const Creature creature("creature0_trunk");
    NetworkBuilder::build(creature);
    CHECK(world.angleMotorCount() == (angled ? 8 : 0));
    CHECK(creature.sensors().size() == 8);
    CHECK(creature.motors().size() == 16); // with length motors
    CHECK((world.body.motorNeuron("creature0_trunk_dirMotor1") == nullptr) == angled);
    CHECK((world.body.sensorNeuron("creature0_trunk_dirSensor1") == nullptr) == angled);

    if (!angled) return;
    const AngleMotor* motor = dynamic_cast<const AngleMotor*>(world.body.motorNeuron("creature0_left_angleMotor0"));
    REQUIRE(motor != nullptr);
    const Vec3 center = 0.5f * (motor->minAngles() + motor->maxAngles());
    CHECK((center - Vec3(1.5707963f, flat ? 0.0f : -0.7853982f, 0.0f)).norm() < 1e-4f);
    CHECK((motor->maxAngles() - center).isApprox(flat ? Vec3(0.6f, 0.0f, 0.0f) : Vec3(0.6f, 0.6f, 0.0f), 1e-4f)); // no twist at the beginning

    NetworkBuilderSettings settings;
    settings.mTwistRange = 0.3f;
    NetworkBuilder::build(creature, settings);
    motor = dynamic_cast<const AngleMotor*>(world.body.motorNeuron("creature0_left_angleMotor0"));
    REQUIRE(motor != nullptr);
    CHECK(motor->maxAngles()[2] - motor->minAngles()[2] == doctest::Approx(flat ? 0.0f : 0.6f));
}

TEST_CASE("the angle ranges evolve relative to the rest angles")
{
    bool flat = false;
    SUBCASE("in three dimensions") {}
    SUBCASE("flat creature") { flat = true; }

    World world(SpringType::Angled, flat);
    const Creature creature("creature0_trunk");
    NetworkBuilder::build(creature);
    Genotype genotype = Genotype::existingNetwork(creature);
    REQUIRE(genotype.motors().geneCount() == creature.motors().size());
    REQUIRE(genotype.sensors().geneCount() == creature.sensors().size());

    AngleMotor* motor = dynamic_cast<AngleMotor*>(world.body.motorNeuron("creature0_left_angleMotor0"));
    REQUIRE(motor != nullptr);
    const Vec3 before = motor->maxAngles();
    // the rest angles of the moment do not matter
    dynamic_cast<AngleSpring*>(world.body.bodySegment("creature0_left")->spring(0))->setRestAngles(Vec3(0.3f, 0.0f, 0.0f));
    Phenotype(creature).build(genotype);
    CHECK_MESSAGE(motor->maxAngles().isApprox(before, 1e-4f), "nothing changes without a mutation");

    RandomGenerator random(1);
    genotype.setMutationProbability(1.0f);
    genotype.mutate(random);
    Phenotype(creature).build(genotype);
    CHECK(std::abs(motor->maxAngles()[0] - before[0]) > 1e-4f);
    CHECK((std::abs(motor->maxAngles()[1] - before[1]) > 1e-4f) == !flat);
    CHECK((std::abs(motor->maxAngles()[2] - before[2]) > 1e-4f) == !flat);
}

TEST_CASE("evolution places the motors and sensors that fit the springs")
{
    World world;
    world.trunk->setSpringType(SpringType::Directed);
    for (int i = 0; i < 6; ++i) world.trunk->extend(Vec3(0.03f, 0, 0)); // mixed

    const Creature creature("creature0_trunk");
    RandomGenerator random(1);
    int counts[2] = { 0, 0 };
    for (int i = 0; i < 10; ++i)
    {
        Phenotype(creature).build(Genotype::newNetwork(creature, random));
        for (const MotorNeuron* motor : world.body.motorNeurons())
        {
            const bool angled = motor->spring()->type() == SpringType::Angled;
            CHECK((dynamic_cast<const AngleMotor*>(motor) != nullptr) == angled);
            CHECK((dynamic_cast<const DirMotor*>(motor) != nullptr) == !angled);
            ++counts[angled ? 1 : 0];
        }
        for (const SensorNeuron* sensor : world.body.sensorNeurons())
        {
            if (sensor->spring()->type() == SpringType::Angled) CHECK(dynamic_cast<const DirSensor*>(sensor) == nullptr);
            else CHECK(dynamic_cast<const AngleSensor*>(sensor) == nullptr);
        }
    }
    CHECK(counts[0] > 0);
    CHECK(counts[1] > 0);
}

TEST_CASE("the original angles come back for each individual")
{
    World world;
    EvolutionManager::destroy();
    EvolutionManager& evolution = EvolutionManager::get();
    evolution.settings().mPopulationSize = 4;
    evolution.settings().mOffsetSteps = 5;
    evolution.settings().mDurationSteps = 20;
    evolution.setSeed(1);
    evolution.fitness().add(std::unique_ptr<FitnessFunction>(new DistanceFitness()));
    NetworkBuilderSettings settings;
    settings.mTwistRange = 0.6f;
    NetworkBuilder::build(Creature("creature0_trunk"), settings);
    evolution.start("creature0_trunk");

    bool twisted = false;
    for (int i = 0; i < 10000 && evolution.active() && evolution.results().size() < 2; ++i)
    {
        world.body.update();
        twisted = twisted || std::abs(world.spring(2)->twist()) > 0.05f;
        evolution.update();
    }
    CHECK(twisted);
    CHECK(evolution.results().size() == 2);
    evolution.stop();
    CHECK(world.spring(2)->angles().norm() < 1e-3f);
    EvolutionManager::destroy();
}

} // TEST_SUITE
