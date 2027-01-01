/** \file test_motors_and_sensors.cpp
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
#include <sstream>
#include <string>
#include <vector>

using namespace dab::pl;
using spring_test::Vec3;

namespace
{

/// A straight body segment with three springs of length 1, and a neuron without activity of its own.
struct Creature
{
    Creature()
    : body(BodySimulation::get())
    , neurons(NeuralSimulation::get())
    , segment(new BodySegment("segment", Vec3::Zero()))
    , neuron(addNeuron("neuron"))
    {
        for (int i = 0; i < 3; ++i) segment->extend(Vec3(1, 0, 0));
    }

    /// Everything belongs to global simulations, and has to be gone after each test.
    ~Creature()
    {
        body.removeBodySegments();
        body.removeSensorNeurons();
        while (!neurons.neurons().empty()) delete neurons.neurons().back();

        CHECK(body.bodySegments().empty());
        CHECK(body.motorNeurons().empty());
        CHECK(body.sensorNeurons().empty());
        CHECK(SpringSimulation::get().springs().empty());
    }

    static Neuron* addNeuron(const std::string& pName, float pActivity = 0.0f)
    {
        return new Neuron(pName, pActivity, 0.0f, 1.0f, 0.0f, 0.0f, 10.0f, 0.0f, 0);
    }

    void setActivity(float pActivity)
    {
        neuron->setActivity(pActivity);
        neuron->refresh();
    }

    float sensedActivity()
    {
        body.updateSensors();
        neuron->refresh();
        return neuron->activity();
    }

    DirMotor* addDirMotor(const Vec3& pMinDir, const Vec3& pMaxDir)
    {
        DirMotor* motor = new DirMotor("motor", "neuron", "segment", 1);
        motor->setMinDirection(pMinDir);
        motor->setMaxDirection(pMaxDir);
        return motor;
    }

    LengthMotor* addLengthMotor(float pMinLength, float pMaxLength)
    {
        LengthMotor* motor = new LengthMotor("motor", "neuron", "segment", 1);
        motor->setMinLength(pMinLength);
        motor->setMaxLength(pMaxLength);
        return motor;
    }

    BodySimulation& body;
    NeuralSimulation& neurons;
    BodySegment* segment;
    Neuron* neuron;
};

bool
near(const Vec3& pVector1, const Vec3& pVector2)
{
    return (pVector1 - pVector2).norm() < 1e-5f;
}

template<typename Type>
bool
contains(const std::vector<Type*>& pObjects, const Type* pObject)
{
    return std::find(pObjects.begin(), pObjects.end(), pObject) != pObjects.end();
}

} // namespace

TEST_SUITE("Motors")
{

TEST_CASE("a length motor sets the length of its spring")
{
    Creature creature;
    creature.addLengthMotor(1.0f, 3.0f);
    const DirSpring* spring = creature.segment->spring(1);

    SUBCASE("no activity") { creature.setActivity(0.0f); creature.body.updateMotors(); CHECK(spring->restLength() == 1.0f); }
    SUBCASE("some") { creature.setActivity(0.25f); creature.body.updateMotors(); CHECK(spring->restLength() == 1.5f); }
    SUBCASE("full") { creature.setActivity(1.0f); creature.body.updateMotors(); CHECK(spring->restLength() == 3.0f); }
    SUBCASE("too high") { creature.setActivity(5.0f); creature.body.updateMotors(); CHECK(spring->restLength() == 3.0f); }
    SUBCASE("too low") { creature.setActivity(-5.0f); creature.body.updateMotors(); CHECK(spring->restLength() == 1.0f); }

    CHECK(creature.segment->spring(0)->restLength() == 1.0f);
    CHECK(creature.segment->spring(2)->restLength() == 1.0f);
}

TEST_CASE("the range of neural activity can be changed")
{
    Creature creature;
    LengthMotor* motor = creature.addLengthMotor(1.0f, 3.0f);
    creature.setActivity(0.5f);

    SUBCASE("range")
    {
        motor->setMinNeuralActivity(0.25f);
        motor->setMaxNeuralActivity(0.75f);
        CHECK(motor->activity() == 0.5f);
        creature.setActivity(1.0f);
        CHECK(motor->activity() == 1.5f); // not limited
    }
    SUBCASE("reversed")
    {
        motor->setMinNeuralActivity(1.0f);
        motor->setMaxNeuralActivity(0.0f);
        creature.setActivity(0.25f);
        motor->update();
        CHECK(creature.segment->spring(1)->restLength() == 2.5f);
    }
    SUBCASE("a range of zero works like a switch")
    {
        motor->setMinNeuralActivity(0.5f);
        motor->setMaxNeuralActivity(0.5f);
        motor->update();
        CHECK(creature.segment->spring(1)->restLength() == 3.0f);
        creature.setActivity(0.4f);
        motor->update();
        CHECK(creature.segment->spring(1)->restLength() == 1.0f);
    }
}

TEST_CASE("original behaviour: the effect scale makes motors slower, not weaker")
{
    Creature creature;
    LengthMotor* motor = creature.addLengthMotor(1.0f, 3.0f);
    creature.setActivity(1.0f);
    const DirSpring* spring = creature.segment->spring(1);

    motor->setEffectScale(0.0f);
    motor->update();
    CHECK(spring->restLength() == 1.0f);

    motor->setEffectScale(0.5f);
    motor->update();
    CHECK(spring->restLength() == 2.0f);
    motor->update();
    CHECK(spring->restLength() == 2.5f);
    for (int i = 0; i < 50; ++i) motor->update();
    CHECK(spring->restLength() == doctest::Approx(3.0f));
}

TEST_CASE("a direction motor sets the rest direction of its spring")
{
    Creature creature;
    const DirSpring* spring = creature.segment->spring(1);

    SUBCASE("all components")
    {
        creature.addDirMotor(Vec3(1, -1, -1), Vec3(0, 1, 1));
        creature.setActivity(1.0f);
        creature.body.updateMotors();
        CHECK(near(spring->restDir(), Vec3(0, 1, 1).normalized()));
        creature.setActivity(0.0f);
        creature.body.updateMotors();
        CHECK(near(spring->restDir(), Vec3(1, -1, -1).normalized()));
    }
    SUBCASE("components without a range are kept")
    {
        creature.addDirMotor(Vec3(0, -1, 0), Vec3(0, 1, 0));
        creature.setActivity(1.0f);
        creature.body.updateMotors();
        CHECK(near(spring->restDir(), Vec3(1, 1, 0).normalized()));
    }
    SUBCASE("effect scale")
    {
        creature.addDirMotor(Vec3(0, -1, 0), Vec3(0, 1, 0))->setEffectScale(0.5f);
        creature.setActivity(1.0f);
        creature.body.updateMotors();
        CHECK(near(spring->restDir(), Vec3(1, 0.5f, 0).normalized()));
    }
    SUBCASE("without any range there is no effect")
    {
        creature.addDirMotor(Vec3::Zero(), Vec3::Zero());
        creature.body.updateMotors();
        CHECK(near(spring->restDir(), Vec3(1, 0, 0)));
    }
    SUBCASE("halfway between opposite directions, the last direction is kept")
    {
        creature.addDirMotor(Vec3(-1, 0, 0), Vec3(1, 0, 0));
        creature.setActivity(0.5f);
        creature.body.updateMotors();
        CHECK(near(spring->restDir(), Vec3(1, 0, 0)));
    }
}

}

TEST_SUITE("Sensors")
{

TEST_CASE("a length sensor measures how much a spring is compressed")
{
    Creature creature;
    LengthSensor* sensor = new LengthSensor("sensor", "neuron", "segment", 1);
    sensor->setMinLength(0.0f);
    sensor->setMaxLength(1.0f);
    DirSpring* spring = creature.segment->spring(1); // its length is 1

    spring->setRestLength(1.25f);
    CHECK(creature.sensedActivity() == 0.25f);
    CHECK(sensor->activity() == 0.25f);
    spring->setRestLength(3.0f);
    CHECK(creature.sensedActivity() == 1.0f);
    spring->setRestLength(0.5f);
    CHECK(creature.sensedActivity() == 0.0f);

    creature.neuron->setMinActivity(-2.0f); // uses the range of the neuron
    creature.neuron->setMaxActivity(2.0f);
    spring->setRestLength(1.25f);
    CHECK(creature.sensedActivity() == -1.0f);

    sensor->setMaxLength(0.0f); // no range, no effect
    spring->setRestLength(3.0f);
    CHECK(creature.sensedActivity() == -1.0f);
}

TEST_CASE("a direction sensor measures the difference to the rest direction")
{
    Creature creature;
    DirSensor* sensor = new DirSensor("sensor", "neuron", "segment", 1);
    DirSpring* spring = creature.segment->spring(1); // points to +X, as the spring before
    sensor->setMaxDirection(Vec3(0, 2, 0));

    SUBCASE("one component")
    {
        spring->setRestDir(Vec3(0, 1, 0));
        CHECK(creature.sensedActivity() == doctest::Approx(0.5f));
        spring->setRestDir(Vec3(0, -1, 0));
        CHECK(creature.sensedActivity() == doctest::Approx(0.0f));
    }
    SUBCASE("components are added up, and limited")
    {
        sensor->setMaxDirection(Vec3(0, 2, 2));
        spring->setRestDir(Vec3(0, 1, 1));
        CHECK(creature.sensedActivity() == doctest::Approx(std::sqrt(0.5f)));
        sensor->setMaxDirection(Vec3(0, 0.1f, 0.1f));
        CHECK(creature.sensedActivity() == doctest::Approx(1.0f));
    }
    SUBCASE("effect scale")
    {
        sensor->setEffectScale(0.5f);
        spring->setRestDir(Vec3(0, 1, 0));
        CHECK(creature.sensedActivity() == doctest::Approx(0.25f));
        CHECK(creature.sensedActivity() == doctest::Approx(0.375f));
    }
    SUBCASE("original behaviour: without a range the activity is set to the minimum")
    {
        sensor->setMaxDirection(Vec3::Zero());
        creature.setActivity(0.7f);
        CHECK(creature.sensedActivity() == 0.0f);
    }
}

TEST_CASE("original behaviour: sensors take effect one step later, and replace other signals")
{
    Creature creature;
    LengthSensor* sensor = new LengthSensor("sensor", "neuron", "segment", 1);
    sensor->setMaxLength(1.0f);
    creature.segment->spring(1)->setRestLength(1.5f);

    creature.neuron->addActivity(0.3f); // a signal from another neuron
    creature.body.updateSensors();
    CHECK(creature.neuron->activity() == 0.0f);
    creature.neurons.update();
    CHECK(creature.neuron->activity() == 0.5f);
}

TEST_CASE("original behaviour: a sensor updates its neuron a second time in each step")
{
    Creature creature;
    creature.neuron->setGain(0.1f);
    LengthSensor* sensor = new LengthSensor("sensor", "neuron", "segment", 1);
    sensor->setMaxLength(1.0f);
    creature.segment->spring(1)->setRestLength(1.5f);

    CHECK(creature.sensedActivity() == doctest::Approx(0.6f));
}

TEST_CASE("a sensor can use a spring that is not part of a segment")
{
    Creature creature;
    DirSpring* spring = new DirSpring(new MassPoint(1.0f, Vec3::Zero()), new MassPoint(1.0f, Vec3(1, 0, 0)));
    {
        DirSensor sensor("Skeleton0_sensor", creature.neuron, spring);
        sensor.setMaxDirection(Vec3(0, 2, 0));
        spring->setRestDir(Vec3(0, 1, 0));

        CHECK(sensor.segment() == nullptr);
        CHECK(creature.body.sensorNeuron("Skeleton0_sensor") == &sensor);
        CHECK(creature.sensedActivity() == doctest::Approx(0.5f));

        creature.body.removeSensorNeurons(); // not those of skeletons
        CHECK(creature.body.sensorNeurons().size() == 1);
    }
    CHECK(creature.body.sensorNeurons().empty());
    delete spring;
}

TEST_CASE("sensors, neurons and motors form a loop")
{
    Creature creature;
    LengthSensor* sensor = new LengthSensor("sensor", "neuron", "segment", 0);
    sensor->setMaxLength(1.0f);
    Neuron* output = new Neuron("output", 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 10.0f, 0.0f, 0);
    creature.neuron->setFireThreshold(0.5f);
    creature.neuron->connect(output, 1.0f, 0);
    LengthMotor* motor = new LengthMotor("motor", "output", "segment", 2);
    motor->setMinLength(1.0f);
    motor->setMaxLength(2.0f);

    const auto step = [&]
    {
        creature.neurons.update();
        creature.body.updateSensors();
        creature.body.updateMotors();
    };

    for (int i = 0; i < 10; ++i) step();
    CHECK(creature.segment->spring(2)->restLength() == 1.0f);
    creature.segment->spring(0)->setRestLength(1.8f); // compressed
    for (int i = 0; i < 10; ++i) step();
    CHECK(creature.segment->spring(2)->restLength() > 1.5f);
}

}

TEST_SUITE("BodySimulation")
{

TEST_CASE("segments, motors and sensors can be found by name")
{
    Creature creature;
    BodySegment* other = new BodySegment("creature1_segment0", Vec3::Zero());
    LengthMotor* motor = new LengthMotor("creature1_motor0", "neuron", "segment", 0);
    LengthSensor* sensor = new LengthSensor("creature1_sensor0", "neuron", "segment", 2);

    CHECK(creature.body.bodySegment("creature1_segment0") == other);
    CHECK(creature.body.bodySegment(0u) == creature.segment);
    CHECK(creature.body.bodySegment(2u) == nullptr);
    CHECK(creature.body.bodySegmentIndex("creature1_segment0") == 1);
    CHECK(creature.body.bodySegmentIndex("nothing") == -1);
    CHECK(creature.body.bodySegments("segment").size() == 2);
    CHECK(creature.body.bodySegments("^creature[0-9]+_").size() == 1);
    CHECK(creature.body.bodySegments("[").empty()); // invalid pattern

    CHECK(creature.body.motorNeuron("creature1_motor0") == motor);
    CHECK(creature.body.motorNeuron("creature1_sensor0") == nullptr);
    CHECK(creature.body.motorNeurons("creature1") == std::vector<MotorNeuron*>{ motor });
    CHECK(creature.body.sensorNeuron("creature1_sensor0") == sensor);
    CHECK(creature.body.sensorNeurons("creature1") == std::vector<SensorNeuron*>{ sensor });

    CHECK(motor->segment() == creature.segment);
    CHECK(motor->neuron() == creature.neuron);
    CHECK(motor->spring() == creature.segment->spring(0));
    CHECK(creature.segment->motorNeurons() == std::vector<MotorNeuron*>{ motor });
    CHECK(creature.segment->sensorNeurons() == std::vector<SensorNeuron*>{ sensor });
}

TEST_CASE("objects with the same name don't replace each other")
{
    Creature creature;
    LengthMotor* motor1 = new LengthMotor("motor", "neuron", "segment", 0);
    LengthMotor* motor2 = new LengthMotor("motor", "neuron", "segment", 1);
    CHECK(creature.body.motorNeuron("motor") == motor1);
    delete motor2;
    CHECK(creature.body.motorNeuron("motor") == motor1);
}

TEST_CASE("motors and sensors without a neuron, segment or spring do nothing")
{
    Creature creature;
    for (const char* neuron : { "neuron", "nothing" })
    {
        for (const char* segment : { "segment", "nothing" })
        {
            for (unsigned int spring : { 0u, 3u })
            {
                if (std::string(neuron) == "neuron" && std::string(segment) == "segment" && spring == 0) continue;

                DirMotor* dirMotor = new DirMotor("a", neuron, segment, spring);
                dirMotor->setMaxDirection(Vec3(0, 1, 0));
                LengthMotor* lengthMotor = new LengthMotor("b", neuron, segment, spring);
                lengthMotor->setMaxLength(5.0f);
                DirSensor* dirSensor = new DirSensor("c", neuron, segment, spring);
                dirSensor->setMinDirection(Vec3(-9, -9, -9));
                LengthSensor* lengthSensor = new LengthSensor("d", neuron, segment, spring);
                lengthSensor->setMinLength(-9.0f);

                CHECK(std::string(*dirMotor).find("DirMotor") == 0);
                CHECK(std::string(*lengthSensor).find("LengthSensor") == 0);
                CHECK(dirMotor->activity() == 0.0f);
                CHECK(dirSensor->activity() == 0.0f);
            }
        }
    }
    creature.body.updateSensors();
    creature.body.updateMotors();

    CHECK(creature.sensedActivity() == 0.0f);
    CHECK(creature.segment->spring(0)->restLength() == 1.0f);
    CHECK(near(creature.segment->spring(0)->restDir(), Vec3(1, 0, 0)));
    creature.body.removeMotorNeurons();
    creature.body.removeSensorNeurons();
}

TEST_CASE("motors and sensors can be printed")
{
    Creature creature;
    std::ostringstream stream;
    stream << *creature.addDirMotor(Vec3(0, 0, 0), Vec3(0, 0.5f, 0));
    CHECK(stream.str().find("DirMotor") == 0);
    CHECK(stream.str().find("neuron : neuron\n") != std::string::npos);
    CHECK(stream.str().find("0.5") != std::string::npos);
}

TEST_CASE("motors and sensors are deleted together with")
{
    Creature creature;
    Creature::addNeuron("other");
    new DirMotor("motor1", "neuron", "segment", 2);
    new LengthMotor("motor2", "neuron", "segment", 2);
    new LengthMotor("keep", "other", "segment", 0);
    new DirSensor("sensor1", "neuron", "segment", 2);
    new LengthSensor("sensor2", "neuron", "segment", 2);
    new LengthSensor("keep", "other", "segment", 0);

    SUBCASE("their neuron")
    {
        delete creature.neuron;
        creature.neuron = creature.neurons.neuron("other");
    }
    SUBCASE("their spring") { creature.segment->shorten(); }

    SUBCASE("their segment")
    {
        creature.body.removeBodySegments();
        CHECK(creature.body.motorNeurons().empty());
        CHECK(creature.body.sensorNeurons().empty());
        return;
    }

    REQUIRE(creature.body.motorNeurons().size() == 1);
    REQUIRE(creature.body.sensorNeurons().size() == 1);
    CHECK(creature.body.motorNeurons()[0]->name() == "keep");
    CHECK(creature.body.sensorNeurons()[0]->name() == "keep");
    CHECK(creature.segment->motorNeurons().size() == 1);
    CHECK(creature.segment->sensorNeurons().size() == 1);
}

TEST_CASE("motors and sensors stay with their spring when segments are split and joined")
{
    Creature creature;
    MotorNeuron* motor0 = new LengthMotor("motor0", "neuron", "segment", 0);
    MotorNeuron* motor2 = new LengthMotor("motor2", "neuron", "segment", 2);
    SensorNeuron* sensor0 = new LengthSensor("sensor0", "neuron", "segment", 0);
    SensorNeuron* sensor2 = new LengthSensor("sensor2", "neuron", "segment", 2);
    const DirSpring* spring = motor2->spring();

    BodySegment* part = creature.segment->fracture(1, "part");
    CHECK(motor0->segment() == creature.segment);
    CHECK(sensor0->segment() == creature.segment);
    CHECK(motor2->segment() == part);
    CHECK(sensor2->segment() == part);
    CHECK(part->motorNeurons() == std::vector<MotorNeuron*>{ motor2 });
    CHECK(part->sensorNeurons() == std::vector<SensorNeuron*>{ sensor2 });
    CHECK(creature.segment->motorNeurons() == std::vector<MotorNeuron*>{ motor0 });
    CHECK(part->springIndex(motor2->spring()) == 1);

    creature.segment->join(part);
    CHECK(creature.body.bodySegments().size() == 1);
    CHECK(motor2->segment() == creature.segment);
    CHECK(sensor2->segment() == creature.segment);
    CHECK(motor2->spring() == spring);
    CHECK(creature.segment->motorNeurons().size() == 2);
    CHECK(creature.segment->sensorNeurons().size() == 2);
}

TEST_CASE("neurons without a connection to a motor or sensor can be removed")
{
    Creature creature;
    Neuron* input = Creature::addNeuron("input");
    Creature::addNeuron("isolated");
    input->connect(creature.neuron, 1.0f, 0);
    new LengthMotor("motor", "neuron", "segment", 0);

    creature.neurons.removeIsolatedNeurons(creature.body.usedNeurons());
    CHECK(contains(creature.neurons.neurons(), input));
    CHECK(contains(creature.neurons.neurons(), creature.neuron));
    CHECK(creature.neurons.neurons().size() == 2);
}

}
