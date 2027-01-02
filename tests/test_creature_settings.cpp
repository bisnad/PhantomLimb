/** \file test_creature_settings.cpp
*   Values of creatures that are transferred to other creatures.
*/

#include "doctest.h"
#include "dab_pl_creature_settings.h"
#include "dab_pl_serialize_exception.h"
#include "dab_pl_serialize_tools.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_length_motor.h"
#include "dab_pl_sim_mass_point.h"
#include "dab_pl_sim_neural_connection.h"
#include "dab_pl_sim_neural_simulation.h"
#include "dab_pl_sim_neuron.h"
#include "dab_pl_sim_spring_simulation.h"

#include <cstdio>
#include <fstream>
#include <map>
#include <string>

using namespace dab;
using namespace dab::pl;

namespace
{

using Vec3 = Vectorf<3>;

/// The name in the simulation.
std::string nameInA(const std::string& pName) { return pName.compare(0, 8, "Skeleton") == 0 ? pName : "a_" + pName; }

/// Two poles, and the settings "evolved" and "still".
struct SettingsWorld
{
    SettingsWorld()
    {
        clear();
        for (int i = 0; i < 6 && !std::ifstream(folder + "/creatures/poles/pole.json"); ++i) folder = "../" + folder;
        body.addSkeletons(1); // the neurons of the poles are connected to a person
        SerializeTools::get().restoreCreature(folder + "/creatures/poles/pole.json", "a", Vec3(0.0f, 0.0f, 0.0f), Vec3::UnitY(), 1.0f);
        SerializeTools::get().restoreCreature(folder + "/creatures/poles/pole.json", "b", Vec3(1.0f, 0.0f, 0.0f), Vec3::UnitX(), 1.0f);
        settings.store("evolved", evolvedFile());
        settings.storeCreature("still", "a");
    }

    ~SettingsWorld() { clear(); }

    void clear()
    {
        settings.clear();
        body.removeSkeletons();
        body.removeBodySegments();
        NeuralSimulation::get().removeNeurons();
    }

    std::string evolvedFile() const { return folder + "/creatures/poles/Generation100_Phenotype7.json"; }
    CreatureData evolved() const { return SerializeFormat::readCreature(SerializeTools::load(evolvedFile())); }

    const LengthMotor& motor(const std::string& pCreature) const { return dynamic_cast<const LengthMotor&>(*body.motorNeuron(pCreature + "_segment1_lengthMotor3")); }
    Neuron* neuron(const std::string& pName) const { return NeuralSimulation::get().neuron(pName); }

    std::string folder = "bin/data";
    BodySimulation& body = BodySimulation::get();
    CreatureSettingsManager& settings = CreatureSettingsManager::get();
};

} // namespace

TEST_SUITE("creature settings")
{

TEST_CASE_FIXTURE(SettingsWorld, "a creature gets all values of a file, and stays where it is")
{
    const CreatureData before = SerializeTools::get().gatherCreature("a_segment0");
    const std::string other = SerializeTools::get().serializeCreature("b_segment0");
    settings.apply("evolved", "a");
    CHECK(SerializeTools::get().serializeCreature("b_segment0") == other);

    const CreatureData target = evolved();
    const CreatureData after = SerializeTools::get().gatherCreature("a_segment0");
    REQUIRE(after.mNeurons.size() == target.mNeurons.size());
    REQUIRE(after.mConnections.size() == target.mConnections.size());
    REQUIRE(after.mMotors.size() == target.mMotors.size());
    REQUIRE(after.mSensors.size() == target.mSensors.size());
    REQUIRE(after.mSprings.size() == target.mSprings.size());

    int wrong = 0;
    std::map<std::string, const NeuronData*> neurons;
    for (const NeuronData& data : after.mNeurons) neurons[data.mName] = &data;
    for (const NeuronData& data : target.mNeurons)
    {
        if (nameInA(data.mName) == data.mName) continue; // belongs to the person
        const NeuronData& result = *neurons.at(nameInA(data.mName));
        wrong += result.mNextActivity != data.mActivity || result.mGain != data.mGain || result.mDecay != data.mDecay || result.mFireThreshold != data.mFireThreshold
            || result.mFireDecay != data.mFireDecay || result.mRefractoryPeriod != data.mRefractoryPeriod || result.mMinActivity != data.mMinActivity || result.mMaxActivity != data.mMaxActivity;
    }
    std::map<std::string, const ConnectionData*> connections;
    for (const ConnectionData& data : after.mConnections) connections[data.mNeuron1 + " " + data.mNeuron2] = &data;
    for (const ConnectionData& data : target.mConnections)
    {
        const ConnectionData& result = *connections.at(nameInA(data.mNeuron1) + " " + nameInA(data.mNeuron2));
        wrong += result.mScale != data.mScale || result.mDelay != data.mDelay;
    }
    const auto compare = [&wrong](const std::vector<ActuatorData>& pResults, const std::vector<ActuatorData>& pTargets)
    {
        std::map<std::string, const ActuatorData*> actuators;
        for (const ActuatorData& data : pResults) actuators[data.mName] = &data;
        for (const ActuatorData& data : pTargets)
        {
            const ActuatorData& result = *actuators.at("a_" + data.mName);
            wrong += result.mMinDirection != data.mMinDirection || result.mMaxDirection != data.mMaxDirection || result.mMinLength != data.mMinLength || result.mMaxLength != data.mMaxLength
                || result.mMinActivity != data.mMinActivity || result.mMaxActivity != data.mMaxActivity;
        }
    };
    compare(after.mMotors, target.mMotors);
    compare(after.mSensors, target.mSensors);
    for (size_t i = 0; i < target.mSprings.size(); ++i)
    {
        // values that are controlled by motors don't change before the next step
        bool lengthMotor = false;
        bool dirMotor = false;
        for (const ActuatorData& data : target.mMotors)
        {
            const auto segment = std::find_if(target.mSegments.begin(), target.mSegments.end(), [&data](const SegmentData& pSegment) { return pSegment.mName == data.mSegment; });
            if (segment == target.mSegments.end() || segment->mSprings.at(data.mSpring) != static_cast<int>(i)) continue;
            lengthMotor = lengthMotor || data.mType == ActuatorData::Type::Length;
            dirMotor = dirMotor || data.mType == ActuatorData::Type::Direction;
        }
        const SpringData& length = lengthMotor ? before.mSprings[i] : target.mSprings[i];
        const SpringData& direction = dirMotor ? before.mSprings[i] : target.mSprings[i];
        wrong += after.mSprings[i].mRestLength != length.mRestLength || !after.mSprings[i].mRestDirection.normalized().isApprox(direction.mRestDirection.normalized(), 1e-4f);
    }
    CHECK(wrong == 0);

    bool moved = false;
    for (size_t i = 0; i < before.mMassPoints.size(); ++i) moved = moved || before.mMassPoints[i].mPosition != after.mMassPoints[i].mPosition;
    CHECK(!moved);
}

TEST_CASE_FIXTURE(SettingsWorld, "files of creatures with a name can be used for other creatures")
{
    const char* file = "test_creature_settings.json";
    settings.apply("evolved", "a");
    SerializeTools::get().saveCreature("a_segment0", file);
    settings.store("saved", file);
    std::remove(file);
    REQUIRE(motor("a").maxLength() != motor("b").maxLength());
    settings.apply("saved", "b");
    CHECK(motor("a").maxLength() == motor("b").maxLength());
    CHECK(neuron("a_hiddenNeuron0")->gain() == neuron("b_hiddenNeuron0")->gain());
}

TEST_CASE_FIXTURE(SettingsWorld, "settings can be mixed")
{
    const float still = motor("a").maxLength();
    settings.apply("evolved", "b");
    const float evolved = motor("b").maxLength();
    REQUIRE(still != evolved);

    settings.apply("evolved", "a", 0.0f);
    CHECK(motor("a").maxLength() == still);
    settings.apply("evolved", "a", 0.25f); // with the values of the creature
    CHECK(motor("a").maxLength() == doctest::Approx(0.75f * still + 0.25f * evolved));
    settings.apply("evolved", "still", "a", 0.5f);
    CHECK(motor("a").maxLength() == doctest::Approx(0.5f * (still + evolved)));
    settings.apply("still", "a");
    CHECK(motor("a").maxLength() == still);
}

TEST_CASE_FIXTURE(SettingsWorld, "fixed points and the neurons of skeletons don't change")
{
    body.bodySegment("a_segment0")->massPoint(0)->setMass(0.0f);
    body.bodySegment("a_segment0")->massPoint(1)->setMass(3.0f);

    Neuron* head = neuron("Skeleton0_HeadNeuron");
    REQUIRE(head != nullptr);
    head->setGain(0.1f);
    REQUIRE(!head->outputConnections().empty());
    NeuralConnection* toA = nullptr;
    for (NeuralConnection* connection : head->outputConnections()) if (connection->neuron2()->name().compare(0, 2, "a_") == 0) toA = connection;
    REQUIRE(toA != nullptr);
    toA->setScale(0.2f);
    settings.storeCreature("person", "a");
    head->setGain(0.7f);
    toA->setScale(0.9f);

    settings.apply("person", "a");
    CHECK(toA->scale() == doctest::Approx(0.2f)); // the connection belongs to the creature
    CHECK(head->gain() == doctest::Approx(0.7f));

    settings.apply("evolved", "a");
    CHECK(body.bodySegment("a_segment0")->massPoint(0)->mass() == 0.0f);
    CHECK(body.bodySegment("a_segment0")->massPoint(1)->mass() == doctest::Approx(0.1f));
}

TEST_CASE_FIXTURE(SettingsWorld, "missing settings, creatures and files are reported")
{
    CHECK_THROWS_AS(settings.apply("nothing", "a"), SerializeException);
    CHECK_THROWS_AS(settings.apply("evolved", "nobody"), SerializeException);
    CHECK_THROWS_AS(settings.apply("evolved", "nothing", "a", 0.5f), SerializeException);
    CHECK_THROWS_AS(settings.apply("evolved", "still", "nobody", 0.5f), SerializeException);
    CHECK_THROWS_AS(settings.store("x", "does_not_exist.json"), SerializeException);
    CHECK_THROWS_AS(settings.storeCreature("x", "nobody"), SerializeException);
    CHECK(!settings.contains("x"));
}

}
