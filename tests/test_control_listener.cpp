/** \file test_control_listener.cpp
*   The commands that other programs can send.
*/

#include "doctest.h"
#include "dab_pl_control_listener.h"
#include "dab_pl_creature_settings.h"
#include "dab_pl_serialize_tools.h"
#include "dab_pl_simulation_sender.h"
#include "dab_pl_skeleton_tracker.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_angle_motor.h"
#include "dab_pl_sim_angle_sensor.h"
#include "dab_pl_sim_dir_motor.h"
#include "dab_pl_sim_dir_sensor.h"
#include "dab_pl_sim_dir_spring.h"
#include "dab_pl_sim_length_motor.h"
#include "dab_pl_sim_length_sensor.h"
#include "dab_pl_sim_touch_sensor.h"
#include "dab_pl_sim_neural_connection.h"
#include "dab_pl_sim_neural_simulation.h"
#include "dab_pl_sim_neuron.h"
#include "dab_pl_sim_point_attraction.h"
#include "dab_pl_sim_spring_simulation.h"
#include "dab_pl_vis_body_visualization.h"

#include <algorithm>
#include <cstdio>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <vector>

using namespace dab::pl;

namespace
{

typedef Vectorf<3> Vec3;

/// Creates a message from a text in the same way as Max: "1" is an integer, "1." a float.
OscMessage
message(const std::string& pText)
{
    std::istringstream stream(pText);
    OscMessage result;
    stream >> result.mAddress;

    std::string word;
    while (stream >> word)
    {
        if (word.find_first_not_of("-.0123456789") != std::string::npos || word == "-" || word == ".") result.mValues.push_back(word);
        else if (word.find('.') != std::string::npos) result.mValues.push_back(std::stof(word));
        else result.mValues.push_back(std::stoi(word));
    }
    return result;
}

const NeuralConnection*
connection(const Neuron* pNeuron1, const Neuron* pNeuron2)
{
    for (const NeuralConnection* connection : pNeuron1->outputConnections())
    {
        if (connection->neuron2() == pNeuron2) return connection;
    }

    FAIL("the neurons are not connected");
    return nullptr;
}

std::vector<std::string>
split(const std::string& pText, const std::string& pSeparator)
{
    std::vector<std::string> parts;
    size_t start = 0;
    for (size_t end = pText.find(pSeparator); end != std::string::npos; end = pText.find(pSeparator, start))
    {
        parts.push_back(pText.substr(start, end - start));
        start = end + pSeparator.size();
    }
    parts.push_back(pText.substr(start));
    return parts;
}

/// Adds numbers such as "1." or "1", or texts.
void
addValues(const std::string& pText, const std::string& pSeparator, bool pInteger, OscMessage& pMessage)
{
    for (const std::string& word : split(pText, pSeparator))
    {
        if (word.find_first_not_of("-.0123456789") != std::string::npos) pMessage.mValues.push_back(word);
        else if (pInteger) pMessage.mValues.push_back(std::stoi(word));
        else pMessage.mValues.push_back(std::stof(word));
    }
}

/// Creates the message that the Max patch sends at the beginning. See the explanations in commands.txt.
OscMessage
createMessage(const std::string& pAddress, const std::string& pParameters, bool pOptional)
{
    OscMessage message(pAddress);
    for (std::string parameter : split(pParameters, ";"))
    {
        parameter.erase(0, parameter.find_first_not_of(' '));
        if (parameter.empty()) continue;
        if (parameter == "0")
        {
            message.mValues.push_back(0.0f);
            continue;
        }
        if (parameter[0] == '?')
        {
            if (!pOptional) continue;
            parameter.erase(0, 1);
        }

        const char type = parameter[0];
        if (type == 'm')
        {
            message.mValues.push_back(parameter.substr(2, parameter.find_first_of(", ") - 2));
            continue;
        }

        std::string value = parameter.substr(parameter.find('=') + 1);
        value = value.substr(0, std::min(value.find(" ~"), value.find(" (")));
        if (type == 's' || type == 'p') message.mValues.push_back(value);
        else if (type == 'l') addValues(value, " ", false, message);
        else if (type == 'L')
        {
            message.mValues.push_back("[");
            addValues(value, " ", false, message);
            message.mValues.push_back("]");
        }
        else addValues(value, ",", type != 'f', message);
    }
    return message;
}

/// Two creatures with two springs each.
struct ControlWorld
{
    ControlWorld()
    : body(BodySimulation::get())
    , springs(SpringSimulation::get())
    , neurons(NeuralSimulation::get())
    , visualization(BodyVisualization::get())
    , listener(sender, tracker)
    , gravity(springs.gravity())
    , damping(springs.damping())
    , viscosityScale(springs.viscosityScale())
    , propulsionScale(springs.propulsionScale())
    , stepSize(body.springStepSize())
    , stepCount(body.springStepCount())
    {
        clear();
        listener.setRenderFunctions([this] { return settings; }, [this](const RenderSettings& pSettings) { settings = pSettings; });
        worm0 = create("worm0", 0.0f);
        worm1 = create("worm1", 1.0f);
    }

    ~ControlWorld()
    {
        clear();
        visualization.update();
        visualization.defaultSegmentStyle() = VisualStyle();
        visualization.defaultWingStyle() = VisualStyle();
        springs.setGravity(gravity);
        springs.setDamping(damping);
        springs.setViscosityScale(viscosityScale);
        springs.setPropulsionScale(propulsionScale);
        springs.setMedium(Medium::Original);
        springs.setDrag(3.0f);
        springs.setDragRatio(2.0f);
        springs.ground() = Ground();
        body.setSpringSimStepSize(stepSize);
        body.setSpringSimStepCount(stepCount);
        CHECK(springs.massPoints().empty());
        CHECK(neurons.neurons().empty());
    }

    void clear()
    {
        body.removeBodySegments();
        body.removeBoundaries();
        body.removeSkeletons();
        neurons.removeNeurons();
    }

    static BodySegment* create(const std::string& pName, float pY)
    {
        BodySegment* segment = new BodySegment(pName, Vec3(0.0f, pY, 0.0f));
        segment->extend(Vec3(1.0f, 0.0f, 0.0f));
        segment->extend(Vec3(1.0f, 0.0f, 0.0f));
        return segment;
    }

    void run(const std::string& pText) { listener.execute(message(pText)); }

    /// Empty if the command is executed.
    std::string error(const std::string& pText)
    {
        try
        {
            run(pText);
        }
        catch (const OscException& exception)
        {
            return exception.what();
        }
        return "";
    }

    BodySimulation& body;
    SpringSimulation& springs;
    NeuralSimulation& neurons;
    BodyVisualization& visualization;
    SimulationSender sender;
    SkeletonTracker tracker;
    ControlListener listener;
    RenderSettings settings;
    BodySegment* worm0;
    BodySegment* worm1;
    Vec3 gravity;
    float damping, viscosityScale, propulsionScale, stepSize;
    int stepCount;
};

} // namespace

TEST_SUITE("ControlListener")
{
    TEST_CASE_FIXTURE(ControlWorld, "scenes and their states are selected by name")
    {
        CHECK(error("/SelectScene strings") == "/SelectScene: there are no scenes");
        CHECK(error("/SelectSceneState floating") == "/SelectSceneState: there are no scenes");

        std::string selected;
        listener.setSceneFunctions(
            [&](const std::string& pScene) { if (pScene == "nothing") throw std::runtime_error("not found"); selected = pScene; },
            [&](const std::string& pScene, const std::string& pState) { selected = pScene + "|" + pState; });
        run("/SelectScene strings");
        CHECK(selected == "strings");
        run("/SelectSceneState floating");
        CHECK(selected == "|floating");
        run("/SelectSceneState strings floating");
        CHECK(selected == "strings|floating");
        listener.execute(OscMessage("/SelectSceneState", { "pole dance", "swinging" }));
        CHECK(selected == "pole dance|swinging");
        CHECK(error("/SelectScene nothing") == "/SelectScene: not found");
        CHECK(error("/SelectScene") == "/SelectScene: wrong values, expected (s)");
        CHECK(error("/SelectSceneState 2") == "/SelectSceneState: wrong values, expected (s) or (s s)");
    }

    TEST_CASE_FIXTURE(ControlWorld, "scenes and states are saved")
    {
        CHECK(error("/SaveScene mine") == "/SaveScene: scenes can't be saved");
        std::string saved;
        listener.setSceneFileFunctions(
            [&] { saved = "new"; },
            [&](const std::string& pScene) { saved = pScene; },
            [&](const std::string& pScene, const std::string& pState, float pFadeTime) { saved = pScene + "|" + pState + "|" + std::to_string(pFadeTime).substr(0, 3); });
        run("/NewScene");
        CHECK(saved == "new");
        run("/SaveScene mine");
        CHECK(saved == "mine");
        run("/SaveSceneState mine calm 2.5");
        CHECK(saved == "mine|calm|2.5");
        run("/SaveSceneState mine calm 2");
        CHECK(saved == "mine|calm|2.0");
        run("/SaveSceneState mine calm");
        CHECK(saved == "mine|calm|0.0");
        run("/SaveSceneState calm 2.5");
        CHECK(saved == "|calm|2.5");
        run("/SaveSceneState calm");
        CHECK(saved == "|calm|0.0");
        CHECK(error("/SaveSceneState 2").find("wrong values") != std::string::npos);
    }

    TEST_CASE_FIXTURE(ControlWorld, "errors explain what is wrong")
    {
        CHECK(error("/Nothing") == "/Nothing: unknown command");
        CHECK(error("/SetDamping") == "/SetDamping: wrong values, expected (f)");
        CHECK(error("/RemoveMotor 1 2 3") == "/RemoveMotor: wrong values, expected (t) or (t f)");
        CHECK(error("/SetNeuronGain nobody 1.") == "/SetNeuronGain: there is no neuron 'nobody'");
        CHECK(error("/SetNeuronGain 0 1.") == "/SetNeuronGain: there is no neuron 0");
        CHECK(error("/SetNeuronGain _reg_[ 1.").find("/SetNeuronGain: ") == 0);
        CHECK(error("/RemoveBodySegment worm0 500.") == "/RemoveBodySegment: gradual changes are not supported yet. Use the duration 0");
        CHECK(error("/ViewScale 1. 1. 1.") == "/ViewScale: not supported yet");
        CHECK(error("/AddSkeletonTraceControl 0 LeftHand worm0 [ 0.01 ] [ 40 ]") == "/AddSkeletonTraceControl: not supported yet");
        CHECK(error("/ApplyCreatureSettings settings1 creature0") == "/ApplyCreatureSettings: there are no creature settings 'settings1'");
        CHECK(body.bodySegments().size() == 2);
    }

    TEST_CASE_FIXTURE(ControlWorld, "settings of creatures")
    {
        // a file with other values, which are transferred to the creature later
        SerializeTools::get().saveCreature("worm0", "test_settings.json");
        SerializeTools::get().restoreCreature("test_settings.json", "copy", Vec3(0.f, 3.f, 0.f), Vec3::UnitX(), 1.0f);
        std::remove("test_settings.json");
        BodySegment* copy = body.bodySegment("copy_worm0");
        REQUIRE(copy != nullptr);
        copy->setSpringDamping(-1, 0.25f);
        CreatureSettingsManager::get().storeCreature("settings1", "copy");
        copy->setSpringDamping(-1, 0.75f);
        CreatureSettingsManager::get().storeCreature("settings2", "copy");

        run("/ApplyCreatureSettings settings1 copy");
        CHECK(copy->springs()[0]->damping() == 0.25f);
        run("/ApplyCreatureSettings settings2 copy 0.5");
        CHECK(copy->springs()[0]->damping() == 0.5f);
        run("/ApplyCreatureSettings settings1 settings2 copy [ 1. ]");
        CHECK(copy->springs()[0]->damping() == 0.75f);
        run("/StoreCreatureData copy");
        CHECK(error("/ApplyCreatureSettings settings1 nobody") == "/ApplyCreatureSettings: there is no creature 'nobody'");
        CHECK(error("/StoreCreatureSettings settings3 missing.json") == "/StoreCreatureSettings: the file missing.json was not found");
        CreatureSettingsManager::get().clear();
    }

    TEST_CASE_FIXTURE(ControlWorld, "settings of the simulation")
    {
        run("/SetSpringSimStepSize 0.5");
        run("/SetSpringSimStepCount 3");
        run("/SetDamping 0.125");
        run("/SetGravity [ 1. -2 0. ]");
        run("/SetViscosityScale 2");
        run("/SetPropulsionScale 0.25");
        CHECK(body.springStepSize() == 0.5f);
        CHECK(body.springStepCount() == 3);
        CHECK(springs.damping() == 0.125f);
        CHECK(springs.gravity() == Vec3(1.0f, -2.0f, 0.0f));
        CHECK(springs.viscosityScale() == 2.0f);
        CHECK(springs.propulsionScale() == 0.25f);

        run("/SetGroundActive 1");
        run("/SetGroundHeight -0.5");
        run("/SetGroundNormal [ 0. 2. 0. ]");
        run("/SetGroundFriction 0.25");
        CHECK(springs.ground().active());
        CHECK(springs.ground().height() == -0.5f);
        CHECK(springs.ground().normal() == Vec3(0, 1, 0));
        CHECK(springs.ground().friction() == 0.25f);
        CHECK(error("/SetGroundNormal 0. 0. 0.") != "");
        CHECK(error("/SetGroundFriction -1.") != "");
        run("/SetGroundActive 0");
        CHECK(!springs.ground().active());

        CHECK(springs.medium() == Medium::Original);
        run("/SetMedium Physical");
        CHECK(springs.medium() == Medium::Physical);
        run("/SetMediumDrag 4.");
        run("/SetMediumDragRatio 2.5");
        CHECK(springs.drag() == 4.0f);
        CHECK(springs.dragRatio() == 2.5f);
        CHECK(error("/SetMediumDrag -1.") != "");
        CHECK(error("/SetMediumDragRatio -1.") != "");
        CHECK(error("/SetMedium Water").find("Original or Physical") != std::string::npos);
        CHECK(springs.medium() == Medium::Physical);
        CHECK(error("/SetSpringSimStepCount 1000000000") != "");
    }

    TEST_CASE_FIXTURE(ControlWorld, "objects are selected by name, index or pattern")
    {
        create("other", 2.0f);
        const auto lengths = [this]
        {
            std::string result;
            for (const BodySegment* segment : body.bodySegments()) result += std::to_string(static_cast<int>(segment->spring(0)->restLength())) + " ";
            return result;
        };
        run("/SetBodySegmentSpringLength _reg_. [ -1 ] 1.");
        CHECK(lengths() == "1 1 1 ");
        run("/SetBodySegmentSpringLength worm1 [ -1 ] 2.");
        CHECK(lengths() == "1 2 1 ");
        run("/SetBodySegmentSpringLength 2 -1 3.");
        CHECK(lengths() == "1 2 3 ");
        run("/SetBodySegmentSpringLength _reg_worm -1 4.");
        CHECK(lengths() == "4 4 3 ");
        run("/SetBodySegmentSpringLength _reg_^worm[0-1]$ -1 6.");
        CHECK(lengths() == "6 6 3 ");
        run("/SetBodySegmentSpringLength -1 -1 5.");
        CHECK(lengths() == "5 5 5 ");
        run("/SetBodySegmentSpringLength _reg_nothing -1 7."); // a pattern can select nothing
        CHECK(lengths() == "5 5 5 ");
        CHECK(error("/SetBodySegmentSpringLength worm -1 7.") != "");
        CHECK(error("/SetBodySegmentSpringLength 3 -1 7.") != "");
        CHECK(lengths() == "5 5 5 ");
    }

    TEST_CASE_FIXTURE(ControlWorld, "values of single springs and mass points")
    {
        run("/SetBodySegmentSpringLength worm0 1 0.5");
        run("/SetBodySegmentSpringLengthStiffness worm0 1 0.25");
        run("/SetBodySegmentSpringDirStiffness worm0 1 0.125");
        run("/SetBodySegmentSpringDamping worm0 1 0.0625");
        run("/SetBodySegmentPointMass worm0 1 3.");
        run("/SetBodySegmentWidth worm0 1 7.");
        run("/SetBodySegmentDir worm0 1 [ 0. 1. 0. ]");
        const DirSpring* spring = worm0->spring(1);
        CHECK(spring->restLength() == 0.5f);
        CHECK(spring->stiffness() == 0.25f);
        CHECK(spring->dirStiffness() == 0.125f);
        CHECK(spring->damping() == 0.0625f);
        CHECK(spring->restDir() == Vec3(0.0f, 1.0f, 0.0f));
        CHECK(worm0->massPoint(1)->mass() == 3.0f);
        CHECK(worm0->widthProfile()[1] == 7.0f);
        CHECK(worm0->spring(0)->restLength() != 0.5f);
        CHECK(worm0->massPoint(0)->mass() != 3.0f);
        CHECK(worm1->spring(1)->restLength() != 0.5f);

        run("/SetBodySegmentSpringDir worm0 1 1. 0. 0.");
        CHECK(spring->restDir() == Vec3(1.0f, 0.0f, 0.0f));
        run("/AddBodySegmentDir worm0 1 0. 1. 0.");
        CHECK(spring->restDir().y() > 0.1f);

        run("/SetBodySegmentWidth _reg_worm 1. 2. 3.");
        CHECK(worm1->widthProfile() == std::vector<float>{ 1.0f, 2.0f, 3.0f });

        // the version of a command with the fewest conversions is used
        run("/SetBodySegmentWidth worm1 1 5.");
        CHECK(worm1->widthProfile() == std::vector<float>{ 1.0f, 5.0f, 3.0f });
        run("/SetBodySegmentWidth worm1 1. 5.");
        CHECK(worm1->widthProfile() == std::vector<float>{ 1.0f, 5.0f, 5.0f });
    }

    TEST_CASE_FIXTURE(ControlWorld, "type and twist stiffness of springs")
    {
        const auto twistStiffness = [&](int pIndex) { return dynamic_cast<const AngleSpring*>(worm0->spring(pIndex))->twistStiffness(); };
        run("/CreateNeuron n 0. 0. 1. 1. 0.1 1. 0.1 1");
        run("/CreateLengthMotor length n worm0 1 0.1 0.2");
        run("/CreateLengthSensor sensor n worm0 1 0.1 0.2");
        CHECK(error("/SetBodySegmentSpringTwistStiffness worm0 1 0.5").find("AngleSpring") != std::string::npos);

        run("/SetBodySegmentSpringType worm0 1 AngleSpring");
        CHECK(worm0->spring(0)->type() == SpringType::Directed);
        CHECK(worm0->spring(1)->type() == SpringType::Angled);
        CHECK(body.motorNeuron("length")->spring() == worm0->spring(1));
        CHECK(body.sensorNeuron("sensor")->spring() == worm0->spring(1));
        run("/CreateAngleMotor angle n worm0 1 [ 0. 0. 0. ] [ 1. 0. 1. ]");
        body.update();
        run("/SetBodySegmentSpringTwistStiffness worm0 1 0.5");
        CHECK(twistStiffness(1) == 0.5f);

        run("/SetBodySegmentSpringType worm0 -1 AngleSpring");
        run("/SetBodySegmentSpringTwistStiffness worm0 -1 0.25");
        run("/ExtendBodySegment worm0 1. 0. 0. 0.");
        for (int i = 0; i < 3; ++i) CHECK(twistStiffness(i) == 0.25f);
        CHECK(worm1->spring(0)->type() == SpringType::Directed);

        run("/ConfigureBodySegmentSpringTwistStiffness worm0 0.75");
        run("/ExtendBodySegment worm0 1. 0. 0. 0.");
        CHECK(twistStiffness(2) == 0.25f);
        CHECK(twistStiffness(3) == 0.75f);
        run("/ConfigureBodySegmentSpringType worm0 DirSpring");
        run("/ExtendBodySegment worm0 1. 0. 0. 0.");
        CHECK(worm0->spring(3)->type() == SpringType::Angled);
        CHECK(worm0->spring(4)->type() == SpringType::Directed);

        CHECK(error("/SetBodySegmentSpringType worm0 -1 Spring").find("DirSpring or AngleSpring") != std::string::npos);
        CHECK(worm0->spring(0)->type() == SpringType::Angled);
        run("/SetBodySegmentSpringType _reg_worm -1 DirSpring");
        CHECK(springs.angleSprings().empty());
        body.update(); // the angle motor has no effect now
    }

    TEST_CASE_FIXTURE(ControlWorld, "values for springs that are added later")
    {
        run("/ConfigureBodySegmentProperties worm0 2. 0.5 0.25 0.125 0.0625 9.");
        run("/ExtendBodySegment worm0 [ 1. 0. 0. ] [ 0. ]");
        CHECK(worm0->springs().size() == 3);
        CHECK(worm0->spring(2)->stiffness() == 0.25f);
        CHECK(worm0->spring(2)->dirStiffness() == 0.125f);
        CHECK(worm0->spring(2)->damping() == 0.0625f);
        CHECK(worm0->massPoint(3)->mass() == 2.0f);
        CHECK(worm0->widthProfile()[3] == 9.0f);

        run("/ConfigureBodySegmentPointMass worm0 4.");
        run("/ConfigureBodySegmentSpringLengthStiffness worm0 0.75");
        run("/ConfigureBodySegmentWidth worm0 5.");
        run("/ExtendBodySegment worm0 1. 0. 0. 0.");
        CHECK(worm0->massPoint(4)->mass() == 4.0f);
        CHECK(worm0->spring(3)->stiffness() == 0.75f);
        CHECK(worm0->widthProfile()[4] == 5.0f);
    }

    TEST_CASE_FIXTURE(ControlWorld, "adding body segments")
    {
        run("/AddBodySegment [ 1. 2. 3. ] [ 0. 1. 0. ] 1 4. 0.");
        REQUIRE(body.bodySegments().size() == 3);
        const BodySegment* segment = body.bodySegments()[2];
        CHECK(segment->massPoint(0)->position() == Vec3(1.0f, 2.0f, 3.0f));
        CHECK(segment->massPoint(1)->position().isApprox(Vec3(1.0f, 3.0f, 3.0f)));
        CHECK(segment->massPoint(0)->mass() == 0.0f); // fixed
        CHECK(segment->widthProfile()[1] == 4.0f);

        run("/AddBodySegment named 1. 2. 3. 0. 1. 0. 0 4. 0");
        REQUIRE(body.bodySegment("named") != nullptr);
        CHECK(body.bodySegment("named")->massPoint(0)->mass() > 0.0f);

        // as in the original Max patches
        run("/AddBodySegment branch [ 0. 1. 0. ] [ 2. ] worm0 [ -1 ] [ 0. ]");
        REQUIRE(body.bodySegment("branch") != nullptr);
        CHECK(body.bodySegment("branch")->massPoint(0) == worm0->massPoint(2));
        CHECK(body.bodySegment("branch")->widthProfile()[1] == 2.0f);

        run("/AddBodySegment branch2 worm0 1 [ 0. 1. 0. ] 2. 3. 0.");
        REQUIRE(body.bodySegment("branch2") != nullptr);
        CHECK(body.bodySegment("branch2")->massPoint(0) == worm0->massPoint(1));
        CHECK(body.bodySegment("branch2")->widthProfile() == std::vector<float>{ 3.0f, 2.0f });

        const size_t count = body.bodySegments().size();
        CHECK(error("/AddBodySegment branch 0. 1. 0. 2. worm0 -1 0.") == "/AddBodySegment: there is a body segment 'branch' already");
        CHECK(error("/AddBodySegment branch3 0. 1. 0. 2. worm0 3 0.") == "/AddBodySegment: body segment 'worm0' has no mass point 3");
        CHECK(error("/AddBodySegment branch3 0. 1. 0. 2. nobody -1 0.") != "");
        CHECK(error("/AddBodySegment named 1. 2. 3. 0. 1. 0. 0 4. 0") != "");
        CHECK(error("/AddBodySegment branch3 0. 1. 0. 2. worm0 -1 500.") != "");
        CHECK(body.bodySegments().size() == count);
    }

    TEST_CASE_FIXTURE(ControlWorld, "extending and shrinking body segments")
    {
        run("/ExtendBodySegment worm0 [ 1. 0. 0. ] 2. 5. 0.");
        CHECK(worm0->springs().size() == 3);
        CHECK(worm0->widthProfile()[3] == 2.0f);
        CHECK(worm0->widthProfile()[2] == 5.0f);

        run("/ExtendBodySegment worm0 [ 1. 0. 0. ] 1. -1. 7. 0.5 0.25 0.125 0.");
        CHECK(worm0->springs().size() == 4);
        CHECK(worm0->widthProfile()[3] == 2.0f); // not changed
        CHECK(worm0->massPoint(4)->mass() == 7.0f);
        CHECK(worm0->spring(3)->stiffness() == 0.5f);
        CHECK(worm0->spring(3)->dirStiffness() == 0.25f);
        CHECK(worm0->spring(3)->damping() == 0.125f);

        run("/ShrinkBodySegment worm0 0.");
        CHECK(worm0->springs().size() == 3);
        run("/ShrinkBodySegment worm0 2 0.");
        CHECK(worm0->springs().size() == 1);
        CHECK(error("/ShrinkBodySegment worm0 0 0.") != "");
        run("/ShrinkBodySegment worm0 0.");
        CHECK(body.bodySegment("worm0") == nullptr);
        run("/ShrinkBodySegment -1 5 0.");
        CHECK(body.bodySegments().empty());
    }

    TEST_CASE_FIXTURE(ControlWorld, "breaking, attaching and removing body segments")
    {
        run("/FractureBodySegment worm0 1 tail");
        REQUIRE(body.bodySegment("tail") != nullptr);
        CHECK(worm0->springs().size() == 1);
        CHECK(error("/FractureBodySegment worm1 2 tail2") != "");
        CHECK(error("/FractureBodySegment worm1 1 tail") != "");

        run("/AppendBodySegments worm0 worm1");
        CHECK(worm1->massPoint(0) == worm0->massPoint(1));
        run("/DetachBodySegments worm0 worm1");
        CHECK(worm1->massPoint(0) != worm0->massPoint(1));
        run("/AttachBodySegments worm0 worm1 0");
        CHECK(worm1->massPoint(0) == worm0->massPoint(0));
        run("/AppendBodySegments worm0 worm0"); // has no effect
        run("/DetachBodySegments worm0");
        CHECK(worm1->massPoint(0) != worm0->massPoint(0));
        CHECK(error("/AttachBodySegments worm0 worm1 9") != "");

        run("/RemoveBodySegment worm0");
        run("/RemoveBodySegment worm1 0.");
        CHECK(body.bodySegments().size() == 1);
    }

    TEST_CASE_FIXTURE(ControlWorld, "a body segment can be changed completely")
    {
        // three springs instead of two
        run("/ChangeBodySegment worm0 [ 1. 2. 3. 4. ] [ 1. 0.5 0.25 ] [ 1. 0. 0. 0. 1. 0. 1. 0. 0. ] [ 4. 3. 2. 1. ] [ 0.1 0.2 0.3 ] [ 0.4 0.5 0.6 ] [ 0.7 0.8 0.9 ]");
        REQUIRE(worm0->springs().size() == 3);
        CHECK(worm0->massPoint(3)->mass() == 4.0f);
        CHECK(worm0->spring(1)->restLength() == 0.5f);
        CHECK(worm0->spring(1)->restDir() == Vec3(0.0f, 1.0f, 0.0f));
        CHECK(worm0->widthProfile() == std::vector<float>{ 4.0f, 3.0f, 2.0f, 1.0f });
        CHECK(worm0->spring(2)->stiffness() == 0.3f);
        CHECK(worm0->spring(2)->dirStiffness() == 0.6f);
        CHECK(worm0->spring(2)->damping() == 0.9f);

        // and one
        run("/ChangeBodySegment worm0 [ 1. 2. ] [ 1. ] [ 1. 0. 0. ] [ 4. 3. ] [ 0.1 ] [ 0.4 ] [ 0.7 ] [ 0. ]");
        CHECK(worm0->springs().size() == 1);

        CHECK(error("/ChangeBodySegment worm0 [ 1. ] [ 1. ] [ 1. 0. 0. ] [ 4. 3. ] [ 0.1 ] [ 0.4 ] [ 0.7 ]") == "/ChangeBodySegment: the numbers of values don't fit together");
    }

    TEST_CASE_FIXTURE(ControlWorld, "moving body segments and mass points")
    {
        run("/SetBodySegmentPosition worm0 [ 5. 6. 7. ]");
        CHECK(worm0->massPoint(0)->position().isApprox(Vec3(4.0f, 6.0f, 7.0f)));
        CHECK(worm0->massPoint(2)->position().isApprox(Vec3(6.0f, 6.0f, 7.0f)));

        run("/SetBodySegmentDirection worm0 [ 0. 3. 0. ]");
        CHECK(worm0->massPoint(0)->position().isApprox(Vec3(5.0f, 5.0f, 7.0f)));
        CHECK(worm0->massPoint(2)->position().isApprox(Vec3(5.0f, 7.0f, 7.0f)));
        CHECK(worm0->spring(0)->direction().isApprox(Vec3(0.0f, 1.0f, 0.0f))); // already updated
        CHECK(error("/SetBodySegmentDirection worm0 0. 0. 0.") != "");

        run("/SetPointPosition worm1 1 [ 1. 2. 3. ]");
        run("/ChangePointPosition worm1 1 [ 0.5 0. -1. ]");
        CHECK(worm1->massPoint(1)->position().isApprox(Vec3(1.5f, 2.0f, 2.0f)));
        CHECK(error("/SetPointPosition worm1 3 1. 2. 3.") != "");
        CHECK(error("/SetPointPosition worm1 -1 1. 2. 3.") != "");

        // several segments move together, and shared mass points only once
        run("/AppendBodySegments worm0 worm1");
        const Vec3 distance = worm1->massPoint(2)->position() - worm0->massPoint(0)->position();
        run("/SetBodySegmentPosition _reg_worm [ 0. 0. 0. ]");
        Vec3 sum = worm0->massPoint(0)->position() + worm0->massPoint(1)->position() + worm0->massPoint(2)->position() + worm1->massPoint(1)->position() + worm1->massPoint(2)->position();
        CHECK(sum.norm() == doctest::Approx(0.0f));
        CHECK((worm1->massPoint(2)->position() - worm0->massPoint(0)->position()).isApprox(distance));
    }

    TEST_CASE_FIXTURE(ControlWorld, "in two dimensions, everything stays in the plane")
    {
        springs.setSpace(SimulationSpace::Planar);
        run("/SetBodySegmentPosition worm0 5. 6. 7.");
        run("/SetBodySegmentDirection worm0 -1. 0. 1.");
        CHECK(worm0->massPoint(0)->position().isApprox(Vec3(6.0f, 6.0f, 0.0f)));
        CHECK(worm0->massPoint(2)->position().isApprox(Vec3(4.0f, 6.0f, 0.0f)));
        run("/SetPointPosition worm0 1 1. 2. 3.");
        CHECK(worm0->massPoint(1)->position() == Vec3(1.0f, 2.0f, 0.0f));
        springs.setSpace(SimulationSpace::Spatial);
    }

    TEST_CASE_FIXTURE(ControlWorld, "attractions")
    {
        run("/SetBodySegmentAttraction worm0 0 [ 0. 5. 0. ] 0.5");
        CHECK(worm0->massPoint(0)->force().isApprox(Vec3(0.0f, 0.5f, 0.0f)));

        run("/AddPointAttraction pull worm1 2 [ 1. 2. 3. ] 0.5 0.");
        REQUIRE(body.pointAttraction("pull") != nullptr);
        CHECK(body.pointAttraction("pull")->massPoint() == worm1->massPoint(2));
        CHECK(body.pointAttraction("pull")->force() == 0.5f);
        run("/ChangePointAttraction pull [ 4. 5. 6. ] 0.25");
        CHECK(body.pointAttraction("pull")->position() == Vec3(4.0f, 5.0f, 6.0f));
        CHECK(body.pointAttraction("pull")->force() == 0.25f);
        run("/AddPointAttraction pull worm0 1 1. 2. 3. 0.5"); // replaces it
        CHECK(body.pointAttractions().size() == 1);
        CHECK(body.pointAttraction("pull")->massPoint() == worm0->massPoint(1));
        CHECK(error("/AddPointAttraction pull worm0 3 1. 2. 3. 0.5") != "");
        CHECK(body.pointAttractions().size() == 1);
        run("/RemovePointAttraction pull");
        CHECK(body.pointAttractions().empty());
    }

    TEST_CASE_FIXTURE(ControlWorld, "neurons and their connections")
    {
        run("/CreateNeuron 0.1 0. 1. 0.2 0.3 0.9 0.8 4");
        run("/CreateNeuron n1 0.1 0 1 0.2 0.3 0.9 0.8 4");
        run("/CreateNeuron n2 0.5 0. 1. 0. 0. 1. 1. 0");
        CHECK(neurons.neurons().size() == 3);
        CHECK(error("/CreateNeuron n2 0.5 0. 1. 0. 0. 1. 1. 0") != "");
        Neuron* n1 = neurons.neuron("n1");
        REQUIRE(n1 != nullptr);
        CHECK(n1->activity() == 0.1f);
        CHECK(n1->gain() == 0.2f);
        CHECK(n1->decay() == 0.3f);
        CHECK(n1->fireThreshold() == 0.9f);
        CHECK(n1->fireDecay() == 0.8f);
        CHECK(n1->refractoryPeriod() == 4);

        run("/SetNeuronMinActivity n1 -1.");
        run("/SetNeuronMaxActivity n1 2.");
        run("/SetNeuronGain n1 0.01");
        run("/SetNeuronDecay n1 0.02");
        run("/SetNeuronFireThreshold n1 0.03");
        run("/SetNeuronFireDecay n1 0.04");
        run("/SetNeuronRefractoryPeriod n1 5");

        // a new activity becomes visible in the next step
        run("/SetNeuronActivity n2 0.25");
        run("/AddNeuronActivity n2 0.5");
        neurons.update();
        CHECK(neurons.neuron("n2")->activity() == 0.75f);

        CHECK(n1->minActivity() == -1.0f);
        CHECK(n1->maxActivity() == 2.0f);
        CHECK(n1->gain() == 0.01f);
        CHECK(n1->decay() == 0.02f);
        CHECK(n1->fireThreshold() == 0.03f);
        CHECK(n1->fireDecay() == 0.04f);
        CHECK(n1->refractoryPeriod() == 5);
        CHECK(error("/SetNeuronRefractoryPeriod n1 -1") != "");

        run("/ConnectNeurons _reg_^n[1-2]$ n2 -0.17 3");
        const Neuron* n2 = neurons.neuron("n2");
        CHECK(n2->inputConnectionCount() == 2);
        CHECK(connection(n1, n2)->scale() == -0.17f);
        CHECK(connection(n1, n2)->delay() == 3);
        run("/SetNeuralConnectionScale n1 n2 0.5");
        run("/SetNeuralConnectionDelay n1 n2 7");
        CHECK(connection(n1, n2)->scale() == 0.5f);
        CHECK(connection(n1, n2)->delay() == 7);
        CHECK(connection(n2, n2)->delay() == 3);
        run("/DisconnectNeurons n1 _reg_^n");
        CHECK(n2->inputConnectionCount() == 1);

        run("/RemoveNeuron _reg_^n[1-2]$");
        CHECK(neurons.neuron("n1") == nullptr);
        CHECK(neurons.neuron("n2") == nullptr);
    }

    TEST_CASE_FIXTURE(ControlWorld, "motors")
    {
        run("/CreateNeuron n 0. 0. 1. 0. 0. 1. 1. 0");
        run("/CreateDirMotor dir n worm0 1 [ 1. 0. 0. ] [ 0. 1. 0. ]");
        run("/CreateLengthMotor length n worm0 0 0.5 2. 0.");
        const DirMotor* dir = dynamic_cast<DirMotor*>(body.motorNeuron("dir"));
        const LengthMotor* length = dynamic_cast<LengthMotor*>(body.motorNeuron("length"));
        REQUIRE(dir != nullptr);
        REQUIRE(length != nullptr);
        CHECK(dir->spring() == worm0->spring(1));
        CHECK(dir->neuron() == neurons.neuron("n"));
        CHECK(dir->minDirection() == Vec3(1.0f, 0.0f, 0.0f));
        CHECK(dir->maxDirection() == Vec3(0.0f, 1.0f, 0.0f));
        CHECK(length->spring() == worm0->spring(0));
        CHECK(length->minLength() == 0.5f);
        CHECK(length->maxLength() == 2.0f);

        // a pattern can contain both kinds
        run("/SetMotorLength _reg_. [ 0. ] [ 3. ]");
        run("/SetMotorDir _reg_. [ 0. 0. 1. ] [ 1. 0. 0. ]");
        run("/SetMotorEffectScale _reg_. 0.25");
        CHECK(length->minLength() == 0.0f);
        CHECK(length->maxLength() == 3.0f);
        CHECK(dir->minDirection() == Vec3(0.0f, 0.0f, 1.0f));
        CHECK(dir->effectScale() == 0.25f);

        CHECK(error("/CreateLengthMotor length n worm0 0 0.5 2.") != "");
        CHECK(error("/CreateLengthMotor length2 n worm0 2 0.5 2.") != "");
        CHECK(error("/CreateLengthMotor length2 nobody worm0 0 0.5 2.") != "");
        CHECK(error("/CreateLengthMotor length2 n nobody 0 0.5 2.") != "");
        CHECK(body.motorNeurons().size() == 2);
        run("/RemoveMotor length");
        CHECK(body.motorNeurons().size() == 1);
        CHECK(body.motorNeuron("length") == nullptr);
    }

    TEST_CASE_FIXTURE(ControlWorld, "angle motors and sensors")
    {
        run("/CreateNeuron n 0. 0. 1. 0. 0. 1. 1. 0");
        worm0->setSpringType(SpringType::Angled);
        worm0->extend(Vec3(1.0f, 0.0f, 0.0f));
        run("/CreateAngleMotor angle n worm0 2 [ -0.5 0. -1. ] [ 1. 0.5 1. ]");
        run("/CreateAngleSensor angle n worm0 2 [ 0. 0. -0.25 ] [ 0.5 0.5 0.25 ]");
        const AngleMotor* motor = dynamic_cast<AngleMotor*>(body.motorNeuron("angle"));
        const AngleSensor* sensor = dynamic_cast<AngleSensor*>(body.sensorNeuron("angle"));
        REQUIRE(motor != nullptr);
        REQUIRE(sensor != nullptr);
        CHECK(motor->spring() == worm0->spring(2));
        CHECK(motor->minAngles() == Vec3(-0.5f, 0.0f, -1.0f));
        CHECK(motor->maxAngles() == Vec3(1.0f, 0.5f, 1.0f));
        CHECK(sensor->minAngles() == Vec3(0.0f, 0.0f, -0.25f));

        run("/SetMotorAngle angle [ 0. 0. 0. ] [ 0. 0. 0.5 ]");
        run("/SetSensorAngle angle [ 0. 0. 0. ] [ 0. 0. 0.75 ]");
        CHECK(motor->maxAngles() == Vec3(0.0f, 0.0f, 0.5f));
        CHECK(sensor->maxAngles() == Vec3(0.0f, 0.0f, 0.75f));

        CHECK(error("/CreateAngleMotor angle2 n worm0 1 [ 0. 0. 0. ] [ 1. 0. 0. ]").find("angled") != std::string::npos);
        CHECK(error("/CreateAngleSensor angle2 n worm0 1 [ 0. 0. 0. ] [ 1. 0. 0. ]").find("angled") != std::string::npos);
        CHECK(error("/CreateAngleMotor angle2 n worm0 9 [ 0. 0. 0. ] [ 1. 0. 0. ]") != "");
        CHECK(body.motorNeurons().size() == 1);
    }

    TEST_CASE_FIXTURE(ControlWorld, "sensors are not motors")
    {
        // the original software created a motor for /CreateLengthSensor, and removed motors for /RemoveSensor
        run("/CreateNeuron n 0. 0. 1. 0. 0. 1. 1. 0");
        run("/CreateDirSensor dir n worm0 1 [ 1. 0. 0. ] [ 0. 1. 0. ] 0.");
        run("/CreateLengthSensor length n worm0 0 0.5 2.");
        run("/CreateTouchSensor touch n worm0 1");
        const TouchSensor* touch = dynamic_cast<TouchSensor*>(body.sensorNeuron("touch"));
        REQUIRE(touch != nullptr);
        CHECK(touch->spring() == worm0->spring(1));
        CHECK(touch->maxTouch() == 1.0f);
        run("/SetSensorTouch touch 1. 0.25");
        CHECK(touch->minTouch() == 1.0f);
        CHECK(touch->maxTouch() == 0.25f);
        CHECK(error("/CreateTouchSensor touch n worm0 1") != "");
        CHECK(error("/CreateTouchSensor touch2 n worm0 9") != "");
        run("/RemoveSensor touch");
        run("/CreateTouchSensor touch n worm0 1 0.5 0.75");
        CHECK(dynamic_cast<TouchSensor*>(body.sensorNeuron("touch"))->minTouch() == 0.5f);
        run("/RemoveSensor touch");
        run("/CreateLengthMotor length n worm0 0 0.5 2.");
        const LengthSensor* length = dynamic_cast<LengthSensor*>(body.sensorNeuron("length"));
        const DirSensor* dir = dynamic_cast<DirSensor*>(body.sensorNeuron("dir"));
        REQUIRE(length != nullptr);
        REQUIRE(dir != nullptr);
        CHECK(length->maxLength() == 2.0f);
        CHECK(dir->maxDirection() == Vec3(0.0f, 1.0f, 0.0f));
        run("/SetSensorLength length 1. 4.");
        run("/SetSensorDir dir [ 0. 1. 0. ] [ 0. 0. 1. ]");
        CHECK(length->minLength() == 1.0f);
        CHECK(length->maxLength() == 4.0f);
        CHECK(dir->maxDirection() == Vec3(0.0f, 0.0f, 1.0f));
        CHECK(dynamic_cast<LengthMotor*>(body.motorNeuron("length"))->maxLength() == 2.0f);

        run("/RemoveSensor length");
        CHECK(body.sensorNeurons().size() == 1);
        CHECK(body.motorNeurons().size() == 1);
    }

    TEST_CASE_FIXTURE(ControlWorld, "original behaviour: a neuron is removed together with the motor and sensor of the same name")
    {
        run("/CreateNeuron n 0. 0. 1. 0. 0. 1. 1. 0");
        run("/CreateNeuron n2 0. 0. 1. 0. 0. 1. 1. 0");
        run("/CreateLengthMotor n n2 worm0 0 0.5 2.");
        run("/CreateLengthSensor n n2 worm0 0 0.5 2.");
        run("/RemoveNeuron n");
        CHECK(body.motorNeurons().empty());
        CHECK(body.sensorNeurons().empty());
        CHECK(neurons.neurons().size() == 1);
    }

    TEST_CASE_FIXTURE(ControlWorld, "boundaries")
    {
        run("/AddBoundary box 0 0 4. 0 4 4 0 4");
        Boundary* box = body.boundary("box");
        REQUIRE(box != nullptr);
        CHECK(box->vertices().size() == 4);
        run("/AddBoundary box 0 0 4. 0 4 4 0 4 0");
        CHECK(body.boundaries().size() == 1);
        CHECK(!box->outerBoundary());
        run("/AddBoundary box [ 0. 0. 1. 0. 1. 1. ] [ 1 ]");
        CHECK(box->outerBoundary());
        CHECK(box->vertices().size() == 3);

        run("/SetBoundaryContour box [ 0.7 0.1 0.9 0.2 0.8 0.81 0.6 0.81 ] [ 0. ]");
        CHECK(box->vertices().size() == 4);
        run("/SetBoundaryDepth box [ -2. 3. ]");
        run("/SetBoundaryOuter box 0");
        run("/SetBoundaryActive box 0");
        run("/SetBoundaryCollisionActive box 0");
        run("/SetBoundaryRepulsionActive box 1");
        run("/SetBoundaryWrapActive box 1");
        run("/SetBoundaryRepulsionDistance _reg_b [ 0.25 ]");
        run("/SetBoundaryRepulsionAmount box [ 0.125 ] [ 0. ]");
        run("/SetBoundaryFriction box 0.5");
        CHECK(box->friction() == 0.5f);
        CHECK(box->minDepth() == -2.0f);
        CHECK(box->maxDepth() == 3.0f);
        CHECK(!box->outerBoundary());
        CHECK(!box->active());
        CHECK(!box->collisionActive());
        CHECK(box->repulsionActive());
        CHECK(box->wrapActive());
        CHECK(box->repulsionDistance() == 0.25f);
        CHECK(box->repulsionAmount() == 0.125f);

        CHECK(error("/AddBoundary box2 0. 0. 1. 1.") != "");
        CHECK(error("/SetBoundaryContour box 0. 0. 1. 1. 1.") != "");
        CHECK(error("/SetBoundaryRepulsionAmount box [ 0.002 ] [ 2000. ]") != "");
        CHECK(box->vertices().size() == 4);
        run("/RemoveBoundary box");
        CHECK(body.boundaries().empty());
    }

    TEST_CASE_FIXTURE(ControlWorld, "assigning boundaries")
    {
        run("/AddBoundary box 0. 0. 1. 0. 1. 1.");
        run("/AddBoundary box2 0. 0. 1. 0. 1. 1.");
        const auto count = [this](const std::string& pName) { return body.segmentBoundaries(pName).size(); };

        run("/AddBoundaryAssignment worm0 box");
        CHECK(count("worm0") == 1);
        CHECK(count("worm1") == 0);
        run("/AddBoundaryAssignment box2");
        CHECK(count("worm0") == 2);
        CHECK(count("worm1") == 1);
        run("/RemoveBoundaryAssignment _reg_worm box2");
        CHECK(count("worm0") == 1);
        CHECK(count("worm1") == 0);
        run("/AddBoundaryAssignment _reg_worm box");
        CHECK(count("worm1") == 1);
        run("/RemoveBoundaryAssignment box");
        CHECK(count("worm0") == 0);
        run("/AddBoundaryAssignment _reg_worm box");
        run("/RemoveBoundaryAssignment");
        CHECK(count("worm1") == 0);
        CHECK(error("/AddBoundaryAssignment worm0 nothing") != "");
        CHECK(error("/AddBoundaryAssignment nothing") != "");
    }

    TEST_CASE_FIXTURE(ControlWorld, "filled boundaries")
    {
        run("/AddBoundary box 0. 0. 1. 0. 1. 1.");
        run("/AddBoundary box2 0. 0. 1. 0. 1. 1.");
        run("/SetBoundaryRegionVisibility box 1");
        run("/SetBoundaryRegionColor box 0.1 0.2 0.3 0.4");
        const VisualBoundary* box = visualization.visualBoundary("box");
        const VisualBoundary* box2 = visualization.visualBoundary("box2");
        REQUIRE(box != nullptr);
        REQUIRE(box2 != nullptr);
        CHECK(box->regionVisible());
        CHECK(box->regionColor() == std::array<float, 4>{ { 0.1f, 0.2f, 0.3f, 0.4f } });
        CHECK(!box2->regionVisible());
        run("/SetBoundaryRegionVisibility 1");
        run("/SetBoundaryRegionColor 0.5 0.6 0.7 0.8");
        CHECK(box2->regionVisible());
        CHECK(box->regionColor()[3] == 0.8f);
        CHECK(box2->regionColor()[0] == 0.5f);
    }

    TEST_CASE_FIXTURE(ControlWorld, "skeletons")
    {
        body.addSkeletons(1);
        run("/SetSkeletonTrackerActive 0 0");
        run("/SetSkeletonTrackerPositionOffset 0 [ 1. 2. 3. ]");
        run("/SetSkeletonTrackerPositionScale 0 [ 4. 5. 6. ]");
        run("/SetSkeletonXYFlipped 0 1");
        CHECK(!tracker.settings(0)->mActive);
        CHECK(tracker.settings(0)->mPositionOffset == Vec3(1.0f, 2.0f, 3.0f));
        CHECK(tracker.settings(0)->mPositionScale == Vec3(4.0f, 5.0f, 6.0f));
        CHECK(tracker.settings(0)->mXYFlipped);
        CHECK(error("/SetSkeletonTrackerActive 5 1") != "");

        CHECK(error("/SetSkeletonFormat 5 Kinect") != "");
        CHECK(error("/SetSkeletonFormat 0 NoSuchFormat") == "/SetSkeletonFormat: the skeleton format NoSuchFormat was not found");

        run("/AddSkeletonAttachment point worm0 [ 2 ] [ 0 ] Head");
        run("/AddSkeletonAttachment spring worm1 [ 0 ] [ 0 ] RightElbow RightHand 0.5 1");
        const SkeletonAttachment* point = body.skeletonAttachment("point");
        const SkeletonAttachment* spring = body.skeletonAttachment("spring");
        REQUIRE(point != nullptr);
        REQUIRE(spring != nullptr);
        CHECK(point->massPointIndex() == 2);
        CHECK(spring->springIndex() == 0);
        CHECK(spring->offset() == 0.5f);
        CHECK(spring->mirrored());
        run("/SetSkeletonAttachmentOffset spring 0.25");
        CHECK(spring->offset() == 0.25f);

        run("/AddSkeletonAttachment point worm0 1 0 Neck 0."); // replaces it
        CHECK(body.skeletonAttachments().size() == 2);
        CHECK(body.skeletonAttachment("point")->massPointIndex() == 1);
        CHECK(error("/AddSkeletonAttachment point worm0 1 0 Nose") == "/AddSkeletonAttachment: there is no joint 'Nose'");
        CHECK(error("/AddSkeletonAttachment point worm0 3 0 Head") != "");
        CHECK(error("/AddSkeletonAttachment spring worm0 2 0 Neck Head 0. 1") != "");
        CHECK(body.skeletonAttachments().size() == 2);
        run("/RemoveSkeletonAttachment _reg_.");
        CHECK(body.skeletonAttachments().empty());
    }

    TEST_CASE_FIXTURE(ControlWorld, "removing everything, or one creature")
    {
        body.addSkeletons(1);
        run("/CreateNeuron worm0_neuron 0. 0. 1. 0. 0. 1. 1. 0");
        run("/CreateNeuron worm1_neuron 0. 0. 1. 0. 0. 1. 1. 0");
        run("/CreateLengthMotor motor worm0_neuron worm0 0 0.5 2.");
        run("/AddBoundary box 0. 0. 1. 0. 1. 1.");

        run("/RemoveCreature worm0");
        CHECK(body.bodySegments().size() == 1);
        CHECK(body.motorNeurons().empty());
        CHECK(neurons.neuron("worm0_neuron") == nullptr);
        CHECK(neurons.neuron("worm1_neuron") != nullptr);

        run("/ClearSimulation");
        CHECK(body.bodySegments().empty());
        CHECK(body.boundaries().empty());
        CHECK(neurons.neuron("worm1_neuron") == nullptr);
        CHECK(body.skeletons().size() == 1);
        body.update(); // the skeleton still works
    }

    TEST_CASE_FIXTURE(ControlWorld, "files")
    {
        const std::string fileName = "control_listener_test_" + std::to_string(sizeof(void*)) + std::to_string(reinterpret_cast<size_t>(this)) + ".json";
        listener.setConfigFolder("no_such_folder");
        CHECK(error("/SaveSimulation " + fileName) != "");

        // files are only saved in the folder "saved"
        const auto savedTo = [&](const std::string& pName)
        {
            const std::string text = error("/SaveSimulation " + pName);
            return text.find("no_such_folder/saved/" + fileName) != std::string::npos;
        };
        CHECK(savedTo(fileName));
        CHECK(savedTo("C:/Windows/" + fileName));
        CHECK(savedTo("..\\..\\" + fileName));
        CHECK(savedTo("C:" + fileName));
        CHECK(error("/SaveSimulation program.exe") == "/SaveSimulation: the file name must end with .json");
        CHECK(error("/SaveSimulation .json") != "");
        CHECK(error("/RestoreSimulation " + fileName) == "/RestoreSimulation: the file " + fileName + " was not found");

        // files with a complete path can be loaded, and those of the original patches by their name
        SerializeTools::get().saveCreature("worm0", fileName);
        run("/RestoreCreature creature0 [ 5. 4. 0. ] [ 1. 0. 0. ] " + fileName);
        run("/RestoreCreature creature1 [ 5. 4. 0. ] [ 1. 0. 0. ] 2. " + fileName);
        CHECK(body.bodySegments("creature0").size() == 1);
        CHECK(body.bodySegments("creature1").size() == 1);
        CHECK(error("/RestoreCreature creature0 5. 4. 0. 1. 0. 0. " + fileName) != ""); // exists already
        CHECK(body.bodySegments("creature0").size() == 1);
        std::remove(fileName.c_str());
    }

    TEST_CASE_FIXTURE(ControlWorld, "what is sent to other programs")
    {
        std::vector<OscMessage> sent;
        sender.addSender("BodySender", [&](const OscMessage& pMessage) { sent.push_back(pMessage); });
        const auto count = [&]
        {
            sent.clear();
            sender.send();
            return sent.size();
        };
        run("/CreateNeuron n 0. 0. 1. 0. 0. 1. 1. 0");
        run("/RegisterBodySegment BodySender _reg_worm");
        run("/RegisterNeuron BodySender n");
        CHECK(count() == 3);
        run("/DeregisterBodySegment BodySender worm0");
        CHECK(count() == 2);
        run("/DeregisterBodySegment BodySender 1");
        CHECK(count() == 1);
        run("/DeregisterNeuron BodySender _reg_.");
        CHECK(count() == 0);
        run("/DeregisterNeuron BodySender something"); // it may be gone already
        CHECK(error("/RegisterBodySegment nobody worm0") != "");

        run("/AddBoundary box -1. -1. 1.5 -1. 1.5 1.5 -1. 1.5");
        run("/SetBoundaryDepth box -1. 1.");
        run("/AddBoundaryAssignment box");
        const auto collisions = [&]
        {
            run("/SetPointPosition worm0 2 2. 0. 0.");
            run("/SetPointPosition worm1 2 2. 1. 0.");
            body.update();
            return count();
        };
        CHECK(collisions() == 0);
        run("/RegisterCollisions BodySender _reg_worm box");
        CHECK(collisions() == 2);
        run("/DeregisterCollisions BodySender worm0 box");
        CHECK(collisions() == 1);
        run("/DeregisterCollisions worm1 box");
        CHECK(collisions() == 0);

        run("/SetBoundaryRepulsionActive box 1");
        run("/SetBoundaryRepulsionDistance box 0.25");
        run("/SetBoundaryRepulsionAmount box 0.1");
        run("/RegisterRepulsions BodySender worm0 box");
        CHECK(collisions() >= 1);
        CHECK(sent[0].mAddress == "/Repulsion");
        run("/DeregisterRepulsions worm0 box");
        CHECK(collisions() == 0);
    }

    TEST_CASE_FIXTURE(ControlWorld, "how everything is drawn")
    {
        run("/HrSurfaceScale 1.5");
        run("/HrTransWireScale 2.5");
        run("/HrLongWireScale 3.5");
        run("/HRLineWidthScale 4.5");
        run("/BlurLrSurfaceScale 5.5");
        run("/BlurLrTransWireScale 6.5");
        run("/BlurLrLongWireScale 7.5");
        run("/LRLineWidthScale 8.5");
        run("/FinalScale 9.5");
        CHECK(settings.mGlow.mSurfaceScale == 1.5f);
        CHECK(settings.mGlow.mTransWireScale == 2.5f);
        CHECK(settings.mGlow.mLongWireScale == 3.5f);
        CHECK(settings.mGlow.mLineWidthScale == 4.5f);
        CHECK(settings.mGlow.mBlurSurfaceScale == 5.5f);
        CHECK(settings.mGlow.mBlurTransWireScale == 6.5f);
        CHECK(settings.mGlow.mBlurLongWireScale == 7.5f);
        CHECK(settings.mGlow.mBlurLineWidthScale == 8.5f);
        CHECK(settings.mGlow.mFinalScale == 9.5f);

        run("/SegmentLineWidth 2.");
        run("/WingLineWidth 3.");
        run("/SetSegmentImageIndex 4");
        run("/SetWingImageIndex 5");
        run("/SetBGColor 0.1 0.2 0.3 1.");
        run("/SetLightPos 1. 2. 3.");
        run("/SetLightDiffuseScale 0.1");
        run("/SetLightAmbientScale 0.2");
        run("/SetLightSpecularScale 0.3");
        run("/SetLightSpecularPow 40.");
        CHECK(settings.mSegmentLineWidth == 2.0f);
        CHECK(settings.mWingLineWidth == 3.0f);
        CHECK(settings.mSegmentImages.mSelectedIndex == 4);
        CHECK(settings.mWingImages.mSelectedIndex == 5);
        CHECK(settings.mBackground == std::array<float, 3>{ { 0.1f, 0.2f, 0.3f } });
        CHECK(settings.mLight.mPosition == Vec3(1.0f, 2.0f, 3.0f));
        CHECK(settings.mLight.mDiffuseScale == 0.1f);
        CHECK(settings.mLight.mAmbientScale == 0.2f);
        CHECK(settings.mLight.mSpecularScale == 0.3f);
        CHECK(settings.mLight.mSpecularPow == 40.0f);

        run("/ToggleRenderBoundaries");
        run("/ToggleRenderSkeletons");
        CHECK(!settings.mShowBoundaries);
        CHECK(settings.mShowSkeletons);
        run("/ToggleRenderBoundaries");
        CHECK(settings.mShowBoundaries);

        CHECK(error("/LrSurfaceScale 1.").find("has no effect") != std::string::npos);
        ControlListener withoutPicture(sender, tracker);
        CHECK_THROWS_AS(withoutPicture.execute(message("/FinalScale 1.")), OscException);
    }

    TEST_CASE_FIXTURE(ControlWorld, "styles of segments")
    {
        // the value comes first
        run("/SegmentColor [ 1. 0.5 0.25 0.75 ] _reg_worm0");
        run("/SegmentWidthScale [ 2. ] worm1");
        run("/SegmentTextureOffset 0.1 0.2 -1");
        run("/SegmentTextureScale 0.3 0.4 -1");
        run("/SegmentTextureColorScale 0.5 -1");
        run("/SegmentTextureAlphaScale 0.6 0");
        run("/SegmentTwistStripeScale 0.25 worm1");
        CHECK(visualization.visualBodySegment("worm1")->style().mTwistStripeScale == 0.25f);
        CHECK(visualization.visualBodySegment("worm0")->style().mTwistStripeScale == VisualStyle().mTwistStripeScale);
        const VisualStyle& style0 = visualization.visualBodySegment("worm0")->style();
        const VisualStyle& style1 = visualization.visualBodySegment("worm1")->style();
        CHECK(style0.mColor == std::array<float, 4>{ { 1.0f, 0.5f, 0.25f, 0.75f } });
        CHECK(style1.mWidthScale == 2.0f);
        CHECK(style0.mTextureOffset == Vectorf<2>(0.1f, 0.2f));
        CHECK(style1.mTextureScale == Vectorf<2>(0.3f, 0.4f));
        CHECK(style1.mTextureColorScale == 0.5f);
        CHECK(style0.mTextureAlphaScale == 0.6f);
        CHECK(style1.mTextureAlphaScale != 0.6f);

        // original behaviour: also for segments that are added later
        create("new", 3.0f);
        visualization.update();
        CHECK(visualization.visualBodySegment("new")->style().mWidthScale == 2.0f);
    }

    TEST_CASE_FIXTURE(ControlWorld, "wings")
    {
        create("worm2", 2.0f);
        run("/AddWing worm0 worm1");
        run("/AddWing worm1 worm2");
        REQUIRE(visualization.visualBodyWings().size() == 2);
        const VisualStyle& style0 = visualization.visualBodyWings()[0]->style();
        const VisualStyle& style1 = visualization.visualBodyWings()[1]->style();

        run("/WingTextureColorScale 0.1 -1");
        CHECK(style0.mTextureColorScale == 0.1f);
        CHECK(style1.mTextureColorScale == 0.1f);
        run("/WingTextureColorScale 0.2 1");
        CHECK(style0.mTextureColorScale == 0.1f);
        CHECK(style1.mTextureColorScale == 0.2f);
        run("/WingTextureColorScale 0.3 _reg_worm0");
        CHECK(style0.mTextureColorScale == 0.3f);
        CHECK(style1.mTextureColorScale == 0.2f);
        run("/WingColor [ 0.1 0.2 0.3 0.4 ] worm1 worm2");
        CHECK(style1.mColor[3] == 0.4f);
        CHECK(style0.mColor[3] != 0.4f);
        CHECK(error("/WingTextureColorScale 0.3 2") != "");
        CHECK(error("/WingTextureColorScale 0.3 worm0 worm2") != "");
        CHECK(error("/AddWing worm0") != "");
        CHECK(error("/AddWing worm0 nobody") != "");

        run("/RemoveWing worm0 worm1");
        CHECK(visualization.visualBodyWings().size() == 1);
    }

    TEST_CASE_FIXTURE(ControlWorld, "random values never cause a crash")
    {
        const std::vector<OscValue> texts = { "worm0", "worm1", "n", "m", "box", "_reg_.", "_reg_[", "", "Head" };
        const std::vector<OscValue> integers = { 0, 1, 2, -1, 99 };
        const std::vector<OscValue> floats = { 0.0f, 1.0f, 0.5f, -3.0f };
        const std::vector<std::string> names = listener.commandNames();
        const std::set<std::string> files = { "/SaveSimulation", "/SaveCreature", "/SaveVisualization" };
        unsigned int random = 1;
        const auto next = [&random](size_t pCount)
        {
            random = random * 1103515245u + 12345u;
            return (random >> 16) % pCount;
        };

        // the error for wrong values contains the signatures of the command
        std::map<std::string, std::vector<std::string>> signatures;
        for (const std::string& name : names)
        {
            std::string text;
            try
            {
                listener.execute(OscMessage(name, { "x", 1, "x", 1, "x", 1, "x" }));
            }
            catch (const OscException& exception)
            {
                text = exception.what();
            }
            for (size_t start = text.find('('); start != std::string::npos; start = text.find('(', start + 1)) signatures[name].push_back(text.substr(start + 1, text.find(')', start) - start - 1));
        }

        int executedCount = 0;
        for (int i = 0; i < 30000; ++i)
        {
            if (i % 200 == 0)
            {
                for (const std::string text : { "/RemoveBodySegment -1", "/AddBodySegment worm0 0. 0. 0. 1. 0. 0. 0 1. 0.", "/AddBodySegment worm1 0. 1. 0. 1. 0. 0. 0 1. 0.", "/ExtendBodySegment worm0 1. 0. 0. 0.", "/CreateNeuron n 0. 0. 1. 0. 0. 1. 1. 0", "/CreateLengthMotor m n worm0 0 0.5 2.", "/AddBoundary box 0. 0. 1. 0. 1. 1." }) error(text);
            }

            OscMessage command(names[next(names.size())]);
            if (files.count(command.mAddress) > 0) continue;
            const std::vector<std::string>& candidates = signatures[command.mAddress];
            if (candidates.empty()) continue;

            std::istringstream signature(candidates[next(candidates.size())]);
            std::string token;
            while (signature >> token)
            {
                const int count = token.size() == 1 ? 1 : token.back() == '*' ? static_cast<int>(next(5)) * 2 : token[1] - '0';
                command.mValues.push_back("[");
                for (int vI = 0; vI < count; ++vI)
                {
                    const std::vector<OscValue>& values = token[0] == 'f' ? floats : token[0] == 'i' || (token[0] == 't' && next(3) == 0) ? integers : texts;
                    command.mValues.push_back(values[next(values.size())]);
                }
                command.mValues.push_back("]");
            }
            try
            {
                listener.execute(command);
                ++executedCount;
            }
            catch (const OscException&)
            {}
            // the values can make the simulation unstable, so the steps are not calculated each time
            if (i % 50 == 0 && body.springStepCount() < 100) body.update();
            if (i % 50 == 0) visualization.update();
        }
        CHECK(executedCount > 5000);
    }

    TEST_CASE_FIXTURE(ControlWorld, "the table of commands for the Max patch contains all commands with the right values")
    {
        std::ifstream file;
        for (const std::string folder : { "", "../", "../../", "../../../", "../../../../" }) // the tests can run in different folders
        {
            file.open(folder + "max/generator/commands.txt");
            if (file.is_open()) break;
            file.clear();
        }
        REQUIRE(file.is_open());

        listener.setConfigFolder("a folder that does not exist"); // so that nothing is saved

        std::set<std::string> addresses;
        std::string line;
        while (std::getline(file, line))
        {
            if (!line.empty() && line.back() == '\r') line.pop_back();
            if (line.empty() || line[0] != '/') continue;

            const std::vector<std::string> columns = split(line, " |");
            REQUIRE_MESSAGE(columns.size() == 4, line);
            addresses.insert(columns[0]);

            for (const bool optional : { true, false })
            {
                // the objects don't exist, so most commands are refused, but not because of their values
                std::string error;
                try
                {
                    listener.execute(createMessage(columns[0], columns[2], optional));
                }
                catch (const std::exception& exception)
                {
                    error = exception.what();
                }
                CHECK_MESSAGE(error.find("wrong values") == std::string::npos, error);
                CHECK_MESSAGE(error.find("unknown command") == std::string::npos, error);
                CHECK_MESSAGE(error.find("supported") == std::string::npos, error);
            }
        }

        const std::vector<std::string> names = listener.commandNames();
        CHECK(addresses.size() == names.size());
        for (const std::string& name : names) CHECK_MESSAGE(addresses.count(name) == 1, name);
    }
}
