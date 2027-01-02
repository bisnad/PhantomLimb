/** \file test_skeleton_format.cpp
*   Skeletons of different tracking systems.
*/

#include "doctest.h"
#include "dab_pl_control_listener.h"
#include "dab_pl_evo_creature.h"
#include "dab_pl_evo_skeleton_fitness.h"
#include "dab_pl_osc_message.h"
#include "dab_pl_serialize_exception.h"
#include "dab_pl_serialize_tools.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_dir_sensor.h"
#include "dab_pl_sim_dir_spring.h"
#include "dab_pl_sim_neural_simulation.h"
#include "dab_pl_simulation_sender.h"
#include "dab_pl_skeleton_recorder.h"
#include "dab_pl_skeleton_tracker.h"

#include <set>
#include <string>
#include <vector>

using namespace dab::pl;

namespace
{

typedef Vectorf<3> Vec3;
typedef std::shared_ptr<const SkeletonFormat> Format;

/// The folder of the project, also if this source file was compiled with a relative path.
std::string
projectFolder()
{
    const std::string file = __FILE__;
    const size_t end = file.find_last_of("/\\");
    return (end == std::string::npos ? std::string(".") : file.substr(0, end)) + "/..";
}

Format loadConfig(const std::string& pName) { return SkeletonFormat::load(projectFolder() + "/configs/skeleton/" + pName + "_config.json"); }

Format leg() { return SkeletonFormat::parse(R"({ "jointNames": [ "foot", "hip", "Id" ], "jointParents": [ 2, -1, 1 ] })", "leg"); }

SkeletonTrackData
pose(const Format& pFormat, float pOffset = 0.0f)
{
    SkeletonTrackData data(pFormat);
    data.mValid = true;
    for (size_t jI = 0; jI < data.mPositions.size(); ++jI) data.mPositions[jI] = Vec3(0.1f * jI + pOffset, 0.05f * (jI % 4), 0.02f * (jI % 3));
    return data;
}

struct FormatWorld
{
    FormatWorld()
    : body(BodySimulation::get())
    , neurons(NeuralSimulation::get())
    {
        reset();
    }

    ~FormatWorld()
    {
        reset();
        CHECK(body.sensorNeurons().empty());
        CHECK(neurons.neurons().empty());
        CHECK(SpringSimulation::get().massPoints().empty());
    }

    void reset()
    {
        body.removeBodySegments();
        body.removeSkeletons();
        body.removeBoundaries();
        while (!neurons.neurons().empty()) delete neurons.neurons().back();
    }

    BodySegment* createSegment()
    {
        BodySegment* segment = new BodySegment("string", Vec3(1, 1, 1));
        for (int i = 0; i < 4; ++i) segment->extend(Vec3(0.05f, 0, 0));
        return segment;
    }

    BodySimulation& body;
    NeuralSimulation& neurons;
};

} // namespace

TEST_SUITE("SkeletonFormat")
{

TEST_CASE("the files in configs/skeleton")
{
    std::string name;
    int jointCount = 0;
    SUBCASE("") { name = "Mediapipe"; jointCount = 33; }
    SUBCASE("") { name = "XSensLive"; jointCount = 23; }

    const Format format = loadConfig(name);
    CHECK(format->name() == name);
    CHECK(format->jointCount() == jointCount);
    CHECK(format->bones().size() == jointCount - 1);
    CHECK(format->lines().size() == jointCount - 1);

    // each bone starts where another one ends, and each joint has one
    std::set<int> reached = { format->bones().front().mJoint1 };
    for (const SkeletonFormat::Bone& bone : format->bones())
    {
        CHECK(reached.count(bone.mJoint1) == 1);
        CHECK(reached.insert(bone.mJoint2).second);
    }
    CHECK(reached.size() == jointCount);
}

TEST_CASE("the Kinect format is the built-in one")
{
    const Format format = loadConfig("Kinect");
    CHECK(*format == *SkeletonFormat::standard());
    CHECK(format->name() == SkeletonFormat::standard()->name());
    CHECK(*SkeletonFormat::parse(format->serialize(), "") == *format);
    CHECK(format->limbs().size() == 8);
    CHECK(format->lines().size() == 14 + 2);
    for (const char* name : { "Kinect", "Mediapipe", "XSensLive" }) CHECK(loadConfig(name)->warnings().empty());

    // other ranges are another format, and are saved with the simulation
    std::string text = format->serialize();
    text.replace(text.find("\"TorsoNeck\""), 11, "\"Other\"");
    CHECK(*SkeletonFormat::parse(text, "") != *format);

    // files with such a skeleton look like those of the original software
    FormatWorld world;
    world.body.addSkeletons(1, format);
    CHECK(SerializeTools::get().serializeSimulation().find("\"Format\"") == std::string::npos);
}

TEST_CASE("the old range of the head sensor is not used any more")
{
    FormatWorld world;
    world.body.addSkeletons(1);
    const auto sensor = [&] { return dynamic_cast<DirSensor*>(world.body.sensorNeuron("Skeleton0_NeckHeadDirSensor")); };
    sensor()->setMinDirection(Vec3(0.30995f, 0, 0));
    sensor()->setMaxDirection(Vec3(1.48123f, 0.999604f, 0));
    sensor()->setEffectScale(0.5f);
    const std::string old = SerializeTools::get().serializeSimulation();
    sensor()->setMinDirection(Vec3(0.2f, 0, 0));
    const std::string other = SerializeTools::get().serializeSimulation();

    world.reset();
    SerializeTools::get().deserializeSimulation(old);
    CHECK(sensor()->minDirection() == Vec3(0, -1, 0));
    CHECK(sensor()->maxDirection() == Vec3(2, 1, 0));
    CHECK(sensor()->effectScale() == 0.5f);
    world.reset();
    SerializeTools::get().deserializeSimulation(other);
    CHECK(sensor()->minDirection() == Vec3(0.2f, 0, 0));
}

TEST_CASE("children are used if the lists contradict each other")
{
    const Format format = SkeletonFormat::parse(R"({ "jointNames": [ "a", "b", "c" ], "jointChildren": [ [1], [2], [] ], "jointParents": [ -1, 0, 0 ] })", "x");
    REQUIRE(format->warnings().size() == 1);
    CHECK(format->warnings()[0] == "the parent of c is 1 in jointChildren, but 0 in jointParents");
    CHECK(format->bones()[1].mJoint1 == 1);
    CHECK(SkeletonFormat::parse(R"({ "jointNames": [ "a", "b" ], "jointChildren": [ [1], [] ] })", "x")->warnings().empty());
}

TEST_CASE("wrong formats are found")
{
    for (const char* text : {
        "", "{}", "[]",
        R"({ "jointNames": [ "a", "b" ] })",
        R"({ "jointNames": [ "a", 5 ], "jointParents": [ -1, 0 ] })",
        R"({ "jointNames": [ "a" ], "jointParents": [ -1 ] })",
        R"({ "jointNames": [ "a", "a" ], "jointParents": [ -1, 0 ] })",
        R"({ "jointNames": [ "a", "" ], "jointParents": [ -1, 0 ] })",
        R"({ "jointNames": [ "a", "b" ], "jointParents": [ -1 ] })",
        R"({ "jointNames": [ "a", "b" ], "jointParents": [ -1, -1 ] })",
        R"({ "jointNames": [ "a", "b" ], "jointParents": [ -1, 2 ] })",
        R"({ "jointNames": [ "a", "b" ], "jointParents": [ 1, 0 ] })",
        R"({ "jointNames": [ "a", "b", "c" ], "jointParents": [ -1, 2, 1 ] })",
        R"({ "jointNames": [ "a", "b" ], "jointChildren": [ [1] ] })",
        R"({ "jointNames": [ "a", "b" ], "jointChildren": [ [2], [] ] })",
        R"({ "jointNames": [ "a", "b" ], "jointChildren": [ [1, 1], [] ] })",
        R"({ "jointNames": [ "a", "b" ], "jointChildren": 5 })",
        R"({ "jointNames": [ "a", "b" ], "jointParents": [ -1, 0 ], "boneNames": [ "", "" ] })",
        R"({ "jointNames": [ "a", "b" ], "jointParents": [ -1, 0 ], "sensorRanges": [ [0, 0, 1, 1] ] })",
        R"({ "jointNames": [ "a", "b" ], "jointParents": [ -1, 0 ], "limbs": [ 0 ] })",
        R"({ "jointNames": [ "a", "b" ], "jointParents": [ -1, 0 ], "limbs": [ 2 ] })",
        R"({ "jointNames": [ "a", "b" ], "jointParents": [ -1, 0 ], "additionalLines": [ [0, 2] ] })" })
    {
        CAPTURE(text);
        CHECK_THROWS_AS(SkeletonFormat::parse(text, "x"), SerializeException);
    }
    CHECK_THROWS_AS(SkeletonFormat::load("missing.json"), SerializeException);
}

TEST_CASE("formats are equal if their joints are")
{
    CHECK(*leg() == *leg());
    CHECK(*leg() != *SkeletonFormat::standard());
    CHECK(*SkeletonFormat::parse(leg()->serialize(), "") == *leg());
    CHECK(SkeletonFormat::parse(leg()->serialize(), "")->name() == "leg");
}

TEST_CASE("neurons and sensors")
{
    FormatWorld world;
    world.body.addSkeletons(1, leg());
    CHECK(world.neurons.neurons().size() == 3);
    CHECK(world.body.sensorNeurons().size() == 2);

    // from the hip (1) over Id (2) to the foot (0): first straight, then bent
    SkeletonTrackData data(leg());
    data.mValid = true;
    data.mPositions = { Vec3(2, 0, 0), Vec3(0, 0, 0), Vec3(1, 0, 0) };
    const auto footActivity = [&]
    {
        world.body.updateSkeleton(data);
        world.body.updateSensors();
        world.neurons.update();
        return world.neurons.neuron("Skeleton0_footNeuron")->activity();
    };
    CHECK(footActivity() == doctest::Approx(0.5f));
    data.mPositions[0] = Vec3(1, -1, 0);
    CHECK(footActivity() == doctest::Approx(1.0f));
    CHECK(world.body.sensorNeuron("Skeleton0_footDirSensor")->spring()->massPoint1()->position() == Vec3(1, 0, 0));
}

TEST_CASE("a skeleton can change its format")
{
    FormatWorld world;
    world.body.addSkeletons(2);
    Neuron* neuron = new Neuron("neuron", 0, 0, 1, 0, 0, 1, 1, 0);
    world.neurons.neuron("Skeleton0_HeadNeuron")->connect(neuron);
    world.neurons.neuron("Skeleton0_TorsoNeuron")->connect(neuron);

    // one of the joints stays
    const Format format = SkeletonFormat::parse(R"({ "jointNames": [ "Root", "Head" ], "jointParents": [ -1, 0 ] })", "x");
    SkeletonTrackData data = pose(format);
    data.mValid = false;
    world.body.updateSkeleton(data);
    CHECK_MESSAGE(world.body.skeleton(0)->format() == SkeletonFormat::standard(), "only visible persons change the format");

    data.mValid = true;
    world.body.updateSkeleton(data);
    CHECK(world.body.skeleton(0)->active());
    CHECK(*world.body.skeleton(0)->format() == *format);
    CHECK(world.body.skeleton(0)->jointPosition(1) == data.mPositions[1]);
    CHECK(world.neurons.neurons("^Skeleton0_").size() == 2);
    CHECK(world.body.sensorNeurons("^Skeleton0_").size() == 1);
    CHECK(world.neurons.connection("Skeleton0_HeadNeuron", "neuron") != nullptr);
    CHECK(world.neurons.connections().size() == 1);
    CHECK_MESSAGE(world.neurons.neurons("^Skeleton1_").size() == 15, "the other skeleton stays as it is");
    world.body.update();

    world.body.updateSkeleton(pose(SkeletonFormat::standard()));
    CHECK(world.neurons.neurons("^Skeleton0_").size() == 15);
    CHECK(world.body.sensorNeurons("^Skeleton0_").size() == 14);

    // the wrong number of positions
    data.mPositions.pop_back();
    world.body.updateSkeleton(data);
    CHECK(world.body.skeleton(0)->format() == SkeletonFormat::standard());
}

TEST_CASE("attachments wait for their joints")
{
    FormatWorld world;
    BodySegment* segment = world.createSegment();
    const float mass = segment->massPoint(0)->mass();
    world.body.addSkeletons(1);
    SkeletonAttachment* attachment = new SkeletonAttachment("a", "string", 0, 0, "left_wrist");
    world.body.updateSkeleton(pose(SkeletonFormat::standard()));
    CHECK_FALSE(attachment->valid());
    CHECK_FALSE(attachment->update());

    const SkeletonTrackData data = pose(loadConfig("Mediapipe"));
    world.body.updateSkeleton(data);
    CHECK(attachment->valid());
    CHECK(attachment->update());
    CHECK((segment->massPoint(0)->position() - data.mPositions[15]).norm() < 1e-5f);
    CHECK(segment->massPoint(0)->mass() == 0.0f);

    world.body.updateSkeleton(pose(SkeletonFormat::standard()));
    CHECK_FALSE(attachment->update());
    CHECK(segment->massPoint(0)->mass() == mass);
}

TEST_CASE("each tracker has its own format")
{
    FormatWorld world;
    world.body.addSkeletons(4);
    SkeletonTracker tracker;
    SkeletonTrackerSettings settings;
    settings.mSkeletonIdOffset = 2;
    tracker.configure(1, settings);

    CHECK(tracker.setFormat(0, loadConfig("Mediapipe")));
    CHECK(tracker.setFormat(1, loadConfig("XSensLive")));
    CHECK_FALSE(tracker.setFormat(2, leg()));
    const int jointCounts[] = { 33, 33, 23, 23 };
    for (int sI = 0; sI < 4; ++sI) CHECK(world.body.skeleton(sI)->format()->jointCount() == jointCounts[sI]);
    CHECK(tracker.hasJoint("left_wrist"));
    CHECK(tracker.hasJoint("Pelvis"));
    CHECK_FALSE(tracker.hasJoint("Torso"));

    CHECK(tracker.receive("/tracker0/skeleton1", true, std::vector<float>(33 * 3, 0.25f)));
    CHECK(tracker.receive("/tracker1/skeleton1", true, std::vector<float>(23 * 3, 0.5f)));
    CHECK_FALSE(tracker.receive("/tracker0/skeleton0", true, std::vector<float>(45, 0.5f)));
    CHECK(world.body.skeleton(1)->jointPosition(32) == Vec3(0.25f, 0.75f, 0.25f));
    CHECK(world.body.skeleton(3)->jointPosition(22) == Vec3(0.5f, 0.5f, 0.5f));
    CHECK_FALSE(world.body.skeleton(0)->active());
}

TEST_CASE("the format can be selected with a command")
{
    FormatWorld world;
    world.createSegment();
    SimulationSender sender;
    SkeletonTracker tracker;
    ControlListener listener(sender, tracker);
    listener.setConfigFolder(projectFolder() + "/configs");

    listener.execute(OscMessage("/SetSkeletonFormat", { 0, std::string("Mediapipe") }));
    CHECK(tracker.settings(0)->mFormat->name() == "Mediapipe");

    // before the skeleton exists
    listener.execute(OscMessage("/AddSkeletonAttachment", { std::string("a"), std::string("string"), 0, 0, std::string("left_wrist") }));
    CHECK(world.body.skeletonAttachment("a")->joint1() == "left_wrist");
    CHECK_THROWS(listener.execute(OscMessage("/AddSkeletonAttachment", { std::string("b"), std::string("string"), 0, 0, std::string("LeftHand") })));

    listener.execute(OscMessage("/SetSkeletonFormat", { 0, std::string("Kinect") }));
    CHECK(*tracker.settings(0)->mFormat == *SkeletonFormat::standard());
}

TEST_CASE("simulations contain the format")
{
    FormatWorld world;
    world.createSegment();
    world.body.addSkeletons(2);
    world.body.updateSkeleton(pose(leg()));
    new SkeletonAttachment("a", "string", 1, 0, "Id", "foot", 0.1f);
    new SkeletonAttachment("b", "string", 3, 5, "anything"); // there is no skeleton 5
    new SkeletonAttachment("c", "string", 4, 0, "LeftHand"); // not in this format
    world.neurons.neuron("Skeleton0_footNeuron")->connect(new Neuron("neuron", 0, 0, 1, 0, 0, 1, 1, 0));
    new DirSensor("sensor", "neuron", "string", 0);
    world.body.sensorNeuron("Skeleton0_footDirSensor")->setEffectScale(0.3f);

    SerializeTools& tools = SerializeTools::get();
    const std::string text = tools.serializeSimulation();
    world.reset();
    SUBCASE("without skeletons") {}
    SUBCASE("with skeletons of another format") { world.body.addSkeletons(2, loadConfig("XSensLive")); }
    tools.deserializeSimulation(text);

    CHECK(*world.body.skeleton(0)->format() == *leg());
    CHECK(world.body.skeleton(0)->format()->name() == "leg");
    CHECK(world.body.skeleton(0)->active());
    CHECK(world.body.skeleton(0)->jointPosition(2) == pose(leg()).mPositions[2]);
    CHECK(world.body.skeleton(1)->format() == SkeletonFormat::standard());
    CHECK(world.body.sensorNeuron("Skeleton0_footDirSensor")->effectScale() == 0.3f);
    CHECK(world.neurons.connection("Skeleton0_footNeuron", "neuron") != nullptr);
    CHECK(world.body.skeletonAttachment("a")->joint2() == "foot");
    CHECK(world.body.skeletonAttachment("b")->joint1() == "anything");
    CHECK(world.body.skeletonAttachment("c") == nullptr);
}

TEST_CASE("recordings contain the format")
{
    FormatWorld world;
    world.body.addSkeletons(1);
    SkeletonRecorder recorder;
    recorder.record(pose(SkeletonFormat::standard()));
    for (float offset : { 0.1f, 0.2f }) recorder.record(pose(leg(), offset)); // one of the joints is called Id
    CHECK_MESSAGE(recorder.frames().size() == 2, "a recording has only one format");

    SkeletonRecorder loaded;
    loaded.deserialize(recorder.serialize());
    REQUIRE(loaded.frames().size() == 2);
    CHECK(loaded.frames()[1].mSkeletonId == 0);
    CHECK(loaded.frames()[1].mPositions == recorder.frames()[1].mPositions);
    loaded.play();
    CHECK(*world.body.skeleton(0)->format() == *leg());
    CHECK(world.body.skeleton(0)->jointPosition(0).x() == 0.1f);
}

TEST_CASE("fitness functions work with other formats")
{
    FormatWorld world;
    world.createSegment();
    world.body.addSkeletons(1, leg());

    // as straight as the creature
    SkeletonTrackData data(leg());
    data.mValid = true;
    data.mPositions = { Vec3(2, 0, 0), Vec3(0, 0, 0), Vec3(1, 0, 0) };
    world.body.updateSkeleton(data);

    SkeletonSpreadFitness fitness;
    const auto measure = [&]
    {
        fitness.start(Creature("string"));
        fitness.update(Creature("string"));
        return fitness.value();
    };
    CHECK(measure() == doctest::Approx(0.0f).epsilon(0.001));
    data.mPositions[0] = Vec3(1, 1, 0);
    world.body.updateSkeleton(data);
    CHECK(measure() < -0.1f);
}

} // TEST_SUITE
