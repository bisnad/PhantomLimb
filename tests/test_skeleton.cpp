/** \file test_skeleton.cpp
*   Skeletons, their attachments to creatures, and the messages of the tracking software.
*/

#include "doctest.h"
#include "dab_pl_serialize_tools.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_dir_sensor.h"
#include "dab_pl_sim_dir_spring.h"
#include "dab_pl_sim_leapfrog_solver.h"
#include "dab_pl_sim_neural_simulation.h"
#include "dab_pl_skeleton_tracker.h"

#include <limits>
#include <string>
#include <vector>

using namespace dab::pl;

namespace
{

typedef Vectorf<3> Vec3;

/// One skeleton, and a creature with five mass points.
struct SkeletonWorld
{
    SkeletonWorld()
    : body(BodySimulation::get())
    , springs(SpringSimulation::get())
    , neurons(NeuralSimulation::get())
    {
        reset();
        body.addSkeletons(1);
        segment = createSegment("string");
    }

    ~SkeletonWorld()
    {
        reset();
        CHECK(body.sensorNeurons().empty());
        CHECK(body.skeletonAttachments().empty());
        CHECK(neurons.neurons().empty());
        CHECK(springs.massPoints().empty());
    }

    void reset()
    {
        body.removeBodySegments();
        body.removeSkeletons();
        body.removeBoundaries();
        while (!neurons.neurons().empty()) delete neurons.neurons().back();
        springs.setSpace(SimulationSpace::Spatial);
        springs.setGravity(Vec3::Zero());
        springs.setDamping(0.1f);
        springs.setViscosityScale(0.02f);
        springs.setPropulsionScale(0.02f);
        body.setSolver(LeapFrogSolver::get());
        body.setSpringSimStepSize(0.05f);
        body.setSpringSimStepCount(10);
    }

    BodySegment* createSegment(const std::string& pName)
    {
        BodySegment* newSegment = new BodySegment(pName, Vec3(1, 1, 1));
        for (int i = 0; i < 4; ++i) newSegment->extend(Vec3(0.05f, 0, 0));
        return newSegment;
    }

    /// All joints at different positions.
    static SkeletonTrackData pose(const Vec3& pOffset = Vec3::Zero())
    {
        SkeletonTrackData data;
        data.mValid = true;
        for (int jI = 0; jI < data.mFormat->jointCount(); ++jI) data.mPositions[jI] = Vec3(0.1f * jI, 0.05f * (jI % 4), 0.02f * (jI % 3)) + pOffset;
        return data;
    }

    float activity(SkeletonJoint pJoint) const { return neurons.neuron(Skeleton::neuronName(0, pJoint))->activity(); }

    BodySimulation& body;
    SpringSimulation& springs;
    NeuralSimulation& neurons;
    BodySegment* segment;
};

bool near(const Vec3& pA, const Vec3& pB, float pDistance = 1e-5f) { return (pA - pB).norm() < pDistance; }

std::string replaced(std::string pText, const std::string& pOld, const std::string& pNew)
{
    const size_t position = pText.find(pOld);
    REQUIRE(position != std::string::npos);
    return pText.replace(position, pOld.size(), pNew);
}

} // namespace

TEST_SUITE("Skeleton")
{

TEST_CASE("skeletons have a neuron for each joint and a sensor for each bone")
{
    SkeletonWorld world;
    world.body.addSkeletons(2);
    CHECK(world.body.skeletons().size() == 3);
    CHECK(world.body.skeleton(2)->id() == 2);
    CHECK(world.body.skeleton(3) == nullptr);
    CHECK(world.neurons.neurons().size() == 3 * 15);
    CHECK(world.body.sensorNeurons().size() == 3 * 14);
    CHECK(world.neurons.neuron("Skeleton2_LeftHandNeuron") != nullptr);
    CHECK(world.body.sensorNeuron("Skeleton1_LeftElbowHandDirSensor")->neuron() == world.neurons.neuron("Skeleton1_LeftHandNeuron"));
    CHECK(world.body.sensorNeuron("Skeleton0_TorsoNeckDirSensor")->neuron() == world.neurons.neuron("Skeleton0_NeckNeuron"));

    // they are not part of the spring simulation
    CHECK(world.springs.springs().size() == 4);

    world.body.removeSkeletons();
    CHECK(world.neurons.neurons().empty());
    CHECK(world.body.sensorNeurons().empty());
}

TEST_CASE("joint names")
{
    const SkeletonFormat& format = *SkeletonFormat::standard();
    CHECK(format.jointCount() == 15);
    for (int jI = 0; jI < format.jointCount(); ++jI) CHECK(format.findJoint(Skeleton::jointName(static_cast<SkeletonJoint>(jI))) == jI);
    CHECK(format.findJoint("Nose") == -1);
    CHECK(Skeleton::jointName(SkeletonJoint::RightFoot) == "RightFoot");
}

TEST_CASE("skeletons follow the tracking data")
{
    SkeletonWorld world;
    const Skeleton& skeleton = *world.body.skeleton(0);
    CHECK_FALSE(skeleton.active());

    SkeletonTrackData data = world.pose();
    world.body.updateSkeleton(data);
    CHECK(skeleton.active());
    CHECK(skeleton.jointPosition(SkeletonJoint::LeftHand) == data.position(SkeletonJoint::LeftHand));

    // the last position is kept if the person disappears
    SkeletonTrackData invisible;
    for (Vec3& position : invisible.mPositions) position = Vec3::Zero();
    world.body.updateSkeleton(invisible);
    CHECK_FALSE(skeleton.active());
    CHECK(skeleton.jointPosition(SkeletonJoint::LeftHand) == data.position(SkeletonJoint::LeftHand));

    // invalid data is ignored
    world.body.updateSkeleton(data);
    SkeletonTrackData broken = world.pose(Vec3(1, 1, 1));
    broken.mPositions[14].x() = std::numeric_limits<float>::quiet_NaN();
    world.body.updateSkeleton(broken);
    CHECK(skeleton.active());
    CHECK(skeleton.jointPosition(SkeletonJoint::Torso) == data.position(SkeletonJoint::Torso));

    // unknown skeletons
    for (int id : { -1, 1 })
    {
        data.mSkeletonId = id;
        data.mValid = false;
        world.body.updateSkeleton(data);
        CHECK(skeleton.active());
    }
}

TEST_CASE("bending an arm changes the neuron of the hand")
{
    SkeletonWorld world;
    SkeletonTrackData data = world.pose();
    data.position(SkeletonJoint::LeftShoulder) = Vec3(0, 0, 0);
    data.position(SkeletonJoint::LeftElbow) = Vec3(0, 1, 0);

    const auto handActivity = [&](const Vec3& pForearm)
    {
        data.position(SkeletonJoint::LeftHand) = data.position(SkeletonJoint::LeftElbow) + pForearm;
        world.body.updateSkeleton(data);
        world.body.updateSensors();
        world.neurons.update();
        return world.activity(SkeletonJoint::LeftHand);
    };

    // relative to the upper arm: straight, to both sides, and back
    const float straight = handActivity(Vec3(0, 0.5f, 0));
    const float left = handActivity(Vec3(-0.5f, 0, 0));
    const float right = handActivity(Vec3(0.5f, 0, 0));
    const float halfRight = handActivity(Vec3(0.5f, 0.5f, 0));

    // the differences in x and y direction are scaled to the range of the sensor and added up
    CHECK(straight == doctest::Approx(0.999715f / (0.99546f + 0.999715f)).epsilon(0.001));
    CHECK(left == doctest::Approx(1.0f / 1.93525f).epsilon(0.01));
    CHECK(right == doctest::Approx(1.0f));
    CHECK(halfRight > straight);
    CHECK(halfRight <= 1.0f);
}

TEST_CASE("bones start and end at the right joints")
{
    SkeletonWorld world;
    const SkeletonTrackData data = world.pose();
    world.body.updateSkeleton(data);

    const auto bone = [&](const std::string& pName) { return world.body.sensorNeuron("Skeleton0_" + pName + "DirSensor")->spring(); };
    CHECK(bone("TorsoNeck")->massPoint2()->position() == data.position(SkeletonJoint::Neck));
    CHECK(bone("NeckHead")->massPoint1()->position() == data.position(SkeletonJoint::Neck));
    CHECK(bone("LeftHipKnee")->massPoint1()->position() == data.position(SkeletonJoint::LeftHip));
    CHECK(bone("RightHipKnee")->massPoint1()->position() == data.position(SkeletonJoint::RightHip));
}

TEST_CASE("a skeleton uses the neurons of a creature that was loaded before")
{
    SkeletonWorld world;
    world.body.removeSkeletons();
    Neuron* hand = new Neuron("Skeleton0_LeftHandNeuron", 0.5f, 0, 1, 0, 0, 0, 0, 0);
    hand->connect(new Neuron("other", 0, 0, 1, 0, 0, 1, 1, 0));

    world.body.addSkeletons(1);
    CHECK(world.neurons.neurons("LeftHand").size() == 1);
    CHECK(world.neurons.neuron("Skeleton0_LeftHandNeuron") == hand);
    CHECK(world.body.sensorNeuron("Skeleton0_LeftElbowHandDirSensor")->neuron() == hand);
    CHECK(world.neurons.connections().size() == 1);
}

TEST_CASE("neurons can be deleted before their skeleton")
{
    SkeletonWorld world;
    delete world.neurons.neuron("Skeleton0_HeadNeuron");
    CHECK(world.body.sensorNeurons().size() == 13);
    world.body.updateSkeleton(world.pose());
    world.body.update();
    world.body.removeSkeletons();
    CHECK(world.neurons.neurons().empty());
}

} // TEST_SUITE

TEST_SUITE("SkeletonAttachment")
{

TEST_CASE("a mass point follows a joint, and gets its mass back")
{
    SkeletonWorld world;
    const float mass = world.segment->massPoint(2)->mass();
    SkeletonAttachment* attachment = new SkeletonAttachment("a", "string", 2, 0, SkeletonJoint::Head);
    CHECK(attachment->valid());
    CHECK(attachment->massPointIndex() == 2);
    CHECK(attachment->springIndex() == -1);

    // not as long as the skeleton is not visible
    world.body.update();
    CHECK(world.segment->massPoint(2)->mass() == mass);
    CHECK_FALSE(attachment->fullyAttached());

    for (int i = 0; i < 3; ++i)
    {
        const SkeletonTrackData data = world.pose(Vec3(0.01f * i, 0, 0));
        world.body.updateSkeleton(data);
        world.body.update();
        CHECK(world.segment->massPoint(2)->position() == data.position(SkeletonJoint::Head));
        CHECK(world.segment->massPoint(2)->mass() == 0.0f);
    }
    CHECK(attachment->fullyAttached());

    SUBCASE("if the person disappears")
    {
        world.body.updateSkeleton(SkeletonTrackData());
        world.body.update();
        CHECK_FALSE(attachment->fullyAttached());
    }
    SUBCASE("if the attachment is deleted") { delete attachment; }
    SUBCASE("if all attachments are deleted") { world.body.removeSkeletonAttachments(); }
    SUBCASE("if the skeleton is deleted")
    {
        world.body.removeSkeletons();
        CHECK_FALSE(attachment->valid());
        world.body.update();
    }
    CHECK(world.segment->massPoint(2)->mass() == mass);
}

TEST_CASE("the rest of the creature is pulled along")
{
    SkeletonWorld world;
    new SkeletonAttachment("a", "string", 0, 0, SkeletonJoint::Torso);
    world.body.updateSkeleton(world.pose());
    for (int i = 0; i < 200; ++i) world.body.update();
    for (unsigned int pI = 0; pI <= 4; ++pI) CHECK(world.segment->massPoint(pI)->position().norm() < 0.3f);
}

TEST_CASE("a spring extends a bone")
{
    SkeletonWorld world;
    SkeletonTrackData data = world.pose();
    data.position(SkeletonJoint::LeftElbow) = Vec3(0, 0, 0);
    data.position(SkeletonJoint::LeftHand) = Vec3(0, 0.3f, 0);
    bool mirrored = false;
    SUBCASE("") { mirrored = false; }
    SUBCASE("mirrored") { mirrored = true; }

    world.segment->setPointMass(1, 0.3f);
    world.segment->setPointMass(2, 0.4f);
    SkeletonAttachment* attachment = new SkeletonAttachment("a", "string", 1, 0, SkeletonJoint::LeftElbow, SkeletonJoint::LeftHand, 0.02f, mirrored);
    world.body.updateSkeleton(data);
    for (int i = 0; i < 1000; ++i) world.body.updateSprings();
    attachment->update(); // without the movement of the last half step

    const MassPoint* start = world.segment->massPoint(mirrored ? 2 : 1);
    const MassPoint* end = world.segment->massPoint(mirrored ? 1 : 2);
    CHECK(attachment->springIndex() == 1);
    CHECK(attachment->massPointIndex() == -1);
    CHECK(attachment->fullyAttached());
    CHECK(near(start->position(), Vec3(0, 0.32f, 0)));
    CHECK(near(end->position(), Vec3(0, 0.32f + world.segment->spring(1)->restLength(), 0)));
    CHECK(start->mass() == 0.0f);
    CHECK(end->mass() == 1.0f);

    attachment->setOffset(0.0f);
    attachment->update();
    CHECK(near(start->position(), Vec3(0, 0.3f, 0)));

    // both points must be there
    world.segment->massPoint(mirrored ? 1 : 2)->setPosition(Vec3(1, 1, 1));
    attachment->update();
    CHECK_FALSE(attachment->fullyAttached());
    attachment->update();
    CHECK(attachment->fullyAttached());

    // joints at the same position have no direction
    data.position(SkeletonJoint::LeftElbow) = data.position(SkeletonJoint::LeftHand);
    world.body.updateSkeleton(data);
    CHECK_FALSE(attachment->update());
    CHECK(near(start->position(), Vec3(0, 0.3f, 0)));

    // each point gets its own mass back
    world.body.updateSkeleton(SkeletonTrackData());
    attachment->update();
    CHECK(world.segment->massPoint(1)->mass() == 0.3f);
    CHECK(world.segment->massPoint(2)->mass() == 0.4f);
}

TEST_CASE("forces are calculated from the positions after the attachment")
{
    /// Doesn't move anything, but compares the springs with their mass points.
    struct TestSolver : public Solver
    {
        void solve(Vectors&, Vectors&, const AccelerationFunction&) const override
        {
            for (const Spring* spring : SpringSimulation::get().springs())
            {
                CHECK(spring->length() == doctest::Approx((spring->massPoint2()->position() - spring->massPoint1()->position()).norm()));
            }
        }
    };

    SkeletonWorld world;
    TestSolver solver;
    world.body.setSolver(solver);
    new SkeletonAttachment("a", "string", 2, 0, SkeletonJoint::Head);
    world.body.updateSkeleton(world.pose());
    world.body.updateSprings();
}

TEST_CASE("the stiffness attaches creatures smoothly")
{
    SkeletonWorld world;
    SkeletonAttachment* attachment = new SkeletonAttachment("a", "string", 0, 0, SkeletonJoint::Torso);
    world.body.updateSkeleton(world.pose()); // torso at the origin
    world.segment->massPoint(0)->setPosition(Vec3(1, 0, 0));
    attachment->setStiffness(0.25f);
    attachment->update();
    CHECK(near(world.segment->massPoint(0)->position(), Vec3(0.75f, 0, 0)));
    CHECK_FALSE(attachment->fullyAttached());

    // close points jump to the joint
    world.segment->massPoint(0)->setPosition(Vec3(0.0019f, 0, 0));
    attachment->update();
    CHECK(world.segment->massPoint(0)->position() == Vec3(0, 0, 0));
    CHECK(attachment->fullyAttached());

    attachment->setStiffness(5.0f);
    CHECK(attachment->stiffness() == 1.0f);
    attachment->setStiffness(-5.0f);
    CHECK(attachment->stiffness() == 0.0f);
}

TEST_CASE("several attachments can hold the same point")
{
    SkeletonWorld world;
    const float mass = world.segment->massPoint(1)->mass();
    SkeletonAttachment* first = new SkeletonAttachment("a", "string", 1, 0, SkeletonJoint::Torso);
    world.body.updateSkeleton(world.pose());
    world.body.update();
    SkeletonAttachment* second = new SkeletonAttachment("b", "string", 1, 0, SkeletonJoint::Neck, SkeletonJoint::Head, 0.0f);
    world.body.update();

    SUBCASE("the first one is deleted first")
    {
        delete first;
        CHECK(world.segment->massPoint(1)->mass() == 0.0f);
        delete second;
    }
    SUBCASE("the second one is deleted first")
    {
        delete second;
        CHECK(world.segment->massPoint(1)->mass() == 0.0f);
        delete first;
    }
    CHECK(world.segment->massPoint(1)->mass() == mass);
}

TEST_CASE("attachments to something that doesn't exist have no effect")
{
    SkeletonWorld world;
    world.body.updateSkeleton(world.pose());
    CHECK_FALSE((new SkeletonAttachment("a", "string", 5, 0, SkeletonJoint::Torso))->valid());
    CHECK_FALSE((new SkeletonAttachment("b", "string", 4, 0, SkeletonJoint::Torso, SkeletonJoint::Neck, 0.0f))->valid());
    CHECK_FALSE((new SkeletonAttachment("c", "string", 0, 1, SkeletonJoint::Torso))->valid());
    CHECK_FALSE((new SkeletonAttachment("d", "unknown", 0, 0, SkeletonJoint::Torso))->valid());
    const Vec3 position = world.segment->massPoint(0)->position();
    world.body.update();
    CHECK(near(world.segment->massPoint(0)->position(), position, 0.01f));

    // the skeleton can be added later
    world.body.addSkeletons(1);
    CHECK(world.body.skeletonAttachment("c")->valid());
    world.body.removeSkeletonAttachments();
}

TEST_CASE("creatures can change while they are attached")
{
    SkeletonWorld world;
    world.body.updateSkeleton(world.pose());

    SUBCASE("the attached point is removed")
    {
        new SkeletonAttachment("a", "string", 4, 0, SkeletonJoint::Torso);
        world.body.update();
        world.segment->shorten();
        world.body.update();
        CHECK_FALSE(world.body.skeletonAttachment("a")->valid());

        // and comes back
        world.segment->extend(Vec3(0.05f, 0, 0));
        const float mass = world.segment->massPoint(4)->mass();
        world.body.update();
        CHECK(world.segment->massPoint(4)->mass() == 0.0f);
        world.body.removeSkeletonAttachments();
        CHECK(world.segment->massPoint(4)->mass() == mass);
    }
    SUBCASE("the segment is deleted")
    {
        new SkeletonAttachment("a", "string", 0, 0, SkeletonJoint::Torso);
        world.body.update();
        delete world.segment;
        CHECK(world.body.skeletonAttachments().empty());
        world.body.update();
    }
    SUBCASE("a segment that shares the attached point is deleted")
    {
        BodySegment* branch = new BodySegment("branch", world.segment, 2, Vec3(0, 0.05f, 0), 1.0f, 1.0f);
        const float mass = world.segment->massPoint(2)->mass();
        new SkeletonAttachment("a", "branch", 0, 0, SkeletonJoint::Torso);
        world.body.update();
        CHECK(world.segment->massPoint(2)->mass() == 0.0f);
        delete branch;
        CHECK(world.segment->massPoint(2)->mass() == mass);
    }
}

TEST_CASE("in planar mode, attached creatures stay in the plane")
{
    SkeletonWorld world;
    world.springs.setSpace(SimulationSpace::Planar);
    SkeletonTrackData data = world.pose(Vec3(0, 0, 0.5f));
    data.position(SkeletonJoint::LeftElbow) = Vec3(0, 0, 0);
    data.position(SkeletonJoint::LeftHand) = Vec3(0.3f, 0, 1.0f);
    SkeletonAttachment* attachment = new SkeletonAttachment("a", "string", 0, 0, SkeletonJoint::LeftElbow, SkeletonJoint::LeftHand, 0.0f);
    world.body.updateSkeleton(data);
    for (int i = 0; i < 100; ++i) world.body.update();
    attachment->update();

    CHECK(attachment->fullyAttached());
    CHECK(near(world.segment->massPoint(0)->position(), Vec3(0.3f, 0, 0)));
    CHECK(near(world.segment->massPoint(1)->position(), Vec3(0.3f + world.segment->spring(0)->restLength(), 0, 0)));
    for (unsigned int pI = 0; pI <= 4; ++pI) CHECK(world.segment->massPoint(pI)->position().z() == 0.0f);
}

} // TEST_SUITE

TEST_SUITE("SkeletonTracker")
{

TEST_CASE("positions are converted to the coordinates of the simulation")
{
    SkeletonWorld world;
    world.body.addSkeletons(3);
    SkeletonTracker tracker;
    std::vector<float> coordinates;
    for (int i = 0; i < 45; ++i) coordinates.push_back(0.1f * (i % 7));
    coordinates[3] = 0.2f; // head
    coordinates[4] = 0.3f;
    coordinates[5] = 0.4f;

    // the default turns y around
    CHECK(tracker.receive("/tracker0/skeleton0", true, coordinates));
    CHECK(world.body.skeleton(0)->active());
    CHECK(near(world.body.skeleton(0)->jointPosition(SkeletonJoint::Head), Vec3(0.2f, 0.7f, 0.4f)));

    SkeletonTrackerSettings settings;
    settings.mSkeletonIdOffset = 2;
    settings.mPositionScale = Vec3(2, 3, 4);
    settings.mPositionOffset = Vec3(0.5f, 0.6f, 0.7f);
    tracker.configure(1, settings);
    CHECK(tracker.receive("/tracker1/skeleton1", true, coordinates));
    CHECK(near(world.body.skeleton(3)->jointPosition(SkeletonJoint::Head), Vec3(0.9f, 1.5f, 2.3f)));

    tracker.settings(1)->mXYFlipped = true;
    tracker.receive("/tracker1/skeleton1", true, coordinates);
    CHECK(near(world.body.skeleton(3)->jointPosition(SkeletonJoint::Head), Vec3(1.5f, 0.9f, 2.3f)));

    // not visible
    CHECK(tracker.receive("/tracker0/skeleton0", false, {}));
    CHECK_FALSE(world.body.skeleton(0)->active());
    tracker.settings(1)->mActive = false;
    CHECK(tracker.receive("/tracker1/skeleton1", true, coordinates));
    CHECK_FALSE(world.body.skeleton(3)->active());
}

TEST_CASE("wrong messages are ignored")
{
    SkeletonWorld world;
    SkeletonTracker tracker;
    const std::vector<float> coordinates(45, 0.5f);
    for (const char* address : { "", "/", "/tracker0", "/tracker/skeleton0", "/tracker0/skeleton", "/tracker0/skeletonX", "/tracker0/skeleton0/x", "/tracker0/skeleton99999999999", "/tracker5/skeleton0" }) CHECK_FALSE(tracker.receive(address, true, coordinates));
    CHECK_FALSE(tracker.receive("/tracker0/skeleton0", true, std::vector<float>(44, 0.5f)));
    CHECK(tracker.settings(5) == nullptr);
    CHECK_FALSE(world.body.skeleton(0)->active());
}

} // TEST_SUITE

TEST_SUITE("SerializeSkeleton")
{

TEST_CASE("a simulation with an attached creature moves on in exactly the same way")
{
    SkeletonWorld world;
    world.createSegment("other");
    world.createSegment("third");
    new SkeletonAttachment("a", "string", 1, 0, SkeletonJoint::Neck, SkeletonJoint::Head, 0.01f, true);
    new SkeletonAttachment("b", "other", 3, 0, SkeletonJoint::LeftHand);
    new SkeletonAttachment("c", "third", 0, 1, SkeletonJoint::LeftHand); // there is no skeleton 1
    world.body.skeletonAttachment("b")->setStiffness(0.01f);
    Neuron* neuron = new Neuron("neuron", 0, 0, 1, 0, 0, 1, 1, 0);
    world.neurons.neuron("Skeleton0_HeadNeuron")->connect(neuron, 0.5f, 3);
    world.body.sensorNeuron("Skeleton0_NeckHeadDirSensor")->setEffectScale(0.3f);
    bool visible = true;
    SUBCASE("visible") { visible = true; }
    SUBCASE("not visible any more") { visible = false; }

    world.body.updateSkeleton(world.pose());
    for (int i = 0; i < 5; ++i) world.body.update();
    if (!visible) world.body.updateSkeleton(SkeletonTrackData());
    world.body.update();

    SerializeTools& tools = SerializeTools::get();
    const std::string before = tools.serializeSimulation();
    for (int i = 0; i < 5; ++i) world.body.update();
    const std::string after = tools.serializeSimulation();

    world.reset();
    bool skeletonExists = false;
    SUBCASE("without a skeleton") { skeletonExists = false; }
    SUBCASE("with an existing skeleton") { skeletonExists = true; }
    if (skeletonExists)
    {
        world.body.addSkeletons(1);
        world.body.updateSkeleton(world.pose(Vec3(3, 3, 3)));
        world.body.update();
    }

    tools.deserializeSimulation(before);
    if (!skeletonExists) CHECK(tools.serializeSimulation().size() >= before.size());
    CHECK(world.body.skeletons().size() == 2); // the attachment needs it
    for (int i = 0; i < 5; ++i) world.body.update();

    // skeleton 1 was missing before, so only compare the creatures
    const SimulationData expected = SerializeFormat::readSimulation(after);
    const SimulationData result = SerializeFormat::readSimulation(tools.serializeSimulation());
    REQUIRE(result.mCreatures.mMassPoints.size() == expected.mCreatures.mMassPoints.size());
    for (size_t pI = 0; pI < expected.mCreatures.mMassPoints.size(); ++pI)
    {
        CHECK(result.mCreatures.mMassPoints[pI].mPosition == expected.mCreatures.mMassPoints[pI].mPosition);
        CHECK(result.mCreatures.mMassPoints[pI].mMass == expected.mCreatures.mMassPoints[pI].mMass);
    }
    for (const NeuronData& expectedNeuron : expected.mCreatures.mNeurons) CHECK(world.neurons.neuron(expectedNeuron.mName)->activity() == expectedNeuron.mActivity);
    CHECK(result.mSkeletons[0].mPositions == expected.mSkeletons[0].mPositions);
    CHECK(result.mSkeletons[0].mValid == visible);
    for (const ActuatorData& sensor : result.mSkeletonSensors) CHECK(sensor.mEffectScale == (sensor.mName == "Skeleton0_NeckHeadDirSensor" ? 0.3f : 1.0f));
    CHECK(result.mSkeletonAttachments[0].mMirrored);
    CHECK(result.mSkeletonAttachments[0].mOffset == 0.01f);
    CHECK(result.mSkeletonAttachments[1].mStiffness == 0.01f);

    // the original masses are known after loading
    const float mass = world.segment == nullptr ? 0.0f : world.body.bodySegment("string")->massPoint(4)->mass();
    world.body.removeSkeletonAttachments();
    for (unsigned int pI = 0; pI <= 4; ++pI) CHECK(world.body.bodySegment("string")->massPoint(pI)->mass() == mass);
}

TEST_CASE("creatures of the original software can move again after the attachment")
{
    SkeletonWorld world;
    world.segment->fixRoot(true);
    new SkeletonAttachment("a", "string", 2, 0, SkeletonJoint::Neck, SkeletonJoint::Head, 0.0f);
    new SkeletonAttachment("b", "string", 0, 0, SkeletonJoint::Torso);
    const float mass = world.segment->massPoint(4)->mass();
    world.body.updateSkeleton(world.pose());
    world.body.update();

    // these values are missing in old files
    SerializeTools& tools = SerializeTools::get();
    std::string text = tools.serializeSimulation();
    text = replaced(replaced(text, "\"OriginalMasses\"", "\"x\""), "\"OriginalMasses\"", "\"x\"");
    text = replaced(text, "\"Skeletons\"", "\"x\"");
    world.reset();
    tools.deserializeSimulation(text);
    CHECK(world.body.skeletons().size() == 1);

    world.body.removeSkeletonAttachments();
    const BodySegment* segment = world.body.bodySegment("string");
    CHECK(segment->massPoint(0)->mass() == 0.0f); // fixed
    CHECK(segment->massPoint(2)->mass() == mass);
    CHECK(segment->massPoint(3)->mass() == mass);
}

TEST_CASE("creature files don't contain skeletons, and don't change existing ones")
{
    SkeletonWorld world;
    new Neuron("neuron", 0, 0, 1, 0, 0, 1, 1, 0);
    world.neurons.neuron("Skeleton0_HeadNeuron")->connect(world.neurons.neuron("neuron"));
    new DirSensor("sensor", "neuron", "string", 0);
    SerializeTools& tools = SerializeTools::get();
    world.neurons.neuron("Skeleton0_HeadNeuron")->setGain(0.1f);
    const std::string text = tools.serializeCreature("string");
    CHECK(text.find("DirSensor0") == std::string::npos);
    CHECK(SerializeFormat::readCreature(text).mSensors.size() == 1);

    world.neurons.neuron("Skeleton0_HeadNeuron")->setGain(0.2f);
    tools.deserializeCreature(text, "x", Vec3::Zero(), Vec3::Zero(), 1.0f);
    CHECK(world.body.skeletons().size() == 1);
    CHECK(world.neurons.neuron("Skeleton0_HeadNeuron")->gain() == 0.2f);
    CHECK(world.neurons.connection("Skeleton0_HeadNeuron", "x_neuron") != nullptr);
}

TEST_CASE("wrong attachments in files are found")
{
    SkeletonWorld world;
    new SkeletonAttachment("a", "string", 1, 0, SkeletonJoint::Neck, SkeletonJoint::Head, 0.0f);
    SerializeTools& tools = SerializeTools::get();
    const std::string text = tools.serializeSimulation();
    const size_t start = text.find("\"SkeletonAttachments\"");
    world.reset();

    const auto check = [&](const std::string& pOld, const std::string& pNew, const std::string& pMessage)
    {
        const std::string message = "SkeletonAttachments[0].SkeletonAttachment." + pMessage;
        CHECK_THROWS_WITH_AS(tools.deserializeSimulation(text.substr(0, start) + replaced(text.substr(start), pOld, pNew)), message.c_str(), SerializeException);
        CHECK(world.body.bodySegments().empty());
        CHECK(world.body.skeletons().empty());
    };
    check("\"Head\"", "\"Nose\"", "SkeletonJoint2 is unknown");
    check("\"Spring\": 1", "\"Spring\": 4", "Spring is not valid");
    check("\"MassPoint\": -1", "\"MassPoint\": 5", "MassPoint is not valid");
    check("\"Skeleton\": 0", "\"Skeleton\": 1000000", "Skeleton is not valid");
    check("\"Segment\": \"string\"", "\"Segment\": \"x\"", "Segment doesn't exist");
}

} // TEST_SUITE
