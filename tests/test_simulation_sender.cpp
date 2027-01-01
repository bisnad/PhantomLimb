/** \file test_simulation_sender.cpp
*   What is sent to other programs, and the ComManager that connects everything.
*/

#include "doctest.h"
#include "dab_pl_com_manager.h"
#include "dab_pl_osc_sender.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_neural_simulation.h"
#include "dab_pl_sim_neuron.h"

#include <chrono>
#include <memory>
#include <random>
#include <string>
#include <thread>
#include <vector>

using namespace dab::pl;

namespace
{

typedef Vectorf<3> Vec3;

struct SenderWorld
{
    SenderWorld()
    : body(BodySimulation::get())
    {
        reset();
        sender.reset(new SimulationSender());
        sender->addSender("sound", [this](const OscMessage& pMessage) { sent.push_back(pMessage); });
        segment = new BodySegment("worm", Vec3(1.0f, 2.0f, 0.5f));
        segment->extend(Vec3(1.0f, 0.0f, 0.0f));
    }

    ~SenderWorld()
    {
        sender.reset();
        CHECK(body.contactListener() == nullptr);
        reset();
    }

    void reset()
    {
        body.removeBodySegments();
        body.removeBoundaries();
        body.removeSkeletons();
        NeuralSimulation::get().removeNeurons();
        SpringSimulation::get().setGravity(Vec3::Zero());
    }

    Boundary* addBox()
    {
        Boundary* box = body.addBoundary(Boundary("box", { { 0.0f, 0.0f }, { 4.0f, 0.0f }, { 4.0f, 4.0f }, { 0.0f, 4.0f } }));
        box->setDepth(-1.0f, 1.0f);
        body.addBoundaryAssignment("worm", "box");
        return box;
    }

    /// Everything that is sent for one frame.
    std::vector<OscMessage> frame()
    {
        sent.clear();
        sender->send();
        return sent;
    }

    BodySimulation& body;
    std::unique_ptr<SimulationSender> sender;
    BodySegment* segment;
    std::vector<OscMessage> sent;
};

std::vector<float>
numbers(const OscMessage& pMessage, size_t pStart = 0)
{
    std::vector<float> result;
    for (size_t vI = pStart; vI < pMessage.mValues.size(); ++vI) result.push_back(pMessage.mValues[vI].mFloat);
    return result;
}

} // namespace

TEST_SUITE("SimulationSender")
{
    TEST_CASE_FIXTURE(SenderWorld, "only what is registered is sent")
    {
        new Neuron("pulse", 0.25f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f, 1.0f, 0);
        CHECK(frame().empty());

        sender->registerSegment("sound", "worm");
        sender->registerSegment("sound", "worm"); // has no effect
        sender->registerNeuron("sound", "pulse");
        REQUIRE(frame().size() == 2);
        CHECK(sent[0].mAddress == "/worm");
        CHECK(numbers(sent[0]) == std::vector<float>{ 1.0f, 2.0f, 0.5f, 2.0f, 2.0f, 0.5f });
        CHECK(sent[1].mAddress == "/pulse");
        CHECK(numbers(sent[1]) == std::vector<float>{ 0.25f });

        sender->deregisterSegment("sound", "worm");
        CHECK(frame().size() == 1);
        sender->deregisterNeuron("", "pulse"); // from all senders
        CHECK(frame().empty());
    }

    TEST_CASE_FIXTURE(SenderWorld, "positions are relative to the first boundary of the segment")
    {
        sender->registerSegment("sound", "worm");
        addBox();
        CHECK(numbers(frame()[0]) == std::vector<float>{ 0.25f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f });

        // also with negative coordinates, and limited to the rectangle
        body.boundary("box")->setVertices({ { -3.0f, -2.0f }, { 1.5f, -2.0f }, { 1.5f, -1.0f }, { -3.0f, -1.0f } });
        const std::vector<float> values = numbers(frame()[0]);
        CHECK(values[0] == doctest::Approx(4.0f / 4.5f));
        CHECK(values[1] == 1.0f);
        CHECK(values[3] == 1.0f);
    }

    TEST_CASE_FIXTURE(SenderWorld, "objects that disappear are not sent any more")
    {
        sender->registerSegment("sound", "worm");
        new Neuron("pulse", 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f, 1.0f, 0);
        sender->registerNeuron("sound", "pulse");
        body.removeBodySegments();
        NeuralSimulation::get().removeNeurons();
        CHECK(frame().empty());

        // a new segment with the same name is not registered
        segment = new BodySegment("worm", Vec3::Zero());
        segment->extend(Vec3(1.0f, 0.0f, 0.0f));
        CHECK(frame().empty());
    }

    TEST_CASE_FIXTURE(SenderWorld, "collisions are sent once for each mass point")
    {
        addBox();
        sender->registerCollisions("sound", "worm", "box");
        body.update();
        CHECK(frame().empty());

        segment->massPoint(1)->setPosition(Vec3(5.0f, 2.0f, 0.5f));
        SpringSimulation::get().update();
        body.update();
        segment->massPoint(1)->setPosition(Vec3(6.0f, 2.0f, 0.5f));
        SpringSimulation::get().update();
        body.update();
        REQUIRE(frame().size() == 1);
        CHECK(sent[0].mAddress == "/Collision");
        REQUIRE(sent[0].mValues.size() == 6);
        CHECK(sent[0].mValues[0].mText == "worm");
        CHECK(sent[0].mValues[1].mInt == 1);
        CHECK(sent[0].mValues[2].mText == "box");
        CHECK(sent[0].mValues[3].mFloat == doctest::Approx(4.0f).epsilon(0.001)); // on the boundary

        segment->massPoint(1)->setPosition(Vec3(5.0f, 2.0f, 0.5f));
        SpringSimulation::get().update();
        segment->massPoint(0)->setPosition(Vec3(-1.0f, 2.0f, 0.5f));
        SpringSimulation::get().update();
        body.update();
        CHECK(frame().size() == 2); // different mass points

        segment->massPoint(1)->setPosition(Vec3(5.0f, 2.0f, 0.5f));
        SpringSimulation::get().update();
        sender->deregisterCollisions("sound", "worm", "box");
        body.update();
        CHECK(frame().empty());
    }

    TEST_CASE_FIXTURE(SenderWorld, "original behaviour: touching the front or back is not a collision")
    {
        addBox();
        sender->registerCollisions("sound", "worm", "box");
        segment->massPoint(1)->setPosition(Vec3(2.0f, 2.0f, 3.0f));
        SpringSimulation::get().update();
        body.update();
        CHECK(segment->massPoint(1)->position().z() <= 1.001f);
        CHECK(frame().empty());
    }

    TEST_CASE_FIXTURE(SenderWorld, "repulsions contain the force")
    {
        Boundary* box = addBox();
        box->setRepulsionActive(true);
        box->setRepulsionDistance(0.5f);
        box->setRepulsionAmount(0.1f);
        sender->registerRepulsions("sound", "worm", "box");
        body.update();
        CHECK(frame().empty());

        segment->massPoint(1)->setPosition(Vec3(3.8f, 2.0f, 0.0f));
        SpringSimulation::get().update();
        body.update();
        REQUIRE(frame().size() == 1);
        CHECK(sent[0].mAddress == "/Repulsion");
        REQUIRE(sent[0].mValues.size() == 9);
        CHECK(sent[0].mValues[1].mInt == 1);
        CHECK(sent[0].mValues[6].mFloat < 0.0f); // back to the inside
        CHECK(sent[0].mValues[7].mFloat == doctest::Approx(0.0f));
    }

    TEST_CASE_FIXTURE(SenderWorld, "there can be several senders")
    {
        int count = 0;
        sender->addSender("light", [&](const OscMessage&) { ++count; });
        sender->registerSegment("light", "worm");
        CHECK(frame().empty());
        CHECK(count == 1);

        // replacing a sender keeps what is registered
        sender->addSender("light", [&](const OscMessage&) { count += 10; });
        frame();
        CHECK(count == 11);

        sender->removeSender("light");
        frame();
        CHECK(count == 11);
        CHECK_THROWS_AS(sender->registerSegment("light", "worm"), OscException);
        CHECK_THROWS_AS(sender->deregisterSegment("light", "worm"), OscException);
    }
}

TEST_SUITE("ComManager")
{
    TEST_CASE("commands and skeletons arrive over the network, and the result is sent back")
    {
        BodySimulation& body = BodySimulation::get();
        body.removeSkeletons();
        body.addSkeletons(1);
        {
            ComManager manager;
            std::vector<std::string> errors;
            manager.setErrorFunction([&](const std::string& pError) { errors.push_back(pError); });

            std::random_device random;
            int port = 0;
            std::unique_ptr<OscReceiver> answers;
            for (int i = 0; i < 50 && answers == nullptr; ++i)
            {
                try
                {
                    port = 40000 + 3 * (random() % 5000);
                    manager.listenToCommands(port, true);
                    manager.listenToSkeletons(port + 1, true);
                    answers.reset(new OscReceiver(port + 2, true));
                }
                catch (const OscException&)
                {}
            }
            REQUIRE(answers != nullptr);
            manager.sender().addSender("sound", "127.0.0.1", port + 2);

            OscSender commands("127.0.0.1", port);
            OscSender tracker("127.0.0.1", port + 1);
            commands.send(OscMessage("/NoSuchCommand"));
            commands.send(OscMessage("/CreateNeuron", { "pulse", 0.5f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f, 1.0f, 0 }));
            commands.send(OscMessage("/RegisterNeuron", { "sound", "pulse" }));
            OscMessage skeleton("/tracker0/skeleton0", { 1 });
            for (int i = 0; i < 45; ++i) skeleton.mValues.push_back(0.25f);
            tracker.send(skeleton);

            std::vector<OscMessage> received;
            for (int i = 0; i < 500 && (received.empty() || !manager.skeletonsReceived()); ++i)
            {
                manager.update();
                manager.send();
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
                for (const OscMessage& message : answers->messages()) received.push_back(message);
            }
            REQUIRE(!received.empty());
            CHECK(received[0].mAddress == "/pulse");
            CHECK(received[0].mValues[0].mFloat == 0.5f);
            CHECK(manager.skeletonsReceived());
            CHECK(body.skeleton(0)->jointPosition(SkeletonJoint::Head).y() == 0.75f); // turned around
            REQUIRE(errors.size() == 1);
            CHECK(errors[0] == "/NoSuchCommand: unknown command");
        }
        body.removeSkeletons();
        NeuralSimulation::get().removeNeurons();
    }

    TEST_CASE("wrong skeleton messages are rejected")
    {
        ComManager manager;
        CHECK_NOTHROW(manager.updateSkeleton(OscMessage("/tracker0/skeleton0", { 0 })));
        CHECK(manager.skeletonsReceived());
        CHECK_THROWS_AS(manager.updateSkeleton(OscMessage("/tracker0/skeleton0", { 1 })), OscException);
        CHECK_THROWS_AS(manager.updateSkeleton(OscMessage("/tracker0/skeleton0", { 1, 0.5f })), OscException);
        CHECK_THROWS_AS(manager.updateSkeleton(OscMessage("/tracker9/skeleton0", { 0 })), OscException);
        CHECK_THROWS_AS(manager.updateSkeleton(OscMessage("/something", { 0 })), OscException);
    }
}
