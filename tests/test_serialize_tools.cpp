/** \file test_serialize_tools.cpp
*   The original files are in bin/data.
*/

#include "doctest.h"
#include "dab_pl_serialize_tools.h"
#include "dab_pl_sim_body_node.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_dir_motor.h"
#include "dab_pl_sim_dir_sensor.h"
#include "dab_pl_sim_leapfrog_solver.h"
#include "dab_pl_sim_length_motor.h"
#include "dab_pl_sim_length_sensor.h"
#include "dab_pl_sim_neural_simulation.h"
#include "dab_pl_vis_body_visualization.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <random>
#include <sstream>
#include <string>
#include <vector>

using namespace dab::pl;

namespace
{

typedef Vectorf<2> Vec2;
typedef Vectorf<3> Vec3;

/// Finds a file in bin/data. The tests can be started from the project folder, or from their own folder.
std::string dataFile(const std::string& pName)
{
    std::string folder = "./";
    for (int i = 0; i < 6; ++i, folder += "../")
    {
        const std::string fileName = folder + "bin/data/" + pName;
        if (std::ifstream(fileName)) return fileName;
    }

    FAIL("can't find bin/data/" << pName);
    return "";
}

std::string readFile(const std::string& pFileName)
{
    std::ifstream file(pFileName, std::ios::binary);
    std::stringstream text;
    text << file.rdbuf();
    return text.str();
}

/// Replaces the first match, which must exist.
std::string replaced(std::string pText, const std::string& pOld, const std::string& pNew)
{
    const size_t position = pText.find(pOld);
    REQUIRE(position != std::string::npos);
    return pText.replace(position, pOld.size(), pNew);
}

/// An empty simulation, before and after each test.
struct Empty
{
    Empty()
    : tools(SerializeTools::get())
    , body(BodySimulation::get())
    , springs(SpringSimulation::get())
    , neurons(NeuralSimulation::get())
    {
        clear();
    }

    ~Empty()
    {
        clear();
        BodyVisualization::get().update();
        CHECK(body.motorNeurons().empty());
        CHECK(springs.springs().empty());
        CHECK(springs.massPoints().empty());
        CHECK(neurons.neurons().empty());
    }

    void clear()
    {
        body.removeBodySegments();
        body.removeBoundaries();
        body.removeSkeletons();
        while (!neurons.neurons().empty()) delete neurons.neurons().back(); // including those of skeletons
        body.setSolver(LeapFrogSolver::get());
        body.setSpringSimStepCount(50);
        body.setSpringSimStepSize(0.05f);
        springs.setSpace(SimulationSpace::Spatial);
        springs.setGravity(Vec3::Zero());
        springs.setDamping(0.1f);
        springs.setViscosityScale(0.02f);
        springs.setPropulsionScale(0.02f);
        springs.setMedium(Medium::Original);
        springs.setDrag(3.0f);
        springs.setDragRatio(2.0f);
        springs.ground() = Ground();
    }

    std::vector<Vec3> positions() const
    {
        std::vector<Vec3> result;
        for (const BodySegment* segment : body.bodySegments())
        {
            for (unsigned int pI = 0; pI <= segment->springs().size(); ++pI) result.push_back(segment->massPoint(pI)->position());
        }
        return result;
    }

    /// Restoring this text must fail, and must not change anything.
    void checkInvalid(const std::string& pText, const std::string& pMessage)
    {
        const size_t segmentCount = body.bodySegments().size();
        const size_t neuronCount = neurons.neurons().size();
        CHECK_THROWS_WITH_AS(tools.deserializeCreature(pText), pMessage.c_str(), SerializeException);
        CHECK(body.bodySegments().size() == segmentCount);
        CHECK(neurons.neurons().size() == neuronCount);
    }

    SerializeTools& tools;
    BodySimulation& body;
    SpringSimulation& springs;
    NeuralSimulation& neurons;
};

/// A moving creature that uses everything that can be saved.
void createCreature(const std::string& pName)
{
    const std::string prefix = pName + "_";
    BodySegment* trunk = new BodySegment(prefix + "trunk", Vec3(0.1f, 0.2f, 0.0f));
    for (int i = 0; i < 5; ++i) trunk->extend(Vec3(0.05f, 0, 0), 0.1f, 0.3f, 0.2f + 0.02f * i, 0.3f, 1.0f + i);
    BodySegment* branch = new BodySegment(prefix + "branch", trunk, 2, Vec3(0, 0.04f, 0), 2.0f, 1.0f);
    branch->extend(Vec3(0.04f, 0, 0));
    BodySegment* twig = new BodySegment(prefix + "twig", branch, 1, Vec3(0.02f, 0.02f, 0), 1.0f, 0.5f);
    twig->setPointMass(1, 0.05f);

    Neuron* pacemaker = new Neuron(prefix + "pacemaker", 0.3f, 0.0f, 1.0f, 0.07f, 0.0f, 1.0f, 1.0f, 3);
    Neuron* output = new Neuron(prefix + "output", 0.1f, 0.0f, 0.9f, 0.0f, 0.02f, 10.0f, 0.0f, 0);
    Neuron* sense = new Neuron(prefix + "sense", 0.0f, -1.0f, 1.0f, 0.0f, 0.0f, 0.1f, 0.01f, 2);
    Neuron* hidden = new Neuron(prefix + "hidden", 0.0f, -1.0f, 1.0f, 0.0f, 0.01f, 0.2f, 0.1f, 1);
    pacemaker->connect(output, 1.0f, 7);
    sense->connect(hidden, -0.4f, 3);
    hidden->connect(pacemaker, 0.1f, 2);

    DirMotor* dirMotor = new DirMotor(prefix + "dirMotor", prefix + "output", prefix + "trunk", 3);
    dirMotor->setMinDirection(Vec3(1, -0.5f, 0));
    dirMotor->setMaxDirection(Vec3(1, 0.5f, 0.1f));
    dirMotor->setEffectScale(0.5f);
    LengthMotor* lengthMotor = new LengthMotor(prefix + "lengthMotor", prefix + "pacemaker", prefix + "branch", 1);
    lengthMotor->setMinLength(0.03f);
    lengthMotor->setMaxLength(0.05f);
    lengthMotor->setMinNeuralActivity(0.1f);
    lengthMotor->setMaxNeuralActivity(0.8f);
    DirSensor* dirSensor = new DirSensor(prefix + "dirSensor", prefix + "sense", prefix + "trunk", 4);
    dirSensor->setMinDirection(Vec3(0, -0.5f, 0));
    dirSensor->setMaxDirection(Vec3(0, 0.5f, 0));
    dirSensor->setEffectScale(0.7f);
    LengthSensor* lengthSensor = new LengthSensor(prefix + "lengthSensor", prefix + "hidden", prefix + "branch", 0);
    lengthSensor->setMinLength(-0.01f);
    lengthSensor->setMaxLength(0.01f);
}

} // namespace

TEST_SUITE("SerializeTools")
{

TEST_CASE("a restored simulation is saved as the same text")
{
    Empty world;
    createCreature("a");
    createCreature("b");
    for (int i = 0; i < 10; ++i) world.body.update();

    const std::string text = world.tools.serializeSimulation();
    world.clear();
    world.tools.deserializeSimulation(text);
    CHECK(world.tools.serializeSimulation() == text);

    const std::string creature = world.tools.serializeCreature("a_trunk");
    world.clear();
    world.tools.deserializeCreature(creature);
    CHECK(world.tools.serializeCreature("a_trunk") == creature);
    CHECK(world.body.bodySegments().size() == 3);
}

TEST_CASE("a restored simulation moves on in exactly the same way")
{
    Empty world;
    createCreature("a");
    world.springs.setGravity(Vec3(0, -0.001f, 0.0005f));
    Boundary box("box", { Vec2(0, 0), Vec2(0.4f, 0), Vec2(0.4f, 0.5f), Vec2(0, 0.5f) });
    box.setDepth(-0.1f, 0.1f);
    box.setRepulsionActive(true);
    box.setRepulsionDistance(0.1f);
    box.setRepulsionAmount(0.05f);
    world.body.addBoundary(box);
    world.body.addBoundaryAssignment("box");
    new PointAttraction("attraction", "a_twig", 1, Vec3(0.3f, 0.4f, 0), 0.005f);
    for (int i = 0; i < 13; ++i) world.body.update();

    const std::string text = world.tools.serializeSimulation();
    for (int i = 0; i < 20; ++i) world.body.update();
    const std::vector<Vec3> expected = world.positions();

    world.clear();
    world.tools.deserializeSimulation(text);
    CHECK(world.positions() != expected);
    for (int i = 0; i < 20; ++i) world.body.update();
    CHECK(world.positions() == expected);
}

TEST_CASE("a simulation can be saved at any time, without changing what happens next")
{
    Empty world;
    world.body.setSpringSimStepCount(2);
    createCreature("a");

    // this includes moments in which neurons rest, and signals are on their way
    std::vector<std::string> texts;
    for (int i = 0; i < 30; ++i)
    {
        world.body.update();
        texts.push_back(world.tools.serializeSimulation());
    }

    for (size_t i = 0; i + 1 < texts.size(); ++i)
    {
        CAPTURE(i);
        world.clear();
        world.tools.deserializeSimulation(texts[i]);
        world.body.update();
        CHECK(world.tools.serializeSimulation() == texts[i + 1]);
    }
}

TEST_CASE("the settings of the simulation are restored")
{
    Empty world;
    world.body.setSpringSimStepCount(7);
    world.body.setSpringSimStepSize(0.01f);
    world.springs.setGravity(Vec3(1, 2, 0));
    world.springs.setDamping(0.3f);
    world.springs.setViscosityScale(0.4f);
    world.springs.setPropulsionScale(0.5f);
    world.springs.setMedium(Medium::Physical);
    world.springs.setDrag(4.0f);
    world.springs.setDragRatio(5.0f);
    world.springs.ground().setActive(true);
    world.springs.ground().setHeight(-0.25f);
    world.springs.ground().setNormal(Vec3(1, 0, 0));
    world.springs.ground().setFriction(0.5f);
    world.springs.setSpace(SimulationSpace::Planar);
    const std::string text = world.tools.serializeSimulation();

    world.clear();
    world.tools.deserializeSimulation(text);
    CHECK(world.body.springStepCount() == 7);
    CHECK(world.body.springStepSize() == 0.01f);
    CHECK(world.springs.gravity() == Vec3(1, 2, 0));
    CHECK(world.springs.damping() == 0.3f);
    CHECK(world.springs.viscosityScale() == 0.4f);
    CHECK(world.springs.propulsionScale() == 0.5f);
    CHECK(world.springs.medium() == Medium::Physical);
    CHECK(world.springs.drag() == 4.0f);
    CHECK(world.springs.dragRatio() == 5.0f);
    CHECK(world.springs.ground().active());
    CHECK(world.springs.ground().height() == -0.25f);
    CHECK(world.springs.ground().normal() == Vec3(1, 0, 0));
    CHECK(world.springs.ground().friction() == 0.5f);
    CHECK_THROWS_AS(world.tools.deserializeSimulation(replaced(text, "\"Physical\"", "\"Air\"")), SerializeException);

    // files from before the physical medium
    world.clear();
    world.springs.setMedium(Medium::Physical);
    world.tools.deserializeSimulation(replaced(replaced(text, "\"Medium\"", "\"Unknown\""), "\"Ground\"", "\"Unknown2\""));
    CHECK(!world.springs.ground().active());
    CHECK(world.springs.medium() == Medium::Original);
    CHECK(world.springs.space() == SimulationSpace::Planar);

    // old files of the original software don't contain the damping
    world.clear();
    world.springs.setDamping(0.7f);
    world.tools.deserializeSimulation(replaced(text, "\"Damping\"", "\"OldDamping\""));
    CHECK(world.springs.damping() == 0.7f);

    // files of the original software don't contain the space. They don't change it.
    world.clear();
    world.springs.setSpace(SimulationSpace::Planar);
    world.tools.restoreSimulation(dataFile("simulations/test_Sim.json"));
    CHECK(world.springs.space() == SimulationSpace::Planar);
}

TEST_CASE("boundaries keep all their settings and the order of their assignments")
{
    Empty world;
    createCreature("a");
    Boundary a("a", { Vec2(0, 0), Vec2(1, 0), Vec2(1, 1) });
    a.setOuterBoundary(false);
    a.setDepth(-2, 3);
    a.setActive(false);
    a.setCollisionActive(false);
    a.setRepulsionActive(true);
    a.setWrapActive(true);
    a.setRepulsionDistance(0.1f);
    a.setRepulsionAmount(0.2f);
    a.setFriction(0.3f);
    world.body.addBoundary(a);
    world.body.addBoundary(Boundary("b", a.vertices()));
    world.body.addBoundaryAssignment("a_trunk", "b");
    world.body.addBoundaryAssignment("a_trunk", "a");

    const std::string text = world.tools.serializeSimulation();
    world.clear();
    world.tools.deserializeSimulation(text);

    const Boundary* restored = world.body.boundary("a");
    REQUIRE(restored != nullptr);
    CHECK(restored->vertices() == a.vertices());
    CHECK_FALSE(restored->outerBoundary());
    CHECK(restored->minDepth() == -2.0f);
    CHECK(restored->maxDepth() == 3.0f);
    CHECK_FALSE(restored->active());
    CHECK_FALSE(restored->collisionActive());
    CHECK(restored->repulsionActive());
    CHECK(restored->wrapActive());
    CHECK(restored->repulsionDistance() == 0.1f);
    CHECK(restored->repulsionAmount() == 0.2f);
    CHECK(restored->friction() == 0.3f);
    CHECK(world.body.boundary("b")->active());
    CHECK(world.body.boundary("b")->friction() == 0.0f);

    // files of earlier versions
    world.clear();
    world.tools.deserializeSimulation(replaced(text, "\"Friction\"", "\"Unknown\""));
    CHECK(world.body.boundary("a")->friction() == 0.0f);
    world.clear();
    world.tools.deserializeSimulation(text);

    const std::vector<Boundary*> boundaries = world.body.segmentBoundaries("a_trunk");
    REQUIRE(boundaries.size() == 2);
    CHECK(boundaries[0]->name() == "b");
    CHECK(boundaries[1]->name() == "a");
    CHECK(world.body.segmentBoundaries("a_branch").empty());
}

TEST_CASE("fixed points stay fixed, and single masses are kept")
{
    Empty world;
    createCreature("a");
    world.body.bodySegment("a_trunk")->fixRoot(true);
    world.body.bodySegment("a_trunk")->fixTip(true);
    world.body.bodySegment("a_trunk")->setPointMass(2, 0.0f); // also the root of the branch

    const std::string text = world.tools.serializeCreature("a_trunk");
    world.clear();
    world.tools.deserializeCreature(text);

    BodySegment* trunk = world.body.bodySegment("a_trunk");
    CHECK(trunk->massPoint(0)->mass() == 0.0f);
    CHECK(trunk->massPoint(1)->mass() > 0.0f);
    CHECK(trunk->massPoint(2)->mass() == 0.0f);
    CHECK(trunk->massPoint(5)->mass() == 0.0f);

    // the tip is still known to be fixed
    trunk->extend(Vec3(0.05f, 0, 0));
    CHECK(trunk->massPoint(5)->mass() > 0.0f);
    CHECK(trunk->massPoint(6)->mass() == 0.0f);
}

TEST_CASE("only the chosen creature is saved, with all of its neurons")
{
    Empty world;
    createCreature("a");
    createCreature("b");

    // a skeleton that is connected to both creatures
    Neuron* skeleton = new Neuron("Skeleton0_Head", 0, 0, 1, 0, 0, 1, 1, 0);
    skeleton->connect(world.neurons.neuron("a_sense"), 0.5f, 1);
    skeleton->connect(world.neurons.neuron("b_sense"), 0.5f, 1);

    const std::string text = world.tools.serializeCreature("b_twig"); // any segment
    CHECK(text.find("\"a_") == std::string::npos);
    CHECK(text == world.tools.serializeCreature("^b_t"));
    world.clear();
    world.tools.deserializeCreature(text);

    CHECK(world.body.bodySegments().size() == 3);
    CHECK(world.neurons.neurons().size() == 5);
    CHECK(world.neurons.connections().size() == 4);
    CHECK(world.neurons.connection("Skeleton0_Head", "b_sense") != nullptr);
    CHECK_THROWS_WITH_AS(world.tools.serializeCreature("unknown"), "there is no body segment unknown", SerializeException);
}

TEST_CASE("creatures get a new name, and share the neurons of skeletons")
{
    Empty world;
    const std::string file = dataFile("creatures/humanoid.json");
    world.tools.restoreCreature(file, "x", Vec3::Zero(), Vec3(1, 0, 0), 1.0f);
    const size_t neuronCount = world.neurons.neurons().size();
    const size_t connectionCount = world.neurons.connections().size();
    world.tools.restoreCreature(file, "y", Vec3::Zero(), Vec3(1, 0, 0), 1.0f);

    CHECK(neuronCount == 94);
    CHECK(connectionCount == 1880);
    CHECK(world.neurons.neurons().size() == 2 * neuronCount - world.neurons.neurons("^Skeleton").size());
    CHECK(world.neurons.neurons("^Skeleton").size() == 14);
    CHECK(world.neurons.connections().size() == 2 * connectionCount);
    CHECK(world.body.bodySegments("^x_").size() == 5);
    CHECK(world.body.bodySegments("^y_").size() == 5);
    for (const MotorNeuron* motor : world.body.motorNeurons()) CHECK(motor->name().substr(0, 2) == motor->neuron()->name().substr(0, 2));

    // the same name again
    CHECK_THROWS_AS(world.tools.restoreCreature(file, "x", Vec3::Zero(), Vec3(1, 0, 0), 1.0f), SerializeException);
    CHECK(world.body.bodySegments().size() == 10);
}

TEST_CASE("creatures can be moved, turned and scaled")
{
    Empty world;
    const std::string file = dataFile("creatures/stick.json");
    world.tools.restoreCreature(file);
    const std::vector<Vec3> before = world.positions();
    const std::vector<Spring*> springs = world.springs.springs();
    Vec3 oldDirection = Vec3::Zero();
    for (const Spring* spring : springs) oldDirection += spring->direction();
    const float oldLength = (before.back() - before.front()).norm();
    const float oldRestLength = springs[0]->restLength();

    for (const Vec3& newDirection : { Vec3(1, 0, 0), Vec3(0, -2, 0), Vec3(-1, 0, 0), Vec3(0.3f, 0.5f, 0.7f) })
    {
        world.clear();
        world.tools.restoreCreature(file, "x", Vec3(1, 2, 3), newDirection, 2.0f);
        const std::vector<Vec3> after = world.positions();
        REQUIRE(after.size() == before.size());
        CHECK((after.back() - after.front()).norm() == doctest::Approx(oldLength * 2.0f).epsilon(0.001));

        Vec3 direction = Vec3::Zero();
        Vec3 center = Vec3::Zero();
        for (const Spring* spring : world.springs.springs()) direction += spring->direction();
        for (const MassPoint* point : world.springs.massPoints()) center += point->position();
        center /= static_cast<float>(world.springs.massPoints().size());

        CHECK((direction.normalized() - newDirection.normalized()).norm() < 0.001f);
        CHECK((center - Vec3(1, 2, 3)).norm() < 0.001f);
        CHECK(world.springs.springs()[0]->restLength() == doctest::Approx(oldRestLength * 2.0f));

        // flat creatures stay flat and are not mirrored
        if (newDirection.z() == 0.0f) for (const Vec3& position : after) CHECK(position.z() == doctest::Approx(3.0f));
    }

    // no direction: not turned
    world.clear();
    world.tools.restoreCreature(file, "", Vec3::Zero(), Vec3::Zero(), 1.0f);
    CHECK(((world.positions().back() - world.positions().front()) - (before.back() - before.front())).norm() < 0.0001f);
}

TEST_CASE("turning a flat creature around does not mirror it")
{
    Empty world;
    BodySegment* segment = new BodySegment("a", Vec3::Zero());
    segment->extend(Vec3(1, 0, 0));
    segment->extend(Vec3(1, 1, 0)); // to the left
    segment->extend(Vec3(1, -1, 0));
    const std::string text = world.tools.serializeCreature("a");

    for (const Vec3& direction : { Vec3(-1, 0, 0), Vec3(-1, -0.4f, 0), Vec3(0, 1, 0) })
    {
        world.clear();
        world.tools.deserializeCreature(text, "x", Vec3::Zero(), direction, 1.0f);
        const std::vector<Vec3> positions = world.positions();
        CHECK((positions[1] - positions[0]).cross(positions[2] - positions[1]).z() > 0.5f);
    }

    // from any direction to the opposite one
    for (int i = 0; i < 12; ++i)
    {
        const float angle = 0.5f * static_cast<float>(i);
        const Vec3 direction(std::cos(angle), std::sin(angle), 0.0f);
        world.clear();
        world.tools.deserializeCreature(text, "", Vec3::Zero(), direction, 1.0f);
        const std::string turned = world.tools.serializeCreature("a");
        world.clear();
        world.tools.deserializeCreature(turned, "", Vec3::Zero(), -direction, 1.0f);
        const std::vector<Vec3> positions = world.positions();
        CHECK((positions[1] - positions[0]).cross(positions[2] - positions[1]).z() > 0.5f);
    }
}

TEST_CASE("the velocities and the first position are turned too")
{
    Empty world;
    BodySegment* segment = new BodySegment("a", Vec3(1, 1, 0));
    segment->extend(Vec3(2, 0, 0));
    segment->massPoint(1)->setVelocity(Vec3(0.5f, 0, 0));
    const std::string text = world.tools.serializeCreature("a");

    world.clear();
    world.tools.deserializeCreature(text, "", Vec3(5, 5, 0), Vec3(0, 1, 0), 3.0f);
    segment = world.body.bodySegment("a");
    CHECK((segment->massPoint(0)->position() - Vec3(5, 2, 0)).norm() < 0.001f);
    CHECK((segment->massPoint(1)->velocity() - Vec3(0, 0.5f, 0)).norm() < 0.001f); // not scaled

    const CreatureData data = SerializeFormat::readCreature(world.tools.serializeCreature("a"));
    CHECK((data.mSegments[0].mRootPosition - Vec3(5, 2, 0)).norm() < 0.001f);
}

TEST_CASE("original behaviour: the scale doesn't change length motors")
{
    Empty world;
    world.tools.restoreCreature(dataFile("creatures/stick.json"), "x", Vec3::Zero(), Vec3(1, 0, 0), 3.0f);
    const LengthMotor* motor = dynamic_cast<const LengthMotor*>(world.body.motorNeuron("x_segment0_lengthMotor0"));
    REQUIRE(motor != nullptr);
    CHECK(motor->maxLength() == 0.01f);
}

TEST_CASE("original files are restored completely")
{
    Empty world;

    SUBCASE("creature")
    {
        world.tools.restoreCreature(dataFile("creatures/stick.json"));
        CHECK(world.body.bodySegments().size() == 3);
        CHECK(world.springs.springs().size() == 9);
        CHECK(world.springs.massPoints().size() == 10);
        CHECK(world.neurons.neurons().size() == 50);
        CHECK(world.neurons.connections().size() == 450);
        CHECK(world.body.motorNeurons().size() == 18);
        CHECK(world.body.sensorNeurons().size() == 9);

        const BodySegment* segment = world.body.bodySegment("segment0");
        CHECK(segment->massPoint(0)->position() == Vec3(0.7f, 0.45f, 0));
        CHECK(segment->massPoint(0)->mass() == 0.1f);
        CHECK(segment->spring(0)->restLength() == 0.01f);
        CHECK(segment->spring(0)->dirStiffness() == 0.3f);
        CHECK(segment->widthProfile() == std::vector<float>{ 0.1f, 0.1f, 0.1f });
        CHECK(segment->node()->nextNodes().size() == 1);
    }

    SUBCASE("simulation")
    {
        world.tools.restoreSimulation(dataFile("simulations/test_Sim.json"));
        CHECK(world.body.bodySegments().size() == 5);
        CHECK(world.neurons.neurons().size() == 230);
        CHECK(world.body.skeletons().size() == 4);
        CHECK(world.body.sensorNeurons().size() == 76); // 56 of them belong to skeletons
        CHECK(world.body.segmentBoundaries(world.body.bodySegments()[0]->name()).size() == 1);
        CHECK(world.body.boundaries().size() > 1);
    }

    for (int i = 0; i < 20; ++i) world.body.update();
    for (const Vec3& position : world.positions()) CHECK(position.allFinite());
}

TEST_CASE("creatures with parts that don't fit together are not created")
{
    Empty world;
    createCreature("a");
    const std::string text = world.tools.serializeCreature("a_trunk");
    world.clear();

    SUBCASE("not JSON")
    {
        CHECK_THROWS_AS(world.tools.deserializeCreature("{ \"a\": "), SerializeException);
        CHECK_THROWS_AS(world.tools.deserializeCreature(""), SerializeException);
        world.checkInvalid("[]", "NeuralNetwork is missing");
    }
    SUBCASE("missing value") { world.checkInvalid(replaced(text, "\"FireDecay\"", "\"FireDelay\""), "NeuralNetwork.Neurons[0].Neuron.FireDecay is missing"); }
    SUBCASE("wrong type") { world.checkInvalid(replaced(text, "\"Delay\": 7", "\"Delay\": \"7\""), "NeuralNetwork.Connections[0].Connection.Delay has the wrong type"); }
    SUBCASE("unknown mass point") { world.checkInvalid(replaced(text, "\"MassPoint2\": 1", "\"MassPoint2\": 100"), "SpringSystem.Springs[0].Spring.MassPoint2 is not valid"); }
    SUBCASE("unconnected springs") { world.checkInvalid(replaced(text, "\"MassPoint2\": 1", "\"MassPoint2\": 3"), "BodySegmentSystem.BodySegments[0].BodySegment.Springs contains springs that are not connected"); }
    SUBCASE("index used twice") { world.checkInvalid(replaced(text, "\"Index\": 1", "\"Index\": 0"), "BodyNodes[1].BodyNode.Index is not valid"); }
    SUBCASE("circle") { world.checkInvalid(replaced(text, "\"AttachmentIndex\": -1", "\"AttachmentIndex\": 0").replace(text.find("\"PreviousNode\": -1") - 1, 18, "\"PreviousNode\": 2 "), "BodyNodes form a circle"); }
    SUBCASE("unknown neuron") { world.checkInvalid(replaced(text, "\"Neuron2\": \"a_output\"", "\"Neuron2\": \"x\""), "neuron x doesn't exist, but is used by a connection from a_pacemaker"); }
    SUBCASE("unknown motor") { world.checkInvalid(replaced(text, "\"Type\": \"DirMotor\"", "\"Type\": \"x\""), "MotorNeurons[0].MotorNeuron.Type is unknown"); }
    SUBCASE("motor at an unknown spring") { world.checkInvalid(replaced(text, "\"Spring\": 3", "\"Spring\": 5"), "the spring of a_dirMotor doesn't exist: 5"); }
    SUBCASE("motor in an unknown segment") { world.checkInvalid(replaced(text, "\"BodySegment\": \"a_trunk\",\n    \"EffectScale\"", "\"BodySegment\": \"x\",\n    \"EffectScale\""), "the segment of a_dirMotor doesn't exist: x"); }
    SUBCASE("segment exists already")
    {
        new BodySegment("a_twig", Vec3::Zero());
        world.checkInvalid(text, "there is a body segment a_twig already");
    }
    SUBCASE("neuron exists already")
    {
        new Neuron("a_sense", 0, 0, 1, 0, 0, 1, 1, 0);
        world.checkInvalid(text, "there is a neuron a_sense already");
    }
}

TEST_CASE("simulations that can't be restored don't change anything")
{
    Empty world;
    createCreature("a");
    world.body.addBoundary(Boundary("box", { Vec2(0, 0), Vec2(1, 0), Vec2(1, 1) }));
    const std::string text = world.tools.serializeSimulation();
    world.springs.setDamping(0.9f);
    world.body.removeBoundaries();
    const std::string before = world.tools.serializeSimulation();

    // the creature exists already
    CHECK_THROWS_WITH_AS(world.tools.deserializeSimulation(text), "there is a body segment a_trunk already", SerializeException);
    CHECK(world.tools.serializeSimulation() == before);

    const size_t start = text.find("\"Coordinates\": [") + 16;
    CHECK_THROWS_WITH_AS(world.tools.deserializeSimulation(std::string(text).insert(start, "1, ")), "Boundaries[0].Boundary.Coordinates must have an even number of values", SerializeException);
    CHECK(world.tools.serializeSimulation() == before);
}

TEST_CASE("a spring can't belong to two segments")
{
    Empty world;
    (new BodySegment("a", Vec3::Zero()))->extend(Vec3(1, 0, 0));
    (new BodySegment("b", Vec3::Zero()))->extend(Vec3(1, 0, 0));
    std::string text = world.tools.serializeSimulation();
    world.clear();

    // the second segment uses the spring of the first one
    const size_t second = text.find("\"Springs\": [", text.find("\"Springs\": [") + 1);
    const size_t index = text.find('1', second);
    REQUIRE(index != std::string::npos);
    text[index] = '0';
    world.checkInvalid(text, "BodySegmentSystem.BodySegments[1].BodySegment.Springs contains a spring that is used already");
}

TEST_CASE("invalid numbers are not saved, because the file couldn't be read")
{
    Empty world;
    createCreature("a");
    world.neurons.neuron("a_sense")->setGain(std::numeric_limits<float>::quiet_NaN());
    CHECK_THROWS_WITH_AS(world.tools.serializeSimulation(), "NeuralNetwork.Neurons.2.Neuron.Gain can't be saved because it is not a valid number", SerializeException);
}

TEST_CASE("files")
{
    Empty world;
    createCreature("a");
    const std::string text = world.tools.serializeSimulation();
    const std::string fileName = "test_serialize_" + std::to_string(std::random_device()()) + ".json";

    world.tools.saveSimulation(fileName);
    CHECK(readFile(fileName) == text);
    world.clear();
    world.tools.restoreSimulation(fileName);
    CHECK(world.tools.serializeSimulation() == text);

    world.tools.saveCreature("a_trunk", fileName);
    world.clear();
    world.tools.restoreCreature(fileName);
    CHECK(world.body.bodySegments().size() == 3);

    // a creature that can't be saved must not damage an existing file
    CHECK_THROWS_AS(world.tools.saveCreature("unknown", fileName), SerializeException);
    CHECK(readFile(fileName).size() > 1000);
    std::remove(fileName.c_str());

    CHECK_THROWS_WITH_AS(world.tools.restoreCreature("unknown.json"), "can't read unknown.json", SerializeException);
    CHECK_THROWS_WITH_AS(world.tools.saveSimulation("unknown/x.json"), "can't write unknown/x.json", SerializeException);
}

TEST_CASE("the visualization is restored")
{
    Empty world;
    BodyVisualization& visualization = BodyVisualization::get();
    const VisualStyle oldSegmentStyle = visualization.defaultSegmentStyle();
    const VisualStyle oldWingStyle = visualization.defaultWingStyle();

    createCreature("a");
    visualization.update();
    visualization.addWing({ world.body.bodySegment("a_trunk"), world.body.bodySegment("a_branch") });
    VisualStyle& segmentStyle = visualization.visualBodySegment("a_twig")->style();
    segmentStyle.mColor = { { 0.1f, 0.2f, 0.3f, 0.4f } };
    segmentStyle.mTextureOffset = Vec2(0.5f, 0.6f);
    segmentStyle.mTextureScale = Vec2(0.7f, 0.8f);
    segmentStyle.mTextureColorScale = 0.9f;
    segmentStyle.mTextureAlphaScale = 1.1f;
    segmentStyle.mWidthScale = 1.2f;
    segmentStyle.mTwistStripeScale = 0.3f;
    visualization.visualBodyWings()[0]->style().mColor = { { 0.4f, 0.3f, 0.2f, 0.1f } };
    visualization.defaultSegmentStyle().mWidthScale = 5.0f;
    visualization.setCrossSection(CrossSection::circle(4, 0.01f));

    RenderSettings settings;
    settings.mGlow.mBlurRadius = 5;
    settings.mGlow.mBlurLongWireScale = 0.25f;
    settings.mFocus.mEnabled = true;
    settings.mFocus.mMaxBlur = 3.0f;
    settings.mBackground = { { 0.1f, 0.2f, 0.3f } };
    settings.mWingLineWidth = 4.0f;
    settings.mSegmentImages.mFileNames = { "a.jpg", "b.jpg" };
    settings.mSegmentImages.mSelectedIndex = 1;
    const std::string text = world.tools.serializeVisualization(settings);

    const std::string creature = world.tools.serializeCreature("a_trunk");
    world.clear();
    visualization.update();
    visualization.defaultSegmentStyle() = oldSegmentStyle;
    visualization.setCrossSection(CrossSection());
    world.tools.deserializeCreature(creature);
    const RenderSettings restored = world.tools.deserializeVisualization(text);

    CHECK(world.tools.serializeVisualization(restored) == text);
    CHECK(visualization.visualBodySegment("a_twig")->style().mTextureScale == Vec2(0.7f, 0.8f));
    CHECK(visualization.visualBodySegment("a_twig")->style().mTwistStripeScale == 0.3f);
    CHECK(visualization.visualBodyWings().size() == 1);
    CHECK(visualization.visualBodyWings()[0]->style().mColor[0] == 0.4f);

    // a wing between segments that don't exist is left out
    const size_t wings = text.find("\"BodyWings\"");
    world.tools.deserializeVisualization(text.substr(0, wings) + replaced(text.substr(wings), "\"a_branch\"", "\"unknown\""));
    CHECK(visualization.visualBodyWings().size() == 1);

    CHECK(visualization.crossSection().size() == 4);
    CHECK(restored.mGlow.mBlurRadius == 5);
    CHECK(restored.mFocus.mEnabled);
    CHECK(restored.mBackground[2] == 0.3f);
    CHECK(restored.mSegmentImages.mSelectedIndex == 1);

    visualization.defaultSegmentStyle() = oldSegmentStyle;
    visualization.defaultWingStyle() = oldWingStyle;
    visualization.setCrossSection(CrossSection());
}

TEST_CASE("an original visualization file is restored, also for segments that don't exist")
{
    Empty world;
    BodyVisualization& visualization = BodyVisualization::get();
    const VisualStyle oldSegmentStyle = visualization.defaultSegmentStyle();
    const VisualStyle oldWingStyle = visualization.defaultWingStyle();

    createCreature("a");
    const RenderSettings settings = world.tools.restoreVisualization(dataFile("visualizations/visSave.json"));
    CHECK(settings.mGlow.mTransWireScale == 2.0f);
    CHECK(settings.mGlow.mSurfaceScale == doctest::Approx(0.24516f));
    CHECK(settings.mGlow.mBlurLineWidthScale == 10.0f);
    CHECK(settings.mSegmentImages.mFileNames.size() == 17);
    CHECK(settings.mSegmentImages.mSelectedIndex == 3);
    CHECK(settings.mViewTranslation.y() == doctest::Approx(-0.6839f));
    CHECK(visualization.defaultSegmentStyle().mWidthScale == doctest::Approx(6.9032f));
    CHECK(visualization.crossSection().size() == 6);

    visualization.defaultSegmentStyle() = oldSegmentStyle;
    visualization.defaultWingStyle() = oldWingStyle;
}

} // TEST_SUITE
