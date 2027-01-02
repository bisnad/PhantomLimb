/** \file test_scene_saving.cpp
*   Saves the simulation as scenes and states, and fades between them.
*/

#include "doctest.h"
#include "dab_pl_control_listener.h"
#include "dab_pl_creature_settings.h"
#include "dab_pl_scene_file.h"
#include "dab_pl_scene_manager.h"
#include "dab_pl_serialize_tools.h"
#include "dab_pl_sim_body_node.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_dir_motor.h"
#include "dab_pl_sim_length_sensor.h"
#include "dab_pl_sim_neural_simulation.h"
#include "dab_pl_sim_neuron.h"
#include "dab_pl_sim_point_attraction.h"
#include "dab_pl_sim_skeleton_attachment.h"
#include "dab_pl_sim_spring_simulation.h"
#include "dab_pl_simulation_sender.h"
#include "dab_pl_skeleton_tracker.h"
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

#ifdef _WIN32
#include <direct.h>
#else
#include <unistd.h>
#define _rmdir rmdir
#endif

using namespace dab;
using namespace dab::pl;

namespace
{

using Change = SceneManager::Change;
using Vec3 = Vectorf<3>;

/// The same JSON texts, apart from rounding errors: directions are normalised again when they are loaded.
bool sameData(const std::string& pText1, const std::string& pText2)
{
    std::istringstream lines1(pText1), lines2(pText2);
    std::string line1, line2;
    while (std::getline(lines1, line1))
    {
        if (!std::getline(lines2, line2)) return false;
        if (line1 == line2) continue;
        const size_t start = line1.find_first_of("-0123456789", line1.find(':') == std::string::npos ? 0 : line1.find(':'));
        if (start == std::string::npos || line1.compare(0, start, line2, 0, start) != 0) return false;
        try { if (std::abs(std::stod(line1.substr(start)) - std::stod(line2.substr(start))) > 1e-6) return false; }
        catch (const std::exception&) { return false; }
    }
    return !std::getline(lines2, line2);
}

/// An empty simulation. All files with the tag in their name are deleted after the test.
struct SavingWorld
{
    SavingWorld()
    {
        for (int i = 0; i < 6 && !std::ifstream(folder + "/creatures/poles/pole.json"); ++i) folder = "../" + folder; // the tests can run in different folders
        reset();
        manager.setFiles(folder, [this] { return files; });
        manager.setRenderFunctions([this] { return render; }, [this](const RenderSettings& pSettings) { render = pSettings; });
        manager.setChangeFunction([this](Change pChange) { changes.push_back(pChange); });
        manager.setErrorFunction([](const std::string& pError) { FAIL(pError); });
    }

    ~SavingWorld()
    {
        reset();
        manager.setFiles("", nullptr);
        manager.setRenderFunctions(nullptr, nullptr);
        manager.setViewFunction(nullptr);
        manager.setChangeFunction(nullptr);
        manager.setErrorFunction(nullptr);
        for (const std::string& scene : scenes)
        {
            std::remove((folder + "/scenes/" + scene + ".json").c_str());
            for (const std::string kind : { "creatures", "simulations", "visualizations" })
            {
                const std::string parent = folder + "/" + kind + "/scenes";
                for (const std::string state : { "start", "other", "third_state" }) std::remove((parent + "/" + scene + "/" + state + ".json").c_str());
                _rmdir((parent + "/" + scene).c_str());
                _rmdir(parent.c_str()); // only if it is empty
            }
        }
    }

    void reset()
    {
        manager.clear();
        BodySimulation::get().removeBoundaries();
        CreatureSettingsManager::get().clear();
        BodyVisualization::get().update();
        BodyVisualization::get().defaultSegmentStyle() = VisualStyle();
        BodyVisualization::get().defaultWingStyle() = VisualStyle();
        SpringSimulation::get().setGravity(Vec3::Zero());
        SpringSimulation::get().ground().setActive(false);
    }

    void empty()
    {
        manager.clear();
        BodySimulation::get().removeBoundaries();
        BodyVisualization::get().update();
    }

    /// Like an app that finds the new file.
    std::string save(const std::string& pName)
    {
        const std::string name = tag + pName;
        if (std::find(scenes.begin(), scenes.end(), name) == scenes.end()) scenes.push_back(name);
        manager.save(name);
        if (std::find(files.begin(), files.end(), name + ".json") == files.end()) files.push_back(name + ".json");
        return name;
    }

    template<typename Function>
    static std::string error(const Function& pFunction)
    {
        try { pFunction(); }
        catch (const std::runtime_error& exception) { return exception.what(); }
        return "";
    }

    void run(int pSteps)
    {
        for (int i = 0; i < pSteps; ++i)
        {
            manager.update();
            simulation.update();
            BodyVisualization::get().update();
        }
    }

    /// A chain with four points.
    BodySegment* chain(const std::string& pName, const Vec3& pPosition)
    {
        BodySegment* segment = new BodySegment(pName, pPosition);
        for (int i = 0; i < 3; ++i) segment->extend(Vec3(0.1f, 0.0f, 0.0f), 2.0f);
        return segment;
    }

    std::string simulationText() const { return SerializeTools::get().serializeSimulation(); }
    std::string lookText() const { return SerializeTools::get().serializeVisualization(render); }

    SceneManager& manager = SceneManager::get();
    BodySimulation& simulation = BodySimulation::get();
    SpringSimulation& springs = SpringSimulation::get();
    BodyVisualization& look = BodyVisualization::get();
    std::string folder = "configs";
    const std::string tag = "test_saving_" + std::to_string(std::random_device()()) + "_"; ///< tests can run at the same time
    std::vector<std::string> files = { "monster.json", "walker.json" };
    std::vector<std::string> scenes;
    std::vector<Change> changes;
    RenderSettings render;
};

} // namespace

TEST_SUITE("scene saving")
{

TEST_CASE("a saved scene contains everything")
{
    SavingWorld world;
    BodySimulation& simulation = world.simulation;
    simulation.addSkeletons(4);

    // two creatures with a wing between them
    new Neuron("drive", 0.3f, 0.0f, 1.0f, 0.01f, 0.0f, 1.0f, 1.0f, 1);
    new Neuron("lonely", 0.7f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0);
    BodySegment* a = world.chain("a", Vec3(0.2f, 0.5f, 0.0f));
    BodySegment* b = world.chain("b", Vec3(0.2f, 0.9f, 0.0f));
    new BodySegment("branch", a, 2, Vec3(0.0f, 0.1f, 0.0f), 1.0f, 1.0f);
    b->setSpringType(-1, SpringType::Angled);
    b->fixRoot(true);
    (new DirMotor("motor", "drive", "a", 1))->setEffectScale(0.4f);
    new LengthSensor("sensor", "lonely", "b", 0);
    Boundary triangle("triangle", { { 0.0f, 0.0f }, { 1.0f, 0.0f }, { 0.5f, 1.4f } });
    triangle.setFriction(0.4f);
    simulation.addBoundary(triangle);
    simulation.addBoundaryAssignment("a", "triangle");
    new PointAttraction("pull", "a", 3, Vec3(0.5f, 0.5f, 0.0f), 0.001f);
    new SkeletonAttachment("hand", "branch", 0, 1, SkeletonJoint::LeftHand);
    world.springs.setGravity(Vec3(0.0f, 0.0002f, 0.0f));
    world.look.update();
    world.look.addWing({ a, b })->style().mColor = { { 0.1f, 0.2f, 0.3f, 0.4f } };
    world.look.visualBodySegment("b")->style().mWidthScale = 3.5f;
    world.look.visualBoundary("triangle")->setRegionVisible(true);
    world.look.visualBoundary("triangle")->setRegionColor({ { 0.9f, 0.1f, 0.0f, 0.5f } });
    world.render.mLight.mDiffuseScale = 0.77f;
    world.render.mBackground = { { 0.0f, 0.25f, 0.5f } };
    world.run(5);

    const std::string name = world.save("full");
    CHECK(world.changes == std::vector<Change>{ Change::Saved });
    REQUIRE(world.manager.scene() != nullptr);
    CHECK(world.manager.scene()->name() == name);
    CHECK(world.manager.scene()->type() == "custom");
    CHECK(world.manager.scene()->stateCount() == 1);
    CHECK(world.manager.scene()->view() == nullptr);
    CHECK(simulation.bodySegment("a") == a); // it just continues

    const std::string simulationText = world.simulationText(), lookText = world.lookText();
    world.empty();
    world.render = RenderSettings();
    world.springs.setGravity(Vec3::Zero());
    CHECK(simulation.bodySegments().empty());
    CHECK(simulation.boundaries().empty());

    world.manager.select(name);
    CHECK(sameData(world.simulationText(), simulationText));
    CHECK(!sameData(world.simulationText(), lookText));
    CHECK(world.lookText() == lookText);

    // creatures are separate from the settings of the simulation
    const std::string path = "/scenes/" + name + "/start.json";
    CHECK(SerializeFormat::readCreature(SerializeTools::load(world.folder + "/creatures" + path)).mSegments.size() == 3);
    CHECK(SerializeTools::load(world.folder + "/simulations" + path).find("\"motor\"") == std::string::npos);
    CHECK(SerializeTools::load(world.folder + "/scenes/" + name + ".json").find("branch") == std::string::npos);
}

TEST_CASE("the camera is part of a scene unless it shows the stage")
{
    SavingWorld world;
    world.chain("a", Vec3::Zero());
    world.manager.setViewFunction([](SceneSettings::View& pView)
    {
        pView.mPosition = Vec3(0.0f, 0.0f, -2.0f);
        pView.mUp = Vec3(0.0f, -1.0f, 0.0f);
        pView.mFieldOfView = 30.0f;
        return true;
    });
    world.save("view");
    const SceneSettings::View* view = world.manager.scene()->view();
    REQUIRE(view != nullptr);
    CHECK(view->mPosition == Vec3(0.0f, 0.0f, -2.0f));
    CHECK(view->mUp == Vec3(0.0f, -1.0f, 0.0f));
    CHECK(view->mFieldOfView == 30.0f);
}

TEST_CASE("states fade from the current values to the saved ones")
{
    SavingWorld world;
    BodySegment* a = world.chain("a", Vec3(0.2f, 0.5f, 0.0f));
    new Neuron("constant", 0.2f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0);
    DirMotor* motor = new DirMotor("motor", "constant", "a", 1);
    world.simulation.addBoundary(Boundary("box", { { 0.0f, 0.0f }, { 1.0f, 0.0f }, { 1.0f, 1.0f }, { 0.0f, 1.0f } }));
    a->fixRoot(true);
    a->setSpringLengthStiffness(-1, 0.1f);
    world.springs.setDamping(0.2f);
    motor->setEffectScale(0.0f);
    world.look.update();
    world.look.visualBodySegment("a")->style().mColor = { { 0.0f, 0.0f, 0.0f, 1.0f } };
    const std::string name = world.save("fade");

    // changes with commands
    a->setSpringLengthStiffness(-1, 0.3f);
    a->setPointMass(0, 0.1f);
    a->massPoint(0)->setPosition(Vec3(0.4f, 0.5f, 0.0f));
    world.springs.setDamping(0.6f);
    motor->setEffectScale(1.0f);
    NeuralSimulation::get().neuron("constant")->setActivity(1.0f);
    world.simulation.boundary("box")->setVertices({ { 0.0f, 0.0f }, { 2.0f, 0.0f }, { 2.0f, 1.0f }, { 0.0f, 1.0f } });
    world.simulation.boundary("box")->setCollisionActive(false);
    world.look.visualBodySegment("a")->style().mColor = { { 1.0f, 0.5f, 0.0f, 1.0f } };
    world.render.mGlow.mFinalScale = 3.0f;
    world.manager.saveState("", "other", 2.0f);
    CHECK(world.manager.scene()->stateCount() == 2);
    CHECK(world.manager.scene()->stateName(1) == "other");
    CHECK(world.manager.scene()->fadeTime(1) == 2.0f);
    CHECK(world.manager.state() == 1);

    // at once, because the scene was saved without a fade time. The fixed point returns to its place
    world.manager.selectState("", "start");
    world.manager.update();
    CHECK(!world.manager.fading());
    CHECK(world.simulation.bodySegment("a") == a); // the same creature
    CHECK(a->spring(1)->stiffness() == doctest::Approx(0.1f));
    CHECK(a->massPoint(0)->mass() == 0.0f);
    CHECK(a->massPoint(0)->position().x() == doctest::Approx(0.2f));
    CHECK(world.springs.damping() == doctest::Approx(0.2f));
    CHECK(motor->effectScale() == 0.0f);
    CHECK(world.simulation.boundary("box")->vertices()[1].x() == doctest::Approx(1.0f));
    CHECK(world.simulation.boundary("box")->collisionActive());
    CHECK(world.look.visualBodySegment("a")->style().mColor[0] == 0.0f);
    CHECK(world.render.mGlow.mFinalScale == doctest::Approx(1.0f));
    world.run(2);
    CHECK(NeuralSimulation::get().neuron("constant")->activity() == doctest::Approx(0.2f));

    // gradually
    world.manager.selectState("", "other");
    for (int i = 0; i < 33; ++i) world.manager.update();
    CHECK(world.manager.fading());
    CHECK(a->spring(1)->stiffness() == doctest::Approx(0.2f).epsilon(0.01));
    CHECK(a->massPoint(0)->mass() == doctest::Approx(0.1f)); // free at once
    CHECK(world.springs.damping() == doctest::Approx(0.4f).epsilon(0.01));
    CHECK(motor->effectScale() == doctest::Approx(0.5f).epsilon(0.01));
    CHECK(world.simulation.boundary("box")->vertices()[1].x() == doctest::Approx(1.5f).epsilon(0.01));
    CHECK(!world.simulation.boundary("box")->collisionActive()); // off at the beginning
    CHECK(world.look.visualBodySegment("a")->style().mColor[0] == doctest::Approx(0.5f).epsilon(0.01));
    CHECK(world.render.mGlow.mFinalScale == doctest::Approx(2.0f).epsilon(0.01));
    for (int i = 0; i < 34; ++i) world.manager.update();
    CHECK(!world.manager.fading());
    CHECK(world.springs.damping() == doctest::Approx(0.6f));

    // selected again, a state undoes later changes
    world.springs.setDamping(0.9f);
    world.manager.selectState("", "other");
    for (int i = 0; i < 67; ++i) world.manager.update();
    CHECK(world.springs.damping() == doctest::Approx(0.6f));

    // the file contains both states
    world.empty();
    world.manager.selectState(name, "other");
    for (int i = 0; i < 67; ++i) world.manager.update();
    CHECK(world.springs.damping() == doctest::Approx(0.6f));
}

TEST_CASE("states can contain other creatures")
{
    SavingWorld world;
    BodySegment* a = world.chain("a", Vec3(0.2f, 0.5f, 0.0f));
    world.chain("leaves", Vec3(0.2f, 0.9f, 0.0f));
    world.simulation.addBoundary(Boundary("old", { { 0.0f, 0.0f }, { 1.0f, 0.0f }, { 1.0f, 1.0f } }));
    world.simulation.addBoundaryAssignment("a", "old");
    world.save("parts");

    delete world.simulation.bodySegment("leaves");
    BodySegment* branch = new BodySegment("branch", a, 3, Vec3(0.1f, 0.0f, 0.0f), 1.0f, 1.0f);
    new Neuron("drive", 0.3f, 0.0f, 1.0f, 0.01f, 0.0f, 1.0f, 1.0f, 1);
    new DirMotor("motor", "drive", "branch", 0);
    world.simulation.addSkeletons(1);
    new SkeletonAttachment("hand", "a", 0, 0, SkeletonJoint::LeftHand);
    new PointAttraction("pull", "a", 3, Vec3(0.5f, 0.5f, 0.0f), 0.002f);
    world.simulation.removeBoundary("old");
    world.simulation.addBoundary(Boundary("new", { { 0.0f, 0.0f }, { 2.0f, 0.0f }, { 1.0f, 1.0f } }));
    world.simulation.addBoundaryAssignment("a", "new");
    world.look.update();
    world.look.addWing({ a, branch });
    world.manager.saveState("", "other", 1.0f);

    world.manager.selectState(0);
    world.manager.update();
    CHECK(world.simulation.bodySegments().size() == 2);
    CHECK(world.simulation.bodySegment("leaves") != nullptr);
    CHECK(world.simulation.motorNeurons().empty());
    CHECK(NeuralSimulation::get().neuron("drive") == nullptr);
    CHECK(world.simulation.skeletonAttachments().empty());
    CHECK(world.simulation.pointAttractions().empty());
    CHECK(world.simulation.boundary("new") == nullptr);
    REQUIRE(world.simulation.segmentBoundaries("a").size() == 1);
    CHECK(world.simulation.segmentBoundaries("a")[0]->name() == "old");
    CHECK(world.look.visualBodyWings().empty());

    // the creature is somewhere else now, and the new part grows there
    a = world.simulation.bodySegment("a");
    for (int i = 0; i < 4; ++i) a->massPoint(i)->setPosition(a->massPoint(i)->position() + Vec3(0.3f, 0.0f, 0.0f));
    const Vec3 tip = a->massPoint(3)->position();
    world.manager.selectState(1);
    a = world.simulation.bodySegment("a");
    branch = world.simulation.bodySegment("branch");
    REQUIRE(branch != nullptr);
    CHECK(branch->node()->previousNode() == a->node());
    CHECK((a->massPoint(3)->position() - tip).norm() < 1e-5f);
    CHECK((branch->massPoint(1)->position() - tip).norm() == doctest::Approx(0.1f).epsilon(0.01));
    CHECK(world.simulation.boundary("old") == nullptr);

    for (int i = 0; i < 17; ++i) world.manager.update();
    world.look.update();
    CHECK(world.look.visualBodySegment("branch")->style().mColor[3] == doctest::Approx(0.5f).epsilon(0.1));
    CHECK(!world.simulation.boundary("new")->active()); // at the end
    REQUIRE(world.simulation.pointAttraction("pull") != nullptr);
    CHECK(world.simulation.pointAttraction("pull")->force() == doctest::Approx(0.001f).epsilon(0.1));
    REQUIRE(world.simulation.skeletonAttachment("hand") != nullptr);
    CHECK(world.simulation.skeletonAttachment("hand")->stiffness() == doctest::Approx(0.125f).epsilon(0.3));
    world.run(40);
    CHECK(world.simulation.boundary("new")->active());
    CHECK(world.simulation.skeletonAttachment("hand")->stiffness() == 1.0f);
    CHECK(world.look.visualBodyWings().size() == 1);
    CHECK(world.simulation.motorNeuron("motor") != nullptr);
    CHECK(std::isfinite(a->massPoint(3)->position().norm()));
}

TEST_CASE("the original scenes can get more states")
{
    SavingWorld world;
    const std::string original = SerializeTools::load(world.folder + "/scenes/monster.json");
    const std::string name = world.tag + "monster";
    std::string text = original;
    text.replace(text.find("\"monster\""), 9, "\"" + name + "\"");
    SerializeTools::save(text, world.folder + "/scenes/" + name + ".json");
    world.files.push_back(name + ".json");
    world.scenes.push_back(name);

    world.manager.select(name);
    const int count = world.manager.scene()->stateCount();
    const float stepSize = world.simulation.springStepSize(), damping = world.springs.damping();
    const float width = world.look.visualBodySegments()[0]->style().mWidthScale;
    world.manager.selectState("", "thicker");
    for (int i = 0; i < 331; ++i) world.manager.update();
    REQUIRE(!world.manager.fading());
    const float thickWidth = world.look.visualBodySegments()[0]->style().mWidthScale;
    CHECK(thickWidth > 2.0f * width);

    world.springs.setDamping(damping + 0.5f);
    world.manager.saveState("", "Third State", 1.0f);
    CHECK(world.manager.scene()->type() == "monster");
    CHECK(world.manager.scene()->stateCount() == count + 1);
    CHECK(world.manager.state() == count);

    // the rest of the file is the same as before
    const std::string changed = SerializeTools::load(world.folder + "/scenes/" + name + ".json");
    const size_t end = text.find_last_of('}', text.find_last_of(']')) + 1; // of the last state
    CHECK(changed.compare(0, end, text, 0, end) == 0);
    CHECK(changed.compare(changed.size() - (text.size() - end), std::string::npos, text, end, std::string::npos) == 0);

    // back to states with settings: first to the last one, and then to the other one
    world.manager.selectState("", "monster");
    for (int i = 0; i < 17; ++i) world.manager.update();
    CHECK(world.springs.damping() == doctest::Approx(damping).epsilon(0.01));
    CHECK(world.look.visualBodySegments()[0]->style().mWidthScale == doctest::Approx(thickWidth).epsilon(0.1));
    for (int i = 0; i < 17; ++i) world.manager.update();
    CHECK(!world.manager.fading());
    CHECK(world.look.visualBodySegments()[0]->style().mWidthScale == doctest::Approx(width));
    CHECK(world.simulation.springStepSize() == stepSize);

    world.manager.selectState("", "third_state");
    for (int i = 0; i < 34; ++i) world.manager.update();
    CHECK(world.springs.damping() == doctest::Approx(damping + 0.5f));
    CHECK(world.look.visualBodySegments()[0]->style().mWidthScale == doctest::Approx(thickWidth));

    // replaced, not added
    world.springs.setDamping(damping + 0.25f);
    world.manager.saveState(name, "third state", 0.0f);
    CHECK(world.manager.scene()->stateCount() == count + 1);
    CHECK(world.manager.scene()->stateName(count) == "Third State");
    CHECK(world.manager.scene()->fadeTime(count) == 0.0f);

    CHECK(world.error([&] { world.manager.saveState("", "thicker", 0.0f); }) == "the state 'thicker' of the scene '" + name + "' was not created with this command. Choose another name");
    CHECK(world.error([&] { world.save("monster"); }) == "the scene '" + name + "' was not created with this command. Choose another name");

    // as a scene of its own
    const size_t segments = world.simulation.bodySegments().size();
    const std::string copy = world.save("copy");
    CHECK(world.manager.scene()->stateCount() == 1);
    world.manager.select(copy);
    CHECK(world.simulation.bodySegments().size() == segments);
    CHECK(world.springs.damping() == doctest::Approx(damping + 0.25f));
}

TEST_CASE("names and mistakes")
{
    SavingWorld world;
    world.chain("a", Vec3::Zero());
    CHECK(world.error([&] { world.manager.saveState("", "other", 0.0f); }) == "no scene is open. Save it as a scene first");
    CHECK(world.error([&] { world.manager.saveState(world.tag + "nothing", "other", 0.0f); }).find("there is no scene") == 0);
    for (const std::string name : { "../evil", "a/b", "a\\b", "c:x", "a.json", "", "nul", "COM1", "a\"b" })
    {
        INFO(name);
        CHECK(!world.error([&] { world.manager.save(name); }).empty());
    }
    CHECK(world.manager.scene() == nullptr);
    CHECK(SceneFile::fileName("My Scene-2") == "My_Scene-2");

    // the same name again replaces it, until there are other states
    const std::string name = world.save("again");
    world.springs.setDamping(0.33f);
    world.save("again");
    CHECK(world.manager.scene()->snapshot(0)->mSimulation.mDamping == doctest::Approx(0.33f));
    CHECK(world.error([&] { world.manager.saveState("", "other", -1.0f); }) == "the fade time can't be negative");
    CHECK(!world.error([&] { world.manager.saveState("", "a/b", 0.0f); }).empty());
    world.manager.saveState("", "other", 0.0f);
    CHECK(world.error([&] { world.manager.save(name); }).find("the scene '" + name + "' has several states") == 0);
    CHECK(world.manager.scene()->stateCount() == 2);

    // the first state can be replaced, too
    world.springs.setDamping(0.44f);
    world.manager.saveState("", "start", 1.5f);
    CHECK(world.manager.state() == 0);
    CHECK(world.manager.scene()->stateCount() == 2);
    CHECK(world.manager.scene()->fadeTime(0) == 1.5f);

    // a state for a scene that is not open
    const std::string second = world.save("second");
    world.springs.setDamping(0.55f);
    world.manager.saveState(name, "other", 0.0f);
    CHECK(world.manager.scene()->name() == second);
    CHECK(world.manager.scene()->stateCount() == 1);
    CHECK(Scene::create(world.folder, name + ".json")->snapshot(1)->mSimulation.mDamping == doctest::Approx(0.55f));

    // invalid numbers can't be saved, and the old files stay
    world.springs.setGravity(Vec3(std::numeric_limits<float>::infinity(), 0.0f, 0.0f));
    CHECK(!world.error([&] { world.save("second"); }).empty());
    world.springs.setGravity(Vec3::Zero());
    CHECK(world.error([&] { world.manager.select(second); }) == "");

    // a missing file is noticed before the current scene is closed
    std::remove((world.folder + "/creatures/scenes/" + name + "/start.json").c_str());
    CHECK(world.error([&] { world.manager.select(name); }).find("start.json") != std::string::npos);
    CHECK(world.manager.scene()->name() == second);
}

TEST_CASE("states are added to files of any layout")
{
    SceneFile::State state;
    state.mName = "new";
    state.mFadeTime = 0.1f;
    state.mFiles = { "c", "s", "v" };
    const std::string newText = "{\n    \"Name\": \"new\",\n    \"FadeTime\": 0.1,\n    \"CreaturesFile\": \"c\",\n    \"SimulationFile\": \"s\",\n    \"VisualizationFile\": \"v\"\n}";

    // the word in other places is ignored, and so are brackets in texts
    const std::string before = "{ \"Name\": \"States\", \"Special\": { \"States\": [ { } ] }, \"X\": [ [ 1 ], \"]}\\\"\" ],\n\"States\":\n[\n{ \"Name\": \"a]\", \"Simulation\": { \"Gravity\": [ 0, 1, 2 ] } },\n{ \"Name\": \"b\" }";
    const std::string after = "\n], \"Last\": [ { } ] }";
    CHECK(SceneFile::setState(before + after, state, -1) == before + ",\n" + newText + after);
    CHECK(SceneFile::setState(before + after, state, 1) == before.substr(0, before.rfind('{')) + newText + after);
    CHECK_THROWS_AS(SceneFile::setState("{ \"Name\": \"x\" }", state, -1), SerializeException);
}

TEST_CASE("settings that were restored from a file are part of the scene when it is saved again")
{
    SavingWorld world;
    SpringSimulation& springs = SpringSimulation::get();
    springs.setViscosityScale(0.02f);
    BodySimulation::get().setSpringSimStepCount(50);
    world.manager.storeDefaults();
    world.manager.startNew();
    const std::string name = world.save("restored");

    SerializeTools::get().restoreSimulation(world.folder + "/simulations/softSim2.json"); // only contains settings
    world.save("restored");

    world.manager.startNew();
    CHECK(springs.viscosityScale() == doctest::Approx(0.02f));
    world.manager.select(name);
    CHECK(springs.viscosityScale() == doctest::Approx(0.2523f));
    CHECK(BodySimulation::get().springStepCount() == 20);
    world.manager.forgetDefaults();
}

/// The same connections as in the app.
struct RestoringWorld : public SavingWorld
{
    RestoringWorld()
    : listener(sender, tracker)
    {
        listener.setConfigFolder(folder);
        listener.setRenderFunctions([this] { return render; }, [this](const RenderSettings& pSettings) { render = pSettings; });
        listener.setClearedFunction([this] { manager.simulationCleared(); });
        listener.setRestoredFunction([this](ControlListener::FileKind pKind, const std::string& pFile, const std::vector<std::string>& pNewSegments)
        {
            if (pKind == ControlListener::FileKind::Simulation) manager.simulationRestored(pFile);
            else if (pKind == ControlListener::FileKind::Visualization) manager.visualizationRestored(pFile);
            manager.creaturesRestored(pFile, pNewSegments);
        });
        manager.storeDefaults();
        manager.startNew();
    }

    ~RestoringWorld() { manager.forgetDefaults(); }

    void restore(const std::string& pCommand, const std::string& pFile)
    {
        OscMessage message(pCommand);
        message.mValues.push_back(pFile);
        listener.execute(message);
    }

    void restoreCreature(const std::string& pName, const std::string& pFile)
    {
        OscMessage message("/RestoreCreature");
        message.mValues.push_back(pName);
        for (const float value : { 0.5f, 0.5f, 0.0f, 0.0f, 1.0f, 0.0f }) message.mValues.push_back(value);
        message.mValues.push_back(pFile);
        listener.execute(message);
    }

    bool exists(const std::string& pKind, const std::string& pScene, const std::string& pState = "start") const
    {
        return std::ifstream(folder + "/" + pKind + "/scenes/" + pScene + "/" + pState + ".json").good();
    }

    SceneSnapshot::Files filesOf(int pState = 0) const { return manager.scene()->snapshot(pState)->mFiles; }
    std::vector<std::string> sources(int pState = 0) const { return manager.scene()->snapshot(pState)->mCreatureSources; }

    SimulationSender sender;
    SkeletonTracker tracker;
    ControlListener listener;
};

TEST_CASE("a scene uses restored files as long as nothing was changed")
{
    RestoringWorld world;
    const std::string simulationFile = "simulations/softSim2.json", lookFile = "visualizations/visSave.json";
    const std::string simulationBefore = SerializeTools::load(world.folder + "/" + simulationFile), lookBefore = SerializeTools::load(world.folder + "/" + lookFile);

    world.restore("/RestoreSimulation", "softSim2.json"); // is found in "simulations"
    world.restore("/RestoreVisualization", lookFile);
    world.restoreCreature("star", "creatures/stick.json");
    const std::string name = world.save("shared");
    CHECK(world.filesOf().mSimulation == simulationFile);
    CHECK(world.filesOf().mVisualization == lookFile);
    CHECK(world.filesOf().mCreatures == "creatures/scenes/" + name + "/start.json");
    CHECK(world.exists("creatures", name));
    CHECK(!world.exists("simulations", name));
    CHECK(!world.exists("visualizations", name));
    CHECK(world.sources() == std::vector<std::string>{ "creatures/stick.json" });

    // everything comes back
    const size_t segmentCount = world.simulation.bodySegments().size();
    world.manager.startNew();
    CHECK(world.springs.viscosityScale() != doctest::Approx(0.2523f));
    world.manager.select(name);
    CHECK(world.simulation.bodySegments().size() == segmentCount);
    CHECK(world.springs.viscosityScale() == doctest::Approx(0.2523f));
    CHECK(world.simulation.springStepCount() == 20);
    CHECK(world.render.mGlow.mLineWidthScale == doctest::Approx(5.09677f)); // in visSave.json
    CHECK(world.look.visualBodySegments()[0]->style().mColor == world.look.defaultSegmentStyle().mColor);

    // also if the scene is saved again after it was opened
    world.save("shared");
    CHECK(world.filesOf().mSimulation == simulationFile);
    CHECK(world.filesOf().mVisualization == lookFile);
    CHECK(world.sources() == std::vector<std::string>{ "creatures/stick.json" });

    // a state with changes gets files of its own
    world.springs.setDamping(0.77f);
    world.manager.saveState("", "other", 0.0f);
    CHECK(world.filesOf(1).mSimulation == "simulations/scenes/" + name + "/other.json");
    CHECK(world.filesOf(1).mVisualization == lookFile);
    CHECK(world.filesOf(0).mSimulation == simulationFile);
    world.render.mLight.mDiffuseScale = 0.9f; // not in the shared file
    world.manager.saveState("", "other", 0.0f);
    CHECK(world.filesOf(1).mVisualization == "visualizations/scenes/" + name + "/other.json");

    world.manager.startNew();
    world.manager.selectState(name, "other");
    for (int i = 0; i < 3; ++i) world.manager.update();
    CHECK(world.springs.damping() == doctest::Approx(0.77f));
    CHECK(world.render.mLight.mDiffuseScale == doctest::Approx(0.9f));
    world.manager.selectState("", "start");
    for (int i = 0; i < 3; ++i) world.manager.update();
    CHECK(world.springs.damping() == doctest::Approx(0.1f));
    CHECK(world.render.mLight.mDiffuseScale == doctest::Approx(0.5f)); // the default light

    CHECK(SerializeTools::load(world.folder + "/" + simulationFile) == simulationBefore);
    CHECK(SerializeTools::load(world.folder + "/" + lookFile) == lookBefore);
}

TEST_CASE("a scene gets copies if something differs from the restored files")
{
    RestoringWorld world;
    std::string name;

    SUBCASE("gravity")
    {
        world.restore("/RestoreSimulation", "simulations/softSim2.json");
        world.springs.setGravity(Vec3(0.0f, 0.001f, 0.0f));
        name = world.save("copied");
        CHECK(world.springs.gravity().y() == doctest::Approx(0.001f));
    }
    SUBCASE("a boundary")
    {
        world.restore("/RestoreSimulation", "simulations/softSim2.json");
        world.simulation.addBoundary(Boundary("mine", { { 0.0f, 0.0f }, { 1.0f, 0.0f }, { 1.0f, 1.0f } }));
        name = world.save("copied");
    }
    SUBCASE("the color of a creature that existed before")
    {
        world.chain("a", Vec3::Zero());
        world.look.update();
        world.look.visualBodySegment("a")->style().mColor = { { 1.0f, 0.0f, 0.0f, 1.0f } };
        world.restore("/RestoreVisualization", "visualizations/visSave.json");
        name = world.save("copied");
        CHECK(world.exists("visualizations", name));
        world.manager.startNew();
        world.manager.select(name);
        CHECK(world.look.visualBodySegment("a")->style().mColor[1] == 0.0f);
    }
    SUBCASE("a file of another scene")
    {
        world.springs.setDamping(0.4f);
        const std::string first = world.save("first");
        world.manager.startNew();
        world.restore("/RestoreSimulation", "simulations/scenes/" + first + "/start.json");
        name = world.save("copied");
        CHECK(world.springs.damping() == doctest::Approx(0.4f));
    }
    SUBCASE("a new scene")
    {
        world.restore("/RestoreSimulation", "simulations/softSim2.json");
        world.manager.startNew();
        name = world.save("copied");
    }

    CHECK(world.exists("simulations", name));
    CHECK(world.filesOf().mSimulation == "simulations/scenes/" + name + "/start.json");
}

TEST_CASE("the neurons of skeletons are only saved if a creature uses them")
{
    SavingWorld world;
    const auto neurons = [&](const std::string& pScene)
    {
        std::vector<std::string> names;
        for (const NeuronData& neuron : SerializeFormat::readCreature(SerializeTools::load(world.folder + "/creatures/scenes/" + pScene + "/start.json")).mNeurons) names.push_back(neuron.mName);
        std::sort(names.begin(), names.end());
        return names;
    };
    world.simulation.addSkeletons(4);
    const std::string name = world.save("neurons");
    CHECK(neurons(name).empty());

    new Neuron("lonely", 0.5f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0);
    Neuron* follower = new Neuron("follower", 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0);
    NeuralSimulation::get().neuron("Skeleton1_HeadNeuron")->connect(follower, 0.7f, 1);
    world.chain("a", Vec3::Zero());
    new DirMotor("motor", "Skeleton2_LeftHandNeuron", "a", 1);
    world.save("neurons");
    CHECK(neurons(name) == std::vector<std::string>{ "Skeleton1_HeadNeuron", "Skeleton2_LeftHandNeuron", "follower", "lonely" });

    world.empty();
    world.manager.select(name);
    CHECK(world.simulation.skeletons().size() == 4);
    CHECK(NeuralSimulation::get().neurons().size() == 4 * 15 + 2);
    CHECK(NeuralSimulation::get().connection("Skeleton1_HeadNeuron", "follower") != nullptr);
    REQUIRE(world.simulation.motorNeuron("motor") != nullptr);
    CHECK(world.simulation.motorNeuron("motor")->neuron() == NeuralSimulation::get().neuron("Skeleton2_LeftHandNeuron"));
}

TEST_CASE("a scene knows where its creatures came from")
{
    RestoringWorld world;
    world.restoreCreature("one", "creatures/stick.json");
    world.restoreCreature("two", "creatures/poles/pole.json");
    world.restoreCreature("three", "creatures/stick.json");
    const std::string name = world.save("sources");
    CHECK(world.sources() == std::vector<std::string>{ "creatures/stick.json", "creatures/poles/pole.json" });

    // creatures that were removed don't count
    OscMessage remove("/RemoveCreature");
    remove.mValues.push_back("two");
    world.listener.execute(remove);
    world.save("sources");
    CHECK(world.sources() == std::vector<std::string>{ "creatures/stick.json" });
    world.listener.execute(OscMessage("/ClearSimulation"));
    world.chain("one_segment0", Vec3::Zero()); // the same name as before
    world.save("sources");
    CHECK(world.sources().empty());
    CHECK(SerializeTools::load(world.folder + "/scenes/" + name + ".json").find("CreatureSources") == std::string::npos);

    // the scenes of the project know their files, too
    world.manager.select("monster");
    world.save("monster_copy");
    REQUIRE(world.sources().size() == 1);
    CHECK(world.sources()[0].find("creatures/monsters/") == 0);
}

TEST_CASE("a new scene begins with the default settings")
{
    // other tests have no defaults
    SavingWorld world;
    world.springs.setDamping(0.21f);
    world.render.mLight.mDiffuseScale = 0.6f;
    world.manager.storeDefaults();

    world.chain("a", Vec3::Zero());
    world.simulation.addBoundary(Boundary("mine", { { 0.0f, 0.0f }, { 1.0f, 0.0f }, { 1.0f, 1.0f } }));
    world.springs.setDamping(0.9f);
    world.render.mLight.mDiffuseScale = 0.1f;
    world.manager.startNew();
    CHECK(world.changes == std::vector<Change>{ Change::Closed }); // the app shows the empty stage
    CHECK(world.simulation.bodySegments().empty());
    CHECK(world.simulation.boundaries().empty());
    CHECK(world.springs.damping() == doctest::Approx(0.21f));
    CHECK(world.render.mLight.mDiffuseScale == doctest::Approx(0.6f));

    // also after a saved scene
    world.chain("a", Vec3::Zero());
    world.springs.setDamping(0.9f);
    world.save("closed");
    world.manager.startNew();
    CHECK(world.manager.scene() == nullptr);
    CHECK(world.springs.damping() == doctest::Approx(0.21f));
    world.manager.forgetDefaults();
}

} // TEST_SUITE
