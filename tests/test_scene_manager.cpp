/** \file test_scene_manager.cpp
*   Opens, closes and fades scenes.
*/

#include "doctest.h"
#include "dab_pl_control_listener.h"
#include "dab_pl_creature_settings.h"
#include "dab_pl_scene_manager.h"
#include "dab_pl_serialize_tools.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_neural_simulation.h"
#include "dab_pl_sim_spring_simulation.h"
#include "dab_pl_simulation_sender.h"
#include "dab_pl_skeleton_tracker.h"
#include "dab_pl_vis_body_visualization.h"

#include <cstdio>
#include <fstream>
#include <random>
#include <string>
#include <vector>

using namespace dab;
using namespace dab::pl;

namespace
{

using Change = SceneManager::Change;

/// A simulation with a boundary of its own. Scene files that were added are deleted after the test.
struct ManagerWorld
{
    ManagerWorld()
    {
        for (int i = 0; i < 6 && !std::ifstream(folder + "/creatures/poles/pole.json"); ++i) folder = "../" + folder; // the tests can run in different folders
        reset();
        manager.setFiles(folder, [this] { return files; });
        manager.setRenderFunctions([this] { return render; }, [this](const RenderSettings& pSettings) { render = pSettings; });
        manager.setChangeFunction([this](Change pChange) { changes.push_back(pChange); });
        manager.setErrorFunction([](const std::string& pError) { FAIL(pError); });
        BodySimulation::get().addBoundary(Boundary("mine", { { 0.0f, 0.0f }, { 1.0f, 0.0f }, { 1.0f, 1.0f }, { 0.0f, 1.0f } }));
    }

    ~ManagerWorld()
    {
        reset();
        manager.setFiles("", nullptr);
        manager.setRenderFunctions(nullptr, nullptr);
        manager.setChangeFunction(nullptr);
        manager.setErrorFunction(nullptr);
        for (const std::string& name : added) std::remove((folder + "/scenes/" + name).c_str());
    }

    void reset()
    {
        manager.clear();
        BodySimulation::get().removeBoundaries();
        CreatureSettingsManager::get().clear();
        BodyVisualization::get().update();
        BodyVisualization::get().defaultSegmentStyle() = VisualStyle();
        BodyVisualization::get().defaultWingStyle() = VisualStyle();
    }

    /// A copy of a scene file with one change.
    void add(const std::string& pName, const std::string& pOriginal, const std::string& pOld, const std::string& pNew)
    {
        std::string text = SerializeTools::load(folder + "/scenes/" + pOriginal);
        REQUIRE(text.find(pOld) != std::string::npos);
        text.replace(text.find(pOld), pOld.size(), pNew);
        std::ofstream(folder + "/scenes/" + pName) << text;
        added.push_back(pName);
        files.push_back(pName);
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
            BodySimulation::get().update();
        }
    }

    SceneManager& manager = SceneManager::get();
    std::string folder = "configs";
    const std::string tag = "test_manager_" + std::to_string(std::random_device()()) + "_"; ///< tests can run at the same time
    std::vector<std::string> files = { "letters.json", "monster.json", "walker.json" };
    std::vector<std::string> added;
    std::vector<Change> changes;
    RenderSettings render;
};

} // namespace

TEST_SUITE("scene manager")
{

TEST_CASE("the previous settings come back when a scene is closed")
{
    ManagerWorld world;
    SpringSimulation& springs = SpringSimulation::get();
    springs.setDamping(0.123f);
    world.render.mSegmentLineWidth = 7.0f;
    world.render.mShowBoundaries = false;
    BodyVisualization::get().defaultSegmentStyle().mWidthScale = 2.5f;

    world.manager.select("walker");
    REQUIRE(world.manager.scene() != nullptr);
    CHECK(world.manager.scene()->name() == "walker");
    CHECK(springs.medium() == Medium::Physical);
    CHECK(BodySimulation::get().boundary("mine") == nullptr);
    CHECK(BodySimulation::get().boundary("box") != nullptr);
    CHECK(world.render.mSegmentLineWidth != 7.0f);
    CHECK(!world.render.mShowBoundaries); // the choice of the user
    CHECK(world.changes == std::vector<Change>{ Change::Opened });

    // from one scene to another
    world.manager.select("monster");
    CHECK(springs.medium() == Medium::Original);
    CHECK(BodySimulation::get().boundary("box") == nullptr);
    CHECK(world.changes == std::vector<Change>{ Change::Opened, Change::Closed, Change::Opened });

    world.manager.clear();
    CHECK(world.manager.scene() == nullptr);
    CHECK(BodySimulation::get().bodySegments().empty());
    CHECK(BodySimulation::get().skeletons().empty());
    CHECK(BodySimulation::get().boundaries().size() == 1);
    CHECK(BodySimulation::get().boundary("mine") != nullptr);
    CHECK(springs.damping() == doctest::Approx(0.123f));
    CHECK(world.render.mSegmentLineWidth == doctest::Approx(7.0f));
    CHECK(BodyVisualization::get().defaultSegmentStyle().mWidthScale == doctest::Approx(2.5f));
    world.manager.clear(); // nothing is open
    CHECK(world.changes.size() == 4);
}

TEST_CASE("states are selected by name, in the current or in another scene")
{
    ManagerWorld world;
    SceneManager& manager = world.manager;
    CHECK(ManagerWorld::error([&] { manager.selectState("", "wild"); }) == "no scene is open");
    manager.selectState(1);
    CHECK(world.changes.empty());

    manager.selectState("monster", "thicker");
    REQUIRE(manager.scene() != nullptr);
    CHECK(manager.state() == 1);
    CHECK(manager.fading());
    CHECK(world.changes == std::vector<Change>{ Change::Opened, Change::StateSelected });

    // the open scene continues
    const BodySegment* segment = BodySimulation::get().bodySegments()[0];
    const Scene* scene = manager.scene();
    manager.selectState("Monster", "very_thick");
    CHECK(manager.scene() == scene);
    CHECK(BodySimulation::get().bodySegments()[0] == segment);
    CHECK(manager.state() == 2);
    manager.selectState("", "wild");
    CHECK(manager.state() == 3);
    manager.selectState(3); // already selected
    manager.selectState(99);
    manager.selectState(-1);
    CHECK(manager.state() == 3);
    CHECK(world.changes.size() == 4);

    // but it starts again if only the scene is selected
    manager.select("monster");
    CHECK(manager.state() == 0);
    CHECK(!manager.fading());
}

TEST_CASE("a scene is opened again if its creatures were removed")
{
    ManagerWorld world;
    SceneManager& manager = world.manager;
    SimulationSender sender;
    SkeletonTracker tracker;
    ControlListener listener(sender, tracker);
    listener.setClearedFunction([&] { manager.simulationCleared(); });
    listener.setSceneFunctions([&](const std::string& pScene) { manager.select(pScene); },
        [&](const std::string& pScene, const std::string& pState) { manager.selectState(pScene, pState); });
    const auto creatures = [] { return BodySimulation::get().bodySegments().size(); };

    listener.execute(OscMessage("/ClearSimulation")); // no scene is open
    CHECK(manager.scene() == nullptr);

    manager.select("monster");
    const size_t count = creatures();
    REQUIRE(count > 0);

    SUBCASE("the same state, with the name of the scene")
    {
        listener.execute(OscMessage("/ClearSimulation"));
        CHECK(creatures() == 0);
        manager.selectState("monster", "monster");
        CHECK(manager.state() == 0);
    }
    SUBCASE("another state")
    {
        listener.execute(OscMessage("/ClearSimulation"));
        manager.selectState("", "wild");
        CHECK(manager.state() == 3);
        CHECK(manager.fading());
    }
    SUBCASE("a state by index, after an interrupted fade")
    {
        manager.selectState(1);
        world.run(5);
        listener.execute(OscMessage("/ClearSimulation"));
        CHECK(!manager.fading());
        world.run(5);
        CHECK(creatures() == 0);
        manager.selectState(1);
        CHECK(manager.state() == 1);
        CHECK(manager.fading());
    }
    SUBCASE("the scene")
    {
        listener.execute(OscMessage("/ClearSimulation"));
        manager.select("monster");
    }
    SUBCASE("after something else was built")
    {
        listener.execute(OscMessage("/ClearSimulation"));
        OscMessage message("/AddBodySegment");
        message.mValues.push_back("arm");
        for (const float value : { 0.5f, 0.5f, 0.5f, 0.0f, 0.05f, 0.0f }) message.mValues.push_back(value);
        message.mValues.push_back(1);
        message.mValues.push_back(1.0f);
        message.mValues.push_back(0.0f);
        listener.execute(message);
        REQUIRE(creatures() == 1);
        manager.selectState("monster", "thicker");
        CHECK(BodySimulation::get().bodySegment("arm") == nullptr);
    }

    CHECK(creatures() == count);
    world.run(3);

    // after that, the scene continues as usual
    const BodySegment* segment = BodySimulation::get().bodySegments()[0];
    manager.selectState("", "small");
    CHECK(BodySimulation::get().bodySegments()[0] == segment);
}

TEST_CASE("mistakes don't interrupt the current scene")
{
    ManagerWorld world;
    SceneManager& manager = world.manager;
    const std::string wrong = world.tag + "wrong.json";
    world.add(wrong, "monster.json", "\"Damping\"", "\"Dampng\"");
    manager.select("walker");
    const Scene* scene = manager.scene();
    world.changes.clear();

    CHECK(ManagerWorld::error([&] { manager.select("nothing"); }).find("there is no scene 'nothing'") == 0);
    CHECK(ManagerWorld::error([&] { manager.selectState("monster", "tame"); }) == "the scene 'monster' has no state 'tame'. These exist: monster, thicker, very thick, wild, small");
    CHECK(ManagerWorld::error([&] { manager.selectState("", "tame"); }) == "the scene 'walker' has no state 'tame'. These exist: walking");
    CHECK(ManagerWorld::error([&] { manager.select(wrong.substr(0, wrong.find('.'))); }) == "scenes/" + wrong + ": Simulation.Dampng is unknown");
    CHECK(manager.scene() == scene);
    CHECK(world.changes.empty());
}

TEST_CASE("a problem while a scene is built closes it")
{
    ManagerWorld world;
    const std::string missing = world.tag + "missing.json";
    world.add(missing, "walker.json", "walkers/walker.json", "walkers/nobody.json");
    const std::string error = ManagerWorld::error([&] { world.manager.open(missing); });
    CHECK(error.find("scene file " + missing + ": ") == 0);
    CHECK(error.find("nobody.json") != std::string::npos);
    CHECK(world.manager.scene() == nullptr);
    CHECK(SpringSimulation::get().medium() == Medium::Original);
    CHECK(BodySimulation::get().boundary("mine") != nullptr);
    CHECK(BodySimulation::get().boundary("box") == nullptr);
}

TEST_CASE("the next scene is opened in the order of the files")
{
    ManagerWorld world;
    SceneManager& manager = world.manager;
    const std::string wrong = world.tag + "wrong.json";
    world.add(wrong, "monster.json", "\"Damping\"", "\"Dampng\""); // between monster and walker
    world.files = { "monster.json", wrong, "walker.json" };
    manager.open("walker.json");
    manager.openNext();
    CHECK(manager.scene()->name() == "monster");
    CHECK(ManagerWorld::error([&] { manager.openNext(); }) != "");
    CHECK(manager.scene()->name() == "monster");
    manager.openNext(); // the file with the mistake is left out
    CHECK(manager.scene()->name() == "walker");

    world.files.clear();
    CHECK(ManagerWorld::error([&] { manager.openNext(); }).find("there are no files in ") == 0);
}

TEST_CASE("states fade in the time of the scene, including the look")
{
    ManagerWorld world;
    SceneManager& manager = world.manager;
    const auto segment = [](const std::string& pName) { return BodyVisualization::get().visualBodySegment(pName); };

    manager.select("letters");
    CHECK(segment("creature0_segment0")->style().mColor[3] == 0.0f); // only one letter is visible
    const float alpha = segment("creature7_segment0")->style().mColor[3];
    const float width = segment("creature7_segment0")->style().mWidthScale;
    CHECK(alpha > 0.0f);

    manager.selectState("", "all letters");
    const int steps = static_cast<int>(33.0f * manager.scene()->fadeTime(manager.state()) + 0.5f);
    world.run(steps / 2);
    CHECK(segment("creature0_segment0")->style().mColor[3] == doctest::Approx(0.5f * alpha).epsilon(0.02));
    CHECK(manager.fading());
    world.run(steps - steps / 2 + 1);
    CHECK(!manager.fading());
    CHECK(segment("creature0_segment0")->style().mColor[3] == doctest::Approx(alpha));
    CHECK(segment("creature0_segment0")->style().mWidthScale == doctest::Approx(width));

    // an interrupted fade is finished first
    manager.selectState("", "gone");
    world.run(10);
    manager.selectState("", "all letters");
    CHECK(segment("creature0_segment0")->style().mWidthScale == doctest::Approx(0.0f));
    world.run(steps + 1);
    CHECK(segment("creature0_segment0")->style().mWidthScale == doctest::Approx(width));
}

}
