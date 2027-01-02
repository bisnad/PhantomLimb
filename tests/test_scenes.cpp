/** \file test_scenes.cpp
*   The simulations for the stage.
*/

#include "doctest.h"
#include "dab_pl_scene.h"
#include "dab_pl_scene_strings.h"
#include "dab_pl_serialize_exception.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_mass_point.h"
#include "dab_pl_sim_neural_simulation.h"
#include "dab_pl_sim_spring_simulation.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <vector>

using namespace dab;
using namespace dab::pl;

namespace
{

using Vec3 = Vectorf<3>;

/// The simulation is empty before and after each test.
struct SceneWorld
{
    SceneWorld()
    {
        clear();
        for (int i = 0; i < 6 && !std::ifstream(folder + "/pole.json"); ++i) folder = "../" + folder; // the tests can run in different folders
    }

    ~SceneWorld() { clear(); }

    void clear()
    {
        body.removeSkeletons();
        body.removeBodySegments();
        body.removeBoundaries();
        NeuralSimulation::get().removeNeurons();
    }

    void run(int pSteps) { for (int i = 0; i < pSteps; ++i) body.update(); }

    const MassPoint& first(int pCreature) const { return *body.bodySegment(Scene::segmentName(pCreature, 0))->massPoint(0); }
    const MassPoint& last(int pCreature) const { return *body.bodySegment(Scene::segmentName(pCreature, 2))->springs().back()->massPoint2(); }

    /// Positions of the middle segment.
    std::vector<Vec3> shape(int pCreature) const
    {
        const BodySegment* segment = body.bodySegment(Scene::segmentName(pCreature, 1));
        std::vector<Vec3> result;
        for (unsigned int i = 0; i <= segment->springs().size(); ++i) result.push_back(segment->massPoint(i)->position());
        return result;
    }

    /// The largest movement of one of the points.
    float movement(int pCreature, const std::vector<Vec3>& pShape) const
    {
        const std::vector<Vec3> current = shape(pCreature);
        float result = 0.0f;
        for (size_t i = 0; i < current.size(); ++i) result = std::max(result, (current[i] - pShape[i]).norm());
        return result;
    }

    std::string folder = "bin/data/scenes";
    BodySimulation& body = BodySimulation::get();
};

} // namespace

TEST_SUITE("scenes")
{

TEST_CASE("all scenes can be built, stay stable, and share the stage")
{
    const auto scenes = Scene::all();
    REQUIRE(!scenes.empty());
    for (const auto& scene : scenes)
    {
        CAPTURE(scene->name());
        SceneWorld world;
        scene->build(world.folder);

        CHECK(world.body.skeletons().size() == 4);
        for (int i = 0; i < 10; ++i)
        {
            const Boundary* boundary = world.body.boundary(Scene::trackBoundaryName(i));
            REQUIRE(boundary != nullptr);
            CHECK(!boundary->active());
        }
        for (const char* name : { "boundary0", "boundary1", "boundary2" }) CHECK(world.body.boundary(name) != nullptr);

        world.run(200);
        bool inside = true;
        for (const MassPoint* point : SpringSimulation::get().massPoints()) inside = inside && point->position().allFinite() && point->position().norm() < 10.0f;
        CHECK(inside);
    }
}

TEST_CASE("a missing file is reported")
{
    SceneWorld world;
    CHECK_THROWS_AS(StringsScene().build("does_not_exist"), SerializeException);
}

TEST_CASE("strings are fixed at both ends and cross the stage")
{
    SceneWorld world;
    StringsScene().build(world.folder);
    const int count = 2 * StringsScene::stringCount();
    CHECK(world.body.bodySegments().size() == 3u * count);

    world.run(200);
    for (int i = 0; i < count; ++i)
    {
        CAPTURE(i);
        const float x = i < 12 ? 0.05f + 0.9f * i / 11.0f : 1.05f + 0.9f * (i - 12) / 11.0f;
        for (const MassPoint* end : { &world.first(i), &world.last(i) })
        {
            CHECK(end->mass() == 0.0f);
            CHECK(std::abs(end->position().x() - x) < 0.02f); // the pole in the file is not perfectly straight
        }
        CHECK(world.first(i).position().y() < 0.05f); // the top
        CHECK(world.last(i).position().y() > Scene::height());

        // the points are spread between the ends
        const BodySegment* middle = world.body.bodySegment(Scene::segmentName(i, 1));
        CHECK(middle->springs().back()->massPoint2()->position().y() - middle->massPoint(0)->position().y() > 0.8f);
    }
}

TEST_CASE("outlines of persons push the strings in their half aside")
{
    SceneWorld world;
    StringsScene().build(world.folder);
    world.run(200);
    // their motors bend them, but then they stay as they are
    const std::vector<Vec3> front = world.shape(5);
    const std::vector<Vec3> back = world.shape(17);
    world.run(100);
    CHECK(world.movement(5, front) < 1e-3f);

    // from the left to the right across string 5
    Boundary* person = world.body.boundary(Scene::trackBoundaryName(0));
    const float x = world.first(5).position().x();
    person->setActive(true);
    const auto place = [&](float pCenter)
    {
        person->setVertices({ Vectorf<2>(pCenter - 0.1f, 0.3f), Vectorf<2>(pCenter + 0.1f, 0.3f), Vectorf<2>(pCenter + 0.1f, 1.4f), Vectorf<2>(pCenter - 0.1f, 1.4f) });
    };
    for (int step = 0; step <= 200; ++step)
    {
        place(x - 0.12f + 0.001f * step);
        world.run(1);
    }
    CHECK(world.movement(5, front) > 0.1f);
    CHECK(world.movement(17, back) < 1e-3f); // the other half belongs to trackBoundary5
    for (const Vec3& point : world.shape(5))
    {
        // not inside of the person
        CHECK(!(std::abs(point.x() - (x + 0.08f)) < 0.09f && point.y() > 0.31f && point.y() < 1.39f));
    }

    // they come back
    person->setActive(false);
    world.run(300);
    CHECK(world.movement(5, front) < 0.01f);
}

}
