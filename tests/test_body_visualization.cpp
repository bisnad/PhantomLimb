/** \file test_body_visualization.cpp
*/

#include "doctest.h"
#include "dab_pl_sim_body_node.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_vis_body_visualization.h"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

using namespace dab::pl;
using Vec3 = Vectorf<3>;

namespace
{

/// Uses the global simulation, and leaves it empty after each test.
struct Scene
{
    Scene() { reset(); }
    ~Scene() { reset(); }

    void reset()
    {
        sim.removeBodySegments();
        BodyVisualization::destroy();
    }

    BodyVisualization& vis() { return BodyVisualization::get(); }

    /// A straight segment with springs of length 1.
    BodySegment* add(const std::string& pName, const Vec3& pRoot, const Vec3& pDirection, int pSpringCount, float pWidth = 1.0f)
    {
        BodySegment* segment = new BodySegment(pName, pRoot);
        for (int i = 0; i < pSpringCount; ++i) segment->extend(i == 0 ? pDirection : Vec3(1, 0, 0), pWidth);
        segment->setWidth(-1, pWidth);
        return segment;
    }

    BodySimulation& sim = BodySimulation::get();
};

void checkClose(const Vec3& pA, const Vec3& pB, float pTolerance = 1.0e-5f)
{
    INFO("(" << pA.transpose() << ") and (" << pB.transpose() << ")");
    CHECK((pA - pB).norm() < pTolerance);
}

/// Distance between the vertices of a row and the center of the body.
float radius(const VisualBodySegment& pSegment, int pRow)
{
    const GridMesh& mesh = pSegment.mesh();
    return (mesh.positions()[mesh.vertexIndex(pRow, 0)] - pSegment.positions()[pRow]).norm();
}

} // namespace

TEST_SUITE("VisualBodySegment")
{
    TEST_CASE("a tube around the mass points")
    {
        Scene scene;
        scene.vis().setCrossSection(CrossSection::circle(4, 0.1f));
        BodySegment* segment = scene.add("a", Vec3(1, 2, 3), Vec3(0, 1, 0), 2, 3.0f);
        scene.vis().update();

        const VisualBodySegment& visual = *scene.vis().visualBodySegment("a");
        const GridMesh& mesh = visual.mesh();
        REQUIRE(mesh.rowCount() == 17);
        REQUIRE(mesh.columnCount() == 4);

        for (int p = 0; p < 3; ++p) checkClose(visual.positions()[p * 8], segment->massPoint(p)->position());

        for (int r = 0; r < mesh.rowCount(); ++r)
        {
            for (int c = 0; c < 4; ++c)
            {
                const Vec3 offset = mesh.positions()[mesh.vertexIndex(r, c)] - visual.positions()[r];
                CHECK(offset.norm() == doctest::Approx(0.3f));
                CHECK(offset.y() == doctest::Approx(0.0f));
                checkClose(mesh.normals()[mesh.vertexIndex(r, c)], offset.normalized());
            }
        }
    }

    TEST_CASE("the tube reaches the last mass point")
    {
        // in the original, the last part of the tube was missing
        Scene scene;
        scene.add("a", Vec3(0, 0, 0), Vec3(0, 1, 0), 3);
        scene.vis().update();

        const GridMesh& mesh = scene.vis().visualBodySegment("a")->mesh();
        for (int c = 0; c < mesh.columnCount(); ++c) CHECK(mesh.positions()[mesh.vertexIndex(mesh.rowCount() - 1, c)].y() == doctest::Approx(3.0f));
    }

    TEST_CASE("the tube is valid in all directions")
    {
        Scene scene;
        scene.vis().setCrossSection(CrossSection::circle(5, 0.1f));
        int index = 0;
        for (const Vec3& direction : { Vec3(0, 0, 1), Vec3(0, 0, -1), Vec3(1, 0, 0), Vec3(-1, 0, 0), Vec3(0, -1, 0) })
        {
            scene.add("segment" + std::to_string(index++), Vec3(0, 0, 0), direction, 1);
        }
        scene.vis().update();

        for (const auto& visual : scene.vis().visualBodySegments())
        {
            const Vec3 axis = (visual->positions().back() - visual->positions().front()).normalized();
            const GridMesh& mesh = visual->mesh();
            for (int c = 0; c < 5; ++c)
            {
                const Vec3 offset = mesh.positions()[mesh.vertexIndex(0, c)] - visual->positions()[0];
                CHECK(offset.norm() == doctest::Approx(0.1f));
                CHECK(offset.dot(axis) == doctest::Approx(0.0f));
            }
        }
    }

    TEST_CASE("the width changes linearly between the mass points")
    {
        Scene scene;
        scene.vis().setCrossSection(CrossSection::circle(4, 1.0f));
        scene.add("a", Vec3(0, 0, 0), Vec3(1, 0, 0), 2)->setWidthProfile({ 1.0f, 3.0f, 2.0f });
        scene.vis().defaultSegmentStyle().mWidthScale = 2.0f;
        scene.vis().update();

        const VisualBodySegment& visual = *scene.vis().visualBodySegment("a");
        CHECK(radius(visual, 0) == doctest::Approx(2.0f));
        CHECK(radius(visual, 4) == doctest::Approx(4.0f));
        CHECK(radius(visual, 8) == doctest::Approx(6.0f));
        CHECK(radius(visual, 16) == doctest::Approx(4.0f));
    }

    TEST_CASE("original behaviour: attached segments start with the width of the other segment")
    {
        Scene scene;
        scene.vis().setCrossSection(CrossSection::circle(4, 1.0f));
        BodySegment* body = scene.add("body", Vec3(0, 0, 0), Vec3(1, 0, 0), 2);
        body->setWidthProfile({ 1.0f, 5.0f, 2.0f });
        BodySegment* arm = scene.add("arm", Vec3(1, 0, 0), Vec3(0, 1, 0), 1, 0.5f);
        body->attach(arm, 1);
        scene.vis().update();

        const VisualBodySegment& visual = *scene.vis().visualBodySegment("arm");
        CHECK(radius(visual, 0) == doctest::Approx(5.0f));
        CHECK(radius(visual, 8) == doctest::Approx(0.5f));
        CHECK(arm->widthProfile()[0] == 0.5f); // the simulation is not changed
    }

    TEST_CASE("points at the same position don't cause invalid numbers")
    {
        Scene scene;
        BodySegment* segment = scene.add("a", Vec3(0, 0, 0), Vec3(1, 0, 0), 3);
        segment->massPoint(1)->setPosition(Vec3(0, 0, 0));
        segment->massPoint(3)->setPosition(segment->massPoint(2)->position());
        scene.vis().update();

        const GridMesh& mesh = scene.vis().visualBodySegment("a")->mesh();
        REQUIRE(!mesh.empty());
        for (const Vec3& position : mesh.positions()) CHECK(position.allFinite());
        for (const Vec3& normal : mesh.normals()) CHECK(normal.norm() == doctest::Approx(1.0f));

        // the end of the tube keeps the direction of the part before
        for (int c = 0; c < mesh.columnCount(); ++c) CHECK(std::abs(mesh.normals()[mesh.vertexIndex(20, c)].x()) < 1.0e-5f);
    }

    TEST_CASE("the tube shows the twist between angled springs")
    {
        Scene scene;
        const Vec3 directions[] = { Vec3(1, 0, 0), Vec3(0, 0, 1), Vec3(-1, 2, 2).normalized() };
        for (const Vec3& direction : directions)
        {
            scene.reset();
            BodySegment* segment = new BodySegment("a", Vec3(0, 0, 0));
            segment->setSpringType(SpringType::Angled);
            segment->extend(direction);
            segment->extend(Vec3(1, 0, 0));
            segment->extend(Vec3(1, 0, 0));
            segment->setWidth(-1, 1.0f);
            scene.vis().update();
            const VisualBodySegment& visual = *scene.vis().visualBodySegment("a");
            const auto side = [&](int pRow) { return Vec3(visual.mesh().normals()[visual.mesh().vertexIndex(pRow, 0)]); };
            const auto roll = [&](int pRow) { return std::atan2(side(0).cross(side(pRow)).dot(direction), side(0).dot(side(pRow))); };
            for (int r = 0; r < 25; ++r) CHECK(roll(r) == doctest::Approx(0.0f).epsilon(1e-3));

            // the middle spring is at rest at this twist, and the last one follows it
            AngleSpring* spring = dynamic_cast<AngleSpring*>(segment->spring(1));
            spring->setRestTwist(1.0f);
            spring->resetTwist();
            dynamic_cast<AngleSpring*>(segment->spring(2))->resetTwist();
            scene.vis().update();
            for (int r = 0; r < 25; ++r)
            {
                const float expected = std::max(0.0f, std::min((r - 4) / 8.0f, 1.0f)); // from the middle of a spring to the next middle
                CHECK(std::abs(roll(r) - expected) < 1e-3f);
                CHECK(std::abs(side(r).dot(direction)) < 1e-4f);
            }
        }
    }

    TEST_CASE("an attached segment shows its twist at the root")
    {
        Scene scene;
        BodySegment* body = scene.add("body", Vec3(0, 0, 0), Vec3(1, 0, 0), 2);
        body->setSpringType(-1, SpringType::Angled);
        BodySegment::configureSpringType(SpringType::Angled);
        BodySegment* arm = new BodySegment("arm", body, 1, Vec3(0, 1, 0), 1.0f, 1.0f);
        BodySegment::configureSpringType(SpringType::Directed);
        AngleSpring* spring = dynamic_cast<AngleSpring*>(arm->spring(0));
        spring->setRestTwist(0.8f);
        spring->resetTwist();
        scene.vis().update();

        const GridMesh& mesh = scene.vis().visualBodySegment("arm")->mesh();
        const Vec3 root = mesh.normals()[mesh.vertexIndex(0, 0)];
        const Vec3 tip = mesh.normals()[mesh.vertexIndex(8, 0)];
        CHECK(std::atan2(root.cross(tip).y(), root.dot(tip)) == doctest::Approx(0.4f).epsilon(1e-3)); // the other half belongs to the body
    }

    TEST_CASE("only segments that can twist have stripes")
    {
        Scene scene;
        scene.add("directed", Vec3(0, 0, 0), Vec3(1, 0, 0), 2);
        BodySegment* angled = scene.add("angled", Vec3(0, 1, 0), Vec3(1, 0, 0), 2);
        angled->setSpringType(-1, SpringType::Angled);
        scene.vis().update();

        const VisualBodySegment& visual = *scene.vis().visualBodySegment("angled");
        const VisualBodySegment& other = *scene.vis().visualBodySegment("directed");
        CHECK(other.stripeDistances().empty());
        REQUIRE(visual.stripeDistances().size() == visual.mesh().positions().size());
        const std::vector<float> expected = { 0.0f, 0.66667f, 0.66667f, 0.0f, 0.66667f, 0.66667f };
        for (int c = 0; c < 6; ++c) CHECK(visual.stripeDistances()[6 + c] == doctest::Approx(expected[c]));

        // in front and at the back of a flat body without twist
        CHECK(std::abs(visual.mesh().normals()[0].z()) == doctest::Approx(1.0f));
        // and apart from that, it looks the same
        for (size_t v = 0; v < visual.mesh().positions().size(); ++v) checkClose(visual.mesh().positions()[v], other.mesh().positions()[v] + Vec3(0, 1, 0));

        angled->setSpringType(-1, SpringType::Directed);
        scene.vis().update();
        CHECK(visual.stripeDistances().empty());
    }

    TEST_CASE("the mesh follows a segment that grows, shrinks and moves")
    {
        Scene scene;
        BodySegment* segment = new BodySegment("a", Vec3(0, 0, 0));
        scene.vis().update();
        const VisualBodySegment* visual = scene.vis().visualBodySegment("a");
        REQUIRE(visual != nullptr);
        CHECK(visual->mesh().empty()); // no springs yet

        segment->extend(Vec3(1, 0, 0));
        segment->extend(Vec3(1, 0, 0));
        scene.vis().update();
        CHECK(visual->mesh().rowCount() == 17);

        segment->shorten();
        scene.vis().update();
        CHECK(visual->mesh().rowCount() == 9);

        segment->massPoint(1)->setPosition(Vec3(0, 5, 0));
        scene.vis().update();
        checkClose(visual->positions().back(), Vec3(0, 5, 0));
        CHECK(scene.vis().visualBodySegment("a") == visual);
    }

    TEST_CASE("the cross section can change")
    {
        // in the original, this was only possible before segments were created
        Scene scene;
        scene.add("a", Vec3(0, 0, 0), Vec3(1, 0, 0), 1);
        scene.vis().update();
        scene.vis().setCrossSection(CrossSection::circle(10, 1.0f));
        scene.vis().update();

        const GridMesh& mesh = scene.vis().visualBodySegment("a")->mesh();
        CHECK(mesh.columnCount() == 10);
        CHECK(mesh.triangles().mCount == 8 * 10 * 6);
    }
}

TEST_SUITE("VisualBodyWing")
{
    TEST_CASE("a surface between two segments")
    {
        Scene scene;
        BodySegment* a = scene.add("a", Vec3(0, 0, 0), Vec3(1, 0, 0), 2);
        BodySegment* b = scene.add("b", Vec3(0, 4, 0), Vec3(1, 0, 0), 2);
        const VisualBodyWing* wing = scene.vis().addWing({ a, b });
        scene.vis().update();

        const GridMesh& mesh = wing->mesh();
        REQUIRE(mesh.rowCount() == 9);
        REQUIRE(mesh.columnCount() == 17);
        for (int c = 0; c < 17; ++c)
        {
            checkClose(mesh.positions()[mesh.vertexIndex(0, c)], scene.vis().visualBodySegment("a")->positions()[c]);
            checkClose(mesh.positions()[mesh.vertexIndex(8, c)], scene.vis().visualBodySegment("b")->positions()[c]);
            CHECK(mesh.positions()[mesh.vertexIndex(4, c)].y() == doctest::Approx(2.0f));
        }

        // not connected to a tube
        CHECK(wing->surface().mCount == 8 * 16 * 6);
        CHECK(wing->longLines().mCount == 9 * 16 * 2);
        CHECK(wing->crossLines().mCount == 8 * 17 * 2);
    }

    TEST_CASE("the surface is smooth at the inner segments")
    {
        Scene scene;
        BodySegment* a = scene.add("a", Vec3(0, 0, 0), Vec3(0, 0, 1), 1);
        BodySegment* b = scene.add("b", Vec3(1, 1, 0), Vec3(0, 0, 1), 1);
        BodySegment* c = scene.add("c", Vec3(2, 0, 0), Vec3(0, 0, 1), 1);
        const VisualBodyWing* wing = scene.vis().addWing({ a, b, c });
        scene.vis().update();

        const GridMesh& mesh = wing->mesh();
        REQUIRE(mesh.rowCount() == 17);
        checkClose(mesh.positions()[mesh.vertexIndex(8, 0)], Vec3(1, 1, 0));
        // without corner, the surface is almost horizontal next to the segment
        CHECK(mesh.positions()[mesh.vertexIndex(7, 0)].y() > 0.94f);
    }

    TEST_CASE("the tip of a shorter segment is connected to the rest of the longer one")
    {
        // in the original, this only worked if the first segment was the shorter one
        Scene scene;
        BodySegment* a = scene.add("a", Vec3(0, 0, 0), Vec3(1, 0, 0), 3);
        BodySegment* b = scene.add("b", Vec3(0, 4, 0), Vec3(1, 0, 0), 1);
        const VisualBodyWing* wing1 = scene.vis().addWing({ a, b });
        const VisualBodyWing* wing2 = scene.vis().addWing({ b, a });
        scene.vis().update();

        for (int c = 8; c < 25; ++c)
        {
            checkClose(wing1->mesh().positions()[wing1->mesh().vertexIndex(8, c)], Vec3(1, 4, 0));
            checkClose(wing2->mesh().positions()[wing2->mesh().vertexIndex(0, c)], Vec3(1, 4, 0));
        }
    }

    TEST_CASE("nothing is drawn if a segment has no springs")
    {
        Scene scene;
        BodySegment* a = scene.add("a", Vec3(0, 0, 0), Vec3(1, 0, 0), 1);
        BodySegment* b = scene.add("b", Vec3(0, 1, 0), Vec3(1, 0, 0), 0);
        const VisualBodyWing* wing = scene.vis().addWing({ a, b });
        scene.vis().update();
        CHECK(wing->mesh().empty());

        b->extend(Vec3(1, 0, 0));
        scene.vis().update();
        CHECK(!wing->mesh().empty());
    }
}

TEST_SUITE("BodyVisualization")
{
    TEST_CASE("there is one visual segment for each body segment")
    {
        Scene scene;
        BodySegment* a = scene.add("a", Vec3(0, 0, 0), Vec3(1, 0, 0), 1);
        scene.add("b", Vec3(0, 1, 0), Vec3(1, 0, 0), 1);
        scene.vis().update();
        REQUIRE(scene.vis().visualBodySegments().size() == 2);
        scene.vis().visualBodySegment("b")->style().mWidthScale = 7.0f;

        delete a;
        scene.add("c", Vec3(0, 2, 0), Vec3(1, 0, 0), 1);
        scene.vis().update();

        REQUIRE(scene.vis().visualBodySegments().size() == 2);
        CHECK(scene.vis().visualBodySegments()[0]->name() == "b");
        CHECK(scene.vis().visualBodySegments()[1]->name() == "c");
        CHECK(scene.vis().visualBodySegment("a") == nullptr);
        CHECK(scene.vis().visualBodySegment("b")->style().mWidthScale == 7.0f); // keeps its look
        CHECK(scene.vis().visualBodySegment("c")->style().mWidthScale == 1.0f);
    }

    TEST_CASE("a new segment never gets the look of a deleted one")
    {
        // new segments can have the same address in memory
        Scene scene;
        for (int i = 0; i < 20; ++i)
        {
            BodySegment* segment = scene.add("a", Vec3(0, 0, 0), Vec3(1, 0, 0), 1);
            scene.vis().update();
            VisualBodySegment* visual = scene.vis().visualBodySegment("a");
            CHECK(visual->style().mWidthScale == 1.0f);
            visual->style().mWidthScale = 2.0f;
            delete segment;
        }
    }

    TEST_CASE("visual objects can be used after their segment was deleted, until the next update")
    {
        Scene scene;
        BodySegment* a = scene.add("a", Vec3(0, 0, 0), Vec3(1, 0, 0), 1);
        scene.vis().update();
        delete a;
        CHECK(scene.vis().visualBodySegment("a") != nullptr);
        CHECK(scene.vis().visualBodySegments("a").size() == 1);
        scene.vis().update();
        CHECK(scene.vis().visualBodySegments().empty());
    }

    TEST_CASE("the default style is only used for new objects")
    {
        Scene scene;
        BodySegment* a = scene.add("a", Vec3(0, 0, 0), Vec3(1, 0, 0), 1);
        scene.vis().update();
        scene.vis().defaultSegmentStyle().mTextureColorScale = 0.5f;
        scene.vis().defaultWingStyle().mTextureColorScale = 0.25f;
        BodySegment* b = scene.add("b", Vec3(0, 1, 0), Vec3(1, 0, 0), 1);
        const VisualBodyWing* wing = scene.vis().addWing({ a, b });
        scene.vis().update();

        CHECK(scene.vis().visualBodySegment("a")->style().mTextureColorScale == 1.0f);
        CHECK(scene.vis().visualBodySegment("b")->style().mTextureColorScale == 0.5f);
        CHECK(wing->style().mTextureColorScale == 0.25f);
    }

    TEST_CASE("find segments and wings")
    {
        Scene scene;
        BodySegment* a = scene.add("arm1", Vec3(0, 0, 0), Vec3(1, 0, 0), 1);
        BodySegment* b = scene.add("arm2", Vec3(0, 1, 0), Vec3(1, 0, 0), 1);
        BodySegment* c = scene.add("leg1", Vec3(0, 2, 0), Vec3(1, 0, 0), 1);
        VisualBodyWing* ab = scene.vis().addWing({ a, b });
        VisualBodyWing* bc = scene.vis().addWing({ b, c });
        scene.vis().update();

        CHECK(scene.vis().visualBodySegments("arm").size() == 2);
        CHECK(scene.vis().visualBodySegments("1$").size() == 2);
        CHECK(scene.vis().visualBodySegments("(").empty());

        CHECK(scene.vis().visualBodyWing({ "arm1", "arm2" }) == ab);
        CHECK(scene.vis().visualBodyWing({ "arm2", "arm1" }) == nullptr);
        CHECK(scene.vis().visualBodyWings("arm") == std::vector<VisualBodyWing*>{ ab, bc });
        CHECK(scene.vis().visualBodyWings("leg") == std::vector<VisualBodyWing*>{ bc });
        CHECK(scene.vis().visualBodyWings("(").empty());
    }

    TEST_CASE("add and remove wings")
    {
        Scene scene;
        BodySegment* a = scene.add("a", Vec3(0, 0, 0), Vec3(1, 0, 0), 1);
        BodySegment* b = scene.add("b", Vec3(0, 1, 0), Vec3(1, 0, 0), 1);

        CHECK(scene.vis().addWing({}) == nullptr);
        CHECK(scene.vis().addWing({ a }) == nullptr);
        VisualBodyWing* wing = scene.vis().addWing({ a, b });
        CHECK(scene.vis().addWing({ a, b }) == wing);
        CHECK(scene.vis().addWing({ b, a }) != wing);
        CHECK(scene.vis().visualBodyWings().size() == 2);

        scene.vis().removeWing({ a, b });
        scene.vis().removeWing({ a, b });
        REQUIRE(scene.vis().visualBodyWings().size() == 1);
        CHECK(scene.vis().visualBodyWings()[0]->segmentNames() == std::vector<std::string>{ "b", "a" });
    }

    TEST_CASE("wings lose deleted segments")
    {
        Scene scene;
        BodySegment* a = scene.add("a", Vec3(0, 0, 0), Vec3(1, 0, 0), 1);
        BodySegment* b = scene.add("b", Vec3(0, 1, 0), Vec3(1, 0, 0), 1);
        BodySegment* c = scene.add("c", Vec3(0, 2, 0), Vec3(1, 0, 0), 1);
        const VisualBodyWing* wing = scene.vis().addWing({ a, b, c });
        scene.vis().update();
        CHECK(wing->mesh().rowCount() == 17);

        delete b;
        scene.vis().update();
        REQUIRE(scene.vis().visualBodyWings().size() == 1);
        CHECK(wing->segmentNames() == std::vector<std::string>{ "a", "c" });
        CHECK(wing->mesh().rowCount() == 9);

        delete c;
        scene.vis().update();
        CHECK(scene.vis().visualBodyWings().empty());
    }
}

TEST_SUITE("VisualBoundary")
{

TEST_CASE("follows the boundaries of the simulation")
{
    BodySimulation& simulation = BodySimulation::get();
    BodyVisualization& visualization = BodyVisualization::get();
    Boundary room("room", { Vectorf<2>(0, 0), Vectorf<2>(2, 0), Vectorf<2>(2, 1), Vectorf<2>(0, 1) });
    room.setDepth(-1, 1);
    Boundary* boundary = simulation.addBoundary(room);
    visualization.update();

    VisualBoundary* visual = visualization.visualBoundary("room");
    REQUIRE(visual != nullptr);
    CHECK(visualization.visualBoundary("unknown") == nullptr);
    CHECK(visual->collisionLines().size() == 24); // the edges of a box
    CHECK(visual->repulsionLines().empty());
    CHECK(visual->regionOutline().size() == 4);
    CHECK(visual->regionOutline()[2] == Vectorf<3>(2, 1, -1));

    // each corner belongs to three edges
    for (const Vectorf<3>& corner : visual->collisionLines())
    {
        CHECK(std::count(visual->collisionLines().begin(), visual->collisionLines().end(), corner) == 3);
        CHECK(std::abs(corner.z()) == 1.0f);
    }

    visual->setRegionVisible(true);
    boundary->setRepulsionActive(true);
    boundary->setRepulsionDistance(0.25f);
    boundary->setRepulsionAmount(0.1f);
    visualization.update();
    CHECK(visualization.visualBoundary("room") == visual);
    CHECK(visual->regionVisible());
    CHECK(visual->repulsionLines().size() == 24);
    for (const Vectorf<3>& corner : visual->repulsionLines()) CHECK(std::abs(corner.z()) == doctest::Approx(0.75f));

    boundary->setOuterBoundary(false);
    visualization.update();
    for (const Vectorf<3>& corner : visual->repulsionLines()) CHECK(std::abs(corner.z()) == 1.0f);

    boundary->setActive(false);
    visualization.update();
    CHECK(visual->collisionLines().empty());
    CHECK(visual->repulsionLines().empty());
    CHECK(visual->regionOutline().empty());

    simulation.removeBoundaries();
    visualization.update();
    CHECK(visualization.visualBoundaries().empty());
}

TEST_CASE("textures can be shown and hidden, and new boundaries have the default color of regions")
{
    Scene scene;
    BodyVisualization& visualization = BodyVisualization::get();
    BodySimulation& simulation = BodySimulation::get();
    const VisualStyle segmentStyle = visualization.defaultSegmentStyle();
    const VisualStyle wingStyle = visualization.defaultWingStyle();

    new BodySegment("before", Vectorf<3>(0, 0, 0), Vectorf<3>(1, 0, 0), 1.0f, 1.0f);
    visualization.update();
    visualization.setTextureVisible(false);
    new BodySegment("after", Vectorf<3>(0, 1, 0), Vectorf<3>(1, 0, 0), 1.0f, 1.0f);
    visualization.update();
    CHECK(!visualization.textureVisible());
    for (const auto& segment : visualization.visualBodySegments()) CHECK(segment->style().mTextureColorScale == 0.0f);
    visualization.setTextureVisible(true);
    CHECK(visualization.textureVisible());
    for (const auto& segment : visualization.visualBodySegments()) CHECK(segment->style().mTextureColorScale == 1.0f);
    CHECK(visualization.defaultWingStyle().mTextureColorScale == 1.0f);

    const std::array<float, 4> black{ { 0.0f, 0.0f, 0.0f, 1.0f } };
    const std::array<float, 4> red{ { 1.0f, 0.0f, 0.0f, 0.5f } };
    const std::vector<Vectorf<2>> square{ { 0.0f, 0.0f }, { 1.0f, 0.0f }, { 1.0f, 1.0f }, { 0.0f, 1.0f } };
    simulation.addBoundary(Boundary("first", square));
    visualization.update();
    visualization.setDefaultRegionColor(red);
    simulation.addBoundary(Boundary("second", square));
    visualization.update();
    CHECK(visualization.visualBoundary("first")->regionColor() == black);
    CHECK(visualization.visualBoundary("second")->regionColor() == red);

    simulation.removeBoundaries();
    visualization.setDefaultRegionColor(black);
    visualization.defaultSegmentStyle() = segmentStyle;
    visualization.defaultWingStyle() = wingStyle;
}

} // TEST_SUITE
