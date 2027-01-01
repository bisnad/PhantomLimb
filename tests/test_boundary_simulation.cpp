/** \file test_boundary_simulation.cpp
*   Boundaries and point attractions in the BodySimulation.
*/

#include "doctest.h"
#include "spring_test_tools.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_leapfrog_solver.h"
#include "dab_pl_sim_runge_kutta_solver.h"

#include <cmath>
#include <vector>

using namespace dab::pl;
using spring_test::Vec3;

namespace
{

typedef Vectorf<2> Vec2;

std::vector<Vec2> rectangle(float pMinX, float pMinY, float pMaxX, float pMaxY)
{
    return { Vec2(pMinX, pMinY), Vec2(pMaxX, pMinY), Vec2(pMaxX, pMaxY), Vec2(pMinX, pMaxY) };
}

/// A trunk along x with five mass points, and a branch along y at its third mass point.
struct World
{
    World()
    : body(BodySimulation::get())
    , springs(SpringSimulation::get())
    {
        springs.setSpace(SimulationSpace::Spatial);
        springs.setGravity(Vec3::Zero());
        springs.setDamping(0.1f);
        springs.setViscosityScale(0.0f);
        springs.setPropulsionScale(0.0f);
        body.setSolver(LeapFrogSolver::get());
        body.setSpringSimStepSize(0.05f);

        trunk = new BodySegment("trunk", Vec3(0.1f, 0.5f, 0.5f));
        for (int i = 0; i < 4; ++i) trunk->extend(Vec3(0.05f, 0, 0));
        branch = new BodySegment("branch", trunk, 2, Vec3(0, 0.05f, 0), 0.0f, 0.0f);
        branch->extend(Vec3(0.05f, 0, 0));
    }

    ~World()
    {
        body.removeBodySegments();
        body.removeBoundaries();
        body.setSolver(LeapFrogSolver::get());
        springs.setGravity(Vec3::Zero());
        springs.setSpace(SimulationSpace::Spatial);
        CHECK(body.pointAttractions().empty());
        CHECK(springs.massPoints().empty());
    }

    void run(int pStepCount) { for (int i = 0; i < pStepCount; ++i) body.updateSprings(); }

    std::vector<Vec3> positions() const
    {
        std::vector<Vec3> result;
        for (const MassPoint* point : springs.massPoints()) result.push_back(point->position());
        return result;
    }

    BodySimulation& body;
    SpringSimulation& springs;
    BodySegment* trunk;
    BodySegment* branch;
};

} // namespace

TEST_SUITE("Boundaries in the simulation")
{

TEST_CASE("boundaries are copied, found and removed")
{
    World world;
    BodySimulation& body = world.body;
    Boundary* room = body.addBoundary(Boundary("room", rectangle(0, 0, 1, 1)));
    body.addBoundary(Boundary("obstacle", rectangle(0, 0, 1, 1)));

    CHECK(body.boundaries().size() == 2);
    CHECK(body.boundary("room") == room);
    CHECK(body.boundary("unknown") == nullptr);
    CHECK(body.boundaries("^o").size() == 1);

    body.addBoundaryAssignment("room");
    body.removeBoundary("unknown");
    body.removeBoundary("room");
    CHECK(body.boundaries().size() == 1);
    CHECK(body.segmentBoundaries("trunk").empty());

    body.removeBoundaries();
    CHECK(body.boundaries().empty());
}

TEST_CASE("adding a boundary with an existing name changes it")
{
    World world;
    Boundary* room = world.body.addBoundary(Boundary("room", rectangle(0, 0, 1, 1)));
    world.body.addBoundaryAssignment("trunk", "room");

    CHECK(world.body.addBoundary(Boundary("room", rectangle(0, 0, 2, 2))) == room);
    CHECK(world.body.boundaries().size() == 1);
    CHECK(room->collisionContour().max() == Vec2(2, 2));
    CHECK(world.body.segmentBoundaries("trunk") == std::vector<Boundary*>{ room });
}

TEST_CASE("assignments")
{
    World world;
    BodySimulation& body = world.body;
    Boundary* a = body.addBoundary(Boundary("a", rectangle(0, 0, 1, 1)));
    Boundary* b = body.addBoundary(Boundary("b", rectangle(0, 0, 1, 1)));
    typedef std::vector<Boundary*> List;

    body.addBoundaryAssignment("trunk", "a");
    body.addBoundaryAssignment("trunk", "a");
    body.addBoundaryAssignment("b");
    body.addBoundaryAssignment("unknown", "a");
    body.addBoundaryAssignment("unknown");
    CHECK(body.segmentBoundaries("trunk") == List{ a, b });
    CHECK(body.segmentBoundaries("branch") == List{ b });
    CHECK(body.segmentBoundaries("unknown").empty());

    SUBCASE("single")
    {
        body.removeBoundaryAssignment("trunk", "b");
        body.removeBoundaryAssignment("trunk", "unknown");
        CHECK(body.segmentBoundaries("trunk") == List{ a });
        CHECK(body.segmentBoundaries("branch") == List{ b });
    }
    SUBCASE("a boundary from all segments")
    {
        body.removeBoundaryAssignment("b");
        body.removeBoundaryAssignment("unknown");
        CHECK(body.segmentBoundaries("trunk") == List{ a });
        CHECK(body.segmentBoundaries("branch").empty());
    }
    SUBCASE("all")
    {
        body.removeBoundaryAssignments();
        CHECK(body.segmentBoundaries("trunk").empty());
    }
    SUBCASE("deleted segment")
    {
        // new segments often get the address of a deleted one, but must not get its boundaries
        for (int i = 0; i < 100; ++i)
        {
            delete world.branch;
            world.branch = new BodySegment("branch", world.trunk, 2, Vec3(0, 0.05f, 0), 0.0f, 0.0f);
            REQUIRE(body.segmentBoundaries("branch").empty());
            body.addBoundaryAssignment("branch", "b");
        }
        CHECK(body.segmentBoundaries("trunk") == List{ a, b });
    }
}

TEST_CASE("original behaviour: collisions stop a falling creature, but not its velocity, with each solver")
{
    World world;
    world.springs.setGravity(Vec3(0.01f, -0.05f, 0.02f));
    world.body.addBoundary(Boundary("room", rectangle(0, 0, 1, 1)));

    SUBCASE("leapfrog") {}
    SUBCASE("Runge-Kutta") { world.body.setSolver(RungeKuttaSolver::get()); }

    SUBCASE("assigned") { world.body.addBoundaryAssignment("room"); }
    SUBCASE("not assigned") {}

    const bool assigned = !world.body.segmentBoundaries("trunk").empty();
    world.run(500);

    for (const Vec3& position : world.positions())
    {
        // Positions are corrected once per step, so at the end of a step, points are outside by the distance
        // they move in one time step, 0.05 * gravity / damping = 0.025, and a bit more because of the springs.
        // This depends on the random numbers that separate points at the same position. Without a collision,
        // the points are several units away.
        CHECK((position.y() > -0.05f) == assigned);
        CHECK((position.z() < 1.05f) == assigned);
    }
}

TEST_CASE("only assigned segments collide")
{
    World world;
    world.body.addBoundary(Boundary("room", rectangle(0, 0.6f, 1, 1)));
    world.body.addBoundaryAssignment("branch", "room");
    world.body.updateSprings();

    // the point that is shared with the trunk also belongs to the branch
    CHECK(world.trunk->massPoint(2)->position().y() > 0.58f);
    CHECK(world.branch->massPoint(1)->position().y() > 0.58f);
    CHECK(world.trunk->massPoint(0)->position().y() < 0.55f);
    CHECK(world.trunk->massPoint(4)->position().y() < 0.55f);
}

TEST_CASE("springs are up to date after a collision")
{
    World world;
    world.body.addBoundary(Boundary("room", rectangle(0, 0, 0.25f, 1)));
    world.body.addBoundaryAssignment("room");
    world.body.updateSprings();

    for (const BodySegment* segment : world.body.bodySegments())
    {
        for (const DirSpring* spring : segment->springs())
        {
            CHECK(spring->length() == doctest::Approx((spring->massPoint2()->position() - spring->massPoint1()->position()).norm()));
        }
    }
}

TEST_CASE("switched off boundaries and boundaries without an area change nothing")
{
    std::vector<Vec3> expected;
    {
        World world;
        world.run(50);
        expected = world.positions();
    }

    World world;
    Boundary off("off", rectangle(5, 5, 6, 6));
    off.setRepulsionActive(true);
    off.setRepulsionDistance(0.1f);
    off.setRepulsionAmount(1.0f);
    off.setWrapActive(true);
    Boundary untracked("untracked", std::vector<Vec2>(4, Vec2(0, 0)));
    untracked.setRepulsionActive(true);
    untracked.setRepulsionDistance(0.1f);
    untracked.setRepulsionAmount(1.0f);
    off.setActive(false);
    world.body.addBoundary(off);
    world.body.addBoundary(untracked);
    world.body.addBoundaryAssignment("off");
    world.body.addBoundaryAssignment("untracked");
    world.run(50);
    CHECK(world.positions() == expected);
}

TEST_CASE("repulsion pushes creatures away from the wall before they touch it")
{
    World world;
    Boundary room("room", rectangle(0.05f, 0, 2, 1));
    room.setCollisionActive(false);
    room.setRepulsionActive(true);
    room.setRepulsionDistance(0.2f);
    room.setRepulsionAmount(0.1f);
    world.body.addBoundary(room);
    world.body.addBoundaryAssignment("room");
    world.run(500);

    for (const Vec3& position : world.positions()) CHECK(position.x() > 0.22f);
}

TEST_CASE("original behaviour: a point is repelled only once, by the boundary that was assigned last")
{
    World world;
    world.trunk->fixRoot(true);
    Boundary left("left", rectangle(-1, -5, 0.25f, 5));
    left.setOuterBoundary(false);
    left.setCollisionActive(false);
    left.setRepulsionActive(true);
    left.setRepulsionDistance(0.1f);
    left.setRepulsionAmount(0.1f);
    Boundary below("below", rectangle(-5, -5, 5, 0.6f));
    below.setOuterBoundary(false);
    below.setCollisionActive(false);
    below.setRepulsionActive(true);
    below.setRepulsionDistance(0.1f);
    below.setRepulsionAmount(0.1f);
    world.body.addBoundary(left);
    world.body.addBoundary(below);
    world.body.addBoundaryAssignment("trunk", "left");
    world.body.addBoundaryAssignment("trunk", "below");
    world.body.addBoundaryAssignment("branch", "below"); // shares a point with the trunk

    world.body.updateSprings();

    // without solver step in between, all points got the same force upwards, and no force to the side
    const float velocity = world.trunk->massPoint(4)->velocity().y() * world.trunk->massPoint(4)->mass();
    CHECK(velocity > 0.0f);
    CHECK(world.trunk->massPoint(4)->velocity().x() == doctest::Approx(0.0f));
    CHECK(world.trunk->massPoint(2)->velocity().y() * world.trunk->massPoint(2)->mass() == doctest::Approx(velocity).epsilon(0.02));
}

TEST_CASE("whole creatures are wrapped")
{
    World world;
    Boundary room("room", rectangle(0.2f, 0, 1.2f, 1));
    room.setCollisionActive(false);
    room.setWrapActive(true);
    world.body.addBoundary(room);

    const std::vector<Vec3> before = world.positions();

    SUBCASE("with the root")
    {
        world.body.addBoundaryAssignment("room");
        world.body.updateSprings();
        const std::vector<Vec3> after = world.positions();
        for (size_t pI = 0; pI < before.size(); ++pI) CHECK((after[pI] - before[pI] - Vec3(1, 0, 0)).norm() < 0.001f);

        // the root is inside now, although the end is outside
        world.body.updateSprings();
        CHECK(world.trunk->massPoint(0)->position().x() == doctest::Approx(1.1f).epsilon(0.001));
    }
    SUBCASE("original behaviour: not if only another segment is assigned")
    {
        world.body.boundary("room")->setVertices(rectangle(0, 0, 0.15f, 1)); // the branch is outside
        world.body.addBoundaryAssignment("branch", "room");
        world.body.updateSprings();
        for (size_t pI = 0; pI < before.size(); ++pI) CHECK((world.positions()[pI] - before[pI]).norm() < 0.001f);
    }
}

TEST_CASE("in planar mode, boundaries don't change z, and the depth doesn't matter")
{
    World world;
    world.springs.setSpace(SimulationSpace::Planar);
    Boundary obstacle("obstacle", rectangle(-1, -1, 0.05f, 2));
    obstacle.setOuterBoundary(false);
    obstacle.setRepulsionActive(true);
    obstacle.setRepulsionDistance(0.1f);
    obstacle.setRepulsionAmount(0.1f);
    Boundary room("room", rectangle(-1, -1, 3, 3));
    room.setDepth(0.5f, 1.0f);
    room.setRepulsionActive(true);
    room.setRepulsionDistance(0.1f);
    room.setRepulsionAmount(0.1f);
    world.body.addBoundary(obstacle);
    world.body.addBoundary(room);
    world.body.addBoundaryAssignment("obstacle");
    world.body.addBoundaryAssignment("room");

    SUBCASE("collision") {}
    SUBCASE("wrapping")
    {
        world.body.boundary("room")->setCollisionActive(false);
        world.body.boundary("room")->setWrapActive(true);
    }

    world.run(500);

    // if the room pushed along z, the obstacle would be ignored
    for (const Vec3& position : world.positions())
    {
        CHECK(position.z() == 0.0f);
        CHECK(position.x() > 0.14f);
    }
}

} // TEST_SUITE

TEST_SUITE("PointAttraction")
{

TEST_CASE("pulls a mass point to a position")
{
    World world;
    PointAttraction* attraction = new PointAttraction("a", "trunk", 4, Vec3(0.3f, 0.8f, 0.5f), 0.02f);
    world.run(800);
    CHECK((world.trunk->massPoint(4)->position() - Vec3(0.3f, 0.8f, 0.5f)).norm() < 0.02f);

    attraction->setPosition(Vec3(0.3f, 0.2f, 0.5f));
    world.run(800);
    CHECK((world.trunk->massPoint(4)->position() - Vec3(0.3f, 0.2f, 0.5f)).norm() < 0.02f);
}

TEST_CASE("original behaviour: the force doesn't depend on the distance")
{
    World world;
    PointAttraction attraction("a", "branch", 1, Vec3::Zero(), 0.5f);
    MassPoint* point = world.branch->massPoint(1);

    for (float distance : { 0.1f, 1.0f, 100.0f })
    {
        attraction.setPosition(point->position() + Vec3(0, distance, 0));
        point->setForce(Vec3::Zero());
        attraction.update();
        CHECK(point->force().y() == doctest::Approx(0.5f));
    }

    attraction.setPosition(point->position());
    point->setForce(Vec3::Zero());
    attraction.update();
    CHECK(point->force() == Vec3::Zero());

    attraction.setPosition(point->position() + Vec3(1, 0, 0));
    attraction.setForce(-0.5f);
    attraction.update();
    CHECK(point->force().x() == doctest::Approx(-0.5f));
    point->setForce(Vec3::Zero());
}

TEST_CASE("the index is limited to the mass points of the segment")
{
    World world;
    PointAttraction attraction("a", "trunk", 100, Vec3::Zero(), 1.0f);
    CHECK(attraction.massPointIndex() == 4);
    CHECK(attraction.massPoint() == world.trunk->massPoint(4));

    // the original ignored the new index
    attraction.setMassPointIndex(2);
    CHECK(attraction.massPoint() == world.trunk->massPoint(2));
    attraction.setMassPointIndex(100);
    CHECK(attraction.massPointIndex() == 4);
}

TEST_CASE("has no effect without a segment or mass point")
{
    World world;
    PointAttraction unknown("a", "unknown", 3, Vec3::Zero(), 1.0f);
    CHECK(unknown.segment() == nullptr);
    CHECK(unknown.massPoint() == nullptr);
    unknown.setMassPointIndex(1);

    BodySegment* empty = new BodySegment("empty", Vec3::Zero());
    PointAttraction waiting("b", "empty", 0, Vec3::Zero(), 1.0f);
    world.run(2);
    CHECK(waiting.segment() == empty);
}

TEST_CASE("attractions register themselves, and are deleted together with their segment")
{
    World world;
    BodySimulation& body = world.body;
    PointAttraction* a = new PointAttraction("a1", "trunk", 1, Vec3::Zero(), 1.0f);
    new PointAttraction("a2", "branch", 1, Vec3::Zero(), 1.0f);
    new PointAttraction("b1", "branch", 1, Vec3::Zero(), 1.0f);

    CHECK(body.pointAttraction("a1") == a);
    CHECK(body.pointAttraction("unknown") == nullptr);
    CHECK(body.pointAttractions("a.*").size() == 2);

    delete world.branch;
    CHECK(body.pointAttractions() == std::vector<PointAttraction*>{ a });

    body.removePointAttractions();
    CHECK(body.pointAttractions().empty());
}

} // TEST_SUITE
