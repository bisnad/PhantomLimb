/** \file test_boundary.cpp
*/

#include "doctest.h"
#include "dab_pl_sim_boundary.h"

#include <cmath>
#include <limits>
#include <vector>

using namespace dab::pl;

namespace
{

typedef Vectorf<2> Vec2;
typedef Vectorf<3> Vec3;

const std::vector<Vec2> sRoom = { Vec2(0, 0), Vec2(2, 0), Vec2(2, 1.6f), Vec2(0, 1.6f) };

// a U that is open at the top
const std::vector<Vec2> sCup = { Vec2(0, 0), Vec2(3, 0), Vec2(3, 3), Vec2(2, 3), Vec2(2, 1), Vec2(1, 1), Vec2(1, 3), Vec2(0, 3) };

void checkNear(const Vec3& pValue, const Vec3& pExpected)
{
    for (int d = 0; d < 3; ++d) CHECK(pValue[d] == doctest::Approx(pExpected[d]).epsilon(0.0001));
}

Boundary repellingRoom(float pDistance = 0.1f, float pAmount = 0.2f)
{
    Boundary boundary("room", sRoom);
    boundary.setRepulsionActive(true);
    boundary.setRepulsionDistance(pDistance);
    boundary.setRepulsionAmount(pAmount);
    return boundary;
}

} // namespace

TEST_SUITE("Contour")
{

TEST_CASE("knows its area and size, in both directions")
{
    std::vector<Vec2> reversed(sCup.rbegin(), sCup.rend());

    for (const Contour& contour : { Contour(sCup), Contour(reversed) })
    {
        CHECK(contour.valid());
        CHECK(contour.area() == doctest::Approx(7.0f));
        CHECK(contour.min() == Vec2(0, 0));
        CHECK(contour.max() == Vec2(3, 3));
    }
}

TEST_CASE("a small contour far away from the center has the right area")
{
    const Contour contour({ Vec2(1000, 1000), Vec2(1000.125f, 1000), Vec2(1000.125f, 1000.125f), Vec2(1000, 1000.125f) });
    CHECK(contour.area() == doctest::Approx(0.015625f));
}

TEST_CASE("contours without an area are not valid")
{
    CHECK_FALSE(Contour().valid());
    CHECK_FALSE(Contour({ Vec2(0, 0), Vec2(0, 0), Vec2(0, 0), Vec2(0, 0) }).valid());
    CHECK_FALSE(Contour({ Vec2(0, 0), Vec2(1, 1) }).valid());
    const float nan = std::numeric_limits<float>::quiet_NaN();
    CHECK_FALSE(Contour({ Vec2(0, 0), Vec2(1, 0), Vec2(nan, 1) }).valid());
}

TEST_CASE("finds points inside concave contours")
{
    const Contour cup(sCup);
    CHECK(cup.contains(Vec2(0.5f, 2)));
    CHECK(cup.contains(Vec2(2.5f, 2)));
    CHECK(cup.contains(Vec2(1.5f, 0.5f)));
    CHECK_FALSE(cup.contains(Vec2(1.5f, 2)));
    CHECK_FALSE(cup.contains(Vec2(-1, 2)));
    CHECK_FALSE(cup.contains(Vec2(4, 2)));
    CHECK_FALSE(cup.contains(Vec2(0.5f, 4)));
    CHECK_FALSE(Contour().contains(Vec2(0, 0)));
}

TEST_CASE("finds the closest point, also between the last and the first point")
{
    const Contour room(sRoom);
    CHECK(room.closestPoint(Vec2(-1, 0.5f)) == Vec2(0, 0.5f));
    CHECK(room.closestPoint(Vec2(0.1f, 0.5f)) == Vec2(0, 0.5f));
    CHECK(room.closestPoint(Vec2(3, -1)) == Vec2(2, 0));
    CHECK(Contour(sCup).closestPoint(Vec2(1.25f, 2)) == Vec2(1, 2));
    CHECK(Contour().closestPoint(Vec2(3, 4)) == Vec2(3, 4));
}

TEST_CASE("can be made smaller and larger, in both directions")
{
    std::vector<Vec2> reversed(sRoom.rbegin(), sRoom.rend());

    for (const Contour& room : { Contour(sRoom), Contour(reversed) })
    {
        const Contour smaller = room.offset(-0.1f);
        CHECK(smaller.area() == doctest::Approx(1.8f * 1.4f).epsilon(0.001));
        CHECK((smaller.min() - Vec2(0.1f, 0.1f)).norm() < 0.0001f);
        CHECK((smaller.max() - Vec2(1.9f, 1.5f)).norm() < 0.0001f);

        const Contour larger = room.offset(0.1f);
        CHECK((larger.min() - Vec2(-0.1f, -0.1f)).norm() < 0.0001f);
        CHECK((larger.max() - Vec2(2.1f, 1.7f)).norm() < 0.0001f);
        CHECK_FALSE(larger.contains(Vec2(-0.095f, -0.095f))); // corners are cut off
    }

    CHECK_FALSE(Contour(sRoom).offset(-1.0f).valid());
    CHECK_FALSE(Contour().offset(-1.0f).valid());
}

TEST_CASE("uses the largest part if a smaller contour falls apart")
{
    // two rooms with a narrow corridor. The right room is larger.
    const Contour rooms({ Vec2(0, 0), Vec2(1, 0), Vec2(1, 0.45f), Vec2(2, 0.45f), Vec2(2, 0), Vec2(4, 0), Vec2(4, 1), Vec2(2, 1), Vec2(2, 0.55f), Vec2(1, 0.55f), Vec2(1, 1), Vec2(0, 1) });
    std::vector<Vec2> mirrored;
    for (const Vec2& point : rooms.points()) mirrored.push_back(Vec2(-point.x(), -point.y()));

    const Contour smaller = rooms.offset(-0.1f);
    CHECK(smaller.min().x() > 2.0f);
    CHECK(smaller.area() == doctest::Approx(1.8f * 0.8f).epsilon(0.01));

    // independent of the order in which the parts are found
    const Contour mirroredSmaller = Contour(mirrored).offset(-0.1f);
    CHECK(mirroredSmaller.max().x() < -2.0f);
    CHECK(mirroredSmaller.area() == doctest::Approx(1.8f * 0.8f).epsilon(0.01));
}

} // TEST_SUITE

TEST_SUITE("Boundary")
{

TEST_CASE("has the default values of the original software")
{
    const Boundary boundary("room", sRoom);
    CHECK(boundary.name() == "room");
    CHECK(boundary.active());
    CHECK(boundary.collisionActive());
    CHECK_FALSE(boundary.repulsionActive());
    CHECK_FALSE(boundary.wrapActive());
    CHECK(boundary.outerBoundary());
    CHECK(boundary.minDepth() == 0.0f);
    CHECK(boundary.maxDepth() == 1.0f);
    CHECK(boundary.repulsionDistance() == -1.0f);
    CHECK(boundary.repulsionAmount() == -1.0f);
    CHECK(boundary.vertices() == sRoom);
}

TEST_CASE("is only effective with an area, and when it is switched on")
{
    Boundary boundary = repellingRoom();
    boundary.setWrapActive(true);
    CHECK(boundary.collides());
    CHECK(boundary.repels());
    CHECK(boundary.wraps());

    SUBCASE("everything off") { boundary.setActive(false); }
    SUBCASE("no area, such as a contour that isn't tracked yet") { boundary.setVertices({ Vec2(0, 0), Vec2(0, 0), Vec2(0, 0), Vec2(0, 0) }); }
    SUBCASE("no vertices") { boundary.setVertices({}); }
    SUBCASE("single parts off")
    {
        boundary.setCollisionActive(false);
        boundary.setRepulsionActive(false);
        boundary.setWrapActive(false);
    }

    CHECK_FALSE(boundary.collides());
    CHECK_FALSE(boundary.repels());
    CHECK_FALSE(boundary.wraps());
}

TEST_CASE("repulsion needs a distance and an amount")
{
    CHECK_FALSE(repellingRoom(0.0f).repels());
    CHECK_FALSE(repellingRoom(0.1f, 0.0f).repels());
    CHECK(repellingRoom(0.0f).repulsionForce(Vec3(-1, 0.5f, 0.5f)) == Vec3::Zero());
}

TEST_CASE("an outer boundary keeps points inside")
{
    const Boundary boundary("room", sRoom);
    CHECK(boundary.collisionPoint(Vec3(0.5f, 0.5f, 0.5f)) == Vec3(0.5f, 0.5f, 0.5f));
    checkNear(boundary.collisionPoint(Vec3(-1, 0.5f, 0.5f)), Vec3(0, 0.5f, 0.5f));
    checkNear(boundary.collisionPoint(Vec3(3, 3, 2)), Vec3(2, 1.6f, 1));
    checkNear(boundary.collisionPoint(Vec3(1, 1, -3)), Vec3(1, 1, 0));
}

TEST_CASE("an obstacle keeps points outside, at all depths")
{
    Boundary boundary("obstacle", sRoom);
    boundary.setOuterBoundary(false);

    for (float z : { -5.0f, 0.0f, 0.3f, 5.0f })
    {
        checkNear(boundary.collisionPoint(Vec3(0.1f, 0.5f, z)), Vec3(0, 0.5f, z));
        CHECK(boundary.collisionPoint(Vec3(-1, 0.5f, z)) == Vec3(-1, 0.5f, z)); // the original changed z here
    }
}

TEST_CASE("the repulsion of an outer boundary increases linearly up to the boundary")
{
    const Boundary boundary = repellingRoom(0.1f, 0.2f);
    CHECK(boundary.repulsionForce(Vec3(0.5f, 0.5f, 0.5f)) == Vec3::Zero());
    checkNear(boundary.repulsionForce(Vec3(0.05f, 0.5f, 0.5f)), Vec3(0.1f, 0, 0));
    checkNear(boundary.repulsionForce(Vec3(0, 0.5f, 0.5f)), Vec3(0.2f, 0, 0));
    checkNear(boundary.repulsionForce(Vec3(-3, 0.5f, 0.5f)), Vec3(0.2f, 0, 0));
    checkNear(boundary.repulsionForce(Vec3(0.5f, 1.55f, 0.5f)), Vec3(0, -0.1f, 0));
}

TEST_CASE("the repulsion along z is the same on both sides")
{
    const Boundary boundary = repellingRoom(0.1f, 0.2f);
    checkNear(boundary.repulsionForce(Vec3(0.5f, 0.5f, 0.05f)), Vec3(0, 0, 0.1f));
    checkNear(boundary.repulsionForce(Vec3(0.5f, 0.5f, 0.95f)), Vec3(0, 0, -0.1f));

    // the original had no force far behind the maximum, and one without a limit in front of the minimum
    checkNear(boundary.repulsionForce(Vec3(0.5f, 0.5f, -5)), Vec3(0, 0, 0.2f));
    checkNear(boundary.repulsionForce(Vec3(0.5f, 0.5f, 5)), Vec3(0, 0, -0.2f));
}

TEST_CASE("an obstacle pushes points away")
{
    Boundary boundary = repellingRoom(0.1f, 0.2f);
    boundary.setOuterBoundary(false);

    for (float z : { -5.0f, 0.5f })
    {
        checkNear(boundary.repulsionForce(Vec3(-0.05f, 0.5f, z)), Vec3(-0.1f, 0, 0));
        checkNear(boundary.repulsionForce(Vec3(0.05f, 0.5f, z)), Vec3(-0.2f, 0, 0));
        CHECK(boundary.repulsionForce(Vec3(-0.2f, 0.5f, z)) == Vec3::Zero());
    }
}

TEST_CASE("the repulsion contour follows all changes")
{
    Boundary boundary("room", sRoom);
    CHECK(boundary.repulsionContour().points() == sRoom);

    boundary.setRepulsionDistance(0.1f);
    CHECK(boundary.repulsionContour().min().x() == doctest::Approx(0.1f));
    boundary.setOuterBoundary(false);
    CHECK(boundary.repulsionContour().min().x() == doctest::Approx(-0.1f));
    boundary.setVertices(sCup);
    CHECK(boundary.repulsionContour().max().y() == doctest::Approx(3.1f));
    boundary.setRepulsionDistance(0.0f);
    CHECK(boundary.repulsionContour().points() == sCup);
}

TEST_CASE("original behaviour: without space for the repulsion contour, repulsion starts at the boundary")
{
    const Boundary boundary = repellingRoom(0.9f);
    CHECK(boundary.repulsionContour().points() == sRoom);
}

TEST_CASE("the depth can be given in any order")
{
    Boundary boundary("room", sRoom);
    boundary.setDepth(2, -1);
    CHECK(boundary.minDepth() == -1.0f);
    CHECK(boundary.maxDepth() == 2.0f);
}

TEST_CASE("wrapping moves points back into the box")
{
    const Boundary boundary("room", sRoom);
    CHECK(boundary.wrapOffset(Vec3(1, 1, 0.5f)) == Vec3::Zero());
    checkNear(boundary.wrapOffset(Vec3(-0.1f, 1.7f, 1.2f)), Vec3(2, -1.6f, -1));
    checkNear(boundary.wrapOffset(Vec3(-4.1f, 0, 0)), Vec3(6, 0, 0));
    checkNear(boundary.wrapOffset(Vec3(6.1f, 0, 0)), Vec3(-6, 0, 0));
}

TEST_CASE("wrapping ignores directions without a size, and invalid positions")
{
    Boundary boundary("room", sRoom);
    boundary.setDepth(0, 0);
    CHECK(boundary.wrapOffset(Vec3(1, 1, 5)) == Vec3::Zero());

    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float infinity = std::numeric_limits<float>::infinity();
    CHECK(boundary.wrapOffset(Vec3(nan, infinity, 0)) == Vec3::Zero());
}

} // TEST_SUITE
