/** \file test_spring.cpp
*   Tests for Spring and DirSpring.
*/

#include "doctest.h"
#include "spring_test_tools.h"

#include <type_traits>

using namespace dab::pl;
using spring_test::Vec3;
using spring_test::TestSimulation;

static_assert(!std::is_copy_constructible<Spring3D>::value, "a copied spring would share and delete the same mass points");
static_assert(!std::is_copy_constructible<DirSpring3D>::value, "a copied spring would share and delete the same mass points");
static_assert(std::has_virtual_destructor<Spring3D>::value, "springs are deleted through base class pointers");

TEST_SUITE("Spring")
{

TEST_CASE("length and direction follow the mass points")
{
    TestSimulation t;
    DirSpring3D* spring = t.add(new MassPoint3D(1.0f, Vec3(1, 0, 0)), new MassPoint3D(1.0f, Vec3(1, 3, 4)), Vec3(1, 0, 0));

    CHECK(spring->length() == doctest::Approx(5.0f));
    CHECK((spring->direction() - Vec3(0.0f, 0.6f, 0.8f)).norm() < 1e-6f);

    spring->massPoint2()->setPosition(Vec3(3, 0, 0));
    spring->update();
    CHECK(spring->length() == doctest::Approx(2.0f));
    CHECK((spring->direction() - Vec3(1, 0, 0)).norm() < 1e-6f);
}

TEST_CASE("mass points at the same position are moved apart slightly")
{
    TestSimulation t;
    DirSpring3D* spring = t.add(new MassPoint3D(1.0f, Vec3(1, 1, 1)), new MassPoint3D(1.0f, Vec3(1, 1, 1)), Vec3(1, 0, 0));

    CHECK(spring->length() > 0.0f);
    CHECK(spring->length() < 1e-3f);
    CHECK(spring->direction().norm() == doctest::Approx(1.0f));
}

TEST_CASE("springs register with their mass points")
{
    TestSimulation t;
    MassPoint3D* a = new MassPoint3D(1.0f, Vec3(0, 0, 0));
    MassPoint3D* b = new MassPoint3D(1.0f, Vec3(1, 0, 0));
    MassPoint3D* c = new MassPoint3D(1.0f, Vec3(2, 0, 0));
    DirSpring3D* first = t.add(a, b, Vec3(1, 0, 0));
    DirSpring3D* second = t.add(b, c, Vec3(1, 0, 0));

    CHECK(b->springs().size() == 2);
    CHECK(first->firstPrevSpring() == nullptr);
    CHECK(second->firstPrevSpring() == first);

    second->setMassPoint1(a); // now both start at a
    CHECK(b->springs().size() == 1);
    CHECK(a->springs().size() == 2);
    CHECK(second->firstPrevSpring() == nullptr);
}

TEST_CASE("a fixed mass point stays in place if another point lies at the same position")
{
    Spring3D spring(new MassPoint3D(0.0f, Vec3(1, 2, 3)), new MassPoint3D(1.0f, Vec3(1, 2, 3)));

    CHECK(spring.massPoint1()->position() == Vec3(1, 2, 3));
    CHECK(spring.length() > 0.0f);
}

}

TEST_SUITE("DirSpring")
{

TEST_CASE("the directions are valid right after construction")
{
    TestSimulation t;
    DirSpring3D* spring = t.add(new MassPoint3D(1.0f, Vec3(0, 0, 0)), new MassPoint3D(1.0f, Vec3(0, 1, 0)), Vec3(0, 0, 1));

    // without a previous spring, relative and world directions are the same
    CHECK((spring->worldRestDir() - Vec3(0, 0, 1)).norm() < 1e-5f);
    CHECK((spring->localDir() - Vec3(0, 1, 0)).norm() < 1e-5f);
}

TEST_CASE("the rest direction is relative to the previous spring")
{
    TestSimulation t;
    MassPoint3D* middle = new MassPoint3D(1.0f, Vec3(0, 1, 0));
    t.add(new MassPoint3D(1.0f, Vec3(0, 0, 0)), middle, Vec3(1, 0, 0)); // points along +Y
    DirSpring3D* spring = t.add(middle, new MassPoint3D(1.0f, Vec3(-1, 1, 0)), Vec3(1, 0, 0));

    CHECK((spring->worldRestDir() - Vec3(0, 1, 0)).norm() < 1e-5f);
    CHECK((spring->localDir() - Vec3(0, 1, 0)).norm() < 1e-5f);
}

TEST_CASE("setRestDir() normalises and updates the world rest direction")
{
    TestSimulation t;
    DirSpring3D* spring = t.add(new MassPoint3D(1.0f, Vec3(0, 0, 0)), new MassPoint3D(1.0f, Vec3(1, 0, 0)), Vec3(1, 0, 0));
    spring->setRestDir(Vec3(0, 5, 0));

    CHECK((spring->restDir() - Vec3(0, 1, 0)).norm() < 1e-6f);
    CHECK((spring->worldRestDir() - Vec3(0, 1, 0)).norm() < 1e-5f);
}

// Known problem: expected to fail until the springs carry their own orientation.
// Remove should_fail once it is solved.
TEST_CASE("the world rest direction does not flip if the previous spring points near -X" * doctest::should_fail())
{
    TestSimulation t;
    MassPoint3D* middle = new MassPoint3D(1.0f, Vec3(-1.0f, 0.01f, 0.0f));
    t.add(new MassPoint3D(1.0f, Vec3(0, 0, 0)), middle, Vec3(1, 0, 0));
    DirSpring3D* spring = t.add(middle, new MassPoint3D(1.0f, Vec3(-2, 0, 0)), Vec3(0, 1, 0));
    const Vec3 before = spring->worldRestDir();

    middle->setPosition(Vec3(-1.0f, 0.0f, 0.01f)); // a tiny movement
    t.sim.update();

    CHECK((spring->worldRestDir() - before).norm() < 0.1f);
}

}
