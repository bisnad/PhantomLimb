/** \file test_mass_point.cpp
*/

#include "doctest.h"
#include "spring_test_tools.h"

#include <new>

using namespace dab::pl;
using spring_test::Vec3;

TEST_SUITE("MassPoint")
{

TEST_CASE("a new mass point is fully initialised")
{
    // construct in memory that is filled with garbage, so that forgotten members are noticed
    alignas(MassPoint3D) unsigned char memory[sizeof(MassPoint3D)];
    volatile unsigned char* bytes = memory;
    for (size_t i = 0; i < sizeof(memory); ++i) bytes[i] = 0x42;

    MassPoint3D* point = new (memory) MassPoint3D(2.0f, Vec3(1, 2, 3));

    CHECK(point->mass() == 2.0f);
    CHECK(point->position() == Vec3(1, 2, 3));
    CHECK(point->backupPosition() == Vec3(1, 2, 3));
    CHECK(point->velocity() == Vec3::Zero());
    CHECK(point->backupVelocity() == Vec3::Zero());
    CHECK(point->force() == Vec3::Zero());
    CHECK(point->springs().empty());

    point->~MassPoint3D();
}

TEST_CASE("forces add up, and update() clears them")
{
    MassPoint3D point(1.0f, Vec3::Zero());

    point.addForce(Vec3(1, 2, 3));
    point.addForce(Vec3(1, 0, -3));
    CHECK(point.force() == Vec3(2, 2, 0));

    point.update();
    CHECK(point.force() == Vec3::Zero());
}

TEST_CASE("update() takes over the backup position and velocity")
{
    MassPoint3D point(1.0f, Vec3::Zero());
    point.backupPosition() = Vec3(1, 2, 3);
    point.backupVelocity() = Vec3(4, 5, 6);
    CHECK(point.position() == Vec3::Zero());

    point.update();
    CHECK(point.position() == Vec3(1, 2, 3));
    CHECK(point.velocity() == Vec3(4, 5, 6));
}

}
