/** \file test_angled_spring.cpp
*/

#include "doctest.h"
#include "spring_test_tools.h"

#include <cmath>

using namespace dab::pl;
using namespace spring_test;

namespace
{

const float sPi = 3.14159265f;

/// Two connected springs. The first one is fixed at both ends unless pFree is set.
struct Joint : public TestSimulation
{
    Joint(const Vec3& pTip, float pRestAngle1, float pRestAngle2 = 0.0f, const Vec3& pPrevDir = Vec3(1, 0, 0), bool pFree = false)
    {
        const float mass = pFree ? sMass : 0.0f;
        root = new MassPoint3D(mass, -pPrevDir * sLength);
        hinge = new MassPoint3D(mass, Vec3::Zero());
        tip = new MassPoint3D(sMass, pTip * sLength);
        prev = addAngled(root, hinge, 0.0f);
        spring = addAngled(hinge, tip, pRestAngle1, pRestAngle2);
    }

    MassPoint3D* root;
    MassPoint3D* hinge;
    MassPoint3D* tip;
    AngledSpring3D* prev;
    AngledSpring3D* spring;
};

} // namespace

TEST_SUITE("AngledSpring")
{

TEST_CASE("angles are relative to the previous spring")
{
    SUBCASE("straight on")
    {
        Joint joint(Vec3(0, 1, 0), 0.0f, 0.0f, Vec3(0, 1, 0));
        CHECK(joint.spring->angle1() == doctest::Approx(0.0f));
        CHECK(joint.spring->angle2() == doctest::Approx(0.0f));
    }
    SUBCASE("left turn")
    {
        Joint joint(Vec3(-1, 0, 0), 0.0f, 0.0f, Vec3(0, 1, 0));
        CHECK(joint.spring->angle1() == doctest::Approx(0.5f * sPi));
    }
    SUBCASE("out of the plane")
    {
        Joint joint(Vec3(0, 0, 1), 0.0f);
        CHECK(joint.spring->angle2() == doctest::Approx(0.5f * sPi));
    }
}

TEST_CASE("angle differences take the short way around")
{
    Joint joint(Vec3(std::cos(-3.0f), std::sin(-3.0f), 0.0f), 3.0f);

    CHECK(joint.spring->angle1() == doctest::Approx(-3.0f));
    CHECK(joint.spring->relAngle1() == doctest::Approx(2.0f * sPi - 6.0f).epsilon(1e-4));
}

TEST_CASE("the spring turns to its rest angles")
{
    const float angles[][2] = { { 0.0f, 0.0f }, { 1.0f, 0.0f }, { -2.5f, 0.0f }, { 0.5f, 0.7f }, { 0.0f, -1.0f } };

    for (const float* rest : angles)
    {
        CAPTURE(rest[0]);
        CAPTURE(rest[1]);
        Joint joint(Vec3(0.6f, 0.8f, 0.0f), rest[0], rest[1]);
        for (int i = 0; i < 3000; ++i) joint.step();

        CHECK(joint.spring->angle1() == doctest::Approx(rest[0]).epsilon(0.01));
        CHECK(joint.spring->angle2() == doctest::Approx(rest[1]).epsilon(0.01));
        CHECK(joint.spring->length() == doctest::Approx(sLength).epsilon(0.01));
    }
}

TEST_CASE("a spring that is folded back completely can unfold")
{
    Joint joint(Vec3(-1, 0, 0), 0.0f);
    for (int i = 0; i < 3000; ++i) joint.step();

    CHECK(std::abs(joint.spring->angle1()) < 0.01f);
}

TEST_CASE("a straight joint has no flip if the previous spring points near -X")
{
    Joint joint(Vec3(-1, 0, 0), 0.0f, 0.0f, Vec3(-1.0f, 0.01f, 0.0f).normalized());
    const Vec3 before = joint.spring->worldRestDir();

    joint.root->setPosition(Vec3(1.0f, 0.0f, 0.01f).normalized() * sLength);
    joint.sim.update();

    CHECK((joint.spring->worldRestDir() - before).norm() < 0.05f);
}

TEST_CASE("the joint does not push or spin itself as a whole")
{
    Joint joint(Vec3(0.2f, 1.1f, 0.0f), -0.5f, 0.0f, Vec3(1, 0, 0), true);
    joint.tip->setVelocity(Vec3(0.02f, -0.01f, 0.0f));
    joint.hinge->setVelocity(Vec3(0.0f, 0.01f, 0.0f));
    joint.sim.updateAngle();

    Vec3 force = Vec3::Zero();
    Vec3 torque = Vec3::Zero();
    for (const MassPoint3D* point : joint.sim.massPoints())
    {
        force += point->force();
        torque += point->position().cross(point->force());
    }

    CHECK(joint.tip->force().norm() > 1e-3f);
    CHECK(force.norm() < 1e-6f);
    CHECK(torque.norm() < 1e-7f);
}

TEST_CASE("long chains stay stable")
{
    bool shortSprings = false;
    float damping = sDamping;
    SUBCASE("with springs of the same length") { shortSprings = false; }
    SUBCASE("with some very short springs") { shortSprings = true; }
    SUBCASE("with strong damping") { damping = 0.8f; }

    TestSimulation t;
    MassPoint3D* point = new MassPoint3D(0.0f, Vec3::Zero());
    Vec3 position = Vec3::Zero();

    for (int i = 0; i < 20; ++i)
    {
        const float length = shortSprings && i % 5 == 4 ? 0.0001f : sLength;
        position += Vec3(length, 0, 0);
        MassPoint3D* next = new MassPoint3D(sMass, position);
        next->setVelocity(Vec3(0.0f, 0.02f * float(i % 3), 0.01f * float(i % 2)));
        t.addAngled(point, next, 0.2f, 0.1f, length, sStiffness, sDirStiffness, damping);
        point = next;
    }
    for (int i = 0; i < 5000; ++i) t.step();

    float maxSpeed = 0.0f;
    for (const MassPoint3D* p : t.sim.massPoints()) maxSpeed = std::max(maxSpeed, p->velocity().norm());
    CHECK(maxSpeed < 1e-3f);
    CHECK(point->position().norm() < 1.0f);
}

TEST_CASE("removing the spring removes it from all lists")
{
    SpringSimulation3D sim;
    AngledSpring3D* spring = new AngledSpring3D(new MassPoint3D(1.0f, Vec3(0, 0, 0)), new MassPoint3D(1.0f, Vec3(1, 0, 0)));
    sim.addSpring(spring);
    CHECK(sim.angledSprings().size() == 1);
    CHECK(sim.springs().size() == 1);

    sim.removeSpring(spring);
    delete spring;
    CHECK(sim.angledSprings().empty());
    CHECK(sim.springs().empty());
    CHECK(sim.massPoints().empty());
}

}
