/** \file test_spring_twist.cpp
*   Angled springs that roll around their own axis.
*/

#include "doctest.h"
#include "spring_test_tools.h"
#include "dab_pl_evo_creature.h"
#include "dab_pl_serialize_data.h"
#include "dab_pl_serialize_tools.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

using namespace dab::pl;
using namespace spring_test;

namespace
{

/// A trunk along X with three springs, and two bent legs at its second point that leave the plane. Nothing is fixed.
struct TwistBody : public TestSimulation
{
    explicit TwistBody(float pDamping = sDamping)
    {
        MassPoint3D* point = new MassPoint3D(sMass, Vec3::Zero());
        points.push_back(point);
        for (int i = 0; i < 3; ++i) point = addNext(point, Vec3(sLength, 0, 0), i == 0 ? 0.0f : 0.3f, i == 0 ? 0.0f : 0.2f, pDamping);
        for (float side : { 1.0f, -1.0f })
        {
            MassPoint3D* knee = addNext(points[2], Vec3(0, side, 1).normalized() * sLength, side * 1.2f, 0.6f, pDamping);
            addNext(knee, Vec3(0, side * sLength, 0), 0.2f, -0.4f, pDamping);
        }
    }

    MassPoint3D* addNext(MassPoint3D* pPoint, const Vec3& pOffset, float pRestAngle1, float pRestAngle2, float pDamping)
    {
        MassPoint3D* next = new MassPoint3D(sMass, pPoint->position() + pOffset);
        points.push_back(next);
        angled.push_back(addAngled(pPoint, next, pRestAngle1, pRestAngle2, sLength, sStiffness, 0.1f, pDamping));
        return next;
    }

    void removeSurroundings()
    {
        sim.setDamping(0.0f);
        sim.setViscosityScale(0.0f);
        sim.setPropulsionScale(0.0f);
    }

    Vec3 angularMomentum() const
    {
        Vec3 sum = Vec3::Zero();
        for (const MassPoint3D* point : points) sum += point->mass() * point->position().cross(point->velocity());
        for (const AngledSpring3D* spring : angled) sum += spring->rollInertia() * spring->rollSpeed() * spring->direction();
        return sum;
    }

    std::vector<MassPoint3D*> points;
    std::vector<AngledSpring3D*> angled;
};

/// A creature in the simulation: a trunk with four springs, and two bent legs that leave the plane.
struct TwistCreature
{
    TwistCreature()
    {
        BodySimulation::get().removeBodySegments();
        BodySimulation::get().setSpringSimStepCount(10);
        BodySegment::configureSpringType(SpringType::Angled);
        trunk = new BodySegment("creature0_trunk", Vec3::Zero(), Vec3(0.03f, 0, 0), 1.0f, 1.0f);
        for (int i = 0; i < 3; ++i) trunk->extend(Vec3(0.03f, 0.005f, 0.01f));
        for (float side : { 1.0f, -1.0f })
        {
            BodySegment* leg = new BodySegment(side > 0.0f ? "creature0_left" : "creature0_right", trunk, 2, Vec3(0, side * 0.03f, -0.01f), 1.0f, 1.0f);
            leg->extend(Vec3(0.03f, 0, -0.01f));
        }
    }

    ~TwistCreature() { BodySimulation::get().removeBodySegments(); }

    static std::vector<AngledSpring*>& springs() { return SpringSimulation::get().angledSprings(); }

    static void run(int pCount)
    {
        for (int i = 0; i < pCount; ++i) BodySimulation::get().update();
    }

    BodySegment* trunk;
};

} // namespace

TEST_SUITE("Twist of angled springs")
{

TEST_CASE("the joint twists to its rest twist")
{
    for (float restTwist : { 0.0f, 0.8f, -2.0f })
    {
        CAPTURE(restTwist);
        TwistBody body;
        body.angled[2]->setRestTwist(restTwist);
        for (int i = 0; i < 20000; ++i) body.step();

        for (size_t sI = 1; sI < body.angled.size(); ++sI)
        {
            CAPTURE(sI);
            CHECK(body.angled[sI]->twist() == doctest::Approx(sI == 2 ? restTwist : 0.0f).epsilon(0.02));
            CHECK((body.angled[sI]->direction() - body.angled[sI]->worldRestDir()).norm() < 0.02f);
            CHECK(std::abs(body.angled[sI]->rollSpeed()) < 1e-3f);
        }
    }
}

TEST_CASE("a rolling spring turns the next springs, and these turn it")
{
    TestSimulation t;
    AngledSpring3D* trunk = t.addAngled(new MassPoint3D(sMass, Vec3::Zero()), new MassPoint3D(sMass, Vec3(sLength, 0, 0)), 0.0f);
    MassPoint3D* foot = new MassPoint3D(sMass, Vec3(sLength, sLength, 0));
    AngledSpring3D* leg = t.addAngled(trunk->massPoint2(), foot, 1.5707963f);

    SUBCASE("rolling")
    {
        trunk->setRollSpeed(0.5f);
        for (int i = 0; i < 100; ++i) t.step();
        CHECK(foot->position().z() > 0.001f);
        CHECK(trunk->rollSpeed() < 0.5f);
    }
    SUBCASE("moving leg")
    {
        foot->setVelocity(Vec3(0, 0, 0.01f));
        float maxRollSpeed = 0.0f;
        for (int i = 0; i < 100; ++i)
        {
            t.step();
            maxRollSpeed = std::max(maxRollSpeed, trunk->rollSpeed());
        }
        CHECK(maxRollSpeed > 0.01f); // the medium slows it down afterwards
        CHECK(trunk->normal().z() > 0.01f);
    }
    CHECK(leg->localDir().norm() == doctest::Approx(1.0f));
}

TEST_CASE("the joints do not push or turn the body as a whole")
{
    TwistBody body;
    body.angled[1]->setRestTwist(1.0f);
    body.angled[2]->setRollSpeed(0.3f);
    body.points[3]->setVelocity(Vec3(0.0f, 0.01f, 0.02f));
    body.sim.update();
    body.sim.updateAngle();

    Vec3 force = Vec3::Zero(), torque = Vec3::Zero(), rollTorque = Vec3::Zero();
    float maxForce = 0.0f;
    for (const MassPoint3D* point : body.points)
    {
        maxForce = std::max(maxForce, point->force().norm());
        force += point->force();
        torque += point->position().cross(point->force());
    }
    for (const AngledSpring3D* spring : body.angled) rollTorque += spring->direction() * spring->rollTorque();

    CHECK(maxForce > 1e-3f);
    CHECK(rollTorque.norm() > 1e-5f);
    CHECK(force.norm() < 1e-6f * 10.0f * maxForce);
    CHECK((torque + rollTorque).norm() < 1e-3f * rollTorque.norm());
}

TEST_CASE("momentum and energy stay the same without damping")
{
    // the remaining difference comes from the time steps
    TwistBody body(0.0f);
    body.removeSurroundings();
    body.leapFrog.setTimeStep(0.005f);
    body.angled[1]->setRestTwist(1.0f);
    body.angled[2]->setRollSpeed(0.2f);
    body.points[3]->setVelocity(Vec3(0.0f, 0.01f, 0.005f));
    body.sim.update();

    const Vec3 start = body.angularMomentum();
    float maxChange = 0.0f, maxSpeed = 0.0f;
    for (int i = 0; i < 20000; ++i)
    {
        body.step();
        maxChange = std::max(maxChange, (body.angularMomentum() - start).norm());
        for (const MassPoint3D* point : body.points) maxSpeed = std::max(maxSpeed, point->velocity().norm());
    }

    CHECK(start.norm() > 1e-5f);
    CHECK(maxChange < 0.05f * start.norm());
    CHECK(maxSpeed < 0.1f);
}

TEST_CASE("all solvers roll in the same way")
{
    EulerSolver euler;
    LeapFrogSolver leapFrog;
    RungeKuttaSolver rungeKutta;
    std::vector<Vec3> normals;

    for (Solver* solver : std::vector<Solver*>{ &euler, &leapFrog, &rungeKutta })
    {
        TwistBody body;
        solver->setTimeStep(0.002f);
        body.solver = solver;
        body.angled[1]->setRestTwist(1.0f);
        body.angled[2]->setRollSpeed(1.0f);
        for (int i = 0; i < 1000; ++i) body.step();
        normals.push_back(body.angled[2]->normal());
        CHECK(std::abs(body.angled[2]->normal().dot(body.angled[2]->direction())) < 1e-5f);
    }

    CHECK((normals[0] - normals[2]).norm() < 0.01f);
    CHECK((normals[1] - normals[2]).norm() < 0.01f);
}

TEST_CASE("the medium stops a rolling spring")
{
    TestSimulation t;
    AngledSpring3D* spring = t.addAngled(new MassPoint3D(sMass, Vec3::Zero()), new MassPoint3D(sMass, Vec3(sLength, 0, 0)), 0.0f);
    SUBCASE("with damping") {}
    SUBCASE("with viscosity") { t.sim.setDamping(0.0f); }

    spring->setRollSpeed(1.0f);
    for (int i = 0; i < 1000; ++i) t.step();
    CHECK(spring->rollSpeed() < 0.1f);
    CHECK(spring->rollSpeed() >= 0.0f);
}

TEST_CASE("a bent joint has no flip if the previous spring points near -X")
{
    TestSimulation t;
    MassPoint3D* root = new MassPoint3D(0.0f, Vec3(1.0f, -0.01f, 0.0f).normalized() * sLength);
    MassPoint3D* hinge = new MassPoint3D(0.0f, Vec3::Zero());
    AngledSpring3D* prev = t.addAngled(root, hinge, 0.0f);
    AngledSpring3D* spring = t.addAngled(hinge, new MassPoint3D(sMass, Vec3(0, -sLength, 0)), 1.5707963f);

    // passes -X, just like the test of DirSpring
    const Vec3 before = spring->worldRestDir();
    root->setPosition(Vec3(1.0f, 0.0f, 0.01f).normalized() * sLength);
    t.sim.update();
    CHECK((spring->worldRestDir() - before).norm() < 0.1f);
    CHECK(prev->frame().determinant() == doctest::Approx(1.0f));
}

TEST_CASE("there is no roll in flat creatures")
{
    bool planar = false;
    SUBCASE("in planar space") { planar = true; }
    SUBCASE("in three dimensions") {}

    TestSimulation t;
    if (planar) t.sim.setSpace(SimulationSpace::Planar);
    MassPoint3D* point = new MassPoint3D(sMass, Vec3::Zero());
    std::vector<AngledSpring3D*> springs;
    for (int i = 0; i < 12; ++i)
    {
        // a closed ring, so some of them point near -X
        MassPoint3D* next = new MassPoint3D(sMass, point->position() + Vec3(std::cos(0.5f * i), std::sin(0.5f * i), 0.0f) * sLength);
        springs.push_back(t.addAngled(point, next, 0.3f));
        point = next;
    }
    for (int i = 0; i < 2000; ++i) t.step();

    for (const AngledSpring3D* spring : springs)
    {
        CHECK(spring->rollSpeed() == 0.0f);
        CHECK(spring->frame().col(2).head<2>().norm() == 0.0f);
        CHECK(spring->frame()(2, 2) == doctest::Approx(1.0f));
        CHECK(spring->massPoint2()->position().z() == 0.0f);
    }
}

TEST_CASE("new springs are not twisted")
{
    TwistCreature creature;
    for (const AngledSpring* spring : creature.springs())
    {
        CHECK(std::abs(spring->twist()) < 1e-3f);
        CHECK((spring->direction() - spring->worldRestDir()).norm() < 1e-3f);
    }

    creature.trunk->setSpringTwistStiffness(-1, 0.4f);
    creature.trunk->extend(Vec3(0.03f, 0, 0));
    CHECK(static_cast<AngledSpring*>(creature.trunk->springs().back())->twistStiffness() == 0.4f);
}

TEST_CASE("splitting and joining keeps the preferred shape in space")
{
    TwistCreature creature;
    AngledSpring* spring = static_cast<AngledSpring*>(creature.trunk->spring(1));
    spring->setRestTwist(0.7f);
    for (AngledSpring* other : creature.springs()) other->setRollSpeed(0.5f);
    creature.run(20);

    std::vector<Eigen::Matrix3f> before;
    for (const AngledSpring* other : creature.springs()) before.push_back(other->worldRestFrame());
    const std::vector<AngledSpring*> springs = creature.springs();

    BodySegment* tail = creature.trunk->fracture(1, "creature0_tail");
    for (size_t sI = 0; sI < springs.size(); ++sI) CHECK((springs[sI]->worldRestFrame() - before[sI]).norm() < 1e-4f);

    creature.trunk->join(tail);
    for (size_t sI = 0; sI < springs.size(); ++sI) CHECK((springs[sI]->worldRestFrame() - before[sI]).norm() < 1e-4f);
    CHECK(spring->restTwist() == doctest::Approx(0.7f).epsilon(1e-3));
}

TEST_CASE("files contain the roll, and the creature moves on in the same way")
{
    TwistCreature creature;
    static_cast<AngledSpring*>(creature.trunk->spring(2))->setRestTwist(1.0f);
    creature.trunk->setSpringTwistStiffness(-1, 0.2f);
    creature.springs()[1]->setRollSpeed(0.4f);
    creature.run(5);

    SerializeTools& tools = SerializeTools::get();
    const std::string before = tools.serializeSimulation();
    creature.run(10);
    const CreatureData expected = SerializeFormat::readSimulation(tools.serializeSimulation()).mCreatures;

    BodySimulation::get().removeBodySegments();
    tools.deserializeSimulation(before);
    creature.run(10);
    const CreatureData result = SerializeFormat::readSimulation(tools.serializeSimulation()).mCreatures;

    REQUIRE(result.mSprings.size() == expected.mSprings.size());
    for (size_t pI = 0; pI < expected.mMassPoints.size(); ++pI) CHECK((result.mMassPoints[pI].mPosition - expected.mMassPoints[pI].mPosition).norm() < 1e-5f);
    for (size_t sI = 0; sI < expected.mSprings.size(); ++sI)
    {
        CHECK((result.mSprings[sI].mNormal - expected.mSprings[sI].mNormal).norm() < 1e-3f);
        CHECK(result.mSprings[sI].mRollSpeed == doctest::Approx(expected.mSprings[sI].mRollSpeed).epsilon(0.01));
        CHECK(result.mSprings[sI].mTwistStiffness == expected.mSprings[sI].mTwistStiffness);
    }
}

TEST_CASE("files from before springs could roll start without a twisting torque")
{
    TwistCreature creature;
    std::string file = SerializeTools::get().serializeSimulation();
    for (size_t position = file.find("\"Normal\""); position != std::string::npos; position = file.find("\"Normal\"", position)) file.replace(position, 8, "\"Unused\"");
    BodySimulation::get().removeBodySegments();
    SerializeTools::get().deserializeSimulation(file);

    REQUIRE(creature.springs().size() == 8);
    for (const AngledSpring* spring : creature.springs()) CHECK(std::abs(spring->relTwist()) < 1e-3f);
}

TEST_CASE("a creature goes back to its original twist")
{
    TwistCreature world;
    world.run(100);
    const Creature creature("creature0_trunk");
    std::vector<Vec3> normals;
    for (const AngledSpring* spring : world.springs()) normals.push_back(spring->normal());

    for (AngledSpring* spring : world.springs())
    {
        spring->setRestTwist(0.5f);
        spring->setRollSpeed(1.0f);
    }
    world.run(50);

    const float angle = 0.9f;
    const Eigen::Matrix3f rotation = Eigen::AngleAxisf(angle, Vec3::UnitZ()).toRotationMatrix();
    creature.reset(angle);
    for (size_t sI = 0; sI < normals.size(); ++sI)
    {
        CHECK((world.springs()[sI]->normal() - rotation * normals[sI]).norm() < 1e-4f);
        CHECK(world.springs()[sI]->rollSpeed() == 0.0f);
        CHECK(std::abs(world.springs()[sI]->restTwist()) < 1e-3f);
    }
}

} // TEST_SUITE
