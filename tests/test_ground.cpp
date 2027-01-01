/** \file test_ground.cpp
*   Ground contact and friction, compared with Coulomb's law.
*/

#include "doctest.h"
#include "spring_test_tools.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"

#include <cmath>
#include <random>
#include <vector>

using namespace dab::pl;
using namespace spring_test;

namespace
{

const float sGravity = 0.001f;

/// Two points that are connected by a spring, on a ground without any medium.
struct Block : public TestSimulation
{
    explicit Block(float pFriction, float pSlope = 0.0f)
    {
        sim.setMedium(Medium::Physical);
        sim.setDrag(0.0f);
        sim.setGravity(Vec3(0, -sGravity, 0));
        sim.ground().setActive(true);
        sim.ground().setFriction(pFriction);
        sim.ground().setNormal(Vec3(-pSlope, 1, 0)); // the slope goes up along x
        uphill = Vec3(1, pSlope, 0).normalized();
        points[0] = new MassPoint3D(sMass, Vec3::Zero());
        points[1] = new MassPoint3D(sMass, uphill * sLength);
        addAngled(points[0], points[1], 0.0f);
    }

    /// Unlike step(), all forces act together and in full.
    void run(int pSteps)
    {
        for (int i = 0; i < pSteps; ++i)
        {
            solve([this]
            {
                sim.updateGravity();
                sim.updateMedium();
                sim.updateLength();
                sim.updateAngle();
            });
        }
    }

    void setVelocity(const Vec3& pVelocity) { for (MassPoint3D* point : points) point->setVelocity(pVelocity); }

    Vec3 uphill;
    MassPoint3D* points[2];
};

/// A trunk with six legs that stand on the ground, in the global simulation. All values are restored at the end.
struct Insect
{
    explicit Insect(float pFriction = 0.8f, float pDrag = 0.05f)
    {
        body.removeBodySegments();
        springs.setMedium(Medium::Physical);
        springs.setDrag(pDrag);
        springs.setGravity(Vec3(0, -sGravity, 0));
        springs.ground().setActive(true);
        springs.ground().setFriction(pFriction);

        const float length = 0.03f;
        BodySegment::configureSpringType(SpringType::Angled);
        trunk = new BodySegment("trunk", Vec3(0, 2.0f * length, 0), Vec3(length, 0, 0), 1, 1);
        for (int i = 0; i < 3; ++i) trunk->extend(Vec3(length, 0, 0));
        for (int legIndex = 0; legIndex < 6; ++legIndex)
        {
            const float side = legIndex % 2 == 0 ? 1.0f : -1.0f;
            BodySegment* leg = new BodySegment("leg" + std::to_string(legIndex), trunk, 1 + legIndex / 2, Vec3(0, -0.5f, 0.85f * side).normalized() * length, 1, 1);
            leg->extend(Vec3(0.75f, side * 0.0f, 0.0f).normalized() * length);
            legs.push_back(leg);
        }
        BodySegment::configureSpringType(SpringType::Directed);
        for (BodySegment* segment : body.bodySegments()) segment->setSpringDirStiffness(-1, 1.0f);
    }

    ~Insect()
    {
        body.removeBodySegments();
        springs.setMedium(Medium::Original);
        springs.setDrag(3.0f);
        springs.setGravity(Vec3::Zero());
        springs.ground() = Ground();
    }

    Vec3 center() const
    {
        Vec3 sum = Vec3::Zero();
        for (const MassPoint* point : springs.massPoints()) sum += point->position();
        return sum / static_cast<float>(springs.massPoints().size());
    }

    BodySimulation& body = BodySimulation::get();
    SpringSimulation& springs = SpringSimulation::get();
    BodySegment* trunk;
    std::vector<BodySegment*> legs;
};

} // namespace

TEST_SUITE("ground")
{

TEST_CASE("there is no ground by default")
{
    TestSimulation t;
    CHECK(!t.sim.ground().active());
    DirSpring3D* spring = t.add(new MassPoint3D(sMass, Vec3::Zero()), new MassPoint3D(sMass, Vec3(sLength, 0, 0)), Vec3(1, 0, 0));
    t.sim.setGravity(Vec3(0, -sGravity, 0));
    for (int i = 0; i < 100; ++i) t.step();
    CHECK(spring->massPoint1()->position().y() < 0.0f);
}

TEST_CASE("a falling body lands, and stays there without bouncing")
{
    for (const int solverIndex : { 0, 1, 2 })
    {
        CAPTURE(solverIndex);
        EulerSolver euler;
        RungeKuttaSolver rungeKutta;
        Block t(0.5f);
        euler.setTimeStep(sTimeStep);
        rungeKutta.setTimeStep(sTimeStep);
        if (solverIndex == 1) t.solver = &euler;
        if (solverIndex == 2) t.solver = &rungeKutta;

        t.sim.ground().setHeight(-0.1f);
        const int duration = static_cast<int>(std::sqrt(2.0f * 0.1f / sGravity) / sTimeStep);
        t.run(duration - 5);
        CHECK(t.points[0]->position().y() > -0.1f);
        t.run(10);
        for (int i = 0; i < 1000; ++i)
        {
            t.run(1);
            for (const MassPoint3D* point : t.points) REQUIRE(std::abs(point->position().y() + 0.1f) < 1e-5f);
        }
        CHECK(t.points[0]->velocity().norm() < 1e-4f);
    }
}

TEST_CASE("a slope: standing still or sliding, depending on its angle")
{
    const float friction = 0.5f;
    for (const float slope : { 0.0f, 0.3f, 0.49f, 0.51f, 0.8f })
    {
        CAPTURE(slope);
        Block t(friction, slope);
        const Vec3 start = t.points[0]->position();
        const int steps = 4000;
        t.run(steps);
        const float time = steps * sTimeStep;
        const Vec3 movement = t.points[0]->position() - start;

        if (slope < friction) CHECK(movement.norm() < 1e-6f); // nothing creeps
        else
        {
            const float angle = std::atan(slope);
            const float acceleration = sGravity * (std::sin(angle) - friction * std::cos(angle));
            CHECK(-movement.dot(t.uphill) == doctest::Approx(0.5f * acceleration * time * time).epsilon(0.01));
            CHECK(std::abs(t.sim.ground().distance(t.points[0]->position())) < 1e-5f);
        }
    }
}

TEST_CASE("a sliding body stops after the distance of the theory, whatever its weight is")
{
    for (const float mass : { 0.1f, 2.0f })
    {
        Block t(0.4f);
        for (MassPoint3D* point : t.points) point->setMass(mass);
        t.setVelocity(Vec3(0, 0, 0.01f));
        t.run(3000);
        CHECK(t.points[0]->velocity().norm() == 0.0f);
        CHECK(t.points[0]->position().z() == doctest::Approx(0.01f * 0.01f / (2.0f * 0.4f * sGravity)).epsilon(0.01));
    }
}

TEST_CASE("without friction, a body slides on")
{
    Block t(0.0f);
    t.setVelocity(Vec3(0, 0, 0.01f));
    t.run(1000);
    CHECK(t.points[0]->velocity().z() == doctest::Approx(0.01f));
}

TEST_CASE("the ground doesn't hold a body that is lifted")
{
    Block t(0.8f);
    t.run(10);
    t.sim.setGravity(Vec3(0.001f, 0.001f, 0));
    t.run(100);
    CHECK(t.points[0]->position().x() == doctest::Approx(t.points[0]->position().y()).epsilon(0.001));
    CHECK(t.points[0]->position().y() > 0.01f);
}

TEST_CASE("the ground never adds energy")
{
    std::mt19937 generator(5);
    std::uniform_real_distribution<float> random(-1.0f, 1.0f);
    Ground ground;
    ground.setNormal(Vec3(0.3f, 1, -0.2f));
    ground.setHeight(0.1f);
    for (int i = 0; i < 2000; ++i)
    {
        const Vec3 velocity(random(generator), random(generator), random(generator));
        const Vec3 oldPosition(random(generator), random(generator), random(generator));
        Vec3 position = oldPosition + velocity * sTimeStep;
        Vec3 newVelocity = velocity;
        const bool touches = ground.collide(oldPosition, position, newVelocity, sTimeStep);
        CHECK(newVelocity.norm() <= velocity.norm() * 1.00001f);
        CHECK(ground.distance(position) > -1e-5f);
        if (!touches) CHECK(newVelocity == velocity);
        else CHECK(newVelocity.dot(velocity) >= -1e-6f); // friction doesn't reverse a movement
    }
}

TEST_CASE("a creature stands on its legs without creeping")
{
    Insect insect;
    for (int i = 0; i < 300; ++i) insect.body.update();
    const Vec3 start = insect.center();
    int feet = 0;
    for (const MassPoint* point : insect.springs.massPoints())
    {
        CHECK(insect.springs.ground().distance(point->position()) > -1e-5f);
        if (insect.springs.ground().distance(point->position()) < 1e-4f) ++feet;
    }
    INFO("height " << start.y() << ", points on the ground " << feet);
    CHECK(insect.trunk->massPoint(2)->position().y() > 0.02f);
    CHECK(feet >= 3);

    for (int i = 0; i < 600; ++i) insect.body.update();
    CHECK((insect.center() - start).norm() < 1e-4f);
}

TEST_CASE("creatures need friction to get ahead")
{
    // a tripod gait, as insects have
    const auto walk = [](float pFriction)
    {
        Insect insect(pFriction, 0.0f);
        for (int i = 0; i < 100; ++i) insect.body.update();
        const Vec3 start = insect.center();
        const int duration = 40;
        std::vector<Vec3> restAngles;
        for (BodySegment* leg : insect.legs) restAngles.push_back(dynamic_cast<AngleSpring*>(leg->spring(0))->restAngles());
        for (int i = 0; i < 10 * duration; ++i)
        {
            for (size_t lI = 0; lI < insect.legs.size(); ++lI)
            {
                // two groups of three legs: one pushes while the other one is lifted
                const bool group = (lI == 0 || lI == 3 || lI == 4);
                const float phase = 2.0f * 3.14159265f * i / duration + (group ? 0.0f : 3.14159265f);
                const float side = lI % 2 == 0 ? 1.0f : -1.0f;
                dynamic_cast<AngleSpring*>(insect.legs[lI]->spring(0))->setRestAngles(restAngles[lI] + Vec3(0.3f * std::cos(phase), side * 0.3f * std::sin(phase), 0));
            }
            insect.body.update();
        }
        const Vec3 movement = insect.center() - start;
        return Vec3(movement.x(), 0, movement.z()).norm();
    };

    const float withFriction = walk(0.8f);
    const float withoutFriction = walk(0.0f);
    INFO("with friction " << withFriction << ", without " << withoutFriction);
    CHECK(withFriction > 0.03f);
    CHECK(withoutFriction < 1e-3f);
}

} // TEST_SUITE
