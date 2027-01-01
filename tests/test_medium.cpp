/** \file test_medium.cpp
*   The physical medium, compared with the results of resistive force theory.
*/

#include "doctest.h"
#include "spring_test_tools.h"
#include "dab_pl_serialize_tools.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_neural_simulation.h"

#include <cmath>
#include <fstream>
#include <random>
#include <string>
#include <vector>

using namespace dab::pl;
using namespace spring_test;

namespace
{

const float sDrag = 2.0f;
const float sRatio = 3.0f;
const float sPi = 3.14159265f;

/// Springs in the physical medium.
struct MediumSimulation : public TestSimulation
{
    MediumSimulation()
    {
        sim.setMedium(Medium::Physical);
        sim.setDrag(sDrag);
        sim.setDragRatio(sRatio);
    }

    /// A straight rod made of several springs. Its velocity changes evenly from one end to the other.
    std::vector<MassPoint3D*> addRod(const Vec3& pStart, const Vec3& pEnd, const Vec3& pStartVelocity, const Vec3& pEndVelocity, int pSpringCount, bool pReversed = false)
    {
        std::vector<MassPoint3D*> points;
        for (int i = 0; i <= pSpringCount; ++i)
        {
            const float t = static_cast<float>(i) / pSpringCount;
            points.push_back(new MassPoint3D(sMass, pStart + (pEnd - pStart) * t));
            points.back()->setVelocity(pStartVelocity + (pEndVelocity - pStartVelocity) * t);
        }
        for (int i = 0; i < pSpringCount; ++i)
        {
            if (pReversed) addAngled(points[i + 1], points[i], 0.0f, 0.0f, (pEnd - pStart).norm() / pSpringCount);
            else addAngled(points[i], points[i + 1], 0.0f, 0.0f, (pEnd - pStart).norm() / pSpringCount);
        }
        return points;
    }

    Vec3 force() const
    {
        Vec3 sum = Vec3::Zero();
        for (const MassPoint3D* point : sim.massPoints()) sum += point->force();
        return sum;
    }

    Vec3 torque() const
    {
        Vec3 sum = Vec3::Zero();
        for (const MassPoint3D* point : sim.massPoints()) sum += point->position().cross(point->force());
        return sum;
    }

    float power() const
    {
        float sum = 0.0f;
        for (const MassPoint3D* point : sim.massPoints()) sum += point->force().dot(point->velocity());
        for (const AngleSpring3D* spring : sim.angleSprings()) sum += spring->rollTorque() * spring->rollSpeed();
        return sum;
    }
};

/// A free chain of angle springs in the global simulation, which bends like a wave. All values are restored at the end.
struct Swimmer
{
    explicit Swimmer(float pDrag = 3.0f)
    {
        body.removeBodySegments();
        springs.setMedium(Medium::Physical);
        springs.setDrag(pDrag);
        BodySegment::configureSpringType(SpringType::Angled);
        segment = new BodySegment("swimmer", Vec3::Zero(), Vec3(0.03f, 0, 0), 1, 1);
        BodySegment::configureSpringType(SpringType::Directed);
        for (int i = 0; i < 7; ++i) segment->extend(Vec3(0.03f, 0, 0));
        segment->setSpringDirStiffness(-1, 1.0f);
    }

    ~Swimmer()
    {
        body.removeBodySegments();
        body.setSpringSimStepSize(stepSize);
        body.setSpringSimStepCount(stepCount);
        springs.setMedium(Medium::Original);
        springs.setDrag(drag);
        springs.setDragRatio(ratio);
    }

    Vec3 center() const
    {
        Vec3 sum = Vec3::Zero();
        for (const MassPoint* point : springs.massPoints()) sum += point->position();
        return sum / static_cast<float>(springs.massPoints().size());
    }

    /// Distance for each wave towards the root. pWave is 1: from root to tip, -1: from tip to root, 0: to and fro.
    float swim(int pWave, int pWaveCount = 6)
    {
        const int duration = 60;
        Vec3 start = Vec3::Zero();
        Vec3 heading = Vec3::Zero();
        for (int i = 0; i < duration * (pWaveCount + 2); ++i)
        {
            if (i == 2 * duration) start = center(); // the first waves depend on the start
            for (int sI = 1; sI < 8; ++sI)
            {
                const float time = 2.0f * sPi * i / duration;
                const float place = 2.0f * sPi * sI / 8.0f;
                const float angle = 0.6f * (pWave == 0 ? std::sin(time) * std::cos(place) : std::sin(time - pWave * place));
                segment->setDir(sI, Vec3(std::cos(angle), std::sin(angle), 0));
            }
            body.update();
            if (i >= 2 * duration) heading += segment->massPoint(0)->position() - segment->massPoint(8)->position();
        }
        // only whole waves count, because the centre also moves to and fro
        return (center() - start).dot(heading.normalized()) / pWaveCount;
    }

    BodySimulation& body = BodySimulation::get();
    SpringSimulation& springs = SpringSimulation::get();
    const float stepSize = body.springStepSize();
    const int stepCount = body.springStepCount();
    const float drag = springs.drag();
    const float ratio = springs.dragRatio();
    BodySegment* segment;
};

} // namespace

TEST_SUITE("physical medium")
{

TEST_CASE("the original medium is the default")
{
    SpringSimulation3D sim;
    CHECK(sim.medium() == Medium::Original);
    CHECK(sim.dragRatio() == 2.0f);
}

TEST_CASE("drag and torque of a rod, however it is divided")
{
    const float length = 0.6f;
    for (int springCount : { 1, 2, 7 })
    {
        for (bool reversed : { false, true })
        {
            CAPTURE(springCount);
            CAPTURE(reversed);
            {
                // oblique movement
                MediumSimulation t;
                t.addRod(Vec3(-length / 2, 0, 0), Vec3(length / 2, 0, 0), Vec3(0.5f, 0.3f, -0.2f), Vec3(0.5f, 0.3f, -0.2f), springCount, reversed);
                t.sim.updateMedium();
                CHECK((t.force() - Vec3(-0.5f, -0.3f * sRatio, 0.2f * sRatio) * sDrag * length).norm() < 1e-5f);
                CHECK(t.torque().norm() < 1e-5f);
            }
            {
                // turning around the centre with a speed of 1.5
                MediumSimulation t;
                t.addRod(Vec3(-length / 2, 0, 0), Vec3(length / 2, 0, 0), Vec3(0, -1.5f * length / 2, 0), Vec3(0, 1.5f * length / 2, 0), springCount, reversed);
                t.sim.updateMedium();
                CHECK(t.force().norm() < 1e-5f);
                CHECK((t.torque() - Vec3(0, 0, -1.5f * sDrag * sRatio * length * length * length / 12)).norm() < 1e-5f);
            }
        }
    }
}

TEST_CASE("the medium never adds energy")
{
    std::mt19937 generator(3);
    std::uniform_real_distribution<float> random(-1.0f, 1.0f);
    const auto vector = [&] { return Vec3(random(generator), random(generator), random(generator)); };

    for (int i = 0; i < 300; ++i)
    {
        MediumSimulation t;
        MassPoint3D* point = new MassPoint3D(sMass, vector());
        point->setVelocity(vector());
        for (int sI = 0; sI < 5; ++sI)
        {
            MassPoint3D* next = new MassPoint3D(sMass, point->position() + vector() * 0.1f);
            next->setVelocity(vector());
            t.addAngled(point, next, 0.0f)->setRollSpeed(random(generator));
            if (sI != 2) point = next; // a branch
        }
        t.sim.updateMedium();
        CHECK(t.power() < 0.0f);
    }
}

TEST_CASE("a sinking rod reaches the speed of the theory")
{
    // At an angle of 45 degrees, it also drifts to the side. One spring only, because a longer chain bends a little.
    const Vec3 directions[] = { Vec3(1, 0, 0), Vec3(0, 1, 0), Vec3(1, 1, 0).normalized() };
    for (const Vec3& direction : directions)
    {
        MediumSimulation t;
        const float length = 0.12f;
        const std::vector<MassPoint3D*> points = t.addRod(Vec3::Zero(), direction * length, Vec3::Zero(), Vec3::Zero(), 1);
        t.sim.setGravity(Vec3(0, -0.002f, 0));
        for (int i = 0; i < 4000; ++i) t.step();

        const Vec3 weight = Vec3(0, -0.002f, 0) * sMass * 2;
        const Vec3 along = direction * direction.dot(weight);
        const Vec3 speed = (along + (weight - along) / sRatio) / (sDrag * length);
        for (const MassPoint3D* point : points) CHECK((point->velocity() - speed).norm() < 0.01f * speed.norm());
    }
}

TEST_CASE("heavy and light bodies: gravity is an acceleration")
{
    MediumSimulation t;
    const std::vector<MassPoint3D*> points = t.addRod(Vec3::Zero(), Vec3(1, 0, 0), Vec3::Zero(), Vec3::Zero(), 1);
    points[1]->setMass(5.0f);
    t.sim.setGravity(Vec3(0, -2, 0));
    t.sim.updateGravity();
    CHECK((points[0]->force() - Vec3(0, -2 * sMass, 0)).norm() < 1e-6f);
    CHECK((points[1]->force() - Vec3(0, -10, 0)).norm() < 1e-5f);
}

TEST_CASE("thrust of a wave that runs along a long body")
{
    // y = height * sin(x * k - time), two waves along x, and each point only moves along y
    const float height = 0.1f;
    const int pointCount = 401;
    const float k = 2.0f * sPi;
    MediumSimulation t;
    MassPoint3D* previous = nullptr;
    for (int i = 0; i < pointCount; ++i)
    {
        const float x = 2.0f * i / (pointCount - 1);
        MassPoint3D* point = new MassPoint3D(sMass, Vec3(x, height * std::sin(k * x), 0));
        point->setVelocity(Vec3(0, -height * std::cos(k * x), 0));
        if (previous != nullptr) t.addAngled(previous, point, 0.0f);
        previous = point;
    }
    t.sim.updateMedium();

    // the force on a piece dx, in the theory: (across - along) * velocity * sine of the slope
    double thrust = 0.0;
    const int steps = 100000;
    for (int i = 0; i < steps; ++i)
    {
        const double slope = height * k * std::cos(k * 2.0 * (i + 0.5) / steps);
        thrust -= sDrag * (sRatio - 1.0) * (slope / k) * slope / std::sqrt(1.0 + slope * slope) * 2.0 / steps;
    }
    CHECK(thrust < 0.0); // against the direction of the wave
    CHECK(t.force().x() == doctest::Approx(thrust).epsilon(0.002));
}

TEST_CASE("without the medium, a creature can't move or turn itself")
{
    Swimmer swimmer(0.0f);
    const Vec3 start = swimmer.center();
    float maxMomentum = 0.0f;
    float maxAngularMomentum = 0.0f;
    float maxSpeed = 0.0f;
    for (int i = 0; i < 300; ++i)
    {
        for (int sI = 1; sI < 8; ++sI)
        {
            const float angle = 0.6f * std::sin(0.1f * i - 0.8f * sI);
            swimmer.segment->setDir(sI, Vec3(std::cos(angle), std::sin(angle), 0.3f * std::sin(0.07f * i + sI)));
        }
        swimmer.body.update();

        Vec3 momentum = Vec3::Zero();
        Vec3 angularMomentum = Vec3::Zero();
        for (const MassPoint* point : swimmer.springs.massPoints())
        {
            momentum += point->mass() * point->velocity();
            angularMomentum += point->mass() * (point->position() - start).cross(point->velocity());
            maxSpeed = std::max(maxSpeed, point->velocity().norm());
        }
        for (const AngleSpring* spring : swimmer.springs.angleSprings()) angularMomentum += spring->rollInertia() * spring->rollSpeed() * spring->direction();
        maxMomentum = std::max(maxMomentum, momentum.norm());
        maxAngularMomentum = std::max(maxAngularMomentum, angularMomentum.norm());
    }
    INFO("fastest point " << maxSpeed << ", momentum " << maxMomentum << ", angular momentum " << maxAngularMomentum);
    CHECK(maxSpeed > 1e-4f);
    CHECK(maxMomentum < 0.001f * maxSpeed * sMass * 9);
    CHECK(maxAngularMomentum < 0.01f * maxSpeed * sMass * 9 * 0.12f);
    CHECK((swimmer.center() - start).norm() < 1e-4f);
}

TEST_CASE("swimming needs a wave, and its direction decides where to")
{
    const float forward = Swimmer().swim(1);
    const float backward = Swimmer().swim(-1);
    const float standing = Swimmer().swim(0);
    INFO("distances for each wave: " << forward << " " << backward << " " << standing);
    CHECK(forward > 0.01f); // against the direction of the wave
    CHECK(backward == doctest::Approx(-forward).epsilon(0.03));
    CHECK(std::abs(standing) < 0.02f * forward);

    Swimmer swimmer;
    swimmer.springs.setDragRatio(1.0f); // the same resistance in all directions
    CHECK(std::abs(swimmer.swim(1)) < 0.01f * forward);
}

TEST_CASE("the example creature has learned to swim")
{
    Swimmer restore; // the settings are restored at the end
    restore.body.removeBodySegments();
    std::string file = "bin/data/simulations/physical_worm.json"; // the tests can run in different folders
    for (int i = 0; i < 6 && !std::ifstream(file); ++i) file = "../" + file;
    SerializeTools::get().restoreSimulation(file);
    REQUIRE(restore.springs.medium() == Medium::Physical);
    CHECK(restore.springs.dragRatio() == 2.0f);

    for (int i = 0; i < 66; ++i) restore.body.update();
    const Vec3 start = restore.center();
    for (int i = 0; i < 132; ++i) restore.body.update();
    CHECK((restore.center() - start).norm() > 0.2f); // its length is 0.24

    restore.body.removeBodySegments();
    NeuralSimulation::get().removeNeurons();
}

TEST_CASE("smaller time steps don't change how a creature swims")
{
    const float distance = Swimmer().swim(1);
    Swimmer swimmer;
    swimmer.body.setSpringSimStepSize(swimmer.stepSize / 4);
    swimmer.body.setSpringSimStepCount(swimmer.stepCount * 4);
    CHECK(swimmer.swim(1) == doctest::Approx(distance).epsilon(0.02));
}

} // TEST_SUITE
