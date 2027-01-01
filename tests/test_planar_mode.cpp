/** \file test_planar_mode.cpp
*/

#include "doctest.h"
#include "spring_test_tools.h"

#include <cmath>

using namespace dab::pl;
using namespace spring_test;

namespace
{

/// A flat chain that bends, without coming close to -X. Every third spring is an angled one.
struct FlatCreature : public TestSimulation
{
    explicit FlatCreature(SimulationSpace pSpace)
    {
        sim.setSpace(pSpace);
        sim.setGravity(Vec3(0.0002f, -0.0005f, 0.0f));
        sim.setPropulsionScale(0.1f);
        sim.setViscosityScale(0.1f);

        MassPoint3D* point = new MassPoint3D(0.0f, Vec3::Zero());
        for (int i = 0; i < 6; ++i)
        {
            MassPoint3D* next = new MassPoint3D(sMass, Vec3(sLength * float(i + 1), 0.0f, 0.0f));
            next->setVelocity(Vec3(0.0f, 0.005f * float(i), 0.0f));
            if (i % 3 == 2) addAngled(point, next, 0.15f);
            else add(point, next, Vec3(1.0f, 0.15f, 0.0f).normalized());
            point = next;
        }
    }
};

void
checkFlat(const TestSimulation& pSimulation)
{
    for (const MassPoint3D* point : pSimulation.sim.massPoints())
    {
        CHECK(point->position().z() == 0.0f);
        CHECK(point->velocity().z() == 0.0f);
    }
    for (const Spring3D* spring : pSimulation.springs) CHECK(spring->direction().z() == 0.0f);
}

} // namespace

TEST_SUITE("planar mode")
{

TEST_CASE("the simulation is spatial by default")
{
    SpringSimulation3D sim;
    CHECK(sim.space() == SimulationSpace::Spatial);
}

TEST_CASE("a creature with 3D directions, forces and velocities stays in the plane")
{
    ReferenceCreature creature; // has gravity, velocities and rest directions along z
    creature.sim.setSpace(SimulationSpace::Planar);
    checkFlat(creature);

    for (int i = 0; i < 500; ++i) creature.step();
    checkFlat(creature);
    CHECK(creature.tip->position().norm() < 0.5f);
}

TEST_CASE("positions set from outside are moved into the plane")
{
    FlatCreature creature(SimulationSpace::Planar);
    creature.springs[3]->massPoint2()->setPosition(Vec3(0.1f, 0.1f, 0.5f));
    creature.sim.update();
    checkFlat(creature);
}

TEST_CASE("springs that are added later are moved into the plane")
{
    TestSimulation t;
    t.sim.setSpace(SimulationSpace::Planar);
    DirSpring3D* spring = t.add(new MassPoint3D(1.0f, Vec3(0, 0, 1)), new MassPoint3D(1.0f, Vec3(1, 0, 2)), Vec3(1, 0, 0));

    CHECK(spring->space() == SimulationSpace::Planar);
    CHECK(spring->length() == doctest::Approx(1.0f));
    checkFlat(t);
}

TEST_CASE("a flat creature moves in the same way in both modes")
{
    FlatCreature planar(SimulationSpace::Planar);
    FlatCreature spatial(SimulationSpace::Spatial);

    for (int i = 0; i < 1000; ++i)
    {
        planar.step();
        spatial.step();

        if (i % 100 == 99)
        {
            CAPTURE(i);
            CHECK((planar.springs.back()->massPoint2()->position() - spatial.springs.back()->massPoint2()->position()).norm() < 1e-4f);
        }
    }

    CHECK(std::abs(planar.springs.back()->massPoint2()->position().y()) > 0.01f); // it did move
}

TEST_CASE("the world rest direction does not flip if the previous spring points near -X")
{
    TestSimulation t;
    t.sim.setSpace(SimulationSpace::Planar);
    MassPoint3D* middle = new MassPoint3D(1.0f, Vec3(-1, 0, 0));
    t.add(new MassPoint3D(1.0f, Vec3(0, 0, 0)), middle, Vec3(1, 0, 0));
    DirSpring3D* spring = t.add(middle, new MassPoint3D(1.0f, Vec3(-2, 0, 0)), Vec3(0, 1, 0));

    // a left turn from -X is always -Y
    for (float y : { 0.01f, 1e-4f, 1e-6f, 0.0f, -0.0f, -1e-6f, -1e-4f, -0.01f })
    {
        CAPTURE(y);
        middle->setPosition(Vec3(-1.0f, y, 0.0f));
        t.sim.update();
        CHECK((spring->worldRestDir() - Vec3(0, -1, 0)).norm() < 0.02f);
    }
}

TEST_CASE("a rest direction along z means straight on")
{
    TestSimulation t;
    t.sim.setSpace(SimulationSpace::Planar);
    DirSpring3D* spring = t.add(new MassPoint3D(1.0f, Vec3(0, 0, 0)), new MassPoint3D(1.0f, Vec3(1, 0, 0)), Vec3(0, 0, 1));

    CHECK((spring->worldRestDir() - Vec3(1, 0, 0)).norm() < 1e-6f);
}

TEST_CASE("mass points that end up at the same position are separated within the plane")
{
    TestSimulation t;
    DirSpring3D* spring = t.add(new MassPoint3D(1.0f, Vec3(1, 1, 0)), new MassPoint3D(1.0f, Vec3(1, 1, 5)), Vec3(1, 0, 0));
    t.sim.setSpace(SimulationSpace::Planar);

    CHECK(spring->length() > 0.0f);
    checkFlat(t);
}

TEST_CASE("after switching back to 3D, the creature can leave the plane again")
{
    ReferenceCreature creature;
    creature.sim.setSpace(SimulationSpace::Planar);
    for (int i = 0; i < 100; ++i) creature.step();
    creature.sim.setSpace(SimulationSpace::Spatial);
    for (int i = 0; i < 100; ++i) creature.step();

    CHECK(std::abs(creature.tip->position().z()) > 0.001f);
}

}
