/** \file test_boundary_friction.cpp
*   Boundaries with friction, compared with the ground and with Coulomb's law.
*/

#include "doctest.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_contact_listener.h"
#include "dab_pl_sim_mass_point.h"
#include "dab_pl_sim_spring_simulation.h"

#include <cmath>
#include <vector>

using namespace dab::pl;

namespace
{

typedef Vectorf<2> Vec2;
typedef Vectorf<3> Vec3;

const float sGravity = 0.001f;

/// Each step consists of two time steps of 0.05, with half of the forces.
const float sAcceleration = 0.5f * sGravity;

/// A box from -0.5 to 0.5 with friction, without any medium. All settings are reset after each test.
struct BoxWorld
{
    explicit BoxWorld(float pFriction)
    {
        clear();
        springs.setMedium(Medium::Physical);
        springs.setDrag(0.0f);
        springs.setGravity(Vec3(0.0f, -sGravity, 0.0f));
        Boundary room("box", { Vec2(-0.5f, -0.5f), Vec2(0.5f, -0.5f), Vec2(0.5f, 0.5f), Vec2(-0.5f, 0.5f) });
        room.setDepth(-0.5f, 0.5f);
        room.setFriction(pFriction);
        box = body.addBoundary(room);
    }

    ~BoxWorld() { clear(); }

    void clear()
    {
        body.removeBodySegments();
        body.removeBoundaries();
    }

    /// A stick along z that can't roll away.
    void addStick(const Vec3& pPosition, const Vec3& pVelocity = Vec3::Zero())
    {
        BodySegment::configureSpringType(SpringType::Angled);
        stick = new BodySegment("stick", pPosition, Vec3(0.0f, 0.0f, 0.03f), 1.0f, 1.0f);
        for (int i = 0; i < 2; ++i) stick->massPoint(i)->setVelocity(pVelocity);
        body.addBoundaryAssignment("box");
    }

    void setGravity(const Vec3& pDirection) { springs.setGravity(pDirection * sGravity); }
    void run(int pSteps) { for (int i = 0; i < pSteps; ++i) body.updateSprings(); }
    Vec3 position() const { return stick->massPoint(0)->position(); }
    Vec3 velocity() const { return stick->massPoint(0)->velocity(); }

    BodySimulation& body = BodySimulation::get();
    SpringSimulation& springs = SpringSimulation::get();
    Boundary* box;
    BodySegment* stick = nullptr;
};

} // namespace

TEST_SUITE("boundary friction")
{

TEST_CASE("there is none by default")
{
    Boundary boundary("a", { Vec2(0, 0), Vec2(1, 0), Vec2(1, 1) });
    CHECK(boundary.friction() == 0.0f);
    CHECK(!boundary.rubs());
    boundary.setFriction(0.5f);
    CHECK(boundary.rubs());
    boundary.setCollisionActive(false);
    CHECK(!boundary.rubs());
    boundary.setCollisionActive(true);
    boundary.setActive(false);
    CHECK(!boundary.rubs());
    boundary.setFriction(-1.0f);
    CHECK(boundary.friction() == 0.0f);
}

TEST_CASE("a body slides on the floor exactly as on the ground")
{
    const auto slide = [](bool pGround)
    {
        BoxWorld world(0.4f);
        world.box->setActive(!pGround);
        world.springs.ground().setActive(pGround);
        world.springs.ground().setHeight(-0.5f);
        world.springs.ground().setFriction(0.4f);
        world.addStick(Vec3(0.0f, -0.5f, 0.0f), Vec3(0.01f, 0.0f, 0.002f));
        world.run(3000);
        CHECK(world.velocity().norm() == 0.0f);
        return world.position();
    };
    const Vec3 position = slide(false);
    const float speed = Vec3(0.01f, 0.0f, 0.002f).norm();
    const float distance = speed * speed / (2.0f * 0.4f * sAcceleration);
    CHECK(Vec2(position.x(), position.z()).norm() / distance == doctest::Approx(1.0f).epsilon(0.01));
    CHECK((slide(true) - position).norm() < 1e-4f);
}

TEST_CASE("all sides of the box have friction")
{
    // gravity presses the stick against one side, and pulls it along this side
    for (const float pull : { 0.4f, 0.6f })
    {
        CAPTURE(pull);
        const std::vector<Vec3> sides = { Vec3(1, 0, 0), Vec3(-1, 0, 0), Vec3(0, 1, 0), Vec3(0, -1, 0), Vec3(0, 0, 1), Vec3(0, 0, -1) };
        for (size_t sI = 0; sI < sides.size(); ++sI)
        {
            CAPTURE(sI);
            BoxWorld world(0.5f);
            const Vec3 along = sI < 2 ? Vec3(0, 1, 0) : Vec3(1, 0, 0);
            world.addStick(Vec3(0.0f, 0.0f, -0.015f));
            world.setGravity(sides[sI]);
            world.run(1500); // falls to this side
            REQUIRE(world.stick->massPoint(1)->position().dot(sides[sI]) == doctest::Approx(sI == 5 ? 0.47f : 0.5f).epsilon(0.02));

            const Vec3 start = world.position();
            world.setGravity(sides[sI] + pull * along);
            world.run(200);
            const float distance = (world.position() - start).dot(along);
            if (sI >= 4) continue; // standing on its end, it can also tip over. It only has to stay inside.
            if (pull < 0.5f) CHECK(std::abs(distance) < 1e-5f); // nothing creeps
            else CHECK(distance / (0.5f * (pull - 0.5f) * sAcceleration * 20.0f * 20.0f) == doctest::Approx(1.0f).epsilon(0.02));
        }
    }
}

TEST_CASE("a corner stops a body in both directions")
{
    for (const bool clockwise : { false, true })
    {
        CAPTURE(clockwise);
        BoxWorld world(0.2f);
        if (clockwise) world.box->setVertices({ Vec2(-0.5f, 0.5f), Vec2(0.5f, 0.5f), Vec2(0.5f, -0.5f), Vec2(-0.5f, -0.5f) });
        world.addStick(Vec3(0.45f, -0.45f, 0.0f), Vec3(0.02f, -0.02f, 0.0f));
        world.setGravity(Vec3(1.0f, -1.0f, 0.0f));
        world.run(500);
        CHECK(world.position().x() == doctest::Approx(0.5f));
        CHECK(world.position().y() == doctest::Approx(-0.5f));
        CHECK(world.velocity().norm() < 1e-6f);

        // nothing holds it back when it is pulled away
        world.setGravity(Vec3(-1.0f, 1.0f, 0.0f));
        world.run(200);
        CHECK(world.position().x() < 0.48f);
        CHECK(world.position().y() > -0.48f);
    }
}

TEST_CASE("a body stands on an obstacle, and falls down beside it")
{
    for (const float x : { 0.0f, 0.2f })
    {
        BoxWorld world(0.8f);
        Boundary block("block", { Vec2(-0.1f, -0.5f), Vec2(0.1f, -0.5f), Vec2(0.1f, -0.2f), Vec2(-0.1f, -0.2f) });
        block.setOuterBoundary(false);
        block.setFriction(0.8f);
        world.body.addBoundary(block);
        world.addStick(Vec3(x, 0.0f, 0.0f));
        world.body.addBoundaryAssignment("block");
        world.run(1000);
        CHECK(world.position().y() == doctest::Approx(x == 0.0f ? -0.2f : -0.5f));
        CHECK(world.velocity().norm() == 0.0f);
    }
}

TEST_CASE("touching is measured and reported")
{
    struct Listener : public ContactListener
    {
        void onCollision(const BodySegment&, unsigned int, const Boundary& pBoundary, const Vec3& pPosition) override
        {
            ++count;
            CHECK(pBoundary.name() == "box");
            CHECK(pPosition.y() == doctest::Approx(-0.5f));
        }
        void onRepulsion(const BodySegment&, unsigned int, const Boundary&, const Vec3&, const Vec3&) override {}
        int count = 0;
    };

    BoxWorld world(0.8f);
    Listener listener;
    world.body.setContactListener(&listener);
    world.addStick(Vec3(0.0f, -0.49f, 0.0f));
    world.run(10);
    CHECK(listener.count == 0);
    world.run(200);
    listener.count = 0;
    world.run(10);
    CHECK(listener.count == 20); // two points, once in each step
    world.body.update();
    CHECK(world.stick->massPoint(0)->touch() == 1.0f);
    world.body.setContactListener(nullptr);
}

TEST_CASE("only assigned segments are affected, and fixed points stay where they are")
{
    BoxWorld world(0.8f);
    world.addStick(Vec3(0.0f, -0.49f, 0.0f));
    BodySegment* other = new BodySegment("other", Vec3(0.2f, -0.49f, 0.0f), Vec3(0.0f, 0.0f, 0.03f), 1.0f, 1.0f);
    world.run(500);
    CHECK(world.position().y() == doctest::Approx(-0.5f));
    CHECK(other->massPoint(0)->position().y() < -0.6f);

    // a fixed point inside the box doesn't fall
    world.stick->massPoint(0)->setMass(0.0f);
    world.stick->massPoint(0)->setPosition(Vec3(0.0f, 0.1f, 0.0f));
    world.stick->massPoint(1)->setPosition(Vec3(0.0f, 0.1f, 0.03f));
    world.run(100);
    CHECK(world.position() == Vec3(0.0f, 0.1f, 0.0f));
}

} // TEST_SUITE
