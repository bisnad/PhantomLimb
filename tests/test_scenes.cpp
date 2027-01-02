/** \file test_scenes.cpp
*   The simulations for the stage.
*/

#include "doctest.h"
#include "dab_pl_creature_settings.h"
#include "dab_pl_evo_creature.h"
#include "dab_pl_evo_walker_builder.h"
#include "dab_pl_scene.h"
#include "dab_pl_scene_flock_forks.h"
#include "dab_pl_scene_flock_poles.h"
#include "dab_pl_scene_hair.h"
#include "dab_pl_scene_hand.h"
#include "dab_pl_scene_humanoid.h"
#include "dab_pl_scene_jelly.h"
#include "dab_pl_scene_letters.h"
#include "dab_pl_scene_monster.h"
#include "dab_pl_scene_pole_dance.h"
#include "dab_pl_scene_rain.h"
#include "dab_pl_scene_settings.h"
#include "dab_pl_scene_small_strings.h"
#include "dab_pl_scene_strings.h"
#include "dab_pl_scene_walker.h"
#include "dab_pl_serialize_exception.h"
#include "dab_pl_serialize_tools.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_length_motor.h"
#include "dab_pl_sim_mass_point.h"
#include "dab_pl_sim_neural_simulation.h"
#include "dab_pl_sim_skeleton.h"
#include "dab_pl_sim_skeleton_attachment.h"
#include "dab_pl_sim_spring_simulation.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <memory>
#include <random>
#include <vector>

using namespace dab;
using namespace dab::pl;

namespace
{

using Vec3 = Vectorf<3>;

/// The simulation is empty before and after each test.
struct SceneWorld
{
    SceneWorld()
    {
        clear();
        for (int i = 0; i < 6 && !std::ifstream(folder + "/creatures/poles/pole.json"); ++i) folder = "../" + folder; // the tests can run in different folders
    }

    ~SceneWorld() { clear(); }

    void clear()
    {
        body.removeSkeletons();
        body.removeBodySegments();
        body.removeBoundaries();
        NeuralSimulation::get().removeNeurons();
        CreatureSettingsManager::get().clear();
    }

    void run(int pSteps) { for (int i = 0; i < pSteps; ++i) body.update(); }

    const MassPoint& first(int pCreature) const { return *body.bodySegment(Scene::segmentName(pCreature, 0))->massPoint(0); }
    const MassPoint& last(int pCreature) const { return *body.bodySegment(Scene::segmentName(pCreature, 2))->springs().back()->massPoint2(); }

    /// Positions of the middle segment.
    std::vector<Vec3> shape(int pCreature) const
    {
        const BodySegment* segment = body.bodySegment(Scene::segmentName(pCreature, 1));
        std::vector<Vec3> result;
        for (unsigned int i = 0; i <= segment->springs().size(); ++i) result.push_back(segment->massPoint(i)->position());
        return result;
    }

    /// The largest movement of one of the points.
    float movement(int pCreature, const std::vector<Vec3>& pShape) const
    {
        const std::vector<Vec3> current = shape(pCreature);
        float result = 0.0f;
        for (size_t i = 0; i < current.size(); ++i) result = std::max(result, (current[i] - pShape[i]).norm());
        return result;
    }

    /// A dancer on the front half of the stage, with the head at the top. Arms are horizontal.
    void dance(float pX)
    {
        SkeletonTrackData data;
        data.mValid = true;
        const auto set = [&](SkeletonJoint joint, float x, float y) { data.position(joint) = Vec3(pX + x, y, 0.0f); };
        set(SkeletonJoint::Torso, 0.0f, 0.8f);
        set(SkeletonJoint::Neck, 0.0f, 0.5f);
        set(SkeletonJoint::Head, 0.0f, 0.35f);
        for (float side : { -1.0f, 1.0f })
        {
            const bool left = side < 0.0f;
            set(left ? SkeletonJoint::LeftShoulder : SkeletonJoint::RightShoulder, 0.1f * side, 0.55f);
            set(left ? SkeletonJoint::LeftElbow : SkeletonJoint::RightElbow, 0.25f * side, 0.55f);
            set(left ? SkeletonJoint::LeftHand : SkeletonJoint::RightHand, 0.4f * side, 0.55f);
            set(left ? SkeletonJoint::LeftHip : SkeletonJoint::RightHip, 0.08f * side, 0.9f);
            set(left ? SkeletonJoint::LeftKnee : SkeletonJoint::RightKnee, 0.1f * side, 1.2f);
            set(left ? SkeletonJoint::LeftFoot : SkeletonJoint::RightFoot, 0.1f * side, 1.5f);
        }
        body.updateSkeleton(data);
    }

    std::string folder = "bin/data";
    BodySimulation& body = BodySimulation::get();
};

} // namespace

TEST_SUITE("scenes")
{

TEST_CASE("all scenes can be built, stay stable, and share the stage")
{
    const auto scenes = Scene::all();
    REQUIRE(!scenes.empty());
    for (const auto& scene : scenes)
    {
        CAPTURE(scene->name());
        SceneWorld world;
        scene->build(world.folder);

        CHECK(world.body.skeletons().size() == 4);
        for (int i = 0; i < 10; ++i)
        {
            const Boundary* boundary = world.body.boundary(Scene::trackBoundaryName(i));
            REQUIRE(boundary != nullptr);
            CHECK(!boundary->active());
        }
        for (const char* name : { "boundary0", "boundary1", "boundary2" }) if (scene->view() == nullptr) CHECK(world.body.boundary(name) != nullptr);

        world.run(200);
        bool inside = true;
        for (const MassPoint* point : SpringSimulation::get().massPoints()) inside = inside && point->position().allFinite() && point->position().norm() < 10.0f;
        CHECK(inside);
    }
}

TEST_CASE("a missing file is reported")
{
    SceneWorld world;
    CHECK_THROWS_AS(StringsScene().build("does_not_exist"), SerializeException);
}

TEST_CASE("strings are fixed at both ends and cross the stage")
{
    SceneWorld world;
    StringsScene().build(world.folder);
    const int count = 2 * 12;
    CHECK(world.body.bodySegments().size() == 3u * count);

    world.run(200);
    for (int i = 0; i < count; ++i)
    {
        CAPTURE(i);
        const float x = i < 12 ? 0.05f + 0.9f * i / 11.0f : 1.05f + 0.9f * (i - 12) / 11.0f;
        for (const MassPoint* end : { &world.first(i), &world.last(i) })
        {
            CHECK(end->mass() == 0.0f);
            CHECK(std::abs(end->position().x() - x) < 0.02f); // the pole in the file is not perfectly straight
        }
        CHECK(world.first(i).position().y() < 0.05f); // the top
        CHECK(world.last(i).position().y() > Scene::height());

        // the points are spread between the ends
        const BodySegment* middle = world.body.bodySegment(Scene::segmentName(i, 1));
        CHECK(middle->springs().back()->massPoint2()->position().y() - middle->massPoint(0)->position().y() > 0.8f);
    }
}

TEST_CASE("strings are straight at the beginning")
{
    SceneWorld world;
    StringsScene().build(world.folder);
    world.run(200);
    for (int i = 0; i < 2 * 12; ++i)
    {
        CAPTURE(i);
        for (const Vec3& point : world.shape(i)) CHECK(std::abs(point.x() - world.first(i).position().x()) < 0.03f);
    }
}

TEST_CASE("strings change gradually from one state to the next")
{
    SceneWorld world;
    StringsScene scene;
    scene.build(world.folder);
    const BodySegment* middle = world.body.bodySegment(Scene::segmentName(3, 1));
    const Boundary* person = world.body.boundary(Scene::trackBoundaryName(0));
    const auto length = [&] { return middle->spring(4)->restLength(); };

    CHECK(scene.stateCount() == 5);
    CHECK(length() == doctest::Approx(0.0f));
    scene.applyState(0, 1, 0.5f);
    CHECK(length() == doctest::Approx(0.0084f));
    CHECK(!person->collisionActive()); // at the end
    scene.applyState(0, 1, 1.0f);
    CHECK(length() == doctest::Approx(0.0168f));
    CHECK(person->collisionActive());
    CHECK(!person->outerBoundary());
    scene.applyState(2, 3, 1.0f);
    CHECK(person->outerBoundary());

    // the whole performance
    scene.applyState(0, 0, 1.0f);
    for (int state = 1; state < scene.stateCount(); ++state)
    {
        CAPTURE(state);
        CHECK(scene.stateName(state) != "");
        const int steps = std::max(1, static_cast<int>(33 * scene.fadeTime(state)));
        for (int step = 1; step <= steps; ++step)
        {
            scene.applyState(state - 1, state, static_cast<float>(step) / steps);
            world.run(1);
        }
        world.run(150);
        bool finite = true;
        for (int i = 0; i < 24; ++i) for (const Vec3& point : world.shape(i)) finite = finite && point.allFinite();
        CHECK(finite);
    }
    for (int i = 0; i < 24; ++i) CHECK(world.shape(i)[9].y() > 1.0f); // they have fallen down

    // from the beginning again
    scene.applyState(4, 0, 1.0f);
    world.run(600);
    for (int i = 0; i < 24; ++i)
    {
        CAPTURE(i);
        for (const Vec3& point : world.shape(i)) CHECK(std::abs(point.x() - world.first(i).position().x()) < 0.03f);
    }
}

TEST_CASE("outlines of persons push the strings in their half aside")
{
    SceneWorld world;
    StringsScene scene;
    scene.build(world.folder);
    scene.applyState(0, 1, 1.0f); // straight strings don't collide
    world.run(200);
    // their motors bend them, but then they stay as they are
    const std::vector<Vec3> front = world.shape(5);
    const std::vector<Vec3> back = world.shape(17);
    world.run(100);
    CHECK(world.movement(5, front) < 1e-3f);

    // from the left to the right across string 5
    Boundary* person = world.body.boundary(Scene::trackBoundaryName(0));
    const float x = world.first(5).position().x();
    person->setActive(true);
    const auto place = [&](float pCenter)
    {
        person->setVertices({ Vectorf<2>(pCenter - 0.1f, 0.3f), Vectorf<2>(pCenter + 0.1f, 0.3f), Vectorf<2>(pCenter + 0.1f, 1.4f), Vectorf<2>(pCenter - 0.1f, 1.4f) });
    };
    for (int step = 0; step <= 200; ++step)
    {
        place(x - 0.12f + 0.001f * step);
        world.run(1);
    }
    CHECK(world.movement(5, front) > 0.1f);
    CHECK(world.movement(17, back) < 1e-3f); // the other half belongs to trackBoundary5
    for (const Vec3& point : world.shape(5))
    {
        // not inside of the person
        CHECK(!(std::abs(point.x() - (x + 0.08f)) < 0.09f && point.y() > 0.31f && point.y() < 1.39f));
    }

    // they come back
    person->setActive(false);
    world.run(300);
    CHECK(world.movement(5, front) < 0.01f);
}

TEST_CASE("hair stands on the floor, and grows upwards")
{
    SceneWorld world;
    HairScene().build(world.folder);
    CHECK(world.body.bodySegments().size() == 3u * 15);

    world.run(1500);
    for (int i = 0; i < 15; ++i)
    {
        CAPTURE(i);
        CHECK(world.first(i).mass() == 0.0f);
        const std::vector<Vec3> hair = world.shape(i);
        CHECK(hair.front().y() > 1.5f); // at the floor
        CHECK(hair.back().y() < 1.2f); // y points downwards
        CHECK(hair.front().y() < Scene::height() + 0.1f); // pulled down by the anchor
        for (size_t pI = 1; pI < hair.size(); ++pI)
        {
            const Vec3& point = hair[pI];
            CHECK(point.y() < Scene::height() + 0.01f);
            CHECK(point.x() > -0.01f);
            CHECK(point.x() < 1.3f);
        }
    }

    // a shorter maximum length lets it shrink, as with the slider of the original software
    const float top = world.shape(7).back().y();
    for (MotorNeuron* motor : world.body.bodySegment(Scene::segmentName(7, 1))->motorNeurons())
    {
        if (LengthMotor* length = dynamic_cast<LengthMotor*>(motor)) length->setMaxLength(0.0437f);
    }
    world.run(1500);
    CHECK(world.shape(7).back().y() > top + 0.2f);
}

TEST_CASE("persons push hair aside")
{
    SceneWorld world;
    HairScene().build(world.folder);
    world.run(1500);

    Boundary* person = world.body.boundary(Scene::trackBoundaryName(0));
    person->setActive(true);
    for (int step = 0; step <= 300; ++step)
    {
        const float x = -0.15f + 0.002f * step; // up to the middle
        person->setVertices({ Vectorf<2>(x - 0.1f, 0.5f), Vectorf<2>(x + 0.1f, 0.5f), Vectorf<2>(x + 0.1f, 1.59f), Vectorf<2>(x - 0.1f, 1.59f) });
        world.run(1);
    }
    for (int i = 0; i < 15; ++i)
    {
        CAPTURE(i);
        for (const Vec3& point : world.shape(i))
        {
            CAPTURE(point.x());
            CAPTURE(point.y());
            CHECK(point.allFinite());
            // hair that grows on the other side is under tension, and sinks in a little between the collisions
            CHECK(!(std::abs(point.x() - 0.45f) < 0.07f && point.y() > 0.53f && point.y() < 1.56f));
        }
    }
}

TEST_CASE("a creature swims, and becomes the hand of a dancer")
{
    SceneWorld world;
    HandScene scene;
    scene.build(world.folder);
    REQUIRE(scene.stateCount() == 4);
    CHECK(world.body.bodySegments().size() == 7);
    CHECK(scene.segmentAlpha(Scene::segmentName(0, 0), 0) == 0.0f);
    CHECK(scene.segmentAlpha(Scene::segmentName(0, 1), 0) == 1.0f);

    const auto root = [&](int pFinger) { return world.body.bodySegment(Scene::segmentName(0, pFinger))->massPoint(0)->position(); };
    const auto tip = [&](int pFinger) { return world.body.bodySegment(Scene::segmentName(0, pFinger))->springs().back()->massPoint2()->position(); };
    const auto run = [&](int pSteps)
    {
        for (int step = 0; step < pSteps; ++step)
        {
            world.dance(0.5f);
            world.run(1);
        }
    };
    const auto fade = [&](int pFrom, int pTo)
    {
        const int steps = std::max(1, static_cast<int>(33 * scene.fadeTime(pTo)));
        for (int step = 1; step <= steps; ++step)
        {
            scene.applyState(pFrom, pTo, static_cast<float>(step) / steps);
            run(1);
        }
    };

    // swims in the front half
    float path = 0.0f;
    Vec3 last = root(1);
    for (int step = 0; step < 330; ++step)
    {
        run(1);
        path += (root(1) - last).norm();
        last = root(1);
        CHECK(last.x() > 0.0f);
        CHECK(last.x() < 1.0f);
    }
    CHECK(path > 1.0f);
    CHECK(world.body.skeletonAttachments().empty());

    // attached to the hand, without a jump
    float largest = 0.0f;
    const int steps = static_cast<int>(33 * scene.fadeTime(1));
    for (int step = 1; step <= steps; ++step)
    {
        scene.applyState(0, 1, static_cast<float>(step) / steps);
        last = root(1);
        run(1);
        largest = std::max(largest, (root(1) - last).norm());
    }
    CHECK(largest < 0.1f);
    run(33);
    const Vec3 hand = world.body.skeleton(0)->jointPosition(SkeletonJoint::LeftHand);
    const auto checkAttached = [&]
    {
        for (int finger = 1; finger <= HandScene::fingerCount(); ++finger)
        {
            CAPTURE(finger);
            CHECK((root(finger) - hand).norm() < 0.01f);
            CHECK((tip(finger) - hand).norm() < 0.9f);
        }
    };
    checkAttached();

    fade(1, 2);
    run(200);
    checkAttached();
    CHECK(world.body.segmentBoundaries(Scene::segmentName(0, 1)).size() == 2);
    const Vec3 finger = tip(3);
    run(100);
    CHECK((tip(3) - finger).norm() < 0.01f); // stiff

    fade(2, 3);
    run(100);
    checkAttached();
    CHECK(world.body.segmentBoundaries(Scene::segmentName(0, 1)).size() == 1);

    // free again
    fade(3, 0);
    CHECK(world.body.skeletonAttachments().empty());
    CHECK(world.body.segmentBoundaries(Scene::segmentName(0, 1)).size() == 2);
    last = root(1);
    path = 0.0f;
    for (int step = 0; step < 330; ++step)
    {
        run(1);
        path += (root(1) - last).norm();
        last = root(1);
    }
    CHECK(path > 1.0f);
}

TEST_CASE("a humanoid grows, follows a dancer, and moves on its own")
{
    SceneWorld world;
    HumanoidScene scene;
    scene.build(world.folder);
    REQUIRE(scene.stateCount() == 6);
    REQUIRE(world.body.bodySegments().size() == 5);

    const auto point = [&](int pSegment, int pPoint) { return world.body.bodySegment(Scene::segmentName(0, pSegment))->massPoint(pPoint)->position(); };
    const auto run = [&](int pSteps)
    {
        for (int step = 0; step < pSteps; ++step)
        {
            world.dance(0.5f);
            world.run(1);
        }
    };
    const auto fade = [&](int pFrom, int pTo, float pStart = 0.0f, float pEnd = 1.0f)
    {
        const int steps = static_cast<int>(33 * scene.fadeTime(pTo));
        for (int step = static_cast<int>(steps * pStart) + 1; step <= static_cast<int>(steps * pEnd); ++step)
        {
            scene.applyState(pFrom, pTo, static_cast<float>(step) / steps);
            run(1);
        }
    };
    const auto length = [&](int pSegment)
    {
        float result = 0.0f;
        for (const DirSpring* spring : world.body.bodySegment(Scene::segmentName(0, pSegment))->springs()) result += (spring->massPoint2()->position() - spring->massPoint1()->position()).norm();
        return result;
    };

    run(33);
    for (int segment = 0; segment < 5; ++segment) CHECK(length(segment) < 0.02f);

    // first the spine, then arms and legs
    fade(0, 1, 0.0f, 0.43f);
    CHECK(length(0) > 0.2f);
    for (int segment = 1; segment < 5; ++segment) CHECK(length(segment) < 0.03f);
    fade(0, 1, 0.43f, 1.0f);
    run(33);
    CHECK(length(0) == doctest::Approx(0.262f).epsilon(0.05));
    CHECK(length(1) == doctest::Approx(0.252f).epsilon(0.05));
    CHECK(length(4) == doctest::Approx(0.282f).epsilon(0.05));
    CHECK(point(0, 0).y() < point(0, 4).y()); // stands upright: the head is above the hips, and these are above the feet
    CHECK(point(0, 4).y() < point(3, 3).y());
    CHECK(point(0, 4).y() < point(4, 3).y());

    // takes over the posture of the dancer
    fade(1, 2);
    run(33);
    CHECK(world.body.skeletonAttachments().size() == static_cast<size_t>(15));
    const Skeleton& skeleton = *world.body.skeleton(0);
    CHECK((point(0, 0) - skeleton.jointPosition(SkeletonJoint::Head)).norm() < 0.01f);
    CHECK((point(1, 3) - skeleton.jointPosition(SkeletonJoint::LeftHand)).norm() < 0.01f);
    CHECK((point(4, 3) - skeleton.jointPosition(SkeletonJoint::RightFoot)).norm() < 0.01f);

    // evolved movements. Keeps its size, and stays in the front half
    for (int state = 3; state < scene.stateCount(); ++state)
    {
        CAPTURE(state);
        fade(state - 1, state);
        CHECK(world.body.skeletonAttachments().empty());
        run(66);
        float path = 0.0f;
        Vec3 last = point(1, 3) - point(0, 2);
        for (int step = 0; step < 330; ++step)
        {
            run(1);
            const Vec3 hand = point(1, 3) - point(0, 2);
            path += (hand - last).norm();
            last = hand;
            CHECK(point(0, 2).x() > 0.0f);
            CHECK(point(0, 2).x() < 1.0f);
        }
        CHECK(path > (state == 3 ? 1.0f : 0.2f)); // the others move more, but can have slow phases
        CHECK(length(0) == doctest::Approx(0.262f).epsilon(0.1));
    }

    // back to the beginning. Grows again without any joint that points backwards
    fade(5, 0);
    run(33);
    for (int segment = 0; segment < 5; ++segment) CHECK(length(segment) < 0.03f);
    fade(0, 1);
    run(33);
    for (const BodySegment* segment : world.body.bodySegments())
    {
        for (const DirSpring* spring : segment->springs()) CHECK(spring->direction().dot(spring->worldRestDir()) > 0.5f);
    }
}

TEST_CASE("a jellyfish beats its tentacles, breaks, and gathers at a dancer")
{
    SceneWorld world;
    JellyScene scene;
    scene.build(world.folder);
    REQUIRE(scene.stateCount() == 5);
    REQUIRE(world.body.bodySegments().size() == 25);

    const auto spring = [&](int pTentacle, int pSpring) { return world.body.bodySegment(JellyScene::tentacleName(pTentacle))->springs()[pSpring]; };
    const auto run = [&](int pSteps)
    {
        for (int step = 0; step < pSteps; ++step)
        {
            world.dance(0.5f);
            world.run(1);
        }
    };
    const auto fade = [&](int pFrom, int pTo)
    {
        const int steps = static_cast<int>(33 * scene.fadeTime(pTo));
        for (int step = 1; step <= steps; ++step)
        {
            scene.applyState(pFrom, pTo, static_cast<float>(step) / steps);
            run(1);
        }
    };
    /// How far the motors bend each tentacle, and whether everything stays in the front half.
    const auto checkBeat = [&](int pSteps)
    {
        float smallest = 1e6f;
        std::vector<Vec3> low(24, Vec3(9.0f, 9.0f, 9.0f)), high(24, Vec3(-9.0f, -9.0f, -9.0f));
        Vec3 left(9.0f, 9.0f, 9.0f), right(-9.0f, -9.0f, -9.0f);
        for (int step = 0; step < pSteps; ++step)
        {
            run(1);
            for (int i = 0; i < 24; ++i)
            {
                Vec3 bend = Vec3::Zero(); // relative to the spring before
                for (int s = 1; s < 4; ++s) bend += spring(i, s)->restDir();
                low[i] = low[i].cwiseMin(bend);
                high[i] = high[i].cwiseMax(bend);
                left = left.cwiseMin(spring(i, 3)->massPoint2()->position());
                right = right.cwiseMax(spring(i, 3)->massPoint2()->position());
            }
        }
        for (int i = 0; i < 24; ++i) smallest = std::min(smallest, (high[i] - low[i]).norm());
        CHECK(smallest > 0.1f);
        CHECK(left.x() > -0.01f);
        CHECK(right.x() < 1.01f);
    };

    for (int i = 0; i < 24; ++i) CHECK((spring(i, 0)->massPoint1()->position() - Vec3(0.5f, 0.5f, 0.0f)).norm() < 0.3f);
    checkBeat(500);
    CHECK(world.body.bodySegment(JellyScene::spineName())->springs().size() == 8);

    fade(0, 1);
    CHECK(world.body.bodySegments().size() == 24u + JellyScene::spinePartCount());
    CHECK(world.body.segmentBoundaries(JellyScene::spineName(3)).size() == 1);
    CHECK(spring(0, 0)->massPoint1() != spring(4, 0)->massPoint1()); // tentacles of different parts
    CHECK(spring(0, 0)->massPoint1() == spring(3, 0)->massPoint1()); // and of the same one
    checkBeat(500);

    const SkeletonJoint joints[] = { SkeletonJoint::LeftFoot, SkeletonJoint::LeftHand, SkeletonJoint::Head };
    for (int state = 2; state < 5; ++state)
    {
        CAPTURE(state);
        fade(state - 1, state);
        run(33);
        CHECK(world.body.skeletonAttachments().size() == 24);
        const Vec3 joint = world.body.skeleton(0)->jointPosition(joints[state - 2]);
        for (int i = 0; i < 24; ++i) CHECK((spring(i, 1)->massPoint1()->position() - joint).norm() < 0.01f);
    }

    // one jellyfish again
    fade(4, 0);
    CHECK(world.body.skeletonAttachments().empty());
    CHECK(world.body.bodySegments().size() == 25);
    CHECK(world.body.bodySegment(JellyScene::spineName())->springs().size() == 8);
    run(200);
    for (const DirSpring* part : world.body.bodySegment(JellyScene::spineName())->springs()) CHECK(part->length() < 1.3f * part->restLength());
    checkBeat(500);
}

TEST_CASE("small strings begin in the head, fill a person, are pushed away, and swim")
{
    SceneWorld world;
    SmallStringsScene scene;
    scene.build(world.folder);
    REQUIRE(scene.stateCount() == 10);
    const int count = 16;
    REQUIRE(world.body.bodySegments().size() == 3u * count);

    float personX = 0.5f;
    const auto run = [&](int pSteps)
    {
        for (int step = 0; step < pSteps; ++step)
        {
            world.dance(personX);
            std::vector<Vectorf<2>> vertices;
            for (int i = 0; i < 24; ++i) vertices.push_back(Vectorf<2>(personX + 0.1f * std::cos(i * 0.261799f), 1.05f + 0.55f * std::sin(i * 0.261799f)));
            Boundary* person = world.body.boundary(Scene::trackBoundaryName(0));
            person->setVertices(vertices);
            person->setActive(true);
            world.run(1);
        }
    };
    const auto fade = [&](int pFrom, int pTo)
    {
        const int steps = static_cast<int>(33 * scene.fadeTime(pTo));
        for (int step = 1; step <= steps; ++step)
        {
            scene.applyState(pFrom, pTo, static_cast<float>(step) / steps);
            run(1);
        }
    };
    /// Part of the points of the middle segments that are inside of the person.
    const auto inside = [&]
    {
        int points = 0, hits = 0;
        for (int i = 0; i < count; ++i)
        {
            for (const Vec3& point : world.shape(i))
            {
                const float x = (point.x() - personX) / 0.1f, y = (point.y() - 1.05f) / 0.55f;
                ++points;
                if (x * x + y * y < 1.0f) ++hits;
            }
        }
        return static_cast<float>(hits) / points;
    };
    const auto checkPoint = [&]
    {
        const Vec3 head = world.body.skeleton(0)->jointPosition(SkeletonJoint::Head);
        CHECK(world.body.skeletonAttachments().size() == static_cast<size_t>(count));
        float farthest = 0.0f;
        for (int i = 0; i < count; ++i)
        {
            for (const Vec3& point : world.shape(i)) farthest = std::max(farthest, (point - head).norm());
        }
        CHECK(farthest < 0.03f);
    };

    run(66);
    checkPoint();

    // the person moves away from the middle of the strings in some of the states
    const float insideAbove[] = { 0.0f, 0.95f, 0.95f, 0.95f, 0.7f, 0.7f, -1.0f, -1.0f, -1.0f };
    const float insideBelow[] = { 0.0f, 1.01f, 1.01f, 1.01f, 1.01f, 1.01f, 0.05f, 0.05f, 0.1f };
    for (int state = 1; state < 9; ++state)
    {
        CAPTURE(state);
        fade(state - 1, state);
        run(99);
        CHECK(world.body.skeletonAttachments().empty());
        CHECK(inside() > insideAbove[state]);
        CHECK(inside() < insideBelow[state]);
        for (int i = 0; i < count; ++i) CHECK((world.first(i).position() - Vec3(0.4f + 0.2f * i / (count - 1), 1.0f, 0.0f)).norm() < 0.001f);
        if (state == 2 || state == 6 || state == 7)
        {
            personX = 0.65f;
            run(99);
            if (state == 2) CHECK(inside() > 0.8f);
            else CHECK(inside() < 0.05f);
            personX = 0.5f;
            run(99);
        }
    }

    // the creatures leave the place of the strings, and stay whole
    fade(8, 9);
    std::vector<Vec3> starts;
    for (int i = 0; i < count; ++i) starts.push_back(world.shape(i)[9]);
    run(600);
    float way = 0.0f;
    for (int i = 0; i < count; ++i)
    {
        const std::vector<Vec3> shape = world.shape(i);
        way += (shape[9] - starts[i]).norm() / count;
        CHECK(world.movement(i, std::vector<Vec3>(shape.size(), shape[9])) < 0.5f);
    }

    CHECK(way > 0.1f);

    // and come back
    fade(9, 0);
    run(500);
    checkPoint();
    fade(0, 4);
    run(99);
    CHECK(inside() > 0.7f);
}

TEST_CASE_TEMPLATE("flocks wait beside the stage, and cross it after their release", Flock, FlockPolesScene, FlockForksScene)
{
    const int count = 15;
    Flock scene;
    const bool toRight = scene.name() == "flock of poles";
    for (int wait : { 0, 40 }) // seconds
    {
        CAPTURE(wait);
        SceneWorld world;
        scene.build(world.folder);
        REQUIRE(world.body.bodySegments().size() == static_cast<size_t>((toRight ? 3 : 5) * count));

        /// How far x is on the way from the beginning (0) to the other end of the stage.
        const auto way = [&](float pX) { return toRight ? pX : Scene::width() - pX; };
        /// The point that gets closest to the stage during these steps, or farthest onto it.
        const auto run = [&](int pSteps, bool pRelease)
        {
            float farthest = -9.0f;
            for (int step = 1; step <= pSteps; ++step)
            {
                if (pRelease) scene.applyState(0, 1, static_cast<float>(step) / pSteps);
                world.run(1);
                for (const MassPoint* point : SpringSimulation::get().massPoints()) farthest = std::max(farthest, way(point->position().x()));
            }
            return farthest;
        };
        CHECK(run(33 * wait, false) < 0.0f);
        CHECK(run(static_cast<int>(33 * scene.fadeTime(1)), true) < 0.0f);

        std::vector<bool> crossed(count, false);
        int steps = 0, visible = 0; // while they are between both ends of the stage
        for (int step = 0; step < 850; ++step)
        {
            world.run(1);
            for (int i = 0; i < count; ++i)
            {
                const Vec3& root = world.first(i).position();
                if (way(root.x()) > Scene::width()) crossed[i] = true;
                if (crossed[i] || way(root.x()) < 0.0f) continue;
                ++steps;
                if (root.y() > 0.0f && root.y() < Scene::height()) ++visible;
            }
        }
        CHECK(std::count(crossed.begin(), crossed.end(), true) >= count - 4);
        CHECK(visible > 0.6f * steps);

        // and back to the place beside the stage
        scene.applyState(1, 0, 1.0f);
        CHECK(run(200, false) < 0.0f);
    }
}

TEST_CASE("rain falls through the stage, avoids persons, and ends")
{
    SceneWorld world;
    RainScene scene;
    scene.build(world.folder);
    REQUIRE(scene.stateCount() == 3);
    const int count = 40;
    REQUIRE(world.body.bodySegments().size() == 6u * count);

    const auto root = [&](int i) { return world.first(i).position(); };
    Boundary* person = world.body.boundary(Scene::trackBoundaryName(0));
    const auto run = [&](int pSteps)
    {
        int inside = 0;
        for (int step = 0; step < pSteps; ++step)
        {
            std::vector<Vectorf<2>> vertices;
            const float personX = 0.5f + 0.2f * std::sin(0.02f * step);
            for (int i = 0; i < 24; ++i) vertices.push_back(Vectorf<2>(personX + 0.1f * std::cos(i * 0.261799f), 1.05f + 0.5f * std::sin(i * 0.261799f)));
            person->setVertices(vertices);
            person->setActive(true);
            world.run(1);
            for (const MassPoint* point : SpringSimulation::get().massPoints())
            {
                const float x = (point->position().x() - personX) / 0.1f, y = (point->position().y() - 1.05f) / 0.5f;
                if (x * x + y * y < 0.8f) ++inside;
            }
        }
        return static_cast<float>(inside) / pSteps;
    };
    const auto onStage = [&]
    {
        int result = 0;
        for (int i = 0; i < count; ++i)
        {
            if (root(i).x() > -0.01f && root(i).x() < 2.01f && root(i).y() > -0.01f && root(i).y() < 1.61f) ++result;
        }
        return result;
    };
    const auto checkLengths = [&]
    {
        for (const DirSpring* spring : SpringSimulation::get().dirSprings()) CHECK(spring->length() < 0.1f);
    };

    // they look into different directions
    Vec3 average = Vec3::Zero();
    for (int i = 0; i < count; ++i) average += world.body.bodySegment(Scene::segmentName(i, 0))->springs()[0]->direction() / static_cast<float>(count);
    CHECK(average.norm() < 0.5f);

    run(1);
    checkLengths();
    run(330);
    float speed = 0.0f;
    std::vector<Vec3> before;
    for (int i = 0; i < count; ++i) before.push_back(root(i));
    run(33);
    int wrapped = 0;
    for (int i = 0; i < count; ++i)
    {
        const float way = root(i).y() - before[i].y();
        if (way < -0.5f) ++wrapped;
        else speed += way / count;
    }
    const float free = run(330);
    CHECK(speed > 0.08f); // in one second
    CHECK(speed < 0.25f);
    CHECK(wrapped > 0);
    CHECK(free > 5.0f); // points in the person
    CHECK(onStage() == count);
    checkLengths();

    scene.applyState(0, 1, 1.0f);
    run(66);
    CHECK(run(660) < 0.5f);
    CHECK(onStage() == count);
    checkLengths();

    // the last ones fall out of the stage
    scene.applyState(1, 2, 1.0f);
    run(20 * 33);
    for (const MassPoint* point : SpringSimulation::get().massPoints()) CHECK(point->position().y() > Scene::height());

    scene.applyState(2, 0, 1.0f);
    run(33);
    CHECK(onStage() == count);
    checkLengths();
}

TEST_CASE("letters stay in their boxes, move, and become small")
{
    SceneWorld world;
    LettersScene scene;
    scene.build(world.folder);
    REQUIRE(scene.stateCount() == 5);
    const int count = 8;
    REQUIRE(world.body.bodySegments().size() == 8u * count);

    const auto points = [&](int pLetter)
    {
        std::vector<Vec3> result;
        for (int segment = 0; segment < 8; ++segment)
        {
            for (const DirSpring* spring : world.body.bodySegment(Scene::segmentName(pLetter, segment))->springs()) result.push_back(spring->massPoint2()->position());
        }
        return result;
    };
    /// The average height of a letter and how far its points move in a second. Checks that they are in their boxes.
    const auto run = [&](int pSteps)
    {
        float farthest = 0.0f, height = 0.0f, way = 0.0f;
        for (int step = 0; step < pSteps; ++step)
        {
            std::vector<std::vector<Vec3>> before;
            for (int letter = 0; letter < count; ++letter) before.push_back(points(letter));
            world.run(1);
            for (int letter = 0; letter < count; ++letter)
            {
                const std::vector<Vectorf<2>>& box = world.body.boundary(LettersScene::boxName(letter))->vertices();
                const std::vector<Vec3> now = points(letter);
                float low = 9.0f, high = -9.0f;
                for (size_t i = 0; i < now.size(); ++i)
                {
                    farthest = std::max({ farthest, box[0].x() - now[i].x(), now[i].x() - box[2].x(), box[0].y() - now[i].y(), now[i].y() - box[2].y() });
                    low = std::min(low, now[i].y());
                    high = std::max(high, now[i].y());
                    way += 33.0f * (now[i] - before[letter][i]).norm() / (now.size() * count * pSteps);
                }
                height += (high - low) / (count * pSteps);
            }
        }
        CHECK(farthest < 0.04f);
        return std::make_pair(height, way);
    };
    const auto fade = [&](int pFrom, int pTo)
    {
        const int steps = static_cast<int>(33 * scene.fadeTime(pTo));
        for (int step = 1; step <= steps; ++step)
        {
            scene.applyState(pFrom, pTo, static_cast<float>(step) / steps);
            run(1);
        }
    };

    const auto large = run(330);
    CHECK(large.first > 0.15f); // they fill their boxes
    CHECK(large.second > 0.1f);
    CHECK(points(7)[0].y() > 1.2f);
    CHECK(scene.segmentAlpha(Scene::segmentName(7, 3), 0) == 1.0f);
    CHECK(scene.segmentAlpha(Scene::segmentName(6, 3), 0) == 0.0f);

    fade(0, 1);
    CHECK(points(7)[0].y() < 0.65f); // the box took the letter with it
    fade(1, 2);
    CHECK(scene.segmentAlpha(Scene::segmentName(6, 3), 2) == 1.0f);
    fade(2, 3);
    const auto small = run(330);
    CHECK(small.first < 0.06f);
    CHECK(small.second > 0.01f);

    fade(3, 4);
    CHECK(scene.widthScale(4) == 0.0f);
    fade(4, 0);
    run(99);
    CHECK(points(7)[0].y() > 1.2f);
    CHECK(run(200).first > 0.15f);
}

TEST_CASE("the monster is compact, becomes wild, and calms down again")
{
    SceneWorld world;
    MonsterScene scene;
    scene.build(world.folder);
    REQUIRE(scene.stateCount() == 5);
    REQUIRE(world.body.bodySegments().size() == 29);

    /// The average length of the springs. Checks that the creature is on the stage.
    const auto run = [&](int pFrom, int pTo, float pSeconds)
    {
        const std::vector<MassPoint*>& points = SpringSimulation::get().massPoints();
        const int steps = static_cast<int>(33 * pSeconds);
        float length = 0.0f, farthest = 0.0f;
        int count = 0;
        for (int step = 1; step <= steps; ++step)
        {
            if (pFrom != pTo) scene.applyState(pFrom, pTo, static_cast<float>(step) / steps);
            world.run(1);
            for (const MassPoint* point : points)
            {
                const Vec3& position = point->position();
                REQUIRE(position.allFinite());
                farthest = std::max({ farthest, -position.x(), position.x() - Scene::width(), -position.y(), position.y() - Scene::height() });
            }
            for (const BodySegment* segment : world.body.bodySegments())
            {
                for (const DirSpring* spring : segment->springs()) { length += spring->length(); ++count; }
            }
        }
        CHECK(farthest < 0.1f);
        return length / count;
    };

    CHECK(run(0, 0, 10.0f) < 0.15f);
    const Vec3 before = world.first(0).position();
    CHECK(run(0, 0, 2.0f) < 0.15f);
    CHECK((world.first(0).position() - before).norm() > 0.001f); // it moves

    CHECK(scene.widthScale(0) < scene.widthScale(1));
    CHECK(scene.widthScale(1) < scene.widthScale(2));

    run(2, 3, scene.fadeTime(3));
    CHECK(run(3, 3, 15.0f) > 0.2f); // stretched over the stage
    run(3, 0, scene.fadeTime(0));
    run(0, 0, 10.0f);
    CHECK(run(0, 0, 5.0f) < 0.15f);

    run(0, 4, scene.fadeTime(4));
    run(4, 4, 5.0f);
    CHECK(run(4, 4, 5.0f) < 0.1f);
}

const std::vector<SceneSettings::SpecialKey> sSpecialKeys = { { "Speed", SceneSettings::SpecialKey::Type::Number, 2 }, { "Loud", SceneSettings::SpecialKey::Type::Switch } };

/// A scene file with two boundaries and three states. Errors can be added with replacements.
std::string settingsText(const std::string& pOld = "", const std::string& pNew = "")
{
    std::string text = R"({
        "Name": "My Scene", "Type": "strings",
        "SimulationFile": "simulations/softSim2.json",
        "Simulation": { "Damping": 0.2, "SpringStepCount": 4 },
        "Boundaries": [
            { "Name": "box", "Area": [ 0, 0, 2, 1 ], "CollisionActive": false },
            { "Name": "trackBoundary3", "RepulsionAmount": 0.5 } ],
        "Creatures": [ { "File": "creatures/poles/pole.json", "Area": [ 0, 0, 1, 1 ] } ],
        "Segments": [ { "Name": "*", "SpringDamping": 0.1, "Boundaries": [ "box" ] }, { "Name": [ "*_segment1", "x" ], "SpringDamping": 0.2, "SpringDirStiffness": 0.5 } ],
        "CreatureSettings": { "settings1": "creatures/poles/pole.json" },
        "Special": { "Speed": [ 1, 2 ], "Loud": true },
        "States": [
            { "Name": "start" },
            { "Name": "closed", "FadeTime": 2, "Simulation": { "Damping": 0.4 }, "Boundaries": [ { "Name": "box", "CollisionActive": true } ] },
            { "Name": "closed2", "LineWidth": 0.5, "CreatureSettings": "settings1", "Segments": [ { "Name": "*", "SpringDamping": 0.4, "SpringLength": 0.3 } ], "Special": { "Loud": false }, "Simulation": { "SpringStepCount": 10 }, "Boundaries": [ { "Name": "box", "CollisionActive": true } ] } ] })";
    if (!pOld.empty())
    {
        REQUIRE(text.find(pOld) != std::string::npos);
        text.replace(text.find(pOld), pOld.size(), pNew);
    }
    return text;
}

TEST_CASE("settings files of scenes contain states that only mention what is different")
{
    SceneWorld world;
    SpringSimulation& springs = SpringSimulation::get();
    SceneSettings settings;
    settings.deserialize(settingsText(), world.folder, sSpecialKeys);
    CHECK(world.body.boundaries().empty()); // nothing changes before build()
    REQUIRE(settings.states().size() == 3);
    CHECK(settings.states()[1].mName == "closed");
    CHECK(settings.states()[1].mFadeTime == 2.0f);
    REQUIRE(settings.creatures().size() == 1);
    CHECK(settings.creatures()[0].mCount == 1);

    settings.build();
    REQUIRE(world.body.boundary("box") != nullptr);
    const Boundary& box = *world.body.boundary("box");
    CHECK(world.body.boundary("trackBoundary3")->repulsionAmount() == 0.5f);
    CHECK(!world.body.boundary("trackBoundary3")->outerBoundary());
    CHECK(springs.damping() == doctest::Approx(0.2f));
    CHECK(springs.viscosityScale() == doctest::Approx(0.2523f)); // from the simulation file
    CHECK(world.body.springStepCount() == 4);
    CHECK(!box.collisionActive());

    springs.setViscosityScale(0.7f); // for example an OSC command
    settings.applyState(0, 1, 0.5f);
    CHECK(springs.damping() == doctest::Approx(0.3f));
    CHECK(!box.collisionActive()); // switched on at the end
    settings.applyState(0, 1, 1.0f);
    CHECK(box.collisionActive());
    CHECK(springs.damping() == doctest::Approx(0.4f));

    settings.applyState(1, 2, 0.5f);
    CHECK(springs.damping() == doctest::Approx(0.3f)); // back to the value at the beginning of the file
    CHECK(world.body.springStepCount() == 7);
    CHECK(box.collisionActive()); // on in both states
    settings.applyState(1, 2, 1.0f);
    CHECK(box.collisionActive());

    settings.applyState(2, 0, 0.99f);
    CHECK(!box.collisionActive()); // switched off at the beginning
    settings.applyState(2, 0, 1.0f);
    CHECK(!box.collisionActive());
    CHECK(world.body.springStepCount() == 4);
    CHECK(springs.viscosityScale() == 0.7f);
}

TEST_CASE("settings files of scenes contain values of body segments and of a single scene")
{
    CHECK(SceneSettings::matches("*", "creature1_segment2"));
    CHECK(SceneSettings::matches("*_segment1", "creature0_segment1"));
    CHECK(!SceneSettings::matches("*_segment1", "creature0_segment11"));
    CHECK(SceneSettings::matches("creature*_seg*1", "creature10_segment11"));
    CHECK(!SceneSettings::matches("creature1_*", "creature10_segment1"));
    CHECK(SceneSettings::matches("box", "box"));
    CHECK(!SceneSettings::matches("box", "box2"));

    SceneWorld world;
    SceneSettings settings;
    settings.deserialize(settingsText(), world.folder, sSpecialKeys);
    CHECK(settings.numbers("Speed", 1) == std::vector<float>{ 1.0f, 2.0f });
    CHECK(settings.on("Loud", 1));
    CHECK(!settings.on("Loud", 2));
    CHECK(settings.states()[1].mCreatureSettings == "settings0");
    CHECK(settings.states()[2].mCreatureSettings == "settings1");
    CHECK(settings.states()[1].mLineWidth == 1.0f);
    CHECK(settings.states()[2].mLineWidth == 0.5f);
    CHECK(settings.segmentBoundaries("a_segment1") == std::vector<std::string>{ "box" }); // the second entry doesn't mention them

    settings.build();
    SerializeTools::get().restoreCreature(settings.creatures()[0].mFile, "a", Vec3::Zero(), Vec3::UnitX(), 1.0f);
    const auto spring = [&](int pSegment) { return world.body.bodySegment("a_segment" + std::to_string(pSegment))->springs()[1]; };
    settings.applySegments(0, 0, 1.0f, true);
    CHECK(spring(0)->damping() == doctest::Approx(0.1f));
    CHECK(spring(1)->damping() == doctest::Approx(0.2f));
    CHECK(spring(1)->dirStiffness() == doctest::Approx(0.5f));
    const float length = spring(0)->restLength();

    spring(1)->setDirStiffness(0.9f); // for example an OSC command
    settings.applySegments(0, 2, 0.5f);
    CHECK(spring(0)->damping() == doctest::Approx(0.25f));
    CHECK(spring(1)->damping() == doctest::Approx(0.3f));
    CHECK(spring(0)->restLength() == length); // no value to begin with
    settings.applySegments(0, 2, 1.0f);
    CHECK(spring(0)->restLength() == doctest::Approx(0.3f));
    CHECK(spring(1)->dirStiffness() == 0.9f);
}

/// Scene files that only exist during a test, in a data folder of their own.
struct SceneFiles
{
    explicit SceneFiles(const std::string& pFolder) : mFolder(pFolder) {}
    ~SceneFiles() { for (const std::string& name : mNames) std::remove((mFolder + "/scenes/" + name).c_str()); }

    void add(const std::string& pName, const std::string& pText)
    {
        std::ofstream(mFolder + "/scenes/" + pName) << pText;
        mNames.push_back(pName);
    }

    std::string find(const std::string& pName) const
    {
        try { return Scene::findFile(mFolder, mNames, pName); }
        catch (const SerializeException& exception) { return exception.what(); }
    }

    std::string mFolder;
    std::vector<std::string> mNames;
};

TEST_CASE("names of scenes and states can be written in different ways")
{
    CHECK(SceneSettings::sameName("pole dance", "Pole_Dance"));
    CHECK(SceneSettings::sameName("", ""));
    CHECK(!SceneSettings::sameName("hair", "hairs"));
    CHECK(!SceneSettings::sameName("pole dance", "poledance"));
}

TEST_CASE("the file of each scene contains its type, and is found by name")
{
    SceneWorld world;
    std::vector<std::string> files;
    for (const auto& scene : Scene::all()) files.push_back(scene->fileName());
    for (const auto& scene : Scene::all())
    {
        CAPTURE(scene->type());
        const std::string file = Scene::findFile(world.folder, files, scene->type());
        CHECK(file == scene->fileName());
        const std::unique_ptr<Scene> created = Scene::create(world.folder, file);
        CHECK(created->type() == scene->type());
        CHECK(created->name() == scene->type());
        REQUIRE(created->stateCount() > 0);
        for (int i = 0; i < created->stateCount(); ++i) CHECK(created->findState(created->stateName(i)) == i);
        CHECK(created->findState("nothing") == -1);
    }
    CHECK(world.body.bodySegments().empty()); // nothing is built yet
    CHECK(Scene::create(world.folder, "strings.json")->findState("Lifted_Up") == 2);
}

TEST_CASE("a scene can have several files with different names")
{
    SceneWorld world;
    const std::string tag = "test_scene_" + std::to_string(std::random_device()()) + "_"; // tests can run at the same time
    const std::string finale = tag + "finale";
    const std::string strings = SerializeTools::load(world.folder + "/scenes/strings.json");
    const auto named = [&](const std::string& pName)
    {
        std::string text = strings;
        const std::string old = "\"Name\": \"strings\"";
        REQUIRE(text.find(old) != std::string::npos);
        return text.replace(text.find(old), old.size(), "\"Name\": \"" + pName + "\"");
    };
    SceneFiles files(world.folder);
    files.add(tag + "a.json", named("Opening"));
    files.add(tag + "b.json", named(finale));
    files.add(tag + "broken.json", "{ \"Name\": ");
    CHECK(files.find("opening") == tag + "a.json");
    CHECK(files.find(finale) == tag + "b.json");
    CHECK(files.find(tag + "b") == tag + "b.json"); // the file is called like this
    CHECK(files.find("nothing") == "there is no scene 'nothing'. These exist: Opening, " + finale);
    CHECK(files.find("../strings") == "there is no scene '../strings'. These exist: Opening, " + finale);

    // the mistake is explained
    CHECK(files.find(tag + "broken") == tag + "broken.json");
    CHECK_THROWS_AS(Scene::create(world.folder, tag + "broken.json"), SerializeException);

    // a copy whose name wasn't changed
    files.add(tag + "c.json", named(finale));
    CHECK(files.find(finale) == "several files contain a scene '" + finale + "': " + tag + "b.json, " + tag + "c.json");
    files.add(finale + ".json", named(finale));
    CHECK(files.find(finale) == finale + ".json");

    const std::unique_ptr<Scene> scene = Scene::create(world.folder, tag + "a.json");
    CHECK(scene->name() == "Opening");
    CHECK(scene->type() == "strings");
    scene->build();
    CHECK(world.body.bodySegments().size() == 3u * 24);

    files.add(tag + "d.json", "{ \"Name\": \"x\", \"Type\": \"stings\" }");
    try { Scene::create(world.folder, tag + "d.json"); FAIL("unknown type"); }
    catch (const SerializeException& exception) { CHECK(std::string(exception.what()).find("scenes/" + tag + "d.json: Type is unknown: stings. These exist: strings, hair") == 0); }
}

TEST_CASE("mistakes in settings files of scenes are explained")
{
    SceneWorld world;
    SceneSettings settings;
    settings.deserialize(settingsText(), world.folder, sSpecialKeys);

    const auto message = [&](const std::string& pOld, const std::string& pNew)
    {
        try { settings.deserialize(settingsText(pOld, pNew), world.folder, sSpecialKeys); }
        catch (const SerializeException& exception) { return std::string(exception.what()); }
        return std::string("no error");
    };
    CHECK(message("\"Damping\": 0.2", "\"Dampin\": 0.2") == "Simulation.Dampin is unknown");
    CHECK(message("\"Damping\": 0.2", "\"Damping\": \"a\"") == "Simulation.Damping has the wrong type");
    CHECK(message("\"SpringStepCount\": 4", "\"SpringStepCount\": 0") == "Simulation.SpringStepCount is too small");
    CHECK(message("\"Area\": [ 0, 0, 2, 1 ],", "") == "Boundaries[0].Area is missing");
    CHECK(message("[ 0, 0, 2, 1 ]", "[ 2, 0, 0, 1 ]") == "Boundaries[0].Area must contain the smaller x and y, and then the larger ones");
    CHECK(message("[ \"box\" ]", "[ \"bux\" ]") == "Segments[0].Boundaries contains a boundary that is not in this scene: bux");
    CHECK(message("[ { \"Name\": \"box\", \"CollisionActive\": true } ]", "[ { \"Name\": \"bux\" } ]") == "States[1].Boundaries[0].Name is not a boundary of this scene: bux");
    CHECK(message("\"Loud\": true", "\"Lowd\": true") == "Special.Lowd is unknown");
    CHECK(message(", \"Loud\": true", "") == "Special.Loud is missing");
    CHECK(message("[ 1, 2 ]", "[ 1, 2, 3 ]") == "Special.Speed must have 2 values");
    CHECK(message("\"CreatureSettings\": \"settings1\"", "\"CreatureSettings\": \"settings9\"") == "States[2].CreatureSettings is not in the list at the beginning of the file: settings9");
    CHECK(message("\"Name\": \"My Scene\",", "") == "Name is missing");
    CHECK(message("My Scene", "") == "Name must not be empty");
    CHECK(message(", \"Type\": \"strings\"", "") == "Type is missing");
    CHECK(message("closed2", "Closed") == "States[2].Name is the same as that of another state: Closed");
    CHECK(message("\"Damping\": 0.2,", "\"Medium\": \"Water\",") == "Simulation.Medium must be Original or Physical");
    CHECK(message("\"Simulation\": { \"Damping\": 0.4 }", "\"Simulation\": { \"Medium\": \"Physical\" }") == "States[1].Simulation.Medium is unknown");
    CHECK(message("\"Boundaries\"", "\"View\": { \"Position\": [ 0, 0, 1 ], \"Target\": [ 0, 0, 1 ] }, \"Boundaries\"") == "View.Target must not be the same as Position");
    CHECK(message("softSim2", "hardSim2").find("hardSim2.json") != std::string::npos);
    CHECK(message("\"States\"", "\"States\" 5").find("not a valid JSON text") == 0);
    CHECK(settings.states().size() == 3); // the previous ones

    RainScene rain;
    CHECK_THROWS_AS(rain.build("does_not_exist"), SerializeException);
    CHECK(world.body.boundaries().empty());
}

TEST_CASE("the walker of the scene is the same as the one of the WalkerBuilder")
{
    SceneWorld world;
    SpringSimulation& springs = SpringSimulation::get();
    const auto walk = [&]
    {
        std::vector<Vec3> path;
        for (int i = 0; i < 8; ++i)
        {
            world.run(50);
            path.push_back(Creature("creature0_segment0").center());
        }
        return path;
    };

    // before the scene, because its simulation file changes the default values of new springs
    springs.setMedium(Medium::Physical);
    springs.setDrag(0.05f);
    springs.setGravity(Vec3(0.0f, -0.001f, 0.0f));
    springs.ground() = Ground();
    world.body.addBoundary(WalkerBuilder::box("box", 0.0f));
    WalkerBuilder::buildBody("creature0_", 0.0f);
    WalkerBuilder::buildGait("creature0_");
    world.body.addBoundaryAssignment("box");
    const std::vector<Vec3> expected = walk();
    CHECK(expected.back().x() - expected.front().x() > 0.2f);
    world.clear();

    WalkerScene scene;
    scene.build(world.folder);
    REQUIRE(scene.view() != nullptr);
    CHECK(scene.view()->mFollow == "creature0_segment0");
    CHECK(springs.medium() == Medium::Physical);
    CHECK(springs.drag() == doctest::Approx(0.05f));
    CHECK(springs.gravity().isApprox(Vec3(0.0f, -0.001f, 0.0f)));
    CHECK(!springs.ground().active());
    REQUIRE(world.body.boundary("box") != nullptr);
    const Boundary box = *world.body.boundary("box");
    const Boundary expectedBox = WalkerBuilder::box("box", 0.0f);
    CHECK(box.friction() == expectedBox.friction());
    CHECK(box.minDepth() == doctest::Approx(expectedBox.minDepth()));
    CHECK(box.maxDepth() == doctest::Approx(expectedBox.maxDepth()));
    REQUIRE(box.vertices().size() == expectedBox.vertices().size());
    for (size_t i = 0; i < box.vertices().size(); ++i) CHECK((box.vertices()[i] - expectedBox.vertices()[i]).norm() < 1e-6f);
    const std::vector<Vec3> path = walk();
    CHECK(path.back().x() - path.front().x() > 0.2f);

    for (size_t i = 0; i < path.size(); ++i)
    {
        CAPTURE(i);
        CAPTURE((path[i] - expected[i]).norm());
        CHECK((path[i] - expected[i]).norm() < 0.01f);
    }

    // the next scene has the original medium again
    world.clear();
    MonsterScene().build(world.folder);
    CHECK(springs.medium() == Medium::Original);
}

TEST_CASE("poles keep their length while they change their movement")
{
    SceneWorld world;
    PoleDanceScene scene;
    scene.build(world.folder);
    const auto length = [&]
    {
        float result = 0.0f;
        for (const DirSpring* spring : world.body.bodySegment(Scene::segmentName(0, 1))->springs()) result += (spring->massPoint2()->position() - spring->massPoint1()->position()).norm();
        return result;
    };
    const auto run = [&]
    {
        world.dance(0.5f);
        world.run(1);
    };

    for (int step = 0; step < 33; ++step) run();
    for (int state = 1; state < scene.stateCount(); ++state)
    {
        CAPTURE(state);
        const float before = length();
        for (int step = 1; step <= 66; ++step)
        {
            scene.applyState(state - 1, state, step / 66.0f);
            run();
            CHECK(length() > 0.8f * before);
        }
    }
}

TEST_CASE("poles move like evolved ones while the dancer stands still")
{
    SceneWorld world;
    PoleDanceScene scene;
    scene.build(world.folder);
    REQUIRE(scene.stateCount() == 5);

    for (int state : { 0, 1, 2, 3, 4, 0 })
    {
        CAPTURE(state);
        scene.applyState(0, state, 1.0f);
        for (int step = 0; step < 300; ++step)
        {
            world.dance(0.5f);
            world.run(1);
        }

        // all positions of the tips
        float range = 0.0f;
        std::vector<Vec3> first;
        for (int i = 0; i < 8; ++i) first.push_back(world.shape(i).back());
        for (int step = 0; step < 400; ++step)
        {
            world.dance(0.5f);
            world.run(1);
            for (int i = 0; i < 8; ++i) range = std::max(range, (world.shape(i).back() - first[i]).norm());
        }
        CHECK(range < 0.6f);
        if (state == 0) CHECK(range < 0.005f);
        else CHECK(range > 0.03f);

        // still attached
        const Vec3 head = world.body.skeleton(0)->jointPosition(SkeletonJoint::Head);
        CHECK((world.shape(2).front() - head).norm() < 0.01f);
    }
}

TEST_CASE("poles connect the joints of a dancer and continue beyond them")
{
    SceneWorld world;
    PoleDanceScene scene;
    scene.build(world.folder);
    CHECK(world.body.bodySegments().size() == 3u * 8);
    CHECK(world.body.skeletonAttachments().size() == 3u * 8);

    for (int step = 0; step < 300; ++step)
    {
        world.dance(0.5f + 0.1f * std::sin(0.05f * step));
        world.run(1);
    }
    for (int step = 0; step < 100; ++step) // the dancer stands still
    {
        world.dance(0.5f);
        world.run(1);
    }

    const Skeleton* dancer = world.body.skeleton(0);
    for (int i = 0; i < 8; ++i)
    {
        CAPTURE(i);
        const Vec3 start = dancer->jointPosition(dancer->format()->findJoint(scene.startJoint(i)));
        const Vec3 end = dancer->jointPosition(dancer->format()->findJoint(scene.endJoint(i)));
        const BodySegment* first = world.body.bodySegment(Scene::segmentName(i, 0));
        CHECK((first->massPoint(0)->position() - start).norm() < 0.01f);
        CHECK((first->springs().back()->massPoint2()->position() - end).norm() < 0.01f);

        // the point between the joints is on the line
        const Vec3 line = (end - start).normalized();
        const Vec3 offset = first->massPoint(1)->position() - start;
        CHECK((offset - line * offset.dot(line)).norm() < 0.01f);

        // the middle segment begins at the second joint, and leads away from the first one
        const Vec3 tip = world.shape(i).back() - end;
        CHECK(tip.norm() > 0.15f);
        CHECK(tip.norm() < 0.4f);
        CHECK(tip.dot(line) > 0.1f);
    }
}

}
