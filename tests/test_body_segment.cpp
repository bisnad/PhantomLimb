/** \file test_body_segment.cpp
*/

#include "doctest.h"
#include "spring_test_tools.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_node.h"
#include "dab_pl_sim_body_node_tools.h"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#if defined(_MSC_VER) && defined(_DEBUG)
#include <crtdbg.h>
#endif

using namespace dab::pl;
using spring_test::Vec3;

namespace
{

/// Body segments use the global spring simulation. This leaves it empty after each test.
struct World
{
    World()
    : sim(SpringSimulation3D::get())
    {
        sim.setSpace(SimulationSpace::Spatial);
        sim.setGravity(Vec3::Zero());
        sim.setDamping(0.1f);
        sim.setViscosityScale(0.02f);
        sim.setPropulsionScale(0.02f);
        solver.setTimeStep(0.05f);
    }

    ~World()
    {
        while (!segments.empty()) remove(segments.back());
        sim.setSpace(SimulationSpace::Spatial);

        CHECK(sim.springs().empty());
        CHECK(sim.dirSprings().empty());
        CHECK(sim.massPoints().empty());
    }

    BodySegment* keep(BodySegment* pSegment)
    {
        segments.push_back(pSegment);
        return pSegment;
    }

    /// A straight segment.
    BodySegment* add(const std::string& pName, const Vec3& pRoot, const Vec3& pDirection, int pSpringCount)
    {
        BodySegment* segment = keep(new BodySegment(pName, pRoot));
        for (int i = 0; i < pSpringCount; ++i) segment->extend(i == 0 ? pDirection : Vec3(pDirection.norm(), 0, 0));
        return segment;
    }

    void forget(BodySegment* pSegment)
    {
        segments.erase(std::remove(segments.begin(), segments.end(), pSegment), segments.end());
    }

    void remove(BodySegment* pSegment)
    {
        forget(pSegment);
        delete pSegment;
    }

    void step(int pCount)
    {
        for (int i = 0; i < pCount; ++i)
        {
            sim.solve(solver, [this]
            {
                sim.updateGravity();
                sim.updateDamping();
                sim.updatePropulsion();
                sim.updateLength();
            });
            sim.solve(solver, [this] { sim.updateDir(); });
        }
    }

    SpringSimulation3D& sim;
    LeapFrogSolver solver;
    std::vector<BodySegment*> segments;
};

bool
near(const Vec3& pVector1, const Vec3& pVector2, float pTolerance = 1e-5f)
{
    return (pVector1 - pVector2).norm() < pTolerance;
}

/// Springs, mass points and widths must always fit together.
void
checkConsistent(BodySegment* pSegment)
{
    CAPTURE(pSegment->name());
    const int springCount = static_cast<int>(pSegment->springs().size());
    CHECK(pSegment->widthProfile().size() == pSegment->springs().size() + 1);

    for (int i = 1; i < springCount; ++i) CHECK(pSegment->spring(i)->massPoint1() == pSegment->spring(i - 1)->massPoint2());
    for (const DirSpring3D* spring : pSegment->springs())
    {
        const std::vector<DirSpring3D*>& dirSprings = SpringSimulation3D::get().dirSprings();
        CHECK(std::count(dirSprings.begin(), dirSprings.end(), spring) == 1);
    }

    for (const BodyNode* next : pSegment->node()->nextNodes())
    {
        CHECK(next->previousNode() == pSegment->node());
        REQUIRE(next->attachmentIndex() >= 0);
        REQUIRE(next->attachmentIndex() <= springCount);
        CHECK(next->bodySegment()->massPoint(0) == pSegment->massPoint(next->attachmentIndex()));
    }
}

} // namespace

TEST_SUITE("BodySegment")
{

TEST_CASE("a segment grows spring by spring")
{
    World world;
    BodySegment* segment = world.keep(new BodySegment("a", Vec3(1, 2, 3)));
    CHECK(segment->springs().empty());
    CHECK(segment->massPoint(0) == nullptr);
    CHECK(segment->spring(0) == nullptr);

    segment->extend(Vec3(0, 2, 0));       // world direction
    segment->extend(Vec3(0, 1, 0), 0.5f); // relative to the spring before: a left turn

    checkConsistent(segment);
    REQUIRE(segment->springs().size() == 2);
    CHECK(near(segment->massPoint(0)->position(), Vec3(1, 2, 3)));
    CHECK(near(segment->massPoint(1)->position(), Vec3(1, 4, 3)));
    CHECK(near(segment->massPoint(2)->position(), Vec3(0, 4, 3)));
    CHECK(segment->massPoint(3) == nullptr);
    CHECK(segment->spring(0)->restLength() == doctest::Approx(2.0f));
    CHECK(near(segment->spring(1)->worldRestDir(), Vec3(-1, 0, 0)));
    CHECK(segment->widthProfile()[2] == 0.5f);
    CHECK(segment->springIndex(segment->spring(1)) == 1);
    CHECK(segment->springIndex(nullptr) == -1);
}

TEST_CASE("extend() with its own parameters uses all of them")
{
    World world;
    BodySegment* segment = world.add("a", Vec3::Zero(), Vec3(1, 0, 0), 1);
    segment->extend(Vec3(1, 0, 0), 0.7f, 0.1f, 0.2f, 0.4f, 0.3f);

    const DirSpring3D* spring = segment->spring(1);
    CHECK(spring->massPoint2()->mass() == 0.7f);
    CHECK(spring->stiffness() == 0.1f);
    CHECK(spring->dirStiffness() == 0.2f);
    CHECK(spring->damping() == 0.4f);
    CHECK(segment->widthProfile()[2] == 0.3f);
}

TEST_CASE("segments without a name get a unique one")
{
    World world;
    CHECK(world.keep(new BodySegment(Vec3(0, 0, 0)))->name() != world.keep(new BodySegment(Vec3(0, 0, 0)))->name());
}

TEST_CASE("fixed roots and tips")
{
    World world;
    BodySegment* segment = world.keep(new BodySegment("a", Vec3::Zero()));
    segment->fixRoot(true); // before there are any springs
    segment->fixTip(true);
    for (int i = 0; i < 3; ++i) segment->extend(Vec3(1, 0, 0));

    // only the last point is the tip
    CHECK(segment->massPoint(0)->mass() == 0.0f);
    CHECK(segment->massPoint(1)->mass() > 0.0f);
    CHECK(segment->massPoint(2)->mass() > 0.0f);
    CHECK(segment->massPoint(3)->mass() == 0.0f);

    segment->shorten();
    CHECK(segment->massPoint(1)->mass() > 0.0f);
    CHECK(segment->massPoint(2)->mass() == 0.0f);

    segment->fixRoot(false);
    segment->fixTip(false);
    CHECK(segment->massPoint(0)->mass() > 0.0f);
    CHECK(segment->massPoint(2)->mass() > 0.0f);
}

TEST_CASE("properties can be set for one spring or for all")
{
    World world;
    BodySegment* segment = world.add("a", Vec3::Zero(), Vec3(1, 0, 0), 3);

    segment->setSpringLength(1, 0.5f);
    CHECK(segment->spring(0)->restLength() == 1.0f);
    CHECK(segment->spring(1)->restLength() == 0.5f);
    segment->setSpringLength(-1, 0.7f);
    CHECK(segment->spring(0)->restLength() == 0.7f);
    CHECK(segment->spring(2)->restLength() == 0.7f);

    segment->setPointMass(3, 2.0f);
    CHECK(segment->massPoint(3)->mass() == 2.0f);
    segment->setPointMass(4, 9.0f); // does not exist
    segment->setPointMass(-1, 0.3f);
    for (int i = 0; i <= 3; ++i) CHECK(segment->massPoint(i)->mass() == 0.3f);

    segment->setWidthProfile({ 0.1f, 0.2f }); // the last value is repeated
    CHECK(segment->widthProfile() == std::vector<float>{ 0.1f, 0.2f, 0.2f, 0.2f });
}

TEST_CASE("properties of an empty segment can be set")
{
    World world;
    BodySegment* segment = world.keep(new BodySegment("a", Vec3::Zero()));
    segment->setPointMass(0, 1.0f);
    segment->setPointMass(-1, 0.4f);
    segment->setSpringLength(-1, 0.5f);
    segment->extend(Vec3(1, 0, 0));

    CHECK(segment->massPoint(0)->mass() == 0.4f);
    CHECK(segment->massPoint(1)->mass() == 0.4f);
}

TEST_CASE("shorten() removes the last spring")
{
    World world;
    BodySegment* segment = world.add("a", Vec3::Zero(), Vec3(1, 0, 0), 2);

    SUBCASE("widths stay aligned")
    {
        segment->shorten();
        segment->extend(Vec3(1, 0, 0), 0.5f);
        checkConsistent(segment);
        CHECK(segment->widthProfile().back() == 0.5f);
    }
    SUBCASE("branches at the removed point are detached")
    {
        BodySegment* branch = world.add("b", Vec3(2, 0, 0), Vec3(0, 1, 0), 2);
        segment->attach(branch, 2);
        segment->shorten();
        CHECK(branch->node()->previousNode() == nullptr);
        CHECK(segment->node()->nextNodes().empty());
        checkConsistent(branch);
    }
    SUBCASE("until nothing is left, and then grow again from the last position")
    {
        segment->massPoint(0)->setPosition(Vec3(0, 5, 0));
        segment->shorten();
        segment->shorten();
        segment->shorten();
        CHECK(segment->springs().empty());
        CHECK(world.sim.massPoints().empty());

        segment->extend(Vec3(1, 0, 0));
        CHECK(near(segment->massPoint(0)->position(), Vec3(0, 5, 0)));
    }
}

TEST_CASE("fracture() splits a segment in two")
{
    World world;
    BodySegment* segment = world.add("a", Vec3::Zero(), Vec3(0, 1, 0), 4); // along +Y
    segment->fixTip(true);
    segment->setWidthProfile({ 1, 2, 3, 4, 5 });
    BodySegment* lower = world.add("lower", Vec3::Zero(), Vec3(1, 0, 0), 1);
    BodySegment* upper = world.add("upper", Vec3::Zero(), Vec3(1, 0, 0), 1);
    BodySegment* middle = world.add("middle", Vec3::Zero(), Vec3(1, 0, 0), 1);
    segment->attach(lower, 1);
    segment->attach(middle, 2);
    segment->attach(upper, 3);

    SUBCASE("invalid index")
    {
        CHECK(segment->fracture(0, "b") == nullptr);
        CHECK(segment->fracture(4, "b") == nullptr);
        CHECK(segment->springs().size() == 4);
    }
    SUBCASE("in the middle")
    {
        BodySegment* part = segment->fracture(2, "b");
        REQUIRE(part != nullptr);
        world.keep(part);

        checkConsistent(segment);
        checkConsistent(part);
        CHECK(part->name() == "b");
        CHECK(segment->springs().size() == 2);
        CHECK(part->springs().size() == 2);
        CHECK(segment->massPoint(2) != part->massPoint(0));
        CHECK(near(segment->massPoint(2)->position(), part->massPoint(0)->position()));
        CHECK(segment->massPoint(2)->mass() > 0.0f);
        CHECK(part->massPoint(2)->mass() == 0.0f); // the fixed tip
        CHECK(segment->widthProfile() == std::vector<float>{ 1, 2, 3 });
        CHECK(part->widthProfile() == std::vector<float>{ 3, 4, 5 });

        // branches stay where they were
        CHECK(lower->node()->previousNode() == segment->node());
        CHECK(middle->node()->previousNode() == segment->node()); // at the splitting point: first part
        CHECK(upper->node()->previousNode() == part->node());
        CHECK(upper->node()->attachmentIndex() == 1);

        // the new root spring keeps its direction
        CHECK(near(part->spring(0)->worldRestDir(), Vec3(0, 1, 0)));
    }
}

TEST_CASE("join() merges two segments into one")
{
    World world;
    BodySegment* a = world.add("a", Vec3::Zero(), Vec3(0, 1, 0), 2);
    BodySegment* b = world.add("b", Vec3(0, 2, 0), Vec3(1, 0, 0), 3);
    a->setWidthProfile({ 1, 2, 3 });
    b->setWidthProfile({ 4, 5, 6, 7 });

    SUBCASE("joined")
    {
        a->fixTip(true);
        BodySegment* branch = world.add("branch", Vec3(2, 2, 0), Vec3(0, 1, 0), 1);
        b->attach(branch, 2);
        world.forget(b);
        a->join(b); // deletes b

        checkConsistent(a);
        CHECK(a->springs().size() == 5);
        CHECK(a->widthProfile() == std::vector<float>{ 1, 2, 3, 5, 6, 7 });
        for (int i = 0; i <= 5; ++i) CHECK(a->massPoint(i)->mass() > 0.0f);
        CHECK(near(a->spring(2)->worldRestDir(), Vec3(1, 0, 0))); // keeps its direction
        CHECK(branch->node()->previousNode() == a->node());
        CHECK(branch->node()->attachmentIndex() == 4);
        CHECK(world.sim.springs().size() == 6);
        CHECK(world.sim.massPoints().size() == 7);
    }
    SUBCASE("joining the two parts after a fracture")
    {
        BodySegment* part = a->fracture(1, "c");
        a->join(part);
        checkConsistent(a);
        CHECK(a->springs().size() == 2);
        CHECK(near(a->spring(1)->restDir(), Vec3(1, 0, 0)));
    }
    SUBCASE("an empty segment takes over everything")
    {
        BodySegment* empty = world.keep(new BodySegment("empty", Vec3::Zero()));
        world.forget(b);
        empty->join(b);
        checkConsistent(empty);
        CHECK(empty->springs().size() == 3);
    }
}

}

TEST_SUITE("BodyNode")
{

TEST_CASE("an attached segment shares a point, and keeps its direction in space")
{
    World world;
    BodySegment* body = world.add("body", Vec3::Zero(), Vec3(0, 1, 0), 3); // along +Y
    BodySegment* branch = world.add("branch", Vec3(0.1f, 2.1f, 0), Vec3(1, 0, 0), 2);
    int expectedIndex = 0;

    SUBCASE("at a given point") { body->attach(branch, 1); expectedIndex = 1; }
    SUBCASE("at the closest point") { body->attach(branch); expectedIndex = 2; }
    SUBCASE("at the end") { body->append(branch); expectedIndex = 3; }
    SUBCASE("at the root") { body->attach(branch, 0); expectedIndex = 0; }

    checkConsistent(body);
    checkConsistent(branch);
    REQUIRE(body->node()->nextNodes().size() == 1);
    CHECK(body->node()->nextNodes()[0] == branch->node());
    CHECK(branch->node()->attachmentIndex() == expectedIndex);
    CHECK(near(branch->spring(0)->worldRestDir(), Vec3(1, 0, 0)));
    CHECK(world.sim.massPoints().size() == 6); // the old root is gone

    // attaching it again changes nothing
    body->attach(branch, 2);
    CHECK(branch->node()->attachmentIndex() == expectedIndex);
    CHECK(body->node()->nextNodes().size() == 1);
}

TEST_CASE("a new segment starts at the point where it is attached")
{
    World world;
    BodySegment* body = world.add("body", Vec3::Zero(), Vec3(0, 1, 0), 3);

    for (int index = 1; index <= 3; ++index)
    {
        CAPTURE(index);
        BodySegment* branch = world.keep(new BodySegment("branch", body, index, Vec3(0, 1, 0), 0.1f, 0.2f)); // a left turn
        checkConsistent(body);
        CHECK(branch->node()->attachmentIndex() == index);
        CHECK(near(branch->massPoint(1)->position(), Vec3(-1, static_cast<float>(index), 0)));
        CHECK(near(branch->spring(0)->restDir(), Vec3(0, 1, 0)));
        CHECK(near(branch->spring(0)->worldRestDir(), Vec3(-1, 0, 0)));
        CHECK(branch->widthProfile() == std::vector<float>{ 0.1f, 0.2f });
    }
}

TEST_CASE("invalid attachments are ignored")
{
    World world;
    BodySegment* body = world.add("body", Vec3::Zero(), Vec3(0, 1, 0), 2);
    BodySegment* branch = world.add("branch", Vec3::Zero(), Vec3(1, 0, 0), 2);
    BodySegment* empty = world.keep(new BodySegment("empty", Vec3::Zero()));

    SUBCASE("point does not exist") { body->attach(branch, 3); }
    SUBCASE("to an empty segment") { empty->attach(branch, 0); }
    SUBCASE("an empty segment") { body->attach(empty, 1); }
    SUBCASE("to itself") { body->attach(body, 1); }

    CHECK(body->node()->nextNodes().empty());
    CHECK(empty->node()->nextNodes().empty());
    CHECK(branch->node()->previousNode() == nullptr);
    CHECK(body->node()->previousNode() == nullptr);
}

TEST_CASE("segments cannot be attached in a circle")
{
    World world;
    BodySegment* a = world.add("a", Vec3::Zero(), Vec3(0, 1, 0), 2);
    BodySegment* b = world.add("b", Vec3::Zero(), Vec3(1, 0, 0), 2);
    BodySegment* c = world.add("c", Vec3::Zero(), Vec3(1, 0, 0), 2);
    a->attach(b, 1);
    b->attach(c, 1);
    c->attach(a, 1);

    CHECK(a->node()->previousNode() == nullptr);
    CHECK(c->node()->nextNodes().empty());
    CHECK(BodyNodeTools::get().rootNode(c->node()) == a->node());
    CHECK(BodyNodeTools::get().checkSharedTree(a->node(), c->node()));
}

TEST_CASE("attaching a segment elsewhere detaches it first")
{
    World world;
    BodySegment* a = world.add("a", Vec3::Zero(), Vec3(0, 1, 0), 2);
    BodySegment* b = world.add("b", Vec3(5, 0, 0), Vec3(0, 1, 0), 2);
    BodySegment* branch = world.add("branch", Vec3::Zero(), Vec3(1, 0, 0), 2);
    a->attach(branch, 1);
    b->attach(branch, 2);

    CHECK(a->node()->nextNodes().empty());
    CHECK(branch->node()->previousNode() == b->node());
    checkConsistent(b);
    CHECK(near(branch->spring(0)->worldRestDir(), Vec3(1, 0, 0)));
}

TEST_CASE("a detached segment gets its own root, and keeps its direction in space")
{
    World world;
    BodySegment* body = world.add("body", Vec3::Zero(), Vec3(0, 1, 0), 2);
    BodySegment* branch = world.add("branch", Vec3(0, 1, 0), Vec3(0, 0, 1), 2);
    body->attach(branch, 1);

    SUBCASE("by the segment it is attached to") { body->detach(branch); }
    SUBCASE("by itself") { branch->detach(); }
    SUBCASE("everything") { body->detach(); }
    SUBCASE("by index") { body->node()->detach(0u); }

    CHECK(body->node()->nextNodes().empty());
    CHECK(branch->node()->previousNode() == nullptr);
    CHECK(branch->node()->attachmentIndex() == -1);
    CHECK(branch->massPoint(0) != body->massPoint(1));
    CHECK(near(branch->massPoint(0)->position(), Vec3(0, 1, 0)));
    checkConsistent(branch);
    CHECK(near(branch->spring(0)->worldRestDir(), Vec3(0, 0, 1)));

    body->attach(branch, 2);
    CHECK(near(branch->spring(0)->worldRestDir(), Vec3(0, 0, 1)));
}

TEST_CASE("a segment that is detached from a fixed point can move")
{
    World world;
    BodySegment* body = world.add("body", Vec3::Zero(), Vec3(0, 1, 0), 2);
    BodySegment* branch = world.add("branch", Vec3::Zero(), Vec3(1, 0, 0), 1);
    body->fixRoot(true);
    body->attach(branch, 0);
    branch->detach();

    CHECK(body->massPoint(0)->mass() == 0.0f);
    CHECK(branch->massPoint(0)->mass() > 0.0f);
}

TEST_CASE("detaching a segment that is not attached does not change it")
{
    World world;
    BodySegment* a = world.add("a", Vec3::Zero(), Vec3(0, 1, 0), 2);
    BodySegment* b = world.add("b", Vec3::Zero(), Vec3(0, 1, 0), 2);
    b->fixRoot(true);
    a->detach(b);

    CHECK(b->massPoint(0)->mass() == 0.0f);
}

TEST_CASE("branches at the root of a segment move with it")
{
    World world;
    BodySegment* body = world.add("body", Vec3::Zero(), Vec3(0, 1, 0), 2);
    BodySegment* middle = world.add("middle", Vec3(5, 0, 0), Vec3(1, 0, 0), 2);
    BodySegment* branch = world.add("branch", Vec3(5, 0, 0), Vec3(0, 0, 1), 2);
    middle->attach(branch, 0);

    body->attach(middle, 1);
    checkConsistent(body);
    checkConsistent(middle);
    CHECK(near(branch->spring(0)->worldRestDir(), Vec3(0, 0, 1)));

    body->detach(middle);
    checkConsistent(middle);
    CHECK(branch->massPoint(0) != body->massPoint(1));
    CHECK(near(branch->spring(0)->worldRestDir(), Vec3(0, 0, 1)));
}

TEST_CASE("saved directions are kept when a creature is restored")
{
    World world;
    BodySegment* body = world.add("body", Vec3::Zero(), Vec3(0, 1, 0), 2);
    BodySegment* branch = world.add("branch", Vec3(0, 1, 0), Vec3(1, 0, 0), 2);
    branch->setDir(0, Vec3(0, 1, 0)); // relative to the body, as it was saved
    body->node()->directAttach(branch->node(), 1);

    checkConsistent(body);
    CHECK(near(branch->spring(0)->restDir(), Vec3(0, 1, 0)));
    CHECK(near(branch->spring(0)->worldRestDir(), Vec3(-1, 0, 0)));
}

TEST_CASE("deleting a segment keeps the others intact")
{
    World world;
    BodySegment* body = world.add("body", Vec3::Zero(), Vec3(0, 1, 0), 3);
    BodySegment* middle = world.add("middle", Vec3::Zero(), Vec3(1, 0, 0), 2);
    BodySegment* end = world.add("end", Vec3::Zero(), Vec3(0, 1, 0), 2);
    body->attach(middle, 2);
    middle->attach(end, 2);
    world.remove(middle);

    checkConsistent(body);
    checkConsistent(end);
    CHECK(body->node()->nextNodes().empty());
    CHECK(end->node()->previousNode() == nullptr);
    CHECK(world.sim.springs().size() == 5);
    CHECK(world.sim.massPoints().size() == 7);
}

TEST_CASE("a branch keeps its angle to the body while the creature moves")
{
    World world;
    SUBCASE("3D") {}
    SUBCASE("planar") { world.sim.setSpace(SimulationSpace::Planar); }

    BodySegment* body = world.add("body", Vec3::Zero(), Vec3(0.05f, 0, 0), 4);
    BodySegment* branch = world.keep(new BodySegment("branch", body, 4, Vec3(0, 0.05f, 0), 0.0f, 0.0f));
    branch->extend(Vec3(0.05f, 0, 0));
    body->fixRoot(true);
    body->setDir(1, Vec3(1, 1, 0)); // bends the body
    world.step(3000);

    // only the position of the root is fixed, so the creature can turn as a whole
    CHECK(near(body->spring(1)->localDir(), Vec3(1, 1, 0).normalized(), 0.02f));
    CHECK(near(body->spring(3)->localDir(), Vec3(1, 0, 0), 0.02f));
    CHECK(near(branch->spring(0)->localDir(), Vec3(0, 1, 0), 0.02f));
    CHECK(near(branch->spring(1)->localDir(), Vec3(1, 0, 0), 0.02f));
}

#if defined(_MSC_VER) && defined(_DEBUG)
TEST_CASE("changing the structure does not leak memory")
{
    const auto run = []
    {
        World world;
        BodySegment* a = world.add("a", Vec3::Zero(), Vec3(0, 1, 0), 4);
        BodySegment* b = world.add("b", Vec3::Zero(), Vec3(1, 0, 0), 3);
        BodySegment* c = world.add("c", Vec3::Zero(), Vec3(1, 0, 0), 2);
        a->attach(b, 2);
        b->attach(c);
        a->detach(b);
        a->append(b);
        world.keep(a->fracture(1, "d"));
        b->detach();
        world.forget(b);
        a->join(b);
        a->shorten();
    };

    run(); // memory that is only reserved once
    _CrtMemState before, after, difference;
    _CrtMemCheckpoint(&before);
    run();
    _CrtMemCheckpoint(&after);
    _CrtMemDifference(&difference, &before, &after);

    CHECK(difference.lCounts[_NORMAL_BLOCK] == 0);
}
#endif

}
