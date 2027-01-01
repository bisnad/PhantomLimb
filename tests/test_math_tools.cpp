/** \file test_math_tools.cpp
*/

#include "doctest.h"
#include "dab_pl_math_tools.h"

#include <cmath>
#include <vector>

using namespace dab::pl;

namespace
{

const float sTolerance = 1e-5f;

float
distance(const Vectorf<3>& pA, const Vectorf<3>& pB)
{
    return (pA - pB).norm();
}

/// Unit vectors spread over the sphere. None of them is close to -X.
std::vector< Vectorf<3> >
ordinaryDirections()
{
    std::vector< Vectorf<3> > directions;

    for (int x = -1; x <= 1; ++x)
        for (int y = -1; y <= 1; ++y)
            for (int z = -1; z <= 1; ++z)
            {
                if (y == 0 && z == 0 && x <= 0) continue; // zero vector and -X
                directions.push_back(Vectorf<3>(float(x), float(y), float(z)).normalized());
            }

    return directions;
}

/// Unit vectors on circles around -X, including -X itself.
std::vector< Vectorf<3> >
directionsNearOpposite()
{
    std::vector< Vectorf<3> > directions;
    const float offsets[] = { 0.0f, 1e-6f, 1e-4f, 1e-3f, 3e-3f, 4e-3f, 5e-3f, 1e-2f, 1e-1f };

    for (float offset : offsets)
        for (int i = 0; i < 24; ++i)
        {
            const float angle = float(i) * 0.2617994f; // 15 degrees
            directions.push_back(Vectorf<3>(-1.0f, offset * std::cos(angle), offset * std::sin(angle)).normalized());
        }

    return directions;
}

void
checkInverse(const Vectorf<3>& pPrev)
{
    CAPTURE(pPrev.x());
    CAPTURE(pPrev.y());
    CAPTURE(pPrev.z());

    for (int axis = 0; axis < 3; ++axis)
    {
        CAPTURE(axis);
        const Vectorf<3> dir = Vectorf<3>::Unit(axis);

        CHECK(distance(MathTools::abs2relDirection(pPrev, MathTools::rel2absDirection(pPrev, dir)), dir) < sTolerance);
        CHECK(distance(MathTools::rel2absDirection(pPrev, MathTools::abs2relDirection(pPrev, dir)), dir) < sTolerance);
    }
}

} // namespace

TEST_SUITE("MathTools")
{

TEST_CASE("a previous direction equal to the reference direction changes nothing")
{
    const Vectorf<3> dir(0.3f, -2.0f, 5.0f);

    CHECK(distance(MathTools::rel2absDirection(MathTools::refDir(), dir), dir) < sTolerance);
    CHECK(distance(MathTools::abs2relDirection(MathTools::refDir(), dir), dir) < sTolerance);
}

TEST_CASE("known rotation: a previous direction of +Y is a 90 degree turn around Z")
{
    const Vectorf<3> prev(0.0f, 1.0f, 0.0f);

    CHECK(distance(MathTools::rel2absDirection(prev, Vectorf<3>(1, 0, 0)), Vectorf<3>(0, 1, 0)) < sTolerance);
    CHECK(distance(MathTools::rel2absDirection(prev, Vectorf<3>(0, 1, 0)), Vectorf<3>(-1, 0, 0)) < sTolerance);
    CHECK(distance(MathTools::rel2absDirection(prev, Vectorf<3>(0, 0, 1)), Vectorf<3>(0, 0, 1)) < sTolerance);

    CHECK(distance(MathTools::abs2relDirection(prev, Vectorf<3>(0, 1, 0)), Vectorf<3>(1, 0, 0)) < sTolerance);
}

TEST_CASE("rel2abs maps the reference direction onto the previous direction")
{
    for (const Vectorf<3>& prev : ordinaryDirections())
    {
        CHECK(distance(MathTools::rel2absDirection(prev, MathTools::refDir()), prev) < sTolerance);
    }

    // less accurate here, since Eigen treats nearly opposite vectors as exactly opposite
    for (const Vectorf<3>& prev : directionsNearOpposite())
    {
        CHECK(distance(MathTools::rel2absDirection(prev, MathTools::refDir()), prev) < 1e-2f);
    }
}

TEST_CASE("abs2rel and rel2abs are inverses")
{
    SUBCASE("for ordinary previous directions")
    {
        for (const Vectorf<3>& prev : ordinaryDirections()) checkInverse(prev);
    }

    SUBCASE("for previous directions at and near the opposite of the reference direction")
    {
        for (const Vectorf<3>& prev : directionsNearOpposite()) checkInverse(prev);
    }
}

TEST_CASE("the rotation is the shortest one, for any length and close to -X")
{
    for (float x : { -1.0f, -0.5f, 0.0f, 1.0f })
    {
        for (float y : { 0.0f, 0.01f, -0.1f, 1.0f })
        {
            for (float z : { 0.02f, -0.3f, 3.0f })
            {
                CAPTURE(x);
                CAPTURE(y);
                CAPTURE(z);
                const Vectorf<3> dir(x, y, z);
                const Eigen::Matrix3f rotation = MathTools::refToDirection(dir);
                const Eigen::Matrix3d expected = Eigen::Quaterniond::FromTwoVectors(Eigen::Vector3d::UnitX(), dir.cast<double>()).toRotationMatrix();

                CHECK((rotation.cast<double>() - expected).norm() < 2e-6);
            }
        }
    }

    CHECK(MathTools::refToDirection(Vectorf<3>::Zero()) == Eigen::Matrix3f::Identity());
}

TEST_CASE("planar rotations always turn around the z axis, and are accurate near -X too")
{
    for (float y : { 0.0f, 1e-6f, -1e-6f, 1e-3f, -3e-3f, 4e-3f, 0.1f, -1.0f, 5.0f })
    {
        for (float x : { -1.0f, 1.0f })
        {
            CAPTURE(x);
            CAPTURE(y);
            const Vectorf<3> dir(x, y, 0.0f);
            const Eigen::Matrix3f rotation = MathTools::refToPlanarDirection(dir);

            CHECK(rotation * Vectorf<3>::UnitZ() == Vectorf<3>::UnitZ());
            CHECK(rotation.determinant() == doctest::Approx(1.0f));
            CHECK(distance(rotation * MathTools::refDir(), dir.normalized()) < 1e-6f);
        }
    }
}

TEST_CASE("the length of the rotated direction is preserved")
{
    const Vectorf<3> dir(0.0f, 3.0f, 4.0f);

    for (const Vectorf<3>& prev : ordinaryDirections())
    {
        CHECK(MathTools::rel2absDirection(prev, dir).norm() == doctest::Approx(5.0f).epsilon(1e-5));
    }

    for (const Vectorf<3>& prev : directionsNearOpposite())
    {
        CHECK(MathTools::rel2absDirection(prev, dir).norm() == doctest::Approx(5.0f).epsilon(1e-5));
    }
}

TEST_CASE("the length of the previous direction does not matter")
{
    const Vectorf<3> dir(0.5f, -1.0f, 2.0f);

    for (const Vectorf<3>& prev : ordinaryDirections())
    {
        CHECK(distance(MathTools::rel2absDirection(prev * 20.0f, dir), MathTools::rel2absDirection(prev, dir)) < sTolerance);
    }
}

TEST_CASE("a previous direction of zero length leaves the direction unchanged")
{
    const Vectorf<3> zero = Vectorf<3>::Zero();
    const Vectorf<3> dir(0.5f, -1.0f, 2.0f);

    CHECK(distance(MathTools::rel2absDirection(zero, dir), dir) < sTolerance);
    CHECK(distance(MathTools::abs2relDirection(zero, dir), dir) < sTolerance);
}

}
