/** \file test_visual_geometry.cpp
*/

#include "doctest.h"
#include "dab_pl_vis_cross_section.h"
#include "dab_pl_vis_curve_tools.h"
#include "dab_pl_vis_grid_mesh.h"

#include <cmath>
#include <set>
#include <vector>

using namespace dab::pl;
using Vec3 = Vectorf<3>;

namespace
{

void checkClose(const Vec3& pA, const Vec3& pB, float pTolerance = 1.0e-5f)
{
    INFO("(" << pA.transpose() << ") and (" << pB.transpose() << ")");
    CHECK((pA - pB).norm() < pTolerance);
}

std::vector<unsigned int> part(const GridMesh& pMesh, const IndexRange& pRange)
{
    REQUIRE(pRange.mStart >= 0);
    REQUIRE(pRange.mStart + pRange.mCount <= static_cast<int>(pMesh.indices().size()));
    return std::vector<unsigned int>(pMesh.indices().begin() + pRange.mStart, pMesh.indices().begin() + pRange.mStart + pRange.mCount);
}

using Indices = std::vector<unsigned int>;

} // namespace

TEST_SUITE("CurveTools")
{
    TEST_CASE("a smooth curve passes through all points")
    {
        const std::vector<Vec3> points = { Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(1, 2, 0), Vec3(0, 2, 3) };
        const std::vector<Vec3> curve = CurveTools::smooth(points, 8);

        REQUIRE(curve.size() == 25);
        CHECK(CurveTools::pointCount(4, 8) == 25);
        for (size_t i = 0; i < points.size(); ++i) checkClose(curve[i * 8], points[i]);
    }

    TEST_CASE("a smooth curve has no corners at the inner points")
    {
        const std::vector<Vec3> points = { Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(1, 1, 0) };
        const std::vector<Vec3> curve = CurveTools::smooth(points, 100);

        const Vec3 before = (curve[100] - curve[99]).normalized();
        const Vec3 after = (curve[101] - curve[100]).normalized();
        const Vec3 tangent = Vec3(1, 1, 0).normalized();
        checkClose(before, tangent, 0.05f);
        checkClose(after, tangent, 0.05f);
    }

    TEST_CASE("the curve between two points is straight")
    {
        const std::vector<Vec3> curve = CurveTools::smooth({ Vec3(0, 0, 0), Vec3(2, 0, 0) }, 4);

        REQUIRE(curve.size() == 5);
        for (const Vec3& point : curve) CHECK(point.tail<2>().norm() == 0.0f);
        for (size_t i = 1; i < curve.size(); ++i) CHECK(curve[i].x() > curve[i - 1].x());
        checkClose(curve[2], Vec3(1, 0, 0));
    }

    TEST_CASE("the shape of the curve depends on the tension")
    {
        // calculated by hand: the handle of the middle point has the length 0.25, and the direction (1, 1)
        const std::vector<Vec3> points = { Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(1, 1, 0) };
        const float h = 0.25f / std::sqrt(2.0f);
        checkClose(CurveTools::smooth(points, 2)[1], Vec3((3 * 0.25f + 3 * (1 - h) + 1) / 8, -3 * h / 8, 0));
        checkClose(CurveTools::smooth(points, 2, 0.0f)[1], Vec3(0.5f, 0, 0));
    }

    TEST_CASE("the size of the curve has no influence on its shape")
    {
        std::vector<Vec3> points = { Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(1, 2, 0), Vec3(0, 2, 3) };
        const std::vector<Vec3> curve = CurveTools::smooth(points, 8);
        for (Vec3& point : points) point *= 0.01f;
        const std::vector<Vec3> smallCurve = CurveTools::smooth(points, 8);

        for (size_t i = 0; i < curve.size(); ++i) checkClose(smallCurve[i] * 100.0f, curve[i], 1.0e-4f);
    }

    TEST_CASE("equal points don't cause invalid numbers")
    {
        const Vec3 p(1, 2, 3);
        for (const Vec3& point : CurveTools::smooth({ p, p, p }, 8)) CHECK(point == p);
        // the neighbours of the middle point are equal
        for (const Vec3& point : CurveTools::smooth({ p, Vec3(0, 0, 0), p }, 8)) CHECK(point.allFinite());
    }

    TEST_CASE("linear interpolation")
    {
        const std::vector<float> values = CurveTools::linear({ 0.0f, 4.0f, 2.0f }, 4);
        CHECK(values == std::vector<float>{ 0, 1, 2, 3, 4, 3.5f, 3, 2.5f, 2 });
    }

    TEST_CASE("few or no points")
    {
        CHECK(CurveTools::smooth({}, 8).empty());
        CHECK(CurveTools::smooth({ Vec3(1, 2, 3) }, 8) == std::vector<Vec3>{ Vec3(1, 2, 3) });
        CHECK(CurveTools::linear({}, 8).empty());
        CHECK(CurveTools::linear({ 3.0f }, 8) == std::vector<float>{ 3.0f });
        CHECK(CurveTools::pointCount(0, 8) == 0);
        CHECK(CurveTools::pointCount(1, 8) == 1);
    }
}

TEST_SUITE("CrossSection")
{
    TEST_CASE("original behaviour: the default is a hexagon with a radius of 0.005")
    {
        // values from the saved scene visSave.json
        const float expected[6][2] = { { 0.005f, 0 }, { 0.0025f, 0.00433013f }, { -0.0025f, 0.00433013f }, { -0.005f, 0 }, { -0.0025f, -0.00433013f }, { 0.0025f, -0.00433013f } };
        const CrossSection section;

        REQUIRE(section.size() == 6);
        for (int i = 0; i < 6; ++i) checkClose(section.points()[i], Vec3(expected[i][0], expected[i][1], 0), 1.0e-7f);
    }

    TEST_CASE("the normals point outwards")
    {
        const CrossSection section = CrossSection::circle(8, 2.0f);
        for (int i = 0; i < 8; ++i) checkClose(section.normals()[i], section.points()[i] / 2.0f);
    }

    TEST_CASE("points in the middle of a straight line have a normal")
    {
        const CrossSection section({ Vec3(1, 1, 0), Vec3(0, 1, 0), Vec3(-1, 1, 0), Vec3(-1, -1, 0), Vec3(1, -1, 0) });
        checkClose(section.normals()[1], Vec3(0, 1, 0));
        checkClose(section.normals()[2], Vec3(-1, 1, 0).normalized());
    }

    TEST_CASE("one point has no normal, but also no invalid numbers")
    {
        const CrossSection section({ Vec3(0, 0, 0) });
        REQUIRE(section.size() == 1);
        CHECK(section.normals()[0] == Vec3(0, 0, 0));
    }
}

TEST_SUITE("GridMesh")
{
    TEST_CASE("indices of a mesh with closed rows")
    {
        GridMesh mesh;
        mesh.resize(2, 3, true);

        CHECK(mesh.positions().size() == 6);
        CHECK(mesh.normals().size() == 6);
        CHECK(mesh.texCoords().size() == 6);
        CHECK(part(mesh, mesh.triangles()) == Indices{ 0, 1, 4, 0, 4, 3, 1, 2, 5, 1, 5, 4, 2, 0, 3, 2, 3, 5 });
        CHECK(part(mesh, mesh.rowLines()) == Indices{ 0, 1, 1, 2, 2, 0, 3, 4, 4, 5, 5, 3 });
        CHECK(part(mesh, mesh.columnLines()) == Indices{ 0, 3, 1, 4, 2, 5 });
    }

    TEST_CASE("indices of a mesh with open rows")
    {
        GridMesh mesh;
        mesh.resize(2, 3, false);

        CHECK(part(mesh, mesh.triangles()) == Indices{ 0, 1, 4, 0, 4, 3, 1, 2, 5, 1, 5, 4 });
        CHECK(part(mesh, mesh.rowLines()) == Indices{ 0, 1, 1, 2, 3, 4, 4, 5 });
        CHECK(part(mesh, mesh.columnLines()) == Indices{ 0, 3, 1, 4, 2, 5 });
    }

    TEST_CASE("a mesh with one column only has lines from row to row")
    {
        GridMesh mesh;
        mesh.resize(3, 1, true);

        CHECK(mesh.triangles().mCount == 0);
        CHECK(mesh.rowLines().mCount == 0);
        CHECK(part(mesh, mesh.columnLines()) == Indices{ 0, 1, 1, 2 });
    }

    TEST_CASE("the version changes only together with the indices")
    {
        GridMesh mesh;
        mesh.resize(4, 3, true);
        const unsigned int version = mesh.version();
        mesh.positions()[5] = Vec3(1, 2, 3);

        mesh.resize(4, 3, true);
        CHECK(mesh.version() == version);
        CHECK(mesh.positions()[5] == Vec3(1, 2, 3));

        std::set<unsigned int> versions = { version };
        mesh.resize(4, 3, false);
        versions.insert(mesh.version());
        mesh.resize(3, 4, false);
        versions.insert(mesh.version());
        GridMesh other;
        other.resize(3, 4, false);
        versions.insert(other.version());
        CHECK(versions.size() == 4);
    }

    TEST_CASE("clear")
    {
        GridMesh mesh;
        mesh.resize(4, 3, true);
        mesh.clear();
        CHECK(mesh.empty());
        CHECK(mesh.indices().empty());
        CHECK(mesh.triangles().mCount == 0);

        mesh.resize(4, 0, true);
        CHECK(mesh.empty());
        CHECK(mesh.rowCount() == 0);
    }

    TEST_CASE("texture coordinates")
    {
        GridMesh mesh;
        mesh.resize(3, 2, false);
        mesh.setTexCoords(Vectorf<2>(1, 2), Vectorf<2>(0.5f, 0.25f));

        CHECK(mesh.texCoords()[mesh.vertexIndex(0, 0)] == Vectorf<2>(1, 2));
        CHECK(mesh.texCoords()[mesh.vertexIndex(2, 0)] == Vectorf<2>(2, 2));
        CHECK(mesh.texCoords()[mesh.vertexIndex(2, 1)] == Vectorf<2>(2, 2.25f));
    }
}
