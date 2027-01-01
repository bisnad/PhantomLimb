/** \file dab_pl_vis_grid_mesh.cpp
*/

#include "dab_pl_vis_grid_mesh.h"

using namespace dab;
using namespace dab::pl;

unsigned int GridMesh::sVersion = 0;

GridMesh::GridMesh()
: mRowCount(0)
, mColumnCount(0)
, mClosedRows(false)
, mVersion(++sVersion)
{}

void
GridMesh::resize(int pRowCount, int pColumnCount, bool pClosedRows)
{
    if (pRowCount < 1 || pColumnCount < 1)
    {
        pRowCount = 0;
        pColumnCount = 0;
    }

    if (pRowCount == mRowCount && pColumnCount == mColumnCount && pClosedRows == mClosedRows) return;

    mRowCount = pRowCount;
    mColumnCount = pColumnCount;
    mClosedRows = pClosedRows;
    mVersion = ++sVersion;

    const size_t vertexCount = static_cast<size_t>(mRowCount) * mColumnCount;
    mPositions.assign(vertexCount, Vectorf<3>::Zero());
    mNormals.assign(vertexCount, Vectorf<3>::Zero());
    mTexCoords.assign(vertexCount, Vectorf<2>::Zero());

    // number of connections between neighbours in a row
    const int connectionCount = mClosedRows && mColumnCount > 1 ? mColumnCount : mColumnCount - 1;

    mIndices.clear();

    auto add = [this](int pRow, int pColumn)
    {
        mIndices.push_back(static_cast<unsigned int>(vertexIndex(pRow, pColumn % mColumnCount)));
    };

    auto endRange = [this](int pStart)
    {
        IndexRange range;
        range.mStart = pStart;
        range.mCount = static_cast<int>(mIndices.size()) - pStart;
        return range;
    };

    for (int r = 0; r < mRowCount - 1; ++r)
    {
        for (int c = 0; c < connectionCount; ++c)
        {
            add(r, c);
            add(r, c + 1);
            add(r + 1, c + 1);

            add(r, c);
            add(r + 1, c + 1);
            add(r + 1, c);
        }
    }
    mTriangles = endRange(0);

    const int rowLinesStart = static_cast<int>(mIndices.size());
    for (int r = 0; r < mRowCount; ++r)
    {
        for (int c = 0; c < connectionCount; ++c)
        {
            add(r, c);
            add(r, c + 1);
        }
    }
    mRowLines = endRange(rowLinesStart);

    const int columnLinesStart = static_cast<int>(mIndices.size());
    for (int r = 0; r < mRowCount - 1; ++r)
    {
        for (int c = 0; c < mColumnCount; ++c)
        {
            add(r, c);
            add(r + 1, c);
        }
    }
    mColumnLines = endRange(columnLinesStart);
}

void
GridMesh::setTexCoords(const Vectorf<2>& pOffset, const Vectorf<2>& pScale)
{
    for (int r = 0; r < mRowCount; ++r)
    {
        for (int c = 0; c < mColumnCount; ++c)
        {
            mTexCoords[vertexIndex(r, c)] = pOffset + Vectorf<2>(r * pScale.x(), c * pScale.y());
        }
    }
}
