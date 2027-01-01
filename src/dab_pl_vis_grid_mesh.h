/** \file dab_pl_vis_grid_mesh.h
*/

#pragma once

#include "dab_pl_math_tools.h"

#include <vector>

namespace dab
{

namespace pl
{

/// Part of an index list.
struct IndexRange
{
    int mStart = 0;
    int mCount = 0;
};

/// A mesh with vertices that are arranged in rows and columns. It can be drawn as a surface or as lines.
/// It only contains data, so it can be used and tested without OpenGL.
class GridMesh
{
public:
    GridMesh();

    int rowCount() const { return mRowCount; }
    int columnCount() const { return mColumnCount; }
    bool empty() const { return mPositions.empty(); }

    /// In a mesh with closed rows, the last column is connected to the first one.
    /// The values of the vertices are undefined after the size has changed.
    void resize(int pRowCount, int pColumnCount, bool pClosedRows);
    void clear() { resize(0, 0, false); }

    int vertexIndex(int pRow, int pColumn) const { return pRow * mColumnCount + pColumn; }

    std::vector<Vectorf<3>>& positions() { return mPositions; }
    const std::vector<Vectorf<3>>& positions() const { return mPositions; }
    std::vector<Vectorf<3>>& normals() { return mNormals; }
    const std::vector<Vectorf<3>>& normals() const { return mNormals; }
    std::vector<Vectorf<2>>& texCoords() { return mTexCoords; }
    const std::vector<Vectorf<2>>& texCoords() const { return mTexCoords; }

    /// The first texture coordinate increases from row to row, the second one from column to column.
    void setTexCoords(const Vectorf<2>& pOffset, const Vectorf<2>& pScale);

    /// Contains the triangles and both kinds of lines.
    const std::vector<unsigned int>& indices() const { return mIndices; }
    IndexRange triangles() const { return mTriangles; }
    IndexRange rowLines() const { return mRowLines; } ///< along the rows
    IndexRange columnLines() const { return mColumnLines; } ///< from row to row

    /// Changes whenever the indices change. Two different meshes never have the same version.
    unsigned int version() const { return mVersion; }

protected:
    static unsigned int sVersion;

    int mRowCount;
    int mColumnCount;
    bool mClosedRows;

    std::vector<Vectorf<3>> mPositions;
    std::vector<Vectorf<3>> mNormals;
    std::vector<Vectorf<2>> mTexCoords;

    std::vector<unsigned int> mIndices;
    IndexRange mTriangles;
    IndexRange mRowLines;
    IndexRange mColumnLines;
    unsigned int mVersion;
};

} // namespace pl

} // namespace dab
