/** \file dab_pl_sim_body_node.h
*/

#pragma once

#include "dab_pl_sim_dir_spring.h"

#include <vector>

namespace dab
{

namespace pl
{

class BodySegment;

/// Describes how body segments are attached to each other. Each segment has one node.
/// The nodes of a creature form a tree. An attached segment shares a mass point with the previous one.
class BodyNode
{
public:
    friend class BodySegment;
    friend class BodyNodeTools;
    friend class SerializeTools;

    explicit BodyNode(BodySegment* pBodySegment);
    ~BodyNode();

    BodyNode(const BodyNode& pNode) = delete;
    BodyNode& operator=(const BodyNode& pNode) = delete;

    BodySegment* bodySegment() { return mBodySegment; }
    const BodySegment* bodySegment() const { return mBodySegment; }

    /// Index of the mass point of the previous segment, or -1.
    int attachmentIndex() const { return mAttachmentIndex; }
    const BodyNode* previousNode() const { return mPreviousNode; }
    const std::vector<BodyNode*>& nextNodes() const { return mNextNodes; }

    // These functions attach the root of another segment to a point of this segment. The other segment
    // keeps its direction in space. Nothing happens if one of the segments has no springs, if the other
    // one is attached here already, or if the segments would form a circle.

    void append(BodyNode* pNode); ///< at the last point
    void attach(BodyNode* pNode); ///< at the closest point
    void attach(BodyNode* pNode, int pPointIndex);

    /// For restoring saved creatures: the rest directions are relative to this segment already.
    void directAttach(BodyNode* pNode, int pPointIndex);

    // a detached segment gets its own root point, which is not fixed

    void detach(); ///< from all other segments
    void detach(BodyNode* pNode);
    void detach(unsigned int pNodeIndex);

protected:
    void attach(BodyNode* pNode, int pPointIndex, bool pKeepWorldDir);

    /// Whether pNode is this node or comes before it.
    bool isBelow(const BodyNode* pNode) const;

    /// Moves the root of this segment to another mass point, together with the segments that are attached there.
    void moveRoot(MassPoint* pMassPoint, bool pKeepWorldDir);

    /// Lets a spring start at another mass point. Deletes the old one if it is not used any more.
    static void moveSpring(DirSpring* pSpring, MassPoint* pMassPoint, bool pKeepWorldDir);

    /// Hands over the next nodes that are attached at pFirstIndex or later.
    void moveNextNodes(BodyNode* pNode, int pFirstIndex, int pIndexOffset);

    BodySegment* mBodySegment;
    BodyNode* mPreviousNode;
    int mAttachmentIndex;
    std::vector<BodyNode*> mNextNodes;
};

} // namespace pl

} // namespace dab
