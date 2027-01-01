/** \file dab_pl_sim_body_node.cpp
*/

#include "dab_pl_sim_body_node.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_spring_simulation.h"

#include <algorithm>

using namespace dab;
using namespace dab::pl;

BodyNode::BodyNode(BodySegment* pBodySegment)
: mBodySegment(pBodySegment)
, mPreviousNode(nullptr)
, mAttachmentIndex(-1)
{}

BodyNode::~BodyNode()
{
    detach();
}

void
BodyNode::append(BodyNode* pNode)
{
    attach(pNode, static_cast<int>(mBodySegment->springs().size()), true);
}

void
BodyNode::attach(BodyNode* pNode)
{
    if (mBodySegment->springs().empty() || pNode->mBodySegment->springs().empty()) return;

    const Vectorf<3> rootPosition = pNode->mBodySegment->massPoint(0)->position();
    const int pointCount = static_cast<int>(mBodySegment->springs().size()) + 1;
    int closestIndex = 0;
    float minDistance = 0.0f;

    for (int pI = 0; pI < pointCount; ++pI)
    {
        const float distance = (mBodySegment->massPoint(pI)->position() - rootPosition).squaredNorm();

        if (pI == 0 || distance < minDistance)
        {
            closestIndex = pI;
            minDistance = distance;
        }
    }

    attach(pNode, closestIndex, true);
}

void
BodyNode::attach(BodyNode* pNode, int pPointIndex)
{
    attach(pNode, pPointIndex, true);
}

void
BodyNode::directAttach(BodyNode* pNode, int pPointIndex)
{
    attach(pNode, pPointIndex, false);
}

void
BodyNode::attach(BodyNode* pNode, int pPointIndex, bool pKeepWorldDir)
{
    const int springCount = static_cast<int>(mBodySegment->springs().size());

    if (springCount == 0 || pNode->mBodySegment->springs().empty()) return;
    if (pPointIndex < 0 || pPointIndex > springCount) return;
    if (pNode->mPreviousNode == this || isBelow(pNode)) return;

    if (pNode->mPreviousNode != nullptr) pNode->mPreviousNode->detach(pNode);

    pNode->moveRoot(mBodySegment->massPoint(pPointIndex), pKeepWorldDir);
    pNode->mPreviousNode = this;
    pNode->mAttachmentIndex = pPointIndex;
    mNextNodes.push_back(pNode);
}

void
BodyNode::detach()
{
    if (mPreviousNode != nullptr) mPreviousNode->detach(this);

    while (!mNextNodes.empty()) detach(mNextNodes.front());
}

void
BodyNode::detach(BodyNode* pNode)
{
    const auto entry = std::find(mNextNodes.begin(), mNextNodes.end(), pNode);
    if (entry == mNextNodes.end()) return;

    mNextNodes.erase(entry);
    pNode->mPreviousNode = nullptr;
    pNode->mAttachmentIndex = -1;

    pNode->moveRoot(new MassPoint(*pNode->mBodySegment->massPoint(0)), true);
    pNode->mBodySegment->fixRoot(false);
}

void
BodyNode::detach(unsigned int pNodeIndex)
{
    if (pNodeIndex < mNextNodes.size()) detach(mNextNodes[pNodeIndex]);
}

bool
BodyNode::isBelow(const BodyNode* pNode) const
{
    for (const BodyNode* node = this; node != nullptr; node = node->mPreviousNode)
    {
        if (node == pNode) return true;
    }

    return false;
}

void
BodyNode::moveRoot(MassPoint* pMassPoint, bool pKeepWorldDir)
{
    for (BodyNode* node : mNextNodes)
    {
        if (node->mAttachmentIndex == 0) node->moveRoot(pMassPoint, pKeepWorldDir);
    }

    moveSpring(mBodySegment->spring(0), pMassPoint, pKeepWorldDir);
}

void
BodyNode::moveSpring(DirSpring* pSpring, MassPoint* pMassPoint, bool pKeepWorldDir)
{
    SpringSimulation& simulation = SpringSimulation::get();
    MassPoint* oldPoint = pSpring->massPoint1();
    if (pMassPoint == oldPoint) return; // usually the case when a creature is restored from a file

    // without a previous spring, the rest direction is a direction in space
    AngledSpring* angledSpring = dynamic_cast<AngledSpring*>(pSpring);
    Vectorf<3> dir = pSpring->restDir();
    Eigen::Matrix3f frame;
    if (pKeepWorldDir && angledSpring != nullptr) frame = angledSpring->worldRestFrame();
    else if (pKeepWorldDir) dir = pSpring->prevFrame() * dir;

    simulation.removeSpring(pSpring);
    pSpring->setMassPoint1(pMassPoint);

    if (pKeepWorldDir && angledSpring != nullptr) angledSpring->setWorldRestFrame(frame);
    else pSpring->setRestDir(pKeepWorldDir ? Vectorf<3>(pSpring->prevFrame().transpose() * dir) : dir);
    simulation.addSpring(pSpring);

    if (oldPoint->springs().empty()) delete oldPoint;
}

void
BodyNode::moveNextNodes(BodyNode* pNode, int pFirstIndex, int pIndexOffset)
{
    std::vector<BodyNode*> remainingNodes;

    for (BodyNode* node : mNextNodes)
    {
        if (node->mAttachmentIndex >= pFirstIndex)
        {
            node->mPreviousNode = pNode;
            node->mAttachmentIndex += pIndexOffset;
            pNode->mNextNodes.push_back(node);
        }
        else remainingNodes.push_back(node);
    }

    mNextNodes = remainingNodes;
}
