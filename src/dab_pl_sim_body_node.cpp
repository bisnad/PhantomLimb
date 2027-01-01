/** \file dab_pl_sim_body_node.cpp
 */

#include "dab_pl_sim_body_node.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_spring_simulation.h"
#include "dab_pl_sim_body_node_tools.h"
#include "dab_pl_sim_body_simulation.h"

using namespace dab;
using namespace dab::pl;

#pragma mark BodyNode implementation

BodyNode::BodyNode( BodySegment* pBodySegment )
: mBodySegment( pBodySegment )
, mPreviousNode(nullptr)
, mAttachmentIndex( -1 )
{
    //std::cout << "BodyNode::BodyNode " << pBodySegment->name().toStdString() << "\n";
    
    mBodySegment->mBodyNode = this;
    
    BodySimulation::get().addBodyNode(this);
}

BodyNode::~BodyNode()
{
    BodySimulation::get().removeBodyNode(this);
    
    detach();
    
    mBodySegment->mBodyNode = NULL;
}

BodySegment*
BodyNode::bodySegment()
{
    return mBodySegment;
}


const BodySegment*
BodyNode::bodySegment() const
{
    return mBodySegment;
}

int
BodyNode::attachmentIndex() const
{
    return mAttachmentIndex;
}

const BodyNode*
BodyNode::previousNode() const
{
    return mPreviousNode;
}

const QVector< BodyNode* >&
BodyNode::nextNodes() const
{
    return mNextNodes;
}

void
BodyNode::merge( BodyNode* pNode )
{
    // TODO
    
//    if( BodyNodeTools::get().checkSharedTree( this, pNode) == true ) return;
//    
//    int mergeNodeNextNodeCount = pNode->mNextNodes.size();
//    
//    for(int nI=0; nI<mergeNodeNextNodeCount; nI++)
//    {
//        mNextNodes.append( pNode->mNextNodes[nI] );
//    }
}

void
BodyNode::append( BodyNode* pNode )
{
    if( mNextNodes.contains( pNode ) ) return;
    if( mBodySegment->mSprings.size() == 0 ) return;
    
    //std::cout << "BodyNode " << this << " append " << pNode << "\n";
    
    BodySegment* attachSegment = pNode->mBodySegment;
    
    int springCount = mBodySegment->mSprings.size();

    //std::cout << "springCount " << springCount << "\n";
    
    DirSpring3D* attachmentSpring = attachSegment->mSprings[0];
    DirSpring3D* prevSpring = mBodySegment->mSprings[ springCount - 1 ];
    
    MassPoint3D* attachPoint = prevSpring->massPoint2();
    int attachPointIndex = springCount;
    
    vis2::Vector3f newSpringRestDir = MathTools::rel2absDirection(prevSpring->direction(), attachmentSpring->restDir());
    
    SpringSimulation3D::get().removeSpring(attachmentSpring);
    
    attachmentSpring->setMassPoint1( attachPoint );
    attachmentSpring->setRestDir(newSpringRestDir);
    
    SpringSimulation3D::get().addSpring(attachmentSpring);
    
    mNextNodes.append( pNode );
    pNode->mPreviousNode = this;
    pNode->mAttachmentIndex = attachPointIndex;
}

void
BodyNode::attach( BodyNode* pNode )
{
    if( mNextNodes.contains( pNode ) ) return;
    if( mBodySegment->mSprings.size() == 0 ) return;
    
    //std::cout << "BodyNode " << this << " attach " << pNode << "\n";
    
    BodySegment* attachSegment = pNode->mBodySegment;
    
    DirSpring3D* attachmentSpring = attachSegment->mSprings[0];
    DirSpring3D* prevSpring;
    
    MassPoint3D* attachSegmentRootPoint = attachmentSpring->massPoint1();
    const vis2::Vector3f& rootPointPos = attachSegmentRootPoint->position();
    
    MassPoint3D* attachPoint;
    MassPoint3D* currPoint;
    int attachPointIndex;
    float minDist;
    float currDist;
    int springCount = mBodySegment->mSprings.size();
    
    prevSpring = mBodySegment->mSprings[0];
    attachPoint = prevSpring->massPoint1();
    attachPointIndex = 0;
    minDist = ( attachPoint->position() - rootPointPos ).lengthSquared();
    
    for(int sI=0; sI<springCount; ++sI)
    {
        currPoint = mBodySegment->mSprings[sI]->massPoint2();
        currDist = ( currPoint->position() - rootPointPos ).lengthSquared();
        
        if( currDist < minDist )
        {
            prevSpring = mBodySegment->mSprings[sI];
            attachPoint = currPoint;
            attachPointIndex = sI + 1;
            minDist = currDist;
        }
    }
    
    vis2::Vector3f newSpringRestDir = MathTools::rel2absDirection(prevSpring->direction(), attachmentSpring->restDir());    
    
    SpringSimulation3D::get().removeSpring(attachmentSpring);
    
    attachmentSpring->setMassPoint1( attachPoint );
    attachmentSpring->setRestDir(newSpringRestDir);
    
    SpringSimulation3D::get().addSpring(attachmentSpring);
    
    mNextNodes.append( pNode );
    pNode->mPreviousNode = this;
    pNode->mAttachmentIndex = attachPointIndex;
    
    //std::cout << "pNode " << pNode << " attachment Index " << pNode->mAttachmentIndex << "\n";
}

void
BodyNode::attach( BodyNode* pNode, unsigned int pPointIndex )
{
    if( mNextNodes.contains( pNode ) ) return;
    if( pPointIndex > mBodySegment->mSprings.size() ) return;
    if( pPointIndex < 0 ) pPointIndex = mBodySegment->mSprings.size() - 1;
    
    //std::cout << "BodyNode " << this << " attach " << pNode << " pointIndex " << pPointIndex << "\n";
    
    BodySegment* attachSegment = pNode->mBodySegment;
    
    DirSpring3D* attachmentSpring = attachSegment->mSprings[0];
    DirSpring3D* prevSpring;
    
    MassPoint3D* attachSegmentRootPoint = attachmentSpring->massPoint1();
    const vis2::Vector3f& rootPointPos = attachSegmentRootPoint->position();
    
    MassPoint3D* attachPoint;
    
    if( pPointIndex == 0 )
    {
        prevSpring = mBodySegment->mSprings[0];
        attachPoint = prevSpring->massPoint1();
    }
    else
    {
        prevSpring = mBodySegment->mSprings[ static_cast<int>( pPointIndex ) - 1 ];
        attachPoint = prevSpring->massPoint2();
    }
    
    int attachPointIndex = pPointIndex;
    
    //vis2::Vector3f newSpringRestDir = MathTools::rel2absDirection(prevSpring->direction(), attachmentSpring->restDir());
    vis2::Vector3f newSpringRestDir = MathTools::abs2relDirection(prevSpring->direction(), attachmentSpring->restDir());
    
    SpringSimulation3D::get().removeSpring(attachmentSpring);
    
    attachmentSpring->setMassPoint1( attachPoint );
    attachmentSpring->setRestDir(newSpringRestDir);
    attachmentSpring->update();
    
    SpringSimulation3D::get().addSpring(attachmentSpring);
    
    mNextNodes.append( pNode );
    pNode->mPreviousNode = this;
    pNode->mAttachmentIndex = attachPointIndex;
    
    //std::cout << "pNode " << pNode << " attachment Index " << pNode->mAttachmentIndex << "\n";
}

void
BodyNode::directAttach( BodyNode* pNode, unsigned int pPointIndex )
{
    if( mNextNodes.contains( pNode ) ) return;
    if( pPointIndex > mBodySegment->mSprings.size() ) return;
    if( pPointIndex < 0 ) pPointIndex = mBodySegment->mSprings.size() - 1;
    
    //std::cout << "BodyNode " << this << " attach " << pNode << " pointIndex " << pPointIndex << "\n";
    
    BodySegment* attachSegment = pNode->mBodySegment;
    
    DirSpring3D* attachmentSpring = attachSegment->mSprings[0];
    DirSpring3D* prevSpring;
    
    MassPoint3D* attachSegmentRootPoint = attachmentSpring->massPoint1();
    const vis2::Vector3f& rootPointPos = attachSegmentRootPoint->position();
    
    MassPoint3D* attachPoint;
    
    if( pPointIndex == 0 )
    {
        prevSpring = mBodySegment->mSprings[0];
        attachPoint = prevSpring->massPoint1();
    }
    else
    {
        prevSpring = mBodySegment->mSprings[ static_cast<int>( pPointIndex ) - 1 ];
        attachPoint = prevSpring->massPoint2();
    }
    
    int attachPointIndex = pPointIndex;
    
    //vis2::Vector3f newSpringRestDir = MathTools::rel2absDirection(prevSpring->direction(), attachmentSpring->restDir());
    //vis2::Vector3f newSpringRestDir = MathTools::abs2relDirection(prevSpring->direction(), attachmentSpring->restDir());
    vis2::Vector3f newSpringRestDir = attachmentSpring->restDir();
    
    SpringSimulation3D::get().removeSpring(attachmentSpring);
    
    attachmentSpring->setMassPoint1( attachPoint );
    attachmentSpring->setRestDir(newSpringRestDir);
    attachmentSpring->update();
    
    SpringSimulation3D::get().addSpring(attachmentSpring);
    
    mNextNodes.append( pNode );
    pNode->mPreviousNode = this;
    pNode->mAttachmentIndex = attachPointIndex;
    
    //std::cout << "pNode " << pNode << " attachment Index " << pNode->mAttachmentIndex << "\n";
}


void
BodyNode::detach()
{
    if( mPreviousNode != NULL )
    {
        mPreviousNode->detach( this );
    }
    
    while( mNextNodes.size() > 0 ) detach( mNextNodes[0] );
    
    mNextNodes.clear();
}

void
BodyNode::detach( BodyNode* pNode )
{
    // TODO: change restdir of detached spring
    
    if( mNextNodes.contains( pNode ) == false ) return;
    
    BodyNode* nextNode = pNode;
    
    BodySegment* nextSegment = nextNode->mBodySegment;
    Spring3D* nextSpring = nextSegment->mSprings[0];
    
    SpringSimulation3D::get().removeSpring(nextSpring);
    
    nextSpring->setMassPoint1( new MassPoint3D( *( nextSpring->massPoint1() ) ) );
    
    SpringSimulation3D::get().addSpring(nextSpring);
    
    nextNode->mPreviousNode = NULL;
    nextNode->mAttachmentIndex = -1;
    
    mNextNodes.remove( mNextNodes.indexOf( nextNode ) );
    
    SpringSimulation3D::get().removeSpring( nextSpring );
    SpringSimulation3D::get().addSpring( nextSpring );
    
    nextSegment->fixRoot(false);
}

void
BodyNode::detach( unsigned int pNodeIndex )
{
    // TODO: change restdir of detached spring
    
    if( mNextNodes.size() <= pNodeIndex ) return;
    
    BodyNode* nextNode = mNextNodes[ pNodeIndex ];
    
    BodySegment* nextSegment = nextNode->mBodySegment;
    Spring3D* nextSpring = nextSegment->mSprings[0];
    
    SpringSimulation3D::get().removeSpring(nextSpring);
        
    nextSpring->setMassPoint1( new MassPoint3D( *( nextSpring->massPoint1() ) ) );
    
    SpringSimulation3D::get().addSpring(nextSpring);
    
    nextNode->mPreviousNode = NULL;
    nextNode->mAttachmentIndex = -1;
    
    mNextNodes.remove( pNodeIndex );
}
