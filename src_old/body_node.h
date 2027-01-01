/** \file body_node.h
*/

#ifndef __body_node_h_
#define __body_node_h_

#include <iostream>
#include <QVector.h>

namespace iso
{

class BodySegment;
class BodyNodeTools;
    
#pragma mark BodyNode definition
    
class BodyNode
{
public:
    friend class BodyNodeTools;
    friend class SerializeTools;
    
    BodyNode( BodySegment* pBodySegment );
    ~BodyNode();
    
    BodySegment* bodySegment();
    const BodySegment* bodySegment() const;
    
    int attachmentIndex() const;
    const BodyNode* previousNode() const;
    const QVector< BodyNode* >& nextNodes() const;
    
    void merge( BodyNode* pNode );
    void append( BodyNode* pNode ); // append root of body node at end of this body node's body segment
    void attach( BodyNode* pNode ); // attach root of body node at closest location to this node's body segment
    void attach( BodyNode* pNode, unsigned int pPointIndex ); // attach root of body node at specified point of this node's body segment
    
    void detach();
    void detach( BodyNode* pNode );
    void detach( unsigned int pNodeIndex );
    
protected:
    BodyNode* mPreviousNode;
    int mAttachmentIndex; // point of attachement to previous node
    QVector< BodyNode* > mNextNodes;

    BodySegment* mBodySegment;
    
    void directAttach( BodyNode* pNode, unsigned int pPointIndex );
};
    
};

#endif
