/** \file body_node_tools.cpp
 */


#include "body_node_tools.h"
#include "body_node.h"

using namespace iso;

BodyNode*
BodyNodeTools::rootNode( BodyNode* pNode )
{
    BodyNode* prevNode = pNode;
    
    while( prevNode->mPreviousNode != NULL ) prevNode = prevNode->mPreviousNode;
    
    return prevNode;
}

bool
BodyNodeTools::checkSharedTree( BodyNode* pNode1, BodyNode* pNode2 )
{
    if( pNode1 == pNode2 ) return true;
    
    pNode1 = rootNode( pNode1 );
    
    bool shared = false;
    
    checkNextNodes( pNode1, pNode2, shared );
    
    return shared;
}

void
BodyNodeTools::checkNextNodes( BodyNode* pNode1, BodyNode* pNode2, bool& pShared )
{
    if( pNode1 == pNode2 )
    {
        pShared = true;
        return;
    }
    
    int nextNodeCount = pNode1->mNextNodes.size();
    
    for(int nI=0; nI<nextNodeCount; ++nI)
    {
        if( pNode1->mNextNodes[nI] == pNode2 )
        {
            pShared = true;
            return;
        }
        else checkNextNodes( pNode1->mNextNodes[nI], pNode2, pShared );
    }
}