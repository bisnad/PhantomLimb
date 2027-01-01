/** \file body_node_tools.h
*/
#ifndef _body_node_tools_h_
#define _body_node_tools_h_

#include <iso_data/iso_data_singleton.h>
#include <iostream>

namespace iso
{
    
class BodyNode;

class BodyNodeTools : public data::Singleton<BodyNodeTools>
{
public:
    BodyNode* rootNode( BodyNode* pNode );
    bool checkSharedTree( BodyNode* pNode1, BodyNode* pNode2 );
    
protected:
    void checkNextNodes( BodyNode* pNode1, BodyNode* pNode2, bool& pShared );
};
    
    
};


#endif
