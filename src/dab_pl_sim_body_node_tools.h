/** \file dab_pl_sim_body_node_tools.h
*/

#ifndef _dab_pl_sim_body_node_tools_h_
#define _dab_pl_sim_body_node_tools_h_

#include "dab_singleton.h"
#include <iostream>

namespace dab
{

namespace pl
{

class BodyNode;

class BodyNodeTools : public Singleton<BodyNodeTools>
{
public:
    BodyNode* rootNode(BodyNode* pNode);
    bool checkSharedTree(BodyNode* pNode1, BodyNode* pNode2);

protected:
    void checkNextNodes(BodyNode* pNode1, BodyNode* pNode2, bool& pShared);
};

};

};


#endif
