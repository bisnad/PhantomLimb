/** \file body_grow_system.cpp
*/

#include "body_grow_system.h"
#include "extend_body_segment_event.h"
#include "add_body_segment_event.h"
#include "create_dir_sensor_event.h"
#include "create_length_sensor_event.h"
#include "create_dir_motor_event.h"
#include "create_length_motor_event.h"
#include "body_simulation.h"

using namespace iso;

#pragma mark GrowthPort implementation

GrowthPort::GrowthPort( GrowthPortType pPortType, GrowthNode* pNode )
: mPortType( pPortType )
, mNode( pNode )
, mValueChanged(false)
{
    if( mPortType == GrowthPortOutputType ) GrowthSystem::get().addGrowthOutputPort( this );
}

GrowthPort::~GrowthPort()
{
    if( mPortType == GrowthPortOutputType ) GrowthSystem::get().removeGrowthOutputPort( this );
}

GrowthPortType
GrowthPort::portType() const
{
    return mPortType;
}

bool
GrowthPort::valueChanged() const
{
    return mValueChanged;
}

bool
GrowthPort::isConnected() const
{
    return mConnections.size() > 0;
}

GrowthNode*
GrowthPort::node() const
{
    return mNode;
}

const QVector<GrowthConnection*>&
GrowthPort::connections() const
{
    return mConnections;
}

GrowthConnection*
GrowthPort::connect( GrowthPort* pPort, int pMaxUpdateCount )
{
    if( mPortType == GrowthPortInputType ) return NULL; // make sure this is an output port
    if( matchValue(pPort) == false ) return NULL; // make sure that the value types of the ports match
    
    // make sure that this connection does not already exist
    int connectionCount = mConnections.size();
    for(int cI=0; cI<connectionCount; ++cI)
    {
        if( mConnections[cI]->inputPort() == pPort ) return NULL;
    }

    GrowthConnection* _connection = new GrowthConnection( pPort, this, pMaxUpdateCount );
  
    addConnection( _connection );
    pPort->addConnection( _connection );
    
    return _connection;
}

void
GrowthPort::addConnection( GrowthConnection* pConnection )
{
    if( mPortType == GrowthPortOutputType )
    {
        if( mConnections.contains(pConnection) == false ) mConnections.append( pConnection );
    }
    else if( mPortType == GrowthPortInputType )
    {
        if( mConnections.size() != 0 )
        {
            mConnections[0]->outputPort()->removeConnection( mConnections[0] );
            delete mConnections[0];
            mConnections.clear();
        }
        
        mConnections.append( pConnection );
    }
}

void
GrowthPort::removeConnection( GrowthConnection* pConnection )
{
    if( mConnections.contains(pConnection) == false ) return;
    
    mConnections.remove( mConnections.indexOf(pConnection) );
}

void
GrowthPort::update()
{
    if( mPortType == GrowthPortInputType ) return;
    if( mValueChanged == false ) return;
    
    int connectionCount = mConnections.size();
    for(int cI=0; cI<connectionCount; ++cI)
    {
        mConnections[cI]->update();
    }
    
    mValueChanged = false;
}

#pragma mark GrowthConnection implementation

GrowthConnection::GrowthConnection( GrowthPort* pPortIn, GrowthPort* pPortOut, int pMaxUpdateCount )
: mPortIn( pPortIn )
, mPortOut( pPortOut )
, mMaxUpdateCount( pMaxUpdateCount )
, mCurrentUpdateCount(0)
{}

GrowthConnection::~GrowthConnection()
{}

const GrowthPort*
GrowthConnection::inputPort() const
{
    return mPortIn;
}

GrowthPort*
GrowthConnection::inputPort()
{
    return mPortIn;
}

const GrowthPort*
GrowthConnection::outputPort() const
{
    return mPortOut;
}

GrowthPort*
GrowthConnection::outputPort()
{
    return mPortOut;
}

void
GrowthConnection::update()
{
    std::cout << "GrowthConnection::update() begin\n";
    
    if( mMaxUpdateCount >= 0 && mCurrentUpdateCount >= mMaxUpdateCount ) return;

    mPortIn->copyValue( mPortOut );
    
    mCurrentUpdateCount++;
    
    std::cout << "GrowthConnection::update() end\n";
}

#pragma mark GrowthNode implementation

GrowthNode::GrowthNode()
{
    GrowthSystem::get().addGrowthNode(this);
}

GrowthNode::~GrowthNode()
{
    GrowthSystem::get().removeGrowthNode(this);
}

int
GrowthNode::inputConnectionCount() const
{
    int _inputConnectionCount = 0;
    
    int inputPortCount = mPortsIn.size();
    for(int pI=0; pI<inputPortCount; ++pI)
    {
        if( mPortsIn[pI]->isConnected() == true ) _inputConnectionCount++;
    }
    
    return _inputConnectionCount;
}

int
GrowthNode::outputConnectionCount() const
{
    int _outputConnectionCount = 0;
    
    int outputPortCount = mPortsOut.size();
    for(int pI=0; pI<outputPortCount; ++pI)
    {
        if( mPortsOut[pI]->isConnected() == true ) _outputConnectionCount++;
    }
    
    return _outputConnectionCount;
}

QVector< GrowthNode* >
GrowthNode::previousNodes() const
{
    QVector< GrowthNode* > _previousNodes;
    
    int inputPortCount = mPortsIn.size();
    for(int pI=0; pI<inputPortCount; ++pI)
    {
        if( mPortsIn[pI]->isConnected() == true )
        {
            _previousNodes.append( mPortsIn[pI]->connections()[0]->outputPort()->node() );
        }
    }
    
    return _previousNodes;
}

QVector< GrowthNode* >
GrowthNode::nextNodes() const
{
    QVector< GrowthNode* > _nextNodes;
    
    int outputPortCount = mPortsOut.size();
    for(int pI=0; pI<outputPortCount; ++pI)
    {
        if( mPortsOut[pI]->isConnected() == true )
        {
            const QVector< GrowthConnection* >& connections = mPortsOut[pI]->connections();
            int connectionCount = connections.size();
            
            for(int cI=0; cI<connectionCount; ++cI)
            {
                _nextNodes.append( connections[cI]->inputPort()->node() );
            }
        }
    }
    
    return _nextNodes;
}

void
GrowthNode::update()
{
    std::cout << "GrowthNode::update()\n";
}

GrowthConnection*
GrowthNode::connect(const base::String &pOutputPortName, iso::GrowthNode *pNode, const base::String &pInputPortName, int pMaxUpdateCount )
{    
    if( mNamedPortsOut.contains( pOutputPortName ) == false ) return NULL;
    if( pNode->mNamedPortsIn.contains(pInputPortName) == false ) return NULL;
    
    GrowthPort* _outputPort = mNamedPortsOut.value( pOutputPortName );
    GrowthPort* _inputPort = pNode->mNamedPortsIn.value( pInputPortName );
    
    std::cout << "connect out " << _outputPort << " > in " << _inputPort << "\n";
    
    return _outputPort->connect( _inputPort, pMaxUpdateCount );
}

#pragma mark GrowthSystem implementation

GrowthSystem::GrowthSystem()
{}

GrowthSystem::~GrowthSystem()
{}

void
GrowthSystem::addGrowthNode( GrowthNode* pGrowthNode )
{
    if( mGrowthNodes.contains( pGrowthNode ) == false ) mGrowthNodes.append( pGrowthNode );
}

void
GrowthSystem::removeGrowthNode( GrowthNode* pGrowthNode )
{
    if( mGrowthNodes.contains( pGrowthNode ) == true ) mGrowthNodes.remove( mGrowthNodes.indexOf( pGrowthNode ) );
}

void
GrowthSystem::addGrowthOutputPort( GrowthPort* pGrowthPort )
{
    if( pGrowthPort->portType() == GrowthPortOutputType && mGrowthOutputPorts.contains( pGrowthPort ) == false ) mGrowthOutputPorts.append( pGrowthPort );
}

void
GrowthSystem::removeGrowthOutputPort( GrowthPort* pGrowthPort )
{
    if( mGrowthOutputPorts.contains( pGrowthPort ) == true ) mGrowthOutputPorts.remove( mGrowthOutputPorts.indexOf(pGrowthPort) );
}

void
GrowthSystem::update()
{
    std::cout << "GrowthSystem::update() begin\n";
    
    // update growth nodees
    int nodeCount = mGrowthNodes.size();
    for(int nI=0; nI<nodeCount; ++nI) mGrowthNodes[nI]->update();
    
    // update node output ports
    int portCount = mGrowthOutputPorts.size();
    for(int pI=0; pI<portCount; ++pI) mGrowthOutputPorts[pI]->update();
    
    std::cout << "GrowthSystem::update() end\n";
}


//void
//GrowthSystem::update()
//{
//    std::cout << "GrowthSystem::update() begin\n";
//    
//    QVector< GrowthNode* > updateNodes;
//    QVector< GrowthNode* > nextUpdateNodes;
//    QVector< GrowthNode* > updatedNodes;
//    
//    int nodeCount, updateNodeCount, nextUpdateNodeCount, updatedNodesCount;
//    
//    // collect root nodes
//    nodeCount = mGrowthNodes.size();
//    
//    std::cout << "totalNodeCount " << nodeCount << "\n";
//    
//    for(int nI=0; nI<nodeCount; ++nI)
//    {
//        if( mGrowthNodes[nI]->inputConnectionCount() == 0 ) updateNodes.append( mGrowthNodes[nI] );
//    }
//    
//    // update root nodes
//    updateNodeCount = updateNodes.size();
//    
//    std::cout << "rootNodeCount " << updateNodeCount << "\n";
//    
//    for(int nI=0; nI<updateNodeCount; ++nI)
//    {
//        updateNodes[nI]->update();
//        updatedNodes.append( updateNodes[nI] );
//    }
//    
//    // update remaining nodes
//    while( true )
//    {
//        // collect next nodes
//        for(int nI=0; nI<updateNodeCount; ++nI)
//        {
//            QVector< GrowthNode* > nextNodes = updateNodes[nI]->nextNodes();
//            
//            int nextNodeCount = nextNodes.size();
//            
//            for(int nnI=0; nnI<nextNodeCount; ++nnI)
//            {
//                if( updatedNodes.contains( nextNodes[nnI] ) == false ) nextUpdateNodes.append( nextNodes[nnI] );
//            }
//        }
//        nextUpdateNodeCount = nextUpdateNodes.size();
//        
//        if( nextUpdateNodeCount == 0 ) break;
//        
//        // copy next update nodes to update nodes
//        updateNodes.clear();
//        for(int nI=0; nI<nextUpdateNodeCount; ++nI) updateNodes.append( nextUpdateNodes[nI] );
//        nextUpdateNodes.clear();
//        
//        // update nodes
//        updateNodeCount = updateNodes.size();
//        for(int nI=0; nI<updateNodeCount; ++nI)
//        {
//            updateNodes[nI]->update();
//            updatedNodes.append( updateNodes[nI] );
//        }
//    }
// 
//    // update node output ports
//    int portCount = mGrowthOutputPorts.size();
//    for(int pI=0; pI<portCount; ++pI)
//    {
//        mGrowthOutputPorts[pI]->update();
//    }
//    
//    std::cout << "GrowthSystem::update() end\n";
//}

#pragma mark AddSegmentNode implementation

QVector< base::String > AddSegmentNode::sSegments;

AddSegmentNode::AddSegmentNode()
{
    mSegmentPortIn = addInputPort("segment",  base::String() );
    mRootPosPortIn = addInputPort("rootPosition", vis2::Vector3f( 0.5, 0.5, 0.0 ) );
    mRootFixedPortIn = addInputPort("rootFixed", false );
    mDirPortIn = addInputPort("direction", vis2::Vector3f( 0.1, 0.0, 0.0 ) );
    mWidthPortIn = addInputPort("width", 0.1f );
    mAttachPointIn = addInputPort("attachmentPoint", -1 );
    
    mOldSegmentPortOut = addOutputPort("prevSegment",  base::String() );
    mNewSegmentPortOut = addOutputPort("newSegment",  base::String() );
}

AddSegmentNode::~AddSegmentNode()
{}

void
AddSegmentNode::update()
{
    if( mSegmentPortIn->valueChanged() == false ) return;
    
    std::cout << "AddSegmentNode::update() begin\n";
    
    const base::String& prevSegmentName = mSegmentPortIn->value();
    const vis2::Vector3f& rootPos = mRootPosPortIn->value();
    bool rootFixed = mRootFixedPortIn->value();
    const vis2::Vector3f& direction = mDirPortIn->value();
    float width = mWidthPortIn->value();
    int attachmentPoint = mAttachPointIn->value();
    
    base::String newSegmentName = base::String("seg%1").arg( sSegments.size() );
    
    std::cout << "segName " <<  prevSegmentName.toStdString() << " newSegName " << newSegmentName.toStdString() << "\n";
    
    if( prevSegmentName.isEmpty() == true )
    {
        BodySimulation::get().event().addEvent( new AddBodySegmentEvent( prevSegmentName, rootPos, direction, rootFixed, width ) );
        
        mNewSegmentPortOut->setValue(newSegmentName);
    }
    else
    {
        BodySimulation::get().event().addEvent( new AddBodySegmentEvent( newSegmentName, direction, width, prevSegmentName, attachmentPoint, 2000.0 ) );
        
        mOldSegmentPortOut->setValue(prevSegmentName);
        mNewSegmentPortOut->setValue(newSegmentName);
    }
    
    sSegments.append( newSegmentName );
    
    std::cout << "AddSegmentNode::update() end\n";
}

#pragma mark ExtendSegmentNode implementation

ExtendSegmentNode::ExtendSegmentNode()
{
    mSegmentPortIn = addInputPort("segment",  base::String() );
    mDirPortIn = addInputPort("direction", vis2::Vector3f( 0.05, 0.0, 0.0 ) );
    mWidthPortIn = addInputPort("width", 1.0f );
    mPrevWidthPortIn = addInputPort("prevWidth", 1.0f );
    mPointMassPortIn = addInputPort("pointMass", 0.1f );
    mSpringLengthStiffnessPortIn = addInputPort("springLengthStiffness", 0.9f );
    mSpringDirStiffnessPortIn = addInputPort("springDirStiffness", 0.1f );
    mSpringDampingPortIn = addInputPort("springDamping", 0.3f );
    
    mSegmentPortOut = addOutputPort("segment",  base::String() );
}

ExtendSegmentNode::~ExtendSegmentNode()
{}
    
void
ExtendSegmentNode::update()
{
    //if( mSegmentPortIn->valueChanged() == false ) return;
    
    std::cout << "ExtendSegmentNode::update() begin\n";
    
    const base::String& segmentName = mSegmentPortIn->value();
    const vis2::Vector3f& direction = mDirPortIn->value();
    float width = mWidthPortIn->value();
    float prevWidth = mPrevWidthPortIn->value();
    float pointMass = mPointMassPortIn->value();
    float springLengthStiffness = mSpringLengthStiffnessPortIn->value();
    float springDirStiffness = mSpringDirStiffnessPortIn->value();
    float springDamping = mSpringDampingPortIn->value();

    std::cout << " seg " << segmentName.toStdString() << " dir " << direction << " width " << width << " prevWidth " << prevWidth << "\n";
    
    BodySimulation::get().event().addEvent( new ExtendBodySegmentEvent( segmentName, direction, width, prevWidth, pointMass, springLengthStiffness, springDirStiffness, springDamping, 2000.0 ) );
    
    mSegmentPortOut->setValue(segmentName);
    
    std::cout << "ExtendSegmentNode::update() end\n";
}
    
//protected:
//    ValueGrowthPort< base::String >* mSegmentPortIn;
//    ValueGrowthPort< vis2::Vector3f >* mDirPortIn;
//    ValueGrowthPort< float >* mPointMassPortIn;
//    ValueGrowthPort< float >* mSpringLengthStiffnessPortIn;
//    ValueGrowthPort< float >* mSpringLengthAngleStiffnessPortIn;
//    ValueGrowthPort< float >* mSpringDampingPortIn;
//    ValueGrowthPort< float >* mWidthPortIn;
//    ValueGrowthPort< float >* mPrevWidthPortIn;
//    
//    ValueGrowthPort< base::String >* mSegmentPortOut;
//    
//    //ExtendBodySegmentEvent( double pTime, const base::String& pSegmentNamex, const vis2::Vector3f& pDirection, float pPointMass, float pSpringLengthStiffness, float pSpringAngleStiffness, float pSpringDamping, float pWidth, float pPrevWidth, float pDuration );

