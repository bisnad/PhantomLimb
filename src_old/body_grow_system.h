/** \file body_grow_system.h
*/

#ifndef _body_grow_system_h_
#define _body_grow_system_h_

#include <iostream>
#include <QVector>
#include <iso_event/iso_event.h>
#include <iso_data/iso_data_singleton.h>
#include "body_segment.h"

namespace iso
{
    
class GrowthNode;
class GrowthConnection;
    
#pragma mark GrowthPort definition
    
enum GrowthPortType
{
    GrowthPortInputType,
    GrowthPortOutputType
};
    
class GrowthPort
{
public:
    GrowthPort( GrowthPortType pPortType, GrowthNode* pNode );
    virtual ~GrowthPort();
    
    GrowthPortType portType() const;
    bool valueChanged() const;
    bool isConnected() const;
    GrowthNode* node() const;
    const QVector<GrowthConnection*>& connections() const;
    
    GrowthConnection* connect( GrowthPort* pPort, int pMaxUpdateCount );
    
    virtual bool matchValue( GrowthPort* pPort ) = 0;
    virtual void copyValue( GrowthPort* pPort ) = 0;
    
    void update();
    
protected:
    void addConnection( GrowthConnection* pConnection );
    void removeConnection( GrowthConnection* pConnection );
    
    GrowthPortType mPortType;
    GrowthNode* mNode;
    QVector< GrowthConnection* > mConnections;

    bool mValueChanged;
};
    
#pragma mark ValueGrowthPort definition
    
template< typename ValueType >
class ValueGrowthPort : public GrowthPort
{
public:
    ValueGrowthPort( GrowthPortType pPortType, GrowthNode* pNode, const ValueType& pValue );
    ~ValueGrowthPort();
    
    const ValueType& value() const;
    ValueType& value();
    
    bool matchValue( GrowthPort* pPort );
    void copyValue( GrowthPort* pPort );
    void setValue( const ValueType& pValue );
    
protected:
    ValueType mValue;
};

    
#pragma mark GrowthConnection definition
    
class GrowthConnection
{
public:
    GrowthConnection( GrowthPort* pPortIn, GrowthPort* pPortOut, int pMaxUpdateCount );
    ~GrowthConnection();
    
    const GrowthPort* inputPort() const;
    GrowthPort* inputPort();
    const GrowthPort* outputPort() const;
    GrowthPort* outputPort();
    
    void update();
    
protected:
    GrowthPort* mPortIn;
    GrowthPort* mPortOut;
    int mMaxUpdateCount;
    int mCurrentUpdateCount;
};
    
#pragma mark GrowthNode definition
    
class GrowthNode
{
public:
    GrowthNode();
    ~GrowthNode();
    
    virtual void update();
    
    int inputConnectionCount() const;
    int outputConnectionCount() const;
    
    template < typename ValueType > void setPort( const base::String& pInputPortName, const ValueType& pValue );
    
    QVector< GrowthNode* > previousNodes() const;
    QVector< GrowthNode* > nextNodes() const;
    
    template < typename ValueType > ValueGrowthPort< ValueType >* inputPort( const base::String& pPortName );
    template < typename ValueType > ValueGrowthPort< ValueType >* outputPort( const base::String& pPortName );
    
    template < typename ValueType > ValueGrowthPort< ValueType >* addInputPort( const base::String& pPortName, const ValueType& pValue );
    template < typename ValueType > ValueGrowthPort< ValueType >* addOutputPort( const base::String& pPortName, const ValueType& pValue );
    
    GrowthConnection* connect( const base::String& pOutputPortName, GrowthNode* pNode, const base::String& pInputPortName, int pMaxUpdateCount );
    
protected:
    QVector< GrowthPort* > mPortsIn;
    QVector< GrowthPort* > mPortsOut;
    
    QHash< base::String, GrowthPort* > mNamedPortsIn;
    QHash< base::String, GrowthPort* > mNamedPortsOut;
};
    
#pragma mark GrowthSystem definition
    
class GrowthSystem : public data::Singleton< GrowthSystem >
{
public:
    GrowthSystem();
    ~GrowthSystem();
    
    void addGrowthNode( GrowthNode* pGrowthNode );
    void removeGrowthNode( GrowthNode* pGrowthNode );
    
    void addGrowthOutputPort( GrowthPort* pGrowthPort );
    void removeGrowthOutputPort( GrowthPort* pGrowthPort );
    
    void update();
    
protected:
    QVector< GrowthNode* > mGrowthNodes;
    QVector< GrowthPort* > mGrowthOutputPorts;
};
    
#pragma mark AddValueNode definition

template< typename ValueType >
class AddValueNode : public GrowthNode
{
public:
    AddValueNode();
    ~AddValueNode();
    
    void update();
    
protected:
    ValueGrowthPort< ValueType >* mValue1PortIn;
    ValueGrowthPort< ValueType >* mValue2PortIn;
    ValueGrowthPort< ValueType >* mValuePortOut;
};

#pragma mark AddSegmentNode definition

class AddSegmentNode : public GrowthNode
{
public:
    AddSegmentNode();
    ~AddSegmentNode();
    
    void update();
    
protected:
    static QVector< base::String > sSegments;
    
    ValueGrowthPort< vis2::Vector3f >* mRootPosPortIn;
    ValueGrowthPort< bool >* mRootFixedPortIn;
    ValueGrowthPort< vis2::Vector3f >* mDirPortIn;
    ValueGrowthPort< float >* mWidthPortIn;
    ValueGrowthPort< int >* mAttachPointIn;
    ValueGrowthPort< base::String >* mSegmentPortIn;
    ValueGrowthPort< base::String >* mOldSegmentPortOut;
    ValueGrowthPort< base::String >* mNewSegmentPortOut;
};

#pragma mark ExtendSegmentNode definition
    
class ExtendSegmentNode : public GrowthNode
{
public:
    ExtendSegmentNode();
    ~ExtendSegmentNode();
    
    void update();
    
protected:
    ValueGrowthPort< base::String >* mSegmentPortIn;
    ValueGrowthPort< vis2::Vector3f >* mDirPortIn;
    ValueGrowthPort< float >* mPointMassPortIn;
    ValueGrowthPort< float >* mSpringLengthStiffnessPortIn;
    ValueGrowthPort< float >* mSpringDirStiffnessPortIn;
    ValueGrowthPort< float >* mSpringDampingPortIn;
    ValueGrowthPort< float >* mWidthPortIn;
    ValueGrowthPort< float >* mPrevWidthPortIn;

    ValueGrowthPort< base::String >* mSegmentPortOut;
    
    //ExtendBodySegmentEvent( double pTime, const base::String& pSegmentNamex, const vis2::Vector3f& pDirection, float pPointMass, float pSpringLengthStiffness, float pSpringAngleStiffness, float pSpringDamping, float pWidth, float pPrevWidth, float pDuration );
};

    
#pragma mark ValueGrowthPort implementation

template< typename ValueType >
ValueGrowthPort< ValueType >::ValueGrowthPort( GrowthPortType pPortType, GrowthNode* pNode, const ValueType& pValue )
    : GrowthPort( pPortType, pNode )
    , mValue( pValue )
{
    GrowthPort::mValueChanged = true;
}

template< typename ValueType >
ValueGrowthPort< ValueType >::~ValueGrowthPort()
{}
  
template< typename ValueType >
const ValueType&
ValueGrowthPort< ValueType >::value() const
{
    mValueChanged = false;
    
    return mValue;
}
    
template< typename ValueType >
ValueType&
ValueGrowthPort< ValueType >::value()
{
    mValueChanged = false;
    
    return mValue;
}
   
template< typename ValueType >
bool
ValueGrowthPort< ValueType >::matchValue( GrowthPort* pPort )
{
    return dynamic_cast< ValueGrowthPort< ValueType >* >( pPort ) != NULL;
}
    
template< typename ValueType >
void
ValueGrowthPort< ValueType >::copyValue( GrowthPort* pPort )
{
    ValueGrowthPort< ValueType >* _valuePort = dynamic_cast< ValueGrowthPort< ValueType >* >( pPort );
    
    if( _valuePort == NULL ) return;
    
    this->setValue( _valuePort->value() );
}
    
template< typename ValueType >
void
ValueGrowthPort< ValueType >::setValue( const ValueType& pValue )
{
    mValue = pValue;
    mValueChanged = true;
}
    
#pragma mark GrowthNode implementation

template < typename ValueType >
void
GrowthNode::setPort( const base::String& pInputPortName, const ValueType& pValue )
{
    if( mNamedPortsIn.contains( pInputPortName ) == false ) return;
    
    ValueGrowthPort<ValueType>* _port = dynamic_cast< ValueGrowthPort<ValueType>* >( mNamedPortsIn.value( pInputPortName ) );

    if( _port == NULL ) return;
    
    _port->setValue( pValue );
}
    
template < typename ValueType >
ValueGrowthPort< ValueType >*
GrowthNode::inputPort( const base::String& pPortName )
{
    if( mNamedPortsIn.contains( pPortName ) == false ) return NULL;
    return dynamic_cast< ValueGrowthPort< ValueType >* >( mNamedPortsIn.value( pPortName ) );
}
    
template < typename ValueType >
ValueGrowthPort< ValueType >*
GrowthNode::outputPort( const base::String& pPortName )
{
    if( mNamedPortsOut.contains( pPortName ) == false ) return NULL;
    return dynamic_cast< ValueGrowthPort< ValueType >* >( mNamedPortsOut.value( pPortName ) );
}
    
template < typename ValueType >
ValueGrowthPort< ValueType >*
GrowthNode::addInputPort( const base::String& pPortName, const ValueType& pValue )
{
    ValueGrowthPort< ValueType >* _port = new ValueGrowthPort< ValueType >( GrowthPortInputType, this, pValue );
    
    mPortsIn.append( _port );
    mNamedPortsIn.insert( pPortName, _port );
    
    return _port;
}
    
template < typename ValueType >
ValueGrowthPort< ValueType >*
GrowthNode::addOutputPort( const base::String& pPortName, const ValueType& pValue )
{
    ValueGrowthPort< ValueType >* _port = new ValueGrowthPort< ValueType >( GrowthPortOutputType, this, pValue );
    
    mPortsOut.append( _port );
    mNamedPortsOut.insert( pPortName, _port );
    
    return _port;
}
    
#pragma mark AddValueNode implementation
    
    
template< typename ValueType >
AddValueNode<ValueType>::AddValueNode()
{
    ValueType _zero( 0.0 );
    
    mValue1PortIn = addInputPort("value1", _zero );
    mValue2PortIn = addInputPort("value2", _zero );

    mValuePortOut = addOutputPort("value", _zero );
}
    
template< typename ValueType >
AddValueNode<ValueType>::~AddValueNode()
{}
        
template< typename ValueType >
void
AddValueNode<ValueType>::update()
{
    std::cout << "value1Port " << mValue1PortIn << " : " << mValue1PortIn->valueChanged() << " value2Port " << mValue2PortIn << " : " << mValue2PortIn->valueChanged() << "\n";
    
    if( mValue1PortIn->valueChanged() == false && mValue2PortIn->valueChanged() == false ) return;
    
    std::cout << "AddValueNode::update() begin\n";
    
    const ValueType& value1 = mValue1PortIn->value();
    const ValueType& value2 = mValue2PortIn->value();
    
    std::cout << "value1 " << value1 << " + value2 " << value2 << " = " << ( value1 + value2 ) << "\n";
    
    mValuePortOut->setValue( value1 + value2 );
    
    std::cout << "AddValueNode::update() end\n";
}
    
};

#endif
