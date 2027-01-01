/** \file body_segment.h
 * manages the mechanical properties of a single body segment
 */


#ifndef _body_segment_h_
#define _body_segment_h_

#include <iso_visual2/iso_vis_math_vector.h>
#include "spring_simulation.h"
#include <iostream>

namespace iso
{

class BodyNode;
class MotorNeuron;
class SensorNeuron;
    
class BodySegment
{
public:
	friend class BodyNode;
    friend class SerializeTools;
    
    BodySegment( const vis2::Vector3f& pRootPosition );
	BodySegment( QVector< DirSpring3D* > pSprings );
    BodySegment( QVector< DirSpring3D* > pSprings, QVector<float> pWidthProfile );
    BodySegment( const base::String& pName, const vis2::Vector3f& pRootPosition );
	BodySegment( const base::String& pName, QVector< DirSpring3D* > pSprings );
    BodySegment( const base::String& pName, QVector< DirSpring3D* > pSprings, QVector<float> pWidthProfile );
    BodySegment( const base::String& pName, const vis2::Vector3f& pRootPosition, const vis2::Vector3f& pDirection, float pStartWidth, float pEndWidth );
    BodySegment( const base::String& pName, BodySegment* pPreviousSegment, unsigned int pPointIndex, const vis2::Vector3f& pDirection, float pStartWidth, float pEndWidth  );
    
	~BodySegment();
    
    const base::String& name() const;
    int id() const;
    
    BodyNode* node();
    const BodyNode* node() const;
	
    int springIndex( const DirSpring3D* pSpring ) const;
    const DirSpring3D* spring( unsigned int pSpringIndex ) const;
    DirSpring3D* spring( unsigned int pSpringIndex );
	const QVector< DirSpring3D* >& springs() const;
    
    const MassPoint3D* massPoint( unsigned int pMassPointIndex ) const;
    MassPoint3D* massPoint( unsigned int pMassPointIndex );
    
    const QVector< float >& widthProfile() const;
    
	static void configureSpringLength( float pSpringLength );
	static void configureSpringLengthStiffness( float pSpringLengthStiffness );
	static void configureSpringDirStiffness( float pSpringDirStiffness );
	static void configureSpringDamping( float pSpringDamping );
	static void configurePointMass( float pPointMass );
    static void configureWidth( float pWidth );
    
	void setSpringLength( float pSpringLength );
	void setSpringLengthStiffness( float pSpringLengthStiffness );
	void setSpringDirStiffness( float pSpringDirStiffness );
	void setSpringDamping( float pSpringDamping );
	void setPointMass( float pPointMass );
	void fixRoot( bool pFixed );
	void fixTip( bool pFixed );
    void setWidth( float pWidth );
    
    void setSpringLength( int pSpringIndex, float pSpringLength );
	void setSpringLengthStiffness( int pSpringIndex, float pSpringLengthStiffness );
	void setSpringDirStiffness( int pSpringIndex, float pSpringDirStiffness );
	void setSpringDamping( int pSpringIndex, float pSpringDamping );
	void setPointMass( int pPointIndex, float pPointMass );
    void setWidth( int pWidthIndex, float pWidth );
    void setWidthProfile( const vis2::Arrayf& pWidthProfile );
    
    void setDir( int pSpringIndex, const vis2::Vector3f& pDir );
    void addDir( int pSpringIndex, const vis2::Vector3f& pDir );
	
    void extend( const vis2::Vector3f& pDirection, float pWidth = -1.0 );
    void extend( const vis2::Vector3f& pDirection, float pMassPointMass, float pSpringLengthStiffness, float pSpringAngleStiffness, float pSpringDamping, float pWidth = -1.0 );
    void shorten();
    
	BodySegment* fracture( int pIndex );
	BodySegment* fracture( const vis2::Vector3f& pPosition );
    BodySegment* fracture( int pIndex, const base::String& pName );
	BodySegment* fracture( const vis2::Vector3f& pPosition, const base::String& pName );
    void append( BodySegment* pSegment ); // appends the segment
    void attach( BodySegment* pSegment ); // attaches the segment at closest point
    void attach( BodySegment* pSegment, unsigned int pPointIndex ); // attaches the segment at specified point
    void detach( BodySegment* pSegment );
    void detach(); // detach this body segments from all body segments it is connected to
	void join( BodySegment* pSegment ); // fuses the two segments into a single one
	
    const QVector< MotorNeuron* >& motorNeurons() const;
    const QVector< SensorNeuron* >& sensorNeurons() const;
    
    void addMotorNeuron( MotorNeuron* pMotorNeuron );
	void addSensorNeuron( SensorNeuron* pSensorNeuron );
    void removeMotorNeuron( MotorNeuron* pMotorNeuron );
    void removeSensorNeuron( SensorNeuron* pSensorNeuron );
    
	void update();
	
protected:
    static int sId;
	static float sSpringLength;
	static float sSpringLengthStiffness;
	static float sSpringDirStiffness;
	static float sSpringDamping;
	static float sPointMass;
    static float sWidth;
	
    int mId;
    base::String mName;
    
	float mSpringLength;
	float mPointMass;
	float mSpringLengthStiffness;
	float mSpringDirStiffness;
	float mSpringDamping;
	bool mRootFixed;
	bool mTipFixed;
    float mWidth;
	
	vis2::Vector3f mRootPosition;
	QVector< DirSpring3D* > mSprings;
    QVector<float> mWidthProfile;
    BodyNode* mBodyNode;
    
    QVector< MotorNeuron* > mMotorNeurons;
    QVector< SensorNeuron* > mSensorNeurons;
};
    
};

#endif
