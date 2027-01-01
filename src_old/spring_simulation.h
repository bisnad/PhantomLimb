/** \file spring_simulation.h
 *  Plant
 *
 *  Created by Daniel Bisig on 11/15/11.
 *  Copyright 2011 __MyCompanyName__. All rights reserved.
 *
 */

#ifndef _masspoint_h_
#define _masspoint_h_

#include <iso_visual2/iso_vis_includes.h>
#include <iso_data/iso_data_includes.h>
#include "math_tools.h"

using namespace iso;

//inline float acos2( float pZ, float pR )
//{
//	return acos(pZ/pR);
//	
//	if( pR == 0.0 ) return 0.0;
//	if( pZ >= 0.0 ) return acos(pZ/pR);
//	else return acos(pZ/pR) * -1.0; 
//}

template< unsigned int Dim > class Spring;

#pragma mark MassPoint Definition

template< unsigned int Dim >
class MassPoint
{
public:
	friend class Spring<Dim>;
    friend class MassPointSetting;
    friend class SimulationSetting;
	
	MassPoint();
	MassPoint( float pMass, const vis2::Vector<Dim,float>& pPosition );
	MassPoint( const MassPoint<Dim>& pMassPoint );
	~MassPoint();
	
	const MassPoint<Dim>& operator= ( const MassPoint<Dim>& pMassPoint );
	
	const QVector< Spring<Dim>* >& springs() const;
	
	inline float mass() const; 
	inline void setMass( float pMass );
	
	inline const vis2::Vector<Dim,float>& position() const;
	inline vis2::Vector<Dim,float>& position();
	inline const vis2::Vector<Dim,float>& backupPosition() const;
	inline vis2::Vector<Dim,float>& backupPosition();
	inline void setPosition( const vis2::Vector<Dim,float>& pPosition );
	
	inline const vis2::Vector<Dim,float>& velocity() const;
	inline vis2::Vector<Dim,float>& velocity();
	inline const vis2::Vector<Dim,float>& backupVelocity() const;
	inline vis2::Vector<Dim,float>& backupVelocity();
	inline void setVelocity( const vis2::Vector<Dim,float>& pVelocity );
	
	inline const vis2::Vector<Dim,float>& force() const;
	inline vis2::Vector<Dim,float>& force();
	inline void setForce( const vis2::Vector<Dim,float>& pForce );
	
	void addForce( const vis2::Vector<Dim,float>& pForce );
	void update();
	
protected:
	float mMass;
	vis2::Vector<Dim,float> mPosition;
	vis2::Vector<Dim,float> mBackupPosition;
	vis2::Vector<Dim,float> mVelocity;
	vis2::Vector<Dim,float> mBackupVelocity;
	vis2::Vector<Dim,float> mForce;
	QVector< Spring<Dim>* > mSprings;
};

typedef MassPoint<1>  MassPoint1D;
typedef MassPoint<2>  MassPoint2D;
typedef MassPoint<3>  MassPoint3D;

#pragma mark Spring Definition

template< unsigned int Dim >
class Spring
{
public:
    friend class SpringSetting;
    friend class SimulationSetting;
    
	Spring( MassPoint<Dim>* pMassPoint1, MassPoint<Dim>* pMassPoint2 );
	Spring( MassPoint<Dim>* pMassPoint1, MassPoint<Dim>* pMassPoint2, float pRestLength, float pStiffness, float pDamping );
	Spring( const Spring<Dim>& pSpring );
	~Spring();
	
	const Spring<Dim>& operator= ( const Spring<Dim>& pSpring );
	
	inline const MassPoint<Dim>* massPoint1() const;
	inline const MassPoint<Dim>* massPoint2() const;
	inline MassPoint<Dim>* massPoint1();
	inline MassPoint<Dim>* massPoint2();
    Spring<Dim>* firstPrevSpring() const;
	
	void setMassPoint1( MassPoint<Dim>* pMassPoint1 );
	void setMassPoint2( MassPoint<Dim>* pMassPoint2 );
	void setMassPoints( MassPoint<Dim>* pMassPoint1, MassPoint<Dim>* pMassPoint2 );
	inline float length() const;
	inline float restLength() const;
	inline void setRestLength( float pRestLength );
	inline const vis2::Vector<Dim, float>& direction() const;
	inline float stiffness() const;
	inline void setStiffness( float pStiffness );
	inline float damping() const;
	inline void setDamping( float pDamping );
	
	virtual void update();
	
protected:
	float mLength;
	float mRestLength;
	vis2::Vector<Dim, float> mDirection;
	float mStiffness;
	float mDamping;
	MassPoint<Dim>* mMassPoint1;
	MassPoint<Dim>* mMassPoint2;
};

typedef Spring<1>  Spring1D;
typedef Spring<2>  Spring2D;
typedef Spring<3>  Spring3D;

#pragma mark Angled Spring Definition

template< unsigned int Dim >
class AngledSpring : public Spring< Dim >
{
public:
	AngledSpring( MassPoint<Dim>* pMassPoint1, MassPoint<Dim>* pMassPoint2 );
	AngledSpring( MassPoint<Dim>* pMassPoint1, MassPoint<Dim>* pMassPoint2, float pRestLength, float pStiffness, float pRestAngle, float pAngleStiffness, float pDamping );
	AngledSpring( MassPoint<Dim>* pMassPoint1, MassPoint<Dim>* pMassPoint2, float pRestLength, float pStiffness, float pRestAngle1, float pRestAngle2, float pAngleStiffness, float pDamping );
	AngledSpring( const AngledSpring<Dim>& pSpring );
	~AngledSpring();
	
	inline float angle1() const;
	inline float restAngle1() const;
    inline float relAngle1() const;
	inline void setRestAngle1( float pRestAngle1 );
	
	inline float angle2() const;
	inline float restAngle2() const;
    inline float relAngle2() const;
	inline void setRestAngle2( float pRestAngle2 );
	
	inline float angleStiffness() const;
	inline void setAngleStiffness( float pAngleStiffness );
	
protected:
	float mRestAngle1;
	float mRestAngle2;
	float mAngleStiffness;
};	

typedef AngledSpring<1>  AngledSpring1D;
typedef AngledSpring<2>  AngledSpring2D;
typedef AngledSpring<3>  AngledSpring3D;

#pragma mark Directional Spring Definition

template< unsigned int Dim >
class DirSpring : public Spring<Dim>
{
public:
	DirSpring( MassPoint<Dim>* pMassPoint1, MassPoint<Dim>* pMassPoint2 );
	DirSpring( MassPoint<Dim>* pMassPoint1, MassPoint<Dim>* pMassPoint2, float pRestLength, float pStiffness, const vis2::Vector<Dim, float>& pRestDir, float pDirStiffness, float pDamping );
	DirSpring( const DirSpring<Dim>& pSpring );
	~DirSpring();
    
    const vis2::Vector<Dim, float>& restDir() const;
    void setRestDir( const vis2::Vector<Dim, float>& pDir );
    
    const vis2::Vector<Dim, float>& worldRestDir() const;
    const vis2::Vector<Dim, float>& localDir() const;
	
	inline float dirStiffness() const;
	inline void setDirStiffness( float pDirStiffness );
    
    void update();
	
    const static vis2::Vector<Dim, float> sRefDir;
protected:
    
    vis2::Vector<Dim,float> mRestDir;
    float mDirStiffness;
    
    vis2::Vector<Dim,float> mWorldRestDir;
    vis2::Vector<Dim,float> mLocalDir;
    
    vis2::Matrix33f mRefRotMatrix;
    vis2::Matrix33f mRefRotMatrixT;
};

typedef DirSpring<2>  DirSpring2D;
typedef DirSpring<3>  DirSpring3D;

#pragma mark EulerSolver Definition

class EulerSolver : public data::Singleton< EulerSolver >
{
public:
	EulerSolver();
	~EulerSolver();
	
	void setTimeStep( float pTimeStep );
	
	template< unsigned int Dim > void solve( const vis2::Vector<Dim,float>& pInputPosition, const vis2::Vector<Dim,float>& pInputVelocity, const vis2::Vector<Dim,float>& pInputAcceleration, vis2::Vector<Dim,float>& pOutputPosition, vis2::Vector<Dim,float>& pOutputVelocity );
	
protected:
	float mTimeStep;
};

#pragma mark LeapFrogSolver Definition

class LeapFrogSolver : public data::Singleton< LeapFrogSolver >
{
public:
	LeapFrogSolver();
	~LeapFrogSolver();
	
	void setTimeStep( float pTimeStep );
	
	template< unsigned int Dim > void solve( const vis2::Vector<Dim,float>& pInputPosition, const vis2::Vector<Dim,float>& pInputVelocity, const vis2::Vector<Dim,float>& pInputAcceleration, vis2::Vector<Dim,float>& pOutputPosition, vis2::Vector<Dim,float>& pOutputVelocity );
	
protected:
	float mTimeStep;
};

#pragma mark SpringSimulation Definition

template< unsigned int Dim >
class SpringSimulation : public data::Singleton< SpringSimulation<Dim> >
{
public:
	SpringSimulation();
	~SpringSimulation();
	
	const QVector< MassPoint<Dim>* >& massPoints() const;
	QVector< MassPoint<Dim>* >& massPoints();
	const QVector< Spring<Dim>* >& springs() const;
	QVector< Spring<Dim>* >& springs();
    const QVector< DirSpring<Dim>* >& dirSprings() const;
	QVector< DirSpring<Dim>* >& dirSprings();
	
	void addSpring( Spring<Dim>* pSpring );
	void addSpring( AngledSpring<Dim>* pSpring );
    void addSpring( DirSpring<Dim>* pSpring );
	void removeSpring( Spring<Dim>* pSpring );
	void removeSpring( AngledSpring<Dim>* pSpring );
    void removeSpring( DirSpring<Dim>* pSpring );
    
    void addMassPoint( MassPoint<Dim>* pMassPoint );
    void removeMassPoint( MassPoint<Dim>* pMassPoint );
    
	void addExternalForce( MassPoint<Dim>* pMassPoint, const vis2::Vector<Dim, float>& pVector );
	void resetExternalForces();
	
    const vis2::Vector< Dim, float >& gravity() const;
    float damping() const;
    float viscosityScale() const;
    float propulsionScale() const;
	void setGravity( const vis2::Vector< Dim, float >& pGravity );
    void setDamping( float pVelocityDamping );
    void setViscosityScale( float pViscosityScale );
    void setPropulsionScale( float pPropulsionScale );
	
	void updateLength();
    void updateDir();
    void updateGravity();
    void updateDamping();
    void updatePropulsion();
    
    template<class Solver> void solve( Solver& pSolver );
    void update();
	
protected:
	QVector< MassPoint<Dim>* > mMassPoints;
	QVector< Spring<Dim>* > mSprings;
	QVector< AngledSpring<Dim>* > mAngledSprings;
    QVector< DirSpring<Dim>* > mDirSprings;
	unsigned long mSimStep;
	
	vis2::Vector<Dim, float> mGravity;
	vis2::Vector<Dim, float> windForce;
	vis2::Vector<Dim, float> windForceLimit;
    float mViscosityScale;
    float mPropulsionScale;
    
    float mDamping;
	
	QHash< MassPoint<Dim>*, vis2::Vector<Dim, float> > mExternalForces;
    
    bool checkMassPointInSpring( MassPoint<Dim>* pMassPoint ) const;
};

typedef SpringSimulation<1>  SpringSimulation1D;
typedef SpringSimulation<2>  SpringSimulation2D;
typedef SpringSimulation<3>  SpringSimulation3D;

#pragma mark MassPoint Implementation

template< unsigned int Dim >
MassPoint<Dim>::MassPoint()
: mMass( 0.0 )
, mPosition( 0.0 )
, mBackupPosition( 0.0 )
, mVelocity( 0.0 )
, mForce( 0.0 )
{}

template< unsigned int Dim >
MassPoint<Dim>::MassPoint( float pMass, const vis2::Vector<Dim,float>& pPosition )
: mMass( pMass )
, mPosition( pPosition )
, mBackupPosition( pPosition )
, mVelocity( 0.0 )
, mForce( 0.0 )
{
    //std::cout << "MassPoint mass " << pMass << " position " << pPosition << "\n";
}

template< unsigned int Dim >
MassPoint<Dim>::MassPoint( const MassPoint<Dim>& pMassPoint )
: mMass( pMassPoint.mMass )
, mPosition( pMassPoint.mPosition )
, mBackupPosition( pMassPoint.mBackupPosition )
, mVelocity( pMassPoint.mVelocity )
, mForce( pMassPoint.mForce )
{}

template< unsigned int Dim >
MassPoint<Dim>::~MassPoint()
{
	//std::cout << "delete masspoint " << this << "\n";
}

template< unsigned int Dim >
const MassPoint<Dim>& 
MassPoint<Dim>::operator= ( const MassPoint<Dim>& pMassPoint )
{
	mMass = pMassPoint.mMass;
	mPosition = pMassPoint.mPosition;
	mBackupPosition = pMassPoint.mBackupPosition;
	mVelocity = pMassPoint.mVelocity;
	mForce = pMassPoint.mForce;
	
	return *this;
}

template< unsigned int Dim >
const QVector< Spring<Dim>* >& 
MassPoint<Dim>::springs() const
{
	return mSprings;
}

template< unsigned int Dim >
float 
MassPoint<Dim>::mass() const
{
	return mMass;
}

template< unsigned int Dim >
void 
MassPoint<Dim>::setMass( float pMass )
{
    //std::cout << "setMass " << pMass << "\n";
    
	mMass = pMass;
}

template< unsigned int Dim >
const vis2::Vector<Dim,float>& 
MassPoint<Dim>::position() const
{
	return mPosition;
}

template< unsigned int Dim >
vis2::Vector<Dim,float>& 
MassPoint<Dim>::position()
{
	return mPosition;
}

template< unsigned int Dim >
const vis2::Vector<Dim,float>& 
MassPoint<Dim>::backupPosition() const
{
	return mBackupPosition;
}

template< unsigned int Dim >
vis2::Vector<Dim,float>& 
MassPoint<Dim>::backupPosition()
{
	return mBackupPosition;
}

template< unsigned int Dim >
void 
MassPoint<Dim>::setPosition( const vis2::Vector<Dim,float>& pPosition )
{
	mPosition = pPosition;
	mBackupPosition = pPosition;
}

template< unsigned int Dim >
const vis2::Vector<Dim,float>& 
MassPoint<Dim>::velocity() const
{
	return mVelocity;
}

template< unsigned int Dim >
vis2::Vector<Dim,float>& 
MassPoint<Dim>::velocity()
{
	return mVelocity;
}

template< unsigned int Dim >
const vis2::Vector<Dim,float>& 
MassPoint<Dim>::backupVelocity() const
{
	return mBackupVelocity;
}

template< unsigned int Dim >
vis2::Vector<Dim,float>& 
MassPoint<Dim>::backupVelocity()
{
	return mBackupVelocity;
}

template< unsigned int Dim >
void 
MassPoint<Dim>::setVelocity( const vis2::Vector<Dim,float>& pVelocity )
{
	mVelocity = pVelocity;
	mBackupVelocity = pVelocity;
}

template< unsigned int Dim >
const vis2::Vector<Dim,float>& 
MassPoint<Dim>::force() const
{
	return mForce;
}

template< unsigned int Dim >
vis2::Vector<Dim,float>& 
MassPoint<Dim>::force()
{
	return mForce;
}

template< unsigned int Dim >
void 
MassPoint<Dim>::addForce( const vis2::Vector<Dim,float>& pForce )
{
//    // debug
//    QVector< MassPoint<Dim>* >& mps = SpringSimulation<Dim>::get().massPoints();
//    if( mps.indexOf( this ) == 0 ) std::cout << " mass " << this << " add Force  " << pForce << "\n";
//    // debug done
    
	mForce += pForce;
}

template< unsigned int Dim >
void 
MassPoint<Dim>::setForce( const vis2::Vector<Dim,float>& pForce )
{
	mForce = pForce;
}

template< unsigned int Dim >
void 
MassPoint<Dim>::update()
{
	mPosition = mBackupPosition;
	mVelocity = mBackupVelocity;
	mForce = 0.0;
}

#pragma mark Spring Implementation

template< unsigned int Dim >
Spring<Dim>::Spring( MassPoint<Dim>* pMassPoint1, MassPoint<Dim>* pMassPoint2 )
: mLength( 1.0 )
, mRestLength( mLength )
, mStiffness( 0.9 )
, mDamping( 0.9 )
, mMassPoint1( pMassPoint1 )
, mMassPoint2( pMassPoint2 )
{
	mMassPoint1->mSprings.append( this );
	mMassPoint2->mSprings.append( this );
	
	update();
}

template< unsigned int Dim >
Spring<Dim>::Spring( MassPoint<Dim>* pMassPoint1, MassPoint<Dim>* pMassPoint2, float pRestLength, float pStiffness, float pDamping )
: mLength( 1.0 )
, mRestLength( pRestLength )
, mStiffness( pStiffness )
, mDamping( pDamping )
, mMassPoint1( pMassPoint1 )
, mMassPoint2( pMassPoint2 )
{
	mMassPoint1->mSprings.append( this );
	mMassPoint2->mSprings.append( this );
	
	update();
}

template< unsigned int Dim >
Spring<Dim>::Spring( const Spring<Dim>& pSpring )
: mLength( pSpring.mLength )
, mRestLength( pSpring.mRestLength )
, mStiffness( pSpring.mStiffness )
, mDamping( pSpring.mDamping )
, mMassPoint1( pSpring.mMassPoint1 )
, mMassPoint2( pSpring.mMassPoint2 )
{
	mMassPoint1->mSprings.append( this );
	mMassPoint2->mSprings.append( this );
}

template< unsigned int Dim >
Spring<Dim>::~Spring()
{
	//	std::cout << "delete spring begin\n";
	//	
	//	std::cout << "mMassPoint1 " << mMassPoint1 << " springCount " << mMassPoint1->mSprings.size() << "\n";
	//	std::cout << "mMassPoint2 " << mMassPoint2 << " springCount " << mMassPoint2->mSprings.size() << "\n";
	
	if( mMassPoint1->mSprings.contains( this )  )  mMassPoint1->mSprings.remove( mMassPoint1->mSprings.indexOf( this ) );
	if( mMassPoint2->mSprings.contains( this )  )  mMassPoint2->mSprings.remove( mMassPoint2->mSprings.indexOf( this ) );
	
	if( mMassPoint1->mSprings.size() == 0 ) delete mMassPoint1;
	if( mMassPoint2->mSprings.size() == 0 ) delete mMassPoint2;
	
	//	std::cout << "delete spring end\n";
}

template< unsigned int Dim >
const Spring<Dim>& 
Spring<Dim>::operator= ( const Spring<Dim>& pSpring )
{
	mLength = pSpring.mLength;
	mRestLength = pSpring.mRestLength;
	mStiffness = pSpring.mStiffness;
	mDamping = pSpring.mDamping;
    
	setMassPoint1( pSpring.mMassPoint1 );
	setMassPoint2( pSpring.mMassPoint2 );
}

template< unsigned int Dim >
const MassPoint<Dim>* 
Spring<Dim>::massPoint1() const
{
	return mMassPoint1;
}

template< unsigned int Dim >
const MassPoint<Dim>* 
Spring<Dim>::massPoint2() const
{
	return mMassPoint2;
}

template< unsigned int Dim >
MassPoint<Dim>* 
Spring<Dim>::massPoint1()
{
	return mMassPoint1;
}

template< unsigned int Dim >
MassPoint<Dim>* 
Spring<Dim>::massPoint2()
{
	return mMassPoint2;
}

template< unsigned int Dim >
Spring<Dim>*
Spring<Dim>::firstPrevSpring() const
{
    const QVector< Spring<Dim>* >& prevSprings = mMassPoint1->springs();
    int prevSpringCount = prevSprings.size();
    
    for(int psI=0; psI<prevSpringCount; psI++)
    {
        if( prevSprings[psI]->massPoint2() == mMassPoint1 ) return prevSprings[psI];
    }

    return NULL;
}

template< unsigned int Dim >
void 
Spring<Dim>::setMassPoint1( MassPoint<Dim>* pMassPoint1 )
{
	if( mMassPoint1->mSprings.contains( this ) ) mMassPoint1->mSprings.remove( mMassPoint1->mSprings.indexOf( this ) );
	
	mMassPoint1 = pMassPoint1;
	
	mMassPoint1->mSprings.append( this );
	
	update();
}

template< unsigned int Dim >
void
Spring<Dim>::setMassPoint2( MassPoint<Dim>* pMassPoint2 )
{
	if( mMassPoint2->mSprings.contains( this ) ) mMassPoint2->mSprings.remove( mMassPoint2->mSprings.indexOf( this ) );
	
	mMassPoint2 = pMassPoint2;
	
	mMassPoint2->mSprings.append( this );
	
	update();
}

template< unsigned int Dim >
void 
Spring<Dim>::setMassPoints( MassPoint<Dim>* pMassPoint1, MassPoint<Dim>* pMassPoint2 )
{
	if( mMassPoint1->mSprings.contains( this ) ) mMassPoint1->mSprings.remove( mMassPoint1->mSprings.indexOf( this ) );
	if( mMassPoint2->mSprings.contains( this ) ) mMassPoint2->mSprings.remove( mMassPoint2->mSprings.indexOf( this ) );
	
	mMassPoint1 = pMassPoint1;
	mMassPoint2 = pMassPoint2;
	
	mMassPoint1->mSprings.append( this );
	mMassPoint2->mSprings.append( this );
	
	update();
}

template< unsigned int Dim >
float 
Spring<Dim>::length() const
{
	return mLength;
}

template< unsigned int Dim >
float 
Spring<Dim>::restLength() const
{
	return mRestLength;
}

template< unsigned int Dim >
void 
Spring<Dim>::setRestLength( float pRestLength )
{
	mRestLength = pRestLength;
}

template< unsigned int Dim >
inline
const vis2::Vector<Dim, float>& 
Spring<Dim>::direction() const
{
	return mDirection;
}

template< unsigned int Dim >
float 
Spring<Dim>::stiffness() const
{
	return mStiffness;
}

template< unsigned int Dim >
void 
Spring<Dim>::setStiffness( float pStiffness )
{
	mStiffness = pStiffness;
}

template< unsigned int Dim >
float 
Spring<Dim>::damping() const
{
	return mDamping;
}

template< unsigned int Dim >
void 
Spring<Dim>::setDamping( float pDamping )
{
	mDamping = pDamping;
}

template< unsigned int Dim >
void 
Spring<Dim>::update()
{
    vis2::Vector<Dim, float>& mp1Pos = mMassPoint1->position();
    vis2::Vector<Dim, float>& mp2Pos = mMassPoint2->position();

    if( mp1Pos == mp2Pos )
    {
        Math& math = Math::get();
        for(int d=0; d<Dim; ++d)
        {
            mp1Pos.m[d] += math.random(-0.0001, 0.0001);
            mp2Pos.m[d] += math.random(-0.0001, 0.0001);
        }
    }
    
	mDirection = mMassPoint2->position() - mMassPoint1->position();
	mLength = mDirection.length();
    mDirection.normalise();
}

#pragma mark Angled Spring Implementation

template< unsigned int Dim >
AngledSpring<Dim>::AngledSpring( MassPoint<Dim>* pMassPoint1, MassPoint<Dim>* pMassPoint2 )
: Spring<Dim>( pMassPoint1, pMassPoint2 )
, mRestAngle1( 0.0 )
, mRestAngle2( 0.0 )
, mAngleStiffness( 0.0 )
{}

template< unsigned int Dim >
AngledSpring<Dim>::AngledSpring( MassPoint<Dim>* pMassPoint1, MassPoint<Dim>* pMassPoint2, float pRestLength, float pStiffness, float pRestAngle1, float pAngleStiffness, float pDamping )
: Spring<Dim>( pMassPoint1, pMassPoint2, pRestLength, pStiffness, pDamping )
, mRestAngle1( pRestAngle1 )
, mRestAngle2( 0.0 )
, mAngleStiffness( pAngleStiffness )
{}

template< unsigned int Dim >
AngledSpring<Dim>::AngledSpring( MassPoint<Dim>* pMassPoint1, MassPoint<Dim>* pMassPoint2, float pRestLength, float pStiffness, float pRestAngle1, float pRestAngle2, float pAngleStiffness, float pDamping )
: Spring<Dim>( pMassPoint1, pMassPoint2, pRestLength, pStiffness, pDamping )
, mRestAngle1( pRestAngle1 )
, mRestAngle2( pRestAngle2 )
, mAngleStiffness( pAngleStiffness )
{}

template< unsigned int Dim >
AngledSpring<Dim>::AngledSpring( const AngledSpring<Dim>& pSpring )
: Spring<Dim>( pSpring )
, mRestAngle1( pSpring.mRestAngle1 )
, mRestAngle2( pSpring.mRestAngle2 )
, mAngleStiffness( pSpring.mAngleStiffness )
{}

template< unsigned int Dim >
AngledSpring<Dim>::~AngledSpring()
{}

template< unsigned int Dim >
inline
float 
AngledSpring<Dim>::angle1() const
{
	vis2::Vector<Dim, float> springDir = Spring<Dim>::mMassPoint2->position() - Spring<Dim>::mMassPoint1->position();
	return atan2( springDir.y, springDir.x );
}

template< unsigned int Dim >
inline
float 
AngledSpring<Dim>::restAngle1() const
{
	return mRestAngle1;
}

template< unsigned int Dim >
inline
float
AngledSpring<Dim>::relAngle1() const
{
	return angle1() - mRestAngle1;
}

template< unsigned int Dim >
inline
void 
AngledSpring<Dim>::setRestAngle1( float pRestAngle1 )
{
	mRestAngle1 = pRestAngle1;
}

template< >
inline
float 
AngledSpring<3>::angle2() const
{
	vis2::Vector<3, float> springDir = Spring<3>::mMassPoint2->position() - Spring<3>::mMassPoint1->position();
	//return acos2( springDir.z, springDir.length() );
	return acos( springDir.z / springDir.length() );
}

template< unsigned int Dim >
inline
float
AngledSpring<Dim>::relAngle2() const
{
	return angle2() - mRestAngle2;
}

template< unsigned int Dim >
inline
float 
AngledSpring<Dim>::angle2() const
{
	return 0.0;
}

template< unsigned int Dim >
inline
float 
AngledSpring<Dim>::restAngle2() const
{
	return mRestAngle2;
}

template< unsigned int Dim >
inline
void 
AngledSpring<Dim>::setRestAngle2( float pRestAngle2 )
{
	mRestAngle2 = pRestAngle2;
}

template< unsigned int Dim >
inline
float 
AngledSpring<Dim>::angleStiffness() const
{
	return mAngleStiffness;
}

template< unsigned int Dim >
inline
void 
AngledSpring<Dim>::setAngleStiffness( float pAngleStiffness )
{
	mAngleStiffness = pAngleStiffness;
}

#pragma mark Directional Spring Implementation

template< unsigned int Dim >
const vis2::Vector<Dim, float> DirSpring<Dim>::sRefDir = vis2::Vector<Dim, float>( 1.0, 0.0, 0.0 );

template< unsigned int Dim >
DirSpring<Dim>::DirSpring( MassPoint<Dim>* pMassPoint1, MassPoint<Dim>* pMassPoint2 )
: Spring<Dim>(pMassPoint1, pMassPoint2)
, mRestDir( 1.0, 0.0, 0.0 )
, mDirStiffness( 0.1 )
{}

template< unsigned int Dim >
DirSpring<Dim>::DirSpring( MassPoint<Dim>* pMassPoint1, MassPoint<Dim>* pMassPoint2, float pRestLength, float pStiffness, const vis2::Vector<Dim, float>& pRestDir, float pDirStiffness, float pDamping )
: Spring<Dim>( pMassPoint1, pMassPoint2, pRestLength, pStiffness, pDamping )
, mRestDir( pRestDir )
, mDirStiffness(pDirStiffness)
{
   //std::cout << "DirSpring mp1 " << pMassPoint1->position() << " mp2 " << pMassPoint2->position() << " restLength " << pRestLength << " stiffness " << pStiffness << " restDir " << pRestDir << " dirStiffness " << pDirStiffness << " damping " << pDamping << "\n";
}

template< unsigned int Dim >
DirSpring<Dim>::DirSpring( const DirSpring<Dim>& pSpring )
{}

template< unsigned int Dim >
DirSpring<Dim>::~DirSpring()
{}

template< unsigned int Dim >
const vis2::Vector<Dim, float>&
DirSpring<Dim>::restDir() const
{
    return mRestDir;
}

template< unsigned int Dim >
void
DirSpring<Dim>::setRestDir( const vis2::Vector<Dim, float>& pDir )
{
    //if( mRestDir != pDir.normalised() ) std::cout << this << " old rest dir " << mRestDir << " new rest dir " << pDir.normalised() << "\n";
    
    mRestDir = pDir;
    mRestDir.normalise();
    
    update();
}

template< unsigned int Dim >
const vis2::Vector<Dim, float>&
DirSpring<Dim>::worldRestDir() const
{
    return mWorldRestDir;
}

template< unsigned int Dim >
const vis2::Vector<Dim, float>&
DirSpring<Dim>::localDir() const
{
    return mLocalDir;
}

template< unsigned int Dim >
float
DirSpring<Dim>::dirStiffness() const
{
    return mDirStiffness;
}

template< unsigned int Dim >
void
DirSpring<Dim>::setDirStiffness( float pDirStiffness )
{
    mDirStiffness = pDirStiffness;
}

template< unsigned int Dim >
void
DirSpring<Dim>::update()
{
    Spring<Dim>::update();
    
    vis2::Vector3f rotCol1;
    vis2::Vector3f rotCol2;
    vis2::Vector3f rotCol3;
    
    Spring<Dim>* prevSpring = Spring<Dim>::firstPrevSpring();
    
    vis2::Vector3f worldPrevSpringDir;
    
    if( prevSpring != NULL ) worldPrevSpringDir = prevSpring->direction().normalised();
    else worldPrevSpringDir = vis2::Vector3f(1.0, 0.0, 0.0);
    
    //std::cout << "spring " << sI << " wsd " << worldSpringDir << " wpsd " << worldPrevSpringDir << " lsrd " <<localSpringRestDir << "\n";
    
    // rotation from worldRefDir into worldPrevSpringDir
    vis2::Quaternionf worldRefDir2WorldPrevSpringDirQuat( sRefDir, worldPrevSpringDir );
    worldRefDir2WorldPrevSpringDirQuat.normalise();
    
    mWorldRestDir = mRestDir * worldRefDir2WorldPrevSpringDirQuat;
    mWorldRestDir.normalise();
    
    mLocalDir = Spring<Dim>::mDirection * worldRefDir2WorldPrevSpringDirQuat.inverted();
    
//    std::cout << "localDir " << mLocalDir << " worldDir " << Spring<Dim>::mDirection << "\n";
//    std::cout << "localRestDir " << mRestDir << " worldRestDir " << mWorldRestDir << "\n";
}

#pragma mark EulerSolver Implementation

template< unsigned int Dim > 
void 
EulerSolver::solve( const vis2::Vector<Dim,float>& pInputPosition, const vis2::Vector<Dim,float>& pInputVelocity, const vis2::Vector<Dim,float>& pInputAcceleration, vis2::Vector<Dim,float>& pOutputPosition, vis2::Vector<Dim,float>& pOutputVelocity )
{
	pOutputVelocity = pInputVelocity + pInputAcceleration * mTimeStep;	
	pOutputPosition = pInputPosition + pInputVelocity * mTimeStep;	
}

#pragma mark LeapFrogSolver Implementation

template< unsigned int Dim > 
void 
LeapFrogSolver::solve( const vis2::Vector<Dim,float>& pInputPosition, const vis2::Vector<Dim,float>& pInputVelocity, const vis2::Vector<Dim,float>& pInputAcceleration, vis2::Vector<Dim,float>& pOutputPosition, vis2::Vector<Dim,float>& pOutputVelocity )
{
	//std::cout << "NumericalSolver::solve begin\n";

	pOutputVelocity = pInputVelocity + pInputAcceleration * mTimeStep;	
	pOutputPosition = pInputPosition + pOutputVelocity * mTimeStep;	
    
	//if( pOutputPosition.y < 0.0 ) pOutputPosition.y = 0.0;
	
	//std::cout << "ipos " << pInputPosition << " ivel " << pInputVelocity << " iacc " << pInputAcceleration << " oPos " << pOutputPosition << " oVel " << pOutputVelocity << "\n";
	
	//std::cout << "NumericalSolver::solve end\n";
}

#pragma mark SpringSimulation Implementation

template< unsigned int Dim > 
SpringSimulation<Dim>::SpringSimulation()
: mSimStep(0)
, mGravity( 0.0, 0.0, 0.0 )
, mDamping( 0.1 )
, windForce( 0.0, 0.0, 0.0 )
, windForceLimit( 0.000005, 0.000003, 0.000005 )
, mViscosityScale( 0.02 )
, mPropulsionScale( 0.02 )
{}

template< unsigned int Dim > 
SpringSimulation<Dim>::~SpringSimulation()
{}

template< unsigned int Dim > 
const QVector< MassPoint<Dim>* >& 
SpringSimulation<Dim>::massPoints() const
{
	return mMassPoints;
}

template< unsigned int Dim > 
QVector< MassPoint<Dim>* >& 
SpringSimulation<Dim>::massPoints()
{
	return mMassPoints;
}

template< unsigned int Dim > 
const QVector< Spring<Dim>* >& 
SpringSimulation<Dim>::springs() const
{
	return mSprings;
}

template< unsigned int Dim > 
QVector< Spring<Dim>* >& 
SpringSimulation<Dim>::springs()
{
	return mSprings;
}

template< unsigned int Dim >
const QVector< DirSpring<Dim>* >&
SpringSimulation<Dim>::dirSprings() const
{
	return mDirSprings;
}

template< unsigned int Dim >
QVector< DirSpring<Dim>* >&
SpringSimulation<Dim>::dirSprings()
{
	return mDirSprings;
}

template< unsigned int Dim >
void 
SpringSimulation<Dim>::addSpring( Spring<Dim>* pSpring )
{
	mSprings.append( pSpring );
	
	MassPoint<Dim>* mp1 = pSpring->massPoint1();
	MassPoint<Dim>* mp2 = pSpring->massPoint2();
    
    addMassPoint(mp1);
    addMassPoint(mp2);
}

template< unsigned int Dim > 
void 
SpringSimulation<Dim>::addSpring( AngledSpring<Dim>* pSpring )
{
	mSprings.append( pSpring );
	mAngledSprings.append( pSpring );
	
	MassPoint<Dim>* mp1 = pSpring->massPoint1();
	MassPoint<Dim>* mp2 = pSpring->massPoint2();
    
    addMassPoint(mp1);
    addMassPoint(mp2);
}

template< unsigned int Dim >
void
SpringSimulation<Dim>::addSpring( DirSpring<Dim>* pSpring )
{
	mSprings.append( pSpring );
	mDirSprings.append( pSpring );
	
	MassPoint<Dim>* mp1 = pSpring->massPoint1();
	MassPoint<Dim>* mp2 = pSpring->massPoint2();
    
    addMassPoint(mp1);
    addMassPoint(mp2);
}

template< unsigned int Dim > 
void 
SpringSimulation<Dim>::removeSpring( Spring<Dim>* pSpring )
{
	if( mSprings.contains( pSpring ) == true ) mSprings.remove( mSprings.indexOf( pSpring ) );
    
    if( checkMassPointInSpring( pSpring->massPoint1() ) == false  ) removeMassPoint( pSpring->massPoint1() );
    if( checkMassPointInSpring( pSpring->massPoint2() ) == false  ) removeMassPoint( pSpring->massPoint2() );
	
//	MassPoint<Dim>* mp1 = pSpring->massPoint1();
//	MassPoint<Dim>* mp2 = pSpring->massPoint2();
//	
//	if( mp1->springs().size() == 1 && mMassPoints.contains(mp1) )
//    {
//        if( mExternalForces.contains( mp1 ) ) mExternalForces.remove( mp1 );
//        mMassPoints.remove( mMassPoints.indexOf( mp1 ) );
//    }
//	if( mp2->springs().size() == 1 && mMassPoints.contains(mp2) )
//    {
//        if( mExternalForces.contains( mp2 ) ) mExternalForces.remove( mp2 );
//        mMassPoints.remove( mMassPoints.indexOf( mp2 ) );
//    }
}

template< unsigned int Dim > 
void 
SpringSimulation<Dim>::removeSpring( AngledSpring<Dim>* pSpring )
{
	if( mSprings.contains( pSpring ) == true ) mSprings.remove( mSprings.indexOf( pSpring ) );
	if( mAngledSprings.contains( pSpring ) == true ) mAngledSprings.remove( mAngledSprings.indexOf( pSpring ) );
    
    if( checkMassPointInSpring( pSpring->massPoint1() ) == false  ) removeMassPoint( pSpring->massPoint1() );
    if( checkMassPointInSpring( pSpring->massPoint2() ) == false  ) removeMassPoint( pSpring->massPoint2() );

	
//	MassPoint<Dim>* mp1 = pSpring->massPoint1();
//	MassPoint<Dim>* mp2 = pSpring->massPoint2();
//	
//	if( mp1->springs().size() == 1 && mMassPoints.contains(mp1) )
//    {
//        if( mExternalForces.contains( mp1 ) ) mExternalForces.remove( mp1 );
//        mMassPoints.remove( mMassPoints.indexOf( mp1 ) );
//    }
//	if( mp2->springs().size() == 1 && mMassPoints.contains(mp2) )
//    {
//        if( mExternalForces.contains( mp2 ) ) mExternalForces.remove( mp2 );
//        mMassPoints.remove( mMassPoints.indexOf( mp2 ) );
//    }
}

template< unsigned int Dim >
void
SpringSimulation<Dim>::removeSpring( DirSpring<Dim>* pSpring )
{
    //std::cout << "remove spring " << pSpring << " begin\n";
    
    //std::cout << "1: springCount " << mSprings.size() << " dirSpringCount " << mDirSprings.size() << "\n";
    
	if( mSprings.contains( pSpring ) == true ) mSprings.remove( mSprings.indexOf( pSpring ) );
	if( mDirSprings.contains( pSpring ) == true ) mDirSprings.remove( mDirSprings.indexOf( pSpring ) );
    
    //std::cout << "2: springCount " << mSprings.size() << " dirSpringCount " << mDirSprings.size() << "\n";
	
    if( checkMassPointInSpring( pSpring->massPoint1() ) == false  ) removeMassPoint( pSpring->massPoint1() );
    if( checkMassPointInSpring( pSpring->massPoint2() ) == false  ) removeMassPoint( pSpring->massPoint2() );

    
//	MassPoint<Dim>* mp1 = pSpring->massPoint1();
//	MassPoint<Dim>* mp2 = pSpring->massPoint2();
//    
//    //std::cout << "1: masspointCount " << mMassPoints.size() << "\n";
//	
//	if( mp1->springs().size() == 1 && mMassPoints.contains(mp1) )
//    {
//        if( mExternalForces.contains( mp1 ) ) mExternalForces.remove( mp1 );
//        mMassPoints.remove( mMassPoints.indexOf( mp1 ) );
//    }
//	if( mp2->springs().size() == 1 && mMassPoints.contains(mp2) )
//    {
//        if( mExternalForces.contains( mp2 ) ) mExternalForces.remove( mp2 );
//        mMassPoints.remove( mMassPoints.indexOf( mp2 ) );
//    }
    
    //std::cout << "2: masspointCount " << mMassPoints.size() << "\n";
    
    //std::cout << "remove spring " << pSpring << " end\n";
}

template< unsigned int Dim >
void
SpringSimulation<Dim>::addMassPoint( MassPoint<Dim>* pMassPoint )
{
    
    if( mMassPoints.contains( pMassPoint ) == false ) mMassPoints.append( pMassPoint );
}

template< unsigned int Dim >
void
SpringSimulation<Dim>::removeMassPoint( MassPoint<Dim>* pMassPoint )
{
    if( mExternalForces.contains( pMassPoint ) ) mExternalForces.remove( pMassPoint );
    if( mMassPoints.contains( pMassPoint ) == true ) mMassPoints.remove( mMassPoints.indexOf(pMassPoint) );
}

template< unsigned int Dim >
void 
SpringSimulation<Dim>::resetExternalForces()
{
	mExternalForces.clear();
}

template< unsigned int Dim >
void 
SpringSimulation<Dim>::addExternalForce( MassPoint<Dim>* pMassPoint, const vis2::Vector<Dim, float>& pVector )
{
	if( mExternalForces.contains( pMassPoint ) ) mExternalForces[ pMassPoint ] += pVector;
	else mExternalForces[ pMassPoint ] = pVector;
}

template< unsigned int Dim >
const vis2::Vector< Dim, float >&
SpringSimulation<Dim>::gravity() const
{
    return mGravity;
}

template< unsigned int Dim >
float
SpringSimulation<Dim>::damping() const
{
    return mDamping;
}

template< unsigned int Dim >
float
SpringSimulation<Dim>::viscosityScale() const
{
    return mViscosityScale;
}

template< unsigned int Dim >
float
SpringSimulation<Dim>::propulsionScale() const
{
    return mPropulsionScale;
}

template< unsigned int Dim >
void 
SpringSimulation<Dim>::setGravity( const vis2::Vector< Dim, float >& pGravity )
{
	mGravity = pGravity;
}

template< unsigned int Dim >
void
SpringSimulation<Dim>::setDamping( float pDamping )
{
	mDamping = pDamping;
}

template< unsigned int Dim >
void
SpringSimulation<Dim>::setViscosityScale( float pViscosityScale )
{
	mViscosityScale = pViscosityScale;
}

template< unsigned int Dim >
void
SpringSimulation<Dim>::setPropulsionScale( float pPropulsionScale )
{
	mPropulsionScale = pPropulsionScale;
}

template< unsigned int Dim >
void
SpringSimulation<Dim>::updateLength()
{
	//std::cout << "SpringSimulation<Dim>::update() begin\n";
	
	vis2::Math& math = vis2::Math::get();
	
	int massCount = mMassPoints.size();
	int springCount = mSprings.size();
	
	// accumulate forces
	vis2::Vector<Dim,float> springDirection;
	vis2::Vector<Dim,float> force;
	
	Spring<Dim>* spring;
	MassPoint<Dim>* mass1;
	MassPoint<Dim>* mass2;
	
//	for(int d=0; d<Dim; ++d)
//	{
//		windForce.m[d] += math.random( -0.000001, 0.000001 );
//		
//		if( windForce.m[d] > windForceLimit.m[d] ) windForce.m[d] = windForceLimit.m[d];
//		else if( windForce.m[d] < -windForceLimit.m[d] ) windForce.m[d] = -windForceLimit.m[d];
//	}
	
	for(int sI=0; sI<springCount; ++sI)
	{
		spring = mSprings[sI];
		mass1 = spring->massPoint1();
		mass2 = spring->massPoint2();
		
		springDirection = spring->direction();
		
		force = springDirection * spring->stiffness() * ( spring->length() - spring->restLength() );		
		force += ( mass2->velocity() - mass1->velocity() ) * spring->damping();
		
//        // debug
//        if( mMassPoints.indexOf( mass1 ) == 0 ) std::cout << "SpringSimulation<Dim>::updateLength() mass1 " << mass1 << " add force  " << force << "\n";
//        if( mMassPoints.indexOf( mass2 ) == 0 ) std::cout << "SpringSimulation<Dim>::updateLength() mass2 " << mass2 << " add force  " << force * -1.0 << "\n";
//        // debug done
        
		mass1->addForce( force );
		mass2->addForce( force * -1.0 );
	}
	
	//	std::cout << "SpringSimulation<Dim>::update() end\n";
}

template< unsigned int Dim >
void
SpringSimulation<Dim>::updateDir()
{
	//std::cout << "SpringSimulation<Dim>::updateDir3() begin\n";
	
	int massCount = mMassPoints.size();
	int dirSpringCount = mDirSprings.size();
	int springCount = mSprings.size();
	
    vis2::Vector3f refDir(0.0, 0.0, 1.0);
    vis2::Vector3f rotCol1;
    vis2::Vector3f rotCol2;
    vis2::Vector3f rotCol3;
    vis2::Matrix33f curRotMax;
    vis2::Matrix33f prefRotMax;
    vis2::Matrix33f curRotMaxT;
    vis2::Matrix33f prefRotMaxT;
    
    vis2::Vector3f worldPrevSpringDir(0.0, 0.0, 0.0);
    vis2::Vector3f worldSpringDir(0.0, 0.0, 0.0);
    vis2::Vector3f localSpringRestDir(0.0, 0.0, 0.0);
    vis2::Vector3f worldSpringRestDir(0.0, 0.0, 0.0);
    
    vis2::Vector3f worldPrevSpringVector;
    vis2::Vector3f worldSpringVector;
    vis2::Vector3f localSpringRestVector;
    vis2::Vector3f worldSpringRestVector;
    
    float springLength;
    float prevSpringLength;
    float dirStiffness;
    float dirDamping;
    
    vis2::Vector3f forceDir;
	vis2::Vector<Dim,float> force;
	
	MassPoint<Dim>* mass1;
	MassPoint<Dim>* mass2;
    DirSpring<Dim>* spring;
    Spring<Dim>* prevSpring;
	
    //std::cout << "springCount " << springCount << " dirSpringCount " << dirSpringCount << "\n";
    
    //vis2::Vector3f worldRefDir(0.0, 0.0, 1.0);
    //vis2::Vector3f worldRefDir(0.0, 1.0, 0.0);
    vis2::Vector3f worldRefDir(1.0, 0.0, 0.0);
    float leveDirDist = 10.0;
    vis2::Vector3f localRefLeverDir1(0.0, leveDirDist, 0.0);
    vis2::Vector3f localRefLeverDir2(0.0, -leveDirDist, 0.0);
    vis2::Vector3f localRefLeverDir3(0.0, 0.0, leveDirDist);
    vis2::Vector3f localRefLeverDir4(0.0, 0.0, -leveDirDist);
    
	for(int sI=0; sI<dirSpringCount; ++sI)
	{
		spring = mDirSprings[sI];
		if( spring->dirStiffness() <= 0.0 ) continue;
        
        prevSpring = spring->firstPrevSpring();
        
        if( prevSpring == NULL ) continue;
        
        worldSpringDir = spring->direction().normalised();
        worldPrevSpringDir = prevSpring->direction().normalised();
        localSpringRestDir = spring->restDir().normalised();        
        worldSpringRestDir = spring->worldRestDir();
        
        //std::cout << "spring " << sI << " wsd " << worldSpringDir << " wpsd " << worldPrevSpringDir << " lsrd " <<localSpringRestDir << " wsrd " << worldSpringRestDir << "\n";
        
        //std::cout << "wsrd " << worldSpringRestDir << "\n";
        
        // rotation from worldRefDir into worldSpringDir
        vis2::Quaternionf worldRefDir2SpringDirQuat( worldRefDir, worldSpringDir );
        // rotation from worldRefDir into worldSpringRestDir
        vis2::Quaternionf worldRefDir2PrefSpringDirQuat( worldRefDir, worldSpringRestDir );
        
        worldRefDir2SpringDirQuat.normalise();
        worldRefDir2PrefSpringDirQuat.normalise();
        
        springLength = spring->length();
        prevSpringLength = prevSpring->length();
        dirStiffness = spring->dirStiffness();
        dirDamping = spring->damping();
        mass1 = spring->massPoint1();
		mass2 = spring->massPoint2();
        
        MassPoint3D* tipMass = spring->massPoint2();
        MassPoint3D* hingeMass = spring->massPoint1();
        MassPoint3D* rootMass = prevSpring->massPoint1();
        
        vis2::Vector3f tipPos = tipMass->position();
        vis2::Vector3f hingePos = hingeMass->position();
        vis2::Vector3f rootPos = rootMass->position();
        
        // new
        worldSpringVector = tipPos - hingePos;
        worldPrevSpringVector = hingePos - rootPos;
        worldSpringRestVector = worldSpringRestDir;
        worldSpringRestVector.setLength(springLength);
        vis2::Vector3f prefTipPos = hingePos + worldSpringRestVector;
        
        //std::cout << "worldSpringRestVector " << worldSpringRestVector << "/n";
        
        // new done
        
        vis2::Vector3f worldPrefHingeLeverDir1 = worldRefDir2PrefSpringDirQuat * localRefLeverDir1;
        vis2::Vector3f worldPrefHingeLeverDir2 = worldRefDir2PrefSpringDirQuat * localRefLeverDir2;
        vis2::Vector3f worldPrefHingeLeverDir3 = worldRefDir2PrefSpringDirQuat * localRefLeverDir3;
        vis2::Vector3f worldPrefHingeLeverDir4 = worldRefDir2PrefSpringDirQuat * localRefLeverDir4;
        
        worldPrefHingeLeverDir1.normalise();
        worldPrefHingeLeverDir2.normalise();
        worldPrefHingeLeverDir3.normalise();
        worldPrefHingeLeverDir4.normalise();
        
//        float leverLength = 10.0;
//
//        worldPrefHingeLeverDir1.setLength(leverLength);
//        worldPrefHingeLeverDir2.setLength(leverLength);
//        worldPrefHingeLeverDir3.setLength(leverLength);
//        worldPrefHingeLeverDir4.setLength(leverLength);
        
//        worldPrefHingeLeverDir1.setLength(prevSpringLength);
//        worldPrefHingeLeverDir2.setLength(prevSpringLength);
//        worldPrefHingeLeverDir3.setLength(prevSpringLength);
//        worldPrefHingeLeverDir4.setLength(prevSpringLength);
        
        vis2::Vector3f prefHingeLeverPos1 = hingePos + worldPrefHingeLeverDir1;
        vis2::Vector3f prefHingeLeverPos2 = hingePos + worldPrefHingeLeverDir2;
        vis2::Vector3f prefHingeLeverPos3 = hingePos + worldPrefHingeLeverDir3;
        vis2::Vector3f prefHingeLeverPos4 = hingePos + worldPrefHingeLeverDir4;
        
        vis2::Vector3f prefHingeLever1TipDir = (prefTipPos - prefHingeLeverPos1);
        vis2::Vector3f prefHingeLever2TipDir = (prefTipPos - prefHingeLeverPos2);
        vis2::Vector3f prefHingeLever3TipDir = (prefTipPos - prefHingeLeverPos3);
        vis2::Vector3f prefHingeLever4TipDir = (prefTipPos - prefHingeLeverPos4);
        
//        vis2::Vector3f prefHingeLever1TipDir = (tipPos - prefHingeLeverPos1);
//        vis2::Vector3f prefHingeLever2TipDir = (tipPos - prefHingeLeverPos2);
//        vis2::Vector3f prefHingeLever3TipDir = (tipPos - prefHingeLeverPos3);
//        vis2::Vector3f prefHingeLever4TipDir = (tipPos - prefHingeLeverPos4);
        
        float prefHingeLever1TipLength = prefHingeLever1TipDir.length();
        float prefHingeLever2TipLength = prefHingeLever2TipDir.length();
        float prefHingeLever3TipLength = prefHingeLever3TipDir.length();
        float prefHingeLever4TipLength = prefHingeLever4TipDir.length();
        
        vis2::Vector3f worldCurHingeLeverDir1 = worldRefDir2SpringDirQuat * localRefLeverDir1;
        vis2::Vector3f worldCurHingeLeverDir2 = worldRefDir2SpringDirQuat * localRefLeverDir2;
        vis2::Vector3f worldCurHingeLeverDir3 = worldRefDir2SpringDirQuat * localRefLeverDir3;
        vis2::Vector3f worldCurHingeLeverDir4 = worldRefDir2SpringDirQuat * localRefLeverDir4;
        
        worldCurHingeLeverDir1.normalise();
        worldCurHingeLeverDir2.normalise();
        worldCurHingeLeverDir3.normalise();
        worldCurHingeLeverDir4.normalise();
        
//        worldCurHingeLeverDir1.setLength(leverLength);
//        worldCurHingeLeverDir2.setLength(leverLength);
//        worldCurHingeLeverDir3.setLength(leverLength);
//        worldCurHingeLeverDir4.setLength(leverLength);
        
//        worldCurHingeLeverDir1.setLength(prevSpringLength);
//        worldCurHingeLeverDir2.setLength(prevSpringLength);
//        worldCurHingeLeverDir3.setLength(prevSpringLength);
//        worldCurHingeLeverDir4.setLength(prevSpringLength);
        
        /*
         std::cout << "lrld1 " << localRefLeverDir1 << " wcld1 " << worldCurHingeLeverDir1 << " wpld1 " << worldPrefLeverDir1 << "\n";
         std::cout << "lrld2 " << localRefLeverDir2 << " wcld2 " << worldCurHingeLeverDir2 << " wpld2 " << worldPrefLeverDir2 << "\n";
         std::cout << "lrld3 " << localRefLeverDir3 << " wcld3 " << worldCurHingeLeverDir3 << " wpld3 " << worldPrefLeverDir3 << "\n";
         std::cout << "lrld4 " << localRefLeverDir4 << " wcld4 " << worldCurHingeLeverDir4 << " wpld4 " << worldPrefLeverDir4 << "\n";
         */
        
        vis2::Vector3f curHingeLeverPos1 = hingePos + worldCurHingeLeverDir1;
        vis2::Vector3f curHingeLeverPos2 = hingePos + worldCurHingeLeverDir2;
        vis2::Vector3f curHingeLeverPos3 = hingePos + worldCurHingeLeverDir3;
        vis2::Vector3f curHingeLeverPos4 = hingePos + worldCurHingeLeverDir4;
        
//        vis2::Vector3f curHingeLever1TipDir = (tipPos - curHingeLeverPos1);
//        vis2::Vector3f curHingeLever2TipDir = (tipPos - curHingeLeverPos2);
//        vis2::Vector3f curHingeLever3TipDir = (tipPos - curHingeLeverPos3);
//        vis2::Vector3f curHingeLever4TipDir = (tipPos - curHingeLeverPos4);
        
        vis2::Vector3f curHingeLever1TipDir = (tipPos - prefHingeLeverPos1);
        vis2::Vector3f curHingeLever2TipDir = (tipPos - prefHingeLeverPos2);
        vis2::Vector3f curHingeLever3TipDir = (tipPos - prefHingeLeverPos3);
        vis2::Vector3f curHingeLever4TipDir = (tipPos - prefHingeLeverPos4);
        
        float curHingeLever1TipLength = curHingeLever1TipDir.length();
        float curHingeLever2TipLength = curHingeLever2TipDir.length();
        float curHingeLever3TipLength = curHingeLever3TipDir.length();
        float curHingeLever4TipLength = curHingeLever4TipDir.length();
        
        // new
        vis2::Vector3f normCurHingeLever1TipDir = curHingeLever1TipDir.normalised();
        vis2::Vector3f normCurHingeLever2TipDir = curHingeLever2TipDir.normalised();
        vis2::Vector3f normCurHingeLever3TipDir = curHingeLever3TipDir.normalised();
        vis2::Vector3f normCurHingeLever4TipDir = curHingeLever4TipDir.normalised();
        // new done
        
//        vis2::Vector3f normPrefHingeLever1TipDir = prefHingeLever1TipDir.normalised();
//        vis2::Vector3f normPrefHingeLever2TipDir = prefHingeLever2TipDir.normalised();
//        vis2::Vector3f normPrefHingeLever3TipDir = prefHingeLever3TipDir.normalised();
//        vis2::Vector3f normPrefHingeLever4TipDir = prefHingeLever4TipDir.normalised();
        
        
        float dirStiffness = spring->dirStiffness();
        float dirDamping = spring->damping();
        
        //dirStiffness = 0.01;
        
        //std::cout << "dirStiff " << dirStiffness << " dirDamp " << dirDamping << "\n";
        
        float hingeForceScale = 0.25;
        
        force = normCurHingeLever1TipDir * dirStiffness * ( prefHingeLever1TipLength - curHingeLever1TipLength ) * hingeForceScale;
        //force = normPrefHingeLever1TipDir * dirStiffness * ( curHingeLever1TipLength - prefHingeLever1TipLength ) * hingeForceScale;
        force += ( hingeMass->velocity() - tipMass->velocity() ) * dirDamping * hingeForceScale;
        
//        // debug
//        if( mMassPoints.indexOf( tipMass ) == 0 ) std::cout << "SpringSimulation<Dim>::updateDir() tipMass " << tipMass << " add force  " << force << "\n";
//        if( mMassPoints.indexOf( hingeMass ) == 0 ) std::cout << "SpringSimulation<Dim>::updateDir() hingeMass " << hingeMass << " add force  " << force * -1.0 << "\n";
//        // debug done
        
        tipMass->addForce( force );
		hingeMass->addForce( force * -1.0 );
        
        //force = normPrefHingeLever2TipDir * dirStiffness * ( curHingeLever2TipLength - prefHingeLever2TipLength ) * hingeForceScale;
        force = normCurHingeLever2TipDir * dirStiffness * ( prefHingeLever2TipLength - curHingeLever2TipLength ) * hingeForceScale;
        force += ( hingeMass->velocity() - tipMass->velocity() ) * dirDamping * hingeForceScale;
        
//        // debug
//        if( mMassPoints.indexOf( tipMass ) == 0 ) std::cout << "SpringSimulation<Dim>::updateDir() tipMass " << tipMass << " add force  " << force << "\n";
//        if( mMassPoints.indexOf( hingeMass ) == 0 ) std::cout << "SpringSimulation<Dim>::updateDir() hingeMass " << hingeMass << " add force  " << force * -1.0 << "\n";
//        // debug done
        
        tipMass->addForce( force );
		hingeMass->addForce( force * -1.0 );
        
        //force = normPrefHingeLever3TipDir * dirStiffness * ( curHingeLever3TipLength - prefHingeLever3TipLength ) * hingeForceScale;
        force = normCurHingeLever3TipDir * dirStiffness * ( prefHingeLever3TipLength - curHingeLever3TipLength ) * hingeForceScale;
        force += ( hingeMass->velocity() - tipMass->velocity() ) * dirDamping * hingeForceScale;
        
//        // debug
//        if( mMassPoints.indexOf( tipMass ) == 0 ) std::cout << "SpringSimulation<Dim>::updateDir() tipMass " << tipMass << " add force  " << force << "\n";
//        if( mMassPoints.indexOf( hingeMass ) == 0 ) std::cout << "SpringSimulation<Dim>::updateDir() hingeMass " << hingeMass << " add force  " << force * -1.0 << "\n";
//        // debug done
        
        tipMass->addForce( force );
		hingeMass->addForce( force * -1.0 );
        
        //force = normPrefHingeLever4TipDir * dirStiffness * ( curHingeLever4TipLength - prefHingeLever4TipLength ) * hingeForceScale;
        force = normCurHingeLever4TipDir * dirStiffness * ( prefHingeLever4TipLength - curHingeLever4TipLength ) * hingeForceScale;
        force += ( hingeMass->velocity() - tipMass->velocity() ) * dirDamping * hingeForceScale;
        
//        // debug
//        if( mMassPoints.indexOf( tipMass ) == 0 ) std::cout << "SpringSimulation<Dim>::updateDir() tipMass " << tipMass << " add force  " << force << "\n";
//        if( mMassPoints.indexOf( hingeMass ) == 0 ) std::cout << "SpringSimulation<Dim>::updateDir() hingeMass " << hingeMass << " add force  " << force * -1.0 << "\n";
//        // debug done
        
        tipMass->addForce( force );
		hingeMass->addForce( force * -1.0 );

        // new tip force
        float tipForceScale = 0.5; // 0.25
        
        vis2::Vector3f curTipPrefTipDir = prefTipPos - tipPos;
        
        force = curTipPrefTipDir * dirStiffness * tipForceScale;
        
//        // debug
//        if( mMassPoints.indexOf( tipMass ) == 0 ) std::cout << "SpringSimulation<Dim>::updateDir() tipMass " << tipMass << " add force  " << force << "\n";
//        if( mMassPoints.indexOf( hingeMass ) == 0 ) std::cout << "SpringSimulation<Dim>::updateDir() hingeMass " << hingeMass << " add force  " << force * -1.0 << "\n";
//        // debug done

        tipMass->addForce( force );
        hingeMass->addForce( force * -1.0 );

        // new root force
        float rootForceScale = 0.5; // 0.25
        
        vis2::Vector3f rootCurTipDir = tipPos - rootPos;
        vis2::Vector3f rootPrefTipDir = prefTipPos - rootPos;
        vis2::Vector3f normRootCurTipDir = rootCurTipDir.normalised();
        float rootCurTipLenth = rootCurTipDir.length();
        float rootPrefTipLength = rootPrefTipDir.length();
        
        force = normRootCurTipDir * ( rootPrefTipLength - rootCurTipLenth ) * dirDamping * rootForceScale;
        
//        // debug
//        if( mMassPoints.indexOf( tipMass ) == 0 ) std::cout << "SpringSimulation<Dim>::updateDir() tipMass " << tipMass << " add force  " << force << "\n";
//        if( mMassPoints.indexOf( hingeMass ) == 0 ) std::cout << "SpringSimulation<Dim>::updateDir() hingeMass " << hingeMass << " add force  " << force * -1.0 << "\n";
//        // debug done
        
        tipMass->addForce( force );
        hingeMass->addForce( force * -1.0 );
	}
	
    //std::cout << "SpringSimulation<Dim>::updateDir() end\n";
}


//template< unsigned int Dim >
//void
//SpringSimulation<Dim>::updateDir()
//{
//	//std::cout << "SpringSimulation<Dim>::updateDir3() begin\n";
//	
//	int massCount = mMassPoints.size();
//	int dirSpringCount = mDirSprings.size();
//	int springCount = mSprings.size();
//	
//    vis2::Vector3f refDir(0.0, 0.0, 1.0);
//    vis2::Vector3f rotCol1;
//    vis2::Vector3f rotCol2;
//    vis2::Vector3f rotCol3;
//    vis2::Matrix33f curRotMax;
//    vis2::Matrix33f prefRotMax;
//    vis2::Matrix33f curRotMaxT;
//    vis2::Matrix33f prefRotMaxT;
//    
//    vis2::Vector3f worldPrevSpringDir(0.0, 0.0, 0.0);
//    vis2::Vector3f worldSpringDir(0.0, 0.0, 0.0);
//    vis2::Vector3f localSpringRestDir(0.0, 0.0, 0.0);
//    vis2::Vector3f worldSpringRestDir(0.0, 0.0, 0.0);
//    float springLength;
//    float dirStiffness;
//    float dirDamping;
//    
//    vis2::Vector3f forceDir;
//	vis2::Vector<Dim,float> force;
//	
//	MassPoint<Dim>* mass1;
//	MassPoint<Dim>* mass2;
//    DirSpring<Dim>* spring;
//    Spring<Dim>* prevSpring;
//	
//    //std::cout << "springCount " << springCount << " dirSpringCount " << dirSpringCount << "\n";
//    
//    vis2::Vector3f worldRefDir(0.0, 0.0, 1.0);
//    float leveDirDist = 1.0;
//    vis2::Vector3f localRefLeverDir1(0.0, leveDirDist, 0.0);
//    vis2::Vector3f localRefLeverDir2(0.0, -leveDirDist, 0.0);
//    vis2::Vector3f localRefLeverDir3(0.0, 0.0, leveDirDist);
//    vis2::Vector3f localRefLeverDir4(0.0, 0.0, -leveDirDist);
//    
//	for(int sI=0; sI<dirSpringCount; ++sI)
//	{
//		spring = mDirSprings[sI];
//		if( spring->dirStiffness() <= 0.0 ) continue;
//
//        prevSpring = spring->firstPrevSpring();
//        
//        worldSpringDir = spring->direction().normalised();
//        
//        if( prevSpring != NULL ) worldPrevSpringDir = prevSpring->direction().normalised();
//        else continue;
//        //else worldPrevSpringDir = worldSpringDir;
//        
//        //else worldPrevSpringDir = vis2::Vector3f(1.0, 0.0, 0.0);
//
//        localSpringRestDir = spring->restDir().normalised();
//        
//        //std::cout << "spring " << sI << " wsd " << worldSpringDir << " wpsd " << worldPrevSpringDir << " lsrd " <<localSpringRestDir << "\n";
//        
//        // rotation from worldRefDir into worldPrevSpringDir
//        vis2::Quaternionf worldRefDir2WorldPrevSpringDirQuat( worldRefDir, worldPrevSpringDir );
//        worldRefDir2WorldPrevSpringDirQuat.normalise();
//        
//        worldSpringRestDir = localSpringRestDir * worldRefDir2WorldPrevSpringDirQuat;
//        worldSpringRestDir.normalise();
//        
//        worldSpringRestDir = spring->worldRestDir();
//        
//        //std::cout << "spring " << sI << " wsd " << worldSpringDir << " wpsd " << worldPrevSpringDir << " lsrd " <<localSpringRestDir << " wsrd " << worldSpringRestDir << "\n";
//  
//        //std::cout << "wsrd " << worldSpringRestDir << "\n";
//        
//        // rotation from worldRefDir into worldSpringDir
//        vis2::Quaternionf worldRefDir2SpringDirQuat( worldRefDir, worldSpringDir );
//        // rotation from worldRefDir into worldSpringRestDir
//        vis2::Quaternionf worldRefDir2PrefSpringDirQuat( worldRefDir, worldSpringRestDir );
//
//        worldRefDir2SpringDirQuat.normalise();
//        worldRefDir2PrefSpringDirQuat.normalise();
//        
//        springLength = spring->length();
//        dirStiffness = spring->dirStiffness();
//        dirDamping = spring->damping();
//        mass1 = spring->massPoint1();
//		mass2 = spring->massPoint2();
//        
//        MassPoint3D* tipMass = spring->massPoint2();
//        MassPoint3D* hingeMass = spring->massPoint1();
//        MassPoint3D* rootMass;
//        
//        if( prevSpring != NULL ) rootMass = prevSpring->massPoint1();
//        else rootMass = NULL;
//        
//        vis2::Vector3f tipPos = tipMass->position();
//        vis2::Vector3f hingePos = hingeMass->position();
//        
//        vis2::Vector3f rootPos;
//        
//        if(rootMass != NULL) rootPos = rootMass->position();
//        else rootPos = hingePos - worldPrevSpringDir;
//        
//        vis2::Vector3f prefTipPos = hingePos + worldSpringRestDir;
//    
//        vis2::Vector3f worldPrefLeverDir1 = worldRefDir2PrefSpringDirQuat * localRefLeverDir1;
//        vis2::Vector3f worldPrefLeverDir2 = worldRefDir2PrefSpringDirQuat * localRefLeverDir2;
//        vis2::Vector3f worldPrefLeverDir3 = worldRefDir2PrefSpringDirQuat * localRefLeverDir3;
//        vis2::Vector3f worldPrefLeverDir4 = worldRefDir2PrefSpringDirQuat * localRefLeverDir4;
//        
//        worldPrefLeverDir1.normalise();
//        worldPrefLeverDir2.normalise();
//        worldPrefLeverDir3.normalise();
//        worldPrefLeverDir4.normalise();
//        
//        vis2::Vector3f prefLeverPos1 = hingePos + worldPrefLeverDir1;
//        vis2::Vector3f prefLeverPos2 = hingePos + worldPrefLeverDir2;
//        vis2::Vector3f prefLeverPos3 = hingePos + worldPrefLeverDir3;
//        vis2::Vector3f prefLeverPos4 = hingePos + worldPrefLeverDir4;
//        
//        vis2::Vector3f prefLever1TipDir = (tipPos - prefLeverPos1);
//        vis2::Vector3f prefLever2TipDir = (tipPos - prefLeverPos2);
//        vis2::Vector3f prefLever3TipDir = (tipPos - prefLeverPos3);
//        vis2::Vector3f prefLever4TipDir = (tipPos - prefLeverPos4);
//        
//        float prefLever1TipLength = prefLever1TipDir.length();
//        float prefLever2TipLength = prefLever2TipDir.length();
//        float prefLever3TipLength = prefLever3TipDir.length();
//        float prefLever4TipLength = prefLever4TipDir.length();
//        
//        
//        vis2::Vector3f worldCurLeverDir1 = worldRefDir2SpringDirQuat * localRefLeverDir1;
//        vis2::Vector3f worldCurLeverDir2 = worldRefDir2SpringDirQuat * localRefLeverDir2;
//        vis2::Vector3f worldCurLeverDir3 = worldRefDir2SpringDirQuat * localRefLeverDir3;
//        vis2::Vector3f worldCurLeverDir4 = worldRefDir2SpringDirQuat * localRefLeverDir4;
//        
//        worldCurLeverDir1.normalise();
//        worldCurLeverDir2.normalise();
//        worldCurLeverDir3.normalise();
//        worldCurLeverDir4.normalise();
//        
//        /*
//        std::cout << "lrld1 " << localRefLeverDir1 << " wcld1 " << worldCurLeverDir1 << " wpld1 " << worldPrefLeverDir1 << "\n";
//        std::cout << "lrld2 " << localRefLeverDir2 << " wcld2 " << worldCurLeverDir2 << " wpld2 " << worldPrefLeverDir2 << "\n";
//        std::cout << "lrld3 " << localRefLeverDir3 << " wcld3 " << worldCurLeverDir3 << " wpld3 " << worldPrefLeverDir3 << "\n";
//        std::cout << "lrld4 " << localRefLeverDir4 << " wcld4 " << worldCurLeverDir4 << " wpld4 " << worldPrefLeverDir4 << "\n";
//         */
//        
//        vis2::Vector3f curLeverPos1 = hingePos + worldCurLeverDir1;
//        vis2::Vector3f curLeverPos2 = hingePos + worldCurLeverDir2;
//        vis2::Vector3f curLeverPos3 = hingePos + worldCurLeverDir3;
//        vis2::Vector3f curLeverPos4 = hingePos + worldCurLeverDir4;
//        
//        vis2::Vector3f curLever1TipDir = (tipPos - curLeverPos1);
//        vis2::Vector3f curLever2TipDir = (tipPos - curLeverPos2);
//        vis2::Vector3f curLever3TipDir = (tipPos - curLeverPos3);
//        vis2::Vector3f curLever4TipDir = (tipPos - curLeverPos4);
//        
//        float curLever1TipLength = curLever1TipDir.length();
//        float curLever2TipLength = curLever2TipDir.length();
//        float curLever3TipLength = curLever3TipDir.length();
//        float curLever4TipLength = curLever4TipDir.length();
//        
//        vis2::Vector3f normPrefLever1TipDir = prefLever1TipDir.normalised();
//        vis2::Vector3f normPrefLever2TipDir = prefLever2TipDir.normalised();
//        vis2::Vector3f normPrefLever3TipDir = prefLever3TipDir.normalised();
//        vis2::Vector3f normPrefLever4TipDir = prefLever4TipDir.normalised();
//        
//        
//        float dirStiffness = spring->dirStiffness();
//        float dirDamping = spring->damping();
//        
//        //dirStiffness = 0.01;
//        
//        //std::cout << "dirStiff " << dirStiffness << " dirDamp " << dirDamping << "\n";
//        
//        float hingeForceScale = 0.25;
//        
//        //std::cout << "normPrefLever1TipDir " << normPrefLever1TipDir << " normPrefLever2TipDir " << normPrefLever2TipDir << " normPrefLever3TipDir " << normPrefLever3TipDir << " normPrefLever4TipDir " << normPrefLever4TipDir << "\n";
//        
//        force = normPrefLever1TipDir * dirStiffness * ( curLever1TipLength - prefLever1TipLength ) * hingeForceScale;
//        force += ( hingeMass->velocity() - tipMass->velocity() ) * dirDamping * hingeForceScale;
//        tipMass->addForce( force );
//		hingeMass->addForce( force * -1.0 );
//        
//        force = normPrefLever2TipDir * dirStiffness * ( curLever2TipLength - prefLever2TipLength ) * hingeForceScale;
//        force += ( hingeMass->velocity() - tipMass->velocity() ) * dirDamping * hingeForceScale;
//        tipMass->addForce( force );
//		hingeMass->addForce( force * -1.0 );
//        
//        force = normPrefLever3TipDir * dirStiffness * ( curLever3TipLength - prefLever3TipLength ) * hingeForceScale;
//        force += ( hingeMass->velocity() - tipMass->velocity() ) * dirDamping * hingeForceScale;
//        tipMass->addForce( force );
//		hingeMass->addForce( force * -1.0 );
//        
//        force = normPrefLever4TipDir * dirStiffness * ( curLever4TipLength - prefLever4TipLength ) * hingeForceScale;
//        force += ( hingeMass->velocity() - tipMass->velocity() ) * dirDamping * hingeForceScale;
//        tipMass->addForce( force );
//		hingeMass->addForce( force * -1.0 );
//        
//	}
//	
//    //std::cout << "SpringSimulation<Dim>::updateDir() end\n";
//}

template< unsigned int Dim >
void
SpringSimulation<Dim>::updateGravity()
{
    int massCount = mMassPoints.size();
    int springCount = mSprings.size();
    MassPoint<Dim>* mass;
    
	for(int pI=0; pI<massCount; ++pI)
	{
		mass = mMassPoints[pI];
        
//        // debug
//        if( mMassPoints.indexOf( mass ) == 0 ) std::cout << "SpringSimulation<Dim>::updateGravity() mass " << mass << " add force  " << mGravity << "\n";
//        // debug done
        
        mass->addForce( mGravity );
	}
}

template< unsigned int Dim >
void
SpringSimulation<Dim>::updateDamping()
{
    int massCount = mMassPoints.size();
    int springCount = mSprings.size();
    MassPoint<Dim>* mass;
    vis2::Vector3f force;
    
    float damping_1 = mDamping * -1.0;
    
	for(int pI=0; pI<massCount; ++pI)
	{
		mass = mMassPoints[pI];
        force = mass->velocity() * damping_1;
        
//        // debug
//        if( mMassPoints.indexOf( mass ) == 0 ) std::cout << "SpringSimulation<Dim>::updateDamping() mass " << mass << " add force  " << force << "\n";
//        // debug done
        
        mass->addForce( force );
	}
}

template< unsigned int Dim >
void
SpringSimulation<Dim>::updatePropulsion()
{
    int springCount = mSprings.size();
    
    QVector< MassPoint< Dim>* > propelledMassPoints;
    
    for(int sI=0; sI<springCount; ++sI)
    {
        MassPoint3D* mass1 = mSprings[sI]->massPoint1();
        MassPoint3D* mass2 = mSprings[sI]->massPoint2();
        const vis2::Vector3f& dir = mSprings[sI]->direction();
        
        if( propelledMassPoints.contains(mass1) ) continue;
        else propelledMassPoints.append(mass1);
         
        float springLength = dir.length();
        
        if( springLength < 0.0001 ) continue;
        
        vis2::Vector3f force;
        vis2::Vector3f velDiff;
        vis2::Vector3f velSum;
        vis2::Vector3f normVel;
        vis2::Vector3f normVelDiff;
        vis2::Vector3f normVelSum;
        vis2::Vector3f normDir;
        vis2::Vector3f tmp;
        vis2::Vector3f normN;
        float dampAmount;
        float propAmount;
        float velLength;
        float velDiffLength;
        float velSumLength;
        vis2::Vector3f propForce;
        vis2::Vector3f dampForce;
        
        // mass point 1 propulsion
        {
            const vis2::Vector3f& vel = mass1->velocity();
            velLength = vel.length();
            velDiff = mass1->velocity() - mass2->velocity();
            velDiffLength = velDiff.length();
            if( velDiffLength < 0.0001 ) continue;
            
            velSum = mass1->velocity() + mass2->velocity();
            velSumLength = velSum.length();
            if( velSumLength < 0.0001 ) continue;
            
            //std::cout << "spring dir " << dir << " mass1 vel " << mass1->velocity() << " mass2 vel " << mass2->velocity() << " diff " << velDiff << "\n";
            
            normVel = vel.normalised();
            normVelDiff = velDiff.normalised();
            normVelSum = velSum.normalised();
            normDir = dir.normalised();
            
            // calculate propulsion
            tmp = normDir.cross(normVelDiff);
            tmp.normalise();
            normN = tmp.cross(normDir);
            normN.normalise();
            
            propAmount = fabs( normVelDiff.dot( normN ) ) * velDiffLength * springLength;
            propForce = normDir * propAmount * mPropulsionScale * -1.0;
            
            //std::cout << "prop tmp " << tmp << " N " << normN << " amnt " << propAmount << " force " <<  propForce << "\n";
            
            // calculate damping
            tmp = normDir.cross(normVel);
            tmp.normalise();
            normN = tmp.cross(normDir);
            normN.normalise();
            
//            dampAmount = fabs( normVel.dot( normN ) ) * velLength * springLength;
//            dampForce = normDir * dampAmount * mViscosityScale;
            
            dampAmount = fabs( normVelSum.dot( normN ) ) * velLength * springLength;
            dampForce = normN * dampAmount * mViscosityScale;
            
            dampAmount = fabs( normVel.dot( normN ) ) * velLength * springLength;
            dampForce += normDir * dampAmount * mViscosityScale;
            
            
            //std::cout << "damp tmp " << tmp << " N " << normN << " amnt " << dampAmount << " force " <<  dampForce << "\n";
            
            force = propForce - dampForce;
            
//            // debug
//            if( mMassPoints.indexOf( mass1 ) == 0 ) std::cout << "SpringSimulation<Dim>::updatePropulsion() mass1 " << mass1 << " dampForce  " << dampForce << " propForce " << propForce << "\n";
//            // debug done
            
            mass1->addForce( propForce - dampForce );
        }
    }
}

template< unsigned int Dim >
template<class Solver>
void
SpringSimulation<Dim>::solve( Solver& pSolver )
{
    //std::cout << "SpringSimulation<Dim>::solve( Solver& pSolver ) begin\n";
    
    int massCount = mMassPoints.size();
    MassPoint<Dim>* mass;
    
    // numerical integration
	for(int pI=0; pI<massCount; ++pI)
	{
		mass = mMassPoints[pI];
        
        vis2::Vector<Dim,float>& mpForce = mass->force();
        
        for(int d=0; d<Dim; ++d)
        {
            if( isnan( mpForce.m[d] ) ) mpForce.m[d] = 0.0;
        }
        
        //if(pI == 0) std::cout << "point " << pI << " mass " << mass << " pos " << mass->position() << " force  " << mass->force() << "\n";
        
		if( mass->mass() > 0.0 ) pSolver.solve( mass->position(), mass->velocity(), mass->force() / mass->mass(), mass->backupPosition(), mass->backupVelocity() );
        
        // is nan check
        vis2::Vector<Dim,float>& mpPosition = mass->position();
        vis2::Vector<Dim,float>& mpVelocity = mass->velocity();
        vis2::Vector<Dim,float>& mpBackupPosition = mass->backupPosition();
        vis2::Vector<Dim,float>& mpBackupVelocity = mass->backupVelocity();
        
        for(int d=0; d<Dim; ++d)
        {
            if( isnan( mpBackupPosition.m[d] ) )
            {
                mpBackupPosition.m[d] = mpPosition.m[d];
            }
            if( isnan( mpBackupVelocity.m[d] ) )
            {
                mpBackupVelocity.m[d] = mpVelocity.m[d];
            }
        }
	}
    
    //std::cout << "SpringSimulation<Dim>::solve( Solver& pSolver ) end\n";
}

template< unsigned int Dim >
void
SpringSimulation<Dim>::update()
{
//    std::cout << "SpringSim gravity " << mGravity << " damping " << mDamping << " propScale " << mPropulsionScale << " visScale " << mViscosityScale << "\n";
    
    int massCount = mMassPoints.size();
    int springCount = mSprings.size();
    
    //std::cout << "massCount " << massCount << " springCount " << springCount << "\n";

	// refresh backups
	for(int pI=0; pI<massCount; ++pI)
	{
		mMassPoints[pI]->update();
        
//        // debug
//        std::cout << "mp " << pI << " : " << mMassPoints[pI];
//        const QVector< Spring<Dim>* >& springs = mMassPoints[pI]->springs();
//        for(int sI=0; sI<springs.size(); ++sI) std::cout << " sI " << sI << " : " << springs[sI];
//        std::cout << "\n";
//        // debug done
        
	}
	for(int sI=0; sI<springCount; ++sI)
	{
		mSprings[sI]->update();
        
//        // debug
//        std::cout << "sI " << sI << " : " << mSprings[sI] << " mp1 " << mSprings[sI]->massPoint1() << " mp2 " << mSprings[sI]->massPoint2() << "\n";
//        // debug done
	}
    
    mSimStep++;
}

template< unsigned int Dim >
bool
SpringSimulation<Dim>::checkMassPointInSpring( MassPoint<Dim>* pMassPoint ) const
{
    int springCount = mSprings.size();
    int angledSpringCount = mAngledSprings.size();
    int dirSpringCount = mDirSprings.size();
    
    Spring<Dim>* spring;
    
    for(int sI=0;sI<springCount; ++sI)
    {
        spring = mSprings[sI];
        
        if( spring->massPoint1() == pMassPoint || spring->massPoint2() == pMassPoint ) return true;
    }
    
    for(int sI=0;sI<angledSpringCount; ++sI)
    {
        spring = mAngledSprings[sI];
        
        if( spring->massPoint1() == pMassPoint || spring->massPoint2() == pMassPoint ) return true;
    }
    
    for(int sI=0;sI<dirSpringCount; ++sI)
    {
        spring = mDirSprings[sI];
        
        if( spring->massPoint1() == pMassPoint || spring->massPoint2() == pMassPoint ) return true;
    }
    
    return false;
}


#endif