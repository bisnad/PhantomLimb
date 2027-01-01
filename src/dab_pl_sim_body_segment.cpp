/** \file dab_pl_sim_body_segment.cpp
 */

#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_node.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_math_tools.h"
//#include "iso_com_manager.h"

using namespace dab;
using namespace dab::pl;

int BodySegment::sId = 0;
float BodySegment::sSpringLength = 0.05;
float BodySegment::sSpringLengthStiffness = 0.9; // 0.9
float BodySegment::sSpringDirStiffness = 0.1; // 0.3, 0.1, 0.01
float BodySegment::sSpringDamping = 0.3; // 0.1
float BodySegment::sPointMass = 0.1;
float BodySegment::sWidth = 0.0;

BodySegment::BodySegment( const Vectorf<3>& pRootPosition )
: mId( sId++ )
, mName("segment" + std::to_string(mId))
, mRootPosition( pRootPosition )
, mSpringLength( sSpringLength )
, mSpringLengthStiffness( sSpringLengthStiffness )
, mSpringDirStiffness( sSpringDirStiffness )
, mSpringDamping( sSpringDamping )
, mPointMass( sPointMass )
, mWidth( sWidth )
, mRootFixed( false )
, mTipFixed( false )
, mBodyNode( NULL )
{
    mBodyNode = new BodyNode( this );
    
    mWidthProfile.push_back(mWidth);
    
    //!!BodySimulation::get().addBodySegment(this);
}

BodySegment::BodySegment( std::vector< DirSpring3D* > pSprings )
: mId( sId++ )
, mName("segment" + std::to_string(mId))
, mRootPosition( pSprings[0]->massPoint1()->position() )
, mSpringLength( sSpringLength )
, mSpringLengthStiffness( sSpringLengthStiffness )
, mSpringDirStiffness( sSpringDirStiffness )
, mSpringDamping( sSpringDamping )
, mPointMass( sPointMass )
, mWidth( sWidth )
, mRootFixed( false )
, mTipFixed( false )
, mBodyNode( NULL )
{
    mBodyNode = new BodyNode( this );
    
	int springCount = pSprings.size();
	mSprings.resize(springCount);
	for(int sI=0; sI<springCount; ++sI) mSprings[sI] = pSprings[sI];
    mWidthProfile.resize(springCount + 1);
    for(int sI=0; sI<springCount+1; ++sI) mWidthProfile[sI] = mWidth;
    
    //!!BodySimulation::get().addBodySegment(this);
}

BodySegment::BodySegment( std::vector< DirSpring3D* > pSprings, std::vector<float> pWidthProfile )
: mId( sId++ )
, mName("segment" + std::to_string(mId))
, mRootPosition( pSprings[0]->massPoint1()->position() )
, mSpringLength( sSpringLength )
, mSpringLengthStiffness( sSpringLengthStiffness )
, mSpringDirStiffness( sSpringDirStiffness )
, mSpringDamping( sSpringDamping )
, mPointMass( sPointMass )
, mWidth( pWidthProfile.back() )
, mRootFixed( false )
, mTipFixed( false )
, mBodyNode( NULL )
{
    mBodyNode = new BodyNode( this );
    
	int springCount = pSprings.size();
	mSprings.resize(springCount);
	for(int sI=0; sI<springCount; ++sI) mSprings[sI] = pSprings[sI];
    mWidthProfile.resize(springCount + 1);
    for(int sI=0; sI<springCount+1; ++sI) mWidthProfile[sI] = pWidthProfile[sI];
    
    //!!BodySimulation::get().addBodySegment(this);
}

BodySegment::BodySegment( const std::string& pName, const Vectorf<3>& pRootPosition )
: mId( sId++ )
, mName( pName )
, mRootPosition( pRootPosition )
, mSpringLength( sSpringLength )
, mSpringLengthStiffness( sSpringLengthStiffness )
, mSpringDirStiffness( sSpringDirStiffness )
, mSpringDamping( sSpringDamping )
, mPointMass( sPointMass )
, mWidth( sWidth )
, mRootFixed( false )
, mTipFixed( false )
, mBodyNode( NULL )
{
    mBodyNode = new BodyNode( this );
    
    mWidthProfile.push_back(mWidth);

    //!!BodySimulation::get().addBodySegment(this);
}

BodySegment::BodySegment( const std::string& pName, std::vector< DirSpring3D* > pSprings )
: mId( sId++ )
, mName( pName )
, mRootPosition( pSprings[0]->massPoint1()->position() )
, mSpringLength( sSpringLength )
, mSpringLengthStiffness( sSpringLengthStiffness )
, mSpringDirStiffness( sSpringDirStiffness )
, mSpringDamping( sSpringDamping )
, mPointMass( sPointMass )
, mWidth( sWidth )
, mRootFixed( false )
, mTipFixed( false )
, mBodyNode( NULL )
{
    mBodyNode = new BodyNode( this );
    
	int springCount = pSprings.size();
	mSprings.resize(springCount);
	for(int sI=0; sI<springCount; ++sI) mSprings[sI] = pSprings[sI];
    mWidthProfile.resize(springCount + 1);
    for(int sI=0; sI<springCount+1; ++sI) mWidthProfile[sI] = mWidth;
    
    //!!BodySimulation::get().addBodySegment(this);
}

BodySegment::BodySegment( const std::string& pName, std::vector< DirSpring3D* > pSprings, std::vector<float> pWidthProfile )
: mId( sId++ )
, mName( pName )
, mRootPosition( pSprings[0]->massPoint1()->position() )
, mSpringLength( sSpringLength )
, mSpringLengthStiffness( sSpringLengthStiffness )
, mSpringDirStiffness( sSpringDirStiffness )
, mSpringDamping( sSpringDamping )
, mPointMass( sPointMass )
, mWidth( pWidthProfile.back() )
, mRootFixed( false )
, mTipFixed( false )
, mBodyNode( NULL )
{
    //std::cout << "BodySegment::BodySegment " << pName.toStdString() << "\n";
    
    mBodyNode = new BodyNode( this );
    
	int springCount = pSprings.size();
	mSprings.resize(springCount);
	for(int sI=0; sI<springCount; ++sI) mSprings[sI] = pSprings[sI];
    mWidthProfile.resize(springCount + 1);
    for(int sI=0; sI<springCount+1; ++sI) mWidthProfile[sI] = pWidthProfile[sI];
    
    //!!BodySimulation::get().addBodySegment(this);
}

BodySegment::BodySegment( const std::string& pName, const Vectorf<3>& pRootPosition, const Vectorf<3>& pDirection, float pStartWidth, float pEndWidth )
: mId( sId++ )
, mName( pName )
, mRootPosition( pRootPosition )
, mSpringLength( sSpringLength )
, mSpringLengthStiffness( sSpringLengthStiffness )
, mSpringDirStiffness( sSpringDirStiffness )
, mSpringDamping( sSpringDamping )
, mPointMass( sPointMass )
, mWidth( pStartWidth )
, mRootFixed( false )
, mTipFixed( false )
, mBodyNode( NULL )
{
    mBodyNode = new BodyNode( this );
    
    mWidthProfile.push_back(mWidth);
    
    //!!BodySimulation::get().addBodySegment(this);
    
    extend( pDirection, pEndWidth );
}

BodySegment::BodySegment( const std::string& pName, BodySegment* pPreviousSegment, unsigned int pPointIndex, const Vectorf<3>& pDirection, float pStartWidth, float pEndWidth  )
: mId( sId++ )
, mName( pName )
, mSpringLength( sSpringLength )
, mSpringLengthStiffness( sSpringLengthStiffness )
, mSpringDirStiffness( sSpringDirStiffness )
, mSpringDamping( sSpringDamping )
, mPointMass( sPointMass )
, mWidth( pStartWidth )
, mRootFixed( false )
, mTipFixed( false )
, mBodyNode( NULL )
{
    mBodyNode = new BodyNode( this );
    
    mWidthProfile.push_back(mWidth);
    
    //!!BodySimulation::get().addBodySegment(this);
    
    const std::vector< DirSpring3D* >& prevSprings = pPreviousSegment->springs();
    DirSpring3D* attachmentSpring;
    if( pPointIndex == 0 ) attachmentSpring = prevSprings[0];
    else if( pPointIndex >= prevSprings.size() ) attachmentSpring = prevSprings[ prevSprings.size() - 1 ];
    else attachmentSpring = prevSprings[pPointIndex];
    mRootPosition = attachmentSpring->massPoint1()->position();
    
    
    Vectorf<3> direction = MathTools::rel2absDirection(attachmentSpring->direction(), pDirection);
    
    
    //vis2::Vector3f direction = MathTools::abs2relDirection(attachmentSpring->direction(), pDirection);
    
    std::cout << "new body segment " << mName << " relDir " << pDirection << " prevDir " << attachmentSpring->direction() << " absDir " << direction << "\n";
    
    extend( direction, pEndWidth );
    
    pPreviousSegment->attach( this, pPointIndex );
    
    mSprings[0]->setRestDir(pDirection);
}

BodySegment::~BodySegment()
{
    //std::cout << "BodySegment::~BodySegment begin\n";
    
    //std::cout << "name " << mName.toStdString() << "\n";
    
    //!!BodySimulation::get().removeBodySegment(this);
    //!!ComManager::get().deregisterSegment(mName);
    
    // remove nody node
    if( mBodyNode != NULL )
    {
        //std::cout << "node " << mBodyNode << "\n";
        
        delete mBodyNode;
        mBodyNode = NULL;
    }
    
    // remove motor neurons
    int motorNeuronCount = mMotorNeurons.size();
    for(int nI=motorNeuronCount-1; nI>= 0; --nI) delete mMotorNeurons[nI];
    mMotorNeurons.clear();
    
    // remove sensors
    int sensorNeuronCount = mSensorNeurons.size();
    for(int nI=sensorNeuronCount-1; nI>= 0; --nI) delete mSensorNeurons[nI];
    mSensorNeurons.clear();

    // remove springs
	SpringSimulation3D& springSimulation = SpringSimulation3D::get();
    
	int springCount = mSprings.size();
	for(int sI=0; sI<springCount; ++sI)
	{
        //std::cout << "remove body segment spring " << mSprings[sI] << "\n";
        
		springSimulation.removeSpring( mSprings[sI] );
        delete mSprings[sI];
	}
	mSprings.clear();
    
    //std::cout << "BodySegment::~BodySegment end\n";
}

int
BodySegment::id() const
{
    return mId;
}

const std::string&
BodySegment::name() const
{
    return mName;
}

BodyNode*
BodySegment::node()
{
    return mBodyNode;
}

const BodyNode*
BodySegment::node() const
{
    return mBodyNode;
}

int BodySegment::springIndex(const DirSpring3D* pSpring) const
{
    auto it = std::find(mSprings.begin(), mSprings.end(), const_cast<DirSpring3D*>(pSpring));
    if (it == mSprings.end()) return -1;
    return static_cast<int>(std::distance(mSprings.begin(), it));
}

const DirSpring3D*
BodySegment::spring( unsigned int pSpringIndex ) const
{
    if( pSpringIndex >= mSprings.size() ) return NULL;
    return mSprings[pSpringIndex];
}

DirSpring3D*
BodySegment::spring( unsigned int pSpringIndex )
{
    if( pSpringIndex >= mSprings.size() ) return NULL;
    return mSprings[pSpringIndex];
}

const std::vector<DirSpring3D*>& 
BodySegment::springs() const
{
    return mSprings;
}

const MassPoint3D*
BodySegment::massPoint( unsigned int pMassPointIndex ) const
{
    if( pMassPointIndex >= mSprings.size() + 1 ) return NULL;
    if( pMassPointIndex == 0 ) return mSprings[pMassPointIndex]->massPoint1();
    else return mSprings[ static_cast<int>(pMassPointIndex) - 1]->massPoint2();
}

MassPoint3D*
BodySegment::massPoint( unsigned int pMassPointIndex )
{
    if( pMassPointIndex >= mSprings.size() + 1 ) return NULL;
    if( pMassPointIndex == 0 ) return mSprings[pMassPointIndex]->massPoint1();
    else return mSprings[ static_cast<int>(pMassPointIndex) - 1]->massPoint2();
}

const std::vector<float>& 
BodySegment::widthProfile() const
{
    return mWidthProfile;
}

void
BodySegment::configureSpringLength( float pSpringLength )
{
    sSpringLength = pSpringLength;
}

void
BodySegment::configureSpringLengthStiffness( float pSpringLengthStiffness )
{
    sSpringLengthStiffness = pSpringLengthStiffness;
}

void
BodySegment::configureSpringDirStiffness( float pSpringDirStiffness )
{
    //std::cout << "BodySegment::configureSpringDirStiffness( " <<  pSpringDirStiffness << " )\n";
    
    sSpringDirStiffness = pSpringDirStiffness;
}

void
BodySegment::configureSpringDamping( float pSpringDamping )
{
    sSpringDamping = pSpringDamping;
}

void
BodySegment::configurePointMass( float pPointMass )
{
    sPointMass = pPointMass;
}

void
BodySegment::configureWidth( float pWidth )
{
    sWidth = pWidth;
}

void
BodySegment::setSpringLength( float pSpringLength )
{
	mSpringLength = pSpringLength;
}

void
BodySegment::setSpringLengthStiffness( float pSpringLengthStiffness )
{
	mSpringLengthStiffness = pSpringLengthStiffness;
}

void
BodySegment::setSpringDirStiffness( float pSpringDirStiffness )
{
	mSpringDirStiffness = pSpringDirStiffness;
}

void
BodySegment::setSpringDamping( float pSpringDamping )
{
	mSpringDamping = pSpringDamping;
}

void
BodySegment::setPointMass( float pPointMass )
{
	mPointMass = pPointMass;
}

void
BodySegment::setWidth( float pWidth )
{
    mWidth = pWidth;
}

void
BodySegment::setSpringLength( int pSpringIndex, float pSpringLength )
{
    //std::cout << "BodySegment " << mName << " setSpringLength( " << pSpringIndex << ", " <<  pSpringLength << " )\n";
    
    int springCount = mSprings.size();
    
    if( pSpringIndex >= 0 && pSpringIndex < springCount )
    {
        mSprings[pSpringIndex]->setRestLength( pSpringLength );
    }
    else if( pSpringIndex < 0 )
    {
        mSpringLength = pSpringLength;
        
        for(int sI=0; sI<springCount; ++sI) mSprings[sI]->setRestLength( mSpringLength );
    }
}

void
BodySegment::setSpringLengthStiffness( int pSpringIndex, float pSpringLengthStiffness )
{
    int springCount = mSprings.size();
    
    if( pSpringIndex >= 0 && pSpringIndex < springCount ) mSprings[pSpringIndex]->setStiffness( pSpringLengthStiffness );
    else if( pSpringIndex < 0 )
    {
        mSpringLengthStiffness = pSpringLengthStiffness;
        
        for(int sI=0; sI<springCount; ++sI)
        {
            //std::cout << "spring " << sI << " set stiffness " << mSpringLengthStiffness << "\n";
            
            mSprings[sI]->setStiffness( mSpringLengthStiffness );
        }
    }
}

void
BodySegment::setSpringDirStiffness( int pSpringIndex, float pSpringDirStiffness )
{
    //std::cout << "BodySegment::setSpringDirStiffness( " << pSpringIndex << " , " <<  pSpringDirStiffness << " )\n";
    
    int springCount = mSprings.size();
    
    if( pSpringIndex >= 0 && pSpringIndex < springCount ) mSprings[pSpringIndex]->setDirStiffness( pSpringDirStiffness );
    else if( pSpringIndex < 0 )
    {
        mSpringDirStiffness = pSpringDirStiffness;
        
        for(int sI=0; sI<springCount; ++sI) mSprings[sI]->setDirStiffness( pSpringDirStiffness );
    }
}

void
BodySegment::setSpringDamping( int pSpringIndex, float pSpringDamping )
{
    int springCount = mSprings.size();
    
    if( pSpringIndex >= 0 && pSpringIndex < springCount ) mSprings[pSpringIndex]->setDamping( pSpringDamping );
    else if( pSpringIndex < 0 )
    {
        mSpringDamping = pSpringDamping;
        
        for(int sI=0; sI<springCount; ++sI) mSprings[sI]->setDamping( pSpringDamping );
    }
}

void
BodySegment::setPointMass( int pPointIndex, float pPointMass )
{
    int springCount = mSprings.size();
    
    if( pPointIndex >= 0 && pPointIndex <= springCount )
    {
        if( pPointIndex == 0 ) mSprings[0]->massPoint1()->setMass(pPointMass);
        else mSprings[pPointIndex - 1]->massPoint2()->setMass(pPointMass);
    }
    else if( pPointIndex < 0 )
    {
        mPointMass = pPointMass;
        
        mSprings[0]->massPoint1()->setMass(pPointMass);
        
        for(int sI=0; sI<springCount; ++sI) mSprings[sI]->massPoint2()->setMass(pPointMass);
    }
}

void
BodySegment::setWidth( int pWidthIndex, float pWidth)
{
    int widthCount = mWidthProfile.size();
        
    if( pWidthIndex >= 0 && pWidthIndex < widthCount )
    {
        mWidthProfile[pWidthIndex] = pWidth;
    }
    else
    {
        mWidth = pWidth;
        
        for(int wI=0; wI<widthCount; ++wI) mWidthProfile[wI] = pWidth;
    }
}

void
BodySegment::setWidthProfile( const std::vector<float>& pWidthProfile )
{
    int pWidthCount = static_cast<int>(pWidthProfile.size());
    int widthCount = static_cast<int>(mWidthProfile.size());
    float lastWidth = widthCount > 0 ? mWidthProfile.back() : mWidth;

    int wI = 0;
    for (; wI < pWidthCount && wI < widthCount; ++wI)
    {
        lastWidth = pWidthProfile[wI];
        mWidthProfile[wI] = lastWidth;
    }
    for (; wI < widthCount; ++wI)
    {
        mWidthProfile[wI] = lastWidth;
    }
}

void
BodySegment::setDir( int pSpringIndex, const Vectorf<3>& pDir )
{
    int springCount = mSprings.size();
    
    if( pSpringIndex >= 0 && pSpringIndex < springCount ) mSprings[pSpringIndex]->setRestDir( pDir );
    else if( pSpringIndex < 0 ) for(int sI=0; sI<springCount; ++sI) mSprings[sI]->setRestDir( pDir );
}

void
BodySegment::addDir( int pSpringIndex, const Vectorf<3>& pDir )
{
    int springCount = mSprings.size();
    
    if( pSpringIndex >= 0 && pSpringIndex < springCount ) mSprings[pSpringIndex]->setRestDir( mSprings[pSpringIndex]->restDir() + pDir );
    else if( pSpringIndex < 0 ) for(int sI=0; sI<springCount; ++sI) mSprings[sI]->setRestDir( mSprings[sI]->restDir() + pDir );
}

void
BodySegment::fixRoot( bool pFixed )
{
	mRootFixed = pFixed;
	
	int springCount = mSprings.size();
	
	if( springCount > 0 )
	{
		if( mRootFixed == true ) mSprings[0]->massPoint1()->setMass( 0.0 );
		else mSprings[0]->massPoint1()->setMass( mPointMass );
	}
}

void
BodySegment::fixTip( bool pFixed )
{
	mTipFixed = pFixed;
	
	int springCount = mSprings.size();
	
	if( springCount > 0 )
	{
		if( mTipFixed == true ) mSprings[ springCount -1 ]->massPoint2()->setMass( 0.0 );
		else mSprings[  springCount -1 ]->massPoint2()->setMass( mPointMass );
	}
}

void
BodySegment::extend( const Vectorf<3>& pDirection, float pWidth )
{
    //std::cout << "BodySegment::extend( " << pDirection << " )\n";
	
	int springCount = mSprings.size();
	MassPoint3D* mp1, *mp2;
    DirSpring3D* prevSpring;

	if( springCount > 0 ) prevSpring = mSprings[ springCount - 1 ];
    else prevSpring = NULL;
    
	// get or create mp1
	if( prevSpring == NULL )
	{
		if( mRootFixed == true ) mp1 = new MassPoint3D( 0.0, mRootPosition );
		else mp1 = new MassPoint3D( mPointMass, mRootPosition );
	}
	else mp1 = prevSpring->massPoint2();
    
    Vectorf<3> mp2Pos;
    if( prevSpring == NULL ) mp2Pos = mp1->position() + pDirection;
    else
    {
        Vectorf<3> worldPrevSpringDir = prevSpring->direction().normalized();
        
        mp2Pos = mp1->position() + MathTools::rel2absDirection(worldPrevSpringDir, pDirection);

        //std::cout << " prevDir " << prevSpring->direction().normalized() << " dir1 " << pDirection << " dir2 " << rotMax.transposed() * pDirection << "\n";
    }
    
	// create mp2
	if( mTipFixed == true )
	{
		mp2 = new MassPoint3D( 0.0, mp2Pos );
		if( springCount > 0 ) mSprings[ springCount - 1 ]->massPoint2()->setMass( mPointMass );
	}
	else mp2 = new MassPoint3D( mPointMass, mp2Pos );
	
	//std::cout << "extend mp1 " << mp1->position() << " mp2 " << mp2->position() << "\n";
	
	DirSpring3D* newSpring = new DirSpring3D( mp1, mp2, pDirection.norm(), mSpringLengthStiffness, pDirection, mSpringDirStiffness, mSpringDamping );
	mSprings.push_back( newSpring );
	
	SpringSimulation3D::get().addSpring( newSpring );
    
    if(pWidth < 0.0) mWidthProfile.push_back( mWidth );
    else mWidthProfile.push_back( pWidth );
}

void
BodySegment::extend( const Vectorf<3>& pDirection, float pMassPointMass, float pSpringLengthStiffness, float pSpringAngleStiffness, float pSpringDamping, float pWidth )
{
    //std::cout << "BodySegment::extend( " << pDirection << " )\n";
    
	int springCount = mSprings.size();
	MassPoint3D* mp1, *mp2;
    DirSpring3D* prevSpring;
    
    if( springCount > 0 ) prevSpring = mSprings[ springCount - 1 ];
    else prevSpring = NULL;
	
	// get or create mp1
	if( prevSpring == NULL )
	{
		if( mRootFixed == true ) mp1 = new MassPoint3D( 0.0, mRootPosition );
		else mp1 = new MassPoint3D( mPointMass, mRootPosition );
	}
	else mp1 = prevSpring->massPoint2();
    
    Vectorf<3> mp2Pos;
    if( prevSpring == NULL ) mp2Pos = mp1->position() + pDirection;
    else
    {
        mp2Pos = mp1->position() + MathTools::rel2absDirection(prevSpring->direction(), pDirection);
    }

	// create mp2
	if( mTipFixed == true )
	{
		mp2 = new MassPoint3D( 0.0, mp2Pos );
		if( springCount > 0 ) mSprings[ springCount - 1 ]->massPoint2()->setMass( mPointMass );
	}
	else mp2 = new MassPoint3D( mPointMass, mp2Pos );
	
	//std::cout << "extend mp1 " << mp1->position() << " mp2 " << mp2->position() << "\n";
	
	DirSpring3D* newSpring = new DirSpring3D( mp1, mp2, pDirection.norm(), pSpringLengthStiffness, pDirection, pSpringAngleStiffness, pSpringDamping );
	mSprings.push_back( newSpring );
	
	SpringSimulation3D::get().addSpring( newSpring );
    
    if(pWidth < 0.0) mWidthProfile.push_back( mWidth );
    else mWidthProfile.push_back( pWidth );
}

void
BodySegment::shorten()
{
    //std::cout << "seg " << mName.toStdString() << " shorten begin\n";
    
    if( mSprings.size() == 0 ) return;
    
    int lastSpringIndex = mSprings.size() - 1;
    DirSpring3D* lastSpring = mSprings[ lastSpringIndex ];
    
    // detach body nodes if they are attached via the removed spring
    const std::vector< BodyNode* >& nextNodes = mBodyNode->nextNodes();
    int nextNodeCount = nextNodes.size();
    for(int nI=nextNodeCount - 1; nI>0; --nI)
    {
        if( nextNodes[nI]->attachmentIndex() == lastSpringIndex + 1 )
        {
            //std::cout << "seg " << mName.toStdString() << " detach " << nextNodes[nI]->bodySegment()->name().toStdString() << "\n";
            
            detach( nextNodes[nI]->bodySegment() );
        }
    }
    
    /*!!
    // remove motor neuron if they relate to the spring being removed
    int motorNeuronCount = mMotorNeurons.size();
    for(int nI=motorNeuronCount-1; nI>= 0; --nI)
    {
        if( mMotorNeurons[nI]->spring() == lastSpring )
        {
            //std::cout << "body segment " << mName.toStdString() << " delete motor neuron " << mMotorNeurons[nI]->name().toStdString() << "\n";
            delete mMotorNeurons[nI];
        }
    }
    
    // remove sensor neuron if they relate to the spring being removed
    int sensorNeuronCount = mSensorNeurons.size();
    for(int nI=sensorNeuronCount-1; nI>= 0; --nI)
    {
        if( mSensorNeurons[nI]->spring() == lastSpring )
        {
            //std::cout << "body segment " << mName.toStdString() << " delete sensor neuron " << mSensorNeurons[nI]->name().toStdString() << "\n";
            delete mSensorNeurons[nI];
        }
    }
    */

    mSprings.erase(mSprings.begin() + lastSpringIndex);
    SpringSimulation3D::get().removeSpring( lastSpring );
    
    delete lastSpring;
    
    //std::cout << "seg " << mName.toStdString() << " shorten end\n";
}

BodySegment*
BodySegment::fracture( int pIndex )
{
	int springCount = mSprings.size();
	if( pIndex == 0 || pIndex >= springCount ) return NULL;
	
	SpringSimulation3D& springSim = SpringSimulation3D::get();
	
	//std::cout << "Branch::fracture( int pIndex ) begin\n";
    
    //	// debug
    //	std::cout << "orig branch\n";
    //	for(int sI=0; sI<mSprings.size(); ++sI) std::cout << "spring " << sI << " m1 " << mSprings[sI]->massPoint1() << " m2 " << mSprings[sI]->massPoint2() << "\n";
    //	// debug done
    
	// create addition masspoint for spring after fracture index
	DirSpring3D* spring1 = mSprings[ pIndex - 1 ];
	DirSpring3D* spring2 = mSprings[ pIndex ];
	MassPoint3D* newMassPoint = new MassPoint3D( *( spring1->massPoint2() ) );
	
	springSim.removeSpring( spring2 );
	
	spring2->setMassPoint1( newMassPoint );
	
	springSim.addSpring( spring2 );
	
	//std::cout << "fracture newMassPoint " << newMassPoint << "\n";
	
	// move all springs after fracture index to new segment
	std::vector< DirSpring3D* > newSegmentSprings( springCount - pIndex );
	for(int sI1=0, sI2=pIndex; sI2 < springCount; ++sI1, ++sI2)
	{
		newSegmentSprings[sI1] = mSprings[sI2];
	}
	mSprings.resize( pIndex );
    
	BodySegment* newBodySegment = new BodySegment( newSegmentSprings );
	newBodySegment->mSpringLength = mSpringLength;
	newBodySegment->mPointMass = mPointMass;
	newBodySegment->mSpringLengthStiffness = mSpringLengthStiffness;
	newBodySegment->mSpringDirStiffness = mSpringDirStiffness;
	newBodySegment->mSpringDamping = mSpringDamping;
	newBodySegment->mTipFixed = mTipFixed;
	newBodySegment->mRootFixed = false;
    
    // split width profile
    int widthCount = mWidthProfile.size();
	std::vector< float > newSegmentWidthProfile( widthCount - pIndex );
	for(int wI1=0, wI2=pIndex; wI2 < widthCount; ++wI1, ++wI2)
	{
		newBodySegment->mWidthProfile[wI1] = mWidthProfile[wI2];
	}
	mWidthProfile.resize( pIndex + 1 );
    
	mTipFixed = false;
	
    //	// debug
    //	std::cout << "changed orig branch\n";
    //	for(int sI=0; sI<mSprings.size(); ++sI) std::cout << "spring " << sI << " m1 " << mSprings[sI]->massPoint1() << " m2 " << mSprings[sI]->massPoint2() << "\n";
    //	std::cout << "new branch\n";
    //	for(int sI=0; sI<newBranch->mSprings.size(); ++sI) std::cout << "spring " << sI << " m1 " << newBranch->mSprings[sI]->massPoint1() << " m2 " << newBranch->mSprings[sI]->massPoint2() << "\n";
    //	// debug done
	
	//std::cout << "Branch::fracture( int pIndex ) end\n";
	
	return newBodySegment;
}

BodySegment*
BodySegment::fracture( const Vectorf<3>& pPosition )
{
	// TODO
	
	return nullptr;
}

BodySegment*
BodySegment::fracture( int pIndex, const std::string& pName )
{
	int springCount = mSprings.size();
	if( pIndex == 0 || pIndex >= springCount ) return NULL;
	
	SpringSimulation3D& springSim = SpringSimulation3D::get();
    
	// create addition masspoint for spring after fracture index
	DirSpring3D* spring1 = mSprings[ pIndex - 1 ];
	DirSpring3D* spring2 = mSprings[ pIndex ];
	MassPoint3D* newMassPoint = new MassPoint3D( *( spring1->massPoint2() ) );
	
	springSim.removeSpring( spring2 );
	
	spring2->setMassPoint1( newMassPoint );
	
	springSim.addSpring( spring2 );
	
	// move all springs after fracture index to new segment
	std::vector< DirSpring3D* > newSegmentSprings( springCount - pIndex );
	for(int sI1=0, sI2=pIndex; sI2 < springCount; ++sI1, ++sI2)
	{
		newSegmentSprings[sI1] = mSprings[sI2];
	}
	mSprings.resize( pIndex );
    
	BodySegment* newBodySegment = new BodySegment( pName, newSegmentSprings );
	newBodySegment->mSpringLength = mSpringLength;
	newBodySegment->mPointMass = mPointMass;
	newBodySegment->mSpringLengthStiffness = mSpringLengthStiffness;
	newBodySegment->mSpringDirStiffness = mSpringDirStiffness;
	newBodySegment->mSpringDamping = mSpringDamping;
	newBodySegment->mTipFixed = mTipFixed;
	newBodySegment->mRootFixed = false;
    
    // split width profile
    int widthCount = mWidthProfile.size();
	std::vector< float > newSegmentWidthProfile( widthCount - pIndex );
	for(int wI1=0, wI2=pIndex; wI2 < widthCount; ++wI1, ++wI2)
	{
		newBodySegment->mWidthProfile[wI1] = mWidthProfile[wI2];
	}
	mWidthProfile.resize( pIndex + 1 );
    
	mTipFixed = false;
	
	return newBodySegment;
}

BodySegment*
BodySegment::fracture( const Vectorf<3>& pPosition, const std::string& pName )
{
	// TODO
	
	return NULL;
}

void
BodySegment::append( BodySegment* pSegment )
{
    mBodyNode->append( pSegment->mBodyNode );
}

void
BodySegment::attach( BodySegment* pSegment )
{
    mBodyNode->attach( pSegment->mBodyNode );
}

void
BodySegment::attach( BodySegment* pSegment, unsigned int pPointIndex )
{
    mBodyNode->attach( pSegment->mBodyNode, pPointIndex );
}

void
BodySegment::detach( BodySegment* pSegment )
{
    mBodyNode->detach( pSegment->mBodyNode );
    
    //std::cout << "detach this " << mName.toStdString() << " pSeg " << pSegment->name().toStdString() << "\n";
    
    pSegment->fixRoot(false);
}

void
BodySegment::detach()
{
    mBodyNode->detach();
}

void
BodySegment::join( BodySegment* pSegment )
{
	int joinedSegmentSpringCount = pSegment->mSprings.size();
	
	if( joinedSegmentSpringCount == 0 ) return;
	
	// share masspoint
	int springCount = mSprings.size();
	if( springCount > 0 )
	{
        SpringSimulation3D::get().removeSpring( pSegment->mSprings[0] );
        
		pSegment->mSprings[0]->setMassPoint1( mSprings[ springCount - 1 ]->massPoint2() );
		if( mTipFixed == true ) mSprings[ springCount - 1 ]->massPoint1()->setMass( mPointMass );
        
        SpringSimulation3D::get().addSpring( pSegment->mSprings[0] );
	}
	
	// append springs from joined branch to this branch
	mSprings.resize( springCount + joinedSegmentSpringCount );
	for(int sI1=springCount, sI2=0; sI2<joinedSegmentSpringCount; ++sI1, ++sI2) mSprings[sI1] = pSegment->mSprings[sI2];
	
	mSpringLength = pSegment->mSpringLength;
	mPointMass = pSegment->mPointMass;
	mSpringLengthStiffness = pSegment->mSpringLengthStiffness;
	mSpringDirStiffness = pSegment->mSpringDirStiffness;
	mSpringDamping = pSegment->mSpringDamping;
	mTipFixed = pSegment->mTipFixed;
    
    // append widths from joined branch to this branch
    int widthCount = mWidthProfile.size();
    int joinedWidthCount = pSegment->mWidthProfile.size();
	mWidthProfile.resize( widthCount + joinedWidthCount );
	for(int wI1=widthCount, wI2=0; wI2<joinedWidthCount; ++wI1, ++wI2) mWidthProfile[wI1] = pSegment->mWidthProfile[wI2];
	
	delete pSegment;
}

const std::vector< MotorNeuron* >&
BodySegment::motorNeurons() const
{
    return mMotorNeurons;
}

const std::vector< SensorNeuron* >&
BodySegment::sensorNeurons() const
{
    return mSensorNeurons;
}

void
BodySegment::addMotorNeuron( MotorNeuron* pMotorNeuron )
{
    if (std::find(mMotorNeurons.begin(), mMotorNeurons.end(), pMotorNeuron) == mMotorNeurons.end())
        mMotorNeurons.push_back(pMotorNeuron);
}

void
BodySegment::addSensorNeuron( SensorNeuron* pSensorNeuron )
{
    if (std::find(mSensorNeurons.begin(), mSensorNeurons.end(), pSensorNeuron) == mSensorNeurons.end())
        mSensorNeurons.push_back(pSensorNeuron);
}

void
BodySegment::removeMotorNeuron( MotorNeuron* pMotorNeuron )
{
    auto it = std::find(mMotorNeurons.begin(), mMotorNeurons.end(), pMotorNeuron);
    if (it != mMotorNeurons.end())
        mMotorNeurons.erase(it);
}

void
BodySegment::removeSensorNeuron( SensorNeuron* pSensorNeuron )
{
    auto it = std::find(mSensorNeurons.begin(), mSensorNeurons.end(), pSensorNeuron);
    if (it != mSensorNeurons.end())
        mSensorNeurons.erase(it);
}


void
BodySegment::update()
{
//	int extensionEventCount = mExtensionEvents.size();
//	
//	//std::cout << "extensionCount " << extensionCount << "\n";
//
//	for( int eI = extensionEventCount - 1; eI >= 0; --eI )
//	{
//		mExtensionEvents[eI]->update();
//		if( mExtensionEvents[eI]->finished() == true )
//		{
//			delete mExtensionEvents[eI];
//			mExtensionEvents.remove( eI );
//		}
//	}
}