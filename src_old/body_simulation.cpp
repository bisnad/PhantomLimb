/** \file body_simulation.cpp
*/

#include "body_simulation.h"
#include "extend_body_segment_event.h"
#include "fracture_body_segment_event.h"
#include "iso_skeleton_track_listener.h"
#include "contour_track_listener.h"
#include "skeleton.h"
#include "hull.h"
#include "iso_com_manager.h"
#include "skeleton_recorder.h"
#include "memory_leak_checker.h"

#pragma mark MotorNeuron Implementation

MotorNeuron::MotorNeuron( const base::String& pName, const base::String& pNeuronName, const base::String& pSegmentName, unsigned int pSpringIndex )
: mName( pName )
, mMinNeuralActivity( 0.0 )
, mMaxNeuralActivity( 1.0 )
, mEffectScale( 1.0 )
{
    //std::cout << "create motor " << mName.toStdString() << " " << this << "\n";
    //MemoryLeakChecker::get().addAddress( (int)this, mName);
    
    BodySimulation& bodySim = BodySimulation::get();
    
    mNeuron = NeuralSimulation::get().neuron( pNeuronName );
    mBodySegment = bodySim.bodySegment( pSegmentName );
    
    if( mBodySegment != NULL )
    {
        //std::cout << "segment " << mBodySegment->name().toStdString() << "\n";
        
        mSpring = mBodySegment->spring( pSpringIndex );
        mBodySegment->addMotorNeuron(this);
    }
    
    bodySim.addMotorNeuron(this);
}

MotorNeuron::MotorNeuron( Neuron* pNeuron, DirSpring3D* pSpring )
: mNeuron( pNeuron )
, mBodySegment( NULL )
, mSpring( pSpring )
, mName( base::String("%1_motor").arg(pNeuron->name() ) )
, mMinNeuralActivity( 0.0 )
, mMaxNeuralActivity( 1.0 )
, mEffectScale( 1.0 )
{
    //std::cout << "create motor " << mName.toStdString() << " " << this << "\n";
    //MemoryLeakChecker::get().addAddress( (int)this, mName);
    
    BodySimulation& bodySim = BodySimulation::get();
    bodySim.addMotorNeuron(this);
}

MotorNeuron::MotorNeuron( const base::String& pName, Neuron* pNeuron, DirSpring3D* pSpring )
: mNeuron( pNeuron )
, mBodySegment( NULL )
, mSpring( pSpring )
, mName( pName )
, mMinNeuralActivity( 0.0 )
, mMaxNeuralActivity( 1.0 )
, mEffectScale( 1.0 )
{
    //std::cout << "create motor " << mName.toStdString() << " " << this << "\n";
    //MemoryLeakChecker::get().addAddress( (int)this, mName);
    
    BodySimulation& bodySim = BodySimulation::get();
    bodySim.addMotorNeuron(this);
}

MotorNeuron::~MotorNeuron()
{
    //std::cout << "delete motor " << mName.toStdString() << " " << this << "\n";
    //MemoryLeakChecker::get().removeAddress( (int)this, mName );
    
    if( mBodySegment != NULL ) mBodySegment->removeMotorNeuron(this);
    BodySimulation::get().removeMotorNeuron(this);
}

const base::String&
MotorNeuron::name() const
{
    return mName;
}

const Neuron*
MotorNeuron::neuron() const
{
    return mNeuron;
}

const BodySegment*
MotorNeuron::segment() const
{
    return mBodySegment;
}

const DirSpring3D*
MotorNeuron::spring() const
{
    return mSpring;
}

float
MotorNeuron::activity() const
{
    float activity = mNeuron->activity();
	float scaledActivity = ( activity - mMinNeuralActivity ) / ( mMaxNeuralActivity - mMinNeuralActivity );
    
    return scaledActivity;
}

float
MotorNeuron::minActivity() const
{
    return mMinNeuralActivity;
}

float
MotorNeuron::maxActivity() const
{
    return mMaxNeuralActivity;
}

float
MotorNeuron::effectScale() const
{
    return mEffectScale;
}

void
MotorNeuron::setMinNeuralActivity( float pMinNeuralActivity )
{
	mMinNeuralActivity = pMinNeuralActivity;
}

void 
MotorNeuron::setMaxNeuralActivity( float pMaxNeuralActivity )
{
	mMaxNeuralActivity = pMaxNeuralActivity;
}

void
MotorNeuron::setEffectScale(float pEffectScale)
{
    mEffectScale = pEffectScale;
}

MotorNeuron::operator base::String() const
{
    base::String returnString("MotorNeuron\n");
    
    returnString.append( base::String("name : %1\n").arg(mName) );
    returnString.append( base::String("neuron : %1\n").arg(mNeuron->name()) );
    returnString.append( base::String("bodySegment : %1\n").arg(mBodySegment->name()) );
    returnString.append( base::String("minNeuralActivity : %1\n").arg(mMinNeuralActivity) );
    returnString.append( base::String("maxNeuralActivity : %1\n").arg(mMaxNeuralActivity) );
    returnString.append( base::String("effectScale : %1\n").arg(mEffectScale) );
    
	return returnString;
}

#pragma mark DirMotor Implementation

DirMotor::DirMotor( const base::String& pName, const base::String& pNeuronName, const base::String& pSegmentName, unsigned int pSpringIndex )
: MotorNeuron( pName, pNeuronName, pSegmentName, pSpringIndex )
, mMinDir( 0.0, 0.0, 0.0 )
, mMaxDir( 0.0, 0.0, 0.0 )
{
    //std::cout << "DirMotor " << pName.toStdString() << " neuron " << pNeuronName.toStdString() << " segment " << pSegmentName.toStdString() << " spring " << pSpringIndex << "\n";
}

DirMotor::DirMotor( Neuron* pNeuron, DirSpring3D* pSpring )
: MotorNeuron( pNeuron, pSpring )
, mMinDir( 0.0, 0.0, 0.0 )
, mMaxDir( 0.0, 0.0, 0.0 )
{}

DirMotor::DirMotor( const base::String& pName, Neuron* pNeuron, DirSpring3D* pSpring )
: MotorNeuron( pName, pNeuron, pSpring )
, mMinDir( 0.0, 0.0, 0.0 )
, mMaxDir( 0.0, 0.0, 0.0 )
{}

DirMotor::~DirMotor()
{}

const vis2::Vector3f&
DirMotor::minDirection() const
{
    return mMinDir;
}

const vis2::Vector3f&
DirMotor::maxDirection() const
{
    return mMaxDir;
}

void
DirMotor::setMinDirection( const vis2::Vector3f& pMinDir )
{
	mMinDir = pMinDir;
}

void
DirMotor::setMaxDirection( const vis2::Vector3f& pMaxDir )
{
	mMaxDir = pMaxDir;
}

void
DirMotor::update()
{
    //std::cout << "motor " << mName.toStdString() << " neuron " << mNeuron << " spring " << mSpring << "\n";
    
    if( mNeuron == NULL || mSpring == NULL) return;
    
    //std::cout << "DirMotor " << mName.toStdString() << " effectScale " << mEffectScale << "\n";
    
    if( mEffectScale <= 0.0 ) return;
    
	float neuralActivity = mNeuron->activity();
    
    //std::cout << "motor " << mName.toStdString() << " update " << " neuron " << mNeuron->name().toStdString() << " act " << neuralActivity << "\n";
    //std::cout << "mMinNeuralActivity " << mMinNeuralActivity << " mMaxNeuralActivity " << mMaxNeuralActivity << "\n";
    
	float scaledNeuralActivity = ( neuralActivity - mMinNeuralActivity ) / ( mMaxNeuralActivity - mMinNeuralActivity );
	if( scaledNeuralActivity < 0.0 ) scaledNeuralActivity = 0.0;
	else if( scaledNeuralActivity > 1.0 ) scaledNeuralActivity = 1.0;
    
    const vis2::Vector3f& oldLocalRestDir = mSpring->restDir();
    vis2::Vector3f newLocalRestDir;

    for(int d=0; d<3; ++d)
    {
        if( mMinDir.m[d] != mMaxDir.m[d] ) newLocalRestDir.m[d] = mMinDir.m[d] + ( mMaxDir.m[d] - mMinDir.m[d] ) * scaledNeuralActivity;
        else newLocalRestDir.m[d] = oldLocalRestDir.m[d];
        
        //newLocalRestDir.m[d] = mMinDir.m[d] + ( mMaxDir.m[d] - mMinDir.m[d] ) * scaledNeuralActivity;
    }
    
    //std::cout << "motor " << mName.toStdString() << " act " << neuralActivity << "\n";

    //std::cout << "act " << scaledNeuralActivity << " dir " << oldLocalRestDir << " min " << mMinDir << " max " << mMaxDir << " newDir " << newLocalRestDir << "\n";
    //mSpring->setRestDir(newLocalRestDir);
    
    
    vis2::Vector3d finalLocalRestDir;
    for(int d=0; d<3; ++d) finalLocalRestDir.m[d] = oldLocalRestDir.m[d] + (newLocalRestDir.m[d] - oldLocalRestDir.m[d]) * mEffectScale;
    
    //std::cout << "effectScale " << mEffectScale << " finaLocalRestDir " << finalLocalRestDir << "\n";
    
    
//    if( mName == "creature0_segment0_dirMotor0" )
//    {
//        std::cout << "motor " << mName.toStdString() << " neuralActivity " << neuralActivity << " effectScale " << mEffectScale << " finaLocalRestDir " << finalLocalRestDir << "\n";
//    }
    
    mSpring->setRestDir(finalLocalRestDir);
}

DirMotor::operator base::String() const
{
    base::String returnString("DirMotor\n");
    
    returnString.append( base::String("name : %1\n").arg(mName) );
    returnString.append( base::String("neuron : %1\n").arg(mNeuron->name()) );
    returnString.append( base::String("bodySegment : %1\n").arg(mBodySegment->name()) );
    returnString.append( base::String("minNeuralActivity : %1\n").arg(mMinNeuralActivity) );
    returnString.append( base::String("maxNeuralActivity : %1\n").arg(mMaxNeuralActivity) );
    returnString.append( base::String("minDir : %1\n").arg(mMinDir) );
    returnString.append( base::String("maxDir : %1\n").arg(mMaxDir) );
    returnString.append( base::String("effectScale : %1\n").arg(mEffectScale) );
    
	return returnString;
}

#pragma mark LengthMotor Implementation

LengthMotor::LengthMotor( const base::String& pName, const base::String& pNeuronName, const base::String& pSegmentName, unsigned int pSpringIndex )
: MotorNeuron( pName, pNeuronName, pSegmentName, pSpringIndex )
, mMinLength( 0.0 )
, mMaxLength( 0.0 )
{}

LengthMotor::LengthMotor( const base::String& pName, Neuron* pNeuron, DirSpring3D* pSpring )
: MotorNeuron( pName, pNeuron, pSpring )
, mMinLength( 0.0 )
, mMaxLength( 0.0 )
{}

LengthMotor::~LengthMotor()
{}

float
LengthMotor::minLength() const
{
    return mMinLength;
}

float
LengthMotor::maxLength() const
{
    return mMaxLength;
}

void
LengthMotor::setMinLength( float pMinLength )
{
    mMinLength = pMinLength;
}

void
LengthMotor::setMaxLength( float pMaxLength )
{
    mMaxLength = pMaxLength;
}

void
LengthMotor::update()
{
    if( mNeuron == NULL || mSpring == NULL) return;
    if( mMinLength == mMaxLength ) return;
    
    //std::cout << "LengthMotor " << mName.toStdString() << " effectScale " << mEffectScale << "\n";
    
    if( mEffectScale <= 0.0 ) return;
    
	float neuralActivity = mNeuron->activity();
    
    //if( mName == "creature0_segment0_lengthMotor0" ) std::cout << "motor " << mName.toStdString() << " update " << " neuron " << mNeuron->name().toStdString() << " act " << neuralActivity << "\n";
    
	float scaledNeuralActivity = ( neuralActivity - mMinNeuralActivity ) / ( mMaxNeuralActivity - mMinNeuralActivity );
	if( scaledNeuralActivity < 0.0 ) scaledNeuralActivity = 0.0;
	else if( scaledNeuralActivity > 1.0 ) scaledNeuralActivity = 1.0;
    
    float oldRestLength = mSpring->restLength();
    float newRestLength = mMinLength + ( mMaxLength - mMinLength ) * scaledNeuralActivity;
    
    //if( mName == "creature0_segment0_lengthMotor0"  ) std::cout << "act " << scaledNeuralActivity << " length " << oldRestLength << " min " << mMinLength << " max " << mMaxLength << " newLength " << newRestLength << "\n";
    
    //std::cout << "motor " << mName.toStdString() << "act " << scaledNeuralActivity << " length " << oldRestLength << " min " << mMinLength << " max " << mMaxLength << " newLength " << newRestLength << "\n";
    
    //mSpring->setRestLength(newRestLength);
    
    float finalRestLength = oldRestLength + ( newRestLength - oldRestLength ) * mEffectScale;
    
    //if( mName == "creature0_segment0_lengthMotor0"  ) std::cout << "motor " << mName.toStdString() << " min " << mMinLength << " max " << mMaxLength << " newLength " << finalRestLength << "\n";
    
    
    mSpring->setRestLength(finalRestLength);
}

LengthMotor::operator base::String() const
{
    base::String returnString("LengthMotor\n");
    
    returnString.append( base::String("name : %1\n").arg(mName) );
    returnString.append( base::String("neuron : %1\n").arg(mNeuron->name()) );
    returnString.append( base::String("bodySegment : %1\n").arg(mBodySegment->name()) );
    returnString.append( base::String("minNeuralActivity : %1\n").arg(mMinNeuralActivity) );
    returnString.append( base::String("maxNeuralActivity : %1\n").arg(mMaxNeuralActivity) );
    returnString.append( base::String("minLength : %1\n").arg(mMinLength) );
    returnString.append( base::String("maxLength : %1\n").arg(mMaxLength) );
    returnString.append( base::String("effectScale : %1\n").arg(mEffectScale) );
    
	return returnString;
}

#pragma mark SensorNeuron Implementation

SensorNeuron::SensorNeuron( const base::String& pName, const base::String& pNeuronName, const base::String& pSegmentName, unsigned int pSpringIndex )
: mName( pName )
, mEffectScale( 1.0 )
{
    //std::cout << "create sensor " << mName.toStdString() << " " << this << "\n";
    //MemoryLeakChecker::get().addAddress( (int)this, mName );
    
    BodySimulation& bodySim = BodySimulation::get();
    
    mNeuron = NeuralSimulation::get().neuron( pNeuronName );
    mBodySegment = bodySim.bodySegment( pSegmentName );
    if( mBodySegment != NULL )
    {
        mSpring = mBodySegment->spring( pSpringIndex );
        mBodySegment->addSensorNeuron(this);
    }
    
    bodySim.addSensorNeuron(this);
}

SensorNeuron::SensorNeuron( Neuron* pNeuron, DirSpring3D* pSpring )
: mNeuron(pNeuron)
, mBodySegment(NULL)
, mSpring(pSpring)
, mName( base::String("%1_sensor").arg(pNeuron->name()) )
, mEffectScale( 1.0 )
{
    //std::cout << "create sensor " << mName.toStdString() << " " << this << "\n";
    //MemoryLeakChecker::get().addAddress( (int)this, mName );
    
    BodySimulation& bodySim = BodySimulation::get();
    bodySim.addSensorNeuron(this);
}

SensorNeuron::SensorNeuron( const base::String& pName, Neuron* pNeuron, DirSpring3D* pSpring )
: mNeuron(pNeuron)
, mBodySegment(NULL)
, mSpring(pSpring)
, mName( pName )
, mEffectScale( 1.0 )
{
    //std::cout << "create sensor " << mName.toStdString() << " " << this << "\n";
    //MemoryLeakChecker::get().addAddress( (int)this, mName );
    
    BodySimulation& bodySim = BodySimulation::get();
    bodySim.addSensorNeuron(this);
}

SensorNeuron::~SensorNeuron()
{
    //std::cout << "delete sensor " << mName.toStdString() << " " << this << "\n";
    //MemoryLeakChecker::get().removeAddress( (int)this, mName );
    
    if( mBodySegment != NULL ) mBodySegment->removeSensorNeuron(this);
    BodySimulation::get().removeSensorNeuron(this);
}

const base::String&
SensorNeuron::name() const
{
    return mName;
}

const Neuron*
SensorNeuron::neuron() const
{
    return mNeuron;
}

const BodySegment*
SensorNeuron::segment() const
{
    return mBodySegment;
}

const DirSpring3D*
SensorNeuron::spring() const
{
    return mSpring;
}

float
SensorNeuron::activity() const
{
    float activity = mNeuron->activity();
    
    return activity;
}

float
SensorNeuron::effectScale() const
{
    return mEffectScale;
}

void
SensorNeuron::setEffectScale( float pEffectScale )
{
    mEffectScale = pEffectScale;
}

SensorNeuron::operator base::String() const
{
    base::String returnString("SensorNeuron\n");
    
    returnString.append( base::String("name : %1\n").arg(mName) );
    returnString.append( base::String("neuron : %1\n").arg(mNeuron->name()) );
    returnString.append( base::String("bodySegment : %1\n").arg(mBodySegment->name()) );
    returnString.append( base::String("effectScale : %1\n").arg(mEffectScale) );
    
	return returnString;
}

#pragma mark DirSensor Implementation

DirSensor::DirSensor( const base::String& pName, const base::String& pNeuronName, const base::String& pSegmentName, unsigned int pSpringIndex )
: SensorNeuron(pName, pNeuronName, pSegmentName, pSpringIndex)
, mMinDir(0.0, 0.0, 0.0)
, mMaxDir(0.0, 0.0, 0.0)
{}

DirSensor::DirSensor( Neuron* pNeuron, DirSpring3D* pSpring )
: SensorNeuron(pNeuron, pSpring)
, mMinDir(0.0, 0.0, 0.0)
, mMaxDir(0.0, 0.0, 0.0)
{}

DirSensor::DirSensor( const base::String& pName, Neuron* pNeuron, DirSpring3D* pSpring )
: SensorNeuron(pName, pNeuron, pSpring)
, mMinDir(0.0, 0.0, 0.0)
, mMaxDir(0.0, 0.0, 0.0)
{}

DirSensor::~DirSensor()
{}

const vis2::Vector3f&
DirSensor::minDirection() const
{
    return mMinDir;
}

const vis2::Vector3f&
DirSensor::maxDirection() const
{
    return mMaxDir;
}

void
DirSensor::setMinDirection( const vis2::Vector3f& pMinDir )
{
	mMinDir = pMinDir;
}

void
DirSensor::setMaxDirection( const vis2::Vector3f& pMaxDir )
{
	mMaxDir = pMaxDir;
}

void
DirSensor::update()
{
    if( mNeuron == NULL || mSpring == NULL ) return;
    
    //std::cout << "AngleSensor::update()\n";
    
    float minActivity = mNeuron->minActivity();
    float maxActivity = mNeuron->maxActivity();
    
    const vis2::Vector3f& relSpringDir = SensorNeuron::mSpring->localDir();
    const vis2::Vector3f& relSpringRestDir = SensorNeuron::mSpring->restDir();
    
    vis2::Vector3f dirDiff = relSpringRestDir - relSpringDir;
    float activity = 0.0;
    float tmpAct;
    
    
//    // debug
//    for(int d=0; d<3; ++d)
//    {
//        if( mMinDir[d] > dirDiff[d] ) mMinDir[d] = dirDiff[d];
//        if( mMaxDir[d] < dirDiff[d] ) mMaxDir[d] = dirDiff[d];
//    }
//    
//    std::cout << "dirsensor " << mName.toStdString() << " minDir " << mMinDir << " maxDir " << mMaxDir << "\n";
//    
//    
//    return;
//    
//    // debug done
    
    for(int d=0; d<3; ++d)
    {
        if( mMinDir.m[d] != mMaxDir.m[d] )
        {
            tmpAct = (dirDiff.m[d] - mMinDir.m[d]) / ( mMaxDir.m[d] - mMinDir.m[d] );
            if(tmpAct < 0.0) tmpAct = 0.0;
            else if(tmpAct > 1.0) tmpAct = 1.0;
            
            activity += tmpAct;
        }
    }
    
    if( activity < 0.0 ) activity = 0.0;
    else if( activity > 1.0 ) activity = 1.0;
    
    //if( mName == "Skeleton0_LeftElbowHandAngleSensor" ) std::cout << "dirDiff " << dirDiff << " relSpringDir " << relSpringDir << " relSpringRestDir " << relSpringRestDir << " minDir " << mMinDir << " maxDir " << mMaxDir << " activity " << activity << "\n";
    
    activity = minActivity + ( maxActivity - minActivity ) * activity;
    
//    mNeuron->setActivity( activity );
//    mNeuron->update();
    
    float oldNeuronActivity = mNeuron->activity();
    float finalActivity = oldNeuronActivity + ( activity - oldNeuronActivity ) * mEffectScale;
    mNeuron->setActivity( finalActivity );
    mNeuron->update();
    
}

DirSensor::operator base::String() const
{
    base::String returnString("DirSensor\n");
    
    returnString.append( base::String("name : %1\n").arg(mName) );
    returnString.append( base::String("neuron : %1\n").arg(mNeuron->name()) );
    if( mBodySegment != NULL ) returnString.append( base::String("bodySegment : %1\n").arg(mBodySegment->name()) );
    returnString.append( base::String("minDir : %1\n").arg(mMinDir) );
    returnString.append( base::String("maxDir : %1\n").arg(mMaxDir) );
    returnString.append( base::String("effectScale : %1\n").arg(mEffectScale) );
    
	return returnString;
}

#pragma mark LengthSensor Implementation

LengthSensor::LengthSensor( const base::String& pName, const base::String& pNeuronName, const base::String& pSegmentName, unsigned int pSpringIndex )
: SensorNeuron(pName, pNeuronName, pSegmentName, pSpringIndex)
, mMinLength(0.0)
, mMaxLength(0.0)
{}

LengthSensor::LengthSensor( const base::String& pName, Neuron* pNeuron, DirSpring3D* pSpring )
: SensorNeuron(pName, pNeuron, pSpring)
, mMinLength(0.0)
, mMaxLength(0.0)
{}

LengthSensor::~LengthSensor()
{}
    
float
LengthSensor::minLength() const
{
    return mMinLength;
}

float
LengthSensor::maxLength() const
{
    return mMaxLength;
}

void
LengthSensor::setMinLength( float pMinLength )
{
    mMinLength = pMinLength;
}

void
LengthSensor::setMaxLength( float pMaxLength )
{
    mMaxLength = pMaxLength;
}
	
void
LengthSensor::update()
{
    if( mNeuron == NULL || mSpring == NULL ) return;
    if( mMinLength == mMaxLength ) return;
    
    //std::cout << "LengthSensor::update()\n";
    
    float minActivity = mNeuron->minActivity();
    float maxActivity = mNeuron->maxActivity();
    
    float springLength = mSpring->length();
    float springRestLength = mSpring->restLength();
    float lengthDiff = springRestLength - springLength;
    
    float activity = (lengthDiff - mMinLength) / ( mMaxLength - mMinLength );
    if(activity < 0.0) activity = 0.0;
    else if(activity > 1.0) activity = 1.0;
    
    activity = minActivity + ( maxActivity - minActivity ) * activity;
    
//    mNeuron->setActivity( activity );
//    mNeuron->update();
    
    float oldNeuronActivity = mNeuron->activity();
    float finalActivity = oldNeuronActivity + ( activity - oldNeuronActivity ) * mEffectScale;
    mNeuron->setActivity( finalActivity );
    mNeuron->update();
}

LengthSensor::operator base::String() const
{
    base::String returnString("LengthSensor\n");
    
    returnString.append( base::String("name : %1\n").arg(mName) );
    returnString.append( base::String("neuron : %1\n").arg(mNeuron->name()) );
    returnString.append( base::String("bodySegment : %1\n").arg(mBodySegment->name()) );
    returnString.append( base::String("minLength : %1\n").arg(mMinLength) );
    returnString.append( base::String("maxLength : %1\n").arg(mMaxLength) );
    returnString.append( base::String("effectScale : %1\n").arg(mEffectScale) );
    
	return returnString;
}

#pragma mark PointAttraction Implementation

PointAttraction::PointAttraction( const base::String& pName, const base::String& pSegmentName, unsigned int pMassPointIndex, const vis2::Vector3f& pAttractionPosition, float pAttractionForce )
: mName( pName )
, mSegmentName( pSegmentName )
, mMassPointIndex( pMassPointIndex )
, mAttractionPosition( pAttractionPosition )
, mAttractionForce( pAttractionForce )
, mBodySegment(NULL)
{
    BodySimulation& bodySim = BodySimulation::get();
    
    mBodySegment = bodySim.bodySegment( mSegmentName );
    if( mBodySegment == NULL ) return;
    
    const QVector<DirSpring3D*>& segmentSprings = mBodySegment->springs();
    int springCount = segmentSprings.size();
    
    if(springCount == 0 ) return;
    if( mMassPointIndex > springCount ) mMassPointIndex = springCount;
}

PointAttraction::~PointAttraction()
{
    BodySimulation& bodySim = BodySimulation::get();
    bodySim.removePointAttraction(this);
}

const base::String&
PointAttraction::name() const
{
    return mName;
}

const base::String&
PointAttraction::segmentName() const
{
    return mSegmentName;
}

int
PointAttraction::massPointIndex() const
{
    return mMassPointIndex;
}

const vis2::Vector3f&
PointAttraction::attractionPosition() const
{
    return mAttractionPosition;
}

float
PointAttraction::attractionForce() const
{
    return mAttractionForce;
}

void
PointAttraction::setMassPointIndex( int pMassPointIndex )
{
    const QVector<DirSpring3D*>& segmentSprings = mBodySegment->springs();
    int springCount = segmentSprings.size();
    
    if(springCount == 0 ) return;
    if( mMassPointIndex > springCount ) mMassPointIndex = springCount;
}

void
PointAttraction::setAttractionPosition( const vis2::Vector3f& pAttractionPosition )
{
    mAttractionPosition = pAttractionPosition;
}

void
PointAttraction::setAttractionForce( float pAttractionForce )
{
    mAttractionForce = pAttractionForce;
}

void
PointAttraction::update()
{
    std::cout << "PointAttraction udpate\n";
    
    const QVector<DirSpring3D*>& segmentSprings = mBodySegment->springs();
    int springCount = segmentSprings.size();
    
    if(springCount == 0 ) return;
    if( mMassPointIndex > springCount ) return;
    
    MassPoint3D* massPoint;
    
    if( mMassPointIndex == 0 ) massPoint = segmentSprings[0]->massPoint1();
    else massPoint = segmentSprings[mMassPointIndex-1]->massPoint2();
    
    mForceVector = mAttractionPosition - massPoint->position();
    mForceVector.setLength(mAttractionForce);
    
    massPoint->addForce(mForceVector);
}

#pragma mark SkeletonAttachent Implementation

SkeletonAttachment::SkeletonAttachment( const base::String& pName, const base::String& pSegmentName, unsigned int pMassPointIndex, unsigned int pSkeletonIndex, const base::String& pSkelJointName )
: mName(pName)
, mSegmentName(pSegmentName)
, mMassPointIndex( pMassPointIndex )
, mSpringIndex( -1 )
, mSkeletonIndex(pSkeletonIndex)
, mSkelJoint1Name(pSkelJointName)
, mSkelJoint2Name("")
, mAttachOffset(0.0)
, mAttachmentStiffness(1.0)
, mAttachmentStiffnessIncr(0.0001)
, mAttachmentMaxStiffness(1.0)
, mAttachmentMinDist(0.002)
, mBodySegment(NULL)
, mSegmentMassPoint(NULL)
, mSegmentSpring(NULL)
, mSkeleton(NULL)
, mSkelPoint1(NULL)
, mSkelPoint2(NULL)
, mAttachmentValid(false)
, mFullyAttached(false)
, mMirrored(false)
{
    std::cout << "skeleton attachment name: " << pName.toStdString() << " segment: " << pSegmentName.toStdString() << " mass point " << mMassPointIndex << " skeleton " << mSkeletonIndex << " joint: " << mSkelJoint1Name.toStdString() << "\n";
    
    BodySimulation& bodySim = BodySimulation::get();
    
    //const QVector< BodySegment* >& bodySegments = bodySim.bodySegments();
    //for(int i=0; i<bodySegments.size(); ++i) std::cout << bodySegments[i]->name().toStdString() << "\n";
    
    mBodySegment = bodySim.bodySegment( mSegmentName );
    if( mBodySegment == NULL ) return;
    
    mSegmentMassPoint = mBodySegment->massPoint( mMassPointIndex );
    if( mSegmentMassPoint == NULL ) return;
    
    mSkeleton = bodySim.skeleton( mSkeletonIndex );
    if( mSkeleton == NULL ) return;
    
    mSkelPoint1 = mSkeleton->getJointPoint(mSkelJoint1Name);
    if( mSkelPoint1 == NULL ) return;
    
    mAttachmentValid = true;
    
    mOrigMass1 = mSegmentMassPoint->mass();
    
    bodySim.addSkeletonAttachment(this);
    
    std::cout << "create attachment\n";
}

SkeletonAttachment::SkeletonAttachment( const base::String& pName, const base::String& pSegmentName, unsigned int pSpringIndex, unsigned int pSkeletonIndex, const base::String& pSkelJoint1Name, const base::String& pSkelJoint2Name, float pAttachOffset, bool pMirrored )
: mName(pName)
, mSegmentName(pSegmentName)
, mMassPointIndex( -1 )
, mSpringIndex( pSpringIndex )
, mSkeletonIndex(pSkeletonIndex)
, mSkelJoint1Name(pSkelJoint1Name)
, mSkelJoint2Name(pSkelJoint2Name)
, mAttachOffset(pAttachOffset)
, mAttachmentStiffness(1.0)
, mAttachmentStiffnessIncr(0.0001)
, mAttachmentMaxStiffness(1.0)
, mAttachmentMinDist(0.002)
, mBodySegment(NULL)
, mSegmentMassPoint(NULL)
, mSegmentSpring(NULL)
, mSkeleton(NULL)
, mSkelPoint1(NULL)
, mSkelPoint2(NULL)
, mAttachmentValid(false)
, mFullyAttached(false)
, mMirrored(pMirrored)
{
    std::cout << "skeleton extension name: " << pName.toStdString() << " segment: " << pSegmentName.toStdString() << " spring " << mSpringIndex << " skeleton " << mSkeletonIndex << " joints 1: " << mSkelJoint1Name.toStdString() << " 2: " << mSkelJoint2Name.toStdString() << "\n";
    
    BodySimulation& bodySim = BodySimulation::get();
    
//    const QVector< BodySegment* >& bodySegments = bodySim.bodySegments();
//    for(int i=0; i<bodySegments.size(); ++i) std::cout << bodySegments[i]->name().toStdString() << "\n";
    
    mBodySegment = bodySim.bodySegment( mSegmentName );
    if( mBodySegment == NULL ) return;
    
    mSegmentSpring = mBodySegment->spring( mSpringIndex );
    if( mSegmentSpring == NULL ) return;
        
    mSkeleton = bodySim.skeleton( mSkeletonIndex );
    if( mSkeleton == NULL ) return;
    
    mSkelPoint1 = mSkeleton->getJointPoint(mSkelJoint1Name);
    if( mSkelPoint1 == NULL ) return;
    
    mSkelPoint2 = mSkeleton->getJointPoint(mSkelJoint2Name);
    if( mSkelPoint2 == NULL ) return;
    
    mAttachmentValid = true;
    
    mOrigMass1 = mSegmentSpring->massPoint1()->mass();
    mOrigMass2 = mSegmentSpring->massPoint2()->mass();
    
    bodySim.addSkeletonAttachment(this);
    
    std::cout << "create attachment\n";
}

SkeletonAttachment::~SkeletonAttachment()
{
    BodySimulation& bodySim = BodySimulation::get();
    bodySim.removeSkeletonAttachment(this);
    
    if( mSegmentMassPoint != NULL )
    {
        mSegmentMassPoint->setMass(mOrigMass1);
    }
    else if( mSegmentSpring != NULL )
    {
        mSegmentSpring->massPoint1()->setMass(mOrigMass1);
        mSegmentSpring->massPoint2()->setMass(mOrigMass2);
    }
}

const base::String&
SkeletonAttachment::name() const
{
    return mName;
}

const base::String&
SkeletonAttachment::segmentName() const
{
    return mSegmentName;
}

int
SkeletonAttachment::massPointIndex() const
{
    return mMassPointIndex;
}

int
SkeletonAttachment::springIndex() const
{
    return mSpringIndex;
}

int
SkeletonAttachment::skeletonIndex() const
{
    return mSkeletonIndex;
}

const base::String&
SkeletonAttachment::skelJoint1Name() const
{
    return mSkelJoint1Name;
}

const base::String&
SkeletonAttachment::skelJoint2Name() const
{
    return mSkelJoint2Name;
}

bool
SkeletonAttachment::valid() const
{
    return mAttachmentValid;
}

float
SkeletonAttachment::attachmentOffset() const
{
    return mAttachOffset;
}

float
SkeletonAttachment::attachmentStiffness() const
{
    return mAttachmentStiffness;
}

float
SkeletonAttachment::attachmentMaxStiffness() const
{
    return mAttachmentMaxStiffness;
}

bool
SkeletonAttachment::mirrored() const
{
    return mMirrored;
}

bool
SkeletonAttachment::fullyAttached() const
{
    return mFullyAttached;
}

void
SkeletonAttachment::setAttachmentOffset(float pAttachmentOffset)
{
    mAttachOffset = pAttachmentOffset;
}

void
SkeletonAttachment::setAttachmentStiffness(float pAttachmentStiffness)
{
    if( pAttachmentStiffness > mAttachmentMaxStiffness ) pAttachmentStiffness = mAttachmentMaxStiffness;
    
    mAttachmentStiffness = pAttachmentStiffness;
}

void
SkeletonAttachment::update()
{
    //std::cout << "SkeletonAttachment::update() begin\n";
    
    //std::cout << "name " << mName.toStdString() << "\n";
    
    BodySimulation& bodySim = BodySimulation::get();
    mSkeleton = bodySim.skeleton( mSkeletonIndex );
    
    if( mSkeleton == NULL ) return;
    if( mSegmentSpring == NULL && mSegmentMassPoint == NULL ) return;
    
    //std::cout << "SkelAttach active " << mSkeleton->mActive << "\n";
    
    if( mSegmentMassPoint != NULL )
    {
        //std::cout << "masspoint version\n";
        
        if( mSkeleton->mActive == true  )
        {
            mSegmentMassPoint->setMass(0.0);
            
            mAttachStartPos = mSkelPoint1->position();
            
            const vis2::Vector3f& mpPos = mSegmentMassPoint->position();
            vis2::Vector3f attachmentDir = mAttachStartPos - mpPos;
            float attachmentLength = attachmentDir.length();
            
            vis2::Vector3f mpAttachPos;
            
            if( attachmentLength < mAttachmentMinDist )
            {
                mpAttachPos = mAttachStartPos;
            }
            else
            {
                mpAttachPos = mpPos * (1.0 - mAttachmentStiffness) + mAttachStartPos * mAttachmentStiffness;
            }
            
            mSegmentMassPoint->setPosition( mpAttachPos );
                        
            if( attachmentLength < mAttachmentMinDist ) mFullyAttached = true;
            else mFullyAttached = false;
        }
        else
        {
            if( mSegmentSpring != NULL )
            {
                mSegmentMassPoint->setMass(mOrigMass1);
            }
        }

    }
    else if( mSegmentSpring != NULL )
    {
        //std::cout << "spring version\n";
        
        MassPoint3D* springMass1;
        MassPoint3D* springMass2;
        
        if(mMirrored == true )
        {
            springMass2 = mSegmentSpring->massPoint1();
            springMass1 = mSegmentSpring->massPoint2();
        }
        else
        {
            springMass1 = mSegmentSpring->massPoint1();
            springMass2 = mSegmentSpring->massPoint2();
        }
        
        if( mSkeleton->mActive == true  )
        {
            springMass1->setMass(0.0);
            springMass2->setMass(1.0);
            
            const vis2::Vector3f& skelPos1 = mSkelPoint1->position();
            const vis2::Vector3f& skelPos2 = mSkelPoint2->position();
            
            vis2::Vector3f skelDir = skelPos2 - skelPos1;
            skelDir.normalise();
            
            float springRestLength = mSegmentSpring->restLength();
            
            mAttachStartPos = skelPos2 + skelDir * mAttachOffset;
            mAttachEndPos = mAttachStartPos + skelDir * springRestLength;
            
            const vis2::Vector3f& mp1Pos = springMass1->position();
            vis2::Vector3f attachment1Dir = mAttachStartPos - mp1Pos;
            float attachment1Length = attachment1Dir.length();
            vis2::Vector3f mp1AttachPos;
            
            if( attachment1Length < mAttachmentMinDist )
            {
                mp1AttachPos = mAttachStartPos;
            }
            else
            {
                mp1AttachPos = mp1Pos * (1.0 - mAttachmentStiffness) + mAttachStartPos * mAttachmentStiffness;
            }
            
            //std::cout << "mp1AttachPos " << mp1AttachPos << " mAttachStartPos " << mAttachStartPos << "\n";
            
            springMass1->setPosition( mp1AttachPos );
            
            const vis2::Vector3f& mp2Pos = springMass2->position();
            vis2::Vector3f attachment2Dir = mAttachEndPos - mp2Pos;
            float attachment2Length = attachment2Dir.length();
            vis2::Vector3f mp2AttachPos;
            
            if( attachment2Length < mAttachmentMinDist )
            {
                mp2AttachPos = mAttachEndPos;
            }
            else
            {
                mp2AttachPos = mp2Pos * (1.0 - mAttachmentStiffness) + mAttachEndPos * mAttachmentStiffness;
            }
            
            springMass2->setPosition( mp2AttachPos );
            
            if( attachment1Length < mAttachmentMinDist && attachment2Length < mAttachmentMinDist ) mFullyAttached = true;
            else mFullyAttached = false;
        }
        else
        {
            if( mSegmentSpring != NULL )
            {
                springMass1->setMass(mOrigMass1);
                springMass2->setMass(mOrigMass2);
            }
        }

    }

    //    std::cout << "SkeletonAttachment::update() end\n";
}

#pragma mark BodySimulation Implementation

base::String BodySimulation::sFilename = base::String("BodySimulation.json");

BodySimulation::BodySimulation()
: mSpringSimStepSize( 0.05 )
, mSpringSimStepCount( 50 )
, mEventManager(-1.0)
{
    //SkeletonRecorder::get().startRecording( 10 );
}

BodySimulation::~BodySimulation()
{
    int nodeCount = mBodyNodes.size();
	for(int nI=0; nI<nodeCount; ++nI) delete mBodyNodes[nI];
	mBodyNodes.clear();
    
	int segmentCount = mBodySegments.size();
	for(int sI=0; sI<segmentCount; ++sI) delete mBodySegments[sI];
	mBodySegments.clear();
    
    mBoundarySegmentMap.clear();
    mSegmentBoundaryMap.clear();
    mNameBoundaryMap.clear();
    mBoundaries.clear();
}

event::EventManager&
BodySimulation::event()
{
    return mEventManager;
}

float
BodySimulation::springStepSize() const
{
    return mSpringSimStepSize;
}

int
BodySimulation::springStepCount() const
{
    return mSpringSimStepCount;
}

void
BodySimulation::setSpringSimStepSize(float pSpringSimStepSize)
{
    mSpringSimStepSize = pSpringSimStepSize;
}

void
BodySimulation::setSpringSimStepCount(unsigned int pSpringSimStepCount)
{
    mSpringSimStepCount = pSpringSimStepCount;
}

BodySegment*
BodySimulation::bodySegment( unsigned int pSegmentIndex )
{
    if( pSegmentIndex >= mBodySegments.size() ) return NULL;
    return mBodySegments[pSegmentIndex];
}

BodySegment*
BodySimulation::bodySegment( const base::String& pName )
{
    if( mNameBodySegmentMap.contains(pName) ) return mNameBodySegmentMap.value(pName);
    return NULL;
}

QVector< BodySegment* >
BodySimulation::bodySegments( const base::String& pNamePattern )
{
    //std::cout << "BodySimulation::bodySegments\n";
    
    QRegExp regExp(pNamePattern);
    
    QVector< BodySegment* > _segments;
    
    int segmentCount = mBodySegments.size();
    
    for(int sI=0; sI<segmentCount; ++sI)
    {
        if( mBodySegments[sI]->name().contains( regExp ) == true ) _segments.append( mBodySegments[sI] );
        
        //std::cout << "seg " << mBodySegments[sI]->name().toStdString() << " pattr " << pNamePattern.toStdString() << " match " << bool( mBodySegments[sI]->name().contains( regExp ) ) << "\n";
    }
    
    return _segments;
}

int
BodySimulation::bodySegmentIndex( const base::String& pName ) const
{
    if( mNameBodySegmentMap.contains(pName) == false ) return -1;
    BodySegment* seg = mNameBodySegmentMap.value(pName);
    if( mBodySegments.contains(seg) == false ) return -1;
    return mBodySegments.indexOf(seg);
}

QVector< BodySegment* >&
BodySimulation::bodySegments()
{
	return mBodySegments;
}

const QVector< BodySegment* >&
BodySimulation::bodySegments() const
{
	return mBodySegments;
}

BodyNode*
BodySimulation::bodyNode( unsigned int pNodeIndex )
{
    if( pNodeIndex >= mBodyNodes.size() ) return NULL;
    return mBodyNodes[pNodeIndex];
}

QVector< BodyNode* >&
BodySimulation::bodyNodes()
{
	return mBodyNodes;
}

const QVector< BodyNode* >&
BodySimulation::bodyNodes() const
{
	return mBodyNodes;
}

void
BodySimulation::addBodySegment( BodySegment* pSegment )
{
    //std::cout << "add body segment " << pSegment->name().toStdString() << "\n";
    
    if( mBodySegments.indexOf(pSegment) < 0 ) mBodySegments.append( pSegment );
    if( mNameBodySegmentMap.contains(pSegment->name() ) == false ) mNameBodySegmentMap.insert( pSegment->name(), pSegment );
    
    // update creature segment map
    const base::String& segmentName = pSegment->name();
    if(segmentName.indexOf("creature") != 0) return;
    int creatureNameLength =  segmentName.indexOf('_');
    if(creatureNameLength < 0) return;
    base::String creatureName = segmentName;
    creatureName.truncate(creatureNameLength);
    
    if( mCreatureSegmentMap.contains(creatureName) == false ) mCreatureSegmentMap[creatureName].append(pSegment);
    else
    {
        QVector<BodySegment*>& creatureSegments = mCreatureSegmentMap[creatureName];
        if( creatureSegments.contains(pSegment) == false ) creatureSegments.append(pSegment);
    }
}

void BodySimulation::removeBodySegment( BodySegment* pSegment )
{
    //std::cout << "remove body segment " << pSegment->name().toStdString() << "\n";
    const base::String& segmentName = pSegment->name();
    
    if( mBodySegments.indexOf(pSegment) >= 0 ) mBodySegments.remove( mBodySegments.indexOf(pSegment) );
    if( mNameBodySegmentMap.contains(pSegment->name()) ) mNameBodySegmentMap.remove(pSegment->name() );
    
    
    // remove points attractions that belong to this body segment
    int pointAttractionCount = mPointAttractions.size();
    PointAttraction* pointAttract;
    for(int paI=pointAttractionCount-1; paI>=0; --paI)
    {
        pointAttract = mPointAttractions[paI];
        if( pointAttract->segmentName() == segmentName )
        {
            removePointAttraction(pointAttract);
        }
    }
    
    // remove skeleton attachments that belong to this body segment
    int skeletonAttachmentCount = mSkeletonAttachments.size();
    SkeletonAttachment* skelAttach;
    for(int saI=skeletonAttachmentCount-1; saI>=0; --saI)
    {
        skelAttach = mSkeletonAttachments[saI];
        if( skelAttach->segmentName() == segmentName )
        {
            removeSkeletonAttachment(skelAttach);
        }
    }
    
    // remove body segments from boundaries
    if( mSegmentBoundaryMap.contains(pSegment) == true )
    {
        mSegmentBoundaryMap.remove(pSegment);
        
        QList< Boundary* > bnds = mBoundarySegmentMap.keys();
        for(int bI=bnds.size() - 1; bI >= 0; --bI)
        {
            Boundary* bnd = bnds[bI];
            
            if( mBoundarySegmentMap.contains(bnd, pSegment) ) mBoundarySegmentMap.remove(bnd, pSegment);
        }
    }
    
    // update creature segment map
    if(segmentName.indexOf("creature") != 0) return;
    int creatureNameLength =  segmentName.indexOf('_');
    if(creatureNameLength < 0) return;
    base::String creatureName = segmentName;
    creatureName.truncate(creatureNameLength);
    
    if( mCreatureSegmentMap.contains(creatureName) == false ) return;
    else
    {
        QVector<BodySegment*>& creatureSegments = mCreatureSegmentMap[creatureName];
        if( creatureSegments.contains(pSegment) == true )
        {
            creatureSegments.remove( creatureSegments.indexOf(pSegment) );
            
            if(creatureSegments.size() == 0) mCreatureSegmentMap.remove(creatureName);
        }
    }
}

void BodySimulation::addBodyNode( BodyNode* pNode )
{
    if( mBodyNodes.indexOf( pNode ) < 0 ) mBodyNodes.append( pNode );
}

void BodySimulation::removeBodyNode( BodyNode* pNode )
{
    //std::cout << "remove body node " << pNode << "\n";
    
    if( mBodyNodes.indexOf(pNode) >= 0 ) mBodyNodes.remove( mBodyNodes.indexOf(pNode) );
}

Boundary*
BodySimulation::boundary( const base::String& pBoundaryName )
{
    if( mNameBoundaryMap.contains(pBoundaryName) ) return mNameBoundaryMap[ pBoundaryName ];
    return NULL;
}

const Boundary*
BodySimulation::boundary( const base::String& pBoundaryName ) const
{
    if( mNameBoundaryMap.contains(pBoundaryName) ) return mNameBoundaryMap[ pBoundaryName ];
    return NULL;
}

QVector< Boundary* >
BodySimulation::boundaries( const base::String& pNamePattern )
{
    //std::cout << "BodySimulation::boundaries\n";
    
    QRegExp regExp(pNamePattern);
    
    QVector< Boundary* > _boundaries;
    
    int boundaryCount = mBoundaries.size();
    
    for(int bI=0; bI<boundaryCount; ++bI)
    {
        if( mBoundaries[bI]->name().contains( regExp ) == true ) _boundaries.append( mBoundaries[bI] );
        
        //std::cout << "boundary " << mBoundaries[bI]->name().toStdString() << " pattr " << pNamePattern.toStdString() << " match " << bool( mBoundaries[bI]->name().contains( regExp ) ) << "\n";
    }
    
    return _boundaries;
}

QVector< Boundary* >
BodySimulation::segmentBoundaries( const base::String& pBodySegmentName )
{
    QVector< Boundary* > boundaryVec;
    BodySegment* bodySeg = bodySegment(pBodySegmentName);
    
    if( bodySeg == NULL ) return boundaryVec;
    
    QList< Boundary* > boundaryList = mSegmentBoundaryMap.values( bodySeg );
    int boundaryCount = boundaryList.size();
    
    for(int bI=0; bI<boundaryCount; ++bI) boundaryVec.append( boundaryList[bI] );
    
    return boundaryVec;
}

const QVector< Boundary* >&
BodySimulation::boundaries() const
{
    return mBoundaries;
}

void
BodySimulation::addBoundary( const Boundary& pBoundary )
{
    if( mNameBoundaryMap.contains( pBoundary.name() ) )
    {
        changeBoundary( pBoundary, pBoundary.name() );
//        
//        
//        Boundary* bnd = mNameBoundaryMap[ pBoundary.name() ];
//        (*bnd) = pBoundary;
    }
    else
    {
        Boundary* bnd = new Boundary( pBoundary );
        
        mBoundaries.append( bnd );
        mNameBoundaryMap.insert(bnd->name(), bnd);
    }
}

void
BodySimulation::changeBoundary( const Boundary& pBoundary, const base::String& pBoundaryName )
{
    if( mNameBoundaryMap.contains( pBoundary.name() ) == false ) return;
    
    Boundary* bnd = mNameBoundaryMap[ pBoundary.name() ];
    (*bnd) = pBoundary;
    bnd->setName(pBoundaryName);
    
    // update ComManager
    ComManager::get().updateBoundaryShape(pBoundaryName);
}

void
BodySimulation::removeBoundary( const base::String& pBoundaryName )
{
    if( mNameBoundaryMap.contains( pBoundaryName ) == false ) return;
    
    Boundary* bnd = mNameBoundaryMap[ pBoundaryName ];
    
    // remove boundary assignments if there are any
    if( mBoundarySegmentMap.contains(bnd) == true )
    {
        QList< BodySegment* > segments = mBoundarySegmentMap.values( bnd );
        int segmentCount = segments.size();
        
        for(int sI=0; sI<segmentCount; ++sI)
        {
            BodySegment* segment = segments[sI];
            mSegmentBoundaryMap.remove(segment, bnd);
        }
        
        mBoundarySegmentMap.remove(bnd);
    }
    
    mNameBoundaryMap.remove(pBoundaryName);
    mBoundaries.remove( mBoundaries.indexOf( bnd ) );

    // update ComManager
    ComManager::get().removeBoundaryAssignments(pBoundaryName);
    
    delete bnd;
}

void
BodySimulation::addBoundaryAssignment( const base::String& pBoundaryName )
{
    if( mNameBoundaryMap.contains( pBoundaryName ) == false ) return;
    
    Boundary* bnd = mNameBoundaryMap[ pBoundaryName ];
    
    int segmentCount = mBodySegments.size();
    for(int sI=0; sI<segmentCount; ++sI)
    {
        BodySegment* segment = mBodySegments[sI];
        
        QList< Boundary* > currentBoundaryList = mSegmentBoundaryMap.values(segment);
        
        if( currentBoundaryList.contains(bnd) ) continue;
        
        //std::cout << "add boundary assignment boundary " << pBoundaryName.toStdString() << " segment " << segment->name().toStdString() << "\n";

        mSegmentBoundaryMap.insert( segment, bnd );
        mBoundarySegmentMap.insert( bnd, segment );
        
        // update ComManager
        ComManager::get().addBoundaryAssignment( segment->name(), pBoundaryName);
    }
}

void
BodySimulation::addBoundaryAssignment( const base::String& pSegName, const base::String& pBoundaryName )
{
    if( mNameBoundaryMap.contains( pBoundaryName ) == false ) return;
    
    Boundary* bnd = mNameBoundaryMap[ pBoundaryName ];
    
    BodySegment* segment = bodySegment(pSegName);
    
    if( segment == NULL ) return;
    
    QList< Boundary* > currentBoundaryList = mSegmentBoundaryMap.values(segment);
    
    if( currentBoundaryList.contains(bnd) ) return;
    
    std::cout << "add boundary assignment boundary " << pBoundaryName.toStdString() << " segment " << segment->name().toStdString() << "\n";
    
    mSegmentBoundaryMap.insert( segment, bnd );
    mBoundarySegmentMap.insert( bnd, segment );
    
    // update ComManager
    ComManager::get().addBoundaryAssignment( pSegName, pBoundaryName);
}

void
BodySimulation::removeBoundaryAssignment( const base::String& pBoundaryName )
{
    if( mNameBoundaryMap.contains( pBoundaryName ) == false ) return;
    
    Boundary* bnd = mNameBoundaryMap[ pBoundaryName ];
    
    QList< BodySegment* > segments = mBoundarySegmentMap.values(bnd);
    
    int segmentCount = segments.size();
    for(int sI=0; sI<segmentCount; ++sI)
    {
        BodySegment* segment = segments[sI];
        
        mSegmentBoundaryMap.remove(segment, bnd);
    }
    
    mBoundarySegmentMap.remove(bnd);
    
    // update ComManager
    ComManager::get().removeBoundaryAssignments( pBoundaryName);
}

void
BodySimulation::removeBoundaryAssignment( const base::String& pSegName, const base::String& pBoundaryName )
{
    if( mNameBoundaryMap.contains( pBoundaryName ) == false ) return;
    
    Boundary* bnd = mNameBoundaryMap[ pBoundaryName ];
    
    BodySegment* segment = bodySegment(pSegName);
    
    if( segment == NULL ) return;
    
    mSegmentBoundaryMap.remove(segment, bnd);
    mBoundarySegmentMap.remove(bnd, segment);
    
    // update ComManager
    ComManager::get().removeBoundaryAssignment( pSegName, pBoundaryName);
}

void
BodySimulation::removeBoundaryAssignments()
{
    mSegmentBoundaryMap.clear();
    mBoundarySegmentMap.clear();
}

void
BodySimulation::removeBoundaryAssignments( const base::String& pSegName )
{
    BodySegment* segment = bodySegment(pSegName);
    
    if( segment == NULL ) return;
    
    QList< Boundary* > bnds = mSegmentBoundaryMap.values( segment );
    int boundaryCount = bnds.size();
    
    for(int bI=0; bI<boundaryCount; ++bI)
    {
        Boundary* bnd = bnds[bI];
        
        mBoundarySegmentMap.remove( bnd, segment );
    }
    
    mSegmentBoundaryMap.remove(segment);
    
    // update ComManager
    ComManager::get().removeBoundaryAssignment( pSegName );
}

const QVector< MotorNeuron* >&
BodySimulation::motorNeurons() const
{
    return mMotorNeurons;
}

const QVector< SensorNeuron* >&
BodySimulation::sensorNeurons() const
{
    return mSensorNeurons;
}

MotorNeuron*
BodySimulation::motorNeuron( const base::String& pNeuronName )
{
    if( mNameMotorNeuronMap.contains( pNeuronName ) ) return mNameMotorNeuronMap.value( pNeuronName );
    return NULL;
}

QVector< MotorNeuron* >
BodySimulation::motorNeurons( const base::String& pNamePattern )
{
    //std::cout << "BodySimulation::motorNeurons( " << pNamePattern.toStdString() << " )\n";
    
    QRegExp regExp(pNamePattern);
    
    QVector< MotorNeuron* > _motorNeurons;
    
    int motorNeuronCount = mMotorNeurons.size();
    
    //std::cout << "total motor neuron count " << motorNeuronCount << "\n";
    
    for(int mnI=0; mnI<motorNeuronCount; ++mnI)
    {
        //std::cout << mnI << " name " << mMotorNeurons[mnI]->name().toStdString() << " match " << mMotorNeurons[mnI]->name().contains( regExp ) << "\n";
        
        if( mMotorNeurons[mnI]->name().contains( regExp ) == true ) _motorNeurons.append( mMotorNeurons[mnI] );
    }
    
    return _motorNeurons;
}

SensorNeuron*
BodySimulation::sensorNeuron( const base::String& pNeuronName )
{
    if( mNameSensorNeuronMap.contains( pNeuronName ) ) return mNameSensorNeuronMap.value( pNeuronName );
    return NULL;
}

QVector< SensorNeuron* >
BodySimulation::sensorNeurons( const base::String& pNamePattern )
{
    QRegExp regExp(pNamePattern);
    
    QVector< SensorNeuron* > _sensorNeurons;
    
    int sensorNeuronCount = mSensorNeurons.size();
    
    for(int snI=0; snI<sensorNeuronCount; ++snI)
    {
        if( mSensorNeurons[snI]->name().contains( regExp ) == true ) _sensorNeurons.append( mSensorNeurons[snI] );
    }
    
    return _sensorNeurons;
}

void
BodySimulation::addMotorNeuron( MotorNeuron* pNeuron )
{
	if(mMotorNeurons.contains(pNeuron) == false) mMotorNeurons.append( pNeuron );
    if(mNameMotorNeuronMap.contains( pNeuron->name() ) == false) mNameMotorNeuronMap.insert( pNeuron->name(), pNeuron );
}

void 
BodySimulation::addSensorNeuron( SensorNeuron* pNeuron )
{
	if(mSensorNeurons.contains(pNeuron) == false) mSensorNeurons.append( pNeuron );
    if(mNameSensorNeuronMap.contains( pNeuron->name() ) == false) mNameSensorNeuronMap.insert( pNeuron->name(), pNeuron );
}

void
BodySimulation::removeMotorNeuron( MotorNeuron* pNeuron )
{
    //std::cout << "remove motor neuron " << pNeuron->name().toStdString() << "\n";
    
	if(mMotorNeurons.contains(pNeuron) == true) mMotorNeurons.remove( mMotorNeurons.indexOf(pNeuron) );
    if(mNameMotorNeuronMap.contains( pNeuron->name() ) == true) mNameMotorNeuronMap.remove( pNeuron->name() );
}

void
BodySimulation::removeMotorNeuron( const base::String& pMotorNeuronName )
{
    if( mNameMotorNeuronMap.contains( pMotorNeuronName ) == false ) return;
    
    MotorNeuron* _motorNeuron = mNameMotorNeuronMap.value(pMotorNeuronName);
    mNameMotorNeuronMap.remove( pMotorNeuronName );
    
	if(mMotorNeurons.contains(_motorNeuron) == true) mMotorNeurons.remove( mMotorNeurons.indexOf(_motorNeuron) );
}

void
BodySimulation::removeSensorNeuron( SensorNeuron* pNeuron )
{
    //std::cout << "remove sensor neuron " << pNeuron->name().toStdString() << "\n";
    
	if(mSensorNeurons.contains(pNeuron) == true) mSensorNeurons.remove( mSensorNeurons.indexOf(pNeuron) );
    if(mNameSensorNeuronMap.contains( pNeuron->name() ) == true) mNameSensorNeuronMap.remove( pNeuron->name() );
}

void
BodySimulation::removeSensorNeuron( const base::String& pSensorNeuronName )
{
    if( mNameSensorNeuronMap.contains( pSensorNeuronName ) == false ) return;
    
    SensorNeuron* _sensorNeuron = mNameSensorNeuronMap.value(pSensorNeuronName);
    mNameSensorNeuronMap.remove( pSensorNeuronName );
    
	if(mSensorNeurons.contains(_sensorNeuron) == true) mSensorNeurons.remove( mSensorNeurons.indexOf(_sensorNeuron) );
}

PointAttraction*
BodySimulation::pointAttraction( const base::String& pName )
{
    if( mNamePointAttractionMap.contains(pName) ) return mNamePointAttractionMap.value(pName);
    else return NULL;
}

QVector< PointAttraction* >
BodySimulation::pointAttractions( const base::String& pNamePattern )
{
    QRegExp regExp(pNamePattern);
    
    QVector< PointAttraction* > _attractions;
    
    int attractionCount = mPointAttractions.size();
    
    for(int aI=0; aI<attractionCount; ++aI)
    {
        if( mPointAttractions[aI]->name().contains( regExp ) == true ) _attractions.append( mPointAttractions[aI] );
    }
    
    return _attractions;
}

void
BodySimulation::addPointAttraction( PointAttraction* pAttraction )
{
    if( mPointAttractions.contains(pAttraction ) == false ) mPointAttractions.append( pAttraction );
    if( mNamePointAttractionMap.contains( pAttraction->name() ) == false ) mNamePointAttractionMap.insert( pAttraction->name(), pAttraction );
}

void
BodySimulation::removePointAttraction( PointAttraction* pPointAttraction )
{
    if( mPointAttractions.contains(pPointAttraction ) == true ) mPointAttractions.remove( mPointAttractions.indexOf(pPointAttraction) );
    if( mNamePointAttractionMap.contains( pPointAttraction->name() ) == true ) mNamePointAttractionMap.remove( pPointAttraction->name() );
}

void
BodySimulation::removeNeuron( Neuron* pNeuron )
{
    int motorNeuronCount = mMotorNeurons.size();
    int sensorNeuronCount = mSensorNeurons.size();
    
    MotorNeuron* mN;
    SensorNeuron* sN;
    
    for(int mnI=motorNeuronCount - 1; mnI >= 0; --mnI)
    {
        mN = mMotorNeurons[mnI];
        
        if( mN->neuron() == pNeuron )
        {
            mMotorNeurons.remove(mnI);
            delete mN;
        }
    }
    
    for(int snI=sensorNeuronCount - 1; snI >= 0; --snI)
    {
        sN = mSensorNeurons[snI];
        
        if( sN->neuron() == pNeuron )
        {
            mSensorNeurons.remove(snI);
            delete sN;
        }
    }
}

Skeleton*
BodySimulation::skeleton( unsigned int pSkeletonIndex )
{
    if( pSkeletonIndex < mSkeletons.size() ) return mSkeletons[pSkeletonIndex];
    return NULL;
}

QVector< Skeleton* >&
BodySimulation::skeletons()
{
    return mSkeletons;
}

void
BodySimulation::addSkeletons( int pSkeletonCount )
{
    for( int i=0; i<pSkeletonCount; ++i) mSkeletons.append( new Skeleton(i) );
}

void
BodySimulation::updateSkeleton( const SkeletonTrackData& pSkeletonTrackData )
{
    //if(pSkeletonTrackData.mValid == true) std::cout << "BodySimulation::updateSkeleton " << pSkeletonTrackData.mId << "\n";
    
    int skeletonId = pSkeletonTrackData.mId;
    
    if( skeletonId >= mSkeletons.size() ) return;
    
    mSkeletons[skeletonId]->update( pSkeletonTrackData );
}

SkeletonAttachment*
BodySimulation::skeletonAttachment( const base::String& pName )
{
    if( mNameSkeletonAttachmentMap.contains(pName) ) return mNameSkeletonAttachmentMap.value(pName);
    else return NULL;
}

QVector< SkeletonAttachment* >
BodySimulation::skeletonAttachments( const base::String& pNamePattern )
{
    QRegExp regExp(pNamePattern);
    
    QVector< SkeletonAttachment* > _attachments;
    
    int attachmentCount = mSkeletonAttachments.size();
    
    for(int aI=0; aI<attachmentCount; ++aI)
    {
        if( mSkeletonAttachments[aI]->name().contains( regExp ) == true ) _attachments.append( mSkeletonAttachments[aI] );
    }
    
    return _attachments;
}

void
BodySimulation::addSkeletonAttachment(SkeletonAttachment* pAttachment)
{
    if( mNameSkeletonAttachmentMap.contains( pAttachment->name() ) == true )
    {
        removeSkeletonAttachment(pAttachment);
    }
    
    mNameSkeletonAttachmentMap.insert( pAttachment->name(), pAttachment );
    mSkeletonAttachments.append( pAttachment );
}

void
BodySimulation::removeSkeletonAttachment(SkeletonAttachment* pAttachment)
{
    if( mSkeletonAttachments.contains(pAttachment ) == true ) mSkeletonAttachments.remove( mSkeletonAttachments.indexOf(pAttachment) );
    if( mNameSkeletonAttachmentMap.contains( pAttachment->name() ) == true ) mNameSkeletonAttachmentMap.remove( pAttachment->name() );
}

void
BodySimulation::setSkeletonAttachmentOffset( const base::String& pName, float pAttachOffset )
{
    if( mNameSkeletonAttachmentMap.contains(pName) )
    {
        SkeletonAttachment* attachment = mNameSkeletonAttachmentMap.value(pName);
        attachment->setAttachmentOffset( pAttachOffset );
    }
}

//Hull*
//BodySimulation::hull(unsigned int pHullIndex)
//{
//    if( pHullIndex < mHulls.size() ) return mHulls[pHullIndex];
//    return NULL;
//}
//
//QVector< Hull* >&
//BodySimulation::hulls()
//{
//    return mHulls;
//}
//
//void
//BodySimulation::addHulls( int pHullCount )
//{
//     for( int i=0; i<pHullCount; ++i) mHulls.append( new Hull(i) );
//}
//
//void
//BodySimulation::updateHull( const ContourTrackData& pContourTrackData )
//{
//    int hullId = pContourTrackData.mId / 100 - 1;
//    
//    std::cout << "BodySimulation::updateHull " << hullId << " hullCount " << mHulls.size() << "\n";
//    
//    if( hullId >= mHulls.size() ) return;
//    
//    mHulls[hullId]->update( pContourTrackData.mHullData );
//}


void
BodySimulation::update()
{
    //std::cout << "BodySimulation::update() begin\n";
    
//    std::cout << "BodySimulation::update() stepCount " << mSpringSimStepCount << " stepSize " << mSpringSimStepSize << "\n";
    
//    SkeletonRecorder& skeletonRecorder = SkeletonRecorder::get();
//    
//    if( skeletonRecorder.isRecording() == false )
//    {
//        updateSkeleton( skeletonRecorder.skeletonTrackData() );
//        skeletonRecorder.incrementTrackIndexPos();
//    }
//    
//    //std::cout << "events update begin\n";
    
    // debug growth control
    
//    mGrowthTargetPos.x += vis2::Math::get().random( -0.01, 0.01 );
//    mGrowthTargetPos.y += vis2::Math::get().random( -0.01, 0.01 );
//    
//    TraceGrowthControlManager::get().growthControl("creature0_segment1").setGrowthTargetPosition(mGrowthTargetPos);
    
    TraceGrowthControlManager::get().update();
    // debug growth control done
    
    
    mEventManager.update();
    
    //std::cout << "events update end\n";
	
	int bodySegmentCount = mBodySegments.size();
	for(int bI=0; bI<bodySegmentCount; ++bI) mBodySegments[bI]->update();
	
	SpringSimulation3D& simulation = SpringSimulation3D::get();
	LeapFrogSolver& solver = LeapFrogSolver::get();
    
    solver.setTimeStep(mSpringSimStepSize);
    
    //std::cout << "sim update begin/n";
    
    for(int i=0; i<mSpringSimStepCount; ++i)
    {
        simulation.updateGravity();
        simulation.updateDamping();
        simulation.updatePropulsion();
        
        simulation.updateLength();
    
        simulation.solve(solver);
        simulation.update();
        
        simulation.updateDir();
        
        int pointAttractionCount = mPointAttractions.size();
        for(int aI=0; aI<pointAttractionCount; ++aI) mPointAttractions[aI]->update();
        
        int skeletonAttachmentCount = mSkeletonAttachments.size();
        for(int aI=0; aI<skeletonAttachmentCount; ++aI) mSkeletonAttachments[aI]->update();
        
        updateBoundaries();
        simulation.solve(solver);
        simulation.update();
    }
    
    //std::cout << "sim update end/n";
    
	NeuralSimulation& neuralSimulation = NeuralSimulation::get();
	//neuralSimulation.update();
    neuralSimulation.updateNew();
    
	int sensorNeuronCount = mSensorNeurons.size();
	for( int sI=0; sI<sensorNeuronCount; ++sI ) mSensorNeurons[sI]->update();
	
	int motorNeuronCount = mMotorNeurons.size();
	for( int mI=0; mI<motorNeuronCount; ++mI ) mMotorNeurons[mI]->update();
        
    //std::cout << "BodySimulation::update() end\n";
}

void
BodySimulation::removeMotorNeurons()
{
    while( mMotorNeurons.size() > 0 ) delete mMotorNeurons[0];
}

void
BodySimulation::removeSensorNeurons()
{
    int sensorNeuronCount = mSensorNeurons.size();
    for(int sI=sensorNeuronCount-1; sI >= 0; --sI)
    {
        if( mSensorNeurons[sI]->name().startsWith( "Skeleton") == false ) delete mSensorNeurons[sI];
    }
}

void
BodySimulation::removeBoundaries()
{
    int boundaryCount = mBoundaries.size();
    for(int bI=0; bI<boundaryCount; ++bI)
    {
        Boundary* bnd = mBoundaries[bI];
        
        // remove boundary assignments if there are any
        if( mBoundarySegmentMap.contains(bnd) == true )
        {
            QList< BodySegment* > segments = mBoundarySegmentMap.values( bnd );
            int segmentCount = segments.size();
            
            for(int sI=0; sI<segmentCount; ++sI)
            {
                BodySegment* segment = segments[sI];
                mSegmentBoundaryMap.remove(segment, bnd);
            }
            
            mBoundarySegmentMap.remove(bnd);
        }
        
        mNameBoundaryMap.remove(bnd->name());
        
        // update ComManager
        ComManager::get().removeBoundaryAssignments(bnd->name());
        
        delete bnd;
    }
    
    mBoundaries.clear();
}

void
BodySimulation::removeBodySegments()
{
    //std::cout << ">>>>>> BodySimulation::removeBodySegments()\n";
    
    while( mBodySegments.size() > 0 ) delete mBodySegments[0];
}

void
BodySimulation::save( const base::String& pFilename )
{
    base::String fileName;
    
    if( pFilename.isEmpty() == false ) fileName = pFilename;
    else fileName = sFilename;

}

void
BodySimulation::restore( const base::String& pFilename )
{
    base::String fileName;
    
    if( pFilename.isEmpty() == false ) fileName = pFilename;
    else fileName = sFilename;
}

void
BodySimulation::updateBoundaries()
{
    //std::cout << "BodySimulation::updateBoundaries() begin\n";
    
    //collision and repulsion update
    
    mMasspointRepulsionLog.clear();
    
    {
        QList< BodySegment* > segments = mSegmentBoundaryMap.keys();
        int segmentCount = segments.size();

        for(int sI=0; sI<segmentCount; ++sI)
        {
            BodySegment* segment = segments[sI];

            QList< Boundary* > bnds = mSegmentBoundaryMap.values(segment);

            int boundaryCount = bnds.size();


            for(int bI=0; bI<boundaryCount; ++bI)
            {
                Boundary* bnd = bnds[bI];

                //std::cout << "bnd " << bnd->name().toStdString() << " active " << bnd->active() << "\n";

                if( bnd->active() == false ) continue;

               if( bnd->collisionActive() == true ) updateBoundaryCollision( segment, bnd );
               if( bnd->repulsionActive() == true && bnd->repulsionDistance() > 0.0 ) updateBoundaryRepulsion( segment, bnd );
            }
        }
    }
    
// collision and repulsion update
//    {
//        QList< BodySegment* > segments = mSegmentBoundaryMap.keys();
//        int segmentCount = segments.size();
//        
//        for(int sI=0; sI<segmentCount; ++sI)
//        {
//            BodySegment* segment = segments[sI];
//            
//            QList< Boundary* > bnds = mSegmentBoundaryMap.values(segment);
//            
//            int boundaryCount = bnds.size();
//            
//            for(int bI=0; bI<boundaryCount; ++bI)
//            {
//                Boundary* bnd = bnds[bI];
//                
//                //std::cout << "bnd " << bnd->name().toStdString() << " active " << bnd->active() << "\n";
//                
//                if( bnd->active() == false ) continue;
//                
//               if( bnd->collisionActive() == true ) updateBoundaryCollision( segment, bnd );
//               if( bnd->repulsionActive() == true && bnd->repulsionDistance() > 0.0 ) updateBoundaryRepulsion( segment, bnd );
//            }
//        }
//    }
    
    // wrap update
    {
        QHashIterator<base::String, QVector< BodySegment*> > creatureIter( mCreatureSegmentMap );
        while(creatureIter.hasNext() )
        {
            creatureIter.next();
            
            const QVector< BodySegment* >& creatureSegments = creatureIter.value();
            
            if( creatureSegments.size() == 0 ) continue;
            if( mSegmentBoundaryMap.contains( creatureSegments[0] ) == false ) continue;
            
            QList< Boundary* > bnds = mSegmentBoundaryMap.values( creatureSegments[0] );
                    
            int boundaryCount = bnds.size();
            for(int bI=0; bI<boundaryCount; ++bI)
            {
                Boundary* bnd = bnds[bI];
                
                //std::cout << "bnd " << bnd->name().toStdString() << " wrap " << bnd->wrapActive() << "\n";
                
                if( bnd->active() == true && bnd->wrapActive() == true )
                {
                    updateBoundaryWrap(creatureSegments, bnd);
                }
            }
        }
    }
    
    //std::cout << "BodySimulation::updateBoundaries() end\n";
}

void
BodySimulation::updateBoundaryCollision(iso::BodySegment *pSegment, iso::Boundary *pBoundary)
{
    vis2::Math& math = vis2::Math::get();
    ComManager& comManager = ComManager::get();
    bool registerCollisions = comManager.checkCollisionRegistration(pSegment->name(), pBoundary->name() );
    
    //std::cout << "BodySimulation::updateBoundaryCollision segment " << pSegment->name().toStdString() << " boundary " << pBoundary->name().toStdString() << " registerCollisions " << registerCollisions << "\n";
    
    const QVector< DirSpring3D* >& springs = pSegment->springs();
    int springCount = springs.size();
    
    if( springCount == 0 ) return;
    
    Spring3D* spring;
    MassPoint3D* mass;
    vis2::Vector3f massPos;
    vis2::Vector2f massPos2D;
    vis2::Vector3f boundaryPoint;
    vis2::Vector2f boundaryPoint2D;
    
    
    bool boundaryCollision;
    bool depthCollision;
    
    spring = springs[0];
    mass = spring->massPoint1();
    massPos = mass->position();
    boundaryPoint = massPos;
    massPos2D.m[0] = massPos.m[0];
    massPos2D.m[1] = massPos.m[1];
    
    boundaryCollision = pBoundary->checkCollision(massPos2D);
    
    if( boundaryCollision == true )
    {
        boundaryPoint2D = pBoundary->getCollisionPoint(massPos2D);
        boundaryPoint.x = boundaryPoint2D.x;
        boundaryPoint.y = boundaryPoint2D.y;
    }
    
    depthCollision = pBoundary->checkDepthCollision(massPos.z);
    
    if ( depthCollision == true )
    {
        boundaryPoint.z = pBoundary->getDepthCollisionPoint(massPos.z);
    }

    
    if( boundaryCollision == true || depthCollision == true )
    {
        mass->setPosition(boundaryPoint);
        
        if(registerCollisions && boundaryCollision) comManager.registerCollision(pSegment->name(), 0, pBoundary->name(), boundaryPoint);
    }
    
    for(int sI=0; sI<springCount; ++sI)
    {
        spring = springs[sI];
        mass = spring->massPoint2();
        massPos = mass->position();
        boundaryPoint = massPos;
        massPos2D.m[0] = massPos.m[0];
        massPos2D.m[1] = massPos.m[1];
        
        boundaryCollision = pBoundary->checkCollision(massPos2D);
        
        if( boundaryCollision == true )
        {
            boundaryPoint2D = pBoundary->getCollisionPoint(massPos2D);
            boundaryPoint.x = boundaryPoint2D.x;
            boundaryPoint.y = boundaryPoint2D.y;
        }
        
        depthCollision = pBoundary->checkDepthCollision(massPos.z);
        
        if ( depthCollision == true )
        {
            boundaryPoint.z = pBoundary->getDepthCollisionPoint(massPos.z);
        }

        if( boundaryCollision == true || depthCollision == true )
        {
            mass->setPosition(boundaryPoint);
            
            if(registerCollisions && boundaryCollision) comManager.registerCollision(pSegment->name(), sI + 1, pBoundary->name(), boundaryPoint);
        }
    }
    
    for(int sI=0; sI<springCount; ++sI)
    {
        springs[sI]->update();
    }
}

void
BodySimulation::updateBoundaryRepulsion( BodySegment* pSegment, Boundary* pBoundary )
{
    if( pBoundary->repulsionDistance() <= 0.0 || pBoundary->repulsionAmount() <= 0.0 ) return;
    
    //std::cout << "updateBoundaryRepulsion " << pSegment->name().toStdString() << " boundary " << pBoundary->name().toStdString() << "\n";
    
    vis2::Math& math = vis2::Math::get();
    ComManager& comManager = ComManager::get();
    bool registerRepulsions = comManager.checkRepulsionRegistration(pSegment->name(), pBoundary->name() );
    
    const QVector< DirSpring3D* >& springs = pSegment->springs();
    int springCount = springs.size();
    
    if( springCount == 0 ) return;
    
    Spring3D* spring;
    MassPoint3D* mass;
    vis2::Vector3f massPos;
    vis2::Vector2f massPos2D;
    vis2::Vector3f repulsionForce( 0.0, 0.0, 0.0 );
    vis2::Vector2f repulsionForce2D;
    
    bool boundaryRepulsion;
    bool depthRepulsion;
    
    spring = springs[0];
    mass = spring->massPoint1();
    massPos = mass->position();
    massPos2D.m[0] = massPos.m[0];
    massPos2D.m[1] = massPos.m[1];
    
    boundaryRepulsion = pBoundary->checkRepulsion(massPos2D);
    
    if( boundaryRepulsion == true )
    {
        repulsionForce2D = pBoundary->getRepulsionForce(massPos2D);
        repulsionForce.x = repulsionForce2D.x;
        repulsionForce.y = repulsionForce2D.y;
    }
    
    depthRepulsion = pBoundary->checkDepthRepulsion(massPos.z);
    
    if( depthRepulsion == true )
    {
        repulsionForce.z = pBoundary->getDepthRepulsionForce(massPos.z);
        
        //std::cout << "3dForce " << repulsionForce << "\n";
    }
    
    if( mMasspointRepulsionLog.contains( mass ) == false && (boundaryRepulsion == true || depthRepulsion == true) )
    {
//        std::cout << "begin\n";
//        
//        std::cout << "mass " << mass << " massPos " << massPos2D << "\n";
//        std::cout << "2dForce " << repulsionForce2D << "\n";
        
//        // debug
//        QVector< MassPoint3D* >& mps = SpringSimulation3D::get().massPoints();
//        if( mps.indexOf( mass ) == 0 ) std::cout << " mass " << this << " add repulsion Force  " << repulsionForce << "\n";
//        // debug done
        
        mass->addForce(repulsionForce);
        
        //std::cout << pSegment->name().toStdString() << " boundary " << pBoundary->name().toStdString()  << " spring " << 0 << " mass1 " << mass->position() << " repForce " << repulsionForce << "\n";
        
        if(registerRepulsions && boundaryRepulsion) comManager.registerRepulsion(pSegment->name(), 0, pBoundary->name(), massPos, repulsionForce);
            
        mMasspointRepulsionLog.append(mass);
        
        //std::cout << "end\n";
    }
    
    for(int sI=0; sI<springCount; ++sI)
    {
        spring = springs[sI];
        mass = spring->massPoint2();
        massPos = mass->position();
        massPos2D.m[0] = massPos.m[0];
        massPos2D.m[1] = massPos.m[1];
        repulsionForce = vis2::Vector3f(0.0, 0.0, 0.0);
        
        boundaryRepulsion = pBoundary->checkRepulsion(massPos2D);
        
        if( boundaryRepulsion == true )
        {
            repulsionForce2D = pBoundary->getRepulsionForce(massPos2D);
            repulsionForce.x = repulsionForce2D.x;
            repulsionForce.y = repulsionForce2D.y;
            
            //std::cout << "massPos " << massPos2D << "\n";
            //std::cout << "2dForce " << repulsionForce2D << "\n";
        }
        
        depthRepulsion = pBoundary->checkDepthRepulsion(massPos.z);
        
        if( depthRepulsion == true )
        {
            repulsionForce.z = pBoundary->getDepthRepulsionForce(massPos.z);
            
            //std::cout << "3dForce " << repulsionForce << "\n";
        }
        
        if( mMasspointRepulsionLog.contains( mass ) == false && (boundaryRepulsion == true || depthRepulsion == true) )
        {
//            // debug
//            QVector< MassPoint3D* >& mps = SpringSimulation3D::get().massPoints();
//            if( mps.indexOf( mass ) == 0 ) std::cout << " mass " << this << " add repulsion Force  " << repulsionForce << "\n";
//            // debug done
            
            mass->addForce(repulsionForce);
            
            //std::cout << pSegment->name().toStdString() << " boundary " << pBoundary->name().toStdString()  << " spring " << sI << " mass2 " << mass->position() << " repForce " << repulsionForce << "\n";
            
            if(registerRepulsions && boundaryRepulsion) comManager.registerRepulsion(pSegment->name(), sI+1, pBoundary->name(), massPos, repulsionForce);
            
            mMasspointRepulsionLog.append(mass);
        }
    }
}

void
BodySimulation::updateBoundaryWrap( const QVector< BodySegment*>& pSegments, Boundary* pBoundary )
{
    //std::cout << "BodySimulation::updateBoundaryWrap( const QVector< BodySegment*>& pSegments, Boundary* pBoundary ) begin\n";
    
    int segmentCount = pSegments.size();
    if( segmentCount == 0 ) return;
    if( pSegments[0]->springs().size() == 0 ) return;
    
    vis2::Vector3f segPoint = pSegments[0]->springs()[0]->massPoint1()->position();
    
    //std::cout << "averageSegmentPos " << averageSegmentPos << " wrap " << pBoundary->checkWrap(averageSegmentPos) << "\n";
    
    // check if average position is outside wrap box
    if(pBoundary->checkWrap(segPoint) == false ) return;
    
    // move all mass points according to wrap direction
    vis2::Vector3f wrapPos = pBoundary->getWrapPoint(segPoint);
    vis2::Vector3f wrapDirection = wrapPos - segPoint;
    
    // collected mass points that need to be moved
    // collect all masspoints from all segments
    QVector< MassPoint3D* > segmentPoints;

    for(int segI=0; segI<segmentCount; ++segI)
    {
        const QVector<DirSpring3D*>& segSprings = pSegments[segI]->springs();
        int springCount = segSprings.size();

        if( springCount == 0 ) continue;

        if( segmentPoints.contains( segSprings[0]->massPoint1() ) == false ) segmentPoints.append( segSprings[0]->massPoint1() );
        for(int sprI=0; sprI<springCount; ++sprI) if( segmentPoints.contains( segSprings[sprI]->massPoint2() ) == false ) segmentPoints.append( segSprings[sprI]->massPoint2() );
    }
    int segmentPointCount = segmentPoints.size();
    
    for(int pI=0; pI<segmentPointCount; ++pI)
    {
        //std::cout << "pI " << pI << " oldPos " << segmentPoints[pI]->position() << " newPos ";
        
        segmentPoints[pI]->setPosition( segmentPoints[pI]->position() + wrapDirection );
        
        //std::cout << segmentPoints[pI]->position() << "\n";
    }
    
    //std::cout << "BodySimulation::updateBoundaryWrap( const QVector< BodySegment*>& pSegments, Boundary* pBoundary ) end\n";
}

//void
//BodySimulation::updateBoundaryWrap( const QVector< BodySegment*>& pSegments, Boundary* pBoundary )
//{
//    int segmentCount = pSegments.size();
//    if( segmentCount == 0 ) return;
//    
//    // collect all masspoints from all segments
//    QVector< MassPoint3D* > segmentPoints;
//    
//    for(int segI=0; segI<segmentCount; ++segI)
//    {
//        const QVector<DirSpring3D*>& segSprings = pSegments[segI]->springs();
//        int springCount = segSprings.size();
//        
//        if( springCount == 0 ) continue;
//        
//        if( segmentPoints.contains( segSprings[0]->massPoint1() ) == false ) segmentPoints.append( segSprings[0]->massPoint1() );
//        for(int sprI=0; sprI<springCount; ++sprI) if( segmentPoints.contains( segSprings[sprI]->massPoint2() ) == false ) segmentPoints.append( segSprings[sprI]->massPoint2() );
//    }
//    
//    int segmentPointCount = segmentPoints.size();
//    
//    //std::cout << "segmentPointCount " << segmentPointCount << "\n";
//    
//    if( segmentPointCount == 0 ) return;
//    
//    // calculate average position of all mass points
//    vis2::Vector3f averageSegmentPos( 0.0, 0.0, 0.0 );
//    
//    for(int pI=0; pI<segmentPointCount; ++pI)
//    {
//        //std::cout << "pI " << pI << " oldPos " << segmentPoints[pI]->position() << "\n";
//        
//        averageSegmentPos += segmentPoints[pI]->position();
//    }
//    
//    averageSegmentPos /= static_cast<float>(segmentPointCount);
//    
//    //std::cout << "averageSegmentPos " << averageSegmentPos << " wrap " << pBoundary->checkWrap(averageSegmentPos) << "\n";
//    
//    // check if average position is outside wrap box
//    if(pBoundary->checkWrap(averageSegmentPos) == false ) return;
//
//    // move all mass points according to wrap direction
//    vis2::Vector3f wrapPos = pBoundary->getWrapPoint(averageSegmentPos);
//    vis2::Vector3f wrapDirection = wrapPos - averageSegmentPos;
//    
//    //std::cout << "wrapPos " << wrapPos << " wrapDirection " << wrapDirection << "\n";
//    
//    for(int pI=0; pI<segmentPointCount; ++pI)
//    {
//        //std::cout << "pI " << pI << " oldPos " << segmentPoints[pI]->position() << " newPos ";
//        
//        segmentPoints[pI]->setPosition( segmentPoints[pI]->position() + wrapDirection );
//        
//        //std::cout << segmentPoints[pI]->position() << "\n";
//    }
//    
//    // debug
//    // calculate average position of all mass points
//    averageSegmentPos = vis2::Vector3f ( 0.0, 0.0, 0.0 );
//    
//    for(int pI=0; pI<segmentPointCount; ++pI)
//    {
//        averageSegmentPos += segmentPoints[pI]->position();
//    }
//    
//    averageSegmentPos /= static_cast<float>(segmentPointCount);
//    
//    //std::cout << "averageSegmentPos " << averageSegmentPos << " wrap " << pBoundary->checkWrap(averageSegmentPos) << "\n";
//
//    // debug done
//    
//}
