/**\file change_body_segment_event.cpp
//  
//  Plant
//
//  Created by Daniel Bisig on 10/26/14.
//
**/

#include "change_body_segment_event.h"
#include "body_simulation.h"
#include "body_segment.h"
#include "iso_com_manager.h"

using namespace iso;

ChangeBodySegmentEvent::ChangeBodySegmentEvent(const base::String& pSegmentName, const vis2::Array<float>& pMasses, const vis2::Array<float>& pLengths, const vis2::Array<vis2::Vector3f>& pDirections, const vis2::Array<float>& pWidths, const vis2::Array<float>& pLengthStiffnesses, const vis2::Array<float>& pDirStiffnesses, const vis2::Array<float>& pDampings, float pDuration)
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mSegmentName( pSegmentName )
, mStartMasses( 1 )
, mTargetMasses( pMasses )
, mStartLengths( 1 )
, mTargetLengths( pLengths )
, mStartDirections( 1 )
, mTargetDirections( pDirections )
, mStartWidths( 1 )
, mTargetWidths( pWidths )
, mStartLengthStiffnesses( 1 )
, mTargetLengthStiffnesses( pLengthStiffnesses )
, mStartDirStiffnesses( 1 )
, mTargetDirStiffnesses( pDirStiffnesses )
, mStartDampings( 1 )
, mTargetDampings( pDampings )
, mDuration( pDuration )
, mStartTime( base::Tools::get().milisecs() )
{
    std::cout << "ChangeBodySegmentEvent::ChangeBodySegmentEvent\n";
    
    mFinished = false;
    mStarted = false;
    
    mTargetSpringCount = mTargetLengths.size();    
    int targetPointCount = mTargetSpringCount + 1;
    
    std::cout << "pLengths " << pLengths << "\n";
    std::cout << "mTargetLengths " << mTargetLengths << "\n";
    std::cout << "mTargetSpringCount " << mTargetSpringCount << "\n";

    if( mTargetMasses.size() != targetPointCount ) mFinished = true;
    else if( mTargetDirections.size() != mTargetSpringCount ) mFinished = true;
    else if( mTargetWidths.size() != targetPointCount ) mFinished = true;
    else if( mTargetLengthStiffnesses.size() != mTargetSpringCount ) mFinished = true;
    else if( mTargetDirStiffnesses.size() != mTargetSpringCount ) mFinished = true;
    else if( mTargetDampings.size() != mTargetSpringCount ) mFinished = true;
}

ChangeBodySegmentEvent::ChangeBodySegmentEvent(double pTime, const base::String& pSegmentName, const vis2::Array<float>& pMasses, const vis2::Array<float>& pLengths, const vis2::Array<vis2::Vector3f>& pDirections, const vis2::Array<float>& pWidths, const vis2::Array<float>& pLengthStiffnesses, const vis2::Array<float>& pDirStiffnesses, const vis2::Array<float>& pDampings, float pDuration)
: event::Event(pTime, -1.0, event::EVENT_RELATIVE)
, mSegmentName( pSegmentName )
, mStartMasses( 1 )
, mTargetMasses( pMasses )
, mStartLengths( 1 )
, mTargetLengths( pLengths )
, mStartDirections( 1 )
, mTargetDirections( pDirections )
, mStartWidths( 1 )
, mTargetWidths( pWidths )
, mStartLengthStiffnesses( 1 )
, mTargetLengthStiffnesses( pLengthStiffnesses )
, mStartDirStiffnesses( 1 )
, mTargetDirStiffnesses( pDirStiffnesses )
, mStartDampings( 1 )
, mTargetDampings( pDampings )
, mDuration( pDuration )
, mStartTime( base::Tools::get().milisecs() )
{
    mFinished = false;
    mStarted = false;
    
    mTargetSpringCount = mTargetLengths.size();
    int targetPointCount = mTargetSpringCount + 1;
    
    if( mTargetMasses.size() != targetPointCount ) mFinished = true;
    else if( mTargetDirections.size() != mTargetSpringCount ) mFinished = true;
    else if( mTargetWidths.size() != targetPointCount ) mFinished = true;
    else if( mTargetLengthStiffnesses.size() != mTargetSpringCount ) mFinished = true;
    else if( mTargetDirStiffnesses.size() != mTargetSpringCount ) mFinished = true;
    else if( mTargetDampings.size() != mTargetSpringCount ) mFinished = true;
}

ChangeBodySegmentEvent::ChangeBodySegmentEvent( const ChangeBodySegmentEvent& pEvent)
: event::Event( pEvent )
, mSegmentName( pEvent.mSegmentName )
, mStartSpringCount( pEvent.mStartSpringCount )
, mTargetSpringCount( pEvent.mTargetSpringCount )
, mDelSpringCount( pEvent.mDelSpringCount )
, mDeleteStartLengths( pEvent.mDeleteStartLengths )
, mDeleteStartWidths( pEvent.mDeleteStartWidths )
, mDeleteStartStiffnesses( pEvent.mDeleteStartStiffnesses )
, mDeleteTargetLength( pEvent.mDeleteTargetLength )
, mDeleteTargetWidth( pEvent.mDeleteTargetWidth )
, mDeleteTargetStiffness( pEvent.mDeleteTargetStiffness )
, mStartMasses( pEvent.mStartMasses )
, mTargetMasses( pEvent.mTargetMasses )
, mStartLengths( pEvent.mStartLengths )
, mTargetLengths( pEvent.mTargetLengths )
, mStartDirections( pEvent.mStartDirections )
, mTargetDirections( pEvent.mTargetDirections )
, mStartWidths( pEvent.mStartWidths )
, mTargetWidths( pEvent.mTargetWidths )
, mStartLengthStiffnesses( pEvent.mStartLengthStiffnesses )
, mTargetLengthStiffnesses( pEvent.mTargetLengthStiffnesses )
, mStartDirStiffnesses( pEvent.mStartDirStiffnesses )
, mTargetDirStiffnesses( pEvent.mTargetDirStiffnesses )
, mStartDampings( pEvent.mStartDampings )
, mTargetDampings( pEvent.mTargetDampings )
, mDuration( pEvent.mDuration )
, mStartTime( pEvent.mStartTime )
{
    mFinished = pEvent.mFinished;
    mStarted = pEvent.mStarted;
}

ChangeBodySegmentEvent::ChangeBodySegmentEvent( double pTime, const ChangeBodySegmentEvent& pEvent)
: event::Event( pTime, pEvent )
, mSegmentName( pEvent.mSegmentName )
, mStartSpringCount( pEvent.mStartSpringCount )
, mTargetSpringCount( pEvent.mTargetSpringCount )
, mDelSpringCount( pEvent.mDelSpringCount )
, mDeleteStartLengths( pEvent.mDeleteStartLengths )
, mDeleteStartWidths( pEvent.mDeleteStartWidths )
, mDeleteStartStiffnesses( pEvent.mDeleteStartStiffnesses )
, mDeleteTargetLength( pEvent.mDeleteTargetLength )
, mDeleteTargetWidth( pEvent.mDeleteTargetWidth )
, mDeleteTargetStiffness( pEvent.mDeleteTargetStiffness )
, mStartMasses( pEvent.mStartMasses )
, mTargetMasses( pEvent.mTargetMasses )
, mStartLengths( pEvent.mStartLengths )
, mTargetLengths( pEvent.mTargetLengths )
, mStartDirections( pEvent.mStartDirections )
, mTargetDirections( pEvent.mTargetDirections )
, mStartWidths( pEvent.mStartWidths )
, mTargetWidths( pEvent.mTargetWidths )
, mStartLengthStiffnesses( pEvent.mStartLengthStiffnesses )
, mTargetLengthStiffnesses( pEvent.mTargetLengthStiffnesses )
, mStartDirStiffnesses( pEvent.mStartDirStiffnesses )
, mTargetDirStiffnesses( pEvent.mTargetDirStiffnesses )
, mStartDampings( pEvent.mStartDampings )
, mTargetDampings( pEvent.mTargetDampings )
, mDuration( pEvent.mDuration )
, mStartTime( pEvent.mStartTime )
{
    mFinished = pEvent.mFinished;
    mStarted = pEvent.mStarted;
}

ChangeBodySegmentEvent::~ChangeBodySegmentEvent()
{}

event::Event*
ChangeBodySegmentEvent::copy() const
{
	return new ChangeBodySegmentEvent( *this );
}

event::Event*
ChangeBodySegmentEvent::copy( double pTime ) const
{
	return new ChangeBodySegmentEvent( pTime, *this );
}

void
ChangeBodySegmentEvent::execute() throw (event::EventException)
{
    std::cout << "ChangeBodySegmentEvent::execute() begin\n";
    
    try
    {
        BodySegment* bodySegment = NULL;
        bodySegment = BodySimulation::get().bodySegment(mSegmentName);
        
        std::cout << "segmentName " << mSegmentName.toStdString() << "\n";
        std::cout << "bodySegment " << bodySegment << "\n";
        
        if( bodySegment == NULL )
        {
            mFinished = true;
            return;
        }
        
        const QVector< DirSpring3D* >& springs = bodySegment->springs();
        const QVector< float >& widths = bodySegment->widthProfile();
        
        if( mStarted == false )
        {
            mStartSpringCount = bodySegment->springs().size();
            mDelSpringCount = mStartSpringCount - mTargetSpringCount;
            if( mDelSpringCount < 0 ) mDelSpringCount = 0;
            
            std::cout << "mStartSpringCount " << mStartSpringCount << " mTargetSpringCount " << mTargetSpringCount << " mDelSpringCount " << mDelSpringCount << "\n";
            
            if(mStartSpringCount > mTargetSpringCount )
            {
                std::cout << "mStartSpringCount > mTargetSpringCount\n";
                
                mStartMasses.setSize(mStartSpringCount + 1);
                mStartLengths.setSize(mStartSpringCount);
                mStartDirections.setSize(mStartSpringCount);
                mStartWidths.setSize(mStartSpringCount + 1);
                mStartLengthStiffnesses.setSize(mStartSpringCount);
                mStartDirStiffnesses.setSize(mStartSpringCount);
                mStartDampings.setSize(mStartSpringCount);
                
                mTargetMasses.setSize(mStartSpringCount + 1);
                mTargetLengths.setSize(mStartSpringCount);
                mTargetDirections.setSize(mStartSpringCount);
                mTargetWidths.setSize(mStartSpringCount + 1);
                mTargetLengthStiffnesses.setSize(mStartSpringCount);
                mTargetDirStiffnesses.setSize(mStartSpringCount);
                mTargetDampings.setSize(mStartSpringCount);
                
                if(mStartSpringCount > 0)
                {
                    mStartMasses[0] = springs[0]->massPoint1()->mass();
                    mStartWidths[0] = widths[0];
                }
                
                for(int sI=0; sI<mStartSpringCount; ++sI)
                {
                    mStartMasses[sI+1] = springs[sI]->massPoint2()->mass();
                    mStartWidths[sI+1] = widths[sI+1];
                    mStartLengths[sI] = springs[sI]->restLength();
                    mStartDirections[sI] = springs[sI]->restDir();
                    mStartLengthStiffnesses[sI] = springs[sI]->stiffness();
                    mStartDirStiffnesses[sI] = springs[sI]->dirStiffness();
                    mStartDampings[sI] = springs[sI]->damping();
                }
        
                for(int sI=mTargetSpringCount; sI<mStartSpringCount; ++sI)
                {
                    mTargetMasses[sI+1] = mStartMasses[sI+1];
                    mTargetWidths[sI+1] = 0.0;
                    mTargetLengths[sI] = 0.0001;
                    mTargetDirections[sI] = mStartDirections[sI];
                    mTargetLengthStiffnesses[sI] = 0.9;
                    mTargetDirStiffnesses[sI] = mStartDirStiffnesses[sI];
                    mTargetDampings[sI] = mStartDampings[sI];
                }
                
                mTargetSpringCount = mStartSpringCount;
                
                std::cout << "mStartMasses " << mStartMasses.size() << " : " << mStartMasses << "\n";
                std::cout << "mTargetMasses " << mTargetMasses.size() << " : " << mTargetMasses << "\n";
                std::cout << "mStartLengths " << mStartLengths.size() << " : " << mStartLengths << "\n";
                std::cout << "mTargetLengths " << mTargetLengths.size() << " : " << mTargetLengths << "\n";
                std::cout << "mStartDirections " << mStartDirections.size() << " : " << mStartDirections << "\n";
                std::cout << "mTargetDirections " << mTargetDirections.size() << " : " << mTargetDirections << "\n";
                std::cout << "mStartWidths " << mStartWidths.size() << " : " << mStartWidths << "\n";
                std::cout << "mTargetWidths " << mTargetWidths.size() << " : " << mTargetWidths << "\n";
                std::cout << "mStartLengthStiffnesses " << mStartLengthStiffnesses.size() << " : " << mStartLengthStiffnesses << "\n";
                std::cout << "mTargetLengthStiffnesses " << mTargetLengthStiffnesses.size() << " : " << mTargetLengthStiffnesses << "\n";
                std::cout << "mStartDirStiffnesses " << mStartDirStiffnesses.size() << " : " << mStartDirStiffnesses << "\n";
                std::cout << "mTargetDirStiffnesses " << mTargetDirStiffnesses.size() << " : " << mTargetDirStiffnesses << "\n";
                std::cout << "mStartDampings " << mStartDampings.size() << " : " << mStartDampings << "\n";
                std::cout << "mTargetDampings " << mTargetDampings.size() << " : " << mTargetDampings << "\n";
                
            }
            else // mTargetSpringCount >= mStartSpringCount
            {
                std::cout << "mTargetSpringCount >= mStartSpringCount\n";
                
                mStartMasses.setSize(mTargetSpringCount + 1);
                mStartLengths.setSize(mTargetSpringCount);
                mStartDirections.setSize(mTargetSpringCount);
                mStartWidths.setSize(mTargetSpringCount + 1);
                mStartLengthStiffnesses.setSize(mTargetSpringCount);
                mStartDirStiffnesses.setSize(mTargetSpringCount);
                mStartDampings.setSize(mTargetSpringCount);
                
                if(mStartSpringCount > 0)
                {
                    mStartMasses[0] = springs[0]->massPoint1()->mass();
                    mStartWidths[0] = widths[0];
                }
                
                for(int sI=0; sI<mStartSpringCount; ++sI)
                {
                    mStartMasses[sI+1] = springs[sI]->massPoint2()->mass();
                    mStartWidths[sI+1] = widths[sI+1];
                    mStartLengths[sI] = springs[sI]->restLength();
                    mStartDirections[sI] = springs[sI]->restDir();
                    mStartLengthStiffnesses[sI] = springs[sI]->stiffness();
                    mStartDirStiffnesses[sI] = springs[sI]->dirStiffness();
                    mStartDampings[sI] = springs[sI]->damping();
                }
                
                for(int sI=mStartSpringCount; sI<mTargetSpringCount; ++sI)
                {
                    mStartMasses[sI+1] = mTargetMasses[sI+1];
                    mStartWidths[sI+1] = 0.0;
                    mStartLengths[sI] = 0.0001;
                    mStartDirections[sI] = mTargetDirections[sI];
                    mStartLengthStiffnesses[sI] = 0.9;
                    mStartDirStiffnesses[sI] = mTargetDirStiffnesses[sI];
                    mStartDampings[sI] = mTargetDampings[sI];

                    std::cout << "extend " << sI << " dir " << mStartDirections[sI].normalised() * mStartLengths[sI] << " mass " << mStartMasses[sI+1] << " lStiff " << mStartLengthStiffnesses[sI] << " dStiff " << mStartDirStiffnesses[sI] << " damping " << mStartDampings[sI] << " width " << mStartWidths[sI+1] << "\n";
                    
                    bodySegment->extend(mStartDirections[sI].normalised() * mStartLengths[sI], mStartMasses[sI+1], mStartLengthStiffnesses[sI], mStartDirStiffnesses[sI], mStartDampings[sI] );
                    bodySegment->setWidth(sI+1, mStartWidths[sI+1]);
                }
                
                mStartSpringCount = mTargetSpringCount;
                
                std::cout << "mStartMasses " << mStartMasses.size() << " : " << mStartMasses << "\n";
                std::cout << "mTargetMasses " << mTargetMasses.size() << " : " << mTargetMasses << "\n";
                std::cout << "mStartLengths " << mStartLengths.size() << " : " << mStartLengths << "\n";
                std::cout << "mTargetLengths " << mTargetLengths.size() << " : " << mTargetLengths << "\n";
                std::cout << "mStartDirections " << mStartDirections.size() << " : " << mStartDirections << "\n";
                std::cout << "mTargetDirections " << mTargetDirections.size() << " : " << mTargetDirections << "\n";
                std::cout << "mStartWidths " << mStartWidths.size() << " : " << mStartWidths << "\n";
                std::cout << "mTargetWidths " << mTargetWidths.size() << " : " << mTargetWidths << "\n";
                std::cout << "mStartLengthStiffnesses " << mStartLengthStiffnesses.size() << " : " << mStartLengthStiffnesses << "\n";
                std::cout << "mTargetLengthStiffnesses " << mTargetLengthStiffnesses.size() << " : " << mTargetLengthStiffnesses << "\n";
                std::cout << "mStartDirStiffnesses " << mStartDirStiffnesses.size() << " : " << mStartDirStiffnesses << "\n";
                std::cout << "mTargetDirStiffnesses " << mTargetDirStiffnesses.size() << " : " << mTargetDirStiffnesses << "\n";
                std::cout << "mStartDampings " << mStartDampings.size() << " : " << mStartDampings << "\n";
                std::cout << "mTargetDampings " << mTargetDampings.size() << " : " << mTargetDampings << "\n";
            }
            
            mStarted = true;
            mFinished = false;
            return;
        }
     
        double currentTime = base::Tools::get().milisecs();
        double scale = mDuration > 0.0 ? ( currentTime - mStartTime ) / mDuration : 1.0;
        
        std::cout << "scale " << scale << "\n";
        
        int segmentSpringCount = bodySegment->springs().size();
        
        if(segmentSpringCount != mTargetSpringCount)
        {
            mFinished = true;
            return;
        }
        
        if( scale >= 1.0 )
        {
            scale = 1.0;
            
            int targetPointCount = mTargetSpringCount + 1;
            
            for(int pI=0; pI<targetPointCount; ++pI)
            {
                bodySegment->setPointMass(pI, mTargetMasses[pI] );
                bodySegment->setWidth(pI, mTargetWidths[pI] );
            }
            
            for(int sI=0; sI<mTargetSpringCount; ++sI)
            {
                DirSpring3D* spring = bodySegment->spring( sI );
                
                spring->setRestLength(mTargetLengths[sI]);
                spring->setRestDir(mTargetDirections[sI]);
                spring->setStiffness(mTargetLengthStiffnesses[sI]);
                spring->setDirStiffness(mTargetDirStiffnesses[sI]);
                spring->setDamping(mTargetDampings[sI]);
            }
            
            if(mDelSpringCount > 0)
            {
                if(mDelSpringCount < mTargetSpringCount)
                {
                    for(int i=0; i<mDelSpringCount; ++i)
                    {
                        std::cout << "i " << i << " shorten\n";
                        
                        bodySegment->shorten();
                    }
                }
                else
                {
                    ComManager::get().deregisterSegment( mSegmentName );
                    delete bodySegment;
                }
            }
            
            mFinished = true;
        }
        else
        {
            int targetPointCount = mTargetSpringCount + 1;
            
            for(int pI=0; pI<targetPointCount; ++pI)
            {
                float mass = mStartMasses[pI] + ( mTargetMasses[pI] - mStartMasses[pI] ) * scale;
                float width = mStartWidths[pI] + ( mTargetWidths[pI] - mStartWidths[pI] ) * scale;
                
                bodySegment->setPointMass(pI, mass );
                bodySegment->setWidth(pI, width );
                
                //std::cout << "pI " << pI << " m " << mass << " w " << width << " ";
            }
            //std::cout << "\n";

            for(int sI=0; sI<mTargetSpringCount; ++sI)
            {
                DirSpring3D* spring = bodySegment->spring( sI );

                float restLength = mStartLengths[sI] + ( mTargetLengths[sI] - mStartLengths[sI] ) * scale;
                vis2::Vector3f restDir = mStartDirections[sI] + ( mTargetDirections[sI] - mStartDirections[sI] ) * scale;
                restDir.normalise();
                float stiffness = mStartLengthStiffnesses[sI] + ( mTargetLengthStiffnesses[sI] - mStartLengthStiffnesses[sI] ) * scale;
                float dirStiffness = mStartDirStiffnesses[sI] + ( mTargetDirStiffnesses[sI] - mStartDirStiffnesses[sI] ) * scale;
                float damping = mStartDampings[sI] + ( mTargetDampings[sI] - mStartDampings[sI] ) * scale;
                
                //std::cout << "sI " << sI << " rL " << restLength << " rD " << restDir << " s " << stiffness << " dS " << dirStiffness << " d " << damping << "\n";
                
                spring->setRestLength(restLength);
                spring->setRestDir(restDir.normalised());
                spring->setStiffness(stiffness);
                spring->setDirStiffness(dirStiffness);
                spring->setDamping(damping);
            }
        }
        
    }
    catch (base::Exception& e)
    {
        std::cout << e << "\n";
    }
    
    std::cout << "ChangeBodySegmentEvent::execute() end\n";
}