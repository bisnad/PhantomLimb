/** \file add_point_attraction_event.h
//  
//  Plant
//
//  Created by Daniel Bisig on 4/22/14.
//
*/

#ifndef _add_point_attraction_event_h_
#define _add_point_attraction_event_h_

#include <iostream>

#include <iso_event/iso_event.h>
#include <iso_visual2/iso_vis_math_vector.h>

namespace iso
{
    class AddPointAttractionEvent : public event::Event
    {
    public:
        AddPointAttractionEvent( const base::String& pAttractionName, const base::String& pSegmentName, unsigned int pMassPointIndex, const vis2::Vector3f& pAttractionPosition, float pAttractionForce, float pDuration = -1 );
        AddPointAttractionEvent( double pTime, const base::String& pAttractionName, const base::String& pSegmentName, unsigned int pMassPointIndex, const vis2::Vector3f& pAttractionPosition, float pAttractionForce, float pDuration = -1 );
        AddPointAttractionEvent( const AddPointAttractionEvent& pEvent );
        AddPointAttractionEvent( double pTime, const AddPointAttractionEvent& pEvent );
        virtual ~AddPointAttractionEvent();
        
        event::Event* copy() const;
        event::Event* copy( double pTime ) const;
        void execute() throw (event::EventException);
        
    protected:
        base::String mAttractionName;
        base::String mSegmentName;
        int mMassPointIndex;
        vis2::Vector3f mAttractionPosition;        
        float mStartAttractionForce;
        float mTargetAttractionForce;
        double mDuration;
        double mStartTime;
    };
    
};

#endif
