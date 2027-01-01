/** \file change_point_attraction_event.h
//  
//  Plant
//
//  Created by Daniel Bisig on 4/22/14.
//
*/

#ifndef _change_point_attraction_event_h_
#define _change_point_attraction_event_h_

#include <iostream>

#include <iso_event/iso_event.h>
#include <iso_visual2/iso_vis_math_vector.h>

namespace iso
{
    class ChangePointAttractionEvent : public event::Event
    {
    public:
        ChangePointAttractionEvent( const base::String& pAttractionName, const vis2::Vector3f& pAttractionPosition, float pAttractionForce, float pDuration = -1 );
        ChangePointAttractionEvent( double pTime, const base::String& pAttractionName, const vis2::Vector3f& pAttractionPosition, float pAttractionForce, float pDuration = -1 );
        ChangePointAttractionEvent( const ChangePointAttractionEvent& pEvent );
        ChangePointAttractionEvent( double pTime, const ChangePointAttractionEvent& pEvent );
        virtual ~ChangePointAttractionEvent();
        
        event::Event* copy() const;
        event::Event* copy( double pTime ) const;
        void execute() throw (event::EventException);
        
    protected:
        base::String mAttractionName;
 
        vis2::Vector3f mStartAttractionPosition;
        vis2::Vector3f mTargetAttractionPosition;
        float mStartAttractionForce;
        float mTargetAttractionForce;
        double mDuration;
        double mStartTime;
    };
    
};

#endif
