/** remove_point_attraction_event.h
//
//  Plant
//
//  Created by Daniel Bisig on 4/22/14.
//
*/

#ifndef _remove_point_attraction_event_h_
#define _remove_point_attraction_event_h_

#include <iostream>
#include <iso_event/iso_event.h>
#include <iso_visual2/iso_vis_math_vector.h>

namespace iso
{
    class PointAttraction;
	
    class RemovePointAttractionEvent : public event::Event
    {
    public:
        RemovePointAttractionEvent( const base::String& pAttractionName, float pDuration = -1 );
        RemovePointAttractionEvent( double pTime, const base::String& pAttractionName, float pDuration = -1 );
        RemovePointAttractionEvent( const RemovePointAttractionEvent& pEvent );
        RemovePointAttractionEvent( double pTime, const RemovePointAttractionEvent& pEvent );
        virtual ~RemovePointAttractionEvent();
        
        event::Event* copy() const;
        event::Event* copy( double pTime ) const;
        void execute() throw (event::EventException);
        
    protected:
        base::String mAttractionName;
        float mStartAttractionForce;
        double mDuration;
        double mStartTime;
    };
    
};

#endif
