/** \file restore_creature_event.h
*/

#ifndef _restore_creature_event_h_
#define _restore_creature_event_h_

#include <iostream>
#include <iso_event/iso_event.h>
#include <iso_visual2/iso_vis_math_vector.h>

namespace iso
{
    class RestoreCreatureEvent : public event::Event
	{
	public:
        RestoreCreatureEvent( const base::String& pCreatureName, const vis2::Vector3f& pPosition, const vis2::Vector3f& pDirection, float pScale, const base::String& pFileName );
        RestoreCreatureEvent( const RestoreCreatureEvent& pEvent );
		RestoreCreatureEvent( double pTime, const RestoreCreatureEvent& pEvent );
		virtual ~RestoreCreatureEvent();
		
		event::Event* copy() const;
		event::Event* copy( double pTime ) const;
		void execute() throw (event::EventException);
		
	protected:
        base::String mCreatureName;
        vis2::Vector3f mPosition;
        vis2::Vector3f mDirection;
        float mScale;
        base::String mFileName;
	};
};


#endif
