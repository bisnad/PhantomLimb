/** \file restore_visualization_event.cpp
*/

#include "restore_visualization_event.h"
#include "serialize_tools.h"

using namespace iso;

RestoreVisualizationEvent::RestoreVisualizationEvent( const base::String& pFileName )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mFileName( pFileName )
{
    if( mFileName.endsWith(".json") == false ) mFileName.append(".json");
    
    mFinished = false;
    mStarted = false;
}

RestoreVisualizationEvent::RestoreVisualizationEvent( const RestoreVisualizationEvent& pEvent )
: event::Event( pEvent )
, mFileName( pEvent.mFileName )
{}

RestoreVisualizationEvent::RestoreVisualizationEvent( double pTime, const RestoreVisualizationEvent& pEvent )
: event::Event( pTime, pEvent )
, mFileName( pEvent.mFileName )
{}

RestoreVisualizationEvent::~RestoreVisualizationEvent()
{}

event::Event*
RestoreVisualizationEvent::copy() const
{
	return new RestoreVisualizationEvent( *this );
}

event::Event*
RestoreVisualizationEvent::copy( double pTime ) const
{
	return new RestoreVisualizationEvent( pTime, *this );
}

void
RestoreVisualizationEvent::execute() throw (event::EventException)
{
    //std::cout << "RestoreVisualizationEvent::execute() begin\n";
    
    mStarted = true;
	mFinished = false;
    
    try
    {
        SerializeTools& serializeTools = SerializeTools::get();
        
        SerializeData visData = serializeTools.restore(mFileName);
        serializeTools.deserializeVisualization(visData);
    }
    catch( serialize::SerializeException& e)
    {
        std::cout << e << "\n";
    }
	
	mStarted = false;
	mFinished = true;
    
    //std::cout << "RestoreVisualizationEvent::execute() end\n";
}