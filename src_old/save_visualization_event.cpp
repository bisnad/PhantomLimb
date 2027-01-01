/** \file save_visualization_event.cpp
*/

#include "save_visualization_event.h"
#include "serialize_tools.h"

using namespace iso;

SaveVisualizationEvent::SaveVisualizationEvent( const base::String& pFileName )
: event::Event(0.0, -1.0, event::EVENT_RELATIVE)
, mFileName( pFileName )
{
    if( mFileName.endsWith(".json") == false ) mFileName.append(".json");
    
    mFinished = false;
    mStarted = false;
}

SaveVisualizationEvent::SaveVisualizationEvent( const SaveVisualizationEvent& pEvent )
: event::Event( pEvent )
, mFileName( pEvent.mFileName )
{}

SaveVisualizationEvent::SaveVisualizationEvent( double pTime, const SaveVisualizationEvent& pEvent )
: event::Event( pTime, pEvent )
, mFileName( pEvent.mFileName )
{}

SaveVisualizationEvent::~SaveVisualizationEvent()
{}

event::Event*
SaveVisualizationEvent::copy() const
{
	return new SaveVisualizationEvent( *this );
}

event::Event*
SaveVisualizationEvent::copy( double pTime ) const
{
	return new SaveVisualizationEvent( pTime, *this );
}

void
SaveVisualizationEvent::execute() throw (event::EventException)
{
    //std::cout << "SaveVisualizationEvent::execute() begin\n";
    
    mStarted = true;
	mFinished = false;
    
    try
    {
        SerializeTools& serializeTools = SerializeTools::get();
        
        SerializeData visData = serializeTools.serializeVisualization();
        serializeTools.save(visData, mFileName);
    }
    catch( serialize::SerializeException& e)
    {
        std::cout << e << "\n";
    }
	
	mStarted = false;
	mFinished = true;
    
    //std::cout << "SaveVisualizationEvent::execute() end\n";
}

