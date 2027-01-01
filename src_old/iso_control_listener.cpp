/** \file iso_control_listener.cpp
*/

#include "iso_control_listener.h"
#include "glwindow.h"
#include "glpanel.h"
#include "add_body_segment_event.h"
#include "extend_body_segment_event.h"
#include "shrink_body_segment_event.h"
#include "multi_shrink_body_segment_event.h"
#include "fracture_body_segment_event.h"
#include "append_body_segments_event.h"
#include "attach_body_segments_event.h"
#include "detach_body_segments_event.h"
#include "change_body_segment_event.h"
#include "join_body_segments_event.h"
#include "remove_body_segment_event.h"
#include "add_skeleton_attachment_event.h"
#include "remove_skeleton_attachment_event.h"
#include "add_skeleton_trace_control_event.h"
#include "remove_skeleton_trace_control_event.h"
#include "create_neuron_event.h"
#include "remove_neuron_event.h"
#include "connect_neurons_event.h"
#include "disconnect_neurons_event.h"
#include "create_dir_motor_event.h"
#include "create_length_motor_event.h"
#include "remove_motor_event.h"
#include "create_dir_sensor_event.h"
#include "create_length_sensor_event.h"
#include "remove_sensor_event.h"
#include "register_body_segment_event.h"
#include "deregister_body_segment_event.h"
#include "register_neuron_event.h"
#include "deregister_neuron_event.h"
#include "register_collisions_event.h"
#include "deregister_collisions_event.h"
#include "register_repulsions_event.h"
#include "deregister_repulsions_event.h"
#include "add_wing_event.h"
#include "remove_wing_event.h"
#include "clear_simulation_event.h"
#include "remove_creature_event.h"
#include "save_simulation_event.h"
#include "restore_simulation_event.h"
#include "save_creature_event.h"
#include "restore_creature_event.h"
#include "save_visualization_event.h"
#include "restore_visualization_event.h"
#include "add_point_attraction_event.h"
#include "change_point_attraction_event.h"
#include "remove_point_attraction_event.h"
#include "add_boundary_event.h"
#include "remove_boundary_event.h"
#include "set_boundary_contour_event.h"
#include "set_boundary_depth_event.h"
#include "set_boundary_repulsion_distance_event.h"
#include "set_boundary_repulsion_amount_event.h"
#include "add_boundary_assignment_event.h"
#include "remove_boundary_assignment_event.h"
#include "iso_com_manager.h"
#include "store_creature_data_event.h"
#include "store_creature_settings_event.h"
#include "apply_creature_settings_event.h"

using namespace iso;

ControlListener::ControlListener()
{}

ControlListener::~ControlListener()
{}

void
ControlListener::notify(const com::Message& pMessage)
{
    try
    {
        mMessage = pMessage;
        
        //std::cout << "message " << mMessage << "\n";
        
        mOSCCommand = extractCommand( mMessage );
        mOSCParameters = pMessage;
        trimToParameters( mOSCParameters );
        
        //std::cout << "eventParameters " << mMessage << "\n";
        
        const QVector< com::MessageValueGroup* >& eventParameters = mOSCParameters.valueGroups();
        
        if(mOSCCommand == "/SetSpringSimStepSize") setSpringSimStepSize(eventParameters);
        else if(mOSCCommand == "/SetSpringSimStepCount") setSpringSimStepCount(eventParameters);
        else if(mOSCCommand == "/SetDamping") setDamping(eventParameters);
        else if(mOSCCommand == "/SetGravity") setGravity(eventParameters);
        else if(mOSCCommand == "/SetViscosityScale") setViscosityScale(eventParameters);
        else if(mOSCCommand == "/SetPropulsionScale") setPropulsionScale(eventParameters);
        else if(mOSCCommand == "/SetBodySegmentSpringLength") setBodySegmentSpringLength(eventParameters);
        else if(mOSCCommand == "/SetBodySegmentSpringDir") setBodySegmentSpringDir(eventParameters);
        else if(mOSCCommand == "/SetBodySegmentSpringLengthStiffness") setBodySegmentSpringLengthStiffness(eventParameters);
        else if(mOSCCommand == "/SetBodySegmentSpringDirStiffness") setBodySegmentSpringDirStiffness(eventParameters);
        else if(mOSCCommand == "/SetBodySegmentSpringDamping") setBodySegmentSpringDamping(eventParameters);
        else if(mOSCCommand == "/SetBodySegmentPointMass") setBodySegmentPointMass(eventParameters);
        else if(mOSCCommand == "/SetBodySegmentWidth") setBodySegmentWidth(eventParameters);
        else if(mOSCCommand == "/SetBodySegmentDir") setBodySegmentDir(eventParameters);
        else if(mOSCCommand == "/AddBodySegmentDir") addBodySegmentDir(eventParameters);
        else if(mOSCCommand == "/ConfigureBodySegmentSpringLength") configureBodySegmentSpringLength(eventParameters);
        else if(mOSCCommand == "/ConfigureBodySegmentSpringLengthStiffness") configureBodySegmentSpringLengthStiffness(eventParameters);
        else if(mOSCCommand == "/ConfigureBodySegmentSpringDirStiffness") configureBodySegmentSpringDirStiffness(eventParameters);
        else if(mOSCCommand == "/ConfigureBodySegmentSpringDamping") configureBodySegmentSpringDamping(eventParameters);
        else if(mOSCCommand == "/ConfigureBodySegmentPointMass") configureBodySegmentPointMass(eventParameters);
        else if(mOSCCommand == "/ConfigureBodySegmentWidth") configureBodySegmentWidth(eventParameters);
        else if(mOSCCommand == "/ConfigureBodySegmentProperties") configureBodySegmentProperties(eventParameters);
        else if(mOSCCommand == "/AddBodySegment") addBodySegment(eventParameters);
        else if(mOSCCommand == "/ExtendBodySegment") extendBodySegment(eventParameters);
        else if(mOSCCommand == "/ShrinkBodySegment") shrinkBodySegment(eventParameters);
        else if(mOSCCommand == "/FractureBodySegment") fractureBodySegment(eventParameters);
        else if(mOSCCommand == "/AttachBodySegments") attachBodySegments(eventParameters);
        else if(mOSCCommand == "/DetachBodySegments") detachBodySegments(eventParameters);
        else if(mOSCCommand == "/AppendBodySegments") appendBodySegments(eventParameters);
        else if(mOSCCommand == "/RemoveBodySegment") removeBodySegment(eventParameters);
        else if(mOSCCommand == "/ChangeBodySegment") changeBodySegment(eventParameters);
        else if(mOSCCommand == "/SetBodySegmentPosition") setBodySegmentPosition(eventParameters);
        else if(mOSCCommand == "/SetBodySegmentDirection") setBodySegmentDirection(eventParameters);
        else if(mOSCCommand == "/SetPointPosition") setPointPosition(eventParameters);
        else if(mOSCCommand == "/ChangePointPosition") changePointPosition(eventParameters);
        else if(mOSCCommand == "/SetBodySegmentAttraction") setBodySegmentAttraction(eventParameters);
        else if(mOSCCommand == "/AddPointAttraction") addPointAttraction(eventParameters);
        else if(mOSCCommand == "/ChangePointAttraction") changePointAttraction(eventParameters);
        else if(mOSCCommand == "/RemovePointAttraction") removePointAttraction(eventParameters);
        else if(mOSCCommand == "/CreateNeuron") createNeuron(eventParameters);
        else if(mOSCCommand == "/RemoveNeuron") removeNeuron(eventParameters);
        else if(mOSCCommand == "/ConnectNeurons") connectNeurons(eventParameters);
        else if(mOSCCommand == "/DisconnectNeurons") disconnectNeurons(eventParameters);
        else if(mOSCCommand == "/SetNeuronActivity") setNeuronActivity(eventParameters);
        else if(mOSCCommand == "/AddNeuronActivity") addNeuronActivity(eventParameters);
        else if(mOSCCommand == "/SetNeuronMinActivity") setNeuronMinActivity(eventParameters);
        else if(mOSCCommand == "/SetNeuronMaxActivity") setNeuronMaxActivity(eventParameters);
        else if(mOSCCommand == "/SetNeuronGain") setNeuronGain(eventParameters);
        else if(mOSCCommand == "/SetNeuronDecay") setNeuronDecay(eventParameters);
        else if(mOSCCommand == "/SetNeuronFireThreshold") setNeuronFireThreshold(eventParameters);
        else if(mOSCCommand == "/SetNeuronFireDecay") setNeuronFireDecay(eventParameters);
        else if(mOSCCommand == "/SetNeuronRefractoryPeriod") setNeuronRefractoryPeriod(eventParameters);
        else if(mOSCCommand == "/SetNeuralConnectionScale") setNeuralConnectionScale(eventParameters);
        else if(mOSCCommand == "/SetNeuralConnectionDelay") setNeuralConnectionDelay(eventParameters);
        else if(mOSCCommand == "/CreateDirMotor") createDirMotor(eventParameters);
        else if(mOSCCommand == "/CreateLengthMotor") createLengthMotor(eventParameters);
        else if(mOSCCommand == "/RemoveMotor") removeMotor(eventParameters);
        else if(mOSCCommand == "/SetMotorDir") setMotorDir(eventParameters);
        else if(mOSCCommand == "/SetMotorLength") setMotorLength(eventParameters);
        else if(mOSCCommand == "/SetMotorEffectScale") setMotorEffectScale(eventParameters);        
        else if(mOSCCommand == "/RemoveSensor") removeMotor(eventParameters);
        else if(mOSCCommand == "/CreateDirSensor") createDirSensor(eventParameters);
        else if(mOSCCommand == "/CreateLengthSensor") createLengthSensor(eventParameters);
        else if(mOSCCommand == "/SetSensorDir") setSensorDir(eventParameters);
        else if(mOSCCommand == "/SetSensorLength") setSensorLength(eventParameters);
        else if(mOSCCommand == "/AddBoundary") addBoundary(eventParameters);
        else if(mOSCCommand == "/RemoveBoundary") removeBoundary(eventParameters);
        else if(mOSCCommand == "/SetBoundaryOuter") setBoundaryOuter(eventParameters);
        else if(mOSCCommand == "/SetBoundaryActive") setBoundaryActive(eventParameters);
        else if(mOSCCommand == "/SetBoundaryCollisionActive") setBoundaryCollisionActive(eventParameters);
        else if(mOSCCommand == "/SetBoundaryRepulsionActive") setBoundaryRepulsionActive(eventParameters);
        else if(mOSCCommand == "/SetBoundaryWrapActive") setBoundaryWrapActive(eventParameters);
        else if(mOSCCommand == "/SetBoundaryContour") setBoundaryContour(eventParameters);
        else if(mOSCCommand == "/SetBoundaryDepth") setBoundaryDepth(eventParameters);
        else if(mOSCCommand == "/SetBoundaryRepulsionDistance") setBoundaryRepulsionDistance(eventParameters);
        else if(mOSCCommand == "/SetBoundaryRepulsionAmount") setBoundaryRepulsionAmount(eventParameters);
        else if(mOSCCommand == "/AddBoundaryAssignment") addBoundaryAssignment(eventParameters);
        else if(mOSCCommand == "/RemoveBoundaryAssignment") removeBoundaryAssignment(eventParameters);
        else if(mOSCCommand == "/SetBoundaryRegionColor") setBoundaryRegionColor(eventParameters);
        else if(mOSCCommand == "/SetBoundaryRegionVisibility") setBoundaryRegionVisibility(eventParameters);
        else if(mOSCCommand == "/SetSkeletonTrackerActive") setSkeletonTrackerActive(eventParameters);
        else if(mOSCCommand == "/SetSkeletonTrackerPositionOffset") setSkeletonTrackerPositionOffset(eventParameters);
        else if(mOSCCommand == "/SetSkeletonTrackerPositionScale") setSkeletonTrackerPositionScale(eventParameters);
        else if(mOSCCommand == "/SetSkeletonXYFlipped") setSkeletonTrackerXYFlipped(eventParameters);
        else if(mOSCCommand == "/SetContourTrackerActive") setContourTrackerActive(eventParameters);
        else if(mOSCCommand == "/SetContourTrackerPositionOffset") setContourTrackerPositionOffset(eventParameters);
        else if(mOSCCommand == "/SetContourTrackerPositionScale") setContourTrackerPositionScale(eventParameters);
        else if(mOSCCommand == "/SetContourTrackerXYFlipped") setContourTrackerXYFlipped(eventParameters);
        else if(mOSCCommand == "/SetContourTrackerBoundaryOffset") setContourTrackerBoundaryOffset(eventParameters);
        else if(mOSCCommand == "/AddSkeletonAttachment") addSkeletonAttachment(eventParameters);
        else if(mOSCCommand == "/SetSkeletonAttachmentOffset") setSkeletonAttachmentOffset(eventParameters);
        else if(mOSCCommand == "/RemoveSkeletonAttachment") removeSkeletonAttachment(eventParameters);
        else if(mOSCCommand == "/AddSkeletonTraceControl") addSkeletonTraceControl(eventParameters);
        else if(mOSCCommand == "/RemoveSkeletonTraceControl") removeSkeletonTraceControl(eventParameters);
        else if(mOSCCommand == "/ClearSimulation") clearSimulation(eventParameters);
        else if(mOSCCommand == "/RemoveCreature") removeCreature(eventParameters);
        else if(mOSCCommand == "/SaveSimulation") saveSimulation(eventParameters);
        else if(mOSCCommand == "/RestoreSimulation") restoreSimulation(eventParameters);
        else if(mOSCCommand == "/SaveCreature") saveCreature(eventParameters);
        else if(mOSCCommand == "/RestoreCreature") restoreCreature(eventParameters);
        else if(mOSCCommand == "/SaveVisualization") saveVisualization(eventParameters);
        else if(mOSCCommand == "/RestoreVisualization") restoreVisualization(eventParameters);
        else if(mOSCCommand == "/RegisterBodySegment") registerBodySegment(eventParameters);
        else if(mOSCCommand == "/DeregisterBodySegment") deregisterBodySegment(eventParameters);
        else if(mOSCCommand == "/RegisterNeuron") registerNeuron(eventParameters);
        else if(mOSCCommand == "/DeregisterNeuron") deregisterNeuron(eventParameters);
        else if(mOSCCommand == "/RegisterCollisions") registerCollisions(eventParameters);
        else if(mOSCCommand == "/DeregisterCollisions") deregisterCollisions(eventParameters);
        else if(mOSCCommand == "/RegisterRepulsions") registerRepulsions(eventParameters);
        else if(mOSCCommand == "/DeregisterRepulsions") deregisterRepulsions(eventParameters);
        else if(mOSCCommand == "/ViewScale") setViewScale(eventParameters);
        else if(mOSCCommand == "/ViewTranslation") setViewTranslation(eventParameters);
        else if(mOSCCommand == "/SetBGColor") setBGColor(eventParameters);
        else if(mOSCCommand == "/SetLightPos") setLightPos(eventParameters);
        else if(mOSCCommand == "/SetLightDiffuseScale") setLightDiffuseScale(eventParameters);
        else if(mOSCCommand == "/SetLightAmbientScale") setLightAmbientScale(eventParameters);
        else if(mOSCCommand == "/SetLightSpecularScale") setLightSpecularScale(eventParameters);
        else if(mOSCCommand == "/SetLightSpecularPow") setLightSpecularPow(eventParameters);
        else if(mOSCCommand == "/HrSurfaceScale") setHrSurfaceScale(eventParameters);
        else if(mOSCCommand == "/LrSurfaceScale") setLrSurfaceScale(eventParameters);
        else if(mOSCCommand == "/HrTransWireScale") setHrTransWireScale(eventParameters);
        else if(mOSCCommand == "/LrTransWireScale") setLrTransWireScale(eventParameters);
        else if(mOSCCommand == "/HrLongWireScale") setHrLongWireScale(eventParameters);
        else if(mOSCCommand == "/LrLongWireScale") setLrLongWireScale(eventParameters);
        else if(mOSCCommand == "/BlurHrSurfaceScale") setBlurHrSurfaceScale(eventParameters);
        else if(mOSCCommand == "/BlurLrSurfaceScale") setBlurLrSurfaceScale(eventParameters);
        else if(mOSCCommand == "/BlurHrTransWireScale") setBlurHrTransWireScale(eventParameters);
        else if(mOSCCommand == "/BlurLrTransWireScale") setBlurLrTransWireScale(eventParameters);
        else if(mOSCCommand == "/BlurHrLongWireScale") setBlurHrLongWireScale(eventParameters);
        else if(mOSCCommand == "/BlurLrLongWireScale") setBlurLrLongWireScale(eventParameters);
        else if(mOSCCommand == "/FinalScale") setFinalScale(eventParameters);
        else if(mOSCCommand == "/HRLineWidthScale") setHRLineWidthScale(eventParameters);
        else if(mOSCCommand == "/LRLineWidthScale") setLRLineWidthScale(eventParameters);
        else if(mOSCCommand == "/SegmentLineWidth") setSegmentLineWidth(eventParameters);
        else if(mOSCCommand == "/SegmentWidthScale") setSegmentWidthScale(eventParameters);
        else if(mOSCCommand == "/SegmentColor") setSegmentColor(eventParameters);
        else if(mOSCCommand == "/SegmentTextureOffset") setSegmentTextureOffset(eventParameters);
        else if(mOSCCommand == "/SegmentTextureScale") setSegmentTextureScale(eventParameters);
        else if(mOSCCommand == "/SegmentTextureColorScale") setSegmentTextureColorScale(eventParameters);
        else if(mOSCCommand == "/SegmentTextureAlphaScale") setSegmentTextureAlphaScale(eventParameters);
        else if(mOSCCommand == "/SetSegmentImageIndex") setSegmentImageIndex(eventParameters);
        else if(mOSCCommand == "/AddWing") addWing(eventParameters);
        else if(mOSCCommand == "/RemoveWing") removeWing(eventParameters);
        else if(mOSCCommand == "/WingLineWidth") setWingLineWidth(eventParameters);
        else if(mOSCCommand == "/WingColor") setWingColor(eventParameters);
        else if(mOSCCommand == "/WingTextureOffset") setWingTextureOffset(eventParameters);
        else if(mOSCCommand == "/WingTextureScale") setWingTextureScale(eventParameters);
        else if(mOSCCommand == "/WingTextureColorScale") setWingTextureColorScale(eventParameters);
        else if(mOSCCommand == "/WingTextureAlphaScale") setWingTextureAlphaScale(eventParameters);
        else if(mOSCCommand == "/SetWingImageIndex") setWingImageIndex(eventParameters);
        else if(mOSCCommand == "/ToggleRenderSkeletons") toggleRenderSkeletons(eventParameters);
        else if(mOSCCommand == "/ToggleRenderBoundaries") toggleRenderBoundaries(eventParameters);
        else if(mOSCCommand == "/SetVisPerspective") setVisPerspective(eventParameters);
        else if(mOSCCommand == "/SetVisTranslation") setVisTranslation(eventParameters);
        else if(mOSCCommand == "/SetVisOrientation") setVisOrientation(eventParameters);
        else if(mOSCCommand == "/StoreCreatureData") storeCreatureData(eventParameters);
        else if(mOSCCommand == "/StoreCreatureSettings") storeCreatureSettings(eventParameters);
        else if(mOSCCommand == "/ApplyCreatureSettings") applyCreatureSettings(eventParameters);
        
        //else if(mOSCCommand == "/ToggleRenderCollisionContours") toggleRenderCollisionContours(eventParameters);
    }
    catch (com::ComException& e)
    {
        std::cout << e << "\n";
    }
}

base::String
ControlListener::extractCommand( const com::Message& pMessage ) throw (com::ComException)
{
    const QVector< com::MessageValueGroup* >& valueGroups = pMessage.valueGroups();
    unsigned int valueGroupCount = valueGroups.size();
    
    if(valueGroupCount == 0 || valueGroups[0]->checkValues<char>() == false ) throw(com::ComException( "ERR_OSC", base::String("Message Doesn't Conform to OSC Command Format"), __FILE__, __FUNCTION__, __LINE__ ));
    
    return base::String( valueGroups[0]->values<char>() );
}

void
ControlListener::trimToParameters( com::Message& pMessage ) throw (com::ComException)
{
	const QVector< com::MessageValueGroup* >& valueGroups = pMessage.valueGroups();
	int valueGroupCount = valueGroups.size();
	
	if( valueGroupCount == 0 || valueGroups[0]->checkValues<char>() == false ) throw(com::ComException( "ERR_OSC", base::String("Command Missing At Beginning of Message"), __FILE__, __FUNCTION__, __LINE__ ));
	
	pMessage.removeValues(0); // remove command part from message
	
	if( valueGroupCount == 1 ) return;
	
	//std::cout << "valueGroupCount " << valueGroupCount << "\n";
	
	for( int vGI = valueGroupCount - 2; vGI >= 0; --vGI )
	{
		//std::cout << "vGI " << vGI << "\n";
		
		if( valueGroups[vGI]->checkValues<char>() == true )
		{
			base::String candidateDelimiter = valueGroups[vGI]->values<char>();
			if( candidateDelimiter.contains(',') || candidateDelimiter.contains('[') || candidateDelimiter.contains(']') ) pMessage.removeValues( vGI );
		}
	}
}

bool
ControlListener::matchParameters( const QVector< com::MessageValueGroup* >& pParameters, const base::String& pTypeArray )
{
	unsigned int typeArraySize = pTypeArray.size();
    
	if( typeArraySize != pParameters.size() ) return false;
	
	const char* typeArray = pTypeArray.toStdString().c_str();
	
	for(unsigned int tI=0; tI < typeArraySize; ++tI)
	{
		if(typeArray[tI] == 's' && pParameters[tI]->checkValues<char>() == false ) return false;
		else if(typeArray[tI] == 'i' && pParameters[tI]->checkValues<int>() == false ) return false;
		else if(typeArray[tI] == 'f' && pParameters[tI]->checkValues<float>() == false ) return false;
	}
	
	return true;
}

base::String
ControlListener::stringPar( com::MessageValueGroup* pParameter ) throw (com::ComException)
{
	try
	{
		return base::String( pParameter->values<char>() );
	}
	catch(com::ComException& e)
	{
		throw;
	}
}

int
ControlListener::intPar( com::MessageValueGroup* pParameter ) throw (com::ComException)
{
	try
	{
		return ( pParameter->values<int>() )[0];
	}
	catch(com::ComException& e)
	{
		throw;
	}
}

vis2::Arrayi
ControlListener::intArrayPar( com::MessageValueGroup* pParameter ) throw (com::ComException)
{
	try
	{
		return vis2::Arrayi( pParameter->valueCount(), pParameter->values<int>() );
	}
	catch(com::ComException& e)
	{
		throw;
	}
}

float
ControlListener::floatPar( com::MessageValueGroup* pParameter ) throw (com::ComException)
{
	try
	{
		return ( pParameter->values<float>() )[0];
	}
	catch(com::ComException& e)
	{
		throw;
	}
}

vis2::Arrayf
ControlListener::floatArrayPar( com::MessageValueGroup* pParameter ) throw (com::ComException)
{
	try
	{
//        std::cout << "float array ";
//        for(int i=0; i<pParameter->valueCount(); ++i ) { std::cout << pParameter->values<float>()[i] << " "; }
//        std::cout << "\n";
        
		return vis2::Arrayf( pParameter->valueCount(), pParameter->values<float>() );
	}
	catch(com::ComException& e)
	{
		throw;
	}
}

bool
ControlListener::boolPar( com::MessageValueGroup* pParameter ) throw (com::ComException)
{
	try
	{
		return static_cast<bool>( ( pParameter->values<int>() )[0] );
	}
	catch(com::ComException& e)
	{
		throw;
	}
}

void
ControlListener::setSpringSimStepSize( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "f") && pParameters[0]->valueCount() == 1 ) // step size
    {
        float stepSize = floatPar( pParameters[0] );
        
        BodySimulation::get().setSpringSimStepSize(stepSize);
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Spring Sim Step Size"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setSpringSimStepCount( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "i") && pParameters[0]->valueCount() == 1 ) // step count
    {
        unsigned int stepCount = intPar( pParameters[0] );
        
        BodySimulation::get().setSpringSimStepCount(stepCount);
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Spring Sim Step Count"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setDamping( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "f") && pParameters[0]->valueCount() == 1 ) // dampoing
    {
        float damping = floatPar( pParameters[0] );
        
        SpringSimulation3D::get().setDamping( damping );
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Damping"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setGravity( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "f") && pParameters[0]->valueCount() == 3 ) // gravity
    {
        vis2::Arrayf gravity = floatArrayPar( pParameters[0] );
        
        SpringSimulation3D::get().setGravity( vis2::Vector3f( gravity[0], gravity[1], gravity[2] ) );
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Gravity"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setViscosityScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "f") && pParameters[0]->valueCount() == 1 ) // viscosity scale
    {
        float viscosityScale = floatPar( pParameters[0] );
        
        SpringSimulation3D::get().setViscosityScale( viscosityScale );
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Viscosity Scale"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setPropulsionScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "f") && pParameters[0]->valueCount() == 1 ) // propulsion scale
    {
        float propulsionScale = floatPar( pParameters[0] );
        
        SpringSimulation3D::get().setPropulsionScale( propulsionScale );
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Propulsion Scale"), __FILE__, __FUNCTION__, __LINE__ ));
}


void
ControlListener::setBodySegmentPointMass( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "iif") && pParameters[0]->valueCount() == 1 && pParameters[1]->valueCount() == 1 && pParameters[2]->valueCount() == 1 ) // segment index, point index, pointMass
    {
        int segmentIndex = intPar( pParameters[0] );
        int pointIndex = intPar( pParameters[1] );
        float pointMass = floatPar( pParameters[2] );
        
        BodySimulation& bodySimulation = BodySimulation::get();
        QVector< BodySegment* >& bodySegments = bodySimulation.bodySegments();
        int bodySegmentCount = bodySegments.size();
        
        if( segmentIndex >= 0 && segmentIndex < bodySegmentCount ) bodySegments[segmentIndex]->setPointMass(pointIndex, pointMass);
        else if( segmentIndex < 0 ) for(int sI=0; sI<bodySegmentCount; ++sI) bodySegments[sI]->setPointMass(pointIndex, pointMass);
    }
    else if( matchParameters( pParameters, "sif") && pParameters[1]->valueCount() == 1 && pParameters[2]->valueCount() == 1 ) // segment name, point index, pointMass
    {
        base::String segmentName = stringPar( pParameters[0] );
        int pointIndex = intPar( pParameters[1] );
        float pointMass = floatPar( pParameters[2] );
        
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments(segmentName);
            int bodySegmentCount = bodySegments.size();
            
            for(int sI=0; sI<bodySegmentCount; ++sI) bodySegments[sI]->setPointMass(pointIndex, pointMass);
        }
        else
        {
            BodySegment* bodySegment = BodySimulation::get().bodySegment(segmentName);
            
            if( bodySegment != NULL ) bodySegment->setPointMass(pointIndex, pointMass);
        }
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Body Segment Point Mass"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setBodySegmentSpringLength( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "iif") && pParameters[0]->valueCount() == 1 && pParameters[1]->valueCount() == 1 && pParameters[2]->valueCount() == 1 ) // segment index, spring index, spring length
    {
        int segmentIndex = intPar( pParameters[0] );
        int springIndex = intPar( pParameters[1] );
        float springLength = floatPar( pParameters[2] );
        
        BodySimulation& bodySimulation = BodySimulation::get();
        QVector< BodySegment* >& bodySegments = bodySimulation.bodySegments();
        int bodySegmentCount = bodySegments.size();
        
        if( segmentIndex >= 0 && segmentIndex < bodySegmentCount ) bodySegments[segmentIndex]->setSpringLength(springIndex, springLength);
        else if( segmentIndex < 0 ) for(int sI=0; sI<bodySegmentCount; ++sI) bodySegments[sI]->setSpringLength(springIndex, springLength);
    }
    else if( matchParameters( pParameters, "sif") && pParameters[1]->valueCount() == 1 && pParameters[2]->valueCount() == 1 ) // segment name, spring index, spring length
    {
        base::String segmentName = stringPar( pParameters[0] );
        int springIndex = intPar( pParameters[1] );
        float springLength = floatPar( pParameters[2] );
        
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments(segmentName);
            int bodySegmentCount = bodySegments.size();
            
            for(int sI=0; sI<bodySegmentCount; ++sI) bodySegments[sI]->setSpringLength(springIndex, springLength);
        }
        else
        {
            BodySegment* bodySegment = BodySimulation::get().bodySegment(segmentName);
            
            if( bodySegment != NULL ) bodySegment->setSpringLength(springIndex, springLength);
        }
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Body Segment Spring Length"), __FILE__, __FUNCTION__, __LINE__ ));
}


void
ControlListener::setBodySegmentSpringDir( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "iif") && pParameters[0]->valueCount() == 1 && pParameters[1]->valueCount() == 1 && pParameters[2]->valueCount() == 3 ) // segment index, spring index, spring dir
    {
        int segmentIndex = intPar( pParameters[0] );
        int springIndex = intPar( pParameters[1] );
        vis2::Arrayf springDir = floatArrayPar( pParameters[2] );
        
        BodySimulation& bodySimulation = BodySimulation::get();
        QVector< BodySegment* >& bodySegments = bodySimulation.bodySegments();
        int bodySegmentCount = bodySegments.size();
        
        if( segmentIndex >= 0 && segmentIndex < bodySegmentCount ) bodySegments[segmentIndex]->setDir(springIndex, vis2::Vector3f( springDir.m[0], springDir.m[1], springDir.m[2]));
        else if( segmentIndex < 0 ) for(int sI=0; sI<bodySegmentCount; ++sI) bodySegments[sI]->setDir(springIndex, vis2::Vector3f( springDir.m[0], springDir.m[1], springDir.m[2]));
    }
    else if( matchParameters( pParameters, "sif") && pParameters[1]->valueCount() == 1 && pParameters[2]->valueCount() == 3 ) // segment name, spring index, spring dir
    {
        base::String segmentName = stringPar( pParameters[0] );
        int springIndex = intPar( pParameters[1] );
        vis2::Arrayf springDir = floatArrayPar( pParameters[2] );
        
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments(segmentName);
            int bodySegmentCount = bodySegments.size();
            
            for(int sI=0; sI<bodySegmentCount; ++sI)
            {
                //std::cout << "segment " << bodySegments[sI]->name().toStdString() << " dir " << springDir << "\n";
                
                bodySegments[sI]->setDir(springIndex, vis2::Vector3f( springDir.m[0], springDir.m[1], springDir.m[2]));
            }
        }
        else
        {
            BodySegment* bodySegment = BodySimulation::get().bodySegment(segmentName);
            
            if( bodySegment != NULL ) bodySegment->setDir(springIndex, vis2::Vector3f( springDir.m[0], springDir.m[1], springDir.m[2]));

        }
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Body Segment Spring Dir"), __FILE__, __FUNCTION__, __LINE__ ));
}



void
ControlListener::setBodySegmentSpringLengthStiffness( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "iif") && pParameters[0]->valueCount() == 1 && pParameters[1]->valueCount() == 1 && pParameters[2]->valueCount() == 1 ) // segment index, spring index, spring length stiffness
    {
        int segmentIndex = intPar( pParameters[0] );
        int springIndex = intPar( pParameters[1] );
        float springLengthStiffness = floatPar( pParameters[2] );
        
        BodySimulation& bodySimulation = BodySimulation::get();
        QVector< BodySegment* >& bodySegments = bodySimulation.bodySegments();
        int bodySegmentCount = bodySegments.size();
        
        if( segmentIndex >= 0 && segmentIndex < bodySegmentCount ) bodySegments[segmentIndex]->setSpringLengthStiffness(springIndex, springLengthStiffness);
        else if( segmentIndex < 0 ) for(int sI=0; sI<bodySegmentCount; ++sI) bodySegments[sI]->setSpringLengthStiffness(springIndex, springLengthStiffness);
    }
    else if( matchParameters( pParameters, "sif") && pParameters[1]->valueCount() == 1 && pParameters[2]->valueCount() == 1 ) // segment name, spring index, spring length stiffness
    {
        base::String segmentName = stringPar( pParameters[0] );
        int springIndex = intPar( pParameters[1] );
        float springLengthStiffness = floatPar( pParameters[2] );
        
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments(segmentName);
            int bodySegmentCount = bodySegments.size();
            
            for(int sI=0; sI<bodySegmentCount; ++sI) bodySegments[sI]->setSpringLengthStiffness(springIndex, springLengthStiffness);
        }
        else
        {
            BodySegment* bodySegment = BodySimulation::get().bodySegment(segmentName);
            
            if( bodySegment != NULL ) bodySegment->setSpringLengthStiffness(springIndex, springLengthStiffness);
        }
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Body Segment Spring Length Stiffness"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setBodySegmentSpringDirStiffness( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "iif") && pParameters[0]->valueCount() == 1 && pParameters[1]->valueCount() == 1 && pParameters[2]->valueCount() == 1 ) // segment index, spring index, spring angle stiffness
    {
        int segmentIndex = intPar( pParameters[0] );
        int springIndex = intPar( pParameters[1] );
        float springDirStiffness = floatPar( pParameters[2] );
        
        BodySimulation& bodySimulation = BodySimulation::get();
        QVector< BodySegment* >& bodySegments = bodySimulation.bodySegments();
        int bodySegmentCount = bodySegments.size();
        
        if( segmentIndex >= 0 && segmentIndex < bodySegmentCount ) bodySegments[segmentIndex]->setSpringDirStiffness(springIndex, springDirStiffness);
        else if( segmentIndex < 0 ) for(int sI=0; sI<bodySegmentCount; ++sI) bodySegments[sI]->setSpringDirStiffness(springIndex, springDirStiffness);
    }
    else if( matchParameters( pParameters, "sif") && pParameters[1]->valueCount() == 1 && pParameters[2]->valueCount() == 1 ) // segment name, spring index, spring angle stiffness
    {
        base::String segmentName = stringPar( pParameters[0] );
        int springIndex = intPar( pParameters[1] );
        float springDirStiffness = floatPar( pParameters[2] );
        
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments(segmentName);
            int bodySegmentCount = bodySegments.size();
            
            for(int sI=0; sI<bodySegmentCount; ++sI) bodySegments[sI]->setSpringDirStiffness(springIndex, springDirStiffness);
        }
        else
        {
            BodySegment* bodySegment = BodySimulation::get().bodySegment(segmentName);
            
            if( bodySegment != NULL ) bodySegment->setSpringDirStiffness(springIndex, springDirStiffness);
        }
    }
    
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Body Segment Spring Dir Stiffness"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setBodySegmentSpringDamping( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "iif") && pParameters[0]->valueCount() == 1 && pParameters[1]->valueCount() == 1 && pParameters[2]->valueCount() == 1 ) // segment index, spring index, spring damping
    {
        int segmentIndex = intPar( pParameters[0] );
        int springIndex = intPar( pParameters[1] );
        float springDamping = floatPar( pParameters[2] );
        
        BodySimulation& bodySimulation = BodySimulation::get();
        QVector< BodySegment* >& bodySegments = bodySimulation.bodySegments();
        int bodySegmentCount = bodySegments.size();
        
        if( segmentIndex >= 0 && segmentIndex < bodySegmentCount ) bodySegments[segmentIndex]->setSpringDamping(springIndex, springDamping);
        else if( segmentIndex < 0 ) for(int sI=0; sI<bodySegmentCount; ++sI) bodySegments[sI]->setSpringDamping(springIndex, springDamping);
    }
    else if( matchParameters( pParameters, "sif") && pParameters[1]->valueCount() == 1 && pParameters[2]->valueCount() == 1 ) // segment name, spring index, spring damping
    {
        base::String segmentName = stringPar( pParameters[0] );
        int springIndex = intPar( pParameters[1] );
        float springDamping = floatPar( pParameters[2] );
        
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments(segmentName);
            int bodySegmentCount = bodySegments.size();
            
            for(int sI=0; sI<bodySegmentCount; ++sI) bodySegments[sI]->setSpringDamping(springIndex, springDamping);
        }
        else
        {
            BodySegment* bodySegment = BodySimulation::get().bodySegment(segmentName);
            
            if( bodySegment != NULL ) bodySegment->setSpringDamping(springIndex, springDamping);
        }
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Body Segment Spring Damping"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setBodySegmentWidth( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "iif") && pParameters[0]->valueCount() == 1 && pParameters[1]->valueCount() == 1 && pParameters[2]->valueCount() == 1 ) // segment index, width index, width
    {
        int segmentIndex = intPar( pParameters[0] );
        int widthIndex = intPar( pParameters[1] );
        float width = floatPar( pParameters[2] );
        
        BodySimulation& bodySimulation = BodySimulation::get();
        QVector< BodySegment* >& bodySegments = bodySimulation.bodySegments();
        int bodySegmentCount = bodySegments.size();
        
        if( segmentIndex >= 0 && segmentIndex < bodySegmentCount ) bodySegments[segmentIndex]->setWidth(widthIndex, width);
        else if( segmentIndex < 0 ) for(int sI=0; sI<bodySegmentCount; ++sI) bodySegments[sI]->setWidth(widthIndex, width);
    }
    else if( matchParameters( pParameters, "sif") && pParameters[1]->valueCount() == 1 && pParameters[2]->valueCount() == 1 ) // segment name, width index, width
    {
        base::String segmentName = stringPar( pParameters[0] );
        int widthIndex = intPar( pParameters[1] );
        float width = floatPar( pParameters[2] );
        
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments(segmentName);
            int bodySegmentCount = bodySegments.size();
            
            for(int sI=0; sI<bodySegmentCount; ++sI) bodySegments[sI]->setWidth(widthIndex, width);
        }
        else
        {
            BodySegment* bodySegment = BodySimulation::get().bodySegment(segmentName);
            
            if( bodySegment != NULL ) bodySegment->setWidth(widthIndex, width);
        }
    }
    else if( matchParameters( pParameters, "sf") ) // segment name, width profile
    {
        base::String segmentName = stringPar( pParameters[0] );
        vis2::Arrayf widthProfile = floatArrayPar( pParameters[1] );
        
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments(segmentName);
            int bodySegmentCount = bodySegments.size();
            
            for(int sI=0; sI<bodySegmentCount; ++sI) bodySegments[sI]->setWidthProfile(widthProfile);
        }
        else
        {
            BodySegment* bodySegment = BodySimulation::get().bodySegment(segmentName);
            
            if( bodySegment != NULL ) bodySegment->setWidthProfile(widthProfile);
        }
    }

    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Body Segment Width"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setBodySegmentDir( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "iif") && pParameters[0]->valueCount() == 1 && pParameters[1]->valueCount() == 1 && pParameters[2]->valueCount() == 3 ) // segment index, spring index, dir
    {
        int segmentIndex = intPar( pParameters[0] );
        int springIndex = intPar( pParameters[1] );
        vis2::Array<float> springDirArray = floatArrayPar( pParameters[2] );
        vis2::Vector3f spingDir( springDirArray.m[0], springDirArray.m[1], springDirArray.m[2] );
        
        BodySimulation& bodySimulation = BodySimulation::get();
        QVector< BodySegment* >& bodySegments = bodySimulation.bodySegments();
        int bodySegmentCount = bodySegments.size();
        
        if( segmentIndex >= 0 && segmentIndex < bodySegmentCount ) bodySegments[segmentIndex]->setDir(springIndex, spingDir);
        else if( segmentIndex < 0 ) for(int sI=0; sI<bodySegmentCount; ++sI) bodySegments[sI]->setDir(springIndex, spingDir);
    }
    else if( matchParameters( pParameters, "sif") && pParameters[1]->valueCount() == 1 && pParameters[2]->valueCount() == 3 ) // segment name, spring index, dir
    {
        base::String segmentName = stringPar( pParameters[0] );
        int springIndex = intPar( pParameters[1] );
        vis2::Array<float> springDirArray = floatArrayPar( pParameters[2] );
        vis2::Vector3f spingDir( springDirArray.m[0], springDirArray.m[1], springDirArray.m[2] );
        
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments(segmentName);
            int bodySegmentCount = bodySegments.size();
            
            for(int sI=0; sI<bodySegmentCount; ++sI) bodySegments[sI]->setDir(springIndex, spingDir);
        }
        else
        {
            BodySegment* bodySegment = BodySimulation::get().bodySegment(segmentName);
            
            if( bodySegment != NULL ) bodySegment->setDir(springIndex, spingDir);
        }
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Body Segment Dir"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::addBodySegmentDir( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "iif") && pParameters[0]->valueCount() == 1 && pParameters[1]->valueCount() == 1 && pParameters[2]->valueCount() == 3 ) // segment index, spring index, dir
    {
        int segmentIndex = intPar( pParameters[0] );
        int springIndex = intPar( pParameters[1] );
        vis2::Array<float> springDirArray = floatArrayPar( pParameters[2] );
        vis2::Vector3f spingDir( springDirArray.m[0], springDirArray.m[1], springDirArray.m[2] );
        
        BodySimulation& bodySimulation = BodySimulation::get();
        QVector< BodySegment* >& bodySegments = bodySimulation.bodySegments();
        int bodySegmentCount = bodySegments.size();
        
        if( segmentIndex >= 0 && segmentIndex < bodySegmentCount ) bodySegments[segmentIndex]->addDir(springIndex, spingDir);
        else if( segmentIndex < 0 ) for(int sI=0; sI<bodySegmentCount; ++sI) bodySegments[sI]->addDir(springIndex, spingDir);
    }
    else if( matchParameters( pParameters, "sif") && pParameters[1]->valueCount() == 1 && pParameters[2]->valueCount() == 3 ) // segment name, spring index, dir
    {
        base::String segmentName = stringPar( pParameters[0] );
        int springIndex = intPar( pParameters[1] );
        vis2::Array<float> springDirArray = floatArrayPar( pParameters[2] );
        vis2::Vector3f spingDir( springDirArray.m[0], springDirArray.m[1], springDirArray.m[2] );
        
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments(segmentName);
            int bodySegmentCount = bodySegments.size();
            
            for(int sI=0; sI<bodySegmentCount; ++sI) bodySegments[sI]->addDir(springIndex, spingDir);
        }
        else
        {
            BodySegment* bodySegment = BodySimulation::get().bodySegment(segmentName);
            
            if( bodySegment != NULL ) bodySegment->addDir(springIndex, spingDir);
        }
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Add Body Segment Dir"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::configureBodySegmentPointMass( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "if") && pParameters[0]->valueCount() == 1 && pParameters[1]->valueCount() == 1 ) // segment index, pointMass
    {
        int segmentIndex = intPar( pParameters[0] );
        float pointMass = floatPar( pParameters[1] );
        
        BodySimulation& bodySimulation = BodySimulation::get();
        QVector< BodySegment* >& bodySegments = bodySimulation.bodySegments();
        int bodySegmentCount = bodySegments.size();
        
        if( segmentIndex >= 0 && segmentIndex < bodySegmentCount )
        {
            bodySegments[segmentIndex]->setPointMass(pointMass);
        }
        else if( segmentIndex < 0 )
        {
            for(int sI=0; sI<bodySegmentCount; ++sI) bodySegments[sI]->setPointMass(pointMass);
            BodySegment::configurePointMass(pointMass);
        }
    }
    else if( matchParameters( pParameters, "sf") && pParameters[1]->valueCount() == 1 ) // segment name, pointMass
    {
        base::String segmentName = stringPar( pParameters[0] );
        float pointMass = floatPar( pParameters[1] );
        
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments(segmentName);
            int bodySegmentCount = bodySegments.size();
            
            for(int sI=0; sI<bodySegmentCount; ++sI) bodySegments[sI]->setPointMass(pointMass);
        }
        else
        {
            BodySegment* bodySegment = BodySimulation::get().bodySegment(segmentName);
            
            if( bodySegment != NULL ) bodySegment->setPointMass(pointMass);
        }
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Configure Body Segment Point Mass"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::configureBodySegmentSpringLength( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "if") && pParameters[0]->valueCount() == 1 && pParameters[1]->valueCount() == 1 ) // segment index, springLength
    {
        int segmentIndex = intPar( pParameters[0] );
        float springLength = floatPar( pParameters[1] );
        
        BodySimulation& bodySimulation = BodySimulation::get();
        QVector< BodySegment* >& bodySegments = bodySimulation.bodySegments();
        int bodySegmentCount = bodySegments.size();
        
        if( segmentIndex >= 0 && segmentIndex < bodySegmentCount )
        {
            bodySegments[segmentIndex]->setSpringLength(springLength);
        }
        else if( segmentIndex < 0 )
        {
            for(int sI=0; sI<bodySegmentCount; ++sI) bodySegments[sI]->setSpringLength(springLength);
            BodySegment::configureSpringLength(springLength);
        }
    }
    else if( matchParameters( pParameters, "sf") && pParameters[1]->valueCount() == 1 ) // segment name, springLength
    {
        base::String segmentName = stringPar( pParameters[0] );
        float springLength = floatPar( pParameters[1] );
        
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments(segmentName);
            int bodySegmentCount = bodySegments.size();
            
            for(int sI=0; sI<bodySegmentCount; ++sI) bodySegments[sI]->setSpringLength(springLength);
        }
        else
        {
            BodySegment* bodySegment = BodySimulation::get().bodySegment(segmentName);
            
            if( bodySegment != NULL ) bodySegment->setSpringLength(springLength);
        }
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Configure Body Segment Spring Length"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::configureBodySegmentSpringLengthStiffness( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "if") && pParameters[0]->valueCount() == 1 && pParameters[1]->valueCount() == 1 ) // segment index, springLengthStiffness
    {
        int segmentIndex = intPar( pParameters[0] );
        float springLengthStiffness = floatPar( pParameters[1] );
        
        BodySimulation& bodySimulation = BodySimulation::get();
        QVector< BodySegment* >& bodySegments = bodySimulation.bodySegments();
        int bodySegmentCount = bodySegments.size();
        
        if( segmentIndex >= 0 && segmentIndex < bodySegmentCount )
        {
            bodySegments[segmentIndex]->setSpringLengthStiffness(springLengthStiffness);
        }
        else if( segmentIndex < 0 )
        {
            for(int sI=0; sI<bodySegmentCount; ++sI) bodySegments[sI]->setSpringLengthStiffness(springLengthStiffness);
            BodySegment::configureSpringLengthStiffness(springLengthStiffness);
        }
    }
    else if( matchParameters( pParameters, "sf") && pParameters[1]->valueCount() == 1 ) // segment index, springLengthStiffness
    {
        base::String segmentName = stringPar( pParameters[0] );
        float springLengthStiffness = floatPar( pParameters[1] );
        
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments(segmentName);
            int bodySegmentCount = bodySegments.size();
            
            for(int sI=0; sI<bodySegmentCount; ++sI) bodySegments[sI]->setSpringLengthStiffness(springLengthStiffness);
        }
        else
        {
            BodySegment* bodySegment = BodySimulation::get().bodySegment(segmentName);
            
            if( bodySegment != NULL ) bodySegment->setSpringLengthStiffness(springLengthStiffness);
        }
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Configure Body Segment Spring Length Stiffness"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::configureBodySegmentSpringDirStiffness( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "if") && pParameters[0]->valueCount() == 1 && pParameters[1]->valueCount() == 1 ) // segment index, springDirStiffness
    {
        int segmentIndex = intPar( pParameters[0] );
        float springDirStiffness = floatPar( pParameters[1] );
        
        BodySimulation& bodySimulation = BodySimulation::get();
        QVector< BodySegment* >& bodySegments = bodySimulation.bodySegments();
        int bodySegmentCount = bodySegments.size();
        
        if( segmentIndex >= 0 && segmentIndex < bodySegmentCount )
        {
            bodySegments[segmentIndex]->setSpringDirStiffness(springDirStiffness);
        }
        else if( segmentIndex < 0 )
        {
            for(int sI=0; sI<bodySegmentCount; ++sI) bodySegments[sI]->setSpringDirStiffness(springDirStiffness);
            BodySegment::configureSpringDirStiffness(springDirStiffness);
        }
    }
    else if( matchParameters( pParameters, "sf") && pParameters[1]->valueCount() == 1 ) // segment name, springAngleStiffness
    {
        base::String segmentName = stringPar( pParameters[0] );
        float springDirStiffness = floatPar( pParameters[1] );
        
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments(segmentName);
            int bodySegmentCount = bodySegments.size();
            
            for(int sI=0; sI<bodySegmentCount; ++sI) bodySegments[sI]->setSpringDirStiffness(springDirStiffness);
        }
        else
        {
            BodySegment* bodySegment = BodySimulation::get().bodySegment(segmentName);
            
            if( bodySegment != NULL ) bodySegment->setSpringDirStiffness(springDirStiffness);
        }
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Configure Body Segment Spring Dir Stiffness"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::configureBodySegmentSpringDamping( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "if") && pParameters[0]->valueCount() == 1 && pParameters[1]->valueCount() == 1 ) // segment index, springDamping
    {
        int segmentIndex = intPar( pParameters[0] );
        float springDamping = floatPar( pParameters[1] );
        
        BodySimulation& bodySimulation = BodySimulation::get();
        QVector< BodySegment* >& bodySegments = bodySimulation.bodySegments();
        int bodySegmentCount = bodySegments.size();
        
        if( segmentIndex >= 0 && segmentIndex < bodySegmentCount )
        {
            bodySegments[segmentIndex]->setSpringDamping(springDamping);
        }
        else if( segmentIndex < 0 )
        {
            for(int sI=0; sI<bodySegmentCount; ++sI) bodySegments[sI]->setSpringDamping(springDamping);
            BodySegment::configureSpringDamping(springDamping);
        }
    }
    else if( matchParameters( pParameters, "sf") && pParameters[1]->valueCount() == 1 ) // segment name, springDamping
    {
        base::String segmentName = stringPar( pParameters[0] );
        float springDamping = floatPar( pParameters[1] );
        
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments(segmentName);
            int bodySegmentCount = bodySegments.size();
            
            for(int sI=0; sI<bodySegmentCount; ++sI) bodySegments[sI]->setSpringDamping(springDamping);
        }
        else
        {
            BodySegment* bodySegment = BodySimulation::get().bodySegment(segmentName);
            
            if( bodySegment != NULL ) bodySegment->setSpringDamping(springDamping);
        }
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Configure Body Segment Spring Damping"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::configureBodySegmentWidth( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "if") && pParameters[0]->valueCount() == 1 && pParameters[1]->valueCount() == 1 ) // segment index, width
    {
        int segmentIndex = intPar( pParameters[0] );
        float width = floatPar( pParameters[1] );
        
        BodySimulation& bodySimulation = BodySimulation::get();
        QVector< BodySegment* >& bodySegments = bodySimulation.bodySegments();
        int bodySegmentCount = bodySegments.size();
        
        if( segmentIndex >= 0 && segmentIndex < bodySegmentCount )
        {
            bodySegments[segmentIndex]->setWidth(width);
        }
        else if( segmentIndex < 0 )
        {
            for(int sI=0; sI<bodySegmentCount; ++sI) bodySegments[sI]->setWidth(width);
            BodySegment::configureWidth(width);
        }
    }
    else if( matchParameters( pParameters, "sf") && pParameters[1]->valueCount() == 1 ) // segment name, width
    {
        base::String segmentName = stringPar( pParameters[0] );
        float width = floatPar( pParameters[1] );
        
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments(segmentName);
            int bodySegmentCount = bodySegments.size();
            
            for(int sI=0; sI<bodySegmentCount; ++sI) bodySegments[sI]->setWidth(width);
        }
        else
        {
            BodySegment* bodySegment = BodySimulation::get().bodySegment(segmentName);
            
            if( bodySegment != NULL ) bodySegment->setWidth(width);
        }
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Configure Body Segment Width"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::configureBodySegmentProperties( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "iffffff") && pParameters[0]->valueCount() == 1 && pParameters[1]->valueCount() == 1 && pParameters[2]->valueCount() == 1 && pParameters[3]->valueCount() == 1 && pParameters[4]->valueCount() == 1 && pParameters[5]->valueCount() == 1 && pParameters[6]->valueCount() == 1  ) // segment index, pointMass, springLength, springLengthStiffness, springDirStiffness, springDamping, width
    {
        int segmentIndex = intPar( pParameters[0] );
        float pointMass = floatPar( pParameters[1] );
        float springLength = floatPar( pParameters[2] );
        float springLengthStiffness = floatPar( pParameters[3] );
        float springDirStiffness = floatPar( pParameters[4] );
        float springDamping = floatPar( pParameters[5] );
        float width = floatPar( pParameters[6] );
        
        BodySimulation& bodySimulation = BodySimulation::get();
        QVector< BodySegment* >& bodySegments = bodySimulation.bodySegments();
        int bodySegmentCount = bodySegments.size();
        
        if( segmentIndex >= 0 && segmentIndex < bodySegmentCount )
        {
            bodySegments[segmentIndex]->setPointMass(pointMass);
            bodySegments[segmentIndex]->setSpringLength(springLength);
            bodySegments[segmentIndex]->setSpringLengthStiffness(springLengthStiffness);
            bodySegments[segmentIndex]->setSpringDirStiffness(springDirStiffness);
            bodySegments[segmentIndex]->setSpringDamping(springDamping);
            bodySegments[segmentIndex]->setWidth(width);
        }
        else if( segmentIndex < 0 )
        {
            for(int sI=0; sI<bodySegmentCount; ++sI)
            {
                bodySegments[sI]->setPointMass(pointMass);
                bodySegments[sI]->setSpringLength(springLength);
                bodySegments[sI]->setSpringLengthStiffness(springLengthStiffness);
                bodySegments[sI]->setSpringDirStiffness(springDirStiffness);
                bodySegments[sI]->setSpringDamping(springDamping);
                bodySegments[sI]->setWidth(width);
            }
            
            BodySegment::configureWidth(width);
        }
    }
    else if( matchParameters( pParameters, "sffffff") && pParameters[1]->valueCount() == 1 && pParameters[2]->valueCount() == 1 && pParameters[3]->valueCount() == 1 && pParameters[4]->valueCount() == 1 && pParameters[5]->valueCount() == 1 && pParameters[6]->valueCount() == 1  ) // segment name, pointMass, springLength, springLengthStiffness, springAngleStiffness, springDamping, width
    {
        base::String segmentName = stringPar( pParameters[0] );
        float pointMass = floatPar( pParameters[1] );
        float springLength = floatPar( pParameters[2] );
        float springLengthStiffness = floatPar( pParameters[3] );
        float springDirStiffness = floatPar( pParameters[4] );
        float springDamping = floatPar( pParameters[5] );
        float width = floatPar( pParameters[6] );
        
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments(segmentName);
            int bodySegmentCount = bodySegments.size();
            
            for(int sI=0; sI<bodySegmentCount; ++sI)
            {
                bodySegments[sI]->setPointMass(pointMass);
                bodySegments[sI]->setSpringLength(springLength);
                bodySegments[sI]->setSpringLengthStiffness(springLengthStiffness);
                bodySegments[sI]->setSpringDirStiffness(springDirStiffness);
                bodySegments[sI]->setSpringDamping(springDamping);
                bodySegments[sI]->setWidth(width);
            }
        }
        else
        {
            BodySegment* bodySegment = BodySimulation::get().bodySegment(segmentName);
            
            if( bodySegment != NULL )
            {
                bodySegment->setPointMass(pointMass);
                bodySegment->setSpringLength(springLength);
                bodySegment->setSpringLengthStiffness(springLengthStiffness);
                bodySegment->setSpringDirStiffness(springDirStiffness);
                bodySegment->setSpringDamping(springDamping);
                bodySegment->setWidth(width);
            }
        }
    }

    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Configure Body Segment"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::addBodySegment( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "ffiff") && pParameters[0]->valueCount() == 3 && pParameters[1]->valueCount() == 3 && pParameters[2]->valueCount() == 1 && pParameters[3]->valueCount() == 1 && pParameters[4]->valueCount() == 1 ) // rootPosition, direction, rootFixed, width, duration
    {
        vis2::Arrayf rootPosition = floatArrayPar( pParameters[0] );
        vis2::Arrayf direction = floatArrayPar( pParameters[1] );
        bool rootFixed = static_cast<bool>( intPar( pParameters[2] ) );
        float width = floatPar( pParameters[3] );
        float duration = floatPar( pParameters[4] );
        
        BodySimulation::get().event().addEvent( new AddBodySegmentEvent( vis2::Vector3f( rootPosition.m[0], rootPosition.m[1], rootPosition.m[2] ), vis2::Vector3f( direction.m[0], direction.m[1], direction.m[2] ), rootFixed, width, duration ) );
    }
    else if( matchParameters( pParameters, "sffiff") && pParameters[1]->valueCount() == 3 && pParameters[2]->valueCount() == 3 && pParameters[3]->valueCount() == 1 && pParameters[4]->valueCount() == 1 && pParameters[5]->valueCount() == 1 ) // segment name, rootPosition, direction, rootFixed, width, duration
    {
        base::String segmentName = stringPar( pParameters[0] );
        vis2::Arrayf rootPosition = floatArrayPar( pParameters[1] );
        vis2::Arrayf direction = floatArrayPar( pParameters[2] );
        bool rootFixed = static_cast<bool>( intPar( pParameters[3] ) );
        float width = floatPar( pParameters[4] );
        float duration = floatPar( pParameters[5] );
        
        BodySimulation::get().event().addEvent( new AddBodySegmentEvent( segmentName, vis2::Vector3f( rootPosition.m[0], rootPosition.m[1], rootPosition.m[2] ), vis2::Vector3f( direction.m[0], direction.m[1], direction.m[2] ), rootFixed, width, duration ) );
    }
    else if( matchParameters( pParameters, "sffsif") && pParameters[1]->valueCount() == 3 && pParameters[2]->valueCount() == 1 && pParameters[4]->valueCount() == 1 && pParameters[5]->valueCount() == 1  ) // segment name, direction, width, previous segment name, attachment point index, duration
    {
        base::String segmentName = stringPar( pParameters[0] );
        vis2::Arrayf direction = floatArrayPar( pParameters[1] );
        float width = floatPar( pParameters[2] );
        base::String prevSegmentName = stringPar( pParameters[3] );
        int attachmentPointIndex = intPar( pParameters[4] );
        float duration = floatPar( pParameters[5] );

        BodySimulation::get().event().addEvent( new AddBodySegmentEvent( segmentName, vis2::Vector3f( direction.m[0], direction.m[1], direction.m[2] ), width, prevSegmentName, attachmentPointIndex, duration ) );
    }
    else if( matchParameters( pParameters, "ssiffff") && pParameters[2]->valueCount() == 1 && pParameters[3]->valueCount() == 3 && pParameters[4]->valueCount() == 1 && pParameters[5]->valueCount() == 1 && pParameters[6]->valueCount() == 1  )
    {
        base::String segmentName = stringPar( pParameters[0] );
        base::String prevSegmentName = stringPar( pParameters[1] );
        int attachmentPointIndex = intPar( pParameters[2] );
        vis2::Arrayf direction = floatArrayPar( pParameters[3] );
        float width = floatPar( pParameters[4] );
        float prevWidth = floatPar( pParameters[5] );
        float duration = floatPar( pParameters[6] );
        
        BodySimulation::get().event().addEvent( new AddBodySegmentEvent( segmentName, vis2::Vector3f( direction.m[0], direction.m[1], direction.m[2] ), width, prevSegmentName, attachmentPointIndex, duration ) );
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Add Body Segment"), __FILE__, __FUNCTION__, __LINE__ ));
    
}

void
ControlListener::extendBodySegment( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "sff") && pParameters[1]->valueCount() == 3 && pParameters[2]->valueCount() == 1  ) // segment name, direction & duration
    {
        base::String segmentName = stringPar( pParameters[0] );
        vis2::Arrayf direction = floatArrayPar( pParameters[1] );
        float duration = floatPar( pParameters[2] );
        
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments(segmentName);
            int bodySegmentCount = bodySegments.size();
            
            for(int sI=0; sI<bodySegmentCount; ++sI)
            {
                segmentName = bodySegments[sI]->name();
                
                BodySimulation::get().event().addEvent( new ExtendBodySegmentEvent( segmentName, vis2::Vector3f(direction.m[0], direction.m[1], direction.m[2]), duration ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new ExtendBodySegmentEvent( segmentName, vis2::Vector3f(direction.m[0], direction.m[1], direction.m[2]), duration ) );
        }
    }
    else if( matchParameters( pParameters, "sffff") && pParameters[1]->valueCount() == 3 && pParameters[2]->valueCount() == 1 && pParameters[3]->valueCount() == 1 && pParameters[4]->valueCount() == 1 ) // segment name, direction, width, prevWidth, duration
    {
        base::String segmentName = stringPar( pParameters[0] );
        vis2::Arrayf direction = floatArrayPar( pParameters[1] );
        float width = floatPar( pParameters[2] );
        float prevWidth = floatPar( pParameters[3] );
        float duration = floatPar( pParameters[4] );
        
        //std::cout << "width " << width << " prevWidth " << prevWidth << "\n";
        
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments(segmentName);
            int bodySegmentCount = bodySegments.size();
            
            for(int sI=0; sI<bodySegmentCount; ++sI)
            {
                segmentName = bodySegments[sI]->name();
                
                BodySimulation::get().event().addEvent( new ExtendBodySegmentEvent( segmentName, vis2::Vector3f(direction.m[0], direction.m[1], direction.m[2]), width, prevWidth, duration ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new ExtendBodySegmentEvent( segmentName, vis2::Vector3f(direction.m[0], direction.m[1], direction.m[2]), width, prevWidth, duration ) );
        }
    }
	else if( matchParameters( pParameters, "sffffffff") && pParameters[1]->valueCount() == 3 && pParameters[2]->valueCount() == 1 && pParameters[3]->valueCount() == 1 && pParameters[4]->valueCount() == 1 && pParameters[5]->valueCount() == 1 && pParameters[6]->valueCount() == 1 && pParameters[7]->valueCount() == 1 && pParameters[8]->valueCount() == 1 ) // segment name, direction, width, prevWidth, pointMass, SpringLengthStiffness, springAngleStiffness, springDamping, duration
    {
        base::String segmentName = stringPar( pParameters[0] );
        vis2::Arrayf direction = floatArrayPar( pParameters[1] );
        float width = floatPar( pParameters[2] );
        float prevWidth = floatPar( pParameters[3] );
        float pointMass = floatPar( pParameters[4] );
        float springLengthStiffness = floatPar( pParameters[5] );
        float springAngleStiffness = floatPar( pParameters[6] );
        float springDamping = floatPar( pParameters[7] );
        float duration = floatPar( pParameters[8] );
        
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments(segmentName);
            int bodySegmentCount = bodySegments.size();
            
            for(int sI=0; sI<bodySegmentCount; ++sI)
            {
                segmentName = bodySegments[sI]->name();
                
                BodySimulation::get().event().addEvent( new ExtendBodySegmentEvent( segmentName, vis2::Vector3f(direction.m[0], direction.m[1], direction.m[2]), width, prevWidth, pointMass, springLengthStiffness, springAngleStiffness, springDamping, duration ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new ExtendBodySegmentEvent( segmentName, vis2::Vector3f(direction.m[0], direction.m[1], direction.m[2]), width, prevWidth, pointMass, springLengthStiffness, springAngleStiffness, springDamping, duration ) );
        }
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Extend Body Segment"), __FILE__, __FUNCTION__, __LINE__ ));
        
}

void
ControlListener::shrinkBodySegment( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "sf") && pParameters[1]->valueCount() == 1  ) // segment name, duration
    {
        base::String segmentName = stringPar( pParameters[0] );
        float duration = floatPar( pParameters[1] );
        
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments(segmentName);
            int bodySegmentCount = bodySegments.size();
            
            for(int sI=0; sI<bodySegmentCount; ++sI)
            {
                segmentName = bodySegments[sI]->name();
                
                BodySimulation::get().event().addEvent( new ShrinkBodySegmentEvent( segmentName, duration ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new ShrinkBodySegmentEvent( segmentName, duration ) );
        }
    }
    else if( matchParameters( pParameters, "sff") && pParameters[1]->valueCount() == 1 && pParameters[2]->valueCount() == 1 ) // segment name, width, duration
    {
        base::String segmentName = stringPar( pParameters[0] );
        float width = floatPar( pParameters[1] );
        float duration = floatPar( pParameters[2] );
        
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments(segmentName);
            int bodySegmentCount = bodySegments.size();
            
            for(int sI=0; sI<bodySegmentCount; ++sI)
            {
                segmentName = bodySegments[sI]->name();
                
                BodySimulation::get().event().addEvent( new ShrinkBodySegmentEvent( segmentName, width, duration ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new ShrinkBodySegmentEvent( segmentName, width, duration ) );
        }
    }
    else if( matchParameters( pParameters, "sif") && pParameters[1]->valueCount() == 1 &&pParameters[2]->valueCount() == 1  ) // segment name, spring count, duration
    {
        base::String segmentName = stringPar( pParameters[0] );
        int springCount = intPar( pParameters[1] );
        float duration = floatPar( pParameters[2] );
        
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments(segmentName);
            int bodySegmentCount = bodySegments.size();
            
            for(int sI=0; sI<bodySegmentCount; ++sI)
            {
                segmentName = bodySegments[sI]->name();
                
                BodySimulation::get().event().addEvent( new MultiShrinkBodySegmentEvent( segmentName, springCount, duration ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new MultiShrinkBodySegmentEvent( segmentName, springCount, duration ) );
        }
    }
    else if( matchParameters( pParameters, "siff") && pParameters[1]->valueCount() == 1 && pParameters[2]->valueCount() == 1 && pParameters[3]->valueCount() == 1 ) // segment name, spring count, width, duration
    {
        base::String segmentName = stringPar( pParameters[0] );
        int springCount = intPar( pParameters[1] );
        float width = floatPar( pParameters[2] );
        float duration = floatPar( pParameters[3] );
        
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments(segmentName);
            int bodySegmentCount = bodySegments.size();
            
            for(int sI=0; sI<bodySegmentCount; ++sI)
            {
                segmentName = bodySegments[sI]->name();
                
                BodySimulation::get().event().addEvent( new MultiShrinkBodySegmentEvent( segmentName, springCount, width, duration ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new MultiShrinkBodySegmentEvent( segmentName, springCount, width, duration ) );
        }
    }

    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Shrink Body Segment"), __FILE__, __FUNCTION__, __LINE__ ));
    
}

void
ControlListener::fractureBodySegment( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "sis") && pParameters[1]->valueCount() == 1 )
    {
        base::String segmentName1 = stringPar( pParameters[0] );
        unsigned int posIndex = intPar( pParameters[1] );
        base::String segmentName2 = stringPar( pParameters[2] );
        
        BodySimulation::get().event().addEvent( new FractureBodySegmentEvent( segmentName1, posIndex, segmentName2 ) );
    }
	else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Fracture Body Segment"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::appendBodySegments( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "ii") && pParameters[0]->valueCount() == 1 && pParameters[1]->valueCount() == 1 )
    {
        unsigned int segmentIndex1 = intPar( pParameters[0] );
        unsigned int segmentIndex2 = intPar( pParameters[1] );
        
        BodySimulation::get().event().addEvent( new AppendBodySegmentsEvent( segmentIndex1, segmentIndex2 ) );
    }
    else if( matchParameters( pParameters, "ss") )
    {
        base::String segmentName1 = stringPar( pParameters[0] );
        base::String segmentName2 = stringPar( pParameters[1] );
        
        if( segmentName1.startsWith("_reg_") )
        {
            segmentName1 = segmentName1.remove("_reg_");
            
            QVector< BodySegment* > bodySegments1 = BodySimulation::get().bodySegments(segmentName1);
            int bodySegmentCount = bodySegments1.size();
            
            for(int sI=0; sI<bodySegmentCount; ++sI)
            {
                segmentName1 = bodySegments1[sI]->name();
                
                BodySimulation::get().event().addEvent( new AppendBodySegmentsEvent( segmentName1, segmentName2 ) );
            }
        }
        else if( segmentName2.startsWith("_reg_") )
        {
            segmentName2 = segmentName2.remove("_reg_");
            
            QVector< BodySegment* > bodySegments2 = BodySimulation::get().bodySegments(segmentName2);
            int bodySegmentCount = bodySegments2.size();
            
            for(int sI=0; sI<bodySegmentCount; ++sI)
            {
                segmentName2 = bodySegments2[sI]->name();
                
                BodySimulation::get().event().addEvent( new AppendBodySegmentsEvent( segmentName1, segmentName2 ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new AppendBodySegmentsEvent( segmentName1, segmentName2 ) );
        }
    }
	else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Append Body Segment"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::attachBodySegments( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    //std::cout << "attachBodySegments\n";
    
    if( matchParameters( pParameters, "ii") && pParameters[0]->valueCount() == 1 && pParameters[1]->valueCount() == 1 )
    {
        unsigned int segmentIndex1 = intPar( pParameters[0] );
        unsigned int segmentIndex2 = intPar( pParameters[1] );
        
        BodySimulation::get().event().addEvent( new AttachBodySegmentsEvent( segmentIndex1, segmentIndex2 ) );
    }
    else if( matchParameters( pParameters, "iii") && pParameters[0]->valueCount() == 1 && pParameters[1]->valueCount() == 1 && pParameters[2]->valueCount() == 1 )
    {
        unsigned int segmentIndex1 = intPar( pParameters[0] );
        unsigned int segmentIndex2 = intPar( pParameters[1] );
        int pointIndex = intPar( pParameters[2] );
        
        BodySimulation::get().event().addEvent( new AttachBodySegmentsEvent( segmentIndex1, segmentIndex2, pointIndex ) );
    }
    else if( matchParameters( pParameters, "ss") )
    {
        base::String segmentName1 = stringPar( pParameters[0] );
        base::String segmentName2 = stringPar( pParameters[1] );
        
        if( segmentName1.startsWith("_reg_") )
        {
            segmentName1 = segmentName1.remove("_reg_");
            
            QVector< BodySegment* > bodySegments1 = BodySimulation::get().bodySegments(segmentName1);
            int bodySegmentCount = bodySegments1.size();
            
            for(int sI=0; sI<bodySegmentCount; ++sI)
            {
                segmentName1 = bodySegments1[sI]->name();
                
                BodySimulation::get().event().addEvent( new AttachBodySegmentsEvent( segmentName1, segmentName2 ) );
            }
        }
        else if( segmentName2.startsWith("_reg_") )
        {
            segmentName2 = segmentName2.remove("_reg_");
            
            QVector< BodySegment* > bodySegments2 = BodySimulation::get().bodySegments(segmentName2);
            int bodySegmentCount = bodySegments2.size();
            
            for(int sI=0; sI<bodySegmentCount; ++sI)
            {
                segmentName2 = bodySegments2[sI]->name();
                
                BodySimulation::get().event().addEvent( new AttachBodySegmentsEvent( segmentName1, segmentName2 ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new AttachBodySegmentsEvent( segmentName1, segmentName2 ) );
        }
    }
    else if( matchParameters( pParameters, "ssi") && pParameters[2]->valueCount() == 1 )
    {
        base::String segmentName1 = stringPar( pParameters[0] );
        base::String segmentName2 = stringPar( pParameters[1] );
        int pointIndex = intPar( pParameters[2] );
        
        if( segmentName2.startsWith("_reg_") )
        {
            segmentName2 = segmentName2.remove("_reg_");
            
            QVector< BodySegment* > bodySegments2 = BodySimulation::get().bodySegments(segmentName2);
            int bodySegmentCount = bodySegments2.size();
            
            for(int sI=0; sI<bodySegmentCount; ++sI)
            {
                segmentName2 = bodySegments2[sI]->name();
                
                BodySimulation::get().event().addEvent( new AttachBodySegmentsEvent( segmentName1, segmentName2, pointIndex ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new AttachBodySegmentsEvent( segmentName1, segmentName2, pointIndex ) );
        }
    }
    
	else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Attach Body Segment"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::detachBodySegments( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "s") )
    {
        base::String segmentName1 = stringPar( pParameters[0] );
        
        if( segmentName1.startsWith("_reg_") )
        {
            segmentName1 = segmentName1.remove("_reg_");
            
            QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments(segmentName1);
            int bodySegmentCount = bodySegments.size();
            
            for(int sI=0; sI<bodySegmentCount; ++sI)
            {
                segmentName1 = bodySegments[sI]->name();
                
                BodySimulation::get().event().addEvent( new DetachBodySegmentsEvent( segmentName1 ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new DetachBodySegmentsEvent( segmentName1 ) );
        }
    }
    else if( matchParameters( pParameters, "ss") )
    {
        base::String segmentName1 = stringPar( pParameters[0] );
        base::String segmentName2 = stringPar( pParameters[1] );
        
        if( segmentName1.startsWith("_reg_") )
        {
            segmentName1 = segmentName1.remove("_reg_");
            
            QVector< BodySegment* > bodySegments1 = BodySimulation::get().bodySegments(segmentName1);
            int bodySegmentCount = bodySegments1.size();
            
            for(int sI=0; sI<bodySegmentCount; ++sI)
            {
                segmentName1 = bodySegments1[sI]->name();
                
                BodySimulation::get().event().addEvent( new DetachBodySegmentsEvent( segmentName1, segmentName2 ) );
            }
        }
        else if( segmentName2.startsWith("_reg_") )
        {
            segmentName2 = segmentName2.remove("_reg_");
            
            QVector< BodySegment* > bodySegments2 = BodySimulation::get().bodySegments(segmentName2);
            int bodySegmentCount = bodySegments2.size();
            
            for(int sI=0; sI<bodySegmentCount; ++sI)
            {
                segmentName2 = bodySegments2[sI]->name();
                
                BodySimulation::get().event().addEvent( new DetachBodySegmentsEvent( segmentName1, segmentName2 ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new DetachBodySegmentsEvent( segmentName1, segmentName2 ) );
        }
    }    
	else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Detach Body Segment"), __FILE__, __FUNCTION__, __LINE__ ));
}


void
ControlListener::joinBodySegments( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "ii") && pParameters[0]->valueCount() == 1 && pParameters[1]->valueCount() == 1 )
    {
        unsigned int segmentIndex1 = intPar( pParameters[0] );
        unsigned int segmentIndex2 = intPar( pParameters[1] );
        
        BodySimulation::get().event().addEvent( new JoinBodySegmentsEvent( segmentIndex1, segmentIndex2 ) );
    }
    else if( matchParameters( pParameters, "ss") )
    {
        base::String segmentName1 = stringPar( pParameters[0] );
        base::String segmentName2 = stringPar( pParameters[1] );
        
        if( segmentName1.startsWith("_reg_") )
        {
            segmentName1 = segmentName1.remove("_reg_");
            
            QVector< BodySegment* > bodySegments1 = BodySimulation::get().bodySegments(segmentName1);
            int bodySegmentCount = bodySegments1.size();
            
            for(int sI=0; sI<bodySegmentCount; ++sI)
            {
                segmentName1 = bodySegments1[sI]->name();
                
                BodySimulation::get().event().addEvent( new JoinBodySegmentsEvent( segmentName1, segmentName2 ) );
            }
        }
        else if( segmentName2.startsWith("_reg_") )
        {
            segmentName2 = segmentName2.remove("_reg_");
            
            QVector< BodySegment* > bodySegments2 = BodySimulation::get().bodySegments(segmentName2);
            int bodySegmentCount = bodySegments2.size();
            
            for(int sI=0; sI<bodySegmentCount; ++sI)
            {
                segmentName2 = bodySegments2[sI]->name();
                
                BodySimulation::get().event().addEvent( new JoinBodySegmentsEvent( segmentName1, segmentName2 ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new JoinBodySegmentsEvent( segmentName1, segmentName2 ) );
        }
    }
	else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Join Body Segment"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::removeBodySegment( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "s") )
    {
        base::String segmentName = stringPar( pParameters[0] );
        
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments(segmentName);
            int bodySegmentCount = bodySegments.size();
            
            for(int sI=0; sI<bodySegmentCount; ++sI)
            {
                segmentName = bodySegments[sI]->name();
                
                BodySimulation::get().event().addEvent( new RemoveBodySegmentEvent( segmentName ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new RemoveBodySegmentEvent( segmentName ) );
        }
    }
    else if( matchParameters( pParameters, "sf") && pParameters[1]->valueCount() == 1 ) // segment name, duration
    {
        base::String segmentName = stringPar( pParameters[0] );
        float duration = floatPar( pParameters[1] );
        
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments(segmentName);
            int bodySegmentCount = bodySegments.size();
            
            for(int sI=0; sI<bodySegmentCount; ++sI)
            {
                segmentName = bodySegments[sI]->name();
                
                BodySimulation::get().event().addEvent( new RemoveBodySegmentEvent( segmentName, duration ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new RemoveBodySegmentEvent( segmentName, duration ) );
        }
    }

	else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Remove Body Segment"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::changeBodySegment( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "sfffffff") ) // segment name, masses, lengths, directions, widths, lengthStiffnesses, dirStiffnesses, dampings
    {
        base::String segmentName = stringPar( pParameters[0] );
        vis2::Arrayf masses = floatArrayPar( pParameters[1] );
        vis2::Arrayf lengths = floatArrayPar( pParameters[2] );
        vis2::Arrayf directions = floatArrayPar( pParameters[3] );
        vis2::Arrayf widths = floatArrayPar( pParameters[4] );
        vis2::Arrayf lengthStiffnesses = floatArrayPar( pParameters[5] );
        vis2::Arrayf dirStiffnesses = floatArrayPar( pParameters[6] );
        vis2::Arrayf dampings = floatArrayPar( pParameters[7] );
        
        int massCount = masses.size();
        int springCount = lengths.size();
        
        //std::cout << "segment " << segmentName.toStdString() << " massCount " << massCount << " springCount " << springCount << " masses " << masses.size() << " lengths " << lengths.size() << " dirs " << directions.size() << " widths " << widths.size() << " lengthStiffnesses " << lengthStiffnesses.size() << " dirStiffnesses " << dirStiffnesses.size() << " dampings " << dampings.size() << "\n";
        
        if( massCount != springCount + 1 ) return;
        if( widths.size() != massCount ) return;
        if( directions.size() != springCount * 3 ) return;
        if( lengthStiffnesses.size() != springCount ) return;
        if( dirStiffnesses.size() != springCount ) return;
        if( dampings.size() != springCount ) return;
        
        vis2::Array< vis2::Vector3f > dirVecs( springCount );
        for(int sI=0, aI=0; sI<springCount; ++sI)
        {
            for(int d=0; d<3; ++d, ++aI)
            {
                dirVecs.m[sI].m[d] = directions.m[aI];
            }
        }
        
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments(segmentName);
            int bodySegmentCount = bodySegments.size();
            
            for(int sI=0; sI<bodySegmentCount; ++sI)
            {
                segmentName = bodySegments[sI]->name();
                
                BodySimulation::get().event().addEvent( new ChangeBodySegmentEvent( segmentName, masses, lengths, dirVecs, widths, lengthStiffnesses, dirStiffnesses, dampings ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new ChangeBodySegmentEvent( segmentName, masses, lengths, dirVecs, widths, lengthStiffnesses, dirStiffnesses, dampings ) );
        }
    }

    else if( matchParameters( pParameters, "sffffffff") && pParameters[8]->valueCount() == 1 ) // segment name, masses, lengths, directions, widths, lengthStiffnesses, dirStiffnesses, dampings, duration
    {
        base::String segmentName = stringPar( pParameters[0] );
        vis2::Arrayf masses = floatArrayPar( pParameters[1] );
        vis2::Arrayf lengths = floatArrayPar( pParameters[2] );
        vis2::Arrayf directions = floatArrayPar( pParameters[3] );
        vis2::Arrayf widths = floatArrayPar( pParameters[4] );
        vis2::Arrayf lengthStiffnesses = floatArrayPar( pParameters[5] );
        vis2::Arrayf dirStiffnesses = floatArrayPar( pParameters[6] );
        vis2::Arrayf dampings = floatArrayPar( pParameters[7] );
        float duration = floatPar( pParameters[8] );
        
        int massCount = masses.size();
        int springCount = lengths.size();
        
        std::cout << "segment " << segmentName.toStdString() << " massCount " << massCount << " springCount " << springCount << " masses " << masses.size() << " lengths " << lengths.size() << " dirs " << directions.size() << " widths " << widths.size() << " lengthStiffnesses " << lengthStiffnesses.size() << " dirStiffnesses " << dirStiffnesses.size() << " dampings " << dampings.size() << " duration " << duration << "\n";
        
        if( massCount != springCount + 1 ) return;
        if( widths.size() != massCount ) return;
        if( directions.size() != springCount * 3 ) return;
        if( lengthStiffnesses.size() != springCount ) return;
        if( dirStiffnesses.size() != springCount ) return;
        if( dampings.size() != springCount ) return;
        
        vis2::Array< vis2::Vector3f > dirVecs( springCount );
        for(int sI=0, aI=0; sI<springCount; ++sI)
        {
            for(int d=0; d<3; ++d, ++aI)
            {
                dirVecs.m[sI].m[d] = directions.m[aI];
            }
        }
        
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");

            QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments(segmentName);
            int bodySegmentCount = bodySegments.size();

            for(int sI=0; sI<bodySegmentCount; ++sI)
            {
                segmentName = bodySegments[sI]->name();

                BodySimulation::get().event().addEvent( new ChangeBodySegmentEvent( segmentName, masses, lengths, dirVecs, widths, lengthStiffnesses, dirStiffnesses, dampings, duration ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new ChangeBodySegmentEvent( segmentName, masses, lengths, dirVecs, widths, lengthStiffnesses, dirStiffnesses, dampings, duration ) );
        }
    }
	else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Change Body Segment"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setBodySegmentPosition( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "sf") && pParameters[1]->valueCount() == 3 ) // segment name, position
    {
        base::String segmentName = stringPar( pParameters[0] );
        vis2::Arrayf positionArray = floatArrayPar( pParameters[1] );
        
        vis2::Vector3f position( positionArray[0], positionArray[1], positionArray[2] );
        //vis2::Matrix44f translationMatrix;
        //vis2::Matrix44f avgMassPosMatrix;
        vis2::Vector3f avgMassPos( 0.0, 0.0, 0.0 );
        //translationMatrix.setTranslation( position );
        
        QVector<MassPoint3D*> massPoints;
        DirSpring3D* spring;
        MassPoint3D* mass;
        
        // gather mass points        
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments(segmentName);
            int bodySegmentCount = bodySegments.size();
            
            for(int segI=0; segI<bodySegmentCount; ++segI)
            {
                BodySegment* segment = bodySegments[segI];
                const QVector<DirSpring3D*>& springs = segment->springs();
                int springCount = springs.size();
                
                if(springCount == 0 ) continue;
                
                if( massPoints.contains( springs[0]->massPoint1() ) == false ) massPoints.append( springs[0]->massPoint1() );
                for(int spI=0; spI<springCount; ++spI) if( massPoints.contains( springs[spI]->massPoint2() ) == false ) massPoints.append( springs[spI]->massPoint2() );
            }
        }
        else
        {
            BodySegment* segment = BodySimulation::get().bodySegment(segmentName);
            if( segment == NULL ) return;
            
            const QVector<DirSpring3D*>& springs = segment->springs();
            int springCount = springs.size();
            
            if(springCount == 0 ) return;
            
            if( massPoints.contains( springs[0]->massPoint1() ) == false ) massPoints.append( springs[0]->massPoint1() );
            for(int spI=0; spI<springCount; ++spI) if( massPoints.contains( springs[spI]->massPoint2() ) == false ) massPoints.append( springs[spI]->massPoint2() );
        }
                
        int massPointCount = massPoints.size();

        for(int mI=0; mI<massPointCount; ++mI) avgMassPos += massPoints[mI]->position();
        avgMassPos /= static_cast<float>(massPointCount);

        vis2::Matrix44f posOffsetMatrix;
        posOffsetMatrix.setTranslation(avgMassPos);
        vis2::Matrix44f posOffsetMatrixInv;
        posOffsetMatrixInv.setTranslation(avgMassPos * -1.0);
        vis2::Matrix44f translationMatrix;
        translationMatrix.setTranslation(position);

        for(int mI=0; mI<massPointCount; ++mI)
        {
            massPoints[mI]->setPosition( translationMatrix * posOffsetMatrixInv * massPoints[mI]->position() );
        }
    
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Body Segment Position"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setBodySegmentDirection( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "sf") && pParameters[1]->valueCount() == 3 ) // segment name, direction
    {
        base::String segmentName = stringPar( pParameters[0] );
        vis2::Arrayf directionArray = floatArrayPar( pParameters[1] );
        vis2::Vector3f direction( directionArray[0], directionArray[1], directionArray[2] );
        direction.normalise();
        vis2::Vector3f avgDirection( 0.0, 0.0, 0.0 );
        vis2::Vector3f avgMassPos( 0.0, 0.0, 0.0 );

        QVector<DirSpring3D*> springs;
        QVector<MassPoint3D*> massPoints;
        
        // gather springs and masspoints
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments(segmentName);
            int bodySegmentCount = bodySegments.size();
            
            for(int segI=0; segI<bodySegmentCount; ++segI)
            {
                BodySegment* segment = bodySegments[segI];
                const QVector<DirSpring3D*>& segmentSprings = segment->springs();
                int springCount = segmentSprings.size();
                
                if(springCount == 0 ) continue;
                
                if( massPoints.contains( segmentSprings[0]->massPoint1() ) == false ) massPoints.append( segmentSprings[0]->massPoint1() );
                for(int spI=0; spI<springCount; ++spI)
                {
                    springs.append( segmentSprings[spI] );
                    if( massPoints.contains( segmentSprings[spI]->massPoint2() ) == false ) massPoints.append( segmentSprings[spI]->massPoint2() );
                }

            }
        }
        else
        {
            BodySegment* segment = BodySimulation::get().bodySegment(segmentName);
            if( segment == NULL ) return;
            
            const QVector<DirSpring3D*>& segmentSprings = segment->springs();
            int springCount = segmentSprings.size();
            
            if(springCount == 0 ) return;
            
            if( massPoints.contains( segmentSprings[0]->massPoint1() ) == false ) massPoints.append( segmentSprings[0]->massPoint1() );
            for(int spI=0; spI<springCount; ++spI)
            {
                springs.append( segmentSprings[spI] );
                if( massPoints.contains( segmentSprings[spI]->massPoint2() ) == false ) massPoints.append( segmentSprings[spI]->massPoint2() );
            }
        }
        
        int springCount = springs.size();
        int massPointCount = massPoints.size();
        
        // calculate average spring direction
        for(int sI=0; sI<springCount; ++sI) avgDirection += springs[sI]->direction();
        avgDirection.normalise();
        
        // calculate average masspoint position
        for(int mI=0; mI<massPointCount; ++mI) avgMassPos += massPoints[mI]->position();
        avgMassPos /= static_cast<float>(massPointCount);
        
        vis2::Matrix44f transMatrix;
        vis2::Matrix44f transMatrixInv;
        transMatrix.setTranslation(avgMassPos);
        transMatrixInv.setTranslation(avgMassPos * -1.0);
        
        vis2::Quaternionf rotQuat( avgDirection, direction );
        vis2::Matrix44f rotMatrix = rotQuat.matrix();
        
        for(int mI=0; mI<massPointCount; ++mI)
        {
            massPoints[mI]->setPosition( transMatrix * rotMatrix * transMatrixInv * massPoints[mI]->position() );
        }
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Body Segment Rotation"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setBodySegmentAttraction( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "siff") && pParameters[1]->valueCount() == 1 && pParameters[2]->valueCount() == 3 && pParameters[3]->valueCount() == 1 )
    {
        base::String segmentName = stringPar( pParameters[0] );
        int massPointIndex = intPar( pParameters[1] );
        vis2::Arrayf attractionPosArray = floatArrayPar( pParameters[2] );
        float attractionForce = floatPar( pParameters[3] );

        
        QVector<DirSpring3D*> springs;
        MassPoint3D* massPoint;
        vis2::Vector3f massPointPos;
        vis2::Vector3f attractionPos( attractionPosArray[0], attractionPosArray[1], attractionPosArray[2] );
        vis2::Vector3f forceVector;
        
        // gather springs and masspoints
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments(segmentName);
            int bodySegmentCount = bodySegments.size();
            
            for(int segI=0; segI<bodySegmentCount; ++segI)
            {
                BodySegment* segment = bodySegments[segI];
                const QVector<DirSpring3D*>& segmentSprings = segment->springs();
                int springCount = segmentSprings.size();
                
                if(springCount == 0 ) continue;
                if( massPointIndex > springCount ) continue;
                
                if( massPointIndex == 0 ) massPoint = segmentSprings[0]->massPoint1();
                else massPoint = segmentSprings[massPointIndex-1]->massPoint2();
                
                massPointPos = massPoint->position();
                forceVector = attractionPos - massPointPos;
                forceVector.setLength(attractionForce);
                
                massPoint->addForce(forceVector);
            }
        }
        else
        {
            BodySegment* segment = BodySimulation::get().bodySegment(segmentName);
            if( segment == NULL ) return;
            
            const QVector<DirSpring3D*>& segmentSprings = segment->springs();
            int springCount = segmentSprings.size();
            
            if(springCount == 0 ) return;
            if( massPointIndex > springCount ) return;
            
            if( massPointIndex == 0 ) massPoint = segmentSprings[0]->massPoint1();
            else massPoint = segmentSprings[massPointIndex-1]->massPoint2();
            
            massPointPos = massPoint->position();
            forceVector = attractionPos - massPointPos;
            forceVector.setLength(attractionForce);
            
            massPoint->addForce(forceVector);
        }
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Body Segment Attraction"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setPointPosition( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    std::cout << "ControlListener::setPointPosition\n";
    
    if( matchParameters( pParameters, "sif") && pParameters[1]->valueCount() == 1 && pParameters[2]->valueCount() == 3 )
    {
        base::String segmentName = stringPar( pParameters[0] );
        int massPointIndex = intPar( pParameters[1] );
        vis2::Arrayf massPointPosArray = floatArrayPar( pParameters[2] );
        
        QVector<DirSpring3D*> springs;
        MassPoint3D* massPoint;
        vis2::Vector3f massPointPos( massPointPosArray[0], massPointPosArray[1], massPointPosArray[2] );
        
        // gather springs and masspoints
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments(segmentName);
            int bodySegmentCount = bodySegments.size();
            
            for(int segI=0; segI<bodySegmentCount; ++segI)
            {
                BodySegment* segment = bodySegments[segI];
                const QVector<DirSpring3D*>& segmentSprings = segment->springs();
                int springCount = segmentSprings.size();
                
                if(springCount == 0 ) continue;
                if( massPointIndex > springCount ) continue;
                
                if( massPointIndex == 0 ) massPoint = segmentSprings[0]->massPoint1();
                else massPoint = segmentSprings[massPointIndex-1]->massPoint2();
                
                massPoint->setPosition(massPointPos);
            }
        }
        else
        {
            BodySegment* segment = BodySimulation::get().bodySegment(segmentName);
            if( segment == NULL ) return;
            
            const QVector<DirSpring3D*>& segmentSprings = segment->springs();
            int springCount = segmentSprings.size();
            
            if(springCount == 0 ) return;
            if( massPointIndex > springCount ) return;
            
            if( massPointIndex == 0 ) massPoint = segmentSprings[0]->massPoint1();
            else massPoint = segmentSprings[massPointIndex-1]->massPoint2();
            
            std::cout << massPointPos << "\n";
            
            massPoint->setPosition(massPointPos);
        }
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Mass Point Position"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::changePointPosition( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "sif") && pParameters[1]->valueCount() == 1 && pParameters[2]->valueCount() == 3 )
    {
        base::String segmentName = stringPar( pParameters[0] );
        int massPointIndex = intPar( pParameters[1] );
        vis2::Arrayf massPointPosArray = floatArrayPar( pParameters[2] );
        
        QVector<DirSpring3D*> springs;
        MassPoint3D* massPoint;
        vis2::Vector3f massPointPos( massPointPosArray[0], massPointPosArray[1], massPointPosArray[2] );
        
        // gather springs and masspoints
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments(segmentName);
            int bodySegmentCount = bodySegments.size();
            
            for(int segI=0; segI<bodySegmentCount; ++segI)
            {
                BodySegment* segment = bodySegments[segI];
                const QVector<DirSpring3D*>& segmentSprings = segment->springs();
                int springCount = segmentSprings.size();
                
                if(springCount == 0 ) continue;
                if( massPointIndex > springCount ) continue;
                
                if( massPointIndex == 0 ) massPoint = segmentSprings[0]->massPoint1();
                else massPoint = segmentSprings[massPointIndex-1]->massPoint2();
                
                massPointPos += massPoint->position();
                
                massPoint->setPosition(massPointPos);
            }
        }
        else
        {
            BodySegment* segment = BodySimulation::get().bodySegment(segmentName);
            if( segment == NULL ) return;
            
            const QVector<DirSpring3D*>& segmentSprings = segment->springs();
            int springCount = segmentSprings.size();
            
            if(springCount == 0 ) return;
            if( massPointIndex > springCount ) return;
            
            if( massPointIndex == 0 ) massPoint = segmentSprings[0]->massPoint1();
            else massPoint = segmentSprings[massPointIndex-1]->massPoint2();
            
            massPointPos += massPoint->position();
            
            massPoint->setPosition(massPointPos);
        }
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Change Mass Point Position"), __FILE__, __FUNCTION__, __LINE__ ));
}




void
ControlListener::addPointAttraction( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    
    std::cout << "ControlListener::addPointAttraction\n";
    
    if( matchParameters( pParameters, "ssiff") && pParameters[2]->valueCount() == 1 && pParameters[3]->valueCount() == 3 && pParameters[4]->valueCount() == 1 )
    {
        base::String attractionName = stringPar( pParameters[0] );
        base::String segmentName = stringPar( pParameters[1] );
        int massPointIndex = intPar( pParameters[2] );
        vis2::Arrayf attractionPosArray = floatArrayPar( pParameters[3] );
        float attractionForce = floatPar( pParameters[4] );

        vis2::Vector3f attractionPos( attractionPosArray[0], attractionPosArray[1], attractionPosArray[2] );
        
        BodySimulation& bodySim = BodySimulation::get();
        
        bodySim.event().addEvent( new AddPointAttractionEvent(attractionName, segmentName, massPointIndex, attractionPos, attractionForce));
    }
    else if( matchParameters( pParameters, "ssifff") && pParameters[2]->valueCount() == 1 && pParameters[3]->valueCount() == 3 && pParameters[4]->valueCount() == 1 && pParameters[5]->valueCount() == 1  )
    {
        base::String attractionName = stringPar( pParameters[0] );
        base::String segmentName = stringPar( pParameters[1] );
        int massPointIndex = intPar( pParameters[2] );
        vis2::Arrayf attractionPosArray = floatArrayPar( pParameters[3] );
        float attractionForce = floatPar( pParameters[4] );
        float duration = floatPar( pParameters[5] );
        
        vis2::Vector3f attractionPos( attractionPosArray[0], attractionPosArray[1], attractionPosArray[2] );
        
        BodySimulation& bodySim = BodySimulation::get();
        
        bodySim.event().addEvent( new AddPointAttractionEvent(attractionName, segmentName, massPointIndex, attractionPos, attractionForce, duration) );
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Add Point Attraction Event"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::changePointAttraction( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "sff") && pParameters[1]->valueCount() == 3 && pParameters[2]->valueCount() == 1 )
    {
        base::String attractionName = stringPar( pParameters[0] );
        vis2::Arrayf attractionPosArray = floatArrayPar( pParameters[1] );
        float attractionForce = floatPar( pParameters[2] );
        
        vis2::Vector3f attractionPos( attractionPosArray[0], attractionPosArray[1], attractionPosArray[2] );
        
        BodySimulation& bodySim = BodySimulation::get();
        
        bodySim.event().addEvent( new ChangePointAttractionEvent(attractionName, attractionPos, attractionForce));
    }
    else if( matchParameters( pParameters, "sfff") && pParameters[1]->valueCount() == 3 && pParameters[2]->valueCount() == 1 && pParameters[3]->valueCount() == 1  )
    {
        base::String attractionName = stringPar( pParameters[0] );
        vis2::Arrayf attractionPosArray = floatArrayPar( pParameters[1] );
        float attractionForce = floatPar( pParameters[2] );
        float duration = floatPar( pParameters[3] );
        
        vis2::Vector3f attractionPos( attractionPosArray[0], attractionPosArray[1], attractionPosArray[2] );
        
        BodySimulation& bodySim = BodySimulation::get();
        
        bodySim.event().addEvent( new ChangePointAttractionEvent(attractionName, attractionPos, attractionForce, duration) );
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Change Point Attraction Event"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::removePointAttraction( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "s") )
    {
        base::String attractionName = stringPar( pParameters[0] );
        
        BodySimulation& bodySim = BodySimulation::get();
        
        bodySim.event().addEvent( new RemovePointAttractionEvent(attractionName));
    }
    else if( matchParameters( pParameters, "sf") && pParameters[1]->valueCount() == 1 )
    {
        base::String attractionName = stringPar( pParameters[0] );
        float duration = floatPar( pParameters[1] );
        
        BodySimulation& bodySim = BodySimulation::get();
        
        bodySim.event().addEvent( new RemovePointAttractionEvent(attractionName, duration) );
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Remove Point Attraction Event"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setSkeletonTrackerActive( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "ii") && pParameters[0]->valueCount() == 1 && pParameters[1]->valueCount() == 1 )
    {
        int skelTrackerId = intPar( pParameters[0] );
        bool skelTrackerActive = static_cast<bool>( intPar( pParameters[1] ) );
        
        SkeletonTrackListener* trackListener = ComManager::get().skeletonTrackListener();
        if( trackListener == NULL ) return;
        
        trackListener->setActive(skelTrackerId, skelTrackerActive);
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Skeleton Tracker Active"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setSkeletonTrackerPositionOffset( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "if") && pParameters[0]->valueCount() == 1 && pParameters[1]->valueCount() == 3 )
    {
        int skelTrackerId = intPar( pParameters[0] );
        vis2::Arrayf skelPosOffset = floatArrayPar( pParameters[1] );
        
        SkeletonTrackListener* trackListener = ComManager::get().skeletonTrackListener();
        if( trackListener == NULL ) return;
        
        trackListener->setSkeletonPositionOffset(skelTrackerId, vis2::Vector3f( skelPosOffset[0], skelPosOffset[1], skelPosOffset[2] ) );
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Skeleton Tracker Position Offset"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setSkeletonTrackerPositionScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "if") && pParameters[0]->valueCount() == 1 && pParameters[1]->valueCount() == 3 )
    {
        int skelTrackerId = intPar( pParameters[0] );
        vis2::Arrayf skelPosScale = floatArrayPar( pParameters[1] );
        
        SkeletonTrackListener* trackListener = ComManager::get().skeletonTrackListener();
        if( trackListener == NULL ) return;
        
        trackListener->setSkeletonPositionScale(skelTrackerId, vis2::Vector3f( skelPosScale[0], skelPosScale[1], skelPosScale[2] ) );
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Skeleton Tracker Position Offset"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setSkeletonTrackerXYFlipped( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "ii") && pParameters[0]->valueCount() == 1 && pParameters[1]->valueCount() == 1 )
    {
        int skelTrackerId = intPar( pParameters[0] );
        bool skelXYFlipped= intPar( pParameters[1] );
        
        SkeletonTrackListener* trackListener = ComManager::get().skeletonTrackListener();
        if( trackListener == NULL ) return;
        
        trackListener->setSkeletonXYFlipped(skelTrackerId, skelXYFlipped );
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Skeleton XY Flipped"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setContourTrackerActive( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "ii") && pParameters[0]->valueCount() == 1 && pParameters[1]->valueCount() == 1 )
    {
        int trackerId = intPar( pParameters[0] );
        bool trackerActive = static_cast<bool>( intPar( pParameters[1] ) );
        
        ContourTrackListener* trackListener = ComManager::get().contourTrackListener();
        if( trackListener == NULL ) return;
        
        trackListener->setActive(trackerId, trackerActive);
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Contour Tracker Active"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setContourTrackerPositionOffset( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "if") && pParameters[0]->valueCount() == 1 && pParameters[1]->valueCount() == 3 )
    {
        int trackerId = intPar( pParameters[0] );
        vis2::Arrayf posOffset = floatArrayPar( pParameters[1] );
        
        ContourTrackListener* trackListener = ComManager::get().contourTrackListener();
        if( trackListener == NULL ) return;
        
        trackListener->setPositionOffset(trackerId, vis2::Vector3f( posOffset[0], posOffset[1], posOffset[2] ) );
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Contour Tracker Position Offset"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setContourTrackerPositionScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "if") && pParameters[0]->valueCount() == 1 && pParameters[1]->valueCount() == 3 )
    {
        int trackerId = intPar( pParameters[0] );
        vis2::Arrayf posScale = floatArrayPar( pParameters[1] );
        
        ContourTrackListener* trackListener = ComManager::get().contourTrackListener();
        if( trackListener == NULL ) return;
        
        trackListener->setPositionScale(trackerId, vis2::Vector3f( posScale[0], posScale[1], posScale[2] ) );
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Contour Tracker Position Offset"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setContourTrackerXYFlipped( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "ii") && pParameters[0]->valueCount() == 1 && pParameters[1]->valueCount() == 1 )
    {
        int trackerId = intPar( pParameters[0] );
        bool xyFlipped= intPar( pParameters[1] );
        
        ContourTrackListener* trackListener = ComManager::get().contourTrackListener();
        if( trackListener == NULL ) return;
        
        trackListener->setXYFlipped(trackerId, xyFlipped );
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Contour Tracker XY Flipped"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setContourTrackerBoundaryOffset( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "if") && pParameters[0]->valueCount() == 1 && pParameters[1]->valueCount() == 1 )
    {
        int trackerId = intPar( pParameters[0] );
        float boundaryOffset = floatPar( pParameters[1] );
        
        ContourTrackListener* trackListener = ComManager::get().contourTrackListener();
        if( trackListener == NULL ) return;
        
        trackListener->setBoundaryOffset(trackerId, boundaryOffset );
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Contour Tracker Boundary Offset"), __FILE__, __FUNCTION__, __LINE__ ));
}


void
ControlListener::addSkeletonAttachment( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "ssiis") && pParameters[2]->valueCount() == 1 && pParameters[3]->valueCount() == 1 )
    {
        base::String attachmentName = stringPar( pParameters[0] );
        base::String segmentName = stringPar( pParameters[1] );
        unsigned int massPointIndex = intPar( pParameters[2] );
        unsigned int skelIndex = intPar( pParameters[3] );
        base::String skelJointName = stringPar( pParameters[4] );
        
        BodySimulation::get().event().addEvent( new AddSkeletonAttachmentEvent( attachmentName, segmentName, massPointIndex, skelIndex, skelJointName ) );
    }
    else if( matchParameters( pParameters, "ssiisf") && pParameters[2]->valueCount() == 1 && pParameters[3]->valueCount() == 1 && pParameters[5]->valueCount() == 1 )
    {
        base::String attachmentName = stringPar( pParameters[0] );
        base::String segmentName = stringPar( pParameters[1] );
        unsigned int massPointIndex = intPar( pParameters[2] );
        unsigned int skelIndex = intPar( pParameters[3] );
        base::String skelJointName = stringPar( pParameters[4] );
        float duration = floatPar( pParameters[5] );
        
        BodySimulation::get().event().addEvent( new AddSkeletonAttachmentEvent( attachmentName, segmentName, massPointIndex, skelIndex, skelJointName, duration ) );
    }
    else if( matchParameters( pParameters, "ssiissfi") && pParameters[2]->valueCount() == 1 && pParameters[3]->valueCount() == 1 && pParameters[6]->valueCount() == 1 && pParameters[7]->valueCount() == 1 )
    {        
        base::String attachmentName = stringPar( pParameters[0] );
        base::String segmentName = stringPar( pParameters[1] );
        unsigned int springIndex = intPar( pParameters[2] );
        unsigned int skelIndex = intPar( pParameters[3] );
        base::String skelJoint1Name = stringPar( pParameters[4] );
        base::String skelJoint2Name = stringPar( pParameters[5] );
        float attachOffset = floatPar( pParameters[6] );
        bool mirrored = static_cast<bool>( intPar( pParameters[7] ) );
        
        BodySimulation::get().event().addEvent( new AddSkeletonAttachmentEvent( attachmentName, segmentName, springIndex, skelIndex, skelJoint1Name, skelJoint2Name, attachOffset, mirrored ) );
    }
    else if( matchParameters( pParameters, "ssiissfif") && pParameters[2]->valueCount() == 1 && pParameters[3]->valueCount() == 1 && pParameters[6]->valueCount() == 1 && pParameters[7]->valueCount() == 1 && pParameters[8]->valueCount() == 1 )
    {
        base::String attachmentName = stringPar( pParameters[0] );
        base::String segmentName = stringPar( pParameters[1] );
        unsigned int springIndex = intPar( pParameters[2] );
        unsigned int skelIndex = intPar( pParameters[3] );
        base::String skelJoint1Name = stringPar( pParameters[4] );
        base::String skelJoint2Name = stringPar( pParameters[5] );
        float attachOffset = floatPar( pParameters[6] );
        bool mirrored = static_cast<bool>( intPar( pParameters[7] ) );
        float duration = floatPar( pParameters[8] );
        
        BodySimulation::get().event().addEvent( new AddSkeletonAttachmentEvent( attachmentName, segmentName, springIndex, skelIndex, skelJoint1Name, skelJoint2Name, attachOffset, mirrored, duration ) );
    }
	else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Add Skeleton Attachment"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setSkeletonAttachmentOffset( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "sf") && pParameters[1]->valueCount() == 1 )
    {
        base::String attachmentName = stringPar( pParameters[0] );
        float attachOffset = floatPar( pParameters[1] );
        
        if( attachmentName.startsWith("_reg_") )
        {
            attachmentName = attachmentName.remove("_reg_");
            
            QVector< SkeletonAttachment* > attachments = BodySimulation::get().skeletonAttachments(attachmentName);
            int attachmentCount = attachments.size();
            
            for(int aI=0; aI<attachmentCount; ++aI)
            {
                attachmentName = attachments[aI]->name();
                
                BodySimulation::get().setSkeletonAttachmentOffset(attachmentName, attachOffset);
            }
        }
        else
        {
            BodySimulation::get().setSkeletonAttachmentOffset(attachmentName, attachOffset);
        }
    }
	else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Add Skeleton Attachment"), __FILE__, __FUNCTION__, __LINE__ ));
    
    // Spring3D* pSegmentSpring, MassPoint3D* pSkelPoint1, MassPoint3D* pSkelPoint2, float pAttachOffset

}

void
ControlListener::removeSkeletonAttachment( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "s") )
    {
        base::String attachmentName = stringPar( pParameters[0] );
        
        if( attachmentName.startsWith("_reg_") )
        {
            attachmentName = attachmentName.remove("_reg_");
            
            QVector< SkeletonAttachment* > attachments = BodySimulation::get().skeletonAttachments(attachmentName);
            int attachmentCount = attachments.size();
            
            for(int aI=0; aI<attachmentCount; ++aI)
            {
                attachmentName = attachments[aI]->name();
                
                BodySimulation::get().event().addEvent( new RemoveSkeletonAttachmentEvent( attachmentName ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new RemoveSkeletonAttachmentEvent( attachmentName ) );
        }
    }
	else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Remove Skeleton Attachment\n"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::addSkeletonTraceControl( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "issfffffi") && pParameters[0]->valueCount() == 1 &&pParameters[3]->valueCount() == 1 && pParameters[4]->valueCount() == 1 && pParameters[5]->valueCount() == 1 && pParameters[6]->valueCount() == 1 && pParameters[7]->valueCount() == 1 && pParameters[8]->valueCount() == 1 )
    {
        int skeletonId = intPar( pParameters[0] );
        base::String skeletonJointName = stringPar( pParameters[1] );
        base::String bodySegmentName = stringPar( pParameters[2] );
        float growthMinDistance = floatPar( pParameters[3] );
        float growthMaxDistance = floatPar( pParameters[4] );
        float growthWidth = floatPar( pParameters[5] );
        float growthDuration = floatPar( pParameters[6] );
        float growthInterval = floatPar( pParameters[7] );
        int growthMaxCount = intPar( pParameters[8] );
        
        BodySimulation::get().event().addEvent( new AddSkeletonTraceControlEvent(skeletonId, skeletonJointName, bodySegmentName, growthMinDistance, growthMaxDistance, growthWidth, growthDuration, growthInterval, growthMaxCount) );
        
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Add Skeleton Trace Control\n"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::removeSkeletonTraceControl( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "s")  )
    {
        base::String bodySegmentName = stringPar( pParameters[0] );
        
        BodySimulation::get().event().addEvent( new RemoveSkeletonTraceControlEvent(bodySegmentName) );
        
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Remove Skeleton Trace Control\n"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::createNeuron( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "fffffffi") && pParameters[0]->valueCount() == 1 && pParameters[1]->valueCount() == 1 && pParameters[2]->valueCount() == 1 && pParameters[3]->valueCount() == 1 && pParameters[4]->valueCount() == 1 && pParameters[5]->valueCount() == 1 && pParameters[6]->valueCount() == 1 && pParameters[7]->valueCount() == 1 ) // activity, minActivity, maxActivity, gain, decay, fireThreshold, fireDecay, int refractoryPeriod
    {
        float activity = floatPar( pParameters[0] );
        float minActivity = floatPar( pParameters[1] );
        float maxActivity = floatPar( pParameters[2] );
        float gain = floatPar( pParameters[3] );
        float decay = floatPar( pParameters[4] );
        float fireThreshold = floatPar( pParameters[5] );
        float fireDecay = floatPar( pParameters[6] );
        float refractoryPeriod = intPar( pParameters[7] );
        
        BodySimulation::get().event().addEvent( new CreateNeuronEvent( activity, minActivity, maxActivity, gain, decay, fireThreshold, fireDecay, refractoryPeriod ) );
    }
    else if( matchParameters( pParameters, "sfffffffi") && pParameters[1]->valueCount() == 1 && pParameters[2]->valueCount() == 1 && pParameters[3]->valueCount() == 1 && pParameters[4]->valueCount() == 1 && pParameters[5]->valueCount() == 1 && pParameters[6]->valueCount() == 1 && pParameters[7]->valueCount() == 1 && pParameters[8]->valueCount() == 1 ) // neuron name, activity, minActivity, maxActivity, gain, decay, fireThreshold, fireDecay, int refractoryPeriod
    {
        base::String neuronName = stringPar( pParameters[0] );
        float activity = floatPar( pParameters[1] );
        float minActivity = floatPar( pParameters[2] );
        float maxActivity = floatPar( pParameters[3] );
        float gain = floatPar( pParameters[4] );
        float decay = floatPar( pParameters[5] );
        float fireThreshold = floatPar( pParameters[6] );
        float fireDecay = floatPar( pParameters[7] );
        float refractoryPeriod = intPar( pParameters[8] );
        
        BodySimulation::get().event().addEvent( new CreateNeuronEvent( neuronName, activity, minActivity, maxActivity, gain, decay, fireThreshold, fireDecay, refractoryPeriod ) );
    }
	else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Create Neuron"), __FILE__, __FUNCTION__, __LINE__ ));
}


void
ControlListener::removeNeuron( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "s") ) // neuron name
    {
        base::String neuronName = stringPar( pParameters[0] );
        
        if( neuronName.startsWith("_reg_") )
        {
            neuronName = neuronName.remove("_reg_");
            
            QVector< Neuron* > neurons = NeuralSimulation::get().neurons(neuronName);
            int neuronCount = neurons.size();
            
            for(int nI=0; nI<neuronCount; ++nI)
            {
                neuronName = neurons[nI]->name();
                
                BodySimulation::get().event().addEvent( new RemoveNeuronEvent( neuronName ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new RemoveNeuronEvent( neuronName ) );
        }
    }
	else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Remove Neuron"), __FILE__, __FUNCTION__, __LINE__ ));
}


void
ControlListener::connectNeurons( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    // NeuralNode* pNode, float pScale, unsigned int pDela
    
    if( matchParameters( pParameters, "iifi") && pParameters[0]->valueCount() == 1 && pParameters[1]->valueCount() == 1 && pParameters[2]->valueCount() == 1 && pParameters[3]->valueCount() == 1 ) // neuronIndex1, neuronindex2, scale, delta
    {
        unsigned int neuronIndex1 = intPar( pParameters[0] );
        unsigned int neuronIndex2 = intPar( pParameters[1] );
        float scale = floatPar( pParameters[2] );
        unsigned int delta = intPar( pParameters[3] );
        
        BodySimulation::get().event().addEvent( new ConnectNeuronsEvent( neuronIndex1, neuronIndex2, scale, delta ) );
    }
    else if( matchParameters( pParameters, "ssfi") && pParameters[2]->valueCount() == 1 && pParameters[3]->valueCount() == 1 ) // neuron name 1, neuron name 2, scale, delta
    {
        base::String neuronName1 = stringPar( pParameters[0] );
        base::String neuronName2 = stringPar( pParameters[1] );
        float scale = floatPar( pParameters[2] );
        unsigned int delta = intPar( pParameters[3] );
        
        if( neuronName1.startsWith("_reg_") )
        {
            neuronName1 = neuronName1.remove("_reg_");
            
            QVector< Neuron* > neurons1 = NeuralSimulation::get().neurons(neuronName1);
            int neuronCount = neurons1.size();
            
            for(int nI=0; nI<neuronCount; ++nI)
            {
                neuronName1 = neurons1[nI]->name();
                
                BodySimulation::get().event().addEvent( new ConnectNeuronsEvent( neuronName1, neuronName2, scale, delta ) );
            }
        }
        else if( neuronName2.startsWith("_reg_") )
        {
            neuronName2 = neuronName2.remove("_reg_");
            
            QVector< Neuron* > neurons2 = NeuralSimulation::get().neurons(neuronName2);
            int neuronCount = neurons2.size();
            
            for(int nI=0; nI<neuronCount; ++nI)
            {
                neuronName2 = neurons2[nI]->name();
                
                BodySimulation::get().event().addEvent( new ConnectNeuronsEvent( neuronName1, neuronName2, scale, delta ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new ConnectNeuronsEvent( neuronName1, neuronName2, scale, delta ) );
        }
    }
	else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Connect Neurons"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::disconnectNeurons( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    // NeuralNode* pNode, float pScale, unsigned int pDela
    
    if( matchParameters( pParameters, "ii") && pParameters[0]->valueCount() == 1 && pParameters[1]->valueCount() == 1 ) // neuronIndex1, neuronindex2
    {
        unsigned int neuronIndex1 = intPar( pParameters[0] );
        unsigned int neuronIndex2 = intPar( pParameters[1] );
        
        BodySimulation::get().event().addEvent( new DisconnectNeuronsEvent( neuronIndex1, neuronIndex2 ) );
    }
    else if( matchParameters( pParameters, "ss") ) // neuron name 1, neuron name 2
    {
        base::String neuronName1 = stringPar( pParameters[0] );
        base::String neuronName2 = stringPar( pParameters[1] );
        
        if( neuronName1.startsWith("_reg_") )
        {
            neuronName1 = neuronName1.remove("_reg_");
            
            QVector< Neuron* > neurons1 = NeuralSimulation::get().neurons(neuronName1);
            int neuronCount = neurons1.size();
            
            for(int nI=0; nI<neuronCount; ++nI)
            {
                neuronName1 = neurons1[nI]->name();
                
                BodySimulation::get().event().addEvent( new DisconnectNeuronsEvent( neuronName1, neuronName2 ) );
            }
        }
        else if( neuronName2.startsWith("_reg_") )
        {
            neuronName2 = neuronName2.remove("_reg_");
            
            QVector< Neuron* > neurons2 = NeuralSimulation::get().neurons(neuronName2);
            int neuronCount = neurons2.size();
            
            for(int nI=0; nI<neuronCount; ++nI)
            {
                neuronName2 = neurons2[nI]->name();
                
                BodySimulation::get().event().addEvent( new DisconnectNeuronsEvent( neuronName1, neuronName2 ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new DisconnectNeuronsEvent( neuronName1, neuronName2 ) );
        }
    }
	else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Disconnect Neurons"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setNeuronActivity( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "sf") && pParameters[1]->valueCount() == 1 ) // neuron name, activity
    {
        base::String neuronName = stringPar( pParameters[0] );
        float activity = floatPar( pParameters[1] );
        
        if( neuronName.startsWith("_reg_") )
        {
            neuronName = neuronName.remove("_reg_");
            
            QVector< Neuron* > neurons = NeuralSimulation::get().neurons(neuronName);
            int neuronCount = neurons.size();
            
            for(int nI=0; nI<neuronCount; ++nI)
            {
                neurons[nI]->setActivity(activity);
            }
        }
        else
        {
            Neuron* neuron = NeuralSimulation::get().neuron( neuronName );
            if( neuron == NULL ) return;
            
            neuron->setActivity(activity);
        }
    }
	else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Neuron Activity"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::addNeuronActivity( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "sf") && pParameters[1]->valueCount() == 1 ) // neuron name, activity
    {
        base::String neuronName = stringPar( pParameters[0] );
        float activity = floatPar( pParameters[1] );
        
        if( neuronName.startsWith("_reg_") )
        {
            neuronName = neuronName.remove("_reg_");
            
            QVector< Neuron* > neurons = NeuralSimulation::get().neurons(neuronName);
            int neuronCount = neurons.size();
            
            for(int nI=0; nI<neuronCount; ++nI)
            {
                neurons[nI]->addActivity(activity);
            }
        }
        else
        {
            Neuron* neuron = NeuralSimulation::get().neuron( neuronName );
            if( neuron == NULL ) return;
            
            neuron->addActivity(activity);
        }
    }
	else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Add Neuron Activity"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setNeuronMinActivity( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "sf") && pParameters[1]->valueCount() == 1 ) // neuron name, min activity
    {
        base::String neuronName = stringPar( pParameters[0] );
        float minActivity = floatPar( pParameters[1] );
        
        if( neuronName.startsWith("_reg_") )
        {
            neuronName = neuronName.remove("_reg_");
            
            QVector< Neuron* > neurons = NeuralSimulation::get().neurons(neuronName);
            int neuronCount = neurons.size();
            
            for(int nI=0; nI<neuronCount; ++nI)
            {
                neurons[nI]->setMinActivity(minActivity);
            }
        }
        else
        {
            Neuron* neuron = NeuralSimulation::get().neuron( neuronName );
            if( neuron == NULL ) return;
            
            neuron->setMinActivity(minActivity);
        }
    }
	else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Neuron Min Activity"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setNeuronMaxActivity( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "sf") && pParameters[1]->valueCount() == 1 ) // neuron name, max activity
    {
        base::String neuronName = stringPar( pParameters[0] );
        float maxActivity = floatPar( pParameters[1] );
        
        if( neuronName.startsWith("_reg_") )
        {
            neuronName = neuronName.remove("_reg_");
            
            QVector< Neuron* > neurons = NeuralSimulation::get().neurons(neuronName);
            int neuronCount = neurons.size();
            
            for(int nI=0; nI<neuronCount; ++nI)
            {
                neurons[nI]->setMaxActivity(maxActivity);
            }
        }
        else
        {
            Neuron* neuron = NeuralSimulation::get().neuron( neuronName );
            if( neuron == NULL ) return;
            
            neuron->setMaxActivity(maxActivity);
        }
    }
	else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Neuron Max Activity"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setNeuronGain( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "sf") && pParameters[1]->valueCount() == 1 ) // neuron name, gain
    {
        base::String neuronName = stringPar( pParameters[0] );
        float gain = floatPar( pParameters[1] );
        
        if( neuronName.startsWith("_reg_") )
        {
            neuronName = neuronName.remove("_reg_");
            
            QVector< Neuron* > neurons = NeuralSimulation::get().neurons(neuronName);
            int neuronCount = neurons.size();
            
            for(int nI=0; nI<neuronCount; ++nI)
            {
                neurons[nI]->setGain(gain);
            }
        }
        else
        {
            Neuron* neuron = NeuralSimulation::get().neuron( neuronName );
            if( neuron == NULL ) return;
            
            neuron->setGain(gain);
        }
    }
	else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Neuron Gain"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setNeuronDecay( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "sf") && pParameters[1]->valueCount() == 1 ) // neuron name, decay
    {
        base::String neuronName = stringPar( pParameters[0] );
        float decay = floatPar( pParameters[1] );
        
        if( neuronName.startsWith("_reg_") )
        {
            neuronName = neuronName.remove("_reg_");
            
            QVector< Neuron* > neurons = NeuralSimulation::get().neurons(neuronName);
            int neuronCount = neurons.size();
            
            for(int nI=0; nI<neuronCount; ++nI)
            {
                neurons[nI]->setDecay(decay);
            }
        }
        else
        {
            Neuron* neuron = NeuralSimulation::get().neuron( neuronName );
            if( neuron == NULL ) return;
            
            neuron->setDecay(decay);
        }
    }
	else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Neuron Decay"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setNeuronFireThreshold( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "sf") && pParameters[1]->valueCount() == 1 ) // neuron name, fire threshold
    {
        base::String neuronName = stringPar( pParameters[0] );
        float fireThreshold = floatPar( pParameters[1] );
        
        if( neuronName.startsWith("_reg_") )
        {
            neuronName = neuronName.remove("_reg_");
            
            QVector< Neuron* > neurons = NeuralSimulation::get().neurons(neuronName);
            int neuronCount = neurons.size();
            
            for(int nI=0; nI<neuronCount; ++nI)
            {
                neurons[nI]->setFireThreshold(fireThreshold);
            }
        }
        else
        {
            Neuron* neuron = NeuralSimulation::get().neuron( neuronName );
            if( neuron == NULL ) return;
            
            neuron->setFireThreshold(fireThreshold);
        }
    }
	else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Neuron Fire Threshold"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setNeuronFireDecay( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "sf") && pParameters[1]->valueCount() == 1 ) // neuron name, fire decay
    {
        base::String neuronName = stringPar( pParameters[0] );
        float fireDecay = floatPar( pParameters[1] );
        
        if( neuronName.startsWith("_reg_") )
        {
            neuronName = neuronName.remove("_reg_");
            
            QVector< Neuron* > neurons = NeuralSimulation::get().neurons(neuronName);
            int neuronCount = neurons.size();
            
            for(int nI=0; nI<neuronCount; ++nI)
            {
                neurons[nI]->setFireDecay(fireDecay);
            }
        }
        else
        {
            Neuron* neuron = NeuralSimulation::get().neuron( neuronName );
            if( neuron == NULL ) return;
            
            neuron->setFireDecay(fireDecay);
        }
    }
	else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Neuron Fire Decay"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setNeuronRefractoryPeriod( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "si") && pParameters[1]->valueCount() == 1 ) // neuron name, refractory period
    {
        base::String neuronName = stringPar( pParameters[0] );
        int refractoryPeriod = intPar( pParameters[1] );
        
        if( neuronName.startsWith("_reg_") )
        {
            neuronName = neuronName.remove("_reg_");
            
            QVector< Neuron* > neurons = NeuralSimulation::get().neurons(neuronName);
            int neuronCount = neurons.size();
            
            for(int nI=0; nI<neuronCount; ++nI)
            {
                neurons[nI]->setRefractoryPeriod(refractoryPeriod);
            }
        }
        else
        {
            Neuron* neuron = NeuralSimulation::get().neuron( neuronName );
            if( neuron == NULL ) return;
            
            neuron->setRefractoryPeriod(refractoryPeriod);
        }
    }
	else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Neuron Refractory Period"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setNeuralConnectionScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "ssf") && pParameters[2]->valueCount() == 1 ) // neuron 1 name, neuron 2 name, connection scale
    {
        base::String neuron1Name = stringPar( pParameters[0] );
        base::String neuron2Name = stringPar( pParameters[1] );
        float scale = floatPar( pParameters[2] );
        
        if( neuron1Name.startsWith("_reg_") || neuron2Name.startsWith("_reg_") )
        {
            if( neuron1Name.startsWith("_reg_") ) neuron1Name = neuron1Name.remove("_reg_");
            if( neuron2Name.startsWith("_reg_") ) neuron2Name = neuron2Name.remove("_reg_");
            
            QVector< NeuralConnection* > connections = NeuralSimulation::get().connections(neuron1Name, neuron2Name );
            int connectionCount = connections.size();
            
            for(int cI=0; cI<connectionCount; ++cI)
            {
                connections[cI]->setScale(scale);
            }
        }
        else
        {
            NeuralConnection* connection = NeuralSimulation::get().connection( neuron1Name, neuron2Name );
            if( connection == NULL ) return;
            
            connection->setScale(scale);
        }
    }
	else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Neural Connection Scale"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setNeuralConnectionDelay( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "ssi") && pParameters[2]->valueCount() == 1 ) // neuron 1 name, neuron 2 name, connection delay
    {
        base::String neuron1Name = stringPar( pParameters[0] );
        base::String neuron2Name = stringPar( pParameters[1] );
        int delay = intPar( pParameters[2] );
        
        if( neuron1Name.startsWith("_reg_") || neuron2Name.startsWith("_reg_") )
        {
            if( neuron1Name.startsWith("_reg_") ) neuron1Name = neuron1Name.remove("_reg_");
            if( neuron2Name.startsWith("_reg_") ) neuron2Name = neuron2Name.remove("_reg_");
            
            QVector< NeuralConnection* > connections = NeuralSimulation::get().connections(neuron1Name, neuron2Name );
            int connectionCount = connections.size();
            
            for(int cI=0; cI<connectionCount; ++cI)
            {
                connections[cI]->setDelay(delay);
            }
        }
        else
        {
            NeuralConnection* connection = NeuralSimulation::get().connection( neuron1Name, neuron2Name );
            if( connection == NULL ) return;
            
            connection->setDelay(delay);
        }
    }
	else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Neural Connection Delay"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::createDirMotor( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "sssiff" ) && pParameters[3]->valueCount() == 1 && pParameters[4]->valueCount() == 3 && pParameters[5]->valueCount() == 3 ) // motorNeuronName, neuronName, segmentName, springIndex, minDir, maxDir
    {
        base::String motorNeuronName = stringPar( pParameters[0] );
        base::String neuronName = stringPar( pParameters[1] );
        base::String segmentName = stringPar( pParameters[2] );
        unsigned int springIndex = intPar( pParameters[3] );
        
        vis2::Arrayf minDir = floatArrayPar( pParameters[4] );
        vis2::Arrayf maxDir = floatArrayPar( pParameters[5] );
        
        BodySimulation::get().event().addEvent( new CreateDirMotorEvent( motorNeuronName, neuronName, segmentName, springIndex, vis2::Vector3f( minDir.m ), vis2::Vector3f( maxDir.m ) ) );
    }
    else if( matchParameters( pParameters, "sssifff" ) && pParameters[3]->valueCount() == 1 && pParameters[4]->valueCount() == 3 && pParameters[5]->valueCount() == 3 && pParameters[6]->valueCount() == 1 ) // motorNeuronName, neuronName, segmentName, springIndex, minDir, maxDir, duration
    {
        base::String motorNeuronName = stringPar( pParameters[0] );
        base::String neuronName = stringPar( pParameters[1] );
        base::String segmentName = stringPar( pParameters[2] );
        unsigned int springIndex = intPar( pParameters[3] );
        vis2::Arrayf minDir = floatArrayPar( pParameters[4] );
        vis2::Arrayf maxDir = floatArrayPar( pParameters[5] );
        float duration = floatPar( pParameters[6] );
        
        BodySimulation::get().event().addEvent( new CreateDirMotorEvent( motorNeuronName, neuronName, segmentName, springIndex, vis2::Vector3f( minDir.m ), vis2::Vector3f( maxDir.m ), duration ) );
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Add Dir Motor"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::createLengthMotor( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "sssiff" ) && pParameters[3]->valueCount() == 1 && pParameters[4]->valueCount() == 1 && pParameters[5]->valueCount() == 1 ) // motorNeuronName, neuronName, segmentName, springIndex, minLength, maxLength
    {
        base::String motorNeuronName = stringPar( pParameters[0] );
        base::String neuronName = stringPar( pParameters[1] );
        base::String segmentName = stringPar( pParameters[2] );
        unsigned int springIndex = intPar( pParameters[3] );
    
        float minLength = floatPar( pParameters[4] );
        float maxLength = floatPar( pParameters[5] );
        
        BodySimulation::get().event().addEvent( new CreateLengthMotorEvent( motorNeuronName, neuronName, segmentName, springIndex, minLength, maxLength ) );
    }
    else if( matchParameters( pParameters, "sssifff" ) && pParameters[3]->valueCount() == 1 && pParameters[4]->valueCount() == 1 && pParameters[5]->valueCount() == 1 && pParameters[6]->valueCount() == 1 ) // motorNeuronName, neuronName, segmentName, springIndex, minLength, maxLength, duration
    {
        base::String motorNeuronName = stringPar( pParameters[0] );
        base::String neuronName = stringPar( pParameters[1] );
        base::String segmentName = stringPar( pParameters[2] );
        unsigned int springIndex = intPar( pParameters[3] );
        
        float minLength = floatPar( pParameters[4] );
        float maxLength = floatPar( pParameters[5] );
        float duration = floatPar( pParameters[6] );
        
        BodySimulation::get().event().addEvent( new CreateLengthMotorEvent( motorNeuronName, neuronName, segmentName, springIndex, minLength, maxLength, duration ) );
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Add Length Motor"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::removeMotor( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "s" ) ) // motorNeuronName
    {
        base::String motorNeuronName = stringPar( pParameters[0] );
        
        if( motorNeuronName.startsWith("_reg_") )
        {
            motorNeuronName = motorNeuronName.remove("_reg_");
            QVector< MotorNeuron* > motorNeurons = BodySimulation::get().motorNeurons(motorNeuronName);
            int motorNeuronCount = motorNeurons.size();
            
            for(int mnI=0; mnI<motorNeuronCount; ++mnI)
            {
                BodySimulation::get().event().addEvent( new RemoveMotorEvent( motorNeurons[mnI]->name() ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new RemoveMotorEvent( motorNeuronName ) );
        }
    }
    else if( matchParameters( pParameters, "sf" ) && pParameters[1]->valueCount() == 1 ) // motorNeuronName, duration
    {
        base::String motorNeuronName = stringPar( pParameters[0] );
        float duration = floatPar( pParameters[1] );
     
        if( motorNeuronName.startsWith("_reg_") )
        {
            motorNeuronName = motorNeuronName.remove("_reg_");
            QVector< MotorNeuron* > motorNeurons = BodySimulation::get().motorNeurons(motorNeuronName);
            int motorNeuronCount = motorNeurons.size();
            
            for(int mnI=0; mnI<motorNeuronCount; ++mnI)
            {
                BodySimulation::get().event().addEvent( new RemoveMotorEvent( motorNeurons[mnI]->name(), duration ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new RemoveMotorEvent( motorNeuronName, duration ) );
        }
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Remove Motor"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setMotorDir( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "sff" ) && pParameters[1]->valueCount() == 3 && pParameters[2]->valueCount() == 3) // motorNeuronName, minDir, maxDir
    {
        base::String motorNeuronName = stringPar( pParameters[0] );
        vis2::Arrayf minDir = floatArrayPar( pParameters[1] );
        vis2::Arrayf maxDir = floatArrayPar( pParameters[2] );
        
        if( motorNeuronName.startsWith("_reg_") )
        {
            motorNeuronName = motorNeuronName.remove("_reg_");
            
            QVector< MotorNeuron* > motorNeurons = BodySimulation::get().motorNeurons(motorNeuronName);
            int motorNeuronCount = motorNeurons.size();
            
            for(int mnI=0; mnI<motorNeuronCount; ++mnI)
            {
                DirMotor* dirMotor = dynamic_cast<DirMotor*>( motorNeurons[mnI] );
                if( dirMotor == NULL ) continue;
                
                dirMotor->setMinDirection( vis2::Vector3f( minDir.m ) );
                dirMotor->setMaxDirection( vis2::Vector3f( maxDir.m ) );
            }
        }
        else
        {
            MotorNeuron* motorNeuron = BodySimulation::get().motorNeuron( motorNeuronName );
            if( motorNeuron == NULL ) return;
            
            DirMotor* dirMotor = dynamic_cast<DirMotor*>( motorNeuron );
            if( dirMotor == NULL ) return;
            
            dirMotor->setMinDirection( vis2::Vector3f( minDir.m ) );
            dirMotor->setMaxDirection( vis2::Vector3f( maxDir.m ) );
        }
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Motor Dir"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setMotorLength( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "sff" ) && pParameters[1]->valueCount() == 1 && pParameters[2]->valueCount() == 1) // motorNeuronName, minLength, maxLength
    {
        base::String motorNeuronName = stringPar( pParameters[0] );
        float minLength = floatPar( pParameters[1] );
        float maxLength = floatPar( pParameters[2] );
        
        if( motorNeuronName.startsWith("_reg_") )
        {
            motorNeuronName = motorNeuronName.remove("_reg_");
            
            QVector< MotorNeuron* > motorNeurons = BodySimulation::get().motorNeurons(motorNeuronName);
            int motorNeuronCount = motorNeurons.size();
            
            for(int mnI=0; mnI<motorNeuronCount; ++mnI)
            {
                LengthMotor* lengthMotor = dynamic_cast<LengthMotor*>( motorNeurons[mnI] );
                if( lengthMotor == NULL ) continue;
                
                lengthMotor->setMinLength( minLength );
                lengthMotor->setMaxLength( maxLength );
            }
        }
        else
        {
            MotorNeuron* motorNeuron = BodySimulation::get().motorNeuron( motorNeuronName );
            if( motorNeuron == NULL ) return;
            
            LengthMotor* lengthMotor = dynamic_cast<LengthMotor*>( motorNeuron );
            if( lengthMotor == NULL ) return;
            
            lengthMotor->setMinLength( minLength );
            lengthMotor->setMaxLength( maxLength );
        }
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Motor Length"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setMotorEffectScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{    
    if( matchParameters( pParameters, "sf" ) && pParameters[1]->valueCount() == 1) // motorNeuronName, effectScale
    {        
        base::String motorNeuronName = stringPar( pParameters[0] );
        float motorEffectScale = floatPar( pParameters[1] );
        
        if( motorNeuronName.startsWith("_reg_") )
        {
            motorNeuronName = motorNeuronName.remove("_reg_");
            
            //std::cout << "motor name " << motorNeuronName.toStdString() << "\n";
            
            QVector< MotorNeuron* > motorNeurons = BodySimulation::get().motorNeurons(motorNeuronName);
            int motorNeuronCount = motorNeurons.size();
            
            //std::cout << "motorNeuronCount " << motorNeuronCount << "\n";
            
            for(int mnI=0; mnI<motorNeuronCount; ++mnI)
            {
                //std::cout << "mnI " << mnI << " motor neuron " << motorNeurons[mnI]->name().toStdString() << "\n";
                
                motorNeurons[mnI]->setEffectScale(motorEffectScale);
            }
        }
        else
        {
            MotorNeuron* motorNeuron = BodySimulation::get().motorNeuron( motorNeuronName );
            if( motorNeuron == NULL ) return;
            
            motorNeuron->setEffectScale(motorEffectScale);
        }
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Motor Effect Scale"), __FILE__, __FUNCTION__, __LINE__ ));
}


void
ControlListener::createDirSensor( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "sssiff" ) && pParameters[3]->valueCount() == 1 && pParameters[4]->valueCount() == 3 && pParameters[5]->valueCount() == 3 ) // sensorNeuronName, neuronName, segmentName, springIndex, minDir, maxDir
    {
        base::String sensorNeuronName = stringPar( pParameters[0] );
        base::String neuronName = stringPar( pParameters[1] );
        base::String segmentName = stringPar( pParameters[2] );
        unsigned int springIndex = intPar( pParameters[3] );
        
        vis2::Arrayf minDir = floatArrayPar( pParameters[4] );
        vis2::Arrayf maxDir = floatArrayPar( pParameters[5] );
        
        BodySimulation::get().event().addEvent( new CreateDirSensorEvent( sensorNeuronName, neuronName, segmentName, springIndex, vis2::Vector3f( minDir.m ), vis2::Vector3f( maxDir.m ) ) );
    }
    else if( matchParameters( pParameters, "sssifff" ) && pParameters[3]->valueCount() == 1 && pParameters[4]->valueCount() == 3 && pParameters[5]->valueCount() == 3 && pParameters[6]->valueCount() == 1 ) // sensorNeuronName, neuronName, segmentName, springIndex, minDir, maxDir, duration
    {
        base::String sensorNeuronName = stringPar( pParameters[0] );
        base::String neuronName = stringPar( pParameters[1] );
        base::String segmentName = stringPar( pParameters[2] );
        unsigned int springIndex = intPar( pParameters[3] );
        vis2::Arrayf minDir = floatArrayPar( pParameters[4] );
        vis2::Arrayf maxDir = floatArrayPar( pParameters[5] );
        float duration = floatPar( pParameters[6] );
        
        BodySimulation::get().event().addEvent( new CreateDirSensorEvent( sensorNeuronName, neuronName, segmentName, springIndex, vis2::Vector3f( minDir.m ), vis2::Vector3f( maxDir.m ), duration ) );
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Add Dir Sensor"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::createLengthSensor( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "sssiff" ) && pParameters[3]->valueCount() == 1 && pParameters[4]->valueCount() == 1 && pParameters[5]->valueCount() == 1 ) // sensorNeuronName, neuronName, segmentName, springIndex, minLength, maxLength
    {
        base::String sensorNeuronName = stringPar( pParameters[0] );
        base::String neuronName = stringPar( pParameters[1] );
        base::String segmentName = stringPar( pParameters[2] );
        unsigned int springIndex = intPar( pParameters[3] );
        
        float minLength = floatPar( pParameters[4] );
        float maxLength = floatPar( pParameters[5] );
        
        BodySimulation::get().event().addEvent( new CreateLengthMotorEvent( sensorNeuronName, neuronName, segmentName, springIndex, minLength, maxLength ) );
    }
    else if( matchParameters( pParameters, "sssifff" ) && pParameters[3]->valueCount() == 1 && pParameters[4]->valueCount() == 1 && pParameters[5]->valueCount() == 1 && pParameters[6]->valueCount() == 1 ) // sensorNeuronName, neuronName, segmentName, springIndex, minLength, maxLength, duration
    {
        base::String sensorNeuronName = stringPar( pParameters[0] );
        base::String neuronName = stringPar( pParameters[1] );
        base::String segmentName = stringPar( pParameters[2] );
        unsigned int springIndex = intPar( pParameters[3] );
        
        float minLength = floatPar( pParameters[4] );
        float maxLength = floatPar( pParameters[5] );
        float duration = floatPar( pParameters[6] );
        
        BodySimulation::get().event().addEvent( new CreateLengthMotorEvent( sensorNeuronName, neuronName, segmentName, springIndex, minLength, maxLength, duration ) );
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Add Length Sensor"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::removeSensor( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "s" ) ) // sensorNeuronName
    {
        base::String sensorNeuronName = stringPar( pParameters[0] );
        
        if( sensorNeuronName.startsWith("_reg_") )
        {
            sensorNeuronName = sensorNeuronName.remove("_reg_");
            QVector< SensorNeuron* > sensorNeurons = BodySimulation::get().sensorNeurons(sensorNeuronName);
            int sensorNeuronCount = sensorNeurons.size();
            
            for(int snI=0; snI<sensorNeuronCount; ++snI)
            {
                BodySimulation::get().event().addEvent( new RemoveSensorEvent( sensorNeurons[snI]->name() ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new RemoveSensorEvent( sensorNeuronName ) );
        }
    }
    else if( matchParameters( pParameters, "sf" ) && pParameters[1]->valueCount() == 1 ) // sensorNeuronName, duration
    {
        base::String sensorNeuronName = stringPar( pParameters[0] );
        float duration = floatPar( pParameters[1] );
        
        if( sensorNeuronName.startsWith("_reg_") )
        {
            sensorNeuronName = sensorNeuronName.remove("_reg_");
            QVector< SensorNeuron* > sensorNeurons = BodySimulation::get().sensorNeurons(sensorNeuronName);
            int sensorNeuronCount = sensorNeurons.size();
            
            for(int snI=0; snI<sensorNeuronCount; ++snI)
            {
                BodySimulation::get().event().addEvent( new RemoveSensorEvent( sensorNeurons[snI]->name(), duration ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new RemoveSensorEvent( sensorNeuronName, duration ) );
        }
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Remove Sensor"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setSensorDir( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "sff" ) && pParameters[1]->valueCount() == 3 && pParameters[2]->valueCount() == 3) // sensorNeuronName, minDir, maxDir
    {
        base::String sensorNeuronName = stringPar( pParameters[0] );
        vis2::Arrayf minDir = floatArrayPar( pParameters[1] );
        vis2::Arrayf maxDir = floatArrayPar( pParameters[2] );
        
        if( sensorNeuronName.startsWith("_reg_") )
        {
            sensorNeuronName = sensorNeuronName.remove("_reg_");
            
            QVector< SensorNeuron* > sensorNeurons = BodySimulation::get().sensorNeurons(sensorNeuronName);
            int sensorNeuronCount = sensorNeurons.size();
            
            for(int snI=0; snI<sensorNeuronCount; ++snI)
            {
                DirSensor* dirSensor = dynamic_cast<DirSensor*>( sensorNeurons[snI] );
                if( dirSensor == NULL ) continue;
                
                dirSensor->setMinDirection( vis2::Vector3f( minDir.m ) );
                dirSensor->setMaxDirection( vis2::Vector3f( maxDir.m ) );
            }
        }
        else
        {
            SensorNeuron* sensorNeuron = BodySimulation::get().sensorNeuron( sensorNeuronName );
            if( sensorNeuron == NULL ) return;
            
            DirSensor* dirSensor = dynamic_cast<DirSensor*>( sensorNeuron );
            if( dirSensor == NULL ) return;
            
            dirSensor->setMinDirection( vis2::Vector3f( minDir.m ) );
            dirSensor->setMaxDirection( vis2::Vector3f( maxDir.m ) );
        }
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Sensor Dir"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setSensorLength( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "sff" ) && pParameters[1]->valueCount() == 1 && pParameters[2]->valueCount() == 1) // sensorNeuronName, minLength, maxLength
    {
        base::String sensorNeuronName = stringPar( pParameters[0] );
        float minLength = floatPar( pParameters[1] );
        float maxLength = floatPar( pParameters[2] );
        
        if( sensorNeuronName.startsWith("_reg_") )
        {
            sensorNeuronName = sensorNeuronName.remove("_reg_");
            
            QVector< SensorNeuron* > sensorNeurons = BodySimulation::get().sensorNeurons(sensorNeuronName);
            int sensorNeuronCount = sensorNeurons.size();
            
            for(int snI=0; snI<sensorNeuronCount; ++snI)
            {
                LengthSensor* lengthSensor = dynamic_cast<LengthSensor*>( sensorNeurons[snI] );
                if( lengthSensor == NULL ) continue;
                
                lengthSensor->setMinLength( minLength );
                lengthSensor->setMaxLength( maxLength );
            }
        }
        else
        {
            SensorNeuron* sensorNeuron = BodySimulation::get().sensorNeuron( sensorNeuronName );
            if( sensorNeuron == NULL ) return;
            
            LengthSensor* lengthSensor = dynamic_cast<LengthSensor*>( sensorNeuron );
            if( lengthSensor == NULL ) return;
            
            lengthSensor->setMinLength( minLength );
            lengthSensor->setMaxLength( maxLength );
        }
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Sensor Length"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::addBoundary( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "sf" ) && pParameters[1]->valueCount() >= 6 && pParameters[1]->valueCount() % 2 == 0 )
     {
         base::String boundaryName = stringPar( pParameters[0] );
         vis2::Arrayf boundaryVertices = floatArrayPar( pParameters[1] );
         
         Boundary* boundary = BodySimulation::get().boundary(boundaryName);
         
         if( boundary == NULL )
         {
             BodySimulation::get().event().addEvent( new AddBoundaryEvent( boundaryName,  boundaryVertices, true ) );
         }
         else
         {
             BodySimulation::get().event().addEvent( new SetBoundaryContourEvent( boundaryName,  boundaryVertices ) );
         }
     }
    else if( matchParameters( pParameters, "sfi" ) && pParameters[1]->valueCount() >= 6 && pParameters[1]->valueCount() % 2 == 0 && pParameters[2]->valueCount() == 1 )
    {
        base::String boundaryName = stringPar( pParameters[0] );
        vis2::Arrayf boundaryVertices = floatArrayPar( pParameters[1] );
        bool outsideBoundary = static_cast<bool>( intPar( pParameters[2] ) );
        
        Boundary* boundary = BodySimulation::get().boundary(boundaryName);
        
        if( boundary == NULL )
        {
            BodySimulation::get().event().addEvent( new AddBoundaryEvent( boundaryName,  boundaryVertices, outsideBoundary ) );
        }
        else
        {
            BodySimulation::get().event().addEvent( new SetBoundaryContourEvent( boundaryName,  boundaryVertices ) );
            boundary->setOuterBoundary(outsideBoundary);
            
        }
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Add Boundary"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::removeBoundary( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "s" ) )
    {
        base::String boundaryName = stringPar( pParameters[0] );

        BodySimulation::get().event().addEvent( new RemoveBoundaryEvent( boundaryName ) );
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Remove Boundary"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setBoundaryContour( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "sf" ) && pParameters[1]->valueCount() >= 6 && pParameters[1]->valueCount() % 2 == 0 )
    {
        base::String boundaryName = stringPar( pParameters[0] );
        vis2::Arrayf boundaryVertices = floatArrayPar( pParameters[1] );
        
        BodySimulation::get().event().addEvent( new SetBoundaryContourEvent( boundaryName,  boundaryVertices ) );
    }
    else if( matchParameters( pParameters, "sff" ) && pParameters[1]->valueCount() >= 6 && pParameters[1]->valueCount() % 2 == 0 && pParameters[2]->valueCount() == 1 )
    {
        base::String boundaryName = stringPar( pParameters[0] );
        vis2::Arrayf boundaryVertices = floatArrayPar( pParameters[1] );
        float duration = floatPar( pParameters[2] );
        
        BodySimulation::get().event().addEvent( new SetBoundaryContourEvent( boundaryName,  boundaryVertices, duration ) );
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Boundary Contour"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setBoundaryDepth( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "sf" ) && pParameters[1]->valueCount() == 2 )
    {
        base::String boundaryName = stringPar( pParameters[0] );
        vis2::Arrayf boundaryDepth = floatArrayPar( pParameters[1] );
        
        if( boundaryName.startsWith("_reg_") )
        {
            boundaryName = boundaryName.remove("_reg_");
            
            QVector< Boundary* > boundaries = BodySimulation::get().boundaries(boundaryName);
            
            int boundaryCount = boundaries.size();
            
            for(int bI=0; bI<boundaryCount; ++bI)
            {
                BodySimulation::get().event().addEvent( new SetBoundaryDepthEvent( boundaries[bI]->name(), vis2::Vector2f( boundaryDepth.m[0], boundaryDepth.m[1] ) ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new SetBoundaryDepthEvent( boundaryName, vis2::Vector2f( boundaryDepth.m[0], boundaryDepth.m[1] ) ) );
        }
    }
    else if( matchParameters( pParameters, "sff" ) && pParameters[1]->valueCount() == 2 && pParameters[2]->valueCount() == 1 )
    {
        base::String boundaryName = stringPar( pParameters[0] );
        vis2::Arrayf boundaryDepth = floatArrayPar( pParameters[1] );
        float duration = floatPar( pParameters[2] );
        
        if( boundaryName.startsWith("_reg_") )
        {
            boundaryName = boundaryName.remove("_reg_");
            
            QVector< Boundary* > boundaries = BodySimulation::get().boundaries(boundaryName);
            
            int boundaryCount = boundaries.size();
            
            for(int bI=0; bI<boundaryCount; ++bI)
            {
                BodySimulation::get().event().addEvent( new SetBoundaryDepthEvent( boundaries[bI]->name(), vis2::Vector2f( boundaryDepth.m[0], boundaryDepth.m[1] ), duration ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new SetBoundaryDepthEvent( boundaryName, vis2::Vector2f( boundaryDepth.m[0], boundaryDepth.m[1] ), duration ) );
        }
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Boundary Depth"), __FILE__, __FUNCTION__, __LINE__ ));

}

void
ControlListener::setBoundaryOuter( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "si" ) && pParameters[1]->valueCount() == 1 )
    {
        base::String boundaryName = stringPar( pParameters[0] );
        bool boundaryOuter = static_cast<bool>( intPar( pParameters[1] ) );
        
        if( boundaryName.startsWith("_reg_") )
        {
            boundaryName = boundaryName.remove("_reg_");
            
            QVector< Boundary* > boundaries = BodySimulation::get().boundaries(boundaryName);
            
            int boundaryCount = boundaries.size();
            
            for(int bI=0; bI<boundaryCount; ++bI)
            {
                boundaries[bI]->setOuterBoundary(boundaryOuter);
            }
        }
        else
        {
            Boundary* boundary = BodySimulation::get().boundary(boundaryName);
            
            if( boundary != NULL ) boundary->setOuterBoundary(boundaryOuter);
        }
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Boundary Outer"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setBoundaryActive( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "si" ) && pParameters[1]->valueCount() == 1 )
    {
        base::String boundaryName = stringPar( pParameters[0] );
        bool boundaryActive = static_cast<bool>( intPar( pParameters[1] ) );
        
        if( boundaryName.startsWith("_reg_") )
        {
            boundaryName = boundaryName.remove("_reg_");
            
            QVector< Boundary* > boundaries = BodySimulation::get().boundaries(boundaryName);
            
            int boundaryCount = boundaries.size();
            
            for(int bI=0; bI<boundaryCount; ++bI)
            {
                boundaries[bI]->setActive(boundaryActive);
            }
        }
        else
        {
            Boundary* boundary = BodySimulation::get().boundary(boundaryName);
            
            if( boundary != NULL ) boundary->setActive(boundaryActive);
        }
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Boundary Active"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setBoundaryCollisionActive( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "si" ) && pParameters[1]->valueCount() == 1 )
    {
        base::String boundaryName = stringPar( pParameters[0] );
        bool boundaryCollisionActive = static_cast<bool>( intPar( pParameters[1] ) );
        
        if( boundaryName.startsWith("_reg_") )
        {
            boundaryName = boundaryName.remove("_reg_");
            
            QVector< Boundary* > boundaries = BodySimulation::get().boundaries(boundaryName);
            
            int boundaryCount = boundaries.size();
            
            for(int bI=0; bI<boundaryCount; ++bI)
            {
                boundaries[bI]->setCollisionActive(boundaryCollisionActive);
            }
        }
        else
        {
            Boundary* boundary = BodySimulation::get().boundary(boundaryName);
            
            if( boundary != NULL ) boundary->setCollisionActive(boundaryCollisionActive);
        }
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Boundary Collision Active"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setBoundaryWrapActive( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "si" ) && pParameters[1]->valueCount() == 1 )
    {
        base::String boundaryName = stringPar( pParameters[0] );
        bool boundaryWrapActive = static_cast<bool>( intPar( pParameters[1] ) );
        
        if( boundaryName.startsWith("_reg_") )
        {
            boundaryName = boundaryName.remove("_reg_");
            
            QVector< Boundary* > boundaries = BodySimulation::get().boundaries(boundaryName);
            
            int boundaryCount = boundaries.size();
            
            for(int bI=0; bI<boundaryCount; ++bI)
            {
                boundaries[bI]->setWrapActive(boundaryWrapActive);
            }
        }
        else
        {
            Boundary* boundary = BodySimulation::get().boundary(boundaryName);
            
            if( boundary != NULL ) boundary->setWrapActive(boundaryWrapActive);
        }
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Boundary Wrap Active"), __FILE__, __FUNCTION__, __LINE__ ));
}


void
ControlListener::setBoundaryRepulsionActive( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "si" ) && pParameters[1]->valueCount() == 1 )
    {
        base::String boundaryName = stringPar( pParameters[0] );
        bool boundaryRepulsionActive = static_cast<bool>( intPar( pParameters[1] ) );
        
        if( boundaryName.startsWith("_reg_") )
        {
            boundaryName = boundaryName.remove("_reg_");
            
            QVector< Boundary* > boundaries = BodySimulation::get().boundaries(boundaryName);
            
            int boundaryCount = boundaries.size();
            
            for(int bI=0; bI<boundaryCount; ++bI)
            {
                boundaries[bI]->setRepulsionActive(boundaryRepulsionActive);
            }
        }
        else
        {
            Boundary* boundary = BodySimulation::get().boundary(boundaryName);
            
            if( boundary != NULL ) boundary->setRepulsionActive(boundaryRepulsionActive);
        }
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Boundary Repulsion Active"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setBoundaryRepulsionDistance( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "sf" ) && pParameters[1]->valueCount() == 1 )
    {
        base::String boundaryName = stringPar( pParameters[0] );
        float boundaryRepulsionDistance = floatPar( pParameters[1] );
        
        if( boundaryName.startsWith("_reg_") )
        {
            boundaryName = boundaryName.remove("_reg_");
            
            QVector< Boundary* > boundaries = BodySimulation::get().boundaries(boundaryName);
            
            int boundaryCount = boundaries.size();
            
            for(int bI=0; bI<boundaryCount; ++bI)
            {
                BodySimulation::get().event().addEvent( new SetBoundaryRepulsionDistanceEvent( boundaries[bI]->name(), boundaryRepulsionDistance ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new SetBoundaryRepulsionDistanceEvent( boundaryName, boundaryRepulsionDistance ) );
        }
    }
    else if( matchParameters( pParameters, "sff" ) && pParameters[1]->valueCount() == 1 && pParameters[2]->valueCount() == 1 )
    {
        base::String boundaryName = stringPar( pParameters[0] );
        float boundaryRepulsionDistance = floatPar( pParameters[1] );
        float duration = floatPar( pParameters[2] );
        
        if( boundaryName.startsWith("_reg_") )
        {
            boundaryName = boundaryName.remove("_reg_");
            
            QVector< Boundary* > boundaries = BodySimulation::get().boundaries(boundaryName);
            
            int boundaryCount = boundaries.size();
            
            for(int bI=0; bI<boundaryCount; ++bI)
            {
                BodySimulation::get().event().addEvent( new SetBoundaryRepulsionDistanceEvent( boundaries[bI]->name(), boundaryRepulsionDistance, duration ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new SetBoundaryRepulsionDistanceEvent( boundaryName, boundaryRepulsionDistance, duration ) );
        }
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Boundary Repulsion Distance"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setBoundaryRepulsionAmount( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "sf" ) && pParameters[1]->valueCount() == 1 )
    {
        base::String boundaryName = stringPar( pParameters[0] );
        float boundaryRepulsionAmount = floatPar( pParameters[1] );
        
        if( boundaryName.startsWith("_reg_") )
        {
            boundaryName = boundaryName.remove("_reg_");
            
            QVector< Boundary* > boundaries = BodySimulation::get().boundaries(boundaryName);
            
            int boundaryCount = boundaries.size();
            
            for(int bI=0; bI<boundaryCount; ++bI)
            {
                BodySimulation::get().event().addEvent( new SetBoundaryRepulsionAmountEvent( boundaries[bI]->name(), boundaryRepulsionAmount ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new SetBoundaryRepulsionAmountEvent( boundaryName, boundaryRepulsionAmount ) );
        }
    }
    else if( matchParameters( pParameters, "sff" ) && pParameters[1]->valueCount() == 1 && pParameters[2]->valueCount() == 1 )
    {
        base::String boundaryName = stringPar( pParameters[0] );
        float boundaryRepulsionAmount = floatPar( pParameters[1] );
        float duration = floatPar( pParameters[2] );
        
        if( boundaryName.startsWith("_reg_") )
        {
            boundaryName = boundaryName.remove("_reg_");
            
            QVector< Boundary* > boundaries = BodySimulation::get().boundaries(boundaryName);
            
            int boundaryCount = boundaries.size();
            
            for(int bI=0; bI<boundaryCount; ++bI)
            {
                BodySimulation::get().event().addEvent( new SetBoundaryRepulsionAmountEvent( boundaries[bI]->name(), boundaryRepulsionAmount, duration ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new SetBoundaryRepulsionAmountEvent( boundaryName, boundaryRepulsionAmount, duration ) );
        }
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Boundary Repulsion Amount"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::addBoundaryAssignment( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "s" ) )
    {
        base::String boundaryName = stringPar( pParameters[0] );
        
        BodySimulation::get().event().addEvent( new AddBoundaryAssignmentEvent( "", boundaryName ) );
    }
    else if( matchParameters( pParameters, "ss" ) )
    {
        base::String segmentName = stringPar( pParameters[0] );
        base::String boundaryName = stringPar( pParameters[1] );
        
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments(segmentName);
            int bodySegmentCount = bodySegments.size();
            
            for(int sI=0; sI<bodySegmentCount; ++sI)
            {
                segmentName = bodySegments[sI]->name();
                
                BodySimulation::get().event().addEvent( new AddBoundaryAssignmentEvent( segmentName, boundaryName ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new AddBoundaryAssignmentEvent( segmentName, boundaryName ) );
        }
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Add Boundary Assignment "), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::removeBoundaryAssignment( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "s" ) )
    {
        base::String boundaryName = stringPar( pParameters[0] );
        
        BodySimulation::get().event().addEvent( new RemoveBoundaryAssignmentEvent( "", boundaryName ) );
    }
    else if( matchParameters( pParameters, "ss" ) )
    {
        base::String segmentName = stringPar( pParameters[0] );
        base::String boundaryName = stringPar( pParameters[1] );
        
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments(segmentName);
            int bodySegmentCount = bodySegments.size();
            
            for(int sI=0; sI<bodySegmentCount; ++sI)
            {
                segmentName = bodySegments[sI]->name();
                
                BodySimulation::get().event().addEvent( new RemoveBoundaryAssignmentEvent( segmentName, boundaryName ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new AddBoundaryAssignmentEvent( segmentName, boundaryName ) );
        }
    }
    else if( matchParameters( pParameters, "" ) )
    {
        BodySimulation::get().event().addEvent( new AddBoundaryAssignmentEvent( "", "" ) );
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Remove Boundary Assignment "), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setBoundaryRegionColor( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "f" ) && pParameters[0]->valueCount() == 4 )
    {
        vis2::Arrayf regionColor = floatArrayPar( pParameters[0] );
        
        
        QVector< VisualBoundary* >& visualBoundaries = BodyVisualization::get().visualBoundaries();
        
        int visBoundaryCount = visualBoundaries.size();
        for(int bI=0; bI<visBoundaryCount; ++bI)
        {
            visualBoundaries[bI]->setRegionColor( vis2::Vector4f( regionColor[0], regionColor[1], regionColor[2], regionColor[3] ) );
        }
    }
    else if( matchParameters( pParameters, "sf" ) && pParameters[1]->valueCount() == 4 )
    {
        base::String boundaryName = stringPar( pParameters[0] );
        vis2::Arrayf regionColor = floatArrayPar( pParameters[1] );
        
        if( boundaryName.startsWith("_reg_") )
        {
            boundaryName = boundaryName.remove("_reg_");
            
            QVector< VisualBoundary* > visualBoundaries = BodyVisualization::get().visualBoundaries(boundaryName);
            
            int visBoundaryCount = visualBoundaries.size();
            
            for(int vbI=0; vbI<visBoundaryCount; ++vbI)
            {
                visualBoundaries[vbI]->setRegionColor( vis2::Vector4f( regionColor[0], regionColor[1], regionColor[2], regionColor[3] ) );
            }
        }
        else
        {
            VisualBoundary* visualBoundary = BodyVisualization::get().visualBoundary(boundaryName);
            
            if( visualBoundary != NULL ) visualBoundary->setRegionColor( vis2::Vector4f( regionColor[0], regionColor[1], regionColor[2], regionColor[3] ) );
        }
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Boundary Boundary Region Color "), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setBoundaryRegionVisibility( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "i" ) && pParameters[0]->valueCount() == 1 )
     {
        bool regionVisibilty = static_cast<bool>( intPar( pParameters[0] ) );
        
        QVector< VisualBoundary* >& visualBoundaries = BodyVisualization::get().visualBoundaries();
        
        int visBoundaryCount = visualBoundaries.size();
        for(int bI=0; bI<visBoundaryCount; ++bI)
        {
            visualBoundaries[bI]->setRegionVisibility( regionVisibilty );
        }
    }
    else if( matchParameters( pParameters, "si" ) && pParameters[1]->valueCount() == 1 )
    {
        base::String boundaryName = stringPar( pParameters[0] );
        bool regionVisibilty = static_cast<bool>( intPar( pParameters[1] ) );
        
        if( boundaryName.startsWith("_reg_") )
        {
            boundaryName = boundaryName.remove("_reg_");
            
            QVector< VisualBoundary* > visualBoundaries = BodyVisualization::get().visualBoundaries(boundaryName);
            
            int visBoundaryCount = visualBoundaries.size();
            
            for(int vbI=0; vbI<visBoundaryCount; ++vbI)
            {
                visualBoundaries[vbI]->setRegionVisibility( regionVisibilty );
            }
        }
        else
        {
            VisualBoundary* visualBoundary = BodyVisualization::get().visualBoundary(boundaryName);
            
            if( visualBoundary != NULL ) visualBoundary->setRegionVisibility( regionVisibilty );
        }
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Boundary Boundary Region Visibility "), __FILE__, __FUNCTION__, __LINE__ ));
}

//void
//ControlListener::setCollisionContour( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
//{
//    if( matchParameters( pParameters, "f" ) && pParameters[0]->valueCount() >= 9 && pParameters[0]->valueCount() % 3 == 0 )
//    {
//        vis2::Arrayf collisionContourValues = floatArrayPar( pParameters[0] );
//        int vertexCount = collisionContourValues.size() / 3;
//        
//        QVector< vis2::Vector3f > collisionVertices( vertexCount );
//        
//        for(int aI=0, vI=0; vI<vertexCount; ++vI)
//        {
//            for(int d=0; d<3; ++d, ++aI)
//            {
//                collisionVertices[vI].m[d] = collisionContourValues.m[d];
//            }
//        }
//        
//        vis2::PolyLine collisionContour( collisionVertices );
//        collisionContour.setClosed(false);
//        
//        BodySimulation::get().event().addEvent( new SetCollisionContourEvent( collisionContour, -1 ) );
//    }
//    else if( matchParameters( pParameters, "fi" ) && pParameters[0]->valueCount() >= 9 && pParameters[0]->valueCount() % 3 == 0 && pParameters[1]->valueCount() == 1 )
//    {
//        vis2::Arrayf collisionContourValues = floatArrayPar( pParameters[0] );
//        int collisionContourIndex = intPar( pParameters[1] );
//        
//        int vertexCount = collisionContourValues.size() / 3;
//        
//        QVector< vis2::Vector3f > collisionVertices( vertexCount );
//        
//        for(int aI=0, vI=0; vI<vertexCount; ++vI)
//        {
//            for(int d=0; d<3; ++d, ++aI)
//            {
//                collisionVertices[vI].m[d] = collisionContourValues.m[aI];
//            }
//        }
//        
//        vis2::PolyLine collisionContour( collisionVertices );
//        collisionContour.setClosed(false);
//        
//        std::cout << "collisionVertices " << collisionContour << "\n";
//        
//        BodySimulation::get().event().addEvent( new SetCollisionContourEvent( collisionContour, collisionContourIndex ) );
//    }
//    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Collision Contour"), __FILE__, __FUNCTION__, __LINE__ ));
//}
//
//void
//ControlListener::assignCollisionContour( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
//{
//    if( matchParameters( pParameters, "i") && pParameters[0]->valueCount() == 1 )
//    {
//        int collisionContourIndex = intPar( pParameters[0] );
//        
//        BodySimulation::get().event().addEvent( new AssignCollisionContourEvent( collisionContourIndex ) );
//    }
//    else if( matchParameters( pParameters, "si") && pParameters[1]->valueCount() == 1 )
//    {
//        base::String segmentName = stringPar( pParameters[0] );
//        int collisionContourIndex = intPar( pParameters[1] );
//        
//        if( segmentName.startsWith("_reg_") )
//        {
//            segmentName = segmentName.remove("_reg_");
//             
//            QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments(segmentName);
//            int bodySegmentCount = bodySegments.size();
//             
//            for(int sI=0; sI<bodySegmentCount; ++sI)
//            {
//                //std::cout << "assign collision contour seg " << bodySegments[sI]->name().toStdString() << " index " << collisionContourIndex << "\n";
//                
//                BodySimulation::get().event().addEvent( new AssignCollisionContourEvent( bodySegments[sI]->name(),collisionContourIndex ) );
//            }
//        }
//        else
//        {
//            BodySimulation::get().event().addEvent( new AssignCollisionContourEvent( segmentName,collisionContourIndex ) );
//        }
//    }
//    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Save Simulation"), __FILE__, __FUNCTION__, __LINE__ ));
//}

void
ControlListener::clearSimulation( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    BodySimulation::get().event().addEvent( new ClearSimulationEvent() );
}

void
ControlListener::removeCreature( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "s") ) // creature name
    {
        base::String creatureName = stringPar(pParameters[0]);
        
        BodySimulation::get().event().addEvent( new RemoveCreatureEvent( creatureName ) );
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Remove Creature"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::saveSimulation( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "s") ) // fileName
    {
        base::String fileName = stringPar(pParameters[0]);
        
        BodySimulation::get().event().addEvent( new SaveSimulationEvent( fileName ) );
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Save Simulation"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::restoreSimulation( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "s") ) // fileName
    {
        base::String fileName = stringPar(pParameters[0]);
        
        BodySimulation::get().event().addEvent( new RestoreSimulationEvent( fileName ) );
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Restore Simulation"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::saveCreature( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "ss") ) // segmentName, fileName
    {
        base::String segmentName = stringPar(pParameters[0]);
        base::String fileName = stringPar(pParameters[1]);
        
        BodySimulation::get().event().addEvent( new SaveCreatureEvent( segmentName, fileName ) );
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Save Creature"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::restoreCreature( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "sffs") && pParameters[1]->valueCount() == 3 && pParameters[2]->valueCount() == 3 ) // creatureName, position, direction, fileName
    {
        base::String creatureName = stringPar(pParameters[0]);
        vis2::Arrayf position = floatArrayPar(pParameters[1]);
        vis2::Arrayf direction = floatArrayPar(pParameters[2]);
        base::String fileName = stringPar(pParameters[3]);
        
        BodySimulation::get().event().addEvent( new RestoreCreatureEvent( creatureName, vis2::Vector3f(position[0], position[1], position[2]), vis2::Vector3f( direction[0], direction[1], direction[2] ), 1.0, fileName ) );
    }
    else if( matchParameters( pParameters, "sfffs") && pParameters[1]->valueCount() == 3 && pParameters[2]->valueCount() == 3 && pParameters[3]->valueCount() == 1 ) // creatureName, position, direction, scale, fileName
    {
        base::String creatureName = stringPar(pParameters[0]);
        vis2::Arrayf position = floatArrayPar(pParameters[1]);
        vis2::Arrayf direction = floatArrayPar(pParameters[2]);
        float scale = floatPar(pParameters[3]);
        base::String fileName = stringPar(pParameters[4]);
        
        BodySimulation::get().event().addEvent( new RestoreCreatureEvent( creatureName, vis2::Vector3f(position[0], position[1], position[2]), vis2::Vector3f( direction[0], direction[1], direction[2] ), scale, fileName ) );
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Restore Creature"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::saveVisualization( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "s") ) // fileName
    {
        base::String fileName = stringPar(pParameters[0]);
        
        BodyVisualization::get().event().addEvent( new SaveVisualizationEvent( fileName ) );
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Save Visualization"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::restoreVisualization( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "s") ) // fileName
    {
        base::String fileName = stringPar(pParameters[0]);
        
        BodyVisualization::get().event().addEvent( new RestoreVisualizationEvent( fileName ) );
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Restore Visualization"), __FILE__, __FUNCTION__, __LINE__ ));
}


void
ControlListener::registerBodySegment( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "si") && pParameters[1]->valueCount() == 1 ) // senderName, segmentIndex
    {
        base::String senderName = stringPar(pParameters[0]);
        unsigned int segmentIndex = intPar( pParameters[1] );
        
        BodySimulation::get().event().addEvent( new RegisterBodySegmentEvent( senderName, segmentIndex ) );
    }
    else if( matchParameters( pParameters, "ss") ) // senderName, segmentName
    {
        base::String senderName = stringPar(pParameters[0]);
        base::String segmentName = stringPar(pParameters[1]);
        
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments(segmentName);
            int bodySegmentCount = bodySegments.size();
            
            for(int sI=0; sI<bodySegmentCount; ++sI)
            {
                segmentName = bodySegments[sI]->name();
                
                //std::cout << "register body segment " << segmentName.toStdString() << "\n";
                
                 BodySimulation::get().event().addEvent( new RegisterBodySegmentEvent( senderName, segmentName ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new RegisterBodySegmentEvent( senderName, segmentName ) );
        }
    }
	else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Register Body Segment"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::deregisterBodySegment( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "si") && pParameters[1]->valueCount() == 1 ) // senderName, segmentIndex
    {
        base::String senderName = stringPar(pParameters[0]);
        unsigned int segmentIndex = intPar( pParameters[1] );
        
        BodySimulation::get().event().addEvent( new DeregisterBodySegmentEvent( senderName, segmentIndex ) );
    }
    else if( matchParameters( pParameters, "ss") ) // senderName, segmentName
    {
        base::String senderName = stringPar(pParameters[0]);
        base::String segmentName = stringPar(pParameters[1]);
        
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > bodySegments = BodySimulation::get().bodySegments(segmentName);
            int bodySegmentCount = bodySegments.size();
            
            for(int sI=0; sI<bodySegmentCount; ++sI)
            {
                segmentName = bodySegments[sI]->name();
                
                BodySimulation::get().event().addEvent( new DeregisterBodySegmentEvent( senderName, segmentName ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new DeregisterBodySegmentEvent( senderName, segmentName ) );
        }
    }
	else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Deregister Body Segment"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::registerNeuron( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "ss") ) // senderName, neuronName
    {
        base::String senderName = stringPar(pParameters[0]);
        base::String neuronName = stringPar(pParameters[1]);
        
        if( neuronName.startsWith("_reg_") )
        {
            neuronName = neuronName.remove("_reg_");
            
            QVector< Neuron* > neurons = NeuralSimulation::get().neurons(neuronName);
            int neuronCount = neurons.size();
            
            for(int nI=0; nI<neuronCount; ++nI)
            {
                neuronName = neurons[nI]->name();
                
                BodySimulation::get().event().addEvent( new RegisterNeuronEvent( senderName, neurons[nI]->name() ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new RegisterNeuronEvent( senderName, neuronName ) );
        }
    }
	else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Register Neuron"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::deregisterNeuron( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "ss") ) // senderName, neuronName
    {
        base::String senderName = stringPar(pParameters[0]);
        base::String neuronName = stringPar(pParameters[1]);
        
        if( neuronName.startsWith("_reg_") )
        {
            neuronName = neuronName.remove("_reg_");
            
            QVector< Neuron* > neurons = NeuralSimulation::get().neurons(neuronName);
            int neuronCount = neurons.size();
            
            for(int nI=0; nI<neuronCount; ++nI)
            {
                neuronName = neurons[nI]->name();
                
                BodySimulation::get().event().addEvent( new DeregisterNeuronEvent( senderName, neuronName ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new DeregisterNeuronEvent( senderName, neuronName ) );
        }
    }
	else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Deregister Neuron"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::registerCollisions( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "sss") ) // senderName, segmentName, boundaryName
    {
        base::String senderName = stringPar(pParameters[0]);
        base::String segmentName = stringPar(pParameters[1]);
        base::String boundaryName = stringPar(pParameters[2]);
        
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > segments = BodySimulation::get().bodySegments(segmentName);
            int segmentCount = segments.size();
            
            for(int sI=0; sI<segmentCount; ++sI)
            {
                segmentName = segments[sI]->name();
                
                BodySimulation::get().event().addEvent( new RegisterCollisionsEvent( senderName, segmentName, boundaryName ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new RegisterCollisionsEvent( senderName, segmentName, boundaryName ) );
        }
    }
	else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Register Collisions"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::deregisterCollisions( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "ss") ) // segmentName, boundaryName
    {
        base::String segmentName = stringPar(pParameters[0]);
        base::String boundaryName = stringPar(pParameters[1]);
        
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > segments = BodySimulation::get().bodySegments(segmentName);
            int segmentCount = segments.size();
            
            for(int sI=0; sI<segmentCount; ++sI)
            {
                segmentName = segments[sI]->name();
                
                BodySimulation::get().event().addEvent( new DeregisterCollisionsEvent( segmentName, boundaryName ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new DeregisterCollisionsEvent( segmentName, boundaryName ) );
        }
    }
    else if( matchParameters( pParameters, "sss") ) // senderName, segmentName, boundaryName
    {
        base::String senderName = stringPar(pParameters[0]);
        base::String segmentName = stringPar(pParameters[1]);
        base::String boundaryName = stringPar(pParameters[2]);
        
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > segments = BodySimulation::get().bodySegments(segmentName);
            int segmentCount = segments.size();
            
            for(int sI=0; sI<segmentCount; ++sI)
            {
                segmentName = segments[sI]->name();
                
                BodySimulation::get().event().addEvent( new DeregisterCollisionsEvent( senderName, segmentName, boundaryName ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new DeregisterCollisionsEvent( senderName, segmentName, boundaryName ) );
        }
    }
	else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Deregister Collisions"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::registerRepulsions( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "sss") ) // senderName, segmentName, boundaryName
    {
        base::String senderName = stringPar(pParameters[0]);
        base::String segmentName = stringPar(pParameters[1]);
        base::String boundaryName = stringPar(pParameters[2]);
        
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > segments = BodySimulation::get().bodySegments(segmentName);
            int segmentCount = segments.size();
            
            for(int sI=0; sI<segmentCount; ++sI)
            {
                segmentName = segments[sI]->name();
                
                BodySimulation::get().event().addEvent( new RegisterRepulsionsEvent( senderName, segmentName, boundaryName ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new RegisterRepulsionsEvent( senderName, segmentName, boundaryName ) );
        }
    }
	else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Register Repulsions"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::deregisterRepulsions( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "ss") ) // segmentName, boundaryName
    {
        base::String segmentName = stringPar(pParameters[0]);
        base::String boundaryName = stringPar(pParameters[1]);
        
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > segments = BodySimulation::get().bodySegments(segmentName);
            int segmentCount = segments.size();
            
            for(int sI=0; sI<segmentCount; ++sI)
            {
                segmentName = segments[sI]->name();
                
                BodySimulation::get().event().addEvent( new DeregisterRepulsionsEvent( segmentName, boundaryName ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new DeregisterRepulsionsEvent( segmentName, boundaryName ) );
        }
    }
    else if( matchParameters( pParameters, "sss") ) // senderName, segmentName, boundaryName
    {
        base::String senderName = stringPar(pParameters[0]);
        base::String segmentName = stringPar(pParameters[1]);
        base::String boundaryName = stringPar(pParameters[2]);
        
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< BodySegment* > segments = BodySimulation::get().bodySegments(segmentName);
            int segmentCount = segments.size();
            
            for(int sI=0; sI<segmentCount; ++sI)
            {
                segmentName = segments[sI]->name();
                
                BodySimulation::get().event().addEvent( new DeregisterRepulsionsEvent( senderName, segmentName, boundaryName ) );
            }
        }
        else
        {
            BodySimulation::get().event().addEvent( new DeregisterRepulsionsEvent( senderName, segmentName, boundaryName ) );
        }
    }
	else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Deregister Repulsions"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setViewScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
	if( matchParameters( pParameters, "f") && pParameters[0]->valueCount() == 3 )
    {
        vis2::Arrayf viewScale = floatArrayPar( pParameters[0] );
        
        GLWindow::get().panel()->setViewScale( vis2::Vector3f( viewScale.m[0], viewScale.m[1], viewScale.m[2] ) );
    }
	else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set View Scale"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setViewTranslation( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
	if( matchParameters( pParameters, "f") && pParameters[0]->valueCount() == 3 )
    {
        vis2::Arrayf viewTranslation = floatArrayPar( pParameters[0] );
        
        GLWindow::get().panel()->setViewTranslation( vis2::Vector3f( viewTranslation.m[0], viewTranslation.m[1], viewTranslation.m[2] ) );
    }
	else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set View Translation"), __FILE__, __FUNCTION__, __LINE__ ));

}

void
ControlListener::setBGColor( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
	if( matchParameters( pParameters, "f") && pParameters[0]->valueCount() == 4 )
    {
        vis2::Arrayf bgColor = floatArrayPar( pParameters[0] );
        
        GLWindow::get().panel()->setBGColor( vis2::Vector4f( bgColor.m[0], bgColor.m[1], bgColor.m[2], bgColor.m[3] ) );
    }
	else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set BG Color"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setLightPos( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
	if( matchParameters( pParameters, "f") && pParameters[0]->valueCount() == 3 )
    {
        vis2::Arrayf lightPos = floatArrayPar( pParameters[0] );
        
        BodyVisualization::get().setLightPos( vis2::Vector3f( lightPos.m[0], lightPos.m[1], lightPos.m[2] ) );
    }
	else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Light Pos"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setLightDiffuseScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
	if( matchParameters( pParameters, "f") && pParameters[0]->valueCount() == 1 )
    {
        float diffuseLightScale = floatPar( pParameters[0] );
        
        BodyVisualization::get().setDiffuseLightScale(diffuseLightScale);
    }
	else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Light Diffuse Scale"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setLightAmbientScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
	if( matchParameters( pParameters, "f") && pParameters[0]->valueCount() == 1 )
    {
        float ambientLightScale = floatPar( pParameters[0] );
        
        BodyVisualization::get().setAmbientLightScale(ambientLightScale);
    }
	else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Light Ambient Scale"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setLightSpecularScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
	if( matchParameters( pParameters, "f") && pParameters[0]->valueCount() == 1 )
    {
        float specularLightScale = floatPar( pParameters[0] );
        
        BodyVisualization::get().setSpecularLightScale(specularLightScale);
    }
	else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set Light Specular Scale"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setLightSpecularPow( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
	if( matchParameters( pParameters, "f") && pParameters[0]->valueCount() == 1 )
    {
        float specularLightPow = floatPar( pParameters[0] );
        
        BodyVisualization::get().setSpecularLightPow(specularLightPow);
    }
	else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Set  Light Specular Pow"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::setHrSurfaceScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
	if( matchParameters( pParameters, "f") )
	{
        GLWindow::get().panel()->setHrSurfaceScale( floatPar( pParameters[0] ) );
	}
}

void
ControlListener::setLrSurfaceScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
	if( matchParameters( pParameters, "f") )
	{
        GLWindow::get().panel()->setLrSurfaceScale( floatPar( pParameters[0] ) );
	}
}

void
ControlListener::setHrTransWireScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
	if( matchParameters( pParameters, "f") )
	{
        GLWindow::get().panel()->setHrTransWireScale( floatPar( pParameters[0] ) );
	}
}

void
ControlListener::setLrTransWireScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
	if( matchParameters( pParameters, "f") )
	{
        GLWindow::get().panel()->setLrTransWireScale( floatPar( pParameters[0] ) );
	}
}

void
ControlListener::setHrLongWireScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
	if( matchParameters( pParameters, "f") )
	{
        GLWindow::get().panel()->setHrLongWireScale( floatPar( pParameters[0] ) );
	}
}

void
ControlListener::setLrLongWireScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
	if( matchParameters( pParameters, "f") )
	{
        GLWindow::get().panel()->setLrLongWireScale( floatPar( pParameters[0] ) );
	}
}

void
ControlListener::setBlurHrSurfaceScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
	if( matchParameters( pParameters, "f") )
	{
        GLWindow::get().panel()->setBlurHrSurfaceScale( floatPar( pParameters[0] ) );
	}
}

void
ControlListener::setBlurLrSurfaceScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
	if( matchParameters( pParameters, "f") )
	{
        GLWindow::get().panel()->setBlurLrSurfaceScale( floatPar( pParameters[0] ) );
	}
}

void
ControlListener::setBlurHrTransWireScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
	if( matchParameters( pParameters, "f") )
	{
        GLWindow::get().panel()->setBlurHrTransWireScale( floatPar( pParameters[0] ) );
	}
}

void
ControlListener::setBlurLrTransWireScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
	if( matchParameters( pParameters, "f") )
	{
        GLWindow::get().panel()->setBlurLrTransWireScale( floatPar( pParameters[0] ) );
	}
}

void
ControlListener::setBlurHrLongWireScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
	if( matchParameters( pParameters, "f") )
	{
        GLWindow::get().panel()->setBlurHrLongWireScale( floatPar( pParameters[0] ) );
	}
}

void
ControlListener::setBlurLrLongWireScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
	if( matchParameters( pParameters, "f") )
	{
        GLWindow::get().panel()->setBlurLrLongWireScale( floatPar( pParameters[0] ) );
	}
}

void
ControlListener::setFinalScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
	if( matchParameters( pParameters, "f") )
	{
        GLWindow::get().panel()->setFinalScale( floatPar( pParameters[0] ) );
	}
}

void
ControlListener::setHRLineWidthScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
	if( matchParameters( pParameters, "f") )
	{
        GLWindow::get().panel()->setHRLineWidthScale( floatPar( pParameters[0] ) );
	}
}

void
ControlListener::setLRLineWidthScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
	if( matchParameters( pParameters, "f") )
	{
        GLWindow::get().panel()->setLRLineWidthScale( floatPar( pParameters[0] ) );
	}
}

void
ControlListener::setSegmentLineWidth( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "f") )
	{
        VisualBodySegment::setLineWidth( floatPar( pParameters[0] ) );
	}
}

void
ControlListener::setSegmentWidthScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "fi") )
	{
        float widthScale = floatPar( pParameters[0] );
        int segmentIndex = intPar( pParameters[1] );
        
        QVector< VisualBodySegment* >& visSegments = BodyVisualization::get().visualBodySegments();
        int visSegmentCount = visSegments.size();
        
        if( segmentIndex >= visSegmentCount ) return;
        if( segmentIndex >= 0 ) visSegments[segmentIndex]->setWidthScale( widthScale );
        else for(int i=0; i<visSegmentCount; ++i) visSegments[i]->setWidthScale( widthScale );
        
        BodyVisualization::get().mRefVisualBodySegment.setWidthScale(widthScale);
	}
    else if( matchParameters( pParameters, "fs") && pParameters[0]->valueCount() == 1 ) // width scale, segment name
    {
        float widthScale = floatPar( pParameters[0] );
        base::String segmentName = stringPar( pParameters[1] );
        
        if( segmentName.startsWith("_reg_") )
        {
            segmentName = segmentName.remove("_reg_");
            
            QVector< VisualBodySegment* > visBodySegments = BodyVisualization::get().visualBodySegments(segmentName);
            int visBodySegmentCount = visBodySegments.size();
            
            for(int vbsI=0; vbsI<visBodySegmentCount; ++vbsI) visBodySegments[vbsI]->setWidthScale(widthScale);
        }
        else
        {
            VisualBodySegment* visBodySegment = BodyVisualization::get().visualBodySegment(segmentName);
            
            if( visBodySegment != NULL ) visBodySegment->setWidthScale(widthScale);
        }
        
        BodyVisualization::get().mRefVisualBodySegment.setWidthScale(widthScale);
    }
}

void
ControlListener::setSegmentColor( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "fi") )
	{
        try
        {
            vis2::Arrayf colorArray = floatArrayPar( pParameters[0] );
            int segmentIndex = intPar( pParameters[1] );
            vis2::Vector4f color = vis2::Vector4f( colorArray[0], colorArray[1], colorArray[2], colorArray[3] );
        
            QVector< VisualBodySegment* >& visSegments = BodyVisualization::get().visualBodySegments();
            int visSegmentCount = visSegments.size();
        
            if( segmentIndex >= visSegmentCount ) return;
            if( segmentIndex >= 0 ) visSegments[segmentIndex]->setColor( color );
            else for(int i=0; i<visSegmentCount; ++i) visSegments[i]->setColor( color );
            
            BodyVisualization::get().mRefVisualBodySegment.setColor(color);
        }
        catch (vis2::VisException& e)
        {
            std::cout << e << "\n";
        }
	}
    else if( matchParameters( pParameters, "fs") && pParameters[0]->valueCount() == 4 ) // color, segment name
    {
        try
        {
            vis2::Arrayf colorArray = floatArrayPar( pParameters[0] );
            base::String segmentName = stringPar( pParameters[1] );
            vis2::Vector4f color = vis2::Vector4f( colorArray[0], colorArray[1], colorArray[2], colorArray[3] );
            
            if( segmentName.startsWith("_reg_") )
            {
                segmentName = segmentName.remove("_reg_");
                
                QVector< VisualBodySegment* > visBodySegments = BodyVisualization::get().visualBodySegments(segmentName);
                int visBodySegmentCount = visBodySegments.size();
                
                for(int vbsI=0; vbsI<visBodySegmentCount; ++vbsI) visBodySegments[vbsI]->setColor(color);
            }
            else
            {
                VisualBodySegment* visBodySegment = BodyVisualization::get().visualBodySegment(segmentName);
                
                if( visBodySegment != NULL ) visBodySegment->setColor(color);
            }
            
            BodyVisualization::get().mRefVisualBodySegment.setColor(color);
        }
        catch (vis2::VisException& e)
        {
            std::cout << e << "\n";
        }
    }
}

void
ControlListener::setSegmentTextureOffset( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "fi") )
	{
        try
        {
            vis2::Arrayf textureOffsetArray = floatArrayPar( pParameters[0] );
            int segmentIndex = intPar( pParameters[1] );
            vis2::Vector2f textureOffset = vis2::Vector2f( textureOffsetArray[0], textureOffsetArray[1] );
            
            QVector< VisualBodySegment* >& visSegments = BodyVisualization::get().visualBodySegments();
            int visSegmentCount = visSegments.size();
            
            if( segmentIndex >= visSegmentCount ) return;
            if( segmentIndex >= 0 ) visSegments[segmentIndex]->setTextureOffset( textureOffset );
            else for(int i=0; i<visSegmentCount; ++i) visSegments[i]->setTextureOffset( textureOffset );
            
            BodyVisualization::get().mRefVisualBodySegment.setTextureOffset( textureOffset );
        }
        catch (vis2::VisException& e)
        {
            std::cout << e << "\n";
        }
	}
    else if( matchParameters( pParameters, "fs") && pParameters[0]->valueCount() == 2 ) // texture offset, segment name
    {
        try
        {
            vis2::Arrayf textureOffsetArray = floatArrayPar( pParameters[0] );
            base::String segmentName = stringPar( pParameters[1] );
            vis2::Vector2f textureOffset = vis2::Vector2f( textureOffsetArray[0], textureOffsetArray[1] );
            
            if( segmentName.startsWith("_reg_") )
            {
                segmentName = segmentName.remove("_reg_");
                
                QVector< VisualBodySegment* > visBodySegments = BodyVisualization::get().visualBodySegments(segmentName);
                int visBodySegmentCount = visBodySegments.size();
                
                for(int vbsI=0; vbsI<visBodySegmentCount; ++vbsI) visBodySegments[vbsI]->setTextureOffset(textureOffset);
            }
            else
            {
                VisualBodySegment* visBodySegment = BodyVisualization::get().visualBodySegment(segmentName);
                
                if( visBodySegment != NULL ) visBodySegment->setTextureOffset(textureOffset);
            }
            
            BodyVisualization::get().mRefVisualBodySegment.setTextureOffset(textureOffset);
        }
        catch (vis2::VisException& e)
        {
            std::cout << e << "\n";
        }
    }
}

void
ControlListener::setSegmentTextureScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "fi") )
	{
        try
        {
            vis2::Arrayf textureScaleArray = floatArrayPar( pParameters[0] );
            int segmentIndex = intPar( pParameters[1] );
            vis2::Vector2f textureScale = vis2::Vector2f( textureScaleArray[0], textureScaleArray[1] );
            
            QVector< VisualBodySegment* >& visSegments = BodyVisualization::get().visualBodySegments();
            int visSegmentCount = visSegments.size();
            
            if( segmentIndex >= visSegmentCount ) return;
            if( segmentIndex >= 0 ) visSegments[segmentIndex]->setTextureScale( textureScale );
            else for(int i=0; i<visSegmentCount; ++i) visSegments[i]->setTextureScale( textureScale );
            
            BodyVisualization::get().mRefVisualBodySegment.setTextureScale( textureScale );
        }
        catch (vis2::VisException& e)
        {
            std::cout << e << "\n";
        }
	}
    else if( matchParameters( pParameters, "fs") && pParameters[0]->valueCount() == 2 ) // texture scale, segment name
    {
        try
        {
            vis2::Arrayf textureScaleArray = floatArrayPar( pParameters[0] );
            base::String segmentName = stringPar( pParameters[1] );
            vis2::Vector2f textureScale = vis2::Vector2f( textureScaleArray[0], textureScaleArray[1] );
            
            if( segmentName.startsWith("_reg_") )
            {
                segmentName = segmentName.remove("_reg_");
                
                QVector< VisualBodySegment* > visBodySegments = BodyVisualization::get().visualBodySegments(segmentName);
                int visBodySegmentCount = visBodySegments.size();
                
                for(int vbsI=0; vbsI<visBodySegmentCount; ++vbsI) visBodySegments[vbsI]->setTextureScale(textureScale);
            }
            else
            {
                VisualBodySegment* visBodySegment = BodyVisualization::get().visualBodySegment(segmentName);
                
                if( visBodySegment != NULL ) visBodySegment->setTextureScale(textureScale);
            }
            
            BodyVisualization::get().mRefVisualBodySegment.setTextureScale(textureScale);
        }
        catch (vis2::VisException& e)
        {
            std::cout << e << "\n";
        }
    }
}

void
ControlListener::setSegmentTextureColorScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "fi") )
	{
        try
        {
            float textureColorScale = floatPar( pParameters[0] );
            int segmentIndex = intPar( pParameters[1] );
            
            QVector< VisualBodySegment* >& visSegments = BodyVisualization::get().visualBodySegments();
            int visSegmentCount = visSegments.size();
            
            if( segmentIndex >= visSegmentCount ) return;
            if( segmentIndex >= 0 ) visSegments[segmentIndex]->setTextureColorScale( textureColorScale );
            else for(int i=0; i<visSegmentCount; ++i) visSegments[i]->setTextureColorScale( textureColorScale );
            
            BodyVisualization::get().mRefVisualBodySegment.setTextureColorScale( textureColorScale );
        }
        catch (vis2::VisException& e)
        {
            std::cout << e << "\n";
        }
	}
    else if( matchParameters( pParameters, "fs") && pParameters[0]->valueCount() == 1 ) // texture color scale, segment name
    {
        try
        {
            float textureColorScale = floatPar( pParameters[0] );
            base::String segmentName = stringPar( pParameters[1] );
            
            if( segmentName.startsWith("_reg_") )
            {
                segmentName = segmentName.remove("_reg_");
                
                QVector< VisualBodySegment* > visBodySegments = BodyVisualization::get().visualBodySegments(segmentName);
                int visBodySegmentCount = visBodySegments.size();
                
                for(int vbsI=0; vbsI<visBodySegmentCount; ++vbsI) visBodySegments[vbsI]->setTextureColorScale(textureColorScale);
            }
            else
            {
                VisualBodySegment* visBodySegment = BodyVisualization::get().visualBodySegment(segmentName);
                
                if( visBodySegment != NULL ) visBodySegment->setTextureColorScale(textureColorScale);
            }
            
            BodyVisualization::get().mRefVisualBodySegment.setTextureColorScale(textureColorScale);
        }
        catch (vis2::VisException& e)
        {
            std::cout << e << "\n";
        }
    }
}

void
ControlListener::setSegmentTextureAlphaScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "fi") )
	{
        try
        {
            float textureAlphaScale = floatPar( pParameters[0] );
            int segmentIndex = intPar( pParameters[1] );
            
            QVector< VisualBodySegment* >& visSegments = BodyVisualization::get().visualBodySegments();
            int visSegmentCount = visSegments.size();
            
            if( segmentIndex >= visSegmentCount ) return;
            if( segmentIndex >= 0 ) visSegments[segmentIndex]->setTextureAlphaScale( textureAlphaScale );
            else for(int i=0; i<visSegmentCount; ++i) visSegments[i]->setTextureAlphaScale( textureAlphaScale );
            
            BodyVisualization::get().mRefVisualBodySegment.setTextureAlphaScale( textureAlphaScale );
        }
        catch (vis2::VisException& e)
        {
            std::cout << e << "\n";
        }
	}
    else if( matchParameters( pParameters, "fs") && pParameters[0]->valueCount() == 1 ) // texture alpha scale, segment name
    {
        try
        {
            float textureAlphaScale = floatPar( pParameters[0] );
            base::String segmentName = stringPar( pParameters[1] );
            
            if( segmentName.startsWith("_reg_") )
            {
                segmentName = segmentName.remove("_reg_");
                
                QVector< VisualBodySegment* > visBodySegments = BodyVisualization::get().visualBodySegments(segmentName);
                int visBodySegmentCount = visBodySegments.size();
                
                for(int vbsI=0; vbsI<visBodySegmentCount; ++vbsI) visBodySegments[vbsI]->setTextureAlphaScale(textureAlphaScale);
            }
            else
            {
                VisualBodySegment* visBodySegment = BodyVisualization::get().visualBodySegment(segmentName);
                
                if( visBodySegment != NULL ) visBodySegment->setTextureAlphaScale(textureAlphaScale);
            }
            
            BodyVisualization::get().mRefVisualBodySegment.setTextureAlphaScale(textureAlphaScale);
        }
        catch (vis2::VisException& e)
        {
            std::cout << e << "\n";
        }
    }
}

void
ControlListener::setSegmentImageIndex( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "i") )
    {
        int imageIndex = intPar( pParameters[0] );
        
        BodyVisualization::get().selectSegmentImage( imageIndex  );
    }
}

void
ControlListener::addWing( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    //std::cout << "ControlListener::addWing\n";
    
    int parameterCount = pParameters.size();
    
    //std::cout << "parameterCount " << parameterCount << "\n";
    
    if( parameterCount < 2 ) return;
    
    vis2::Array<base::String> segmentNames(parameterCount);
    
    for(int i=0; i<parameterCount; ++i)
    {
        //std::cout << i << " " << pParameters[i]->checkValues<char>() << "\n";
        
        if( pParameters[i]->checkValues<char>() == false ) return;
        
        segmentNames.m[i] = stringPar( pParameters[i] );

        //std::cout << i << " " << segmentNames.m[i].toStdString() << "\n";
    }
            
    BodyVisualization::get().event().addEvent( new AddWingEvent( segmentNames ) );
}

void
ControlListener::removeWing( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    //std::cout << "ControlListener::removeWing\n";
    
    int parameterCount = pParameters.size();
    
    // std::cout << "parameterCount " << parameterCount << "\n";
    
    if( parameterCount < 2 ) return;
    
    vis2::Array<base::String> segmentNames(parameterCount);
    
    for(int i=0; i<parameterCount; ++i)
    {
        //std::cout << i << " " << pParameters[i]->checkValues<char>() << "\n";
        
        if( pParameters[i]->checkValues<char>() == false ) return;
        
        segmentNames.m[i] = stringPar( pParameters[i] );
        
        //std::cout << i << " " << segmentNames.m[i].toStdString() << "\n";
    }
    
    BodyVisualization::get().event().addEvent( new RemoveWingEvent( segmentNames ) );
}

void
ControlListener::setWingLineWidth( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "f") )
	{
        VisualBodyWing::setLineWidth( floatPar( pParameters[0] ) );
	}
}

void
ControlListener::setWingColor( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "fi") )
	{
        try
        {
            vis2::Arrayf colorArray = floatArrayPar( pParameters[0] );
            int wingIndex = intPar( pParameters[1] );
            vis2::Vector4f color = vis2::Vector4f( colorArray[0], colorArray[1], colorArray[2], colorArray[3] );
            
            QVector< VisualBodyWing* >& visWings = BodyVisualization::get().visualBodyWings();
            int visWingCount = visWings.size();
            
            if( wingIndex >= visWingCount ) return;
            if( wingIndex >= 0 ) visWings[wingIndex]->setColor( color );
            else for(int i=0; i<visWingCount; ++i) visWings[i]->setColor( color );
            
            BodyVisualization::get().mRefVisualBodyWing.setColor( color );
        }
        catch (vis2::VisException& e)
        {
            std::cout << e << "\n";
        }
	}
    else if( matchParameters( pParameters, "fs") && pParameters[0]->valueCount() == 4 ) // color, wing name
    {
        try
        {
            vis2::Arrayf colorArray = floatArrayPar( pParameters[0] );
            base::String wingName = stringPar( pParameters[1] );
            vis2::Vector4f color = vis2::Vector4f( colorArray[0], colorArray[1], colorArray[2], colorArray[3] );
            
            if( wingName.startsWith("_reg_") ) wingName = wingName.remove("_reg_");

            QVector< VisualBodyWing* > visBodyWings = BodyVisualization::get().visualBodyWings(wingName);
            int visBodyWingCount = visBodyWings.size();
                
            for(int vbwI=0; vbwI<visBodyWingCount; ++vbwI) visBodyWings[vbwI]->setColor(color);

            BodyVisualization::get().mRefVisualBodyWing.setColor( color );
        }
        catch (vis2::VisException& e)
        {
            std::cout << e << "\n";
        }
    }
    else
    {
        try
        {
            int parameterCount = pParameters.size();
            if( parameterCount < 3 ) return;
            if( pParameters[0]->checkValues<float>() == false ) return;
            
            vis2::Arrayf colorArray = floatArrayPar( pParameters[0] );
            
            int segmentNameCount = parameterCount - 1;
            
            vis2::Array<base::String> segmentNames(segmentNameCount);
            
            for(int i=0; i<segmentNameCount; ++i)
            {
                if( pParameters[i + 1]->checkValues<char>() == false ) return;
                segmentNames.m[i] = stringPar( pParameters[i + 1] );
            }
            
            vis2::Vector4f color = vis2::Vector4f( colorArray[0], colorArray[1], colorArray[2], colorArray[3] );
            
            VisualBodyWing* visBodyWing = BodyVisualization::get().visualBodyWing(segmentNames);
            
            if(visBodyWing == NULL) return;
            
            visBodyWing->setColor(color);
            
            BodyVisualization::get().mRefVisualBodyWing.setColor( color );
            
        }
        catch (vis2::VisException& e)
        {
            std::cout << e << "\n";
        }
    }
}

void
ControlListener::setWingTextureOffset( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "fi") )
	{
        try
        {
            vis2::Arrayf textureOffsetArray = floatArrayPar( pParameters[0] );
            int wingIndex = intPar( pParameters[1] );
            vis2::Vector2f textureOffset = vis2::Vector2f( textureOffsetArray[0], textureOffsetArray[1] );
            
            QVector< VisualBodyWing* >& visWings = BodyVisualization::get().visualBodyWings();
            int visWingCount = visWings.size();
            
            if( wingIndex >= visWingCount ) return;
            if( wingIndex >= 0 ) visWings[wingIndex]->setTextureOffset( textureOffset );
            else for(int i=0; i<visWingCount; ++i) visWings[i]->setTextureOffset( textureOffset );
            
            BodyVisualization::get().mRefVisualBodyWing.setTextureOffset( textureOffset );
        }
        catch (vis2::VisException& e)
        {
            std::cout << e << "\n";
        }
	}
    else if( matchParameters( pParameters, "fs") && pParameters[0]->valueCount() == 2 ) // texture offset, wing name
    {
        try
        {
            vis2::Arrayf textureOffsetArray = floatArrayPar( pParameters[0] );
            base::String wingName = stringPar( pParameters[1] );
            vis2::Vector2f textureOffset = vis2::Vector2f( textureOffsetArray[0], textureOffsetArray[1] );
            
            if( wingName.startsWith("_reg_") ) wingName = wingName.remove("_reg_");
            
            QVector< VisualBodyWing* > visBodyWings = BodyVisualization::get().visualBodyWings(wingName);
            int visBodyWingCount = visBodyWings.size();
            
            for(int vbwI=0; vbwI<visBodyWingCount; ++vbwI) visBodyWings[vbwI]->setTextureOffset(textureOffset);
            
            BodyVisualization::get().mRefVisualBodyWing.setTextureOffset(textureOffset);
        }
        catch (vis2::VisException& e)
        {
            std::cout << e << "\n";
        }
    }
    else
    {
        try
        {
            int parameterCount = pParameters.size();
            if( parameterCount < 3 ) return;
            if( pParameters[0]->checkValues<float>() == false ) return;
            
            vis2::Arrayf textureOffsetArray = floatArrayPar( pParameters[0] );
            
            int segmentNameCount = parameterCount - 1;
            
            vis2::Array<base::String> segmentNames(segmentNameCount);
            
            for(int i=0; i<segmentNameCount; ++i)
            {
                if( pParameters[i + 1]->checkValues<char>() == false ) return;
                segmentNames.m[i] = stringPar( pParameters[i + 1] );
            }
            
            vis2::Vector2f textureOffset = vis2::Vector2f( textureOffsetArray[0], textureOffsetArray[1] );
            
            VisualBodyWing* visBodyWing = BodyVisualization::get().visualBodyWing(segmentNames);
            
            if(visBodyWing == NULL) return;
            
            visBodyWing->setTextureOffset(textureOffset);
            
            BodyVisualization::get().mRefVisualBodyWing.setTextureOffset(textureOffset);
            
        }
        catch (vis2::VisException& e)
        {
            std::cout << e << "\n";
        }
    }
}

void
ControlListener::setWingTextureScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "fi") )
	{
        try
        {
            vis2::Arrayf textureScaleArray = floatArrayPar( pParameters[0] );
            int wingIndex = intPar( pParameters[1] );
            vis2::Vector2f textureScale = vis2::Vector2f( textureScaleArray[0], textureScaleArray[1] );
            
            QVector< VisualBodyWing* >& visWings = BodyVisualization::get().visualBodyWings();
            int visWingCount = visWings.size();
            
            if( wingIndex >= visWingCount ) return;
            if( wingIndex >= 0 ) visWings[wingIndex]->setTextureScale( textureScale );
            else for(int i=0; i<visWingCount; ++i) visWings[i]->setTextureScale( textureScale );
            
            BodyVisualization::get().mRefVisualBodyWing.setTextureScale( textureScale );
        }
        catch (vis2::VisException& e)
        {
            std::cout << e << "\n";
        }
	}
    else if( matchParameters( pParameters, "fs") && pParameters[0]->valueCount() == 2 ) // texture scale, wing name
    {
        try
        {
            vis2::Arrayf textureScaleArray = floatArrayPar( pParameters[0] );
            base::String wingName = stringPar( pParameters[1] );
            vis2::Vector2f textureScale = vis2::Vector2f( textureScaleArray[0], textureScaleArray[1] );
            
            if( wingName.startsWith("_reg_") ) wingName = wingName.remove("_reg_");
            
            QVector< VisualBodyWing* > visBodyWings = BodyVisualization::get().visualBodyWings(wingName);
            int visBodyWingCount = visBodyWings.size();
            
            for(int vbwI=0; vbwI<visBodyWingCount; ++vbwI) visBodyWings[vbwI]->setTextureScale(textureScale);
            
            BodyVisualization::get().mRefVisualBodyWing.setTextureScale(textureScale);
        }
        catch (vis2::VisException& e)
        {
            std::cout << e << "\n";
        }
    }
    else
    {
        try
        {
            int parameterCount = pParameters.size();
            if( parameterCount < 3 ) return;
            if( pParameters[0]->checkValues<float>() == false ) return;
            
            vis2::Arrayf textureScaleArray = floatArrayPar( pParameters[0] );
            
            int segmentNameCount = parameterCount - 1;
            
            vis2::Array<base::String> segmentNames(segmentNameCount);
            
            for(int i=0; i<segmentNameCount; ++i)
            {
                if( pParameters[i + 1]->checkValues<char>() == false ) return;
                segmentNames.m[i] = stringPar( pParameters[i + 1] );
            }
            
            vis2::Vector2f textureScale = vis2::Vector2f( textureScaleArray[0], textureScaleArray[1] );
            
            VisualBodyWing* visBodyWing = BodyVisualization::get().visualBodyWing(segmentNames);
            
            if(visBodyWing == NULL) return;
            
            visBodyWing->setTextureScale(textureScale);
            
            BodyVisualization::get().mRefVisualBodyWing.setTextureScale(textureScale);
            
        }
        catch (vis2::VisException& e)
        {
            std::cout << e << "\n";
        }
    }
}

void
ControlListener::setWingTextureColorScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "fi") )
	{
        try
        {
            float textureColorScale = floatPar( pParameters[0] );
            int wingIndex = intPar( pParameters[1] );;
            
            QVector< VisualBodyWing* >& visWings = BodyVisualization::get().visualBodyWings();
            int visWingCount = visWings.size();
            
            if( wingIndex >= visWingCount ) return;
            if( wingIndex >= 0 ) visWings[wingIndex]->setTextureColorScale( textureColorScale );
            else for(int i=0; i<visWingCount; ++i) visWings[i]->setTextureColorScale( textureColorScale );
            
            BodyVisualization::get().mRefVisualBodyWing.setTextureColorScale( textureColorScale );
        }
        catch (vis2::VisException& e)
        {
            std::cout << e << "\n";
        }
	}
    else if( matchParameters( pParameters, "fs") && pParameters[0]->valueCount() == 1 ) // texture color scale, wing name
    {
        try
        {
            float textureColorScale = floatPar( pParameters[0] );
            base::String wingName = stringPar( pParameters[1] );
            
            if( wingName.startsWith("_reg_") ) wingName = wingName.remove("_reg_");
            
            QVector< VisualBodyWing* > visBodyWings = BodyVisualization::get().visualBodyWings(wingName);
            int visBodyWingCount = visBodyWings.size();
            
            for(int vbwI=0; vbwI<visBodyWingCount; ++vbwI) visBodyWings[vbwI]->setTextureColorScale( textureColorScale );
            
            BodyVisualization::get().mRefVisualBodyWing.setTextureColorScale( textureColorScale );
        }
        catch (vis2::VisException& e)
        {
            std::cout << e << "\n";
        }
    }
    else
    {
        try
        {
            int parameterCount = pParameters.size();
            if( parameterCount < 3 ) return;
            if( pParameters[0]->checkValues<float>() == false ) return;
            
            float textureColorScale = floatPar( pParameters[0] );
            
            int segmentNameCount = parameterCount - 1;
            
            vis2::Array<base::String> segmentNames(segmentNameCount);
            
            for(int i=0; i<segmentNameCount; ++i)
            {
                if( pParameters[i + 1]->checkValues<char>() == false ) return;
                segmentNames.m[i] = stringPar( pParameters[i + 1] );
            }
            
            VisualBodyWing* visBodyWing = BodyVisualization::get().visualBodyWing(segmentNames);
            
            if(visBodyWing == NULL) return;
            
            visBodyWing->setTextureColorScale( textureColorScale );
            
            BodyVisualization::get().mRefVisualBodyWing.setTextureColorScale( textureColorScale );
            
        }
        catch (vis2::VisException& e)
        {
            std::cout << e << "\n";
        }
    }
}

void
ControlListener::setWingTextureAlphaScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "fi") )
	{
        try
        {
            float textureAlphaScale = floatPar( pParameters[0] );
            int wingIndex = intPar( pParameters[1] );;
            
            QVector< VisualBodyWing* >& visWings = BodyVisualization::get().visualBodyWings();
            int visWingCount = visWings.size();
            
            if( wingIndex >= visWingCount ) return;
            if( wingIndex >= 0 ) visWings[wingIndex]->setTextureAlphaScale( textureAlphaScale );
            else for(int i=0; i<visWingCount; ++i) visWings[i]->setTextureAlphaScale( textureAlphaScale );
            
            BodyVisualization::get().mRefVisualBodyWing.setTextureAlphaScale( textureAlphaScale );
        }
        catch (vis2::VisException& e)
        {
            std::cout << e << "\n";
        }
	}
    else if( matchParameters( pParameters, "fs") && pParameters[0]->valueCount() == 1 ) // texture color scale, wing name
    {
        try
        {
            float textureAlphaScale = floatPar( pParameters[0] );
            base::String wingName = stringPar( pParameters[1] );
            
            if( wingName.startsWith("_reg_") ) wingName = wingName.remove("_reg_");
            
            QVector< VisualBodyWing* > visBodyWings = BodyVisualization::get().visualBodyWings(wingName);
            int visBodyWingCount = visBodyWings.size();
            
            for(int vbwI=0; vbwI<visBodyWingCount; ++vbwI) visBodyWings[vbwI]->setTextureAlphaScale( textureAlphaScale );
            
            BodyVisualization::get().mRefVisualBodyWing.setTextureAlphaScale( textureAlphaScale );
        }
        catch (vis2::VisException& e)
        {
            std::cout << e << "\n";
        }
    }
    else
    {
        try
        {
            int parameterCount = pParameters.size();
            if( parameterCount < 3 ) return;
            if( pParameters[0]->checkValues<float>() == false ) return;
            
            float textureAlphaScale = floatPar( pParameters[0] );
            
            int segmentNameCount = parameterCount - 1;
            
            vis2::Array<base::String> segmentNames(segmentNameCount);
            
            for(int i=0; i<segmentNameCount; ++i)
            {
                if( pParameters[i + 1]->checkValues<char>() == false ) return;
                segmentNames.m[i] = stringPar( pParameters[i + 1] );
            }
            
            VisualBodyWing* visBodyWing = BodyVisualization::get().visualBodyWing(segmentNames);
            
            if(visBodyWing == NULL) return;
            
            visBodyWing->setTextureAlphaScale( textureAlphaScale );
            
            BodyVisualization::get().mRefVisualBodyWing.setTextureAlphaScale( textureAlphaScale );
            
        }
        catch (vis2::VisException& e)
        {
            std::cout << e << "\n";
        }
    }
}

void
ControlListener::setWingImageIndex( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "i") )
    {
        int imageIndex = intPar( pParameters[0] );
        
        BodyVisualization::get().selectWingImage( imageIndex  );
    }
}

void
ControlListener::toggleRenderSkeletons( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    GLWindow::get().panel()->toggleRenderSkeletons();
}

void
ControlListener::toggleRenderBoundaries( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    GLWindow::get().panel()->toggleRenderBoundaries();
}

void
ControlListener::setVisPerspective( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "ff") && pParameters[0]->valueCount() == 1 && pParameters[1]->valueCount() == 1 )
    {
        float ffov = floatPar( pParameters[0] );
//        float aspect = static_cast<float>( GLWindow::get().size().height() ) / static_cast<float>( GLWindow::get().size().width() );
        float aspect = floatPar( pParameters[1] );
        
        vis2::SceneObject* rootObject = BodyVisualization::get().mRootObject;
        
        vis2::VisMatrix44f* visProjectionMatrix = static_cast<vis2::VisMatrix44f*>(rootObject->data("projectionMatrix"));
        
        vis2::Matrix44f* projectionMatrix = visProjectionMatrix->matrix();
        projectionMatrix->setPerspective( ffov, aspect, 0.1, 1000.0 );
        
        visProjectionMatrix->setChanged();
    }
}

void
ControlListener::setVisTranslation( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "f") && pParameters[0]->valueCount() == 3  )
    {
        vis2::Arrayf translation = floatArrayPar( pParameters[0] );
 
        vis2::SceneObject* rootObject = BodyVisualization::get().mRootObject;
        
        rootObject->transform()->setPosition( vis2::Vector3f( translation[0], translation[1], translation[2] ) );
        rootObject->transform()->update();
    }
}

void
ControlListener::setVisOrientation( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "f") && pParameters[0]->valueCount() == 3  )
    {
        vis2::Arrayf orientation = floatArrayPar( pParameters[0] );
        
        vis2::SceneObject* rootObject = BodyVisualization::get().mRootObject;
        
        rootObject->transform()->setOrientation( vis2::Quaternion<float>( orientation[0], orientation[1], orientation[2] ) );
        rootObject->transform()->update();
    }
}

void
ControlListener::storeCreatureData( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "s") )
    {
        base::String creatureName = stringPar( pParameters[0] );
        
        BodySimulation::get().event().addEvent( new StoreCreatureDataEvent( creatureName ) );
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Store Creature Data"), __FILE__, __FUNCTION__, __LINE__ ));
}


void
ControlListener::storeCreatureSettings( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "ss") )
    {
        base::String settingsName = stringPar( pParameters[0] );
        base::String fileName = stringPar( pParameters[1] );
        
        BodySimulation::get().event().addEvent( new StoreCreatureSettingsEvent( settingsName, fileName ) );
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Store Creature Settings"), __FILE__, __FUNCTION__, __LINE__ ));
}

void
ControlListener::applyCreatureSettings( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
{
    if( matchParameters( pParameters, "ss") )
    {
        base::String settingsName = stringPar( pParameters[0] );
        base::String creatureName = stringPar( pParameters[1] );
        
        BodySimulation::get().event().addEvent( new ApplyCreatureSettingsEvent( settingsName, creatureName ) );
    }
    else if( matchParameters( pParameters, "ssf") && pParameters[2]->valueCount() == 1 )
    {
        base::String settingsName = stringPar( pParameters[0] );
        base::String creatureName = stringPar( pParameters[1] );
        float mixScale = floatPar( pParameters[2] );
        
        BodySimulation::get().event().addEvent( new ApplyCreatureSettingsEvent( settingsName, creatureName, mixScale ) );
    }
    else if( matchParameters( pParameters, "sssf") && pParameters[3]->valueCount() == 1 )
    {
        base::String settings1Name = stringPar( pParameters[0] );
        base::String settings2Name = stringPar( pParameters[1] );
        base::String creatureName = stringPar( pParameters[2] );
        float mixScale = floatPar( pParameters[3] );
        
        BodySimulation::get().event().addEvent( new ApplyCreatureSettingsEvent( settings1Name, settings2Name, creatureName, mixScale ) );
    }
    else throw(com::ComException( "ERR_OSC", base::String("Wrong Parameters for Change Creature"), __FILE__, __FUNCTION__, __LINE__ ));
}

//void
//ControlListener::toggleRenderCollisionContours( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException)
//{
//    GLWindow::get().panel()->toggleRenderCollisionContours();
//}
