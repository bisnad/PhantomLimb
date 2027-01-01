/** \file iso_control_listener.h
*/

#ifndef _iso_control_listener_h_
#define _iso_control_listener_h_

#include <iostream>
#include <iso_com/iso_com_includes.h>
#include <iso_visual2/iso_vis_array.h>

namespace iso
{

    
class ControlListener : public com::MessageListener
{
public:
    ControlListener();
    ~ControlListener();
    
    void notify(const com::Message& pMessage);
    
protected:
    base::String extractCommand( const com::Message& pMessage ) throw (com::ComException);
	void trimToParameters( com::Message& pMessage ) throw (com::ComException);
	bool matchParameters( const QVector< com::MessageValueGroup* >& pParameters, const base::String& pTypeArray );
    
    base::String stringPar( com::MessageValueGroup* pParameter ) throw (com::ComException);
	int intPar( com::MessageValueGroup* pParameter ) throw (com::ComException);
	vis2::Arrayi intArrayPar( com::MessageValueGroup* pParameter ) throw (com::ComException);
	float floatPar( com::MessageValueGroup* pParameter ) throw (com::ComException);
	vis2::Arrayf floatArrayPar( com::MessageValueGroup* pParameter ) throw (com::ComException);
	bool boolPar( com::MessageValueGroup* pParameter ) throw (com::ComException);
    
    void setSpringSimStepSize( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setSpringSimStepCount( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setDamping( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setGravity( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setViscosityScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setPropulsionScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    
    void setBodySegmentSpringLength( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setBodySegmentSpringDir( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setBodySegmentSpringLengthStiffness( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setBodySegmentSpringDirStiffness( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setBodySegmentSpringDamping( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setBodySegmentPointMass( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setBodySegmentWidth( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    
    void setBodySegmentDir( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void addBodySegmentDir( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    
    void configureBodySegmentSpringLength( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void configureBodySegmentSpringLengthStiffness( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void configureBodySegmentSpringDirStiffness( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void configureBodySegmentSpringDamping( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void configureBodySegmentPointMass( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void configureBodySegmentWidth( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void configureBodySegmentProperties( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    
    void addBodySegment( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void extendBodySegment( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void shrinkBodySegment( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void fractureBodySegment( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void appendBodySegments( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void attachBodySegments( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void detachBodySegments( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void joinBodySegments( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void removeBodySegment( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void changeBodySegment( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    
    void setBodySegmentPosition( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setBodySegmentDirection( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    
    void setPointPosition( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void changePointPosition( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    
    void setBodySegmentAttraction( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    
    void addPointAttraction( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void changePointAttraction( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void removePointAttraction( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    
    void setSkeletonTrackerActive( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setSkeletonTrackerPositionOffset( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setSkeletonTrackerPositionScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setSkeletonTrackerXYFlipped( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    
    void setContourTrackerActive( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setContourTrackerPositionOffset( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setContourTrackerPositionScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setContourTrackerXYFlipped( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setContourTrackerBoundaryOffset( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    
    void addSkeletonAttachment( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setSkeletonAttachmentOffset( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void removeSkeletonAttachment( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    
    void addSkeletonTraceControl( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void removeSkeletonTraceControl( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    
    void createNeuron( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void removeNeuron( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    
    void connectNeurons( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void disconnectNeurons( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    
    void setNeuronActivity( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
	void addNeuronActivity( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setNeuronMinActivity( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setNeuronMaxActivity( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setNeuronGain( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setNeuronDecay( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setNeuronFireThreshold( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setNeuronFireDecay( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setNeuronRefractoryPeriod( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    
    void setNeuralConnectionScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setNeuralConnectionDelay( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    
    void createDirMotor( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void createLengthMotor( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void removeMotor( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setMotorDir( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setMotorLength( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setMotorEffectScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    
    void createDirSensor( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void createLengthSensor( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void removeSensor( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setSensorDir( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setSensorLength( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    
    void addBoundary( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void removeBoundary( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setBoundaryContour( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setBoundaryDepth( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setBoundaryOuter( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setBoundaryActive( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setBoundaryCollisionActive( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setBoundaryRepulsionActive( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setBoundaryWrapActive( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setBoundaryRepulsionDistance( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setBoundaryRepulsionAmount( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void addBoundaryAssignment( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void removeBoundaryAssignment( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setBoundaryRegionColor( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setBoundaryRegionVisibility( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);

    void clearSimulation( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void removeCreature( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void saveSimulation( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void restoreSimulation( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void saveCreature( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void restoreCreature( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void saveVisualization( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void restoreVisualization( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    
    void registerBodySegment( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void deregisterBodySegment( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);

    void registerNeuron( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void deregisterNeuron( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    
    void registerCollisions( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void deregisterCollisions( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void registerRepulsions( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void deregisterRepulsions( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    
    void setViewScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setViewTranslation( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setBGColor( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setLightPos( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setLightDiffuseScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setLightAmbientScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setLightSpecularScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setLightSpecularPow( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setHrSurfaceScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setLrSurfaceScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setHrTransWireScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setLrTransWireScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setHrLongWireScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setLrLongWireScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setBlurHrSurfaceScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setBlurLrSurfaceScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setBlurHrTransWireScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setBlurLrTransWireScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setBlurHrLongWireScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setBlurLrLongWireScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setFinalScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setHRLineWidthScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setLRLineWidthScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    
    void setSegmentWidthScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setSegmentLineWidth( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setSegmentColor( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setSegmentTextureOffset( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setSegmentTextureScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    
    void setSegmentTextureColorScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setSegmentTextureAlphaScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setSegmentImageIndex( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);

    void addWing( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void removeWing( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    
    void setWingLineWidth( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setWingColor( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setWingTextureOffset( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setWingTextureScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    
    void setWingTextureColorScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setWingTextureAlphaScale( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setWingImageIndex( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    
    void toggleRenderSkeletons( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void toggleRenderBoundaries( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    
    void setVisPerspective( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setVisTranslation( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void setVisOrientation( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    
    void storeCreatureData( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void storeCreatureSettings( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
    void applyCreatureSettings( const QVector< com::MessageValueGroup* >& pParameters ) throw (com::ComException);
	
	com::Message mMessage;
	base::String mOSCCommand;
	com::Message mOSCParameters;
};

    
};

#endif /* defined(__Plant__iso_control_listener__) */
