#include <QApplication>
#include <iso_visual2/iso_vis_includes.h>
#include "glwindow.h"
#include "glpanel.h"
#include "spring_simulation.h"
#include "field_simulation.h"
#include "body_simulation.h"
#include "boundary.h"
#include "body_visualization.h"
#include "body_node.h"
#include "body_segment.h"
#include "extend_body_segment_event.h"
#include "add_body_segment_event.h"
#include "add_skeleton_attachment_event.h"
#include "vector_field.h"
#include "body_node_tools.h"
#include "iso_com_manager.h"
#include "skeleton.h"
#include "skeleton_recorder.h"
#include "imu.h"
#include <iostream>

#include <jansson.h>

#include "image_archive.h"
#include "serialize_tools.h"
#include "body_grow_system.h"
#include "evolution.h"

using namespace iso;

int main( int argc, char **argv )
{
    // Initialization
    
    QApplication a(argc, argv);
	GLWindow& window = GLWindow::get();
    vis2::Math& math = vis2::Math::get();
    ComManager& comManager = ComManager::get();
    BodySimulation& bodySim = BodySimulation::get();
    SpringSimulation3D& springSim = SpringSimulation3D::get();
    
    float phi_2 = vis2::Math::PI * 0.5;
    
    // Communication Setup
    
    comManager.createSkeletonTrackListener(7600);
    comManager.createContourTrackListener(7700);
    comManager.createIMUTrackListener(7800);
    comManager.createControlListener(7400);
    comManager.createSender("BodySender", "169.254.196.11", 57120, com::UDP, com::OSC );
    //comManager.createSender("BodySender", "127.0.0.1", 57120, com::UDP, com::OSC );
    comManager.createSender("CollisionSender", "127.0.0.1", 57120, com::UDP, com::OSC );
    
    
    // Tracking Setup
    SkeletonTrackListener* skeletonTrackListener = ComManager::get().skeletonTrackListener();
    skeletonTrackListener->configureSkeletonTracker(0, 0, vis2::Vector3f(1.605, 1.0, 1.0), vis2::Vector3f(0.11, 0.0, 0.0), false );
    skeletonTrackListener->configureSkeletonTracker(1, 2, vis2::Vector3f(1.0, -1.0, 1.0), vis2::Vector3f(0.0, 0.0, 0.0), false );
    bodySim.addSkeletons(4);
    
    //    ContourTrackListener* contourTrackListener = ComManager::get().contourTrackListener();
    //    contourTrackListener->configureTracker(0, 0, vis2::Vector3f(-1.605, -1.0, 1.0), vis2::Vector3f(1.6169, 1.0, 0.0), false );
    //    contourTrackListener->configureTracker(1, 5, vis2::Vector3f(-1.605, -1.0, 1.0), vis2::Vector3f(1.6169, 1.0, 0.0), false );
    //
    //    int trackBoundaryCount = 10;
    //    for(int bI=0; bI<trackBoundaryCount; ++bI)
    //    {
    //        bodySim.addBoundary( Boundary( base::String("trackBoundary%1").arg(bI), vis2::Arrayf( 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 ), true, 0.01, 0.01 )  );
    //        bodySim.boundary( base::String("trackBoundary%1").arg(bI) )->setOuterBoundary(false);
    //        bodySim.boundary( base::String("trackBoundary%1").arg(bI) )->setRepulsionActive(true);
    //        bodySim.boundary( base::String("trackBoundary%1").arg(bI) )->setRepulsionDistance(0.02);
    //        bodySim.boundary( base::String("trackBoundary%1").arg(bI) )->setRepulsionAmount(0.1);
    //    }
    
    
    try
    {
        SerializeTools::get().restoreSimulation("../../../NeuronVisual5_Data/SimSettings2/ultrastiffNoSwim.json" );
        //        springSim.setGravity( vis2::Vector3f( 0.0, 0.0003, 0.0 ) );
        springSim.setDamping(0.115);
        //        springSim.setPropulsionScale(0.3);
        //        springSim.setViscosityScale(0.0368);
        bodySim.setSpringSimStepCount(100);
        bodySim.setSpringSimStepSize(0.01);
        
        // add boundary
        bodySim.addBoundary( Boundary("boundary0", vis2::Arrayf( 0.0, 0.0, 2.0, 0.0, 2.0, 1.6, 0.0, 1.6 ), true, 0.04, 0.2 )  );
        bodySim.boundary("boundary0")->setActive(false);
        bodySim.boundary("boundary0")->setRepulsionActive(true);
        bodySim.boundary("boundary0")->setRepulsionDistance(0.0);
        bodySim.boundary("boundary0")->setRepulsionAmount(0.0001);
        bodySim.boundary("boundary0")->setDepth( vis2::Vector2f( 0.0, 1.0 ) );
        
        // add boundary
        bodySim.addBoundary( Boundary("boundary1", vis2::Arrayf( 0.0, 0.0, 1.0, 0.0, 1.0, 1.6, 0.0, 1.6 ), true, 0.04, 0.2 )  );
        bodySim.boundary("boundary1")->setActive(true);
        bodySim.boundary("boundary1")->setCollisionActive(true);
        bodySim.boundary("boundary1")->setRepulsionActive(true);
        bodySim.boundary("boundary1")->setWrapActive(false);
        bodySim.boundary("boundary1")->setRepulsionDistance(0.0);
        bodySim.boundary("boundary1")->setRepulsionAmount(0.0001);
        bodySim.boundary("boundary1")->setDepth( vis2::Vector2f( 0.0, 0.01 ) );
        
        // add boundary
        bodySim.addBoundary( Boundary("boundary2", vis2::Arrayf( 1.0, 0.0, 2.0, 0.0, 2.0, 1.6, 1.0, 1.6 ), true, 0.04, 0.2 )  );
        bodySim.boundary("boundary2")->setActive(false);
        bodySim.boundary("boundary2")->setRepulsionActive(true);
        bodySim.boundary("boundary2")->setRepulsionDistance(0.0);
        bodySim.boundary("boundary2")->setRepulsionAmount(0.0001);
        bodySim.boundary("boundary2")->setDepth( vis2::Vector2f( 0.0, 1.0 ) );
        
        // Creature Setup
        SerializeTools::get().restoreCreature("humanoid_base_soft.json", "creature0", vis2::Vector3f(0.50, 0.55, 0.0), vis2::Vector3f(0.0, 1.0, 0.0), 0.01 );
        bodySim.addBoundaryAssignment("boundary1");
        
        // Store Creature Settings
        SimulationSettingsManager::get().storeCreatureData( SimulationData("creature0") );
        
        base::String creatureFileDirectory = "../../../NeuronVisual5_Data/NewEvoCreatures2/Manual_Evo_Humanoid_Creature_Movement_Ultrasstiff_v1_28.12.2014_selected";
        
        //        vis2::Array< base::String > creatureFileNames(23);
        //        creatureFileNames[0] = "humanoid_base_soft.json";
        //        creatureFileNames[1] = "Generation1_Phenotype3_Handpicked.json";
        //        creatureFileNames[2] = "Generation1_Phenotype13_Handpicked.json";
        //        creatureFileNames[3] = "Generation1_Phenotype14_Handpicked.json";
        //        creatureFileNames[4] = "Generation2_Phenotype3_Handpicked.json";
        //        creatureFileNames[5] = "Generation2_Phenotype6_Handpicked.json";
        //        creatureFileNames[6] = "Generation2_Phenotype12_Handpicked.json";
        //        creatureFileNames[7] = "Generation2_Phenotype15_Handpicked.json";
        //        creatureFileNames[8] = "Generation2_Phenotype17_Handpicked.json";
        //        creatureFileNames[9] = "Generation2_Phenotype24_Handpicked.json";
        //        creatureFileNames[10] = "Generation2_Phenotype29_Handpicked.json";
        //        creatureFileNames[11] = "Generation3_Phenotype1_Handpicked.json";
        //        creatureFileNames[12] = "Generation3_Phenotype3_Handpicked.json";
        //        creatureFileNames[13] = "Generation3_Phenotype6_Handpicked.json";
        //        creatureFileNames[14] = "Generation4_Phenotype11_Handpicked.json";
        //        creatureFileNames[15] = "Generation4_Phenotype12_Handpicked.json";
        //        creatureFileNames[16] = "Generation4_Phenotype22_Handpicked.json";
        //        creatureFileNames[17] = "Generation5_Phenotype3_Handpicked.json";
        //        creatureFileNames[18] = "Generation5_Phenotype6_Handpicked.json";
        //        creatureFileNames[19] = "Generation5_Phenotype14_Handpicked.json";
        //        creatureFileNames[20] = "Generation5_Phenotype17_Handpicked.json";
        //        creatureFileNames[21] = "Generation9_Phenotype23.json";
        //        creatureFileNames[22] = "Generation10_Phenotype0.json";
        
        vis2::Array< base::String > creatureFileNames(15);
        creatureFileNames[0] = "humanoid_base_soft.json";
        creatureFileNames[1] = "Generation1_Phenotype13_Handpicked.json";
        creatureFileNames[2] = "Generation1_Phenotype14_Handpicked.json";
        creatureFileNames[3] = "Generation2_Phenotype3_Handpicked.json";
        creatureFileNames[4] = "Generation2_Phenotype12_Handpicked.json";
        creatureFileNames[5] = "Generation2_Phenotype17_Handpicked.json";
        creatureFileNames[6] = "Generation2_Phenotype29_Handpicked.json";
        creatureFileNames[7] = "Generation3_Phenotype1_Handpicked.json";
        creatureFileNames[8] = "Generation3_Phenotype3_Handpicked.json";
        creatureFileNames[9] = "Generation3_Phenotype6_Handpicked.json";
        creatureFileNames[10] = "Generation4_Phenotype11_Handpicked.json";
        creatureFileNames[11] = "Generation5_Phenotype14_Handpicked.json";
        creatureFileNames[12] = "Generation5_Phenotype17_Handpicked.json";
        creatureFileNames[13] = "Generation9_Phenotype23.json";
        creatureFileNames[14] = "Generation10_Phenotype0.json";
        
        for(int cI=0; cI<creatureFileNames.size(); ++cI)
        {
            SimulationSettingsManager::get().storeCreatureSettings( base::String("settings%1").arg(cI), SerializeTools::get().restore( base::String("%1/%2").arg(creatureFileDirectory).arg(creatureFileNames[cI]) ) );
        }
        SimulationSettingsManager::get().storeCreatureData( SimulationData("creature0") );
        
        // scale length motors and motor neuron activities
        float lengthScale = 1.0; // 1.5
        float neuronActivity = 0.01;
        const QVector< MotorNeuron* >& motors = bodySim.motorNeurons("creature0");
        int motorCount = motors.size();
        for(int mI=0; mI<motors.size(); ++mI)
        {
            LengthMotor* lengthMotor = dynamic_cast<LengthMotor*>(motors[mI]);
            if( lengthMotor == NULL ) continue;
            
            lengthMotor->setMaxLength( lengthMotor->maxLength() * lengthScale );
            
            const Neuron* lengthMotorNeuron = lengthMotor->neuron();
            const_cast<Neuron*>(lengthMotorNeuron)->setActivity(neuronActivity);
        }
        
        // change creature spring properties
        float springDirStiffness = 0.2;
        float springDamping = 0.05;
        const QVector< BodySegment* >& creatureSegments = bodySim.bodySegments("creature");
        int segmentCount = creatureSegments.size();
        for(int segI=0; segI<segmentCount; ++segI)
        {
            const QVector< DirSpring3D* >& segmentSprings = creatureSegments[segI]->springs();
            int springCount = segmentSprings.size();
            
            for(int sprI=0; sprI<springCount; ++sprI)
            {
                DirSpring3D* spring = segmentSprings[sprI];
                spring->setDamping(springDamping);
                spring->setDirStiffness(springDirStiffness);
            }
        }
        
        //        // fix mass point
        //        bodySim.bodySegment("creature0_segment0")->springs()[0]->massPoint1()->setMass(0.0);
        //        bodySim.bodySegment("creature0_segment0")->springs()[0]->massPoint2()->setMass(0.0);
        
    }
    catch(serialize::SerializeException& e)
    {
        std::cout << e << "\n";
        return 1;
    }
    
    //    BodySimulation::get().event().addEvent( new AddSkeletonAttachmentEvent( "skelAttachment_head", "creature0_segment0", 0, 0, "Head" ) );
    //    BodySimulation::get().event().addEvent( new AddSkeletonAttachmentEvent( "skelAttachment_neck", "creature0_segment0", 2, 0, "Neck" ) );
    //    BodySimulation::get().event().addEvent( new AddSkeletonAttachmentEvent( "skelAttachment_torso", "creature0_segment0", 3, 0, "Torso" ) );
    //    BodySimulation::get().event().addEvent( new AddSkeletonAttachmentEvent( "skelAttachment_leftShoulder", "creature0_segment1", 1, 0, "LeftShoulder" ) );
    //    BodySimulation::get().event().addEvent( new AddSkeletonAttachmentEvent( "skelAttachment_leftElbow", "creature0_segment1", 2, 0, "LeftElbow" ) );
    //    BodySimulation::get().event().addEvent( new AddSkeletonAttachmentEvent( "skelAttachment_leftHand", "creature0_segment1", 3, 0, "LeftHand" ) );
    //    BodySimulation::get().event().addEvent( new AddSkeletonAttachmentEvent( "skelAttachment_rightShoulder", "creature0_segment2", 1, 0, "RightShoulder" ) );
    //    BodySimulation::get().event().addEvent( new AddSkeletonAttachmentEvent( "skelAttachment_rightElbow", "creature0_segment2", 2, 0, "RightElbow" ) );
    //    BodySimulation::get().event().addEvent( new AddSkeletonAttachmentEvent( "skelAttachment_rightHand", "creature0_segment2", 3, 0, "RightHand" ) );
    //    BodySimulation::get().event().addEvent( new AddSkeletonAttachmentEvent( "skelAttachment_leftHip", "creature0_segment3", 1, 0, "LeftHip" ) );
    //    BodySimulation::get().event().addEvent( new AddSkeletonAttachmentEvent( "skelAttachment_leftKnee", "creature0_segment3", 2, 0, "LeftKnee" ) );
    //    BodySimulation::get().event().addEvent( new AddSkeletonAttachmentEvent( "skelAttachment_leftFoot", "creature0_segment3", 3, 0, "LeftFoot" ) );
    //
    //    BodySimulation::get().event().addEvent( new AddSkeletonAttachmentEvent( "skelAttachment_rightHip", "creature0_segment4", 1, 0, "RightHip" ) );
    //    BodySimulation::get().event().addEvent( new AddSkeletonAttachmentEvent( "skelAttachment_rightKnee", "creature0_segment4", 2, 0, "RightKnee" ) );
    //    BodySimulation::get().event().addEvent( new AddSkeletonAttachmentEvent( "skelAttachment_rightFoot", "creature0_segment4", 3, 0, "RightFoot" ) );
    
    //    , mLeftShoulder( 1.0, vis2::Vector3f(0.4, 0.7, 0.0) )
    //    , mRightShoulder( 1.0, vis2::Vector3f(0.6, 0.7, 0.0) )
    //    , mLeftElbow( 1.0, vis2::Vector3f(0.2, 0.7, 0.0) )
    //    , mRightElbow( 1.0, vis2::Vector3f(0.8, 0.7, 0.0) )
    //    , mNeck( 1.0, vis2::Vector3f(0.0, 0.5, 0.7) )
    //    , mLeftHand( 1.0, vis2::Vector3f(0.0, 0.7, 0.0) )
    //    , mRightHand( 1.0, vis2::Vector3f(1.0, 0.7, 0.0) )
    //    , mLeftHip( 1.0, vis2::Vector3f(0.4, 0.5, 0.0) )
    //    , mRightHip( 1.0, vis2::Vector3f(0.6, 0.5, 0.0) )
    //    , mLeftKnee( 1.0, vis2::Vector3f(0.4, 0.25, 0.0) )
    //    , mRightKnee( 1.0, vis2::Vector3f(0.6, 0.25, 0.0) )
    //    , mLeftFoot( 1.0, vis2::Vector3f(0.4, 0.0, 0.0) )
    //    , mRightFoot( 1.0, vis2::Vector3f(0.6, 0.0, 0.0) )
    
    /////////////////////////////////
    // body visualization settings //
    /////////////////////////////////
    
    BodyVisualization& bodyVisualization = BodyVisualization::get();
    
	// add segment and wing textures
    try
    {
        bodyVisualization.addSegmentImage("segmentTexture_2_1.jpg");
        bodyVisualization.addSegmentImage("segmentTexture_2_2.jpg");
        bodyVisualization.addSegmentImage("segmentTexture_2_3.jpg");
        bodyVisualization.addSegmentImage("segmentTexture_2_4.jpg");
        bodyVisualization.addSegmentImage("segmentTexture_2_5.jpg");
        bodyVisualization.addSegmentImage("segmentTexture_2_6.jpg");
        bodyVisualization.addSegmentImage("segmentTexture_2_7.jpg");
        bodyVisualization.addSegmentImage("segmentTexture_2_8.jpg");
        bodyVisualization.addSegmentImage("segmentTexture_2_9.jpg");
        bodyVisualization.addSegmentImage("segmentTexture_2_10.jpg");
        bodyVisualization.addSegmentImage("segmentTexture_2_11.jpg");
        bodyVisualization.addSegmentImage("segmentTexture_2_12.jpg");
        bodyVisualization.addSegmentImage("segmentTexture_2_13.jpg");
        bodyVisualization.addSegmentImage("segmentTexture_2_14.jpg");
        bodyVisualization.addSegmentImage("segmentTexture_2_15.jpg");
        bodyVisualization.addSegmentImage("segmentTexture_2_16.jpg");
        bodyVisualization.addSegmentImage("segmentTexture_2_17.jpg");
        
        bodyVisualization.addWingImage("wingTexture_2_1.jpg");
        bodyVisualization.addWingImage("wingTexture_2_2.jpg");
        bodyVisualization.addWingImage("wingTexture_2_3.jpg");
        bodyVisualization.addWingImage("wingTexture_2_4.jpg");
        bodyVisualization.addWingImage("wingTexture_2_5.jpg");
        bodyVisualization.addWingImage("wingTexture_2_6.jpg");
        bodyVisualization.addWingImage("wingTexture_2_7.jpg");
        bodyVisualization.addWingImage("wingTexture_2_8.jpg");
        bodyVisualization.addWingImage("wingTexture_2_9.jpg");
        bodyVisualization.addWingImage("wingTexture_2_10.jpg");
        bodyVisualization.addWingImage("wingTexture_2_11.jpg");
        bodyVisualization.addWingImage("wingTexture_2_12.jpg");
        bodyVisualization.addWingImage("wingTexture_2_13.jpg");
        bodyVisualization.addWingImage("wingTexture_2_14.jpg");
        bodyVisualization.addWingImage("wingTexture_2_15.jpg");
        bodyVisualization.addWingImage("wingTexture_2_16.jpg");
        bodyVisualization.addWingImage("wingTexture_2_17.jpg");
    }
    catch (vis2::VisException& e)
    {
        std::cout << e << "\n";
        return 0;
    }
    
    //window.panel()->restore("../../../NeuronVisual5_Data/VisSettings/vis.json");
    window.panel()->restore("visSave.json");
    
    window.panel()->setupSyphon( vis2::Vector2ui( 2 * 800, 1280 ), "PhantomLimb" );
    
    window.resize( 2 * 800, 1280 ); // 1280, 800
    window.show();
    
    BodyVisualization::get().setPerspective(31.41272, 1.25); // 31.413879, 1.6
    BodyVisualization::get().setTranslation( vis2::Vector3f(1.0, -0.114, -500.0) ); // 0.814, 0.184, -500.0
    BodyVisualization::get().setOrientation( vis2::Quaternionf( 0.0, math::PI, 0.0 ) );
    
	window.raise();
	return a.exec();
}