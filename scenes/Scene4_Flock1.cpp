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
#include "simulation_settings.h"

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
    
    ContourTrackListener* contourTrackListener = ComManager::get().contourTrackListener();
    contourTrackListener->configureTracker(0, 0, vis2::Vector3f(-1.605, -1.0, 1.0), vis2::Vector3f(1.6169, 1.0, 0.0), false );
    contourTrackListener->configureTracker(1, 5, vis2::Vector3f(-1.605, -1.0, 1.0), vis2::Vector3f(1.6169, 1.0, 0.0), false );
    
    int trackBoundaryCount = 10;
    for(int bI=0; bI<trackBoundaryCount; ++bI)
    {
        bodySim.addBoundary( Boundary( base::String("trackBoundary%1").arg(bI), vis2::Arrayf( 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 ), true, 0.01, 0.01 )  );
        bodySim.boundary( base::String("trackBoundary%1").arg(bI) )->setOuterBoundary(false);
        bodySim.boundary( base::String("trackBoundary%1").arg(bI) )->setRepulsionActive(true);
        bodySim.boundary( base::String("trackBoundary%1").arg(bI) )->setRepulsionDistance(0.02);
        bodySim.boundary( base::String("trackBoundary%1").arg(bI) )->setRepulsionAmount(0.1);
    }
    
    try
    {
        // Simulation Setup
        
        SerializeTools::get().restoreSimulation("../../../NeuronVisual5_Data/SimSettings2/softSim2.json" );
        //SerializeTools::get().restoreSimulation("../../../NeuronVisual5_Data/SimSettings2/ultrastiffSwimSim.json" );
        //        springSim.setGravity( vis2::Vector3f( 0.0, 0.0003, 0.0 ) );
        //        springSim.setDamping(0.009);
        //        springSim.setPropulsionScale(0.3);
        //        springSim.setViscosityScale(0.3);
        //        bodySim.setSpringSimStepCount(10);
        //        bodySim.setSpringSimStepSize(0.07);
        
        // add boundary
        bodySim.addBoundary( Boundary("boundary0", vis2::Arrayf( 0.0, 0.0, 2.0, 0.0, 2.0, 1.6, 0.0, 1.6 ), true, 0.04, 0.2 )  );
        bodySim.boundary("boundary0")->setActive(true);
        bodySim.boundary("boundary0")->setCollisionActive(false);
        bodySim.boundary("boundary0")->setRepulsionActive(false);
        bodySim.boundary("boundary0")->setWrapActive(true);
        bodySim.boundary("boundary0")->setRepulsionDistance(0.0);
        bodySim.boundary("boundary0")->setRepulsionAmount(0.0001);
        bodySim.boundary("boundary0")->setDepth( vis2::Vector2f( 0.0, 1.0 ) );
        
        // add boundary
        bodySim.addBoundary( Boundary("boundary1", vis2::Arrayf( -0.2, -0.2, 1.2, -0.2, 1.2, 1.8, -0.2, 1.8 ), true, 0.04, 0.2 )  );
        bodySim.boundary("boundary1")->setActive(false);
        bodySim.boundary("boundary1")->setCollisionActive(false);
        bodySim.boundary("boundary1")->setRepulsionActive(false);
        bodySim.boundary("boundary1")->setWrapActive(true);
        bodySim.boundary("boundary1")->setRepulsionDistance(0.0);
        bodySim.boundary("boundary1")->setRepulsionAmount(0.0001);
        bodySim.boundary("boundary1")->setDepth( vis2::Vector2f( 0.0, 1.0 ) );
        
        // add boundary
        bodySim.addBoundary( Boundary("boundary2", vis2::Arrayf( 1.0, 0.0, 2.0, 0.0, 2.0, 1.6, 1.0, 1.6 ), true, 0.04, 0.2 )  );
        bodySim.boundary("boundary2")->setActive(false);
        bodySim.boundary("boundary2")->setCollisionActive(false);
        bodySim.boundary("boundary2")->setRepulsionActive(false);
        bodySim.boundary("boundary2")->setWrapActive(true);
        bodySim.boundary("boundary2")->setRepulsionDistance(0.0);
        bodySim.boundary("boundary2")->setRepulsionAmount(0.0001);
        bodySim.boundary("boundary2")->setDepth( vis2::Vector2f( 0.0, 1.0 ) );
        
        // add boundary
        bodySim.addBoundary( Boundary("boundary3", vis2::Arrayf( -2.5, 0.0, -0.5, 0.0, -0.5, 1.6, -2.5, 1.6 ), true, 0.04, 0.2 )  );
        bodySim.boundary("boundary3")->setActive(true);
        bodySim.boundary("boundary3")->setCollisionActive(false);
        bodySim.boundary("boundary3")->setRepulsionActive(false);
        bodySim.boundary("boundary3")->setWrapActive(true);
        bodySim.boundary("boundary3")->setRepulsionDistance(0.0);
        bodySim.boundary("boundary3")->setRepulsionAmount(0.0001);
        bodySim.boundary("boundary3")->setDepth( vis2::Vector2f( 0.0, 1.0 ) );
        
        // Manual_Evo_Fork_Creature_Soft_01.01.2015
        // Generation1_Phenotype14_Handpicked
        // Generation2_Phenotype19_Handpicked
        // Generation3_Phenotype13_Handpicked
        // Generation3_Phenotype14_Handpicked
        
        
        
        // Generation2_Phenotype1_Handpicked
        
        
        // Creature Setup
        int creatureCount = 15;
        vis2::Array< base::String > creatureFileNames(20);
        int creatureFileNameIndex = 7; // 0 // 1!! // 2 // 4 // 6!! // 7!!
        
        // 6 needs some time for the creatures to turn
        
        creatureFileNames[0] = "Generation5_Phenotype19_Handpicked.json";
        creatureFileNames[1] = "Generation7_Phenotype27_Handpicked.json";
        creatureFileNames[2] = "Generation9_Phenotype26_Handpicked.json";
        creatureFileNames[3] = "Generation11_Phenotype9_Handpicked.json";
        creatureFileNames[4] = "Generation11_Phenotype12_Handpicked.json";
        creatureFileNames[5] = "Generation11_Phenotype17_Handpicked.json";
        creatureFileNames[6] = "Generation11_Phenotype19_Handpicked.json";
        creatureFileNames[7] = "Generation11_Phenotype28_Handpicked.json";
        creatureFileNames[8] = "Generation12_Phenotype5_Handpicked.json";
        creatureFileNames[9] = "Generation12_Phenotype23_Handpicked.json";
        creatureFileNames[10] = "Generation12_Phenotype25_Handpicked.json";
        
        creatureFileNames[11] = "Generation13_Phenotype2_Handpicked.json";
        
        
        
        //        Generation13_Phenotype2_Handpicked.json
        //        Generation13_Phenotype19_Handpicked.json
        //        Generation13_Phenotype24_Handpicked.json
        //        Generation14_Phenotype5_Handpicked.json
        //        Generation14_Phenotype16_Handpicked.json
        //        Generation15_Phenotype6_Handpicked.json
        //        Generation15_Phenotype8_Handpicked.json
        //        Generation15_Phenotype16_Handpicked.json
        //        Generation16_Phenotype0.json
        //        Generation16_Phenotype7_Handpicked.json
        //        Generation16_Phenotype15_Handpicked.json
        //        Generation16_Phenotype18_Handpicked.json
        //        Generation16_Phenotype23_Handpicked.json
        //        Generation16_Phenotype26_Handpicked.json
        //        Generation17_Phenotype0.json
        //        Generation17_Phenotype1_Handpicked.json
        //        Generation17_Phenotype6_Handpicked.json
        //        Generation17_Phenotype11_Handpicked.json
        //        Generation17_Phenotype16_Handpicked.json
        //        Generation17_Phenotype26_Handpicked.json
        //        Generation17_Phenotype29_Handpicked.json
        
        if( creatureFileNameIndex == 0 )
        {
            bodySim.setSpringSimStepSize(0.08);
            springSim.setDamping(0.0065);
            springSim.setPropulsionScale(0.0798);
            springSim.setViscosityScale(0.11210);
        }
        if( creatureFileNameIndex == 1 )
        {
            bodySim.setSpringSimStepSize(0.0862);
            springSim.setDamping(0.0153);
            springSim.setPropulsionScale(0.0960);
            springSim.setViscosityScale(0.0315);
        }
        if( creatureFileNameIndex == 2 )
        {
            bodySim.setSpringSimStepSize(0.08);
            springSim.setDamping(0.1024);
            springSim.setPropulsionScale(0.3218);
            springSim.setViscosityScale(0.0);
        }
        if( creatureFileNameIndex == 4 )
        {
            bodySim.setSpringSimStepSize(0.0862);
            springSim.setDamping(0.04);
            springSim.setPropulsionScale(0.16);
            springSim.setViscosityScale(0.083);
        }
        if( creatureFileNameIndex == 5 )
        {
            bodySim.setSpringSimStepSize(0.0862);
            springSim.setDamping(0.0065);
            springSim.setPropulsionScale(0.0798);
            springSim.setViscosityScale(0.1121);
        }
        if( creatureFileNameIndex == 6 )
        {
            bodySim.setSpringSimStepSize(0.0862);
            springSim.setDamping(0.0065);
            springSim.setPropulsionScale(0.0927);
            springSim.setViscosityScale(0.0573);
        }
        if( creatureFileNameIndex == 7 )
        {
            bodySim.setSpringSimStepSize(0.0862);
            springSim.setDamping(0.0065);
            springSim.setPropulsionScale(0.0798);
            springSim.setViscosityScale(0.1121);
        }
        if( creatureFileNameIndex == 8 )
        {
            bodySim.setSpringSimStepSize(0.0862);
            springSim.setDamping(0.0065);
            springSim.setPropulsionScale(0.0516);
            springSim.setViscosityScale(0.1516);
        }
        if( creatureFileNameIndex == 9 )
        {
            bodySim.setSpringSimStepSize(0.0862);
            springSim.setDamping(0.0065);
            springSim.setPropulsionScale(0.0798);
            springSim.setViscosityScale(0.1121);
        }
        if( creatureFileNameIndex == 10 )
        {
            bodySim.setSpringSimStepSize(0.0862);
            springSim.setDamping(0.0315);
            springSim.setPropulsionScale(0.1798);
            springSim.setViscosityScale(0.0573);
        }
        
        vis2::Vector3f creatureDirection( 1.0, 0.0, 0.0 );
        //vis2::Vector3f creatureDirection( -0.5, -1.0, 0.0 );
        
        for(int cI=0; cI<creatureCount; ++cI)
        {
            SerializeTools::get().restoreCreature(base::String("../../../NeuronVisual5_Data/NewEvoCreatures2/Manual_Evo_Pole_Creature_Soft_01.01.2015_2_selected/%1").arg(creatureFileNames[creatureFileNameIndex]), base::String("creature%1").arg(cI), vis2::Vector3f( math.random( -0.2, 1.2 ), math.random(-0.2, 1.8), 0.0 ), creatureDirection.normalised(), 1.0 );
        }
        
        if( creatureFileNameIndex == 6 )
        {
            bodySim.boundary("boundary0")->setActive(false);
            bodySim.boundary("boundary3")->setVertices( vis2::Arrayf( 0.2, 0.0, 0.8, 0.0, 0.8, 1.6, 0.2, 1.6 ) );
            bodySim.addBoundaryAssignment("boundary3");
        }
        if( creatureFileNameIndex == 7 )
        {
            bodySim.boundary("boundary0")->setActive(false);
            bodySim.boundary("boundary3")->setVertices( vis2::Arrayf( -0.8, 0.0, -0.2, 0.0, -0.2, 1.6, -0.8, 1.6 ) );
            //bodySim.boundary("boundary3")->setVertices( vis2::Arrayf( 0.2, 0.0, 0.8, 0.0, 0.8, 1.6, 0.2, 1.6 ) );
            bodySim.addBoundaryAssignment("boundary3");
        }
        
        //
        //        float springLengthStiffness = 0.275; // file 0: 0.136
        //        float springDirStiffness = 0.743;
        //
        //        // change spring properties
        //        const QVector< BodySegment* >& creatureSegments = bodySim.bodySegments("creature");
        //        int segmentCount = creatureSegments.size();
        //        for(int segI=0; segI<segmentCount; ++segI)
        //        {
        //            const QVector< DirSpring3D* >& segmentSprings = creatureSegments[segI]->springs();
        //            int springCount = segmentSprings.size();
        //
        //            for(int sprI=0; sprI<springCount; ++sprI)
        //            {
        //                DirSpring3D* spring = segmentSprings[sprI];
        //                spring->setStiffness(springLengthStiffness);
        //                spring->setDirStiffness(springDirStiffness);
        //            }
        //        }
        
        // assign boundaries
        bodySim.addBoundaryAssignment("boundary0");
        //        bodySim.addBoundaryAssignment("trackBoundary0");
        //        bodySim.addBoundaryAssignment("trackBoundary1");
        //        bodySim.addBoundaryAssignment("trackBoundary2");
        
    }
    catch(serialize::SerializeException& e)
    {
        std::cout << e << "\n";
        return 1;
    }
    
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