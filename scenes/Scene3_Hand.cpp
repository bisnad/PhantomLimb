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
#include "add_skeleton_attachment_event.h"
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
    
    ContourTrackListener* contourTrackListener = ComManager::get().contourTrackListener();
    contourTrackListener->configureTracker(0, 0, vis2::Vector3f(-1.605, -1.0, 1.0), vis2::Vector3f(1.6169, 1.0, 0.0), false );
    contourTrackListener->configureTracker(1, 5, vis2::Vector3f(-1.605, -1.0, 1.0), vis2::Vector3f(1.6169, 1.0, 0.0), false );
    
    int trackBoundaryCount = 10;
    for(int bI=0; bI<trackBoundaryCount; ++bI)
    {
        bodySim.addBoundary( Boundary( base::String("trackBoundary%1").arg(bI), vis2::Arrayf( 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 ), true, 0.01, 0.01 )  );
        bodySim.boundary( base::String("trackBoundary%1").arg(bI) )->setOuterBoundary(true);
        bodySim.boundary( base::String("trackBoundary%1").arg(bI) )->setRepulsionActive(false);
        bodySim.boundary( base::String("trackBoundary%1").arg(bI) )->setRepulsionDistance(0.02);
        bodySim.boundary( base::String("trackBoundary%1").arg(bI) )->setRepulsionAmount(0.1);
    }
    
    //////////////////////
    // simulation setup //
    //////////////////////
    
    try
    {
        //        SerializeTools::get().restoreSimulation("../../../NeuronVisual5_Data/SimSettings2/softSwimSim.json" );
        ////        bodySim.setSpringSimStepCount(100); // 100
        ////        bodySim.setSpringSimStepSize(0.05);
        ////        springSim.setGravity( vis2::Vector3f( 0.0, 0.0, 0.0 ) );
        ////        springSim.setPropulsionScale(0.0);
        ////        springSim.setViscosityScale(0.0);
        
        SerializeTools::get().restoreSimulation("../../../NeuronVisual5_Data/SimSettings2/softSim2.json" );
        //        springSim.setPropulsionScale(0.4669);
        //        springSim.setViscosityScale(0.0);
        //        bodySim.setSpringSimStepCount(60);
        //        bodySim.setSpringSimStepSize(0.06);
        
        springSim.setDamping(0.0444);
        springSim.setPropulsionScale(0.2573);
        springSim.setViscosityScale(0.0);
        bodySim.setSpringSimStepCount(60);
        bodySim.setSpringSimStepSize(0.06);
        
        
        // add boundary
        bodySim.addBoundary( Boundary("boundary0", vis2::Arrayf( 0.0, 0.0, 2.0, 0.0, 2.0, 1.6, 0.0, 1.6 ), true, 0.04, 0.2 )  );
        bodySim.boundary("boundary0")->setActive(true);
        bodySim.boundary("boundary0")->setCollisionActive(true);
        bodySim.boundary("boundary0")->setRepulsionActive(true);
        bodySim.boundary("boundary0")->setWrapActive(false);
        bodySim.boundary("boundary0")->setRepulsionDistance(0.5);
        bodySim.boundary("boundary0")->setRepulsionAmount(0.0002);
        bodySim.boundary("boundary0")->setDepth( vis2::Vector2f( 0.0, 1.0 ) );
        
        // add boundary
        bodySim.addBoundary( Boundary("boundary1", vis2::Arrayf( 0.0, 0.0, 1.0, 0.0, 1.0, 1.6, 0.0, 1.6 ), true, 0.04, 0.2 )  );
        bodySim.boundary("boundary1")->setActive(true);
        bodySim.boundary("boundary1")->setCollisionActive(true);
        bodySim.boundary("boundary1")->setRepulsionActive(true);
        bodySim.boundary("boundary1")->setWrapActive(false);
        bodySim.boundary("boundary1")->setRepulsionDistance(0.398);
        bodySim.boundary("boundary1")->setRepulsionAmount(0.001);
        bodySim.boundary("boundary1")->setDepth( vis2::Vector2f( 0.0, 1.0 ) );
        
        // add boundary
        bodySim.addBoundary( Boundary("boundary2", vis2::Arrayf( 1.0, 0.0, 2.0, 0.0, 2.0, 1.6, 1.0, 1.6 ), true, 0.04, 0.2 )  );
        bodySim.boundary("boundary2")->setActive(false);
        bodySim.boundary("boundary2")->setRepulsionActive(true);
        bodySim.boundary("boundary2")->setRepulsionDistance(0.0);
        bodySim.boundary("boundary2")->setRepulsionAmount(0.0001);
        bodySim.boundary("boundary2")->setDepth( vis2::Vector2f( 0.0, 1.0 ) );
        
        // hand2.json
        
        // add creature
        //SerializeTools::get().restoreCreature( "hand2.json", base::String("creature0"), vis2::Vector3f(0.55, 0.55, 0.0), vis2::Vector3f(0.0, 1.0, 0.0), 1.0 );
        
        base::String creatureFileName = "hand_base_soft.json";
        base::String creatureFilePath = "../../../NeuronVisual5_Data/NewEvoCreatures2/Manual_Evo_Hand_Creature_Soft_30.12.2014_selected";
        SerializeTools::get().restoreCreature( base::String("%1/%2").arg(creatureFilePath).arg(creatureFileName), base::String("creature0"), vis2::Vector3f(0.55, 0.55, 0.0), vis2::Vector3f(1.0, 0.0, 0.0), 1.0 );
        
        //        // change spring settings
        //        float springDirStiffness = 1.0;
        //        float springLengthStiffness = 1.0;
        //        float springDamping = 0.096;
        //        const QVector< BodySegment* >& bodySegments = bodySim.bodySegments("creature0");
        //        int segmentCount = bodySegments.size();
        //        for(int bsI=0; bsI<segmentCount; ++bsI)
        //        {
        //            const QVector< DirSpring3D* >& segmentSprings = bodySegments[bsI]->springs();
        //
        //            int springCount = segmentSprings.size();
        //
        //            for(int spI=0; spI<springCount; ++spI)
        //            {
        //                DirSpring3D* segmentSpring = segmentSprings[spI];
        //                segmentSpring->setDirStiffness(springDirStiffness);
        //                segmentSpring->setStiffness(springLengthStiffness);
        //                segmentSpring->setDamping(springDamping);
        //            }
        //        }
        
        SimulationSettingsManager::get().storeCreatureData( SimulationData("creature0") );
        
        base::String creatureFileDirectory = "../../../NeuronVisual5_Data/NewEvoCreatures2/Manual_Evo_Hand_Creature_Soft_30.12.2014_selected";
        vis2::Array< base::String > creatureFileNames(5);
        
        creatureFileNames[0] = "hand_base_soft.json";
        creatureFileNames[1] = "Generation4_Phenotype3_Handpicked.json";
        creatureFileNames[2] = "Generation4_Phenotype4_Handpicked.json";
        creatureFileNames[3] = "Generation5_Phenotype4_Handpicked.json";
        creatureFileNames[4] = "Generation5_Phenotype7_Handpicked.json";
        
        for(int cI=0; cI<creatureFileNames.size(); ++cI)
        {
            SimulationSettingsManager::get().storeCreatureSettings( base::String("settings%1").arg(cI), SerializeTools::get().restore( base::String("%1/%2").arg(creatureFileDirectory).arg(creatureFileNames[cI]) ) );
        }
        
        ComManager::get().registerSegment( "BodySender", "creature0_segment1" );
        ComManager::get().registerSegment( "BodySender", "creature0_segment2" );
        ComManager::get().registerSegment( "BodySender", "creature0_segment3" );
        ComManager::get().registerSegment( "BodySender", "creature0_segment4" );
        ComManager::get().registerSegment( "BodySender", "creature0_segment5" );
        ComManager::get().registerSegment( "BodySender", "creature0_segment6" );
        
        // assign to boundary
        BodySimulation::get().addBoundaryAssignment( "boundary0");
        BodySimulation::get().addBoundaryAssignment( "boundary1");
        //
        //        // add creature settings
        //        SimulationSettingsManager::get().storeCreatureData( SimulationData("creature0") );
        //
        //        vis2::Array< base::String > creatureFileNames(1);
        //        creatureFileNames[0] = "hand_base_soft.json";
        
        //        vis2::Array< base::String > creatureFileNames(25);
        //
        //        creatureFileNames[0] = "hand_base_soft.json";
        //        creatureFileNames[1] = "Generation1_Phenotype14_Handpicked.json";
        //        creatureFileNames[2] = "Generation1_Phenotype24_Handpicked.json";
        //        creatureFileNames[3] = "Generation2_Phenotype16_Handpicked.json";
        //        creatureFileNames[4] = "Generation2_Phenotype19_Handpicked.json";
        //        creatureFileNames[5] = "Generation2_Phenotype20.json";
        //        creatureFileNames[6] = "Generation3_Phenotype0_Handpicked.json";
        //        creatureFileNames[7] = "Generation3_Phenotype5_Handpicked.json";
        //        creatureFileNames[8] = "Generation3_Phenotype7_Handpicked.json";
        //        creatureFileNames[9] = "Generation3_Phenotype8_Handpicked.json";
        //        creatureFileNames[10] = "Generation3_Phenotype14_Handpicked.json";
        //        creatureFileNames[11] = "Generation3_Phenotype15_Handpicked.json";
        //        creatureFileNames[12] = "Generation3_Phenotype19_Handpicked.json";
        //        creatureFileNames[13] = "Generation3_Phenotype28_Handpicked.json";
        //        creatureFileNames[14] = "Generation4_Phenotype3_Handpicked.json";
        //        creatureFileNames[15] = "Generation4_Phenotype4_Handpicked.json";
        //        creatureFileNames[16] = "Generation4_Phenotype5_Handpicked.json";
        //        creatureFileNames[17] = "Generation4_Phenotype10_Handpicked.json";
        //        creatureFileNames[18] = "Generation4_Phenotype18_Handpicked.json";
        //        creatureFileNames[19] = "Generation4_Phenotype19_Handpicked.json";
        //        creatureFileNames[20] = "Generation5_Phenotype4_Handpicked.json";
        //        creatureFileNames[21] = "Generation5_Phenotype5_Handpicked.json";
        //        creatureFileNames[22] = "Generation5_Phenotype7_Handpicked.json";
        //        creatureFileNames[23] = "Generation5_Phenotype26_Handpicked.json";
        //        creatureFileNames[24] = "Generation5_Phenotype28_Handpicked.json";
        //
        //        for(int cI=0; cI<creatureFileNames.size(); ++cI)
        //        {
        //            SimulationSettingsManager::get().storeCreatureSettings( base::String("settings%1").arg(cI), SerializeTools::get().restore( base::String("%1/%2").arg(creatureFilePath).arg(creatureFileNames[cI]) ) );
        //        }
        
        
        
        //    SerializeTools::get().restoreSimulation("PoleDanceSim.json");
        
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
    
    //SerializeTools::get().saveSimulation("PoleDanceSim.json");
    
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