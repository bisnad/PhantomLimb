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
    //comManager.createSender("BodySender", "169.254.196.30", 57120, com::UDP, com::OSC );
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
        bodySim.boundary( base::String("trackBoundary%1").arg(bI) )->setActive(false);
        bodySim.boundary( base::String("trackBoundary%1").arg(bI) )->setOuterBoundary(false);
        bodySim.boundary( base::String("trackBoundary%1").arg(bI) )->setRepulsionActive(false);
        bodySim.boundary( base::String("trackBoundary%1").arg(bI) )->setRepulsionDistance(0.02);
        bodySim.boundary( base::String("trackBoundary%1").arg(bI) )->setRepulsionAmount(0.1);
    }
    
    //////////////////////
    // simulation setup //
    //////////////////////
    
    try
    {
        //SerializeTools::get().restoreSimulation("../../../NeuronVisual5_Data/SimSettings2/hairSim.json" );
        SerializeTools::get().restoreSimulation("../../../NeuronVisual5_Data/SimSettings2/softSim2.json" );
        //springSim.setGravity( vis2::Vector3f( 0.0, 0.0, 0.0 ) );
        
        // add boundary
        bodySim.addBoundary( Boundary("boundary0", vis2::Arrayf( 0.0, 0.0, 2.0, 0.0, 2.0, 1.6, 0.0, 1.6 ), true, 0.04, 0.2 )  );
        
        // proper Smallstrings boundary version
        //        bodySim.boundary("boundary0")->setActive(false);
        //        bodySim.boundary("boundary0")->setCollisionActive(false);
        //        bodySim.boundary("boundary0")->setRepulsionActive(false);
        //        bodySim.boundary("boundary0")->setWrapActive(true);
        //        bodySim.boundary("boundary0")->setRepulsionDistance(0.0);
        //        bodySim.boundary("boundary0")->setRepulsionAmount(0.0001);
        //        bodySim.boundary("boundary0")->setDepth( vis2::Vector2f( 0.0, 1.0 ) );
        
        // Rain boundary version
        bodySim.boundary("boundary0")->setActive(true);
        bodySim.boundary("boundary0")->setCollisionActive(false);
        bodySim.boundary("boundary0")->setRepulsionActive(true);
        bodySim.boundary("boundary0")->setWrapActive(true);
        bodySim.boundary("boundary0")->setRepulsionDistance(0.0);
        bodySim.boundary("boundary0")->setRepulsionAmount(0.0001);
        bodySim.boundary("boundary0")->setDepth( vis2::Vector2f( 0.0, 1.0 ) );
        
        // add boundary
        //bodySim.addBoundary( Boundary("boundary1", vis2::Arrayf( -2.0, -2.0, 3.0, -2.0, 3.0, 3.6, -2.0, 3.6 ), true, 0.04, 0.2 )  );
        bodySim.addBoundary( Boundary("boundary1", vis2::Arrayf( 0.0, 0.0, 1.0, 0.0, 1.0, 1.6, 0.0, 1.6 ), true, 0.04, 0.2 )  );
        bodySim.boundary("boundary1")->setActive(true);
        bodySim.boundary("boundary1")->setCollisionActive(false);
        bodySim.boundary("boundary1")->setRepulsionActive(false);
        bodySim.boundary("boundary1")->setWrapActive(false);
        bodySim.boundary("boundary1")->setRepulsionDistance(0.2);
        bodySim.boundary("boundary1")->setRepulsionAmount(0.2);
        bodySim.boundary("boundary1")->setDepth( vis2::Vector2f( 0.0, 1.0 ) );
        
        // TODO:
        // add boundary assignment for all creatures for boundary 0
        
        // add boundary
        bodySim.addBoundary( Boundary("boundary2", vis2::Arrayf( 1.0, 0.0, 2.0, 0.0, 2.0, 1.6, 1.0, 1.6 ), true, 0.04, 0.2 )  );
        bodySim.boundary("boundary2")->setActive(false);
        bodySim.boundary("boundary2")->setRepulsionActive(true);
        bodySim.boundary("boundary2")->setRepulsionDistance(0.0);
        bodySim.boundary("boundary2")->setRepulsionAmount(0.0001);
        bodySim.boundary("boundary2")->setDepth( vis2::Vector2f( 0.0, 1.0 ) );
        
        // add creatures
        base::String creatureFileDirectory = "../../../NeuronVisual5_Data/NewEvoCreatures2/Manual_Evo_Pole_Creature_Soft_01.01.2015_2_selected";
        vis2::Array< base::String > creatureFileNames(8);
        
        creatureFileNames[0] = "evo_pole_soft_base.json";
        creatureFileNames[1] = "Generation10_Phenotype22_Handpicked.json";
        creatureFileNames[2] = "Generation11_Phenotype9_Handpicked.json";
        creatureFileNames[3] = "Generation12_Phenotype23_Handpicked.json";
        creatureFileNames[4] = "Generation13_Phenotype24_Handpicked.json";
        creatureFileNames[5] = "Generation14_Phenotype16_Handpicked.json";
        creatureFileNames[6] = "Generation17_Phenotype16_Handpicked.json";
        creatureFileNames[7] = "Generation9_Phenotype26_Handpicked.json";
        
        int creatureIndex = 0;
        int creatureCount = 16;
        float startXPos = 0.4; // 0.4
        float endXPos = 0.6; // 0.6
        float yPos = 1.00; // 0.975
        float creatureXPos;
        
        // new: restore yPos from file
        try
        {
            base::String stringYPosFileName = "SmallStringYPos.json";
            
            SerializeData stringYPosData = SerializeTools::get().restore(stringYPosFileName);
            yPos = stringYPosData.data("StringYPosData");
            
            std::cout << "yPos " << yPos << "\n";
        }
        catch (serialize::SerializeException& e)
        {
            throw;
            return 1;
        }
        // new done
        
        for(int cI=0; cI<creatureCount; ++cI)
        {
            creatureXPos = startXPos + ( endXPos - startXPos ) * 1.0 / static_cast<float>( creatureCount - 1 ) * static_cast<float>( cI );
            
            //SerializeTools::get().restoreCreature( base::String("%1/%2").arg(creatureFileDirectory).arg(creatureFileNames[creatureIndex]) , base::String("creature%1").arg(cI), vis2::Vector3f(creatureXPos, yPos, 0.0), vis2::Vector3f(0.0, 1.0, 0.0), 0.0001 );
            //SerializeTools::get().restoreCreature( base::String("%1/%2").arg(creatureFileDirectory).arg(creatureFileNames[creatureIndex]) , base::String("creature%1").arg(cI), vis2::Vector3f(creatureXPos, yPos, 0.0), vis2::Vector3f(1.0, 0.0, 0.0), 1.0 );
            SerializeTools::get().restoreCreature( base::String("%1/%2").arg(creatureFileDirectory).arg(creatureFileNames[creatureIndex]) , base::String("creature%1").arg(cI), vis2::Vector3f(creatureXPos, yPos, 0.0), vis2::Vector3f(1.0, 0.0, 0.0), 0.0001 );
            
            SimulationSettingsManager::get().storeCreatureData( base::String("creature%1").arg(cI) );
            
            
            // debug
            ComManager::get().registerSegment( "BodySender", base::String("creature%1_segment1").arg(cI) );
            // debug done
        }
        
        // deactivate motors
        const QVector< MotorNeuron* >& motors = bodySim.motorNeurons();
        int motorCount = motors.size();
        
        for(int mI=0; mI<motorCount; ++mI)
        {
            motors[mI]->setEffectScale(0.0);
        }
        
        // change creature spring properties
        float springRestLength = 0.0001;
        vis2::Vector3f springResDir = (1.0, 0.0, 0.0);
        const QVector< BodySegment* >& creatureSegments = bodySim.bodySegments("creature");
        int segmentCount = creatureSegments.size();
        for(int segI=0; segI<segmentCount; ++segI)
        {
            const QVector< DirSpring3D* >& segmentSprings = creatureSegments[segI]->springs();
            int springCount = segmentSprings.size();
            
            for(int sprI=0; sprI<springCount; ++sprI)
            {
                DirSpring3D* spring = segmentSprings[sprI];
                spring->setRestLength(springRestLength);
                //spring->setRestDir(springResDir);
            }
        }
        
        // fix ends
        for(int cI=0; cI<creatureCount; ++cI)
        {
            const QVector<DirSpring3D*>& creature_seg0_springs = BodySimulation::get().bodySegment( base::String("creature%1_segment0").arg(cI) )->springs();
            creature_seg0_springs[0]->massPoint1()->setMass(0.0);
            
            const QVector<DirSpring3D*>& creature_seg2_springs = BodySimulation::get().bodySegment( base::String("creature%1_segment2").arg(cI) )->springs();
            creature_seg2_springs.last()->massPoint2()->setMass(0.0);
            creature_seg2_springs.last()->massPoint2()->setPosition( creature_seg2_springs.last()->massPoint2()->position() + vis2::Vector3f(0.0, 0.07, 0.0) );
        }
        
        
        // assign to boundaries
        for(int cI=0; cI<creatureCount; ++cI)
        {
            BodySimulation::get().addBoundaryAssignment( base::String("creature%1_segment1").arg(cI), "boundary1");
            BodySimulation::get().addBoundaryAssignment( base::String("creature%1_segment1").arg(cI), "trackBoundary0");
            //BodySimulation::get().addBoundaryAssignment( base::String("creature%1_segment2").arg(cI), "trackBoundary1");
            //BodySimulation::get().addBoundaryAssignment( base::String("creature%1_segment1").arg(cI), "trackBoundary300");
        }
        
        // store creature settings
        for(int cI=0; cI<creatureFileNames.size(); ++cI)
        {
            SimulationSettingsManager::get().storeCreatureSettings( base::String("settings%1").arg(cI), SerializeTools::get().restore( base::String("%1/%2").arg(creatureFileDirectory).arg(creatureFileNames[cI]) ) );
        }
        
        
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