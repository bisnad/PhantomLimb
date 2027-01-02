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
    //comManager.createSender("BodySender", "169.254.196.11", 57120, com::UDP, com::OSC );
    comManager.createSender("BodySender", "127.0.0.1", 57120, com::UDP, com::OSC );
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
        bodySim.boundary( base::String("trackBoundary%1").arg(bI) )->setOuterBoundary(true);
        bodySim.boundary( base::String("trackBoundary%1").arg(bI) )->setCollisionActive(true);
        bodySim.boundary( base::String("trackBoundary%1").arg(bI) )->setRepulsionActive(false);
        bodySim.boundary( base::String("trackBoundary%1").arg(bI) )->setRepulsionDistance(0.02);
        bodySim.boundary( base::String("trackBoundary%1").arg(bI) )->setRepulsionAmount(0.1);
    }
    
    try
    {
        // Simulation Setup
        
        SerializeTools::get().restoreSimulation("../../../NeuronVisual5_Data/SimSettings2/softSim2.json" );
        //        springSim.setGravity( vis2::Vector3f( 0.0, 0.0003, 0.0 ) );
        //        springSim.setDamping(0.009);
        //springSim.setPropulsionScale(0.5);
        //        springSim.setViscosityScale(0.0368);
        //bodySim.setSpringSimStepCount(5);
        //        bodySim.setSpringSimStepSize(0.09);
        
        // add boundary
        bodySim.addBoundary( Boundary("boundary0", vis2::Arrayf( 0.0, 0.0, 2.0, 0.0, 2.0, 1.6, 0.0, 1.6 ), true, 0.04, 0.2 )  );
        bodySim.boundary("boundary0")->setActive(false);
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
        bodySim.boundary("boundary1")->setRepulsionActive(true);
        bodySim.boundary("boundary1")->setWrapActive(true);
        bodySim.boundary("boundary1")->setRepulsionDistance(0.2);
        bodySim.boundary("boundary1")->setRepulsionAmount(0.2);
        bodySim.boundary("boundary1")->setDepth( vis2::Vector2f( 0.0, 1.0 ) );
        
        // add boundary
        bodySim.addBoundary( Boundary("boundary2", vis2::Arrayf( 1.0, 0.0, 2.0, 0.0, 2.0, 1.6, 1.0, 1.6 ), true, 0.04, 0.2 )  );
        bodySim.boundary("boundary2")->setActive(true);
        bodySim.boundary("boundary2")->setCollisionActive(false);
        bodySim.boundary("boundary2")->setRepulsionActive(false);
        bodySim.boundary("boundary2")->setWrapActive(true);
        bodySim.boundary("boundary2")->setRepulsionDistance(0.0);
        bodySim.boundary("boundary2")->setRepulsionAmount(0.0001);
        bodySim.boundary("boundary2")->setDepth( vis2::Vector2f( 0.0, 1.0 ) );
        
        // add boundary
        bodySim.addBoundary( Boundary("boundary3", vis2::Arrayf( 1.15, 0.1, 1.25, 0.1, 1.25, 0.3, 1.15, 0.3 ), true, 0.04, 0.2 )  );
        //bodySim.addBoundary( Boundary("boundary3", vis2::Arrayf( 1.35, 0.05, 1.55, 0.05, 1.55, 0.35, 1.35, 0.35 ), true, 0.04, 0.2 )  );
        bodySim.boundary("boundary3")->setActive(true);
        bodySim.boundary("boundary3")->setCollisionActive(true);
        bodySim.boundary("boundary3")->setRepulsionActive(false);
        bodySim.boundary("boundary3")->setWrapActive(false);
        bodySim.boundary("boundary3")->setRepulsionDistance(0.01);
        bodySim.boundary("boundary3")->setRepulsionAmount(0.001);
        bodySim.boundary("boundary3")->setDepth( vis2::Vector2f( 0.0, 1.0 ) );
        
        bodySim.addBoundary( Boundary("boundary4", vis2::Arrayf( 1.35, 0.1, 1.45, 0.1, 1.45, 0.3, 1.35, 0.3 ), true, 0.04, 0.2 )  );
        //bodySim.addBoundary( Boundary("boundary3", vis2::Arrayf( 1.35, 0.05, 1.55, 0.05, 1.55, 0.35, 1.35, 0.35 ), true, 0.04, 0.2 )  );
        bodySim.boundary("boundary4")->setActive(true);
        bodySim.boundary("boundary4")->setCollisionActive(true);
        bodySim.boundary("boundary4")->setRepulsionActive(false);
        bodySim.boundary("boundary4")->setWrapActive(false);
        bodySim.boundary("boundary4")->setRepulsionDistance(0.01);
        bodySim.boundary("boundary4")->setRepulsionAmount(0.001);
        bodySim.boundary("boundary4")->setDepth( vis2::Vector2f( 0.0, 1.0 ) );
        
        bodySim.addBoundary( Boundary("boundary5", vis2::Arrayf( 1.55, 0.1, 1.65, 0.1, 1.65, 0.3, 1.55, 0.3 ), true, 0.04, 0.2 )  );
        //bodySim.addBoundary( Boundary("boundary3", vis2::Arrayf( 1.35, 0.05, 1.55, 0.05, 1.55, 0.35, 1.35, 0.35 ), true, 0.04, 0.2 )  );
        bodySim.boundary("boundary5")->setActive(true);
        bodySim.boundary("boundary5")->setCollisionActive(true);
        bodySim.boundary("boundary5")->setRepulsionActive(false);
        bodySim.boundary("boundary5")->setWrapActive(false);
        bodySim.boundary("boundary5")->setRepulsionDistance(0.01);
        bodySim.boundary("boundary5")->setRepulsionAmount(0.001);
        bodySim.boundary("boundary5")->setDepth( vis2::Vector2f( 0.0, 1.0 ) );
        
        // add boundary
        bodySim.addBoundary( Boundary("boundary6", vis2::Arrayf( 1.75, 0.1, 1.85, 0.1, 1.85, 0.3, 1.75, 0.3 ), true, 0.04, 0.2 )  );
        //bodySim.addBoundary( Boundary("boundary5", vis2::Arrayf( 1.35, 0.75, 1.55, 0.75, 1.55, 1.05, 1.35, 1.05 ), true, 0.04, 0.2 )  );
        bodySim.boundary("boundary6")->setActive(true);
        bodySim.boundary("boundary6")->setCollisionActive(true);
        bodySim.boundary("boundary6")->setRepulsionActive(false);
        bodySim.boundary("boundary6")->setWrapActive(false);
        bodySim.boundary("boundary6")->setRepulsionDistance(0.01);
        bodySim.boundary("boundary6")->setRepulsionAmount(0.001);
        bodySim.boundary("boundary6")->setDepth( vis2::Vector2f( 0.0, 1.0 ) );
        
        // add boundary
        bodySim.addBoundary( Boundary("boundary7", vis2::Arrayf( 1.15, 0.4, 1.25, 0.4, 1.25, 0.6, 1.15, 0.6 ), true, 0.04, 0.2 )  );
        //bodySim.addBoundary( Boundary("boundary3", vis2::Arrayf( 1.35, 0.05, 1.55, 0.05, 1.55, 0.35, 1.35, 0.35 ), true, 0.04, 0.2 )  );
        bodySim.boundary("boundary7")->setActive(true);
        bodySim.boundary("boundary7")->setCollisionActive(true);
        bodySim.boundary("boundary7")->setRepulsionActive(false);
        bodySim.boundary("boundary7")->setWrapActive(false);
        bodySim.boundary("boundary7")->setRepulsionDistance(0.01);
        bodySim.boundary("boundary7")->setRepulsionAmount(0.001);
        bodySim.boundary("boundary7")->setDepth( vis2::Vector2f( 0.0, 1.0 ) );
        
        bodySim.addBoundary( Boundary("boundary8", vis2::Arrayf( 1.35, 0.4, 1.45, 0.4, 1.45, 0.6, 1.35, 0.6 ), true, 0.04, 0.2 )  );
        //bodySim.addBoundary( Boundary("boundary3", vis2::Arrayf( 1.35, 0.05, 1.55, 0.05, 1.55, 0.35, 1.35, 0.35 ), true, 0.04, 0.2 )  );
        bodySim.boundary("boundary8")->setActive(true);
        bodySim.boundary("boundary8")->setCollisionActive(true);
        bodySim.boundary("boundary8")->setRepulsionActive(false);
        bodySim.boundary("boundary8")->setWrapActive(false);
        bodySim.boundary("boundary8")->setRepulsionDistance(0.01);
        bodySim.boundary("boundary8")->setRepulsionAmount(0.001);
        bodySim.boundary("boundary8")->setDepth( vis2::Vector2f( 0.0, 1.0 ) );
        
        bodySim.addBoundary( Boundary("boundary9", vis2::Arrayf( 1.55, 0.4, 1.65, 0.4, 1.65, 0.6, 1.55, 0.6 ), true, 0.04, 0.2 )  );
        //bodySim.addBoundary( Boundary("boundary3", vis2::Arrayf( 1.35, 0.05, 1.55, 0.05, 1.55, 0.35, 1.35, 0.35 ), true, 0.04, 0.2 )  );
        bodySim.boundary("boundary9")->setActive(true);
        bodySim.boundary("boundary9")->setCollisionActive(true);
        bodySim.boundary("boundary9")->setRepulsionActive(false);
        bodySim.boundary("boundary9")->setWrapActive(false);
        bodySim.boundary("boundary9")->setRepulsionDistance(0.01);
        bodySim.boundary("boundary9")->setRepulsionAmount(0.001);
        bodySim.boundary("boundary9")->setDepth( vis2::Vector2f( 0.0, 1.0 ) );
        
        // add boundary
        bodySim.addBoundary( Boundary("boundary10", vis2::Arrayf( 1.75, 0.4, 1.85, 0.4, 1.85, 0.6, 1.75, 0.6 ), true, 0.04, 0.2 )  );
        //bodySim.addBoundary( Boundary("boundary5", vis2::Arrayf( 1.35, 0.75, 1.55, 0.75, 1.55, 1.05, 1.35, 1.05 ), true, 0.04, 0.2 )  );
        bodySim.boundary("boundary10")->setActive(true);
        bodySim.boundary("boundary10")->setCollisionActive(true);
        bodySim.boundary("boundary10")->setRepulsionActive(false);
        bodySim.boundary("boundary10")->setWrapActive(false);
        bodySim.boundary("boundary10")->setRepulsionDistance(0.01);
        bodySim.boundary("boundary10")->setRepulsionAmount(0.001);
        bodySim.boundary("boundary10")->setDepth( vis2::Vector2f( 0.0, 1.0 ) );
        
        
        /*
         Letter Creature Candidates: NewEvoCreatures2 / Evo_Star_Creature_Movement_Soft_v1_24.12.2014_selected
         4: Generation0_Phenotype15_Handpicked.json ( jumpy outside boundary)
         5: Generation0_Phenotype19_Handpicked.json
         10: Generation0_Phenotype54_Handpicked.json
         15: Generation0_Phenotype8_Handpicked.json
         16: Generation0_Phenotype93_Handpicked.json ( jumpy outside boundary)
         17: Generation0_Phenotype96_Handpicked.json ( jumpy outside boundary)
         18: Generation0_Phenotype9_Handpicked.json ( extremely jumpy outside boundary)
         24: Generation1_Phenotype50_Handpicked.json ( leaves quickly outside boundary )
         */
        
        base::String creatureFileName = "../../../NeuronVisual5_Data/NewEvoCreatures2/Evo_Star_Creature_Movement_Soft_v1_24.12.2014_selected/Generation0_Phenotype15_Handpicked.json";
        
        SerializeTools::get().restoreCreature(creatureFileName, "creature0", vis2::Vector3f( 0.55, 0.55, 0.0), vis2::Vector3f( 1.0, 0.0, 0.0).normalised(), 1.0 );
        SerializeTools::get().restoreCreature(creatureFileName, "creature1", vis2::Vector3f( 0.55, 0.55, 0.0), vis2::Vector3f( 1.0, 0.0, 0.0).normalised(), 1.0 );
        SerializeTools::get().restoreCreature(creatureFileName, "creature2", vis2::Vector3f( 0.55, 0.55, 0.0), vis2::Vector3f( 1.0, 0.0, 0.0).normalised(), 1.0 );
        SerializeTools::get().restoreCreature(creatureFileName, "creature3", vis2::Vector3f( 0.55, 0.55, 0.0), vis2::Vector3f( 1.0, 0.0, 0.0).normalised(), 1.0 );
        SerializeTools::get().restoreCreature(creatureFileName, "creature4", vis2::Vector3f( 0.55, 0.55, 0.0), vis2::Vector3f( 1.0, 0.0, 0.0).normalised(), 1.0 );
        SerializeTools::get().restoreCreature(creatureFileName, "creature5", vis2::Vector3f( 0.55, 0.55, 0.0), vis2::Vector3f( 1.0, 0.0, 0.0).normalised(), 1.0 );
        SerializeTools::get().restoreCreature(creatureFileName, "creature6", vis2::Vector3f( 0.55, 0.55, 0.0), vis2::Vector3f( 1.0, 0.0, 0.0).normalised(), 1.0 );
        SerializeTools::get().restoreCreature(creatureFileName, "creature7", vis2::Vector3f( 0.55, 0.55, 0.0), vis2::Vector3f( 1.0, 0.0, 0.0).normalised(), 1.0 );
        
        const QVector< BodySegment* >& creature0Segments = bodySim.bodySegments("creature0");
        const QVector< BodySegment* >& creature1Segments = bodySim.bodySegments("creature1");
        const QVector< BodySegment* >& creature2Segments = bodySim.bodySegments("creature2");
        const QVector< BodySegment* >& creature3Segments = bodySim.bodySegments("creature3");
        const QVector< BodySegment* >& creature4Segments = bodySim.bodySegments("creature4");
        const QVector< BodySegment* >& creature5Segments = bodySim.bodySegments("creature5");
        const QVector< BodySegment* >& creature6Segments = bodySim.bodySegments("creature6");
        const QVector< BodySegment* >& creature7Segments = bodySim.bodySegments("creature7");
        
        for(int sI=0; sI<creature0Segments.size(); ++sI) bodySim.addBoundaryAssignment( creature0Segments[sI]->name() , "boundary3");
        for(int sI=0; sI<creature1Segments.size(); ++sI) bodySim.addBoundaryAssignment( creature1Segments[sI]->name() , "boundary4");
        for(int sI=0; sI<creature2Segments.size(); ++sI) bodySim.addBoundaryAssignment( creature2Segments[sI]->name() , "boundary5");
        for(int sI=0; sI<creature3Segments.size(); ++sI) bodySim.addBoundaryAssignment( creature3Segments[sI]->name() , "boundary6");
        
        for(int sI=0; sI<creature4Segments.size(); ++sI) bodySim.addBoundaryAssignment( creature4Segments[sI]->name() , "boundary7");
        for(int sI=0; sI<creature5Segments.size(); ++sI) bodySim.addBoundaryAssignment( creature5Segments[sI]->name() , "boundary8");
        for(int sI=0; sI<creature6Segments.size(); ++sI) bodySim.addBoundaryAssignment( creature6Segments[sI]->name() , "boundary9");
        for(int sI=0; sI<creature7Segments.size(); ++sI) bodySim.addBoundaryAssignment( creature7Segments[sI]->name() , "boundary10");
        
        
        //
        //        // Creature Setup
        //        int creatureCount = 20;
        //        vis2::Array< base::String > creatureFileNames(5);
        //        int creatureFileNameIndex = 7; // 3 ( not parallel ) // 7 (mostly parallel) // 9 (parallel) // 10 ( not parallel ) // 13 ( parallel with occasional stationary )
        //        creatureFileNames[0] = "Generation3_Phenotype21_Handpicked.json"; // (directional)
        //        creatureFileNames[1] = "Generation4_Phenotype24_Handpicked.json"; // (circular)
        //        creatureFileNames[2] = "Generation5_Phenotype11_Handpicked.json"; // (quite directional)
        //        creatureFileNames[3] = "Generation5_Phenotype13_Handpicked.json"; // (very directional)
        //        creatureFileNames[4] = "Generation5_Phenotype7_Handpicked.json";
        //
        //
        //        for(int cI=0; cI<creatureCount; ++cI)
        //        {
        //            SerializeTools::get().restoreCreature(base::String("../../../NeuronVisual5_Data/NewEvoCreatures2/Manual_Evo_Fork_Creature_Soft_01.01.2015_selected/%1").arg(creatureFileNames[cI % creatureFileNames.size() ]), base::String("creature%1").arg(cI), vis2::Vector3f( math.random( -0.2, 1.2 ), math.random(-0.2, 1.8), 0.0 ), vis2::Vector3f( math.random(-1.0, 1.0), math.random(-1.0, 1.0), 0.0).normalised(), math.random( 0.5, 4.0 ) );
        //        }
        //        //
        //        //        float springLengthStiffness = 0.275; // file 0: 0.136
        //        //        float springDirStiffness = 0.743;
        //        //
        //        //        // change spring properties
        //        //        const QVector< BodySegment* >& creatureSegments = bodySim.bodySegments("creature");
        //        //        int segmentCount = creatureSegments.size();
        //        //        for(int segI=0; segI<segmentCount; ++segI)
        //        //        {
        //        //            const QVector< DirSpring3D* >& segmentSprings = creatureSegments[segI]->springs();
        //        //            int springCount = segmentSprings.size();
        //        //
        //        //            for(int sprI=0; sprI<springCount; ++sprI)
        //        //            {
        //        //                DirSpring3D* spring = segmentSprings[sprI];
        //        //                spring->setStiffness(springLengthStiffness);
        //        //                spring->setDirStiffness(springDirStiffness);
        //        //            }
        //        //        }
        
        // assign boundaries
        //        bodySim.addBoundaryAssignment("boundary1");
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