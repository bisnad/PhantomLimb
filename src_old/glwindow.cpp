/** \file glwindow.cpp
 */

#include "glwindow.h"
#include "glpanel.h"
#include "body_simulation.h"
#include "extend_body_segment_event.h"
#include "fracture_body_segment_event.h"
#include "body_node.h"
#include "body_segment.h"
#include "evolution.h"
#include "trace_growth.h"
#include "change_point_attraction_event.h"
#include "save_simulation_event.h"
#include <float.h>
#include <Carbon/Carbon.h>

GLWindow::GLWindow(QWidget *pParent, const char* pName)
: QWidget( pParent )
, mMousePressed( false )
{
    //std::cout << "GLWindow::GLWindow(QWidget *pParent, const char* pName) begin\n";
    
	QGLFormat f;
	f.setAlpha(TRUE);
	QGLFormat::setDefaultFormat(f);
	
	this->setWindowTitle("Springs");
	
	mGLPanel = new GLPanel(this, "glpanel");
	
    // create Layout Managers
    QHBoxLayout* topLayout = new QHBoxLayout(this);
	topLayout->setMargin(0);
    
    // add widgets to layouts
	topLayout->addWidget(mGLPanel, 1);
	
	mIsFullScreen = false;
    
    //std::cout << "GLWindow::GLWindow(QWidget *pParent, const char* pName) end\n";
}

GLWindow::~GLWindow()
{
	delete mGLPanel;
}

GLPanel* 
GLWindow::panel()
{
	return mGLPanel;
}

void
GLWindow :: keyPressEvent( QKeyEvent *e )
{	
	std::cout << "key " << e->key() << "\n"; 
	
	if( e->key() == 32 )
    {
        std::cout << "beep\n";
        
        EvolutionManager::get().skipPhenotype();
        
        //NeuralSimulation::get().removeIsolatedNeurons();
    }
	
    if(e->key() == 70) toggleFullScreen(); // f
    
    if(e->key() == 83) // s
    {
        EvolutionManager::get().savePhenotype();
        
        //BodySimulation::get().event().addEvent( new SaveSimulationEvent("simsave.json") );
    }
    
    if(e->key() == 71 ) // g
    {
        SkeletonTraceGrowthControl* traceControl = new SkeletonTraceGrowthControl( 0, "LeftHand", "creature1_segment1", 0.05, 0.3, 1.0, 1000.0, 1000.0, 40 );
        traceControl->setActive(true);
        TraceGrowthControlManager::get().addTraceControl(traceControl);
    }
}

void 
GLWindow::mouseMoveEvent ( QMouseEvent* e )
{
    if( mMousePressed == true )
    {
//        vis2::Vector3f mousePos( 1.0 - static_cast<float>( e->pos().x() ) / static_cast<float>( size().width() ), 1.0 - static_cast<float>( e->pos().y() ) / static_cast<float>( size().height() ), 0.0 );
//        
//        std::cout << "mousePos " << mousePos << "\n";
//        
//        float aspect = static_cast<float>( size().height() ) / static_cast<float>( size().width() );
//        mousePos.y /= aspect;
//        mousePos.y /= 2.0;
//        mousePos.x /= 1.15;
//        mousePos.x += 0.34;
  
        
        
//        vis2::Vector3f mousePos( static_cast<float>( e->pos().x() ) / static_cast<float>( size().width() ), static_cast<float>( e->pos().y() ) / static_cast<float>( size().height() ), 0.0 );
//        
//        std::cout << "mousePos " << mousePos << "\n";
//        
//        mousePos.y = 0.316 + mousePos.y * ( - (0.485 + 0.316) );
//        
//        std::cout << "mousePos2 " << mousePos << "\n";
        
        
        
        /*
        try
        {
            TraceGrowthControl* growthControl = TraceGrowthControlManager::get().growthControl("creature0_segment1");
            
            if( growthControl->growing() == false )
            {
                growthControl->setGrowthWidth( vis2::Math::get().random( 0.1, 2.0 ) );
                growthControl->setGrowthTargetPosition( mousePos );
            }
        }
        catch( base::Exception& e)
        {
            std::cout << e << "\n";
        }
        */
    }
//    //std::cout << "mouseMoveEvent\n";
//    
//    vis2::Vector3f mousePos( static_cast<float>( e->pos().x() ) / static_cast<float>( size().width() ), static_cast<float>( e->pos().y() ) / static_cast<float>( size().height() ), 0.0 );
//
//    mousePos.x = 1.0 - mousePos.x;
//
//    mousePos.y = 1.0 - mousePos.y;
//    mousePos.y *= 9.0 / 32.0;
//
//    std::cout << "mousePos " << mousePos << "\n";
//
//    QVector< BodySegment* >& bodySegments = BodySimulation::get().bodySegments();
//
//    int bodySegmentCount = bodySegments.size();
//    int closestBodySegmentIndex = 0;
//    float closestBodySegmentDistance = FLT_MAX;
//    float distance;
//
//    for(int bsI=0; bsI<bodySegmentCount; ++bsI)
//    {
//        const QVector< AngledSpring3D* >& springs = bodySegments[bsI]->springs();
//
//        //std::cout << "bsI " << bsI << " p1 " << springs[0]->massPoint1()->position() << "\n";
//
//        distance = (springs[0]->massPoint1()->position() - mousePos).lengthSquared();
//
//        if( distance < closestBodySegmentDistance )
//        {
//            distance = closestBodySegmentDistance;
//            closestBodySegmentIndex = bsI;
//        }
//    }
//
//    const QVector< AngledSpring3D* >& springs = bodySegments[closestBodySegmentIndex]->springs();
//    vis2::Vector3f massPos = springs[0]->massPoint1()->position();
//
//    //std::cout << "mousePos " << mousePos.y << " massPos " << massPos.y << "\n";
//    std::cout << "mousePos " << mousePos.x << " massPos " << massPos.x << "\n";
//
//    springs[0]->massPoint1()->setMass(0.0);
//    springs[0]->massPoint1()->setPosition( vis2::Vector3f( mousePos.x, mousePos.y, massPos.z ) );
}

void
GLWindow::mousePressEvent ( QMouseEvent* e )
{
    mMousePressed = true;
    
//        try
//        {
//            //BodySimulation::get().event().addEvent( new ChangePointAttractionEvent("point", vis2::Vector3f( mousePos.x, mousePos.y, 0.0 ), 0.01) );
//            TraceGrowthControlManager::get().growthControl("creature0_segment1").setGrowthTargetDirection( vis2::Vector3f( 0.01, 0.0, 0.0 ) );
//        }
//        catch( base::Exception& e)
//        {
//            std::cout << e << "\n";
//        }
    
   // std::cout << "mousePressEvent\n";
    
    //std::cout << "mousePos1 " << e->pos().x() << " " << e->pos().y() << "\n";
    
//    vis2::Vector3f mousePos( static_cast<float>( e->pos().x() ) / static_cast<float>( size().width() ), static_cast<float>( e->pos().y() ) / static_cast<float>( size().height() ), 0.0 );
//    
//    mousePos.x = 1.0 - mousePos.x;    
//    mousePos.y = 1.0 - mousePos.y;
//    //mousePos.y *= static_cast<float>( size().height() ) / static_cast<float>( size().width() );
//    
//    //std::cout << "mousePos2 " << mousePos << "\n";
//    
//    try
//    {
//        //BodySimulation::get().event().addEvent( new ChangePointAttractionEvent("point", vis2::Vector3f( mousePos.x, mousePos.y, 0.0 ), 0.01) );
//        TraceGrowthControlManager::get().growthControl("creature0_segment1").setGrowthTargetPosition( vis2::Vector3f( mousePos.x, mousePos.y, 0.0 ) );
//    }
//    catch( base::Exception& e)
//    {
//        std::cout << e << "\n";
//   }
    
    
//
//    QVector< BodySegment* >& bodySegments = BodySimulation::get().bodySegments();
//    
//    int bodySegmentCount = bodySegments.size();
//    int closestBodySegmentIndex = 0;
//    float closestBodySegmentDistance = FLT_MAX;
//    float distance;
//    
//    for(int bsI=0; bsI<bodySegmentCount; ++bsI)
//    {
//        const QVector< AngledSpring3D* >& springs = bodySegments[bsI]->springs();
//        
//        //std::cout << "bsI " << bsI << " p1 " << springs[0]->massPoint1()->position() << "\n";
//        
//        distance = (springs[0]->massPoint1()->position() - mousePos).lengthSquared();
//        
//        if( distance < closestBodySegmentDistance )
//        {
//            distance = closestBodySegmentDistance;
//            closestBodySegmentIndex = bsI;
//        }
//    }
//    
//    const QVector< AngledSpring3D* >& springs = bodySegments[closestBodySegmentIndex]->springs();
//    vis2::Vector3f massPos = springs[0]->massPoint1()->position();
//    
//    //std::cout << "mousePos " << mousePos.y << " massPos " << massPos.y << "\n";
    
//    vis2::Vector3f mousePos( 1.0 - static_cast<float>( e->pos().x() ) / static_cast<float>( size().width() ), 1.0 - static_cast<float>( e->pos().y() ) / static_cast<float>( size().height() ), 0.0 );
    
//    vis2::Vector3f mousePos( static_cast<float>( e->pos().x() ) / static_cast<float>( size().width() ), static_cast<float>( e->pos().y() ) / static_cast<float>( size().height() ), 0.0 );
//    
//    std::cout << "mousePos " << mousePos << "\n";
//    
//    const vis2::Matrix44f& viewMatrix = *( GLWindow::get().panel()->viewMatrix() );
//    
//    vis2::Vector4f tmpMousePos( mousePos.x, mousePos.y, 0.0, 1.0 );
//    vis2::Vector4f tmpSimPos = viewMatrix * tmpMousePos;
//    
//    std::cout << "tmpSimPos " << tmpSimPos << "\n";
//    
//    mousePos.y = 0.316 + mousePos.y * ( - (0.485 + 0.316) );
//    
//    std::cout << "mousePos2 " << mousePos << "\n";
    
//    float aspect = static_cast<float>( size().height() ) / static_cast<float>( size().width() );
//    mousePos.y /= aspect;
//    mousePos.y /= 2.0;
//    mousePos.x /= 1.15;
//    mousePos.x += 0.34;
    
//    BodySegment* segment = BodySimulation::get().bodySegment("creature0_segment1");
//    if( segment == NULL ) return;
//    if( segment->springs().size() == 0 ) return;
//    
//    Spring3D* lastSpring = segment->spring( segment->springs().size() - 1 );
//
//    lastSpring->massPoint2()->setMass(0.0);
//    lastSpring->massPoint2()->setPosition( vis2::Vector3f( mousePos.x, mousePos.y, 0.0 ) );
    
    
    
    /*
        try
        {
            TraceGrowthControl* growthControl = TraceGrowthControlManager::get().growthControl("creature0_segment1");
            
            if( growthControl->growing() == false )
            {
                growthControl->setGrowthWidth( vis2::Math::get().random( 0.1, 2.0 ) );
                growthControl->setGrowthTargetPosition( mousePos );
            }
        }
        catch( base::Exception& e)
        {
            std::cout << e << "\n";
        }
    
    */
}

void 
GLWindow::mouseReleaseEvent ( QMouseEvent* e )
{
    mMousePressed = false;
    
    //std::cout << "mouseReleaseEvent\n";
}

void
GLWindow :: toggleFullScreen()
{
	mIsFullScreen = !mIsFullScreen;
	
	if(mIsFullScreen == true)
	{
		HideMenuBar();
		showFullScreen();
		setCursor(QCursor(Qt::BlankCursor));
	}
	else
	{
		ShowMenuBar();
		showNormal();
		setCursor(QCursor(Qt::ArrowCursor));
	}
}
