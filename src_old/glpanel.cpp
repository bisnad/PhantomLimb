/** glpanel.cpp
 */

#include "glpanel.h"
#include "field_simulation.h"
#include "spring_simulation.h"
#include "neural_simulation.h"
#include "body_simulation.h"
#include "field_visualization.h"
#include "iso_com_manager.h"
#include "evolution.h"
#include "serialize_tools.h"

#pragma mark GLPanel Implementation

GLPanel::GLPanel( QWidget* pParent )
: QGLWidget( pParent )
, mUpdateLock( false )
, mExtendCount( 100 )
, mFB( NULL )
, mSyphonImage( NULL )
, mSyphonServer( NULL )
{}

GLPanel::GLPanel( QWidget* pParent, const char* pName )
: QGLWidget( QGLFormat( QGL::AlphaChannel | QGL::DepthBuffer | QGL::DirectRendering | QGL::DoubleBuffer | QGL::Rgba | QGL::SampleBuffers ), pParent )
, mWindowSize( 2 * 800, 1280 ) // 2 * 1280, 800
, mViewScale( 1.0, 1.0, 1.0 )
, mViewTranslation( 0.0, 0.0, 0.0 )
, mViewMatrix( NULL )
, mBackgroundColor(1.0, 1.0, 1.0, 1.0)
, mToggleFullScreen( false )
, mUpdateLock( false )
, mExtendCount( 100 )
, mFieldRandIndex( 0, 0, 0 )
, mFieldRandVector( 1.0, 0.0, 0.0 )
, mHRLineWidthScale(1.0)
, mLRLineWidthScale(1.0)
, mRenderSkeletons(false)
, mRenderBoundaries(false)
, mRenderCollisionContours(false)
, mEventManager(-1)
, mRestore(false)
{
	vis2::FileTools& fileTools = vis2::FileTools().get();
	fileTools.registerFileParser( new vis2::ImageFileParser(), vis2::Array< base::String >( base::String("png"), base::String("jpg"), base::String("jpeg") ) );
	fileTools.registerFileParser( new vis2::MovieFileParser(), vis2::Array< base::String >( base::String("mp4"), base::String("MP4"), base::String("mov") ) );
	fileTools.registerFileParser( new vis2::MeshFileParser(), base::String("obj") );
	fileTools.registerFileParser( new vis2::TextureFileParser(), base::String("tex") );	
}

GLPanel::~GLPanel()
{}

void
GLPanel::restore( const base::String& pFileName )
{
    mRestoreFileName = pFileName;
    mRestore = true;
}

const vis2::Matrix44f*
GLPanel::viewMatrix() const
{
    if( mViewMatrix != NULL ) return mViewMatrix->matrix();
    return NULL;
}

void
GLPanel::setViewScale( const vis2::Vector3f& pViewScale )
{
    mViewScale = pViewScale;
}

void
GLPanel::setViewTranslation( const vis2::Vector3f& pViewTranslation )
{
    mViewTranslation = pViewTranslation;
}

void
GLPanel::setBGColor( const vis2::Vector4f& pBGColor )
{
    mBackgroundColor = pBGColor;
    (*mBGColor) = mBackgroundColor;
}

void
GLPanel::setHrSurfaceScale(float pScale )
{
    (*mHrSurfaceScale) = pScale;
}

void
GLPanel::setLrSurfaceScale(float pScale )
{
    (*mLrSurfaceScale) = pScale;
}

void
GLPanel::setHrTransWireScale(float pScale )
{
    (*mHrTransWireScale) = pScale;
}

void
GLPanel::setLrTransWireScale(float pScale )
{
    (*mLrTransWireScale) = pScale;
}

void
GLPanel::setHrLongWireScale(float pScale )
{
    (*mHrLongWireScale) = pScale;
}

void
GLPanel::setLrLongWireScale(float pScale )
{
    (*mLrLongWireScale) = pScale;
}

void
GLPanel::setBlurHrSurfaceScale(float pScale )
{
    (*mBlurHrSurfaceScale) = pScale;
}

void
GLPanel::setBlurLrSurfaceScale(float pScale )
{
    (*mBlurLrSurfaceScale) = pScale;
}

void
GLPanel::setBlurHrTransWireScale(float pScale )
{
    (*mBlurHrTransWireScale) = pScale;
}

void
GLPanel::setBlurLrTransWireScale(float pScale )
{
    (*mBlurLrTransWireScale) = pScale;
}

void
GLPanel::setBlurHrLongWireScale(float pScale )
{
    (*mBlurHrLongWireScale) = pScale;
}

void
GLPanel::setBlurLrLongWireScale(float pScale )
{
    (*mBlurLrLongWireScale) = pScale;
}

void
GLPanel::setFinalScale(float pScale )
{
    (*mFinalScale) = pScale;
}

void
GLPanel::setHRLineWidthScale(float pScale)
{
    mHRLineWidthScale = pScale;
}

void
GLPanel::setLRLineWidthScale(float pScale)
{
    mLRLineWidthScale = pScale;
}

void
GLPanel::showSkeleton(bool pShowSkeleton)
{
    mRenderSkeletons = pShowSkeleton;
}

void
GLPanel::toggleRenderSkeletons()
{    
    mRenderSkeletons = !mRenderSkeletons;
}

void
GLPanel::toggleRenderBoundaries()
{
    mRenderBoundaries= !mRenderBoundaries;
}

void
GLPanel::toggleRenderCollisionContours()
{
    mRenderCollisionContours = !mRenderCollisionContours;
}

void
GLPanel::paintGL()
{
    //std::cout << "GLPanel::paintGL() begin\n";

    BodyVisualization& bodyVis = BodyVisualization::get();
    vis2::Vector2ui hrImageSize( mWindowSize[0], mWindowSize[1] );
    vis2::Vector2ui lrImageSize( mWindowSize[0] / 2, mWindowSize[1] / 2 );
    
    //std::cout << "hrImageSize " << hrImageSize << " lrImageSize " << lrImageSize << "\n";
    
    // update view
    vis2::Matrix44f viewTransMatrix;
    vis2::Matrix44f viewScaleMatrix;
    viewTransMatrix.setTranslation( mViewTranslation );
    viewScaleMatrix.setScale( mViewScale );
    
    if( mViewMatrix == NULL )  mViewMatrix = static_cast< vis2::VisMatrix44f* >( bodyVis.mRootObject->data("viewMatrix") );
    
    *( mViewMatrix->matrix() ) = viewTransMatrix * viewScaleMatrix;
    
    // render
    
    mHR_SurfaceFB->start();
    
    glViewport(0, 0, hrImageSize.x, hrImageSize.y);
    glClearColor( mBackgroundColor.r,  mBackgroundColor.b,  mBackgroundColor.b,  0.0 );
    glClear( GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT );
    
    bodyVis.renderSurface();
    
    mHR_SurfaceFB->stop();
    
    mLR_SurfaceFB->start();
    
    glViewport(0, 0, lrImageSize.x, lrImageSize.y);
    glClearColor( mBackgroundColor.r,  mBackgroundColor.b,  mBackgroundColor.b,  0.0 );
    glClear( GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT );
    
    bodyVis.renderSurface();
    
    mLR_SurfaceFB->stop();
    
    mHR_LongWireFB->start();
    
    glViewport(0, 0, hrImageSize.x, hrImageSize.y);
    glClearColor( mBackgroundColor.r,  mBackgroundColor.b,  mBackgroundColor.b,  0.0 );
    glClear( GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT );
    
    bodyVis.renderLongWire( mHRLineWidthScale );
    
    mHR_LongWireFB->stop();
    
    mLR_LongWireFB->start();
    
    glViewport(0, 0, lrImageSize.x, lrImageSize.y);
    glClearColor( mBackgroundColor.r,  mBackgroundColor.b,  mBackgroundColor.b,  0.0 );
    glClear( GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT );
    
    bodyVis.renderLongWire( mLRLineWidthScale );
    
    mLR_LongWireFB->stop();
	
    mHR_TransWireFB->start();
    
    glViewport(0, 0, hrImageSize.x, hrImageSize.y);
    glClearColor( mBackgroundColor.r,  mBackgroundColor.b,  mBackgroundColor.b,  0.0 );
    glClear( GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT );
    
    bodyVis.renderTransWire( mHRLineWidthScale );
    
    mHR_TransWireFB->stop();
    
    mLR_TransWireFB->start();
    
    glViewport(0, 0, lrImageSize.x, lrImageSize.y);
    glClearColor( mBackgroundColor.r,  mBackgroundColor.b,  mBackgroundColor.b,  0.0 );
    glClear( GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT );
    
    bodyVis.renderTransWire( mLRLineWidthScale );
    
    mLR_TransWireFB->stop();
    
    mSkeletonFB->start();
    
    glViewport(0, 0, hrImageSize.x, hrImageSize.y);
    glClearColor( 0.0,  0.0,  0.0,  0.0 );
    glClear( GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT );
    
//    bodyVis.renderBoundaryRegions();
    
    if(mRenderSkeletons == true) bodyVis.renderSkeletons();
//    if(mRenderBoundaries == true) bodyVis.renderBoundaries();
//    if(mRenderCollisionContours == true) bodyVis.renderCollisionContours();
    
    mSkeletonFB->stop();
    
    mBoundaryRegionFB->start();
    
    glViewport(0, 0, hrImageSize.x, hrImageSize.y);
    glClearColor( 0.0,  0.0,  0.0,  0.0 );
    glClear( GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT );
    
    bodyVis.renderBoundaryRegions();
    
    if(mRenderBoundaries == true) bodyVis.renderBoundaries();
    
    mBoundaryRegionFB->stop();
	
    glClearColor( 0.0, 0.0, 0.0, 1.0 );
    glClear( GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT );
	
	mPostProcObject->visual()->render();
    
    //std::cout << "GLPanel::paintGL() end\n";
}

void
GLPanel::initializeGL()
{
    //std::cout << "GLPanel::initializeGL() begin\n";
    
	glShadeModel(GL_SMOOTH);							// Enable Smooth Shading
	glClearColor( mBackgroundColor.r, mBackgroundColor.g, mBackgroundColor.b, mBackgroundColor.a );
	glClearDepth(1.0f);									// Depth Buffer Setup
	glDisable(GL_DEPTH_TEST);
    //glEnable(GL_DEPTH_TEST);	// Enables Depth Testing);
	glDepthFunc(GL_LEQUAL);								// The Type Of Depth Testing To Do
	glEnable (GL_LINE_SMOOTH);
    //glEnable (GL_POLYGON_SMOOTH);
	glEnable ( GL_COLOR_MATERIAL );
	glHint(GL_PERSPECTIVE_CORRECTION_HINT, GL_NICEST);
	
	glBlendFunc(GL_SRC_ALPHA,GL_ONE_MINUS_SRC_ALPHA);
    //glBlendFunc(GL_ONE, GL_ONE);
	glColor4f( mBackgroundColor.r, mBackgroundColor.g, mBackgroundColor.b, mBackgroundColor.a ); 
	glEnable(GL_BLEND);
	
    createFieldObjects();
	createBranchObjects();
	createPostProcObject();
    if( mSyphonName.isEmpty() == false ) initSyphon();
	mTimerId = startTimer( 30 ); // 30
	
    //std::cout << "GLPanel::initializeGL() end\n";
    
	mTime.start();
}

void
GLPanel::setupSyphon( const vis2::Vector2ui& pSize, const base::String& pName )
{
    mSyphonTextureSize = pSize;
    mSyphonName = pName;
}

void
GLPanel::initSyphon()
{
	try
	{
		vis2::Array<unsigned int> syphonTextureSize( mSyphonTextureSize.x, mSyphonTextureSize.y );
		
		mSyphonServer = new vis2::syphonServer( syphonTextureSize );
		mSyphonServer->setName( mSyphonName );
		mSyphonImage = mSyphonServer->image();
		
		mFB = new vis2::GLFrameBuffer( syphonTextureSize );
		mFB->addImage( mSyphonImage->gl(), 0 );
		mFB->addDepthBuffer();
	}
	catch( vis2::VisException& e )
	{
		std::cout << e << "\n";
	}
}

void GLPanel::resizeGL( int w, int h )
{
	if (h == 0) h = 1;
	
//	mWindowSize[0] = w;
//	mWindowSize[1] = h;
//    
//    std::cout << "windowSize " << mWindowSize << "\n";
}

event::EventManager&
GLPanel::eventManager()
{
	return mEventManager;
}

void 
GLPanel::timerEvent(QTimerEvent*)
{
	update();
}

void
GLPanel::update()
{
    //std::cout << "GLPanel::update() begin\n";
    
	if( mUpdateLock == true ) return;
	mUpdateLock = true;
	
    double frameRate = 1000.0 / static_cast<double>( mTime.elapsed() );
    //std::cout << "frameRate " << frameRate << "\n";
    
    mTime.restart();
    
    ComManager::get().update();
	
	//mEventManager.update();
	    
    vis2::Math& math = vis2::Math::get();
        
    if(EvolutionManager::get().isActive() == true ) EvolutionManager::get().update();
    
    //std::cout << "sim update begin\n";
    
	BodySimulation::get().update();
    
    //std::cout << "sim update end\n";
	
    //std::cout << "vis update begin\n";
    
    if( mRestore == true )
    {
        mRestore = false;
        
        try
        {
            SerializeTools::get().restoreVisualization( mRestoreFileName );
        }
        catch ( serialize::SerializeException& e)
        {
            std::cout << e << "\n";
        }
    }
    
	BodyVisualization::get().update();
    
    //std::cout << "vis update end\n";
    
    //std::cout << "draw begin\n";
		
	updateGL();
    if(mSyphonServer != NULL) updateSyphon();
    
    //std::cout << "draw end\n";
	
	//std::cout << "fps: " << 1000.0 / static_cast<float>( mTime.elapsed() ) << "\n";
	
	mUpdateLock = false;
    
    //std::cout << "GLPanel::update() end\n";
}

void
GLPanel::updateSyphon()
{
    mFB->start();
    
    glClearColor( 0.0, 0.0, 0.0, 1.0 );
    glClear( GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT );
    
    mPostProcObject->visual()->render();
    
    mFB->stop();
    
    mSyphonServer->publish();
}


void
GLPanel::createFieldObjects()
{
    FieldVisualization::get().initialize( "vector_mesh.obj" );
}

void 
GLPanel::createBranchObjects()
{
	BodyVisualization::get().initialize();
}

void
GLPanel::createPostProcObject()
{
	//std::cout << "GLPanel::createPostProcObject() begin\n";
	
	try
	{
		mPostProcObject = new vis2::SceneObject("PostProcObject");
		
		// prepare matrices
		vis2::Matrix44f* modelMatrix = new vis2::Matrix44f( vis2::Matrix44f::Identity );
		vis2::Matrix44f* projectionMatrix = new vis2::Matrix44f( vis2::Matrix44f::Identity );
		vis2::Matrix44f* viewMatrix = new vis2::Matrix44f( vis2::Matrix44f::Identity );
		
		//projectionMatrix->setOrthographic( -1.0, 1.0, 1.0, -1.0, -1.0, 1.0 );
		//projectionMatrix->setOrthographic( 0.0, 1.0, 0.0, 1.0, -1.0, 1.0 );
        projectionMatrix->setOrthographic( 0.0, 1.0, 1.0, 0.0, -1.0, 1.0 );
        //projectionMatrix->setOrthographic( 1.0, 0.0, 0.0, 1.0, -1.0, 1.0 );
		
		vis2::VisMatrix44f* visModelMatrix = new vis2::VisMatrix44f( "ModelMatrix", modelMatrix );
		vis2::VisMatrix44f* visProjectionMatrix = new vis2::VisMatrix44f( "ProjectionMatrix", projectionMatrix );
		vis2::VisMatrix44f* visViewMatrix = new vis2::VisMatrix44f( "ViewMatrix", viewMatrix );
		
		mPostProcObject->data()->add( visModelMatrix );
		mPostProcObject->data()->add( visProjectionMatrix );
		mPostProcObject->data()->add( visViewMatrix );
		
		// create vertex buffer
		vis2::Bufferf* vertexBuffer = new vis2::Bufferf( 4, 3 );
		vertexBuffer->m[0] = 0.0;
		vertexBuffer->m[1] = 0.0;
		vertexBuffer->m[2] = 0.0;			
		vertexBuffer->m[3] = 1.0;
		vertexBuffer->m[4] = 0.0;
		vertexBuffer->m[5] = 0.0;
		vertexBuffer->m[6] = 1.0;
		vertexBuffer->m[7] = 1.0;
		vertexBuffer->m[8] = 0.0;	
		vertexBuffer->m[9] = 0.0;
		vertexBuffer->m[10] = 1.0;
		vertexBuffer->m[11] = 0.0;	
		
		// create index buffer
		vis2::Bufferui* indexBuffer = new vis2::Bufferui( 2, 3 );
		indexBuffer->m[0] = 0;
		indexBuffer->m[1] = 1;
		indexBuffer->m[2] = 2;
		indexBuffer->m[3] = 2;
		indexBuffer->m[4] = 3;
		indexBuffer->m[5] = 0;
		
		// create mesh from vertex and index buffer
		vis2::VisMesh* mesh = new vis2::VisMesh( "postProcMesh", vertexBuffer, indexBuffer );
		mesh->createGL( vis2::GLStaticDraw );
		mPostProcObject->data()->add( mesh );
				
		// create texture buffer
		vis2::Array<unsigned int> postProcTextureSize( mWindowSize.m[0], mWindowSize.m[1] );
		vis2::Bufferf* textureBuffer = new vis2::Bufferf( 4, 2 );	

//		textureBuffer->m[0] = 0.0;
//		textureBuffer->m[1] = postProcTextureSize[1];
//		textureBuffer->m[2] = postProcTextureSize[0];
//		textureBuffer->m[3] = postProcTextureSize[1];
//		textureBuffer->m[4] = postProcTextureSize[0];
//		textureBuffer->m[5] = 0.0;	
//		textureBuffer->m[6] = 0.0;
//		textureBuffer->m[7] = 0.0;
        
        textureBuffer->m[0] = 0.0;
		textureBuffer->m[1] = 1.0;
		textureBuffer->m[2] = 1.0;
		textureBuffer->m[3] = 1.0;
		textureBuffer->m[4] = 1.0;
		textureBuffer->m[5] = 0.0;
		textureBuffer->m[6] = 0.0;
		textureBuffer->m[7] = 0.0;
    

		vis2::VisBufferf* visTextureBuffer = new vis2::VisBufferf( "postProcTexture", textureBuffer );
		visTextureBuffer->createGL( vis2::GLArrayBuffer, vis2::GLStaticDraw );
		mPostProcObject->data()->add( visTextureBuffer );
        
        // create post proc images
        vis2::Vector2ui hrImageSize( mWindowSize[0], mWindowSize[1] );
        vis2::Vector2ui lrImageSize( mWindowSize[0] / 2, mWindowSize[1] / 2 );
        
        vis2::Image* hrSurfaceImage = new vis2::TypedImage<unsigned char>( "hrSurfaceImage", vis2::Arrayui( hrImageSize.x, hrImageSize.y), vis2::RGBA );
		vis2::Image* lrSurfaceImage = new vis2::TypedImage<unsigned char>( "lrSurfaceImage", vis2::Arrayui( lrImageSize.x, lrImageSize.y), vis2::RGBA );
		vis2::Image* hrTransWireImage = new vis2::TypedImage<unsigned char>( "hrTransWireImage", vis2::Arrayui( hrImageSize.x, hrImageSize.y), vis2::RGBA );
		vis2::Image* lrTransWireImage = new vis2::TypedImage<unsigned char>( "lrTransWireImage", vis2::Arrayui( lrImageSize.x, lrImageSize.y), vis2::RGBA );
		vis2::Image* hrLongWireImage = new vis2::TypedImage<unsigned char>( "hrLongWireImage", vis2::Arrayui( hrImageSize.x, hrImageSize.y), vis2::RGBA );
		vis2::Image* lrLongWireImage = new vis2::TypedImage<unsigned char>( "lrLongWireImage", vis2::Arrayui( lrImageSize.x, lrImageSize.y), vis2::RGBA );
        vis2::Image* skeletonImage = new vis2::TypedImage<unsigned char>( "skeletonImage", vis2::Arrayui( hrImageSize.x, hrImageSize.y), vis2::RGBA );
        vis2::Image* boundaryRegionImage = new vis2::TypedImage<unsigned char>( "boundaryRegionImage", vis2::Arrayui( hrImageSize.x, hrImageSize.y), vis2::RGBA );
        
        // assign post proc images to frame buffers
        mHR_SurfaceFB = new vis2::GLFrameBuffer( vis2::Arrayui( hrImageSize.x, hrImageSize.y) );
		mHR_SurfaceFB->addImage( hrSurfaceImage->gl(), 0 );
		mHR_SurfaceFB->addDepthBuffer();
		
		mLR_SurfaceFB = new vis2::GLFrameBuffer( vis2::Arrayui( lrImageSize.x, lrImageSize.y) );
		mLR_SurfaceFB->addImage( lrSurfaceImage->gl(), 0 );
		mLR_SurfaceFB->addDepthBuffer();
		
		mHR_TransWireFB = new vis2::GLFrameBuffer( vis2::Arrayui( hrImageSize.x, hrImageSize.y) );
		mHR_TransWireFB->addImage( hrTransWireImage->gl(), 0 );
		mHR_TransWireFB->addDepthBuffer();
		
		mLR_TransWireFB = new vis2::GLFrameBuffer( vis2::Arrayui( lrImageSize.x, lrImageSize.y) );
		mLR_TransWireFB->addImage( lrTransWireImage->gl(), 0 );
		mLR_TransWireFB->addDepthBuffer();
		
		mHR_LongWireFB = new vis2::GLFrameBuffer( vis2::Arrayui( hrImageSize.x, hrImageSize.y) );
		mHR_LongWireFB->addImage( hrLongWireImage->gl(), 0 );
		mHR_LongWireFB->addDepthBuffer();
		
		mLR_LongWireFB = new vis2::GLFrameBuffer( vis2::Arrayui( lrImageSize.x, lrImageSize.y) );
		mLR_LongWireFB->addImage( lrLongWireImage->gl(), 0 );
		mLR_LongWireFB->addDepthBuffer();
        
        mSkeletonFB = new vis2::GLFrameBuffer( vis2::Arrayui( hrImageSize.x, hrImageSize.y) );
		mSkeletonFB->addImage( skeletonImage->gl(), 0 );
		mSkeletonFB->addDepthBuffer();
        
        mBoundaryRegionFB = new vis2::GLFrameBuffer( vis2::Arrayui( hrImageSize.x, hrImageSize.y) );
		mBoundaryRegionFB->addImage( boundaryRegionImage->gl(), 0 );
		mBoundaryRegionFB->addDepthBuffer();

        // assign images and image settings to post proc object
        mPostProcObject->data()->add( new vis2::VisVector1f( "hrImageWidth", new vis2::Vector1f( static_cast<float> (hrImageSize.x) ) ) );
		mPostProcObject->data()->add( new vis2::VisVector1f( "hrImageHeight", new vis2::Vector1f( static_cast<float> (hrImageSize.y) ) ) );
		mPostProcObject->data()->add( new vis2::VisVector1f( "lrImageWidth", new vis2::Vector1f( static_cast<float> (lrImageSize.x) ) ) );
		mPostProcObject->data()->add( new vis2::VisVector1f( "lrImageHeight", new vis2::Vector1f( static_cast<float> (lrImageSize.y) ) ) );
		mPostProcObject->data()->add( hrSurfaceImage );
		mPostProcObject->data()->add( lrSurfaceImage );
		mPostProcObject->data()->add( hrTransWireImage );
		mPostProcObject->data()->add( lrTransWireImage );
		mPostProcObject->data()->add( hrLongWireImage );
		mPostProcObject->data()->add( lrLongWireImage );
        mPostProcObject->data()->add( skeletonImage );
        mPostProcObject->data()->add( boundaryRegionImage );
        
        mHrSurfaceScale = new vis2::Vector1f( 1.0 );
		mLrSurfaceScale = new vis2::Vector1f( 0.0 );
		mHrTransWireScale = new vis2::Vector1f( 1.0 );
		mLrTransWireScale = new vis2::Vector1f( 0.0 );
		mHrLongWireScale = new vis2::Vector1f( 0.0 );
		mLrLongWireScale = new vis2::Vector1f( 0.0 );
		mBlurHrSurfaceScale = new vis2::Vector1f( 0.0 );
		mBlurLrSurfaceScale = new vis2::Vector1f( 1.0 );
		mBlurHrTransWireScale = new vis2::Vector1f( 0.0 );
		mBlurLrTransWireScale = new vis2::Vector1f( 1.0 );
		mBlurHrLongWireScale = new vis2::Vector1f( 0.0 );
		mBlurLrLongWireScale = new vis2::Vector1f( 0.0 );
        mFinalScale = new vis2::Vector1f( 1.0 );
        
        mBGColor = new vis2::Vector4f( 0.0, 0.0, 0.0, 1.0 );
        
        mPostProcObject->data()->add( new vis2::VisVector1f( "hrSurfaceScale", mHrSurfaceScale ) );
		mPostProcObject->data()->add( new vis2::VisVector1f( "lrSurfaceScale", mLrSurfaceScale ) );
		mPostProcObject->data()->add( new vis2::VisVector1f( "hrTransWireScale", mHrTransWireScale ) );
		mPostProcObject->data()->add( new vis2::VisVector1f( "lrTransWireScale", mLrTransWireScale ) );
		mPostProcObject->data()->add( new vis2::VisVector1f( "hrLongWireScale", mHrLongWireScale ) );
		mPostProcObject->data()->add( new vis2::VisVector1f( "lrLongWireScale", mLrLongWireScale ) );
		mPostProcObject->data()->add( new vis2::VisVector1f( "blurHrSurfaceScale", mBlurHrSurfaceScale ) );
		mPostProcObject->data()->add( new vis2::VisVector1f( "blurLrSurfaceScale", mBlurLrSurfaceScale ) );
		mPostProcObject->data()->add( new vis2::VisVector1f( "blurHrTransWireScale", mBlurHrTransWireScale ) );
		mPostProcObject->data()->add( new vis2::VisVector1f( "blurLrTransWireScale", mBlurLrTransWireScale ) );
		mPostProcObject->data()->add( new vis2::VisVector1f( "blurHrLongWireScale", mBlurHrLongWireScale ) );
		mPostProcObject->data()->add( new vis2::VisVector1f( "blurLrLongWireScale", mBlurLrLongWireScale ) );
        mPostProcObject->data()->add( new vis2::VisVector1f( "finalScale", mFinalScale ) );
		mPostProcObject->data()->add( new vis2::VisVector4f( "bgColor", mBGColor ) );
				
		// setup render program
		vis2::GLProgram* renderProgram = new vis2::GLProgram( "postProcRenderProgram" );
		renderProgram->attachShader( new vis2::GLShader( "postProcVertexShader", "../../code/shaders/iso_vis_postproc_shader.vert" ) );
		renderProgram->attachShader( new vis2::GLShader( "postProcFragmentShader", "../../code/shaders/iso_vis_postproc_shader.frag" ) );
		
		// setup render property
		mPostProcObject->visual()->setProgram( renderProgram );
		mPostProcObject->visual()->assignData( mPostProcObject->data("ModelMatrix"), "ModelMatrix" );
		mPostProcObject->visual()->assignData( mPostProcObject->data("ProjectionMatrix"), "ProjectionMatrix" );
		mPostProcObject->visual()->assignData( mPostProcObject->data("ViewMatrix"), "ViewMatrix" );		
		mPostProcObject->visual()->assignData( (vis2::VisMesh*)mPostProcObject->data("postProcMesh"), "vPosition", vis2::TriangleDrawType );
        mPostProcObject->visual()->assignData( (vis2::Image*)mPostProcObject->data("hrSurfaceImage"), "hrSurfaceImage", 0 );
		mPostProcObject->visual()->assignData( (vis2::Image*)mPostProcObject->data("lrSurfaceImage"), "lrSurfaceImage", 1 );
		mPostProcObject->visual()->assignData( (vis2::Image*)mPostProcObject->data("hrTransWireImage"), "hrTransWireImage", 2 );
		mPostProcObject->visual()->assignData( (vis2::Image*)mPostProcObject->data("lrTransWireImage"), "lrTransWireImage", 3 );
		mPostProcObject->visual()->assignData( (vis2::Image*)mPostProcObject->data("hrLongWireImage"), "hrLongWireImage", 4 );
		mPostProcObject->visual()->assignData( (vis2::Image*)mPostProcObject->data("lrLongWireImage"), "lrLongWireImage", 5 );
        mPostProcObject->visual()->assignData( (vis2::Image*)mPostProcObject->data("skeletonImage"), "skeletonImage", 6 );
        mPostProcObject->visual()->assignData( (vis2::Image*)mPostProcObject->data("boundaryRegionImage"), "boundaryRegionImage", 7 );
        mPostProcObject->visual()->assignData( mPostProcObject->data("hrImageWidth"), "hrImageWidth" );
		mPostProcObject->visual()->assignData( mPostProcObject->data("hrImageHeight"), "hrImageHeight" );
		mPostProcObject->visual()->assignData( mPostProcObject->data("lrImageWidth"), "lrImageWidth" );
		mPostProcObject->visual()->assignData( mPostProcObject->data("lrImageHeight"), "lrImageHeight" );
		mPostProcObject->visual()->assignData( mPostProcObject->data("hrSurfaceScale"), "hrSurfaceScale" );
		mPostProcObject->visual()->assignData( mPostProcObject->data("hrTransWireScale"), "hrTransWireScale" );
		mPostProcObject->visual()->assignData( mPostProcObject->data("hrLongWireScale"), "hrLongWireScale" );
		mPostProcObject->visual()->assignData( mPostProcObject->data("blurLrSurfaceScale"), "blurLrSurfaceScale" );
		mPostProcObject->visual()->assignData( mPostProcObject->data("blurLrTransWireScale"), "blurLrTransWireScale" );
		mPostProcObject->visual()->assignData( mPostProcObject->data("blurLrLongWireScale"), "blurLrLongWireScale" );
        mPostProcObject->visual()->assignData( mPostProcObject->data("finalScale"), "finalScale" );
        mPostProcObject->visual()->assignData( mPostProcObject->data("bgColor"), "bgColor" );
		mPostProcObject->visual()->assignData( (vis2::VisBuffer*)mPostProcObject->data("postProcTexture"), "vTexCoords" );
	}
	catch( vis2::VisException& e )
	{
		std::cout << e << "\n";
	}
	
	//std::cout << "GLPanel2::createPostProcObject() end\n";
}