/** \file field_visualization.cpp
*/

#include "field_visualization.h"
#include "field_simulation.h"
#include "glwindow.h"

using namespace iso;

#pragma mark VisualFieldVector Implementation

VisualFieldVector::VisualFieldVector( const base::String& pMeshFile )
: mMeshFile( pMeshFile )
, mFieldVectorObject( NULL )
{}

VisualFieldVector::~VisualFieldVector()
{
    if( mFieldVectorObject != NULL ) delete mFieldVectorObject;
}
    
void
VisualFieldVector::initialize()
{
    if( mFieldVectorObject != NULL ) return;
    
    try
	{
		mFieldVectorObject = new vis2::SceneObject( "FieldVector" );
        
        // prepare matrices
		vis2::Matrix44f* projectionMatrix = new vis2::Matrix44f( vis2::Matrix44f::Identity );
		vis2::Matrix44f* viewMatrix = new vis2::Matrix44f( vis2::Matrix44f::Identity );
		vis2::VisMatrix44f* visModelMatrix = new vis2::VisMatrix44f( "modelMatrix", &( mFieldVectorObject->transform()->matrix() ) );
		vis2::VisMatrix44f* visProjectionMatrix = new vis2::VisMatrix44f( "projectionMatrix", projectionMatrix );
		vis2::VisMatrix44f* visViewMatrix = new vis2::VisMatrix44f( "viewMatrix", viewMatrix );
        
        // projectionMatrix->setOrthographic( -0.5, 0.5, -0.5, 0.5, -10.0, 10.0 );
        //projectionMatrix->setPerspective( 30.0, 32.0 / 9.0, 0.1, 100.0 );
        //projectionMatrix->setPerspective( 30.0, 1.0, 0.1, 100.0 );
        
        float aspect = static_cast<float>( GLWindow::get().size().height() ) / static_cast<float>( GLWindow::get().size().width() );
        
        projectionMatrix->setOrthographic( 0.0, 1.0, 0.0, aspect, -10.0, 10.0 ); // auto aspect
        
		//projectionMatrix->setOrthographic( 0.0, 1.0, 0.0, 10.0 / 32.0, -10.0, 10.0 ); // ortographic view for 32:9 display aspect ratio
        
        mFieldVectorObject->transform()->setScale( vis2::Vector3f( 0.01, 0.01, 0.01 ) );
		mFieldVectorObject->transform()->update();
        
        mFieldVectorObject->data()->add( visModelMatrix );
        mFieldVectorObject->data()->add( visProjectionMatrix );
        mFieldVectorObject->data()->add( visViewMatrix );
        
        // create mesh
        vis2::VisMesh* mesh = new vis2::VisMesh( "fieldVectorMesh" );
        vis2::FileTools::get().load( "vector_mesh.obj", *mesh );
        mesh->createGL( vis2::GLStaticDraw );
        mFieldVectorObject->data()->add( mesh );
        
        // create color
        vis2::VisVector4f* visColor = new vis2::VisVector4f( "color", new vis2::Vector4f( 1.0, 1.0, 1.0, 0.1 ) );
        mFieldVectorObject->data()->add( visColor );
        
        // create render program
		vis2::GLProgram* renderProgram = new vis2::GLProgram( "fieldVectorRenderProgram" );
		renderProgram->attachShader( new vis2::GLShader( "fieldVertexShader", "../../code/shaders/iso_vis_simple_shader.vert" ) );
		renderProgram->attachShader( new vis2::GLShader( "fieldFragmentShader", "../../code/shaders/iso_vis_simple_shader.frag" ) );
        
        mFieldVectorObject->visual()->setProgram( renderProgram );
		mFieldVectorObject->visual()->assignData( mFieldVectorObject->data("projectionMatrix"), "ProjectionMatrix" );
		mFieldVectorObject->visual()->assignData( mFieldVectorObject->data("viewMatrix"), "ViewMatrix" );
		mFieldVectorObject->visual()->assignData( mFieldVectorObject->data("modelMatrix"), "ModelMatrix" );
        mFieldVectorObject->visual()->assignData( (vis2::VisMesh*)mFieldVectorObject->data("fieldVectorMesh"), "vPosition", vis2::TriangleDrawType );
		mFieldVectorObject->visual()->assignData( mFieldVectorObject->data("color"), "color");
	}
	catch( vis2::VisException& e )
	{
		std::cout << e << "\n";
	}

}

void
VisualFieldVector::update( const vis2::Vector3f& pPosition, const vis2::Vector3f& pDirection )
{
    mPosition = pPosition;
    mPosition.y = pPosition.y * 9.0 / 32.0;
    mDirection = pDirection;
    
//    mPosition = vis2::Vector3f( 0.5, 0.2, 0.0 );
//    mDirection = vis2::Vector3f( 1.0, 0.0, 0.0 );
    
    vis2::Vector3f refDirection( 1.0, 0.0, 0.0 );
    vis2::Quaternionf orientation;
    orientation.set( refDirection, mDirection );
    
    mFieldVectorObject->transform()->setPosition( mPosition );
    //mFieldVectorObject->transform()->setScale( vis2::Vector3f( 0.01, 0.01, 0.01 ) * ( pDirection.length() + 0.5 ) );
    mFieldVectorObject->transform()->setScale( vis2::Vector3f( 0.3, 0.3, 0.3 ) * ( pDirection.length() + 0.5 ) );
    mFieldVectorObject->transform()->setOrientation( orientation );
    mFieldVectorObject->transform()->update();
}

void
VisualFieldVector::render()
{
    try
    {
        *( static_cast< vis2::VisTypedVector<4, float>* >( mFieldVectorObject->data("color") ) )->vector() =  vis2::Vector4f( 1.0, 1.0, 1.0, 1.0 );
        
       // *( static_cast< vis2::VisTypedVector<float>* >( mFieldVectorObject->data("color") )->vector() ) = vis2::Vector4f( 1.0, 1.0, 1.0, 1.0 );
    
        
        mFieldVectorObject->visual()->assignData( (vis2::VisMesh*)mFieldVectorObject->data("fieldVectorMesh"), "vPosition", vis2::TriangleDrawType );
        mFieldVectorObject->visual()->render();
        
        glLineWidth(3.0);
        
        *( static_cast< vis2::VisTypedVector<4, float>* >( mFieldVectorObject->data("color") ) )->vector() =  vis2::Vector4f( 0.0, 0.0, 0.0, 1.0 );
        
        mFieldVectorObject->visual()->assignData( (vis2::VisMesh*)mFieldVectorObject->data("fieldVectorMesh"), "vPosition", vis2::LineDrawType );
        mFieldVectorObject->visual()->render();
        
        glLineWidth(1.0);
    }
    catch(vis2::VisException& e )
    {
        std::cout << e << "\n";
    }
}

#pragma mark FieldVisualization implementartion


FieldVisualization::FieldVisualization()
: mVisualFieldVector( NULL )
{}

FieldVisualization::~FieldVisualization()
{
    if( mVisualFieldVector != NULL ) delete mVisualFieldVector;
}

void
FieldVisualization::initialize( const base::String& pMeshFile )
{
    //std::cout << "FieldVisualization::initialize begin\n";
    
    if( mVisualFieldVector != NULL ) return;
    
    mVisualFieldVector = new VisualFieldVector( pMeshFile );
    mVisualFieldVector->initialize();
    
    //std::cout << "FieldVisualization::initialize end\n";
}

void
FieldVisualization::update()
{}

void
FieldVisualization::render()
{
    //std::cout << "FieldVisualization::render() begin\n";
    
    FieldSimulation< 3, 3 >& fieldSimulation = FieldSimulation< 3, 3 >::get();
    
    VectorField<3, 3>& windField = fieldSimulation.field();
    const vis2::Vector3ui& fieldSize = fieldSimulation.size();
    const vis2::Vector3f& fieldMinPos = fieldSimulation.minPos();
    const vis2::Vector3f& fieldMaxPos = fieldSimulation.maxPos();
    
    vis2::Vector3f fieldPosIncr = fieldMaxPos - fieldMinPos;
    fieldPosIncr.x /= static_cast<float>( fieldSize.x - 1 );
    fieldPosIncr.y /= static_cast<float>( fieldSize.y - 1 );
    fieldPosIncr.z /= static_cast<float>( fieldSize.z - 1 );
    
    vis2::Vector3f fieldVectorPos = fieldMinPos;
    vis2::Vector3f fieldVectorDir;
    
    for(int z=0, i=0; z<fieldSize.z; ++z, fieldVectorPos.z += fieldPosIncr.z )
    {
        fieldVectorPos.y = fieldMinPos.y;
        
        for(int y=0; y<fieldSize.y; ++y, fieldVectorPos.y += fieldPosIncr.y )
        {
            fieldVectorPos.x = fieldMinPos.x;
            
            for(int x=0; x<fieldSize.x; ++x, ++i, fieldVectorPos.x += fieldPosIncr.x )
            {
                fieldVectorDir = windField.vector(i);
                
                mVisualFieldVector->update( fieldVectorPos, fieldVectorDir );
                mVisualFieldVector->render();
                
                //std::cout << "i " << i << " x " << x << " y " << y << " z " << z << " pos " << fieldVectorPos << " dir " << fieldVectorDir << "\n";
            }
        }
    }
    
    //std::cout << "FieldVisualization::render() end\n";
}