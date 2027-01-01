/** \file body_visualization.cpp
 */

#include "body_visualization.h"
#include "body_simulation.h"
#include "skeleton.h"
#include "body_node.h"
#include "body_segment.h"
#include "glwindow.h"

using namespace iso;

#pragma mark VisualBodySegment Implementation

int VisualBodySegment::sVisBodySegmentCount = 0;
float VisualBodySegment::sLineWidth = 1.0;

VisualBodySegment::VisualBodySegment( BodyNode* pBodyNode )
: mBodyNode( pBodyNode )
, mBodySegmentObject( NULL )
, mBodySegmentSpline( NULL )
, mBodyWidthSpline( NULL )
, mWidthScale( 1.0 )
, mColor( 0.0, 0.0, 0.0, 1.0 )
, mTextureOffset( 0.0, 0.0 )
, mTextureScale( 1.0, 1.0 )
, mTextureColorScale( 1.0 )
, mTextureAlphaScale( 1.0 )
, mTextureCoordChange( false )
, mBodySegmentId( sVisBodySegmentCount++ )
{}

VisualBodySegment::~VisualBodySegment()
{
	if(mBodySegmentObject != NULL) delete mBodySegmentObject;
	if(mBodySegmentSpline != NULL) delete mBodySegmentSpline;
}

const QVector< vis2::Vector3f >&
VisualBodySegment::segmentPositions()
{
    return mBodySegmentSpline->vertices();
}

void
VisualBodySegment::setLineWidth(float pLineWidth)
{
    sLineWidth = pLineWidth;
}

void
VisualBodySegment::setWidthScale( float pWidthScale )
{
    mWidthScale = pWidthScale;
}

void
VisualBodySegment::setColor( const vis2::Vector4f& pColor )
{
    mColor = pColor;
}

void
VisualBodySegment::setTextureOffset( const vis2::Vector2f& pTextureOffset )
{
    mTextureOffset = pTextureOffset;
    mTextureCoordChange = true;
}

void
VisualBodySegment::setTextureScale( const vis2::Vector2f& pTextureScale )
{
    mTextureScale = pTextureScale;
    mTextureCoordChange = true;
}

void
VisualBodySegment::setTextureColorScale( float pTextureColorScale )
{
    mTextureColorScale.m[0] = pTextureColorScale;
}

void
VisualBodySegment::setTextureAlphaScale( float pTextureAlphaScale )
{
    mTextureAlphaScale.m[0] = pTextureAlphaScale;
}

void
VisualBodySegment::initialize()
{
	if( mBodySegmentObject != NULL ) return;
    
    if( mBodyNode->bodySegment()->springs().size() == 0 ) return;

	//std::cout << "VisualBodySegment::initialize() begin\n";
    
	BodyVisualization& bodyVisualization = BodyVisualization::get();
	
	vis2::SceneObject* segmentRootObject = bodyVisualization.mSegmentRootObject;
	
	if( segmentRootObject == NULL ) return;
	
	try
	{
		mBodySegmentObject = new vis2::SceneObject( base::String("BodySegment%1").arg(mBodySegmentId) );
		
		segmentRootObject->addTransformChild( mBodySegmentObject );
		segmentRootObject->addDataChild( mBodySegmentObject );
		segmentRootObject->addVisualChild( mBodySegmentObject );
		
		// prepare body segment spline
        
        int subdivisionCount = 8;
        const BodySegment* bodySegment = mBodyNode->bodySegment();
		const QVector< DirSpring3D* >& segmentSprings = bodySegment->springs();
		int segmentSpringCount = segmentSprings.size();
		QVector< vis2::Vector3f > segmentPoints( segmentSpringCount + 1 );
        
        segmentPoints[0] = segmentSprings[0]->massPoint1()->position();
        
		for(int sI=0; sI<segmentSpringCount; ++sI)
		{
			segmentPoints[sI+1] = segmentSprings[sI]->massPoint2()->position();
		}
		
		mBodySegmentSpline = new vis2::Spline( segmentPoints );
		mBodySegmentSpline->setSubdivisionCount( subdivisionCount );
        vis2::BezierSplineAlg* splineAlg = new vis2::BezierSplineAlg();
        splineAlg->setTangentAlg( vis2::BezierTangentAlg( 0.25 ) );
        mBodySegmentSpline->setSplineAlg( splineAlg );
		mBodySegmentSpline->update();
        
        // prepare body width spline
        const QVector< float >& widthProfile = bodySegment->widthProfile();
        int segmentWidthCount = segmentSpringCount + 1;
        QVector< vis2::Vector3f > segmentWidths( segmentWidthCount );
        
        for(int wI=0; wI<segmentWidthCount; ++wI)
		{
			segmentWidths[wI] = vis2::Vector3f( widthProfile[wI], 0.0, 0.0 );
		}
        
        mBodyWidthSpline = new vis2::Spline( segmentWidths );
		mBodyWidthSpline->setSubdivisionCount( subdivisionCount );
//        vis2::BezierSplineAlg* widthSplineAlg = new vis2::BezierSplineAlg();
//        widthSplineAlg->setTangentAlg( vis2::BezierTangentAlg( 0.25 ) );
        vis2::LineAlg* widthSplineAlg = new vis2::LineAlg();
        mBodyWidthSpline->setSplineAlg( widthSplineAlg );
		mBodyWidthSpline->update();
        
        // prepare body segment line index buffers
        vis2::Array< vis2::Vector3f >& segmentCrossSection = bodyVisualization.mBodySegmentCrossSection;
		int segmentLength = mBodySegmentSpline->vertexCount() - 1;
		int crossSectionSize = segmentCrossSection.size();
		int vertexCount;
        
        // prepare body segment line index buffer ( cross section version )
        vertexCount = crossSectionSize * 2;
		vis2::Bufferui* crossLineIndexBuffer = new vis2::Bufferui( (segmentLength ) * vertexCount, 1 );
		for(int i=0; i<segmentLength; ++i)
		{
			for(int j=0; j<crossSectionSize; ++j)
			{
				crossLineIndexBuffer->m[ i * vertexCount + j * 2 ] = i * crossSectionSize + j;
				crossLineIndexBuffer->m[ i * vertexCount + j * 2 + 1 ] = i * crossSectionSize + ( j + 1 ) % crossSectionSize;
			}
		}
		vis2::VisBufferui* visCrossLineIndexBuffer = new vis2::VisBufferui( base::String("BodySegmentCrossLineIndexBuffer%1").arg(mBodySegmentId), crossLineIndexBuffer );
		visCrossLineIndexBuffer->createGL( vis2::GLIndexBuffer, vis2::GLStaticDraw );
		mBodySegmentObject->data()->add( visCrossLineIndexBuffer );
        
        // prepare body segment line index buffer ( long section version )
        vertexCount = crossSectionSize * 2;
        vis2::Bufferui* longLineIndexBuffer = new vis2::Bufferui( (segmentLength ) * vertexCount, 1 );
		for(int i=0; i<segmentLength; ++i)
		{
			for(int j=0; j<crossSectionSize; ++j)
			{
				longLineIndexBuffer->m[ i * vertexCount + j * 2 ] = i * crossSectionSize + j;
				longLineIndexBuffer->m[ i * vertexCount + j * 2 + 1 ] = i * crossSectionSize + j + crossSectionSize;
			}
		}
		vis2::VisBufferui* visLongLineIndexBuffer = new vis2::VisBufferui( base::String("BodySegmentLongLineIndexBuffer%1").arg(mBodySegmentId), longLineIndexBuffer );
		visLongLineIndexBuffer->createGL( vis2::GLIndexBuffer, vis2::GLStaticDraw );
		mBodySegmentObject->data()->add( visLongLineIndexBuffer );
				
		// prepare body segment triangle index buffer
		vertexCount = crossSectionSize * 6;
		
		vis2::Bufferui* triangleIndexBuffer = new vis2::Bufferui( (segmentLength ) * vertexCount, 1 );
		for(int i=0; i<segmentLength; ++i)
		{
			for(int j=0; j<crossSectionSize; ++j)
			{
				triangleIndexBuffer->m[ i * vertexCount + j * 6 ] = i * crossSectionSize + j;
				triangleIndexBuffer->m[ i * vertexCount + j * 6 + 1 ] = i * crossSectionSize + ( j + 1 ) % crossSectionSize;
				triangleIndexBuffer->m[ i * vertexCount + j * 6 + 2 ] = i * crossSectionSize + ( j + 1 ) % crossSectionSize + crossSectionSize;
				
				triangleIndexBuffer->m[ i * vertexCount + j * 6 + 3] = i * crossSectionSize + j;
				triangleIndexBuffer->m[ i * vertexCount + j * 6 + 4 ] = i * crossSectionSize + ( j + 1 ) % crossSectionSize + crossSectionSize;
				triangleIndexBuffer->m[ i * vertexCount + j * 6 + 5 ] = i * crossSectionSize + j + crossSectionSize;
			}
		}
		vis2::VisBufferui* visTriangleIndexBuffer = new vis2::VisBufferui( base::String("BodySegmentTriangleIndexBuffer%1").arg(mBodySegmentId), triangleIndexBuffer );
		visTriangleIndexBuffer->createGL( vis2::GLIndexBuffer, vis2::GLStaticDraw );
		mBodySegmentObject->data()->add( visTriangleIndexBuffer );
        
        // create color
		vis2::VisVector4f* visSegColor = new vis2::VisVector4f( "color", &mColor );
		mBodySegmentObject->data()->add( visSegColor );

        // create texture color scale
		vis2::VisVector1f* visTextureColorScale = new vis2::VisVector1f( "textureColorScale", &mTextureColorScale );
		mBodySegmentObject->data()->add( visTextureColorScale );

        // create texture alpha scale
		vis2::VisVector1f* visTextureAlphaScale = new vis2::VisVector1f( "textureAlphaScale", &mTextureAlphaScale );
		mBodySegmentObject->data()->add( visTextureAlphaScale );
        
        // create body segment texture buffer
		int textureCount = crossSectionSize * 2;
		vis2::Bufferf* textureBuffer = new vis2::Bufferf( ( segmentLength + 1 ) * crossSectionSize, 2 );
		vis2::VisBufferf* visTextureBuffer = new vis2::VisBufferf( base::String("BodySegmentTextureBuffer%1").arg(mBodySegmentId), textureBuffer );
		visTextureBuffer->createGL( vis2::GLArrayBuffer, vis2::GLStaticDraw );
		mBodySegmentObject->data()->add( visTextureBuffer );
        
		// create body segment vertex buffer
		vis2::Bufferf* vertexBuffer = new vis2::Bufferf( ( segmentLength + 1 ) * crossSectionSize, 3 );
		vis2::VisBufferf* visVertexBuffer = new vis2::VisBufferf( base::String("BodySegmentVertexBuffer%1").arg(mBodySegmentId), vertexBuffer );
		visVertexBuffer->createGL( vis2::GLArrayBuffer, vis2::GLStaticDraw );
		mBodySegmentObject->data()->add( visVertexBuffer );
        
        // create body segment normal buffer
        vis2::Bufferf* normalBuffer = new vis2::Bufferf( ( segmentLength + 1 ) * crossSectionSize, 3 );
        vis2::VisBufferf* visNormalBuffer = new vis2::VisBufferf( base::String("BodySegmentNormalBuffer%1").arg(mBodySegmentId), normalBuffer );
		visNormalBuffer->createGL( vis2::GLArrayBuffer, vis2::GLStaticDraw );
		mBodySegmentObject->data()->add( visNormalBuffer );
        
        // assign data to renderer
		mBodySegmentObject->visual()->assignData( (vis2::VisBuffer*)mBodySegmentObject->data( base::String("BodySegmentVertexBuffer%1").arg(mBodySegmentId) ), "vPosition" );
        mBodySegmentObject->visual()->assignData( (vis2::VisBuffer*)mBodySegmentObject->data( base::String("BodySegmentNormalBuffer%1").arg(mBodySegmentId) ), "vNormal" );
        mBodySegmentObject->visual()->assignData( (vis2::VisBuffer*)mBodySegmentObject->data( base::String("BodySegmentTextureBuffer%1").arg(mBodySegmentId) ), "vTexCoords" );
        mBodySegmentObject->visual()->assignData( mBodySegmentObject->data("color"), "color");
        mBodySegmentObject->visual()->assignData( mBodySegmentObject->data("textureColorScale"), "textureColorScale");
        mBodySegmentObject->visual()->assignData( mBodySegmentObject->data("textureAlphaScale"), "textureAlphaScale");
        
        //std::cout << "VisualBodySegment::initialize() end\n";
		
	}
	catch( vis2::VisException& e )
	{
		std::cout << e << "\n";
	}
}

void
VisualBodySegment::update()
{
	//std::cout << "VisualBodySegment::update() begin\n";
	
	try
	{
        if( mBodySegmentObject == NULL )
        {
            initialize();
            return;
        }
        
        //std::cout << "segment object " << mBodySegmentObject << "\n";
        
        // update body segment spline
        const BodySegment* bodySegment = mBodyNode->bodySegment();
		const QVector< DirSpring3D* >& segmentSprings = bodySegment->springs();
		int segmentSpringCount = segmentSprings.size();
		int prevSegmentSpringCount = mBodySegmentSpline->controlCount() - 1;
        
        //if(bodySegment->name() == "centerSegment") std::cout << "springCount " << segmentSpringCount << " prevSpringCount " << prevSegmentSpringCount << "\n";
		        
		QVector< vis2::Vector3f > segmentPoints( segmentSpringCount + 1 );
        segmentPoints[0] = segmentSprings[0]->massPoint1()->position();
		
		for(int sI=0; sI<segmentSpringCount; ++sI)
		{
			segmentPoints[sI+1] = segmentSprings[sI]->massPoint2()->position();
		}
		
        int attachmentIndex = mBodyNode->attachmentIndex();
        
		mBodySegmentSpline->setControls(segmentPoints);
		mBodySegmentSpline->update();
        
        // update body width spline
		const QVector< float >& widthProfile = bodySegment->widthProfile();
		int widthProfileCount = widthProfile.size();
        
		QVector< vis2::Vector3f > segmentWidthControls( widthProfileCount );
		for(int wI=0; wI<widthProfileCount; ++wI)
		{
			segmentWidthControls[wI] = vis2::Vector3f( widthProfile[wI] * mWidthScale, static_cast<float>(wI), 0.0 );
		}
        
        if( attachmentIndex >= 0 && attachmentIndex < mBodyNode->previousNode()->bodySegment()->widthProfile().size() )
        {
            float attachmentWidth = mBodyNode->previousNode()->bodySegment()->widthProfile()[ attachmentIndex ];
            segmentWidthControls[0].x = attachmentWidth * mWidthScale;
        }
        
		mBodyWidthSpline->setControls(segmentWidthControls);
		mBodyWidthSpline->update();
		
		// update buffers
		vis2::Array< vis2::Vector3f >& segmentCrossSection = BodyVisualization::get().mBodySegmentCrossSection;
        vis2::Array< vis2::Vector3f >& segmentNormalSection = BodyVisualization::get().mBodySegmentNormalSection;
		int segmentLength = mBodySegmentSpline->vertexCount() - 1;
		int crossSectionSize = segmentCrossSection.size();
		int vertexCount;
		
		// resize and update index buffers if necessary
		// important: it is assumed that only the number of springs can change but not the number of vertices in the branch cross section!!
		if( prevSegmentSpringCount != segmentSpringCount )
		{
			//std::cout << "update line index begin\n";
			
			// update cross line index buffers
			vertexCount = crossSectionSize * 2;
            
//            vis2::VisBufferui* visCrossLineIndexBuffer = static_cast< vis2::VisBufferui* >( mBodySegmentObject->data( base::String("BodySegmentCrossLineIndexBuffer%1").arg(mBodySegmentId) ) );
//            vis2::Bufferui* crossLineIndexBuffer = visCrossLineIndexBuffer->buffer();
            
            vis2::Bufferui* crossLineIndexBuffer = new vis2::Bufferui( (segmentLength ) * vertexCount, 1 );
            
            //crossLineIndexBuffer->setSize( (segmentLength ) * vertexCount );
            
			for(int i=0; i<segmentLength; ++i)
			{
				for(int j=0; j<crossSectionSize; ++j)
				{
                    crossLineIndexBuffer->m[ i * vertexCount + j * 2 ] = i * crossSectionSize + j;
                    crossLineIndexBuffer->m[ i * vertexCount + j * 2 + 1 ] = i * crossSectionSize + ( j + 1 ) % crossSectionSize;
				}
			}
            
            //visCrossLineIndexBuffer->setChanged();

            vis2::VisBufferui* visCrossLineIndexBuffer = static_cast< vis2::VisBufferui* >( mBodySegmentObject->data( base::String("BodySegmentCrossLineIndexBuffer%1").arg(mBodySegmentId) ) );
			visCrossLineIndexBuffer->reset( crossLineIndexBuffer );
			// debug
			mBodySegmentObject->visual()->assignData( (vis2::VisBuffer*)mBodySegmentObject->data( base::String("BodySegmentCrossLineIndexBuffer%1").arg( mBodySegmentId ) ), vis2::LineDrawType );
			// debug end
            
            // update long line index buffers
            vertexCount = crossSectionSize * 2;
            
//            vis2::VisBufferui* visLongLineIndexBuffer = static_cast< vis2::VisBufferui* >( mBodySegmentObject->data( base::String("BodySegmentLongLineIndexBuffer%1").arg(mBodySegmentId) ) );
//            vis2::Bufferui* longLineIndexBuffer = visLongLineIndexBuffer->buffer();
//            
//            longLineIndexBuffer->setSize( (segmentLength ) * vertexCount );
            
			vis2::Bufferui* longLineIndexBuffer = new vis2::Bufferui( (segmentLength ) * vertexCount, 1 );
			for(int i=0; i<segmentLength; ++i)
			{
				for(int j=0; j<crossSectionSize; ++j)
				{
                    longLineIndexBuffer->m[ i * vertexCount + j * 2 ] = i * crossSectionSize + j;
                    longLineIndexBuffer->m[ i * vertexCount + j * 2 + 1 ] = i * crossSectionSize + j + crossSectionSize;
				}
			}
            
            //visLongLineIndexBuffer->setChanged();
            
			vis2::VisBufferui* visLongLineIndexBuffer = static_cast< vis2::VisBufferui* >( mBodySegmentObject->data( base::String("BodySegmentLongLineIndexBuffer%1").arg(mBodySegmentId) ) );
			visLongLineIndexBuffer->reset( longLineIndexBuffer );
			// debug
			mBodySegmentObject->visual()->assignData( (vis2::VisBuffer*)mBodySegmentObject->data( base::String("BodySegmentLongLineIndexBuffer%1").arg( mBodySegmentId ) ), vis2::LineDrawType );
			// debug end
			
			// update triangle index buffer
			//std::cout << "update triangle index begin\n";
			vertexCount = crossSectionSize * 6;
            
//            vis2::VisBufferui* visTriangleIndexBuffer = static_cast< vis2::VisBufferui* >( mBodySegmentObject->data( base::String("BodySegmentTriangleIndexBuffer%1").arg(mBodySegmentId) ) );
//            vis2::Bufferui* triangleIndexBuffer = visTriangleIndexBuffer->buffer();
//            triangleIndexBuffer->setSize( (segmentLength ) * vertexCount );
			
			vis2::Bufferui* triangleIndexBuffer = new vis2::Bufferui( (segmentLength ) * vertexCount, 1 );
			for(int i=0; i<segmentLength; ++i)
			{
				for(int j=0; j<crossSectionSize; ++j)
				{
					triangleIndexBuffer->m[ i * vertexCount + j * 6 ] = i * crossSectionSize + j;
					triangleIndexBuffer->m[ i * vertexCount + j * 6 + 1 ] = i * crossSectionSize + ( j + 1 ) % crossSectionSize;
					triangleIndexBuffer->m[ i * vertexCount + j * 6 + 2 ] = i * crossSectionSize + ( j + 1 ) % crossSectionSize + crossSectionSize;
					
					triangleIndexBuffer->m[ i * vertexCount + j * 6 + 3] = i * crossSectionSize + j;
					triangleIndexBuffer->m[ i * vertexCount + j * 6 + 4 ] = i * crossSectionSize + ( j + 1 ) % crossSectionSize + crossSectionSize;
					triangleIndexBuffer->m[ i * vertexCount + j * 6 + 5 ] = i * crossSectionSize + j + crossSectionSize;
				}
			}
            
            //visTriangleIndexBuffer->setChanged();
			
			vis2::VisBufferui* visTriangleIndexBuffer = static_cast< vis2::VisBufferui* >( mBodySegmentObject->data( base::String("BodySegmentTriangleIndexBuffer%1").arg(mBodySegmentId) ) );
			visTriangleIndexBuffer->reset( triangleIndexBuffer );
			// debug
			mBodySegmentObject->visual()->assignData( (vis2::VisBuffer*)mBodySegmentObject->data( base::String("BodySegmentTriangleIndexBuffer%1").arg( mBodySegmentId ) ), vis2::TriangleDrawType );
			// debug end
			//std::cout << "update triangle index end\n";
		}

		// update vertex and texture buffer
		//std::cout << "update vertex and texture buffer begin\n";
		const QVector< vis2::Vector3f >& segmentPositions = mBodySegmentSpline->vertices();
        const QVector< vis2::Vector3f >& segmentWidths = mBodyWidthSpline->vertices();
        
//        // debug
//        std::cout << "width spline vertices\n";
//        for(int i=0; i<segmentWidths.size(); ++i) std::cout << segmentWidths[i].x << " ";
//        std::cout << "\n";
//        // debug done
        
		vis2::Vector3f segmentPos;
		vis2::Vector3f segmentDirection;
		vis2::Vector3f viewVec( 0.0, 0.0, 1.0 );
		vis2::Vector3f segmentVec1;
		vis2::Vector3f segmentVec2;
		vis2::Matrix33f segmentCrossRotMatrix;
		vis2::Vector3f segmentVertex;
		vis2::Vector3f segmentNormal;
        vis2::Quaternionf segmentCrossRotQuat;
		float width;

		vis2::VisBufferf* visSegmentVertexBuffer = static_cast< vis2::VisBufferf* >( mBodySegmentObject->data( base::String("BodySegmentVertexBuffer%1").arg(mBodySegmentId) ) );
        vis2::VisBufferf* visSegmentNormalBuffer = static_cast< vis2::VisBufferf* >( mBodySegmentObject->data( base::String("BodySegmentNormalBuffer%1").arg(mBodySegmentId) ) );
        vis2::VisBufferf* visSegmentTextureBuffer = static_cast< vis2::VisBufferf* >( mBodySegmentObject->data( base::String("BodySegmentTextureBuffer%1").arg(mBodySegmentId) ) );
		
		// resize vertex and texture buffer if necessary
		if( prevSegmentSpringCount != segmentSpringCount )
		{
			//std::cout << "update vertex and texture buffer\n";
			
			vis2::Bufferf* vertexBuffer = new vis2::Bufferf( ( segmentLength + 1 ) * crossSectionSize, 3 );
			visSegmentVertexBuffer->reset( vertexBuffer );
            
            vis2::Bufferf* normalBuffer = new vis2::Bufferf( ( segmentLength + 1 ) * crossSectionSize, 3 );
			visSegmentNormalBuffer->reset( normalBuffer );
            
            vis2::Bufferf* textureBuffer = new vis2::Bufferf( ( segmentLength + 1 ) * crossSectionSize, 2 );
			visSegmentTextureBuffer->reset( textureBuffer );
			
			// debug
			mBodySegmentObject->visual()->assignData( (vis2::VisBuffer*)mBodySegmentObject->data( base::String("BodySegmentVertexBuffer%1").arg( mBodySegmentId ) ), "vPosition" );
            mBodySegmentObject->visual()->assignData( (vis2::VisBuffer*)mBodySegmentObject->data( base::String("BodySegmentNormalBuffer%1").arg( mBodySegmentId ) ), "vNormal" );
            mBodySegmentObject->visual()->assignData( (vis2::VisBuffer*)mBodySegmentObject->data( base::String("BodySegmentTextureBuffer%1").arg( mBodySegmentId ) ), "vTexCoords" );
			// debug end
            
		}
		//std::cout << "update vertex buffer end\n";
        
		vis2::Bufferf* vertexBuffer = visSegmentVertexBuffer->buffer();
        vis2::Bufferf* normalBuffer = visSegmentNormalBuffer->buffer();
        vis2::Bufferf* textureBuffer = visSegmentTextureBuffer->buffer();
		
		int vertexDataIndex=0;
        int normalDataIndex=0;
        int textureDataIndex=0;
		
        vis2::Vector2f texturePosIncr;
        //vis2::Vector2f texturePos = mTextureStartPos;
        vis2::Vector2f texturePos = mTextureOffset;
        
        //        texturePosIncr.x = mTextureStartPos.x + (mTextureEndPos.x - mTextureStartPos.x) / static_cast<float>( segmentLength );
        //        texturePosIncr.y = mTextureStartPos.y + (mTextureEndPos.y - mTextureStartPos.y) / static_cast<float>( crossSectionSize - 1 );
        
        // TODO: do no change texture pos increment, but ensure that the texture wraps
//        texturePosIncr.x = mTextureScale.x / static_cast<float>( segmentLength );
//        texturePosIncr.y = mTextureScale.y / static_cast<float>( crossSectionSize - 1 );
        
        texturePosIncr.x = mTextureScale.x;
        texturePosIncr.y = mTextureScale.y;
        
        //std::cout << "crossSectionSize " << crossSectionSize << " segmentLength " << segmentLength << "\n";
        //std::cout << "texturePosIncr " << texturePosIncr << "\n";
        
		//std::cout << "assign vertex data\n";
        
        // test
        //vis2::Array<float> widthPattern( 1.0, 1.6, 1.8, 1.9, 1.9, 1.8, 1.6, 1.0 );
        //vis2::Array<float> widthPattern( 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0 );
        vis2::Array<float> widthPattern( 1.0, 1.0 );
        int widthPatternSize = widthPattern.size();
		
		for(int pI=0, wpI=0; pI<segmentLength; ++pI, ++wpI, vertexDataIndex += 3 * crossSectionSize, normalDataIndex += 3 * crossSectionSize, textureDataIndex += 2 * crossSectionSize )
		{
            if( wpI >= widthPatternSize ) wpI = 0;
            
			width = segmentWidths[pI].x * widthPattern[wpI];
            
//            std::cout << "pI " << pI << " sw " << segmentWidths[pI] << " pat " << widthPattern[wpI] << " w " << width << " pos " << segmentPos << "\n";
			
			segmentPos = segmentPositions[pI];
			segmentDirection = ( segmentPositions[pI + 1] - segmentPositions[pI] ).normalised();
            
            segmentCrossRotQuat = vis2::Quaternionf( viewVec, segmentDirection );
            segmentCrossRotQuat.normalise();
			
//			segmentVec1 = vis2::cross( viewVec, segmentDirection );
//			segmentVec2 = vis2::cross( segmentVec1, segmentDirection );
//			
//			segmentVec1.setLength( width );
//			segmentVec2.setLength( width );
						
//			segmentCrossRotMatrix.setColumn(0, segmentVec2);
//			segmentCrossRotMatrix.setColumn(1, segmentVec1);
//			segmentCrossRotMatrix.setColumn(2, segmentDirection);
			
            texturePos.y = mTextureOffset.y;
            
            //std::cout << "segmentCrossSection " << segmentCrossSection.size() << " segmentNormalSection " << segmentNormalSection.size() << "\n";
            
			for(int j=0; j<crossSectionSize; ++j)
			{
                segmentVertex = segmentPos + ( segmentCrossRotQuat * segmentCrossSection[j] ) * width;
                segmentNormal = ( segmentCrossRotQuat * segmentNormalSection[j] ).normalised();
				
				vertexBuffer->m[ vertexDataIndex + j * 3 ]      = segmentVertex.x;
				vertexBuffer->m[ vertexDataIndex + j * 3 + 1 ]  = segmentVertex.y;
				vertexBuffer->m[ vertexDataIndex + j * 3 + 2 ]  = segmentVertex.z;
                
                normalBuffer->m[ normalDataIndex + j * 3 ]      = segmentNormal.x;
				normalBuffer->m[ normalDataIndex + j * 3 + 1 ]  = segmentNormal.y;
				normalBuffer->m[ normalDataIndex + j * 3 + 2 ]  = segmentNormal.z;
                
                textureBuffer->m[ textureDataIndex + j * 2 ]      = texturePos.x;
				textureBuffer->m[ textureDataIndex + j * 2 + 1 ]  = texturePos.y;
                
                //std::cout << "p " << pI << " c " << j << " texPos " << texturePos << "\n";
                
                texturePos.y += texturePosIncr.y;
			}
            
            texturePos.x += texturePosIncr.x;
		}
		
		segmentPos = segmentPositions[segmentLength - 1];
        
        segmentCrossRotQuat = vis2::Quaternionf( viewVec, segmentDirection );
        segmentCrossRotQuat.normalise();
        
        
//		segmentVec1 = vis2::cross( viewVec, segmentDirection );
//		segmentVec2 = vis2::cross( segmentVec1, segmentDirection );
//		
//		segmentVec1.setLength( width );
//		segmentVec2.setLength( width );
//		
//		//segmentVec1.normalise();
//		//segmentVec2.normalise();
//		
//		segmentCrossRotMatrix.setColumn(0, segmentVec2);
//		segmentCrossRotMatrix.setColumn(1, segmentVec1);
//		segmentCrossRotMatrix.setColumn(2, segmentDirection);
		
		//std::cout << "vertexBuffer dim " << vertexBuffer->valueDim() << " count " << vertexBuffer->valueCount() << " total " << vertexBuffer->totalValueCount() << "\n";
		//std::cout << "vertexDataIndex " << vertexDataIndex << " crossSize " << crossSectionSize << "\n";
		
        texturePos.y = mTextureOffset.y;
        texturePos.x = mTextureOffset.x + mTextureScale.x;
        
		for(int j=0; j<crossSectionSize; ++j)
		{
            segmentVertex = segmentPos + ( segmentCrossRotQuat * segmentCrossSection[j] ) * width;
            segmentNormal = ( segmentCrossRotQuat * segmentNormalSection[j] ).normalised();
            
			//segmentVertex = segmentPos + segmentCrossRotMatrix * segmentCrossSection[j];
			
			//std::cout << "j " << j << " vertexDataIndex " << vertexDataIndex << " segmentVertex " << segmentVertex << "\n";
			
			vertexBuffer->m[ vertexDataIndex + j * 3 ]      = segmentVertex.x;
			vertexBuffer->m[ vertexDataIndex + j * 3 + 1 ]  = segmentVertex.y;
			vertexBuffer->m[ vertexDataIndex + j * 3 + 2 ]  = segmentVertex.z;
            
            normalBuffer->m[ vertexDataIndex + j * 3 ]      = segmentNormal.x;
			normalBuffer->m[ vertexDataIndex + j * 3 + 1 ]  = segmentNormal.y;
			normalBuffer->m[ vertexDataIndex + j * 3 + 2 ]  = segmentNormal.z;
            
            textureBuffer->m[ textureDataIndex + j * 2 ]      = texturePos.x;
            textureBuffer->m[ textureDataIndex + j * 2 + 1 ]  = texturePos.y;
            
            texturePos.y += texturePosIncr.y;
		}
		
		visSegmentVertexBuffer->setChanged();
        visSegmentTextureBuffer->setChanged();
		
		//		std::cout << "vertex buffer\n";
		//		std::cout << *( visSegmentVertexBuffer->buffer() ) << "\n";
		
		
		//std::cout << "VisualBodySegment::update() end\n";
	}
	catch( vis2::VisException& e )
	{
		std::cout << e << "\n";
	}
}

#pragma mark VisualBodyWing Implementation

float VisualBodyWing::sLineWidth = 0.1;

VisualBodyWing::VisualBodyWing( BodySegment* pSegment1, BodySegment* pSegment2 )
: mSegments( vis2::Array< BodySegment* >( pSegment1, pSegment2 ) )
, mBodyWingObject(NULL)
, mColor( 0.0, 0.0, 0.0, 1.0 )
, mTextureOffset( 0.0, 0.0 )
, mTextureScale( 1.0, 1.0 )
, mTextureColorScale( 1.0 )
, mTextureAlphaScale( 1.0 )
, mTextureCoordChange( false )
, mRenderable( false )
{}

VisualBodyWing::VisualBodyWing( const vis2::Array< BodySegment* >& pSegments )
: mSegments(pSegments)
, mBodyWingObject(NULL)
, mColor( 0.0, 0.0, 0.0, 1.0 )
, mTextureOffset( 0.0, 0.0 )
, mTextureScale( 1.0, 1.0 )
, mTextureColorScale( 1.0 )
, mTextureAlphaScale( 1.0 )
, mTextureCoordChange( false )
, mRenderable( false )
{}

VisualBodyWing::~VisualBodyWing()
{
    if( mBodyWingObject != NULL ) delete mBodyWingObject;
}

void
VisualBodyWing::setLineWidth(float pLineWidth)
{
    sLineWidth = pLineWidth;
}

void
VisualBodyWing::setColor( const vis2::Vector4f& pColor )
{
    mColor = pColor;
}

void
VisualBodyWing::setTextureOffset( const vis2::Vector2f& pTextureOffset )
{
    //std::cout << "setTextureOffset " << pTextureOffset << "\n";
    
    mTextureOffset = pTextureOffset;
    mTextureCoordChange = true;
}

void
VisualBodyWing::setTextureScale( const vis2::Vector2f& pTextureScale )
{
    //std::cout << "setTextureScale " << pTextureScale << "\n";
    
    mTextureScale = pTextureScale;
    mTextureCoordChange = true;
}

void
VisualBodyWing::setTextureColorScale( float pTextureColorScale )
{
    //std::cout << "setTextureColorScale " << pTextureColorScale << "\n";
    
    mTextureColorScale.m[0] = pTextureColorScale;
}

void
VisualBodyWing::setTextureAlphaScale( float pTextureAlphaScale )
{
    //std::cout << "setTextureAlphaScale " << pTextureAlphaScale << "\n";
    
    mTextureAlphaScale.m[0] = pTextureAlphaScale;
}

vis2::Array< BodySegment* >&
VisualBodyWing::bodySegments()
{
    return mSegments;
}
    
void
VisualBodyWing::initialize()
{
    if( mBodyWingObject != NULL ) return;
    
    //std::cout << "VisualBodyWing::initialize() begin\n";
    
    BodyVisualization& bodyVisualization = BodyVisualization::get();
    vis2::SceneObject* wingRootObject = bodyVisualization.mWingRootObject;
 
    try
    {
        mBodyWingObject = new vis2::SceneObject("WingObject");
        
        wingRootObject->addTransformChild( mBodyWingObject );
		wingRootObject->addDataChild( mBodyWingObject );
		wingRootObject->addVisualChild( mBodyWingObject );
        
        // prepara body wing line index buffers
        
        // prepare body wing line index buffer ( cross section version )
		vis2::Bufferui* crossLineIndexBuffer = new vis2::Bufferui( 1, 1 );
		vis2::VisBufferui* visCrossLineIndexBuffer = new vis2::VisBufferui( "WingCrossLineIndexBuffer", crossLineIndexBuffer );
		visCrossLineIndexBuffer->createGL( vis2::GLIndexBuffer, vis2::GLStaticDraw );
		mBodyWingObject->data()->add( visCrossLineIndexBuffer );
        
        // prepare body wing line index buffer ( long section version )
        vis2::Bufferui* longLineIndexBuffer = new vis2::Bufferui( 1, 1 );
		vis2::VisBufferui* visLongLineIndexBuffer = new vis2::VisBufferui( "WingLongLineIndexBuffer", longLineIndexBuffer );
		visLongLineIndexBuffer->createGL( vis2::GLIndexBuffer, vis2::GLStaticDraw );
		mBodyWingObject->data()->add( visLongLineIndexBuffer );
        
		// prepare body wing triangle index buffer
		vis2::Bufferui* triangleIndexBuffer = new vis2::Bufferui( 1, 1 );
		vis2::VisBufferui* visTriangleIndexBuffer = new vis2::VisBufferui( "WingTriangleIndexBuffer", triangleIndexBuffer );
		visTriangleIndexBuffer->createGL( vis2::GLIndexBuffer, vis2::GLStaticDraw );
		mBodyWingObject->data()->add( visTriangleIndexBuffer );
        
        // create color
		vis2::VisVector4f* visWingColor = new vis2::VisVector4f( "color", &mColor );
		mBodyWingObject->data()->add( visWingColor );
        
        // create texture color scale
		vis2::VisVector1f* visTextureColorScale = new vis2::VisVector1f( "textureColorScale", &mTextureColorScale );
		mBodyWingObject->data()->add( visTextureColorScale );
        
        // create texture alpha scale
		vis2::VisVector1f* visTextureAlphaScale = new vis2::VisVector1f( "textureAlphaScale", &mTextureAlphaScale );
		mBodyWingObject->data()->add( visTextureAlphaScale );
        
        // create body wing texture buffer
		vis2::Bufferf* textureBuffer = new vis2::Bufferf( 1, 2 );
		vis2::VisBufferf* visTextureBuffer = new vis2::VisBufferf( "WingTextureBuffer", textureBuffer );
		visTextureBuffer->createGL( vis2::GLArrayBuffer, vis2::GLStaticDraw );
		mBodyWingObject->data()->add( visTextureBuffer );
        
		// create body wing vertex buffer
		vis2::Bufferf* vertexBuffer = new vis2::Bufferf( 1, 3 );
		vis2::VisBufferf* visVertexBuffer = new vis2::VisBufferf( "WingVertexBuffer", vertexBuffer );
		visVertexBuffer->createGL( vis2::GLArrayBuffer, vis2::GLStaticDraw );
		mBodyWingObject->data()->add( visVertexBuffer );
        
        // assign data to renderer
		mBodyWingObject->visual()->assignData( (vis2::VisBuffer*)mBodyWingObject->data( "WingVertexBuffer" ), "vPosition" );
        mBodyWingObject->visual()->assignData( (vis2::VisBuffer*)mBodyWingObject->data( "WingTextureBuffer" ), "vTexCoords" );
        mBodyWingObject->visual()->assignData( mBodyWingObject->data("color"), "color");
        mBodyWingObject->visual()->assignData( mBodyWingObject->data("textureColorScale"), "textureColorScale");
        mBodyWingObject->visual()->assignData( mBodyWingObject->data("textureAlphaScale"), "textureAlphaScale");
    }
    catch(vis2::VisException& e)
    {
        std::cout << e << "\n";
    }
    
    // create spline surface
    int subdivisionCount = 8;
    vis2::Array<unsigned int> controlCount( 1, 1 );
	QVector< vis2::Vector3f > controls( controlCount[0] * controlCount[1] );    
    mWingSurface = new vis2::SplineSurface( controls, controlCount );
	mWingSurface->setSubdivisionCount( vis2::Array< unsigned int >( subdivisionCount, 1 ) );
	mWingSurface->setClosed( vis2::Array< bool >( false, false ) );
    vis2::BezierSurfaceAlg* surfaceAlg = new vis2::BezierSurfaceAlg();
    surfaceAlg->setTangentAlg( vis2::AutoBezierTangentMode );
    mWingSurface->setSplineAlg( surfaceAlg );
    
    //std::cout << "VisualBodyWing::initialize() end\n";
}

void
VisualBodyWing::update()
{
    //std::cout << "VisualBodyWing::update() begin\n";
    
    //retrieve visual body segments if they exist
    const QVector< BodySegment* >& bodySegments = BodySimulation::get().bodySegments();
    QVector< VisualBodySegment* > visualSegments = BodyVisualization::get().mVisualBodySegments;
    
    int segmentCount = bodySegments.size();
    int visualSegmentCount = visualSegments.size();
    int wingSegmentCount = mSegments.size();
    vis2::Array<int> wingSegmentIndices( wingSegmentCount );
    vis2::Array< VisualBodySegment* > wingVisualSegments( wingSegmentCount );
    
    //std::cout << "wing: segCount " << wingSegmentCount << " ";
    
    for(int sI=0; sI<wingSegmentCount; ++sI)
    {
        wingSegmentIndices.m[sI] = bodySegments.indexOf( mSegments.m[sI] );
        
        if( wingSegmentIndices.m[sI] == -1 || wingSegmentIndices.m[sI] >= visualSegmentCount )
        {
            mRenderable = false;
            return;
        }
        else
        {
            wingVisualSegments.m[sI] = visualSegments[ wingSegmentIndices.m[sI] ];
        }
        
        //std::cout << "seg " << sI << " " << mSegments.m[sI]->name().toStdString() << " ";
    }
    //std::cout << "\n";
    
    /////////////////////////
    // update wing surface //
    /////////////////////////
    
    int segmentPosCount;
    int maxSegmentPosCount = 0;
    for(int sI=0; sI<wingSegmentCount; ++sI )
    {
        segmentPosCount = wingVisualSegments.m[sI]->segmentPositions().size();
        if( maxSegmentPosCount < segmentPosCount ) maxSegmentPosCount = segmentPosCount;
    }
        
    if( maxSegmentPosCount == 0 )
    {
        mRenderable = false;
        return;
    }
    
    mRenderable = true;
    
    //std::cout << "maxSegmentPosCount " << maxSegmentPosCount << "\n";

    
    vis2::Array<unsigned int> controlCount( wingSegmentCount, maxSegmentPosCount );
    
    //std::cout << "old control count " << mWingSurface->controlCount() << " new control count " << controlCount << "\n";
    
    if( mWingSurface->controlCount() != controlCount )
    {
        delete mWingSurface;
        
        int subdivisionCount = 8;
        QVector< vis2::Vector3f > controls( controlCount[0] * controlCount[1] );
        mWingSurface = new vis2::SplineSurface( controls, controlCount );
        mWingSurface->setSubdivisionCount( vis2::Array< unsigned int >( subdivisionCount, 1 ) );
        mWingSurface->setClosed( vis2::Array< bool >( false, false ) );
        
        vis2::BezierSurfaceAlg* surfaceAlg = new vis2::BezierSurfaceAlg();
        surfaceAlg->setTangentAlg( vis2::AutoBezierTangentMode );
        mWingSurface->setSplineAlg( surfaceAlg );
    }
    
    QVector< vis2::Vector3f >& controls = mWingSurface->controls();
    
    
    for(int sI=0, cI=0, pI=0; sI<wingSegmentCount; ++sI)
    {
        const QVector< vis2::Vector3f >& segmentPositions = wingVisualSegments.m[sI]->segmentPositions();
        int segmentPosCount = segmentPositions.size();
        
        for(pI=0; pI<segmentPosCount; ++pI, ++cI)
        {
            controls[cI] = segmentPositions[pI];
        }
        for(; pI<maxSegmentPosCount; ++pI, ++cI)
        {
            controls[cI] = controls[pI - 1];
        }
    }
    
    mWingSurface->update();
    
    ////////////////////
    // update buffers //
    ////////////////////
    
    vis2::VisBufferf* visVertexBuffer = static_cast< vis2::VisBufferf* >( mBodyWingObject->data( "WingVertexBuffer" ) );
    vis2::VisBufferf* visTextureBuffer = static_cast< vis2::VisBufferf* >( mBodyWingObject->data( "WingTextureBuffer") );
    vis2::VisBufferui* visCrossLineIndexBuffer = static_cast< vis2::VisBufferui* >( mBodyWingObject->data( "WingCrossLineIndexBuffer" ) );
    vis2::VisBufferui* visLongLineIndexBuffer = static_cast< vis2::VisBufferui* >( mBodyWingObject->data( "WingLongLineIndexBuffer" ) );
    vis2::VisBufferui* visTriangleIndexBuffer = static_cast< vis2::VisBufferui* >( mBodyWingObject->data( "WingTriangleIndexBuffer" ) );
    
    vis2::Bufferf* vertexBuffer = visVertexBuffer->buffer();
    vis2::Bufferf* textureBuffer = visTextureBuffer->buffer();
    vis2::Bufferui* crossLineIndexBuffer = visCrossLineIndexBuffer->buffer();
    vis2::Bufferui* longLineIndexBuffer = visLongLineIndexBuffer->buffer();
    vis2::Bufferui* triangleIndexBuffer = visTriangleIndexBuffer->buffer();
    
    vis2::Array<unsigned int> vertexCount = mWingSurface->vertexCount();
    QVector< vis2::Vector3f >& vertices = mWingSurface->vertices();
    
    int textureBufferCount = vertexCount.m[0] * vertexCount.m[1];
    
    //std::cout << "texture buffer old " << textureBuffer->valueCount() << " new " << textureBufferCount << "\n";
    
    if( textureBuffer->valueCount() != textureBufferCount )
    {
        textureBuffer = new vis2::Bufferf( textureBufferCount, 2 );
        
        vis2::Vector2f texturePosIncr;
        //        vis2::Vector2f texturePos = mTextureStartPos;
        //
        //        texturePosIncr.x = mTextureStartPos.x + (mTextureEndPos.x - mTextureStartPos.x) / static_cast<float>( vertexCount.m[0] - 2 );
        //        texturePosIncr.y = mTextureStartPos.y + (mTextureEndPos.y - mTextureStartPos.y) / static_cast<float>( vertexCount.m[1] - 1 );
        
        vis2::Vector2f texturePos = mTextureOffset;
//        texturePosIncr.x = mTextureScale.x / static_cast<float>( vertexCount.m[0] - 2 );
//        texturePosIncr.y = mTextureScale.y / static_cast<float>( vertexCount.m[1] - 1 );
        texturePosIncr.x = mTextureScale.x;
        texturePosIncr.y = mTextureScale.y;
        
        for(unsigned int r=0, vI=0, tI=0; r<vertexCount[0]; ++r)
        {
            texturePos.y = mTextureOffset.y;
            
            for(unsigned int c=0; c<vertexCount[1]; ++c, vI += 1, tI += 2)
            {
                textureBuffer->m[tI] = texturePos.x;
                textureBuffer->m[tI + 1] = texturePos.y;
                
                //std::cout << "r " << r << " c " << c << " texPos " << texturePos << "\n";
                
                texturePos.y += texturePosIncr.y;
            }
            
            texturePos.x += texturePosIncr.x;
        }
        
        visTextureBuffer->reset( textureBuffer );
    }
    else if( mTextureCoordChange == true )
    {
        vis2::Vector2f texturePosIncr;
        //        vis2::Vector2f texturePos = mTextureStartPos;
        //
        //        texturePosIncr.x = mTextureStartPos.x + (mTextureEndPos.x - mTextureStartPos.x) / static_cast<float>( vertexCount.m[0] - 2 );
        //        texturePosIncr.y = mTextureStartPos.y + (mTextureEndPos.y - mTextureStartPos.y) / static_cast<float>( vertexCount.m[1] - 1 );
        
        vis2::Vector2f texturePos = mTextureOffset;
//        texturePosIncr.x = mTextureScale.x / static_cast<float>( vertexCount.m[0] - 2 );
//        texturePosIncr.y = mTextureScale.y / static_cast<float>( vertexCount.m[1] - 1 );
        texturePosIncr.x = mTextureScale.x;
        texturePosIncr.y = mTextureScale.y;
        
        //std::cout << "texturePosIncr " << texturePosIncr << "\n";
        
        for(unsigned int r=0, vI=0, tI=0; r<vertexCount[0]; ++r)
        {
            texturePos.y = mTextureOffset.y;
            
            for(unsigned int c=0; c<vertexCount[1]; ++c, vI += 1, tI += 2)
            {
                textureBuffer->m[tI] = texturePos.x;
                textureBuffer->m[tI + 1] = texturePos.y;
                
                //std::cout << "r " << r << " c " << c << " texPos " << texturePos << "\n";
                
                texturePos.y += texturePosIncr.y;
            }
            
            texturePos.x += texturePosIncr.x;
        }
        
        visTextureBuffer->setChanged();
        mTextureCoordChange = false;
    }
    
    
    // create cross line index buffer
    unsigned int crossLineCount = ( vertexCount[0] - 1 ) * ( vertexCount[1] );
    
    //std::cout << "cross line index buffer old " << crossLineIndexBuffer->valueCount() << " new " << crossLineCount << "\n";
    
    if( crossLineIndexBuffer->valueCount() != crossLineCount )
    {
        crossLineIndexBuffer = new vis2::Bufferui( crossLineCount, 2 );
        
        for(unsigned int r=0, vI=0, fI=0, fII=0; r<vertexCount[0] - 1; ++r)
        {
            for(unsigned int c=0; c<vertexCount[1]; ++c, vI += 1, fI += 1, fII += 2)
            {
                crossLineIndexBuffer->m[fII] = vI;
                crossLineIndexBuffer->m[fII + 1] = vI + vertexCount[1];
            }
            
            //++vI;
        }
        
        visCrossLineIndexBuffer->reset( crossLineIndexBuffer );
    }
    
    // create long line index buffer
    unsigned int longLineCount = ( vertexCount[0] ) * ( vertexCount[1] - 1 );
    
    //std::cout << "long line index buffer old " << longLineIndexBuffer->valueCount() << " new " << longLineCount << "\n";
    
    if( longLineIndexBuffer->valueCount() != longLineCount )
    {
        longLineIndexBuffer = new vis2::Bufferui( longLineCount, 2 );
        
        for(unsigned int r=0, vI=0, fI=0, fII=0; r<vertexCount[0]; ++r)
        {
            for(unsigned int c=0; c<vertexCount[1] - 1; ++c, vI += 1, fI += 1, fII += 2)
            {
                longLineIndexBuffer->m[fII] = vI;
                longLineIndexBuffer->m[fII + 1] = vI + 1;
            }
            
            ++vI;
        }
        
        visLongLineIndexBuffer->reset( longLineIndexBuffer );
    }
    
    // create vertex index buffer
    unsigned int triangleCount = ( vertexCount[0] - 1 ) * ( vertexCount[1] - 1 ) * 2;
    
    //std::cout << "triangle index buffer old " << triangleIndexBuffer->valueCount() << " new " << triangleCount << "\n";
    
    if( triangleIndexBuffer->valueCount() != triangleCount )
    {
        triangleIndexBuffer = new vis2::Bufferui( triangleCount, 3 );
        
        for(unsigned int r=0, vI=0, fI=0, fII=0; r<vertexCount[0] - 1; ++r)
        {
            for(unsigned int c=0; c<vertexCount[1] - 1; ++c, vI += 1, fI += 1, fII += 6)
            {
                triangleIndexBuffer->m[fII] = vI;
                triangleIndexBuffer->m[fII + 1] = vI + 1;
                triangleIndexBuffer->m[fII + 2] = vI + 1 + vertexCount[1];
                
                triangleIndexBuffer->m[fII + 3] = vI;
                triangleIndexBuffer->m[fII + 4] = vI + 1 + vertexCount[1];
                triangleIndexBuffer->m[fII + 5] = vI + vertexCount[1];
            }
            
            ++vI;
        }
        
        visTriangleIndexBuffer->reset( triangleIndexBuffer );
    }
    
    int vertexBufferCount = vertexCount.m[0] * vertexCount.m[1];
    
    if( vertexBuffer->valueCount() != vertexBufferCount )
    {
        vertexBuffer = new vis2::Bufferf( vertexBufferCount, 3 );
        visVertexBuffer->reset( vertexBuffer );
    }
    
    for(unsigned int r=0, vI=0, vII=0; r<vertexCount[0]; ++r)
    {
        for(unsigned int c=0; c<vertexCount[1]; ++c, vI += 1, vII += 3)
        {
            vertexBuffer->m[vII] = vertices[vI].x;
            vertexBuffer->m[vII + 1] = vertices[vI].y;
            vertexBuffer->m[vII + 2] = vertices[vI].z;
        }
    }
    
    visVertexBuffer->setChanged();
    
    //std::cout << "VisualBodyWing::update() end\n";
}

#pragma mark VisualSkeleton Implementation

VisualSkeleton::VisualSkeleton( Skeleton* pSkeleton )
: mSkeleton( pSkeleton )
, mSkeletonObject(NULL)
{}

VisualSkeleton::~VisualSkeleton()
{
    if(mSkeletonObject != NULL) delete mSkeletonObject;
}
	
void
VisualSkeleton::initialize()
{
	if( mSkeletonObject != NULL ) return;
    
	//std::cout << "VisualBodySegment::initialize() begin\n";
    
	BodyVisualization& bodyVisualization = BodyVisualization::get();
	
	vis2::SceneObject* skelRootObject = bodyVisualization.mSkeletonRootObject;
	
	if( skelRootObject == NULL ) return;
	
	try
	{
		mSkeletonObject = new vis2::SceneObject( base::String("Skeleton%1").arg(mSkeleton->mId) );
		
		skelRootObject->addTransformChild( mSkeletonObject );
		skelRootObject->addDataChild( mSkeletonObject );
		skelRootObject->addVisualChild( mSkeletonObject );
        
        // prepare vertex buffer
        vis2::Bufferf* vertexBuffer = new vis2::Bufferf( 15, 3 ); // v0: torso, v1: neck, v2: head, v3: lshoulder, v4: lelbow, v5: lhand, v6: rshoulder, v7: relbow, v8: rhand, v9: lhip, v10: lknee, v11: lfoot, v12: rhip, v13: rknee, v14: rfoot
        vis2::VisBufferf* visVertexBuffer = new vis2::VisBufferf( "SkeletonVertexBuffer", vertexBuffer );
        visVertexBuffer->createGL( vis2::GLArrayBuffer, vis2::GLStaticDraw );
		mSkeletonObject->data()->add( visVertexBuffer );
        
		// prepare index buffer
		vis2::Bufferui* indexBuffer = new vis2::Bufferui( 30, 1 );
        indexBuffer->m[0] = 1; // neck
        indexBuffer->m[1] = 2; // head
        indexBuffer->m[2] = 0; // torso
        indexBuffer->m[3] = 3; // lshoulder
        indexBuffer->m[4] = 3; // lshoulder
        indexBuffer->m[5] = 4; // lelbow
        indexBuffer->m[6] = 4; // lelbow
        indexBuffer->m[7] = 5; // lhand
        indexBuffer->m[8] = 0; // torso
        indexBuffer->m[9] = 6; // rshoulder
        indexBuffer->m[10] = 6; // rshoulder
        indexBuffer->m[11] = 7; // relbow
        indexBuffer->m[12] = 7; // relbow
        indexBuffer->m[13] = 8; // rhand
        indexBuffer->m[14] = 0; // torso
        indexBuffer->m[15] = 9; // lhip
        indexBuffer->m[16] = 9; // lhip
        indexBuffer->m[17] = 10; // lknee
        indexBuffer->m[18] = 10; // lknee
        indexBuffer->m[19] = 11; // lfoot
        indexBuffer->m[20] = 0; // torso
        indexBuffer->m[21] = 12; // rhip
        indexBuffer->m[22] = 12; // rhip
        indexBuffer->m[23] = 13; // rknee
        indexBuffer->m[24] = 13; // rknee
        indexBuffer->m[25] = 14; // rfoot
        indexBuffer->m[26] = 3; // lshoulder
        indexBuffer->m[27] = 6; // rshoulder
        indexBuffer->m[28] = 9; // lhip
        indexBuffer->m[29] = 12; // rhip
        
		vis2::VisBufferui* visIndexBuffer = new vis2::VisBufferui( "SkeletonIndexBuffer", indexBuffer );
		visIndexBuffer->createGL( vis2::GLIndexBuffer, vis2::GLStaticDraw );
		mSkeletonObject->data()->add( visIndexBuffer );
		
		mSkeletonObject->visual()->assignData( (vis2::VisBuffer*)mSkeletonObject->data( "SkeletonVertexBuffer" ), "vPosition" );
        mSkeletonObject->visual()->assignData( (vis2::VisBuffer*)mSkeletonObject->data( "SkeletonIndexBuffer" ), vis2::LineDrawType );
	}
	catch( vis2::VisException& e )
	{
		std::cout << e << "\n";
	}
}

void
VisualSkeleton::update()
{
    //std::cout << "VisualSkeleton::update() begin\n";
    
    try
	{
        if( mSkeletonObject == NULL )
        {
            initialize();
            return;
        }
        
        if( mSkeleton->mActive == false ) return;
        
        // update vertex bufffer
		vis2::VisBufferf* visVertexBuffer = static_cast< vis2::VisBufferf* >( mSkeletonObject->data( "SkeletonVertexBuffer" ) );
		vis2::Bufferf* vertexBuffer = visVertexBuffer->buffer();
		
		int dataIndex=0;
        const vis2::Vector3f& torsoPos = mSkeleton->mTorso.position();
        const vis2::Vector3f& neckPos = mSkeleton->mNeck.position();
        const vis2::Vector3f& headPos = mSkeleton->mHead.position();
        const vis2::Vector3f& lshoulderPos = mSkeleton->mLeftShoulder.position();
		const vis2::Vector3f& lelbowPos = mSkeleton->mLeftElbow.position();
        const vis2::Vector3f& lhandPos = mSkeleton->mLeftHand.position();
        const vis2::Vector3f& rshoulderPos = mSkeleton->mRightShoulder.position();
		const vis2::Vector3f& relbowPos = mSkeleton->mRightElbow.position();
        const vis2::Vector3f& rhandPos = mSkeleton->mRightHand.position();
        const vis2::Vector3f& lhipPos = mSkeleton->mLeftHip.position();
        const vis2::Vector3f& lkneePos = mSkeleton->mLeftKnee.position();
        const vis2::Vector3f& lfootPos = mSkeleton->mLeftFoot.position();
        const vis2::Vector3f& rhipPos = mSkeleton->mRightHip.position();
        const vis2::Vector3f& rkneePos = mSkeleton->mRightKnee.position();
        const vis2::Vector3f& rfootPos = mSkeleton->mRightFoot.position();
        
//        std::cout << "torso " << torsoPos << "\n";
//        std::cout << "neck " << neckPos << "\n";
//        std::cout << "head " << headPos << "\n";
//        std::cout << "lshoulder " << lshoulderPos << "\n";
//        std::cout << "lelbow " << lelbowPos << "\n";
//        std::cout << "lhand " << lhandPos << "\n";
//        std::cout << "rshoulder " << rshoulderPos << "\n";
//        std::cout << "relbow " << relbowPos << "\n";
//        std::cout << "rhand " << rhandPos << "\n";
//        std::cout << "lhip " << lhipPos << "\n";
//        std::cout << "lknee " << lkneePos << "\n";
//        std::cout << "lfoot " << lfootPos << "\n";
//        std::cout << "rhip " << rhipPos << "\n";
//        std::cout << "rknee " << rkneePos << "\n";
//        std::cout << "rfoot " << rfootPos << "\n";
        
        vertexBuffer->m[dataIndex++] = torsoPos.m[0];
        vertexBuffer->m[dataIndex++] = torsoPos.m[1];
        vertexBuffer->m[dataIndex++] = torsoPos.m[2];
        vertexBuffer->m[dataIndex++] = neckPos.m[0];
        vertexBuffer->m[dataIndex++] = neckPos.m[1];
        vertexBuffer->m[dataIndex++] = neckPos.m[2];
        vertexBuffer->m[dataIndex++] = headPos.m[0];
        vertexBuffer->m[dataIndex++] = headPos.m[1];
        vertexBuffer->m[dataIndex++] = headPos.m[2];
        vertexBuffer->m[dataIndex++] = lshoulderPos.m[0];
        vertexBuffer->m[dataIndex++] = lshoulderPos.m[1];
        vertexBuffer->m[dataIndex++] = lshoulderPos.m[2];
        vertexBuffer->m[dataIndex++] = lelbowPos.m[0];
        vertexBuffer->m[dataIndex++] = lelbowPos.m[1];
        vertexBuffer->m[dataIndex++] = lelbowPos.m[2];
        vertexBuffer->m[dataIndex++] = lhandPos.m[0];
        vertexBuffer->m[dataIndex++] = lhandPos.m[1];
        vertexBuffer->m[dataIndex++] = lhandPos.m[2];
        vertexBuffer->m[dataIndex++] = rshoulderPos.m[0];
        vertexBuffer->m[dataIndex++] = rshoulderPos.m[1];
        vertexBuffer->m[dataIndex++] = rshoulderPos.m[2];
        vertexBuffer->m[dataIndex++] = relbowPos.m[0];
        vertexBuffer->m[dataIndex++] = relbowPos.m[1];
        vertexBuffer->m[dataIndex++] = relbowPos.m[2];
        vertexBuffer->m[dataIndex++] = rhandPos.m[0];
        vertexBuffer->m[dataIndex++] = rhandPos.m[1];
        vertexBuffer->m[dataIndex++] = rhandPos.m[2];
        vertexBuffer->m[dataIndex++] = lhipPos.m[0];
        vertexBuffer->m[dataIndex++] = lhipPos.m[1];
        vertexBuffer->m[dataIndex++] = lhipPos.m[2];
        vertexBuffer->m[dataIndex++] = lkneePos.m[0];
        vertexBuffer->m[dataIndex++] = lkneePos.m[1];
        vertexBuffer->m[dataIndex++] = lkneePos.m[2];
        vertexBuffer->m[dataIndex++] = lfootPos.m[0];
        vertexBuffer->m[dataIndex++] = lfootPos.m[1];
        vertexBuffer->m[dataIndex++] = lfootPos.m[2];
        vertexBuffer->m[dataIndex++] = rhipPos.m[0];
        vertexBuffer->m[dataIndex++] = rhipPos.m[1];
        vertexBuffer->m[dataIndex++] = rhipPos.m[2];
        vertexBuffer->m[dataIndex++] = rkneePos.m[0];
        vertexBuffer->m[dataIndex++] = rkneePos.m[1];
        vertexBuffer->m[dataIndex++] = rkneePos.m[2];
        vertexBuffer->m[dataIndex++] = rfootPos.m[0];
        vertexBuffer->m[dataIndex++] = rfootPos.m[1];
        vertexBuffer->m[dataIndex++] = rfootPos.m[2];

		visVertexBuffer->setChanged();
	}
	catch( vis2::VisException& e )
	{
		std::cout << e << "\n";
	}
    
    //std::cout << "VisualSkeleton::update() end\n";
}

#pragma mark VisualBoundary Implementation

VisualBoundary::VisualBoundary( Boundary* pBoundary )
: mBoundary( pBoundary )
, mVisualCollisionBoundary(NULL)
, mVisualRepulsionBoundary(NULL)
, mVisualCollisionRegion(NULL)
, mRegionVisibility(false)
, mRegionColor(0.0, 0.0, 0.0, 1.0)
{}

VisualBoundary::~VisualBoundary()
{
    if(mVisualCollisionBoundary != NULL) delete mVisualCollisionBoundary;
    if(mVisualRepulsionBoundary != NULL) delete mVisualRepulsionBoundary;
    if(mVisualCollisionRegion != NULL) delete mVisualCollisionRegion;
}

Boundary*
VisualBoundary::boundary()
{
    return mBoundary;
}

void
VisualBoundary::setRegionColor( const vis2::Vector4f& pColor )
{
    mRegionColor = pColor;
}

bool
VisualBoundary::regionVisibility() const
{
    return mRegionVisibility;
}

void
VisualBoundary::setRegionVisibility( bool pRegionVisibility )
{
    mRegionVisibility = pRegionVisibility;
}

void
VisualBoundary::initialize()
{
    //std::cout << "VisualBoundary::initialize() begin\n";
    BodyVisualization& bodyVisualization = BodyVisualization::get();
    vis2::SceneObject* boundaryRootObject = bodyVisualization.mBoundaryRootObject;
    if( boundaryRootObject == NULL ) return;
    
    // initialize collision boundary
	if( mVisualCollisionBoundary == NULL )
    {
        try
        {
            mVisualCollisionBoundary = new vis2::SceneObject( "collisionBoundary" );
            
            boundaryRootObject->addTransformChild( mVisualCollisionBoundary );
            boundaryRootObject->addDataChild( mVisualCollisionBoundary );
            boundaryRootObject->addVisualChild( mVisualCollisionBoundary );
            
            // prepare vertex buffer
            vis2::Bufferf* vertexBuffer = new vis2::Bufferf( 4, 3 );
            vis2::VisBufferf* visVertexBuffer = new vis2::VisBufferf( "CollisionBoundaryVertexBuffer", vertexBuffer );
            visVertexBuffer->createGL( vis2::GLArrayBuffer, vis2::GLStaticDraw );
            mVisualCollisionBoundary->data()->add( visVertexBuffer );
            
            // prepare index buffer
            vis2::Bufferui* indexBuffer = new vis2::Bufferui( 8, 1 );
            indexBuffer->m[0] = 0;
            indexBuffer->m[1] = 1;
            indexBuffer->m[2] = 1;
            indexBuffer->m[3] = 2;
            indexBuffer->m[4] = 2;
            indexBuffer->m[5] = 3;
            indexBuffer->m[6] = 3;
            indexBuffer->m[7] = 0;
            
            vis2::VisBufferui* visIndexBuffer = new vis2::VisBufferui( "CollisionBoundaryIndexBuffer", indexBuffer );
            visIndexBuffer->createGL( vis2::GLIndexBuffer, vis2::GLStaticDraw );
            mVisualCollisionBoundary->data()->add( visIndexBuffer );
            
            mVisualCollisionBoundary->visual()->assignData( boundaryRootObject->data("collisionColor"), "color");
            mVisualCollisionBoundary->visual()->assignData( (vis2::VisBuffer*)mVisualCollisionBoundary->data( "CollisionBoundaryVertexBuffer" ), "vPosition" );
            mVisualCollisionBoundary->visual()->assignData( (vis2::VisBuffer*)mVisualCollisionBoundary->data( "CollisionBoundaryIndexBuffer" ), vis2::LineDrawType );
        }
        catch( vis2::VisException& e )
        {
            std::cout << e << "\n";
        }
    }
    
    // initialize repulsion boundary
	if( mVisualRepulsionBoundary == NULL )
    {
        try
        {
            mVisualRepulsionBoundary = new vis2::SceneObject( "repulsionBoundary" );
            
            boundaryRootObject->addTransformChild( mVisualRepulsionBoundary );
            boundaryRootObject->addDataChild( mVisualRepulsionBoundary );
            boundaryRootObject->addVisualChild( mVisualRepulsionBoundary );
            
            // prepare vertex buffer
            vis2::Bufferf* vertexBuffer = new vis2::Bufferf( 4, 3 );
            vis2::VisBufferf* visVertexBuffer = new vis2::VisBufferf( "RepulsionBoundaryVertexBuffer", vertexBuffer );
            visVertexBuffer->createGL( vis2::GLArrayBuffer, vis2::GLStaticDraw );
            mVisualRepulsionBoundary->data()->add( visVertexBuffer );
            
            // prepare index buffer
            vis2::Bufferui* indexBuffer = new vis2::Bufferui( 8, 1 );
            indexBuffer->m[0] = 0;
            indexBuffer->m[1] = 1;
            indexBuffer->m[2] = 1;
            indexBuffer->m[3] = 2;
            indexBuffer->m[4] = 2;
            indexBuffer->m[5] = 3;
            indexBuffer->m[6] = 3;
            indexBuffer->m[7] = 0;
            
            vis2::VisBufferui* visIndexBuffer = new vis2::VisBufferui( "RepulsionBoundaryIndexBuffer", indexBuffer );
            visIndexBuffer->createGL( vis2::GLIndexBuffer, vis2::GLStaticDraw );
            mVisualRepulsionBoundary->data()->add( visIndexBuffer );
            
            mVisualRepulsionBoundary->visual()->assignData( boundaryRootObject->data("repulsionColor"), "color");
            mVisualRepulsionBoundary->visual()->assignData( (vis2::VisBuffer*)mVisualRepulsionBoundary->data( "RepulsionBoundaryVertexBuffer" ), "vPosition" );
            mVisualRepulsionBoundary->visual()->assignData( (vis2::VisBuffer*)mVisualRepulsionBoundary->data( "RepulsionBoundaryIndexBuffer" ), vis2::LineDrawType );
        }
        catch( vis2::VisException& e )
        {
            std::cout << e << "\n";
        }
    }
    
    // initialize collision region
	if( mVisualCollisionRegion == NULL )
    {
        try
        {
            mVisualCollisionRegion = new vis2::SceneObject( "collisionRegion" );
            
            boundaryRootObject->addTransformChild( mVisualCollisionRegion );
            boundaryRootObject->addDataChild( mVisualCollisionRegion );
            boundaryRootObject->addVisualChild( mVisualCollisionRegion );
            
            vis2::PolyLine& collisionContour = const_cast<vis2::PolyLine&>( mBoundary->collisionContour() );
            vis2::Mesh* regionMesh = new vis2::Mesh();
            vis2::GeomTools::get().createMesh(collisionContour, *regionMesh, vis2::WINDING_ODD);
            
            mRegionMesh = new vis2::VisMesh( "regionMesh", regionMesh );
            mRegionMesh->createGL(vis2::GLDynamicDraw);

            mVisualCollisionRegion->data()->add( mRegionMesh );
            mVisualCollisionRegion->data()->add( new vis2::VisVector4f( "regionColor", &mRegionColor ) );

            mVisualCollisionRegion->visual()->assignData( mVisualCollisionRegion->data("regionColor"), "color");
            mVisualCollisionRegion->visual()->assignData( (vis2::VisMesh*)mVisualCollisionRegion->data("regionMesh"), "vPosition", vis2::TriangleDrawType );
        }
        catch( vis2::VisException& e )
        {
            std::cout << e << "\n";
        }
    }
}

void
VisualBoundary::update()
{
    //std::cout << "VisualBoundary " << mBoundary->name().toStdString() <<  " ::update() begin\n";
    
    if( mVisualCollisionBoundary == NULL || mVisualRepulsionBoundary == NULL || mVisualCollisionRegion == NULL )
    {
        initialize();
        
        //std::cout << "initialize boundary " << mBoundary->name().toStdString() << "\n";
        
        return;
    }
    
    // update collision boundary
    try
	{
        // update vertex bufffer
		vis2::VisBufferf* visVertexBuffer = static_cast< vis2::VisBufferf* >( mVisualCollisionBoundary->data( "CollisionBoundaryVertexBuffer" ) );
		vis2::Bufferf* vertexBuffer = visVertexBuffer->buffer();
        const QVector< vis2::Vector3f >& collisionBoundaryVertices = mBoundary->collisionContour().vertices();
        const vis2::Vector2f& boundaryDepth = mBoundary->depth();
        
        int vertexCount = collisionBoundaryVertices.size();
        
        if( vertexBuffer->valueCount() != vertexCount * 2)
        {
            vertexBuffer = new vis2::Bufferf( vertexCount * 2, 3 );
            visVertexBuffer->reset( vertexBuffer );
        }
        
        vis2::VisBufferui* visIndexBuffer = static_cast< vis2::VisBufferui* >( mVisualCollisionBoundary->data( "CollisionBoundaryIndexBuffer" ) );
        vis2::Bufferui* indexBuffer = visIndexBuffer->buffer();
        
        if( indexBuffer->valueCount() != vertexCount * 6 )
        {
            int indexCount = vertexCount * 6;
            
            vis2::Bufferui* indexBuffer = new vis2::Bufferui( indexCount, 1 );
            
            // front edges
            for(int vI=0, i=0; vI<vertexCount - 1; ++vI, i += 2)
            {
                indexBuffer->m[i] = vI;
                indexBuffer->m[i+1] = vI+1;
            }
            indexBuffer->m[vertexCount * 2 - 2] = vertexCount-1;
            indexBuffer->m[vertexCount * 2 - 1] = 0;
            
            // back edges
            for(int vI=vertexCount, i=vertexCount*2; vI<2*vertexCount - 1; ++vI, i += 2)
            {
                indexBuffer->m[i] = vI;
                indexBuffer->m[i+1] = vI+1;
            }
            indexBuffer->m[vertexCount * 4 - 2] = vertexCount * 2 - 1;
            indexBuffer->m[vertexCount * 4 - 1] = vertexCount;
            
            // side edges
            for(int vI=0, i=vertexCount*4; vI<vertexCount; ++vI, i += 2)
            {
                indexBuffer->m[i] = vI;
                indexBuffer->m[i+1] = vI+vertexCount;
            }
            
            visIndexBuffer->reset( indexBuffer );
        }
        
        // front vertices
        for(int vI=0, dataIndex=0; vI<vertexCount; ++vI)
        {
            const vis2::Vector3f& collisionBoundaryVertex = collisionBoundaryVertices[vI];
            vertexBuffer->m[dataIndex++] = collisionBoundaryVertex.x;
            vertexBuffer->m[dataIndex++] = collisionBoundaryVertex.y;
            vertexBuffer->m[dataIndex++] = collisionBoundaryVertex.z + boundaryDepth.m[0];
        }
        
        // back vertices
        for(int vI=0, dataIndex=vertexCount*3; vI<vertexCount; ++vI)
        {
            const vis2::Vector3f& collisionBoundaryVertex = collisionBoundaryVertices[vI];
            vertexBuffer->m[dataIndex++] = collisionBoundaryVertex.x;
            vertexBuffer->m[dataIndex++] = collisionBoundaryVertex.y;
            vertexBuffer->m[dataIndex++] = collisionBoundaryVertex.z + boundaryDepth.m[1];
        }
        
		visVertexBuffer->setChanged();
	}
	catch( vis2::VisException& e )
	{
		std::cout << e << "\n";
	}
    
    // update repulsion boundary
    float repulsionDistance = mBoundary->repulsionDistance();
    if( repulsionDistance >= 0.0 )
    {
        try
        {
            // update vertex bufffer
            vis2::VisBufferf* visVertexBuffer = static_cast< vis2::VisBufferf* >( mVisualRepulsionBoundary->data( "RepulsionBoundaryVertexBuffer" ) );
            vis2::Bufferf* vertexBuffer = visVertexBuffer->buffer();
            const QVector< vis2::Vector3f >& repulsionBoundaryVertices = mBoundary->repulsionContour().vertices();
            const vis2::Vector2f& boundaryDepth = mBoundary->depth();
            
            int vertexCount = repulsionBoundaryVertices.size();
            
            if( vertexBuffer->valueCount() != vertexCount * 2 )
            {
                vertexBuffer = new vis2::Bufferf( vertexCount * 2, 3 );
                visVertexBuffer->reset( vertexBuffer );
            }
            
            
            vis2::VisBufferui* visIndexBuffer = static_cast< vis2::VisBufferui* >( mVisualRepulsionBoundary->data( "RepulsionBoundaryIndexBuffer" ) );
            vis2::Bufferui* indexBuffer = visIndexBuffer->buffer();
            
            if( indexBuffer->valueCount() != vertexCount * 6 )
            {
                int indexCount = vertexCount * 6;
                
                vis2::Bufferui* indexBuffer = new vis2::Bufferui( indexCount, 1 );
                
                // front edges
                for(int vI=0, i=0; vI<vertexCount - 1; ++vI, i += 2)
                {
                    indexBuffer->m[i] = vI;
                    indexBuffer->m[i+1] = vI+1;
                }
                indexBuffer->m[vertexCount * 2 - 2] = vertexCount-1;
                indexBuffer->m[vertexCount * 2 - 1] = 0;

                // back edges
                for(int vI=vertexCount, i=vertexCount*2; vI<2*vertexCount - 1; ++vI, i += 2)
                {
                    indexBuffer->m[i] = vI;
                    indexBuffer->m[i+1] = vI+1;
                }
                indexBuffer->m[vertexCount * 4 - 2] = vertexCount * 2 -1;
                indexBuffer->m[vertexCount * 4 - 1] = vertexCount;
                
                // side edges
                for(int vI=0, i=vertexCount*4; vI<vertexCount; ++vI, i += 2)
                {
                    indexBuffer->m[i] = vI;
                    indexBuffer->m[i+1] = vI+vertexCount;
                }
                
                visIndexBuffer->reset( indexBuffer );
            }
            

            // front vertices
            for(int vI=0, dataIndex=0; vI<vertexCount; ++vI)
            {
                const vis2::Vector3f& repulsionBoundaryVertex =  repulsionBoundaryVertices[vI];
                vertexBuffer->m[dataIndex++] = repulsionBoundaryVertex.x;
                vertexBuffer->m[dataIndex++] = repulsionBoundaryVertex.y;
                vertexBuffer->m[dataIndex++] = repulsionBoundaryVertex.z + boundaryDepth.m[0] + repulsionDistance;
            }
            
            // back vertices
            for(int vI=0, dataIndex=vertexCount*3; vI<vertexCount; ++vI)
            {
                const vis2::Vector3f& repulsionBoundaryVertex =  repulsionBoundaryVertices[vI];
                vertexBuffer->m[dataIndex++] = repulsionBoundaryVertex.x;
                vertexBuffer->m[dataIndex++] = repulsionBoundaryVertex.y;
                vertexBuffer->m[dataIndex++] = repulsionBoundaryVertex.z + boundaryDepth.m[1] - repulsionDistance;
            }
            
            visVertexBuffer->setChanged();
        }
        catch( vis2::VisException& e )
        {
            std::cout << e << "\n";
        }
    }
    
    // update boundary region
    if( mRegionVisibility ==true )
    {
        try
        {
            //std::cout << "update " << mBoundary->name().toStdString() << "\n";
            
            const vis2::Vector2f& boundaryDepth = mBoundary->depth();
            mRegionContour = const_cast<vis2::PolyLine&>( mBoundary->collisionContour() );

            QVector< vis2::Vector3f >& regionVertices = mRegionContour.vertices();
            int vertexCount = regionVertices.size();
            
            for(int vI=0; vI<vertexCount; ++vI)
            {
                regionVertices[vI].z = boundaryDepth.m[0];
            }
            
            vis2::Mesh* regionMesh = mRegionMesh->mesh();
            
            vis2::GeomTools::get().createMesh(mRegionContour, *regionMesh, vis2::WINDING_ODD);
            
            mRegionMesh->reset( regionMesh );
        }
        catch( vis2::VisException& e )
        {
            std::cout << e << "\n";
        }
    }
    
    //std::cout << "VisualBoundary::update() end\n";
}

#pragma mark VisualCollisionContour Implementation

VisualCollisionContour::VisualCollisionContour( vis2::PolyLine* pCollisionContour )
: mCollisionContour( pCollisionContour )
, mCollisionContourObject(NULL)
{}

VisualCollisionContour::~VisualCollisionContour()
{
    if(mCollisionContourObject != NULL) delete mCollisionContourObject;
}

void
VisualCollisionContour::initialize()
{
	if( mCollisionContourObject != NULL ) return;
    
	//std::cout << "VisualCollisionContour::initialize() begin\n";
    
	BodyVisualization& bodyVisualization = BodyVisualization::get();
	
	vis2::SceneObject* collisionContourRootObject = bodyVisualization.mCollisionContourRootObject;
	
	if( collisionContourRootObject == NULL ) return;
	
	try
	{
		mCollisionContourObject = new vis2::SceneObject( "collisionContour" );
		
		collisionContourRootObject->addTransformChild( mCollisionContourObject );
		collisionContourRootObject->addDataChild( mCollisionContourObject );
		collisionContourRootObject->addVisualChild( mCollisionContourObject );
        
        // prepare vertex buffer
        vis2::Bufferf* vertexBuffer = new vis2::Bufferf( 4, 3 ); 
        vis2::VisBufferf* visVertexBuffer = new vis2::VisBufferf( "CollisionContourVertexBuffer", vertexBuffer );
        visVertexBuffer->createGL( vis2::GLArrayBuffer, vis2::GLStaticDraw );
		mCollisionContourObject->data()->add( visVertexBuffer );
        
		// prepare index buffer
		vis2::Bufferui* indexBuffer = new vis2::Bufferui( 8, 1 );
        indexBuffer->m[0] = 0;
        indexBuffer->m[1] = 1;
        indexBuffer->m[2] = 1;
        indexBuffer->m[3] = 2;
        indexBuffer->m[4] = 2;
        indexBuffer->m[5] = 3;
        indexBuffer->m[6] = 3;
        indexBuffer->m[7] = 0;
        
		vis2::VisBufferui* visIndexBuffer = new vis2::VisBufferui( "CollisionContourIndexBuffer", indexBuffer );
		visIndexBuffer->createGL( vis2::GLIndexBuffer, vis2::GLStaticDraw );
		mCollisionContourObject->data()->add( visIndexBuffer );
		
		mCollisionContourObject->visual()->assignData( (vis2::VisBuffer*)mCollisionContourObject->data( "CollisionContourVertexBuffer" ), "vPosition" );
        mCollisionContourObject->visual()->assignData( (vis2::VisBuffer*)mCollisionContourObject->data( "CollisionContourIndexBuffer" ), vis2::LineDrawType );
	}
	catch( vis2::VisException& e )
	{
		std::cout << e << "\n";
	}
}

void
VisualCollisionContour::update()
{
    //std::cout << "VisualCollisionContour::update() begin\n";
    
    try
	{
        if( mCollisionContourObject == NULL )
        {
            initialize();
            return;
        }
        
        // update vertex bufffer
		vis2::VisBufferf* visVertexBuffer = static_cast< vis2::VisBufferf* >( mCollisionContourObject->data( "CollisionContourVertexBuffer" ) );
		vis2::Bufferf* vertexBuffer = visVertexBuffer->buffer();
        const QVector< vis2::Vector3f >& collisionContourVertices = mCollisionContour->vertices();
        
        int vertexCount = collisionContourVertices.size();
        
        if( vertexBuffer->valueCount() != vertexCount )
        {
            vertexBuffer = new vis2::Bufferf( vertexCount, 3 );
            visVertexBuffer->reset( vertexBuffer );
        }
        
        vis2::VisBufferui* visIndexBuffer = static_cast< vis2::VisBufferui* >( mCollisionContourObject->data( "CollisionContourIndexBuffer" ) );
        vis2::Bufferui* indexBuffer = visIndexBuffer->buffer();
        
        if( indexBuffer->valueCount() != vertexCount * 2 )
        {
            int indexCount = vertexCount * 2;
            
            vis2::Bufferui* indexBuffer = new vis2::Bufferui( indexCount, 1 );
            for(int vI=0, i=0; vI<vertexCount - 1; ++vI, i += 2)
            {
                indexBuffer->m[i] = vI;
                indexBuffer->m[i+1] = vI+1;
            }
            indexBuffer->m[indexCount-2] = vertexCount-1;
            indexBuffer->m[indexCount-1] = 0;
            
            visIndexBuffer->reset( indexBuffer );
        }
        
        for(int vI=0, dataIndex=0; vI<vertexCount; ++vI)
        {
            const vis2::Vector3f& collisionContourVertex = collisionContourVertices[vI];
            vertexBuffer->m[dataIndex++] = collisionContourVertex.x;
            vertexBuffer->m[dataIndex++] = collisionContourVertex.y;
            vertexBuffer->m[dataIndex++] = collisionContourVertex.z;
        }
         
		visVertexBuffer->setChanged();
	}
	catch( vis2::VisException& e )
	{
		std::cout << e << "\n";
	}
    
    //std::cout << "VisualCollisionContour::update() end\n";
}


#pragma mark BodyVisualization Implementation

BodyVisualization::BodyVisualization()
: mBodySegmentCrossSection( 1 )
, mBodySegmentNormalSection(1)
, mRootObject( NULL )
, mSegmentRootObject( NULL )
, mSkeletonRootObject( NULL )
, mBoundaryRootObject( NULL )
, mCollisionContourRootObject( NULL )
, mLightPos( 1.0, 1.0, 0.0 )
, mDiffuseLightScale( 0.5 )
, mAmbientLightScale( 0.2 )
, mSpecularLightScale( 0.5 )
, mSpecularLightPow( 20.0 )
, mSegmentImageName("segmentTexture_2_1.jpg")
, mWingImageName("wingTexture_2_1.jpg")
, mRefVisualBodySegment(NULL)
, mRefVisualBodyWing(NULL, NULL)
, mSegmentImageIndex( -1 )
, mSegmentImageIndexChanged( false )
, mWingImageIndex( -1 )
, mWingImageIndexChanged( false )
, mEventManager(-1.0)
{}

BodyVisualization::~BodyVisualization()
{
	int segmentCount = mVisualBodySegments.size();
	for(int sI=0; sI<segmentCount; ++sI) delete mVisualBodySegments[sI];
	mVisualBodySegments.clear();
}

void
BodyVisualization::setPerspective( float pFfov, float pAspect )
{
    vis2::VisMatrix44f* visProjectionMatrix = static_cast<vis2::VisMatrix44f*>(mRootObject->data("projectionMatrix"));
    
    vis2::Matrix44f* projectionMatrix = visProjectionMatrix->matrix();
    projectionMatrix->setPerspective( pFfov, pAspect, 0.1, 1000.0 );
    
    visProjectionMatrix->setChanged();
}

void
BodyVisualization::setTranslation( const vis2::Vector3f& pTranslation )
{
    mRootObject->transform()->setPosition( pTranslation );
    mRootObject->transform()->update();
}

void
BodyVisualization::setOrientation( const vis2::Quaternionf& pOrientation )
{
    mRootObject->transform()->setOrientation( pOrientation );
    mRootObject->transform()->update();
}

event::EventManager&
BodyVisualization::event()
{
    return mEventManager;
}

const vis2::Matrix44f&
BodyVisualization::rootTransformMatrix() const
{
    if( mRootObject != NULL ) return mRootObject->transform()->matrix();
    else return vis2::Matrix44f::Identity;
}

QVector< VisualBodySegment* >&
BodyVisualization::visualBodySegments()
{
    return mVisualBodySegments;
}

QVector< VisualBodyWing* >&
BodyVisualization::visualBodyWings()
{
    return mVisualBodyWings;
}

QVector< VisualBoundary* >&
BodyVisualization::visualBoundaries()
{
    return mVisualBoundaries;
}

VisualBodySegment*
BodyVisualization::visualBodySegment( const base::String& pSegmentName )
{
    int visualBodySegmentCount = mVisualBodySegments.size();
    for(int vbsI=0; vbsI<visualBodySegmentCount; ++vbsI)
    {
        if( mVisualBodySegments[vbsI]->mBodyNode->bodySegment()->name() == pSegmentName ) return mVisualBodySegments[vbsI];
    }
    return NULL;
}

QVector<VisualBodySegment*>
BodyVisualization::visualBodySegments( const base::String& pNamePattern )
{
    QRegExp regExp(pNamePattern);
    
    QVector< VisualBodySegment* > _segments;
    
    int visualBodySegmentCount = mVisualBodySegments.size();
    
    for(int vbsI=0; vbsI<visualBodySegmentCount; ++vbsI)
    {
        if( mVisualBodySegments[vbsI]->mBodyNode->bodySegment()->name().contains( regExp ) == true ) _segments.append( mVisualBodySegments[vbsI] );
        
        //std::cout << "seg " << mVisualBodySegments[vbsI]->mBodyNode->bodySegment()->name().toStdString() << " pattr " << pNamePattern.toStdString() << " match " << bool( mVisualBodySegments[vbsI]->mBodyNode->bodySegment()->name().contains( regExp ) ) << "\n";
    }
    
    return _segments;
}

VisualBodyWing*
BodyVisualization::visualBodyWing( const vis2::Array< base::String >& pSegmentNames )
{
    int segNameCount = pSegmentNames.size();
    int visualBodyWingCount = mVisualBodyWings.size();
    for(int vbwI=0; vbwI<visualBodyWingCount; ++vbwI)
    {
        VisualBodyWing* visBodyWing = mVisualBodyWings[vbwI];
        int wingSegCount = visBodyWing->mSegments.size();
        
        if( wingSegCount != segNameCount ) continue;
        
        for(int sI=0; sI<segNameCount; ++sI)
        {
            if( visBodyWing->mSegments[sI]->name() != pSegmentNames[sI] ) break;
            else if( sI + 1 == segNameCount ) return visBodyWing;
        }
    }
    
    return NULL;
}

QVector<VisualBodyWing*>
BodyVisualization::visualBodyWings( const base::String& pNamePattern )
{
    QRegExp regExp(pNamePattern);
    
    QVector< VisualBodyWing* > _wings;
    
    int visualBodyWingCount = mVisualBodyWings.size();
    
    for(int vbwI=0; vbwI<visualBodyWingCount; ++vbwI)
    {
        VisualBodyWing* visBodyWing = mVisualBodyWings[vbwI];
        int wingSegCount = visBodyWing->mSegments.size();
        
        for(int sI=0; sI<wingSegCount; ++sI)
        {
            if( visBodyWing->mSegments[sI]->name().contains( regExp ) == true )
            {
                _wings.append(visBodyWing);
                break;
            }
        }
    }
    
    return _wings;
}

VisualBoundary*
BodyVisualization::visualBoundary( const base::String& pBoundaryName )
{
    int visualBoundaryCount = mVisualBoundaries.size();
    for(int vbI=0; vbI<visualBoundaryCount; ++vbI)
    {
        if( mVisualBoundaries[vbI]->mBoundary->name() == pBoundaryName ) return mVisualBoundaries[vbI];
    }
    return NULL;
}

QVector<VisualBoundary*>
BodyVisualization::visualBoundaries( const base::String& pNamePattern )
{
    QRegExp regExp(pNamePattern);
    
    QVector< VisualBoundary* > _boundaries;
    
    int visualBoundaryCount = mVisualBoundaries.size();
    
    for(int vbI=0; vbI<visualBoundaryCount; ++vbI)
    {
        if( mVisualBoundaries[vbI]->mBoundary->name().contains( regExp ) == true ) _boundaries.append( mVisualBoundaries[vbI] );
    }
    
    return _boundaries;
}

void
BodyVisualization::addSegmentImage( const base::String& pImageFileName )
{
    try
    {
        mSegmentImages.addImage( pImageFileName );
    }
    catch (vis2::VisException& e)
    {
        std::cout << e << "\n";
    }
}

void
BodyVisualization::selectSegmentImage( int pImageIndex )
{
    if( mSegmentImageIndex != pImageIndex )
    {
        mSegmentImageIndex = pImageIndex;
        mSegmentImageIndexChanged = true;
    }
}

void
BodyVisualization::addWingImage( const base::String& pImageFileName )
{
    try
    {
        mWingImages.addImage( pImageFileName );
    }
    catch (vis2::VisException& e)
    {
        std::cout << e << "\n";
    }
}

void
BodyVisualization::selectWingImage( int pImageIndex )
{
    if( mWingImageIndex != pImageIndex )
    {
        mWingImageIndex = pImageIndex;
        mWingImageIndexChanged = true;
    }
}

void
BodyVisualization::setLightPos(const vis2::Vector3f &pLightPos)
{
    mLightPos = pLightPos;
}

void
BodyVisualization::setDiffuseLightScale( float pDiffuseLightScale )
{
    mDiffuseLightScale = pDiffuseLightScale;
}

void
BodyVisualization::setAmbientLightScale( float pAmbientLightScale )
{
    mAmbientLightScale = pAmbientLightScale;
}

void
BodyVisualization::setSpecularLightScale( float pSpecularLightScale )
{
    mSpecularLightScale = pSpecularLightScale;
}

void
BodyVisualization::setSpecularLightPow( float pSpecularLightPow )
{
    mSpecularLightPow = pSpecularLightPow;
}

void
BodyVisualization::setCrossSection( const vis2::Array< vis2::Vector3f >& pBodySegmentCrossSection )
{
    int crossSectionSize = pBodySegmentCrossSection.size();
    
	mBodySegmentCrossSection.setSize( crossSectionSize );
	mBodySegmentCrossSection = pBodySegmentCrossSection;
    
    mBodySegmentNormalSection.setSize( crossSectionSize );
    
    for(int csI=0; csI<crossSectionSize; ++csI)
    {
        int prevCSI = ( csI - 1 + crossSectionSize ) % crossSectionSize;
        int nextCSI = ( csI + 1 ) % crossSectionSize;
        
        vis2::Vector3f prevTangent = ( mBodySegmentCrossSection.m[ csI ] - mBodySegmentCrossSection.m[ prevCSI ] ).normalised();
        vis2::Vector3f nextTangent = ( mBodySegmentCrossSection.m[ csI ] - mBodySegmentCrossSection.m[ nextCSI ] ).normalised();
        vis2::Vector3f normal = ( prevTangent + nextTangent ).normalised();
        
        mBodySegmentNormalSection.m[csI] = normal;
    }
	
	// TODO: update all VisBranches
}

int
BodyVisualization::wingIndex( const vis2::Array< BodySegment* >& pSegments )
{
    int wingCount = mVisualBodyWings.size();
    
    for(int wI=0; wI<wingCount; ++wI)
    {
        vis2::Array<BodySegment*>& segments = mVisualBodyWings[wI]->bodySegments();
        
        if( segments == pSegments ) return wI;
    }
    
    return -1;
}

void
BodyVisualization::addWing(BodySegment* pSegment1, BodySegment* pSegment2)
{
    addWing( vis2::Array<BodySegment*>( pSegment1, pSegment2 ) );
}

void
BodyVisualization::addWing( const vis2::Array< BodySegment* >& pSegments )
{
    //std::cout << "BodyVisualization::addWing\n";
    
    if( wingIndex( pSegments ) != -1 ) return;
    
    VisualBodyWing* visWing = new VisualBodyWing( pSegments );
    
    visWing->mColor = mRefVisualBodyWing.mColor;
    visWing->mTextureOffset = mRefVisualBodyWing.mTextureOffset;
    visWing->mTextureScale = mRefVisualBodyWing.mTextureScale;
    visWing->mTextureColorScale = mRefVisualBodyWing.mTextureColorScale;
    visWing->mTextureAlphaScale = mRefVisualBodyWing.mTextureAlphaScale;
    
    mVisualBodyWings.append( visWing );
}

void
BodyVisualization::removeWing( BodySegment* pSegment1, BodySegment* pSegment2 )
{
    removeWing( vis2::Array<BodySegment*>( pSegment1, pSegment2 ) );
}


void
BodyVisualization::removeWing( const vis2::Array< BodySegment* >& pSegments )
{
    int index = wingIndex( pSegments );
    
    if( index == -1 ) return;
    
    VisualBodyWing* visWing = mVisualBodyWings[index];
    mVisualBodyWings.remove(index);
    
    delete visWing;
}

void
BodyVisualization::initialize()
{
	if( mRootObject != NULL ) return;
	
	// create root objects
	
	try
	{
        ////////////////////////
        // create root object //
        ////////////////////////
        
		mRootObject = new vis2::SceneObject("BodyRoot");
		
		// prepare matrices
		vis2::Matrix44f* projectionMatrix = new vis2::Matrix44f( vis2::Matrix44f::Identity );
		vis2::Matrix44f* viewMatrix = new vis2::Matrix44f( vis2::Matrix44f::Identity );
		vis2::VisMatrix44f* visModelMatrix = new vis2::VisMatrix44f( "modelMatrix", &( mRootObject->transform()->matrix() ) );
        vis2::VisMatrix33f* visNormalMatrix = new vis2::VisMatrix33f( "normalMatrix", &( mRootObject->transform()->normalMatrix() ) );
		vis2::VisMatrix44f* visProjectionMatrix = new vis2::VisMatrix44f( "projectionMatrix", projectionMatrix );
		vis2::VisMatrix44f* visViewMatrix = new vis2::VisMatrix44f( "viewMatrix", viewMatrix );
		
		//projectionMatrix->setOrthographic( 0.0, 1.0, 0.0, 9.0 / 32.0, -10.0, 10.0 ); // ortographic view for 32:9 display aspect ratio
		//mBodyRootObject->transform()->setPosition( vis2::Vector3f( 1.0, 9.0 / 32.0, -1.5 ) );
        
        float aspect = static_cast<float>( GLWindow::get().size().height() ) / static_cast<float>( GLWindow::get().size().width() );
        
//        projectionMatrix->setPerspective( 20.0, aspect, 0.1, 1000.0 );
//        mRootObject->transform()->setPosition( vis2::Vector3f( 1.0, 1.0, -1.5 ) );
        
        projectionMatrix->setOrthographic( 0.0, 1.0, 0.0, aspect, -10.0, 10.0 ); // auto aspect
		mRootObject->transform()->setPosition( vis2::Vector3f( 1.0, 1.0, -1.5 ) );
        
        
		//mBodyRootObject->transform()->setPosition( vis2::Vector3f( 0.5, 1.3, -1.5 ) );
		//mBodyRootObject->transform()->setScale( vis2::Vector3f( 1.0, 1.0, 1.0 ) );
		//mRootObject->transform()->setOrientation( vis2::Quaternion<float>( 0.0, 0.0, vis2::Math::PI ) );
        mRootObject->transform()->setOrientation( vis2::Quaternion<float>( 0.0, 0.0, 0.0) );
		mRootObject->transform()->update();
		
		mRootObject->data()->add( visProjectionMatrix );
		mRootObject->data()->add( visViewMatrix );
		mRootObject->data()->add( visModelMatrix );
        mRootObject->data()->add( visNormalMatrix );
        
        mRootObject->data()->add( new vis2::VisVector3f( "lightPos", &mLightPos ) );
        mRootObject->data()->add( new vis2::VisVector1f( "diffuseLightScale", &mDiffuseLightScale ) );
        mRootObject->data()->add( new vis2::VisVector1f( "ambientLightScale", &mAmbientLightScale ) );
        mRootObject->data()->add( new vis2::VisVector1f( "specularLightScale", &mSpecularLightScale ) );
        mRootObject->data()->add( new vis2::VisVector1f( "specularLightPow", &mSpecularLightPow ) );
        
        ////////////////////////////////
        // create segment root object //
        ////////////////////////////////
        
        mSegmentRootObject = new vis2::SceneObject("SegmentRoot");
        
        mRootObject->addTransformChild( mSegmentRootObject );
		mRootObject->addDataChild( mSegmentRootObject );
        
//        // create color
//		vis2::VisVector4f* visSegColor = new vis2::VisVector4f( "color", new vis2::Vector4f( 0.0, 0.0, 0.0, 0.5 ) );
//		mSegmentRootObject->data()->add( visSegColor );
        
		// prepare texture movie
        mSegmentImage = new vis2::TypedImage<unsigned char>( "segmentImage" );
        
        sleep(2);
        
        vis2::FileTools().get().load( mSegmentImageName, *mSegmentImage );
        mSegmentRootObject->data()->add( mSegmentImage );
        
        // create render program
		vis2::GLProgram* segRenderProgram = new vis2::GLProgram( "segRenderProgram" );
		segRenderProgram->attachShader( new vis2::GLShader( "segVertexShader", "../../code/shaders/iso_vis_segment_shader.vert" ) );
		segRenderProgram->attachShader( new vis2::GLShader( "segFragmentShader", "../../code/shaders/iso_vis_segment_shader.frag" ) );
        
        mSegmentRootObject->visual()->setProgram( segRenderProgram );
		mSegmentRootObject->visual()->assignData( mRootObject->data("projectionMatrix"), "ProjectionMatrix" );
		mSegmentRootObject->visual()->assignData( mRootObject->data("viewMatrix"), "ViewMatrix" );
		mSegmentRootObject->visual()->assignData( mRootObject->data("modelMatrix"), "ModelMatrix" );
        mSegmentRootObject->visual()->assignData( mRootObject->data("normalMatrix"), "NormalMatrix" );
        
        mSegmentRootObject->visual()->assignData( mRootObject->data( "lightPos" ), "LightPos" );
        mSegmentRootObject->visual()->assignData( mRootObject->data( "diffuseLightScale" ), "DiffuseLightScale" );
        mSegmentRootObject->visual()->assignData( mRootObject->data( "ambientLightScale" ), "AmbientLightScale" );
        mSegmentRootObject->visual()->assignData( mRootObject->data( "specularLightScale" ), "SpecularLightScale" );
        mSegmentRootObject->visual()->assignData( mRootObject->data( "specularLightPow" ), "SpecularLightPow" );        

		//mSegmentRootObject->visual()->assignData( mSegmentRootObject->data("color"), "color");
        //  mBodyRootObject->visual()->assignData( mBodyRootObject->data("textureWidth"), "textureWidth" );
        //  mBodyRootObject->visual()->assignData( mBodyRootObject->data("textureHeight"), "textureHeight" );
		mSegmentRootObject->visual()->assignData( (vis2::Image*)mSegmentRootObject->data( "segmentImage" ), "textureMap", 0 );
        
        /////////////////////////////
        // create wing root object //
        /////////////////////////////
        
        mWingRootObject = new vis2::SceneObject("WingRoot");
        
        mRootObject->addTransformChild( mWingRootObject );
		mRootObject->addDataChild( mWingRootObject );
        
//        // create color
//		vis2::VisVector4f* visWingColor = new vis2::VisVector4f( "color", new vis2::Vector4f( 0.0, 0.0, 0.0, 0.5 ) );
//		mWingRootObject->data()->add( visWingColor );
        
		// prepare texture movie
        mWingImage = new vis2::TypedImage<unsigned char>( "wingImage" );
        sleep(2);
        vis2::FileTools().get().load( mWingImageName, *mWingImage );
        mWingRootObject->data()->add( mWingImage );
        
        // create render program
		vis2::GLProgram* wingRenderProgram = new vis2::GLProgram( "wingRenderProgram" );
		wingRenderProgram->attachShader( new vis2::GLShader( "wingVertexShader", "../../code/shaders/iso_vis_wing_shader.vert" ) );
		wingRenderProgram->attachShader( new vis2::GLShader( "wingFragmentShader", "../../code/shaders/iso_vis_wing_shader.frag" ) );
        
        mWingRootObject->visual()->setProgram( wingRenderProgram );
		mWingRootObject->visual()->assignData( mRootObject->data("projectionMatrix"), "ProjectionMatrix" );
		mWingRootObject->visual()->assignData( mRootObject->data("viewMatrix"), "ViewMatrix" );
		mWingRootObject->visual()->assignData( mRootObject->data("modelMatrix"), "ModelMatrix" );
        mWingRootObject->visual()->assignData( mRootObject->data("normalMatrix"), "NormalMatrix" );
		//mWingRootObject->visual()->assignData( mWingRootObject->data("color"), "color");
        //  mWingRootObject->visual()->assignData( mWingRootObject->data("textureWidth"), "textureWidth" );
        //  mWingRootObject->visual()->assignData( mWingRootObject->data("textureHeight"), "textureHeight" );
		mWingRootObject->visual()->assignData( (vis2::Image*)mWingRootObject->data( "wingImage" ), "textureMap", 0 );
        
        /////////////////////////////////
        // create skeleton root object //
        /////////////////////////////////
        
        mSkeletonRootObject = new vis2::SceneObject("SkeletonRoot");
        
        mRootObject->addTransformChild( mSkeletonRootObject );
		mRootObject->addDataChild( mSkeletonRootObject );
        
        // create color
		vis2::VisVector4f* visSkelColor = new vis2::VisVector4f( "color", new vis2::Vector4f( 0.0, 0.0, 0.0, 0.5 ) );
		mSkeletonRootObject->data()->add( visSkelColor );
        
        // create render program
		vis2::GLProgram* skelRenderProgram = new vis2::GLProgram( "skelRenderProgram" );
		skelRenderProgram->attachShader( new vis2::GLShader( "bodyVertexShader", "../../code/shaders/iso_vis_simple_shader.vert" ) );
		skelRenderProgram->attachShader( new vis2::GLShader( "bodyFragmentShader", "../../code/shaders/iso_vis_simple_shader.frag" ) );
        
        mSkeletonRootObject->visual()->setProgram( skelRenderProgram );
		mSkeletonRootObject->visual()->assignData( mRootObject->data("projectionMatrix"), "ProjectionMatrix" );
		mSkeletonRootObject->visual()->assignData( mRootObject->data("viewMatrix"), "ViewMatrix" );
		mSkeletonRootObject->visual()->assignData( mRootObject->data("modelMatrix"), "ModelMatrix" );
		mSkeletonRootObject->visual()->assignData( mSkeletonRootObject->data("color"), "color");

        /////////////////////////////////
        // create boundary root object //
        /////////////////////////////////

        mBoundaryRootObject = new vis2::SceneObject("BoundaryRoot");

        mRootObject->addTransformChild( mBoundaryRootObject );
		mRootObject->addDataChild( mBoundaryRootObject );

        // create colors
		vis2::VisVector4f* visBoundaryCollisionColor = new vis2::VisVector4f( "collisionColor", new vis2::Vector4f( 1.0, 1.0, 0.0, 1.0 ) );
		mBoundaryRootObject->data()->add( visBoundaryCollisionColor );
        vis2::VisVector4f* visBoundaryRepulsionColor = new vis2::VisVector4f( "repulsionColor", new vis2::Vector4f( 0.0, 1.0, .0, 1.0 ) );
		mBoundaryRootObject->data()->add( visBoundaryRepulsionColor );

        // create render program
		vis2::GLProgram* boundaryRenderProgram = new vis2::GLProgram( "boundaryRenderProgram" );
		boundaryRenderProgram->attachShader( new vis2::GLShader( "bodyVertexShader", "../../code/shaders/iso_vis_simple_shader.vert" ) );
		boundaryRenderProgram->attachShader( new vis2::GLShader( "bodyFragmentShader", "../../code/shaders/iso_vis_simple_shader.frag" ) );

        mBoundaryRootObject->visual()->setProgram( boundaryRenderProgram );
		mBoundaryRootObject->visual()->assignData( mRootObject->data("projectionMatrix"), "ProjectionMatrix" );
		mBoundaryRootObject->visual()->assignData( mRootObject->data("viewMatrix"), "ViewMatrix" );
		mBoundaryRootObject->visual()->assignData( mRootObject->data("modelMatrix"), "ModelMatrix" );

        //////////////////////////////////////////
        // create collision contour root object //
        //////////////////////////////////////////
        
        mCollisionContourRootObject = new vis2::SceneObject("CollisionRoot");
        
        mRootObject->addTransformChild( mCollisionContourRootObject );
		mRootObject->addDataChild( mCollisionContourRootObject );
        
        // create color
		vis2::VisVector4f* visCollisionColor = new vis2::VisVector4f( "color", new vis2::Vector4f( 0.0, 0.0, 0.0, 0.5 ) );
		mCollisionContourRootObject->data()->add( visCollisionColor );
        
        // create render program
		vis2::GLProgram* collisionRenderProgram = new vis2::GLProgram( "collisionRenderProgram" );
		collisionRenderProgram->attachShader( new vis2::GLShader( "bodyVertexShader", "../../code/shaders/iso_vis_simple_shader.vert" ) );
		collisionRenderProgram->attachShader( new vis2::GLShader( "bodyFragmentShader", "../../code/shaders/iso_vis_simple_shader.frag" ) );
        
        mCollisionContourRootObject->visual()->setProgram( collisionRenderProgram );
		mCollisionContourRootObject->visual()->assignData( mRootObject->data("projectionMatrix"), "ProjectionMatrix" );
		mCollisionContourRootObject->visual()->assignData( mRootObject->data("viewMatrix"), "ViewMatrix" );
		mCollisionContourRootObject->visual()->assignData( mRootObject->data("modelMatrix"), "ModelMatrix" );
		mCollisionContourRootObject->visual()->assignData( mCollisionContourRootObject->data("color"), "color");
	}
	catch( vis2::VisException& e )
	{
		std::cout << e << "\n";
	}
}

void 
BodyVisualization::update()
{
	//std::cout << "BodyVisualization::update() begin\n";
    
    mEventManager.update();
	
    // update segment texture
    if( mSegmentImageIndexChanged == true && mSegmentImageIndex > -1 )
    {
        try
        {
            mSegmentImages.retrieveImage( mSegmentImageIndex, mSegmentImage );
        }
        catch (vis2::VisException& e)
        {
            std::cout << e << "\n";
        }
        
        mSegmentImageIndexChanged = false;
    }
    
    // update wing texture
    if( mWingImageIndexChanged == true && mWingImageIndex > -1 )
    {
        try
        {
            mWingImages.retrieveImage( mWingImageIndex, mWingImage );
        }
        catch (vis2::VisException& e)
        {
            std::cout << e << "\n";
        }
        
        mWingImageIndexChanged = false;
    }
	
	BodySimulation& bodySimulation = BodySimulation::get();
    
    // update skeletons
    const QVector< Skeleton* >& skeletons = bodySimulation.skeletons();
	
	int skeletonCount = skeletons.size();
	int visualSkeletonCount = mVisualSkeletons.size();
	
	if( skeletonCount != visualSkeletonCount )
	{
		if( skeletonCount > visualSkeletonCount )
        {
            for( int sI=visualSkeletonCount; sI < skeletonCount; ++sI )
            {
                VisualSkeleton* visualSkeleton = new VisualSkeleton( skeletons[sI] );
                visualSkeleton->initialize();
                
                mVisualSkeletons.append( visualSkeleton );
            }
        }
		else
		{
			for(int sI=visualSkeletonCount - 1; sI >= skeletonCount; --sI)
			{
				delete mVisualSkeletons[sI];
			}
			
			mVisualSkeletons.resize(skeletonCount);
		}
	}
	
	for( int sI=0; sI<skeletonCount; ++sI )
	{
		mVisualSkeletons[sI]->update();
	}
    
    // update boundaries
    const QVector< Boundary* >& bnds = bodySimulation.boundaries();
    int boundaryCount = bnds.size();
    
    QVector< Boundary* > newBoundaries( boundaryCount );
    for(int bI=0; bI<boundaryCount; ++bI) newBoundaries[bI] = bnds[bI];
    
	int visBoundaryCount = mVisualBoundaries.size();
    
    
    // check which visual boundaries still have a corresponding boundary, remove the ones that don't
    for(int vbI=visBoundaryCount - 1; vbI>=0; --vbI)
    {
        VisualBoundary* visualBoundary = mVisualBoundaries[vbI];
        
        int boundaryIndex = newBoundaries.indexOf( visualBoundary->mBoundary );
        
        if( boundaryIndex >= 0 )
        {
            newBoundaries.remove( boundaryIndex );
        }
        else
        {
            //std::cout << "remove visual boundary " << vbI << "  " << visualBoundary->mBoundary << "\n";
            
            mVisualBoundaries.remove( vbI );
            delete visualBoundary;
        }
    }
    
    // create addition visual boundaries for new boundaries
    int remainingBoundaryCount = newBoundaries.size();
    
    for( int bI=0; bI<remainingBoundaryCount; ++bI)
    {
        VisualBoundary* visBoundary = new VisualBoundary( newBoundaries[bI] );
         visBoundary->initialize();
        
        mVisualBoundaries.append( visBoundary );
    }
    
//    const QVector< Boundary* >& bnds = bodySimulation.boundaries();
//
//	int boundaryCount = bnds.size();
//	int visBoundaryCount = mVisualBoundaries.size();
//
//	if( boundaryCount != visBoundaryCount )
//	{
//		if( boundaryCount > visBoundaryCount )
//        {
//            for( int bI=visBoundaryCount; bI < boundaryCount; ++bI )
//            {
//                VisualBoundary* visBoundary = new VisualBoundary( bnds[bI] );
//                visBoundary->initialize();
//
//                mVisualBoundaries.append( visBoundary );
//            }
//        }
//		else
//		{
//			for(int bI=visBoundaryCount - 1; bI >= boundaryCount; --bI)
//			{
//				delete mVisualBoundaries[bI];
//			}
//
//			mVisualBoundaries.resize(boundaryCount);
//		}
//	}
	
	for( int bI=0; bI<boundaryCount; ++bI )
	{
		mVisualBoundaries[bI]->update();
	}

    // update segments
    const QVector< BodyNode* >& bodyNodes = bodySimulation.bodyNodes();
	int nodeCount = bodyNodes.size();
    QVector< BodyNode* > tmpBodyNodes( nodeCount );
    for(int nI=0; nI<nodeCount; ++nI) tmpBodyNodes[nI] = bodyNodes[nI];
     
	int visualSegmentCount = mVisualBodySegments.size();
    
    // check which visual segments still have a corresponding body node, remove the ones that don't
    for(int vsI=visualSegmentCount - 1; vsI>=0; --vsI)
    {
        VisualBodySegment* visualSegment = mVisualBodySegments[vsI];
        
        int nodeIndex = tmpBodyNodes.indexOf( visualSegment->mBodyNode );
        
        if( nodeIndex >= 0 )
        {
            tmpBodyNodes.remove( nodeIndex );
        }
        else
        {
            //std::cout << "remove visual body node " << vsI << "  " << visualSegment->mBodyNode << "\n";
            
            mVisualBodySegments.remove( vsI );
            delete visualSegment;
        }
    }
    
    // create addition visual segment for 
    int remainingNodeCount = tmpBodyNodes.size();
    
    for( int nI=0; nI<remainingNodeCount; ++nI)
    {
        VisualBodySegment* visualSegment = new VisualBodySegment( tmpBodyNodes[nI] );
        
        //std::cout << nI << " new visual segment for node " << tmpBodyNodes[nI] << "\n";
        
        visualSegment->mWidthScale = mRefVisualBodySegment.mWidthScale;
        visualSegment->mColor = mRefVisualBodySegment.mColor;
        visualSegment->mTextureOffset = mRefVisualBodySegment.mTextureOffset;
        visualSegment->mTextureScale = mRefVisualBodySegment.mTextureScale;
        visualSegment->mTextureColorScale = mRefVisualBodySegment.mTextureColorScale;
        visualSegment->mTextureAlphaScale = mRefVisualBodySegment.mTextureAlphaScale;
        
        visualSegment->initialize();
        
        mVisualBodySegments.append( visualSegment );
    }

    
    //std::cout << "nodeCount " << nodeCount << "\n";
	for( int sI=0; sI<nodeCount; ++sI )
	{
        //std::cout << "update visual body segment " << sI << "\n";
        
        //std::cout << "update visual body segment " << sI << "  " << mVisualBodySegments[sI]->mBodyNode->bodySegment()->name().toStdString() << "\n";
        
		mVisualBodySegments[sI]->update();
	}
    
//    //std::cout << "nodeCount " << nodeCount << "\n";
//    // TODO: check that these wings are still intact
//	int visualWingCount = mVisualBodyWings.size();
//	for( int wI=0; wI<visualWingCount; ++wI )
//	{
//        if( mVisualBodyWings[wI]->mBodyWingObject == NULL ) mVisualBodyWings[wI]->initialize();
//        
//		mVisualBodyWings[wI]->update();
//	}
    
    //std::cout << "nodeCount " << nodeCount << "\n";
    // TODO: check that these wings are still intact
    const QVector< BodySegment* >& bodySegments = BodySimulation::get().bodySegments();
    
	int visualWingCount = mVisualBodyWings.size();
    
    //std::cout << "visualWingCount " << visualWingCount << "\n";
    
	for( int wI=visualWingCount-1; wI>=0; --wI )
	{
        VisualBodyWing* visWing = mVisualBodyWings[wI];
        vis2::Array<BodySegment*>& wingSegments = visWing->bodySegments();
        QVector<BodySegment*> intactWingSegments;
        
        int wingSegmentCount = wingSegments.size();
        
        //std::cout << "wingSegmentCount " << wingSegmentCount << "\n";
        
        for(int sI=0; sI<wingSegmentCount; ++sI)
        {
            //std::cout << sI << " " << wingSegments.m[sI]->name().toStdString() << "\n";
            
            if( bodySegments.contains( wingSegments.m[sI] ) ) intactWingSegments.append( wingSegments.m[sI] );
        }
        
        int intactWingSegmentCount = intactWingSegments.size();
        
        //std::cout << "intactWingSegmentCount " << intactWingSegmentCount << "\n";
        
        if(intactWingSegmentCount == 0)
        {
            mVisualBodyWings.remove(wI);
            delete visWing;
            
            continue;
        }
        else if( wingSegmentCount != intactWingSegmentCount )
        {
            wingSegments.setSize( intactWingSegmentCount );
            
            for(int sI=0; sI<intactWingSegmentCount; ++sI)
            {
                wingSegments.m[sI] = intactWingSegments[sI];
            }
        }
        
        
        if( mVisualBodyWings[wI]->mBodyWingObject == NULL ) mVisualBodyWings[wI]->initialize();
        
		mVisualBodyWings[wI]->update();
	}
    
    //std::cout << "nodeCount " << nodeCount << "\n";

	//std::cout << "BodyVisualization::update() end\n";
}

void 
BodyVisualization::render()
{
    vis2::VisVector4f* visWingColorVector = static_cast< vis2::VisVector4f* >( mWingRootObject->data("color") );
	vis2::Vector4f* wingColorVector = visWingColorVector->vector();
    
	vis2::VisVector4f* visSegColorVector = static_cast< vis2::VisVector4f* >( mSegmentRootObject->data("color") );
	vis2::Vector4f* segColorVector = visSegColorVector->vector();
    
    vis2::VisVector4f* visSkelColorVector = static_cast< vis2::VisVector4f* >( mSkeletonRootObject->data("color") );
	vis2::Vector4f* skelColorVector = visSkelColorVector->vector();
    
    vis2::VisVector4f* visCollisionColorVector = static_cast< vis2::VisVector4f* >( mCollisionContourRootObject->data("color") );
	vis2::Vector4f* collisionColorVector = visCollisionColorVector->vector();
	
	
    // render skeletons
    int skeletonCount = mVisualSkeletons.size();
	vis2::SceneObject* skeletonObject;
    
    glLineWidth( 2.0 );
    
    *skelColorVector = vis2::Vector4f( 1.0, 0.0, 0.0, 1.0 );
	visSkelColorVector->setChanged();
    
    for( int sI=0; sI<skeletonCount; ++sI )
	{
		skeletonObject = mVisualSkeletons[sI]->mSkeletonObject;
        
        if(skeletonObject == NULL || mVisualSkeletons[sI]->mSkeleton->mActive == false ) continue;
		
		skeletonObject->visual()->render();
	}
    
    // render collision contours
    int collisionContourCount = mVisualCollisionContours.size();
	vis2::SceneObject* collisionContourObject;
    
    glLineWidth( 2.0 );
    
    *collisionColorVector = vis2::Vector4f( 1.0, 1.0, 0.0, 1.0 );
	visCollisionColorVector->setChanged();
    
    for( int cI=0; cI<collisionContourCount; ++cI )
	{
		collisionContourObject = mVisualCollisionContours[cI]->mCollisionContourObject;
        
        if(collisionContourObject == NULL ) continue;
		
		collisionContourObject->visual()->render();
	}
    
    // render body wings
    int wingCount = mVisualBodyWings.size();
    BodyNode* bodyNode;
	vis2::SceneObject* wingObject;
    
    glLineWidth( 2.0 );
	
	*wingColorVector = vis2::Vector4f( 1.0, 1.0, 1.0, 1.0 );
	visWingColorVector->setChanged();
	
	for( int wI=0; wI<wingCount; ++wI )
	{
        if( mVisualBodyWings[wI]->mRenderable == false ) continue;
        
        //std::cout << "render wing " << wI << "\n";
        
		wingObject = mVisualBodyWings[wI]->mBodyWingObject;
		wingObject->visual()->assignData( (vis2::VisBuffer*)wingObject->data( "WingTriangleIndexBuffer" ), vis2::TriangleDrawType );
		wingObject->visual()->render();
	}
	
	*segColorVector = vis2::Vector4f( 0.0, 0.0, 0.0, 0.5 );
	visSegColorVector->setChanged();
	
	for( int wI=0; wI<wingCount; ++wI )
	{
        if( mVisualBodyWings[wI]->mRenderable == false ) continue;
        
		wingObject = mVisualBodyWings[wI]->mBodyWingObject;
        wingObject->visual()->assignData( (vis2::VisBuffer*)wingObject->data( "WingCrossLineIndexBuffer" ), vis2::LineDrawType );
		wingObject->visual()->render();
	}
    
	*segColorVector = vis2::Vector4f( 0.0, 0.0, 0.0, 0.5 );
	visSegColorVector->setChanged();
	
	for( int wI=0; wI<wingCount; ++wI )
	{
        if( mVisualBodyWings[wI]->mRenderable == false ) continue;
        
		wingObject = mVisualBodyWings[wI]->mBodyWingObject;
        wingObject->visual()->assignData( (vis2::VisBuffer*)wingObject->data( "WingLongLineIndexBuffer" ), vis2::LineDrawType );
		wingObject->visual()->render();
	}
    
    // render body segments
    int segmentCount = mVisualBodySegments.size();
	vis2::SceneObject* segmentObject;
    
    glLineWidth( 2.0 );
	
	*segColorVector = vis2::Vector4f( 1.0, 1.0, 1.0, 0.5 );
	visSegColorVector->setChanged();
	
	for( int sI=0; sI<segmentCount; ++sI )
	{
		segmentObject = mVisualBodySegments[sI]->mBodySegmentObject;
        
        if(segmentObject == NULL) continue;
        
        //std::cout << "render segment " << sI << "\n";
		
		segmentObject->visual()->assignData( (vis2::VisBuffer*)segmentObject->data( base::String("BodySegmentTriangleIndexBuffer%1").arg( mVisualBodySegments[sI]->mBodySegmentId ) ), vis2::TriangleDrawType );
		
		segmentObject->visual()->render();
	}
	
	*segColorVector = vis2::Vector4f( 0.0, 0.0, 0.0, 0.2 );
	visSegColorVector->setChanged();
	
	for( int sI=0; sI<segmentCount; ++sI )
	{
		segmentObject = mVisualBodySegments[sI]->mBodySegmentObject;
        
        if(segmentObject == NULL) continue;
		
		segmentObject->visual()->assignData( (vis2::VisBuffer*)segmentObject->data( base::String("BodySegmentCrossLineIndexBuffer%1").arg( mVisualBodySegments[sI]->mBodySegmentId ) ), vis2::LineDrawType );

		segmentObject->visual()->render();
	}
    
    *segColorVector = vis2::Vector4f( 0.0, 0.0, 0.0, 0.2 );
	visSegColorVector->setChanged();
	
	for( int sI=0; sI<segmentCount; ++sI )
	{
		segmentObject = mVisualBodySegments[sI]->mBodySegmentObject;
        
        if(segmentObject == NULL) continue;
		
		segmentObject->visual()->assignData( (vis2::VisBuffer*)segmentObject->data( base::String("BodySegmentLongLineIndexBuffer%1").arg( mVisualBodySegments[sI]->mBodySegmentId ) ), vis2::LineDrawType );
        
		segmentObject->visual()->render();
	}
	
}

void
BodyVisualization::renderSurface()
{
    glLineWidth( 1.0 );
    
    // render body wings
    int wingCount = mVisualBodyWings.size();
    BodyNode* bodyNode;
	vis2::SceneObject* wingObject;
	
	for( int wI=0; wI<wingCount; ++wI )
	{
        if( mVisualBodyWings[wI]->mRenderable == false ) continue;
        
        //std::cout << "render wing " << wI << "\n";
        
		wingObject = mVisualBodyWings[wI]->mBodyWingObject;
		wingObject->visual()->assignData( (vis2::VisBuffer*)wingObject->data( "WingTriangleIndexBuffer" ), vis2::TriangleDrawType );
		wingObject->visual()->render();
	}
	    
    // render body segments
    int segmentCount = mVisualBodySegments.size();
    
	vis2::SceneObject* segmentObject;
	
	for( int sI=0; sI<segmentCount; ++sI )
	{
		segmentObject = mVisualBodySegments[sI]->mBodySegmentObject;
        
        if(segmentObject == NULL) continue;
        
        //std::cout << "render segment " << sI << " object " << segmentObject << "\n";
        
		segmentObject->visual()->assignData( (vis2::VisBuffer*)segmentObject->data( base::String("BodySegmentTriangleIndexBuffer%1").arg( mVisualBodySegments[sI]->mBodySegmentId ) ), vis2::TriangleDrawType );
		
		segmentObject->visual()->render();
	}
	
}

void
BodyVisualization::renderLongWire( float pLineWidthScale )
{
    // render body wings
    int wingCount = mVisualBodyWings.size();
    BodyNode* bodyNode;
	vis2::SceneObject* wingObject;
    
    glLineWidth( VisualBodyWing::sLineWidth * pLineWidthScale );
	
	for( int wI=0; wI<wingCount; ++wI )
	{
        if( mVisualBodyWings[wI]->mRenderable == false ) continue;
        
		wingObject = mVisualBodyWings[wI]->mBodyWingObject;
        wingObject->visual()->assignData( (vis2::VisBuffer*)wingObject->data( "WingLongLineIndexBuffer" ), vis2::LineDrawType );
		wingObject->visual()->render();
	}
    
    // render body segments
    int segmentCount = mVisualBodySegments.size();
	vis2::SceneObject* segmentObject;
    
    glLineWidth( VisualBodySegment::sLineWidth * pLineWidthScale );
	
	for( int sI=0; sI<segmentCount; ++sI )
	{
		segmentObject = mVisualBodySegments[sI]->mBodySegmentObject;
        
        if(segmentObject == NULL) continue;
		
		segmentObject->visual()->assignData( (vis2::VisBuffer*)segmentObject->data( base::String("BodySegmentLongLineIndexBuffer%1").arg( mVisualBodySegments[sI]->mBodySegmentId ) ), vis2::LineDrawType );
        
		segmentObject->visual()->render();
	}

}

void
BodyVisualization::renderTransWire( float pLineWidthScale )
{
    // render body wings
    int wingCount = mVisualBodyWings.size();
    BodyNode* bodyNode;
	vis2::SceneObject* wingObject;
    
    glLineWidth( VisualBodyWing::sLineWidth * pLineWidthScale );
	
	for( int wI=0; wI<wingCount; ++wI )
	{
        if( mVisualBodyWings[wI]->mRenderable == false ) continue;
        
		wingObject = mVisualBodyWings[wI]->mBodyWingObject;
        wingObject->visual()->assignData( (vis2::VisBuffer*)wingObject->data( "WingCrossLineIndexBuffer" ), vis2::LineDrawType );
		wingObject->visual()->render();
	}
        
    // render body segments
    int segmentCount = mVisualBodySegments.size();
	vis2::SceneObject* segmentObject;
    
    glLineWidth( VisualBodySegment::sLineWidth * pLineWidthScale );
	
	for( int sI=0; sI<segmentCount; ++sI )
	{
		segmentObject = mVisualBodySegments[sI]->mBodySegmentObject;
        
        if(segmentObject == NULL) continue;
		
		segmentObject->visual()->assignData( (vis2::VisBuffer*)segmentObject->data( base::String("BodySegmentCrossLineIndexBuffer%1").arg( mVisualBodySegments[sI]->mBodySegmentId ) ), vis2::LineDrawType );
        
		segmentObject->visual()->render();
	}
    
}

void
BodyVisualization::renderSkeletons()
{
    //std::cout << "BodyVisualization::renderSkeletons()\n";
    
    vis2::VisVector4f* visSkelColorVector = static_cast< vis2::VisVector4f* >( mSkeletonRootObject->data("color") );
    vis2::Vector4f* skelColorVector = visSkelColorVector->vector();
    
    *skelColorVector = vis2::Vector4f( 1.0, 0.0, 0.0, 1.0 );
	visSkelColorVector->setChanged();
    
    // render skeletons
    int skeletonCount = mVisualSkeletons.size();
	vis2::SceneObject* skeletonObject;
    
    glLineWidth( 4.0 );
    
    for( int sI=0; sI<skeletonCount; ++sI )
	{
		skeletonObject = mVisualSkeletons[sI]->mSkeletonObject;
        
        if(skeletonObject == NULL || mVisualSkeletons[sI]->mSkeleton->mActive == false ) continue;
		
        //std::cout << "sI " << sI << " render\n";
        
		skeletonObject->visual()->render();
	}
}

void
BodyVisualization::renderBoundaries()
{
    //std::cout << "BodyVisualization::renderBoundaries()\n";

    int boundaryCount = mVisualBoundaries.size();
	vis2::SceneObject* boundaryCollisionObject;
    vis2::SceneObject* boundaryRepulsionObject;

    glLineWidth( 2.0 );
    
    for( int bI=0; bI<boundaryCount; ++bI )
	{
        Boundary* bnd = mVisualBoundaries[bI]->mBoundary;
        
        if( bnd->active() == false ) continue;
        
		boundaryCollisionObject = mVisualBoundaries[bI]->mVisualCollisionBoundary;
        boundaryRepulsionObject = mVisualBoundaries[bI]->mVisualRepulsionBoundary;

        if(boundaryCollisionObject != NULL ) boundaryCollisionObject->visual()->render();
		if(boundaryRepulsionObject != NULL && bnd->repulsionDistance() >= 0.0 ) boundaryRepulsionObject->visual()->render();
	}
}

void
BodyVisualization::renderBoundaryRegions()
{
//    std::cout << "BodyVisualization::renderBoundaryRegions() begin\n";
    
    int boundaryCount = mVisualBoundaries.size();
    
//    std::cout << "boundaryCount " << boundaryCount << "\n";
    
    vis2::SceneObject* boundaryRegionObject;
    
    for( int bI=boundaryCount-1; bI>=0; bI-- )
	{
//        std::cout << "boundary " << bI << " : " << mVisualBoundaries[bI]->mBoundary->name().toStdString() << "\n";
        
//        std::cout << "showRegion " << mVisualBoundaries[bI]->mShowRegion << "\n";
        
        if( mVisualBoundaries[bI]->mRegionVisibility == false ) continue;
        
        Boundary* bnd = mVisualBoundaries[bI]->mBoundary;
        
        if( bnd->active() == false ) continue;
        
        boundaryRegionObject = mVisualBoundaries[bI]->mVisualCollisionRegion;
        
//        std::cout << "boundaryRegionObject " << boundaryRegionObject << "\n";
        
        if(boundaryRegionObject != NULL ) boundaryRegionObject->visual()->render();
	}
    
//    std::cout << "BodyVisualization::renderBoundaryRegions() end\n";
}

void
BodyVisualization::renderCollisionContours()
{
    //std::cout << "BodyVisualization::renderCollisionContours()\n";
    
    vis2::VisVector4f* visContourColorVector = static_cast< vis2::VisVector4f* >( mCollisionContourRootObject->data("color") );
    vis2::Vector4f* contourColorVector = visContourColorVector->vector();

    *contourColorVector = vis2::Vector4f( 1.0, 1.0, 0.0, 1.0 );
	visContourColorVector->setChanged();
    
    // render collision contours
    int contourCount = mVisualCollisionContours.size();
	vis2::SceneObject* collisionObject;
    
    //std::cout << "contourCount " << contourCount << "\n";
    
    glLineWidth( 2.0 );
    
    for( int cI=0; cI<contourCount; ++cI )
	{
		collisionObject = mVisualCollisionContours[cI]->mCollisionContourObject;
        
        if(collisionObject == NULL ) continue;
        
		collisionObject->visual()->render();
	}
}