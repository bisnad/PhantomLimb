/** \file body_visualization.h
 */

#ifndef _body_visualization_h_
#define _body_visualization_h_

#include <iso_data/iso_data_singleton.h>
#include <iso_event/iso_event_manager.h>
#include <iso_visual2/iso_vis_includes.h>
#include <iso_visual2/iso_vis_geom_spline_surface.h>
#include <QVector>

#include "movie_loop_point.h"
#include "image_archive.h"

namespace iso
{
	
class BodyNode;
class BodySegment;
class Skeleton;
class BodyVisualization;
class Boundary;
	
#pragma mark VisualBodySegment Definition

class VisualBodySegment
{
public:
	friend class BodyVisualization;
    friend class SerializeTools;
    
	VisualBodySegment( BodyNode* pBodyNode );
	~VisualBodySegment();
	
    const QVector< vis2::Vector3f >& segmentPositions();
    
    static void setLineWidth( float pLineWidth );
    void setWidthScale( float pWidthScale );
    void setColor( const vis2::Vector4f& pColor );
    void setTextureOffset( const vis2::Vector2f& pTextureOffset );
    void setTextureScale( const vis2::Vector2f& pTextureScale );
    void setTextureColorScale( float pTextureColorScale );
    void setTextureAlphaScale( float pTextureAlphaScale );
    
	void initialize();
	void update();
	
protected:
    static float sLineWidth;
    
	BodyNode* mBodyNode;
	vis2::SceneObject* mBodySegmentObject;
	vis2::Spline* mBodySegmentSpline;
    vis2::Spline* mBodyWidthSpline;
	float mWidthScale;
    vis2::Vector4f mColor;
    vis2::Vector2f mTextureOffset;
    vis2::Vector2f mTextureScale;    
    vis2::Vector1f mTextureColorScale;
    vis2::Vector1f mTextureAlphaScale;
    bool mTextureCoordChange;

	// debug
	static int sVisBodySegmentCount;
	int mBodySegmentId;
};
    
#pragma mark VisualBodyWing Definition
    
class VisualBodyWing
{
public:
    friend class BodyVisualization;
    friend class SerializeTools;
    
    VisualBodyWing( BodySegment* pSegment1, BodySegment* pSegment2 );
    VisualBodyWing( const vis2::Array< BodySegment* >& pSegments );
    ~VisualBodyWing();
    
    static void setLineWidth( float pLineWidth );
    void setColor( const vis2::Vector4f& pColor );
    void setTextureOffset( const vis2::Vector2f& pTextureOffset );
    void setTextureScale( const vis2::Vector2f& pTextureScale );    
    void setTextureColorScale( float pTextureColorScale );
    void setTextureAlphaScale( float pTextureAlphaScale );
    
    vis2::Array< BodySegment* >& bodySegments();
    
    void initialize();
	void update();
    
protected:
    vis2::Array< BodySegment* > mSegments;
    
    vis2::SceneObject* mBodyWingObject;
    vis2::SplineSurface* mWingSurface;
    vis2::VisMesh* mWingMesh;
    
    static float sLineWidth;
    vis2::Vector4f mColor;
    vis2::Vector2f mTextureOffset;
    vis2::Vector2f mTextureScale;
    vis2::Vector1f mTextureColorScale;
    vis2::Vector1f mTextureAlphaScale;
    bool mTextureCoordChange;
    
    bool mRenderable;
};
    
#pragma mark VisualSkeleton Defintion
    
class VisualSkeleton
{
public:
	friend class BodyVisualization;
	
	VisualSkeleton( Skeleton* pSkeleton );
	~VisualSkeleton();
	
	void initialize();
	void update();
	
protected:
	Skeleton* mSkeleton;
	vis2::SceneObject* mSkeletonObject;
};
    
#pragma mark VisualBoundary Defintion
    
class VisualBoundary
{
public:
    friend class BodyVisualization;
    
    VisualBoundary( Boundary* pBoundary );
    ~VisualBoundary();
    
    Boundary* boundary();
    
    void setRegionColor( const vis2::Vector4f& pColor );
    bool regionVisibility() const;
    void setRegionVisibility( bool pRegionVisibility );
    void initialize();
    void update();
    
protected:
    Boundary* mBoundary;
    bool mRegionVisibility;
    vis2::PolyLine mRegionContour;
    vis2::VisMesh* mRegionMesh;
    vis2::Vector4f mRegionColor;
    vis2::SceneObject* mVisualCollisionRegion;
    vis2::SceneObject* mVisualCollisionBoundary;
    vis2::SceneObject* mVisualRepulsionBoundary;
};
    
#pragma mark VisualCollisionContour Defintion
    
class VisualCollisionContour
{
public:
    friend class BodyVisualization;
    
    VisualCollisionContour( vis2::PolyLine* pCollisionContour );
    ~VisualCollisionContour();
    
    void initialize();
    void update();
    
protected:
    vis2::PolyLine* mCollisionContour;
    vis2::SceneObject* mCollisionContourObject;
};
	
#pragma mark BodyVisualization Definition
	
class BodyVisualization : public data::Singleton< BodyVisualization >
{
public:
	friend class VisualBodySegment;
    friend class VisualBodyWing;
    friend class VisualSkeleton;
	
	BodyVisualization();
	~BodyVisualization();
    
    void setPerspective( float pFfov, float pAspect );
    void setTranslation( const vis2::Vector3f& pTranslation );
    void setOrientation( const vis2::Quaternionf& pOrientation );
    
    event::EventManager& event();
    
    const vis2::Matrix44f& rootTransformMatrix() const;
    
    QVector< VisualBodySegment* >& visualBodySegments();
    QVector< VisualBodyWing* >& visualBodyWings();
    QVector< VisualBoundary* >& visualBoundaries();
    
    VisualBodySegment* visualBodySegment( const base::String& pSegmentName );
    QVector<VisualBodySegment*> visualBodySegments( const base::String& pNamePattern );
    
    VisualBodyWing* visualBodyWing( const vis2::Array< base::String >& pSegmentNames );
    QVector<VisualBodyWing*> visualBodyWings( const base::String& pNamePattern );
    
    VisualBoundary* visualBoundary( const base::String& pBoundaryName );
    QVector<VisualBoundary*> visualBoundaries( const base::String& pNamePattern );
    
    void addSegmentImage( const base::String& pImageFileName );
    void selectSegmentImage( int pImageIndex );
    void addWingImage( const base::String& pImageFileName );
    void selectWingImage( int pImageIndex );
	
    void setLightPos( const vis2::Vector3f& pLightPos );
    void setDiffuseLightScale( float pDiffuseLightScale );
    void setAmbientLightScale( float pAmbientLightScale );
    void setSpecularLightScale( float pSpecularLightScale );
    void setSpecularLightPow( float pSpecularLightPow );
    
	void setCrossSection( const vis2::Array< vis2::Vector3f >& pBodySegmentCrossSection );

	void addWing( BodySegment* pSegment1, BodySegment* pSegment2 );
    void addWing( const vis2::Array< BodySegment* >& pSegments );
    void removeWing( BodySegment* pSegment1, BodySegment* pSegment2 );
    void removeWing( const vis2::Array< BodySegment* >& pSegments );
    
    void setSegmentMovieLoopPoint( unsigned int pLoopPoint );
    void setWingMovieLoopPoint( unsigned int pLoopPoint );
    
    void initialize();
	void update();
    
	void render();
    
    void renderSurface();
    void renderLongWire( float pLineWidthScale = 1.0 );
    void renderTransWire( float pLineWidthScale = 1.0 );
    void renderSkeletons();
    void renderBoundaries();
    void renderBoundaryRegions();
    void renderCollisionContours();
	
//protected:
	vis2::Array< vis2::Vector3f > mBodySegmentCrossSection;
    vis2::Array< vis2::Vector3f > mBodySegmentNormalSection;
    
    vis2::SceneObject* mRootObject;
    vis2::SceneObject* mSegmentRootObject;
    vis2::SceneObject* mWingRootObject;
	vis2::SceneObject* mSkeletonRootObject;
    vis2::SceneObject* mBoundaryRootObject;
    vis2::SceneObject* mCollisionContourRootObject;
    
    vis2::Vector3f mLightPos;
    vis2::Vector1f mDiffuseLightScale;
    vis2::Vector1f mAmbientLightScale;
    vis2::Vector1f mSpecularLightScale;
    vis2::Vector1f mSpecularLightPow;
    
	vis2::TypedImage<unsigned char>* mSegmentImage;
    vis2::TypedImage<unsigned char>* mWingImage;
    
    // segment texture new
    base::String mSegmentImageName;
    ImageArchive mSegmentImages;
    int mSegmentImageIndex;
    bool mSegmentImageIndexChanged;
    
    // wing texture new
    base::String mWingImageName;
    ImageArchive mWingImages;
    int mWingImageIndex;
    bool mWingImageIndexChanged;
    
	QVector< VisualBodySegment* > mVisualBodySegments;
    QVector< VisualBodyWing* > mVisualBodyWings;
    QVector< VisualSkeleton* > mVisualSkeletons;
    QVector< VisualBoundary* > mVisualBoundaries;
    QVector< VisualCollisionContour* > mVisualCollisionContours;
    
    VisualBodySegment mRefVisualBodySegment;
    VisualBodyWing mRefVisualBodyWing;
    
    event::EventManager mEventManager;

    int wingIndex( const vis2::Array< BodySegment* >& pSegments );
};
	
};

#endif