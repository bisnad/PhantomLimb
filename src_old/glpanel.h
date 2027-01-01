/** \file glpanel.h
 */

#ifndef _glpanel_h_
#define _glpanel_h_

#include <iso_visual2/iso_vis_includes.h>
#include <iso_visual2/iso_vis_syphon_server.h>
#include <QtOpenGL/QtOpenGL>
#include <QtGui/QtGui>
#include <QTime>

#include "body_simulation.h"
#include "body_visualization.h"
#include <iso_event/iso_event_manager.h>

using namespace iso;

#pragma mark GLPanel Definition

class GLPanel : public QGLWidget
{
public:
    friend class SerializeTools;
    
	GLPanel( QWidget* pParent );
    GLPanel( QWidget* pParent, const char* pName);
    ~GLPanel();
	
    void restore( const base::String& pFileName );
    void setupSyphon( const vis2::Vector2ui& pSize, const base::String& pName );
    
	void extendBranch( unsigned int pBranchIndex, const vis2::Vector3f& pDirection, float pDuration );

	event::EventManager& eventManager();
    
    const vis2::Matrix44f* viewMatrix() const;
    void setViewScale( const vis2::Vector3f& pViewScale );
    void setViewTranslation( const vis2::Vector3f& pViewTranslation );
    
    void setBGColor( const vis2::Vector4f& pBGColor );
    void setHrSurfaceScale(float pScale );
    void setLrSurfaceScale(float pScale );
    void setHrTransWireScale(float pScale );
    void setLrTransWireScale(float pScale );
    void setHrLongWireScale(float pScale );
    void setLrLongWireScale(float pScale );
    void setBlurHrSurfaceScale(float pScale );
    void setBlurLrSurfaceScale(float pScale );
    void setBlurHrTransWireScale(float pScale );
    void setBlurLrTransWireScale(float pScale );
    void setBlurHrLongWireScale(float pScale );
    void setBlurLrLongWireScale(float pScale );
    void setHRLineWidthScale(float pScale);
	void setLRLineWidthScale(float pScale);
    void setFinalScale(float pScale);
    void showSkeleton(bool pShowSkeleton);
    void toggleRenderSkeletons();
    void toggleRenderBoundaries();
    void toggleRenderCollisionContours();
    
	void update();
		
protected:
	void initializeGL();
    void paintGL();
    void resizeGL( int w, int h );
	void timerEvent( QTimerEvent * );
	
	int mTimerId;
	vis2::Arrayi mWindowSize;
    vis2::Vector3f mViewScale;
    vis2::Vector3f mViewTranslation;
    vis2::VisMatrix44f* mViewMatrix;
    
	vis2::Vector4f mBackgroundColor;
	bool mToggleFullScreen;
	
	int mEventUpdateInterval;
	int mEventUpdateStep;
	
	QTime mTime;
	
    void createFieldObjects();
	void createBranchObjects();
	void createPostProcObject();
    
    // post proc stuff
    vis2::SceneObject* mPostProcObject;
    vis2::GLFrameBuffer* mHR_SurfaceFB; // high resolution surface rendering image
	vis2::GLFrameBuffer* mLR_SurfaceFB; // low resolution surface rendering image
	vis2::GLFrameBuffer* mHR_TransWireFB; // high resolution transveral wire rendering image
	vis2::GLFrameBuffer* mLR_TransWireFB; // low resolution transversal wire rendering image
	vis2::GLFrameBuffer* mHR_LongWireFB; // high resolution longitudinal wire rendering image
	vis2::GLFrameBuffer* mLR_LongWireFB; // low resolution longitudinal wire rendering image
    
    vis2::GLFrameBuffer* mBoundaryRegionFB;
    vis2::GLFrameBuffer* mSkeletonFB;
    
    vis2::Vector1f* mHrSurfaceScale;
	vis2::Vector1f* mLrSurfaceScale;
	vis2::Vector1f* mHrTransWireScale;
	vis2::Vector1f* mLrTransWireScale;
	vis2::Vector1f* mHrLongWireScale;
	vis2::Vector1f* mLrLongWireScale;
	vis2::Vector1f* mBlurHrSurfaceScale;
	vis2::Vector1f* mBlurLrSurfaceScale;
	vis2::Vector1f* mBlurHrTransWireScale;
	vis2::Vector1f* mBlurLrTransWireScale;
	vis2::Vector1f* mBlurHrLongWireScale;
	vis2::Vector1f* mBlurLrLongWireScale;
    vis2::Vector1f* mFinalScale;
    vis2::Vector4f* mBGColor;
    
    float mHRLineWidthScale;
    float mLRLineWidthScale;
    bool mRenderSkeletons;
    bool mRenderBoundaries;
    bool mRenderCollisionContours;
	
	// for the moment, the event system is here
	event::EventManager mEventManager;
	
	bool mUpdateLock;
	
	// debug
	int mExtendCount;
    vis2::Vector3ui mFieldRandIndex;
    vis2::Vector3f mFieldRandVector;
    
    bool mRestore;
    base::String mRestoreFileName;
    
    // syphon stuff
    void initSyphon();
    void updateSyphon();
    vis2::Vector2i mSyphonTextureSize;
    base::String mSyphonName;
    vis2::GLFrameBuffer* mFB; // frame buffer
    vis2::TypedImage<unsigned char>* mSyphonImage;
    vis2::syphonServer* mSyphonServer;
};

#endif