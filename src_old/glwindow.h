/** \file glwindow.h
 */

#ifndef _glwindow_h_
#define _glwindow_h_

#include <iso_data/iso_data_singleton.h>
#include <QtOpenGL/QtOpenGL>
#include <QtGui/QtGui>

using namespace iso;

class GLPanel;

class GLWindow : public QWidget, public data::Singleton< GLWindow >
{
public:
	GLWindow(QWidget *pParent = 0, const char* pName = 0);
	virtual ~GLWindow();
	
	GLPanel* panel();
	
	void keyPressEvent( QKeyEvent* e);
	void mouseMoveEvent ( QMouseEvent* e );
	void mousePressEvent ( QMouseEvent* e );
	void mouseReleaseEvent ( QMouseEvent* e );
    
    void toggleFullScreen();
	
protected:
	GLPanel* mGLPanel;
	bool mIsFullScreen;
    bool mMousePressed;
};

#endif