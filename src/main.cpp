#include "ofMain.h"
#include "ofApp.h"

//========================================================================
int main()
{
	// the shaders need OpenGL 3.2, which is also available on macOS
	ofGLFWWindowSettings settings;
	settings.setGLVersion(3, 2);
	settings.setSize(1024, 768);
	settings.numSamples = 8;
	ofCreateWindow(settings);

	ofRunApp(new ofApp());
}
