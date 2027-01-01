#pragma once

#include "ofMain.h"
#include "dab_pl_vis_body_renderer.h"

/// Shows a simple creature. The mouse turns and zooms the camera.
class ofApp : public ofBaseApp
{
	public:
		void setup() override;
		void update() override;
		void draw() override;
		void keyPressed(int key) override;

	protected:
		void createCreature();

		dab::pl::BodyRenderer mRenderer;
		ofEasyCam mCamera;
		bool mPaused = false;
		bool mShowSurface = true;
		bool mShowLongLines = false;
		bool mShowCrossLines = true;
		bool mShowTexture = false;
		float mLineWidth = 1.0f;
};
