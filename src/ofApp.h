#pragma once

#include "ofMain.h"
#include "dab_pl_vis_body_renderer.h"
#include "dab_pl_vis_boundary_renderer.h"
#include "dab_pl_vis_post_processing.h"

/// Shows a simple creature. The mouse turns and zooms the camera.
class ofApp : public ofBaseApp
{
	public:
		void setup() override;
		void update() override;
		void draw() override;
		void keyPressed(int key) override;
		void windowResized(int w, int h) override;
		void dragEvent(ofDragInfo info) override; ///< opens files that are dropped on the window

	protected:
		void createCreature();
		void createBoundary();
		void toggleAttraction(); ///< pulls the tip of an arm towards a point
		void removeCreatures();
		void saveAll(); ///< the simulation and the visualization
		void loadAll();
		void openFile(const std::string& fileName); ///< a creature, simulation or visualization
		void openNextCreature(); ///< in data/creatures
		void updateGlow(); ///< applies the values that can be changed with the keyboard

		dab::pl::BodyRenderer mRenderer;
		dab::pl::BoundaryRenderer mBoundaryRenderer;
		dab::pl::PostProcessing mPostProcessing;
		ofEasyCam mCamera;
		bool mPaused = false;
		bool mShowSurface = true;
		bool mShowLongLines = false;
		bool mShowCrossLines = true;
		bool mShowTexture = false;
		bool mShowGlow = true;
		bool mShowRegion = false;
		float mLineWidth = 1.0f;
		int mCreatureIndex = -1;
		std::string mMessage;
};
