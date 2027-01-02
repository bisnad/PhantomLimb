#pragma once

#include "ofMain.h"
#include "dab_pl_com_manager.h"
#include "dab_pl_scene.h"
#include "dab_pl_sim_boundary.h"
#include "dab_pl_sim_spring_simulation.h"
#include "dab_pl_vis_body_renderer.h"
#include "dab_pl_vis_boundary_renderer.h"
#include "dab_pl_vis_post_processing.h"
#include "dab_pl_vis_skeleton_renderer.h"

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
		void createSkeletonCreatures(); ///< a dancing skeleton with strings at its head and hands
		void moveSkeleton(); ///< instead of a tracking camera
		void removeCreatures();
		void saveAll(); ///< the simulation and the visualization
		void loadAll();
		void openFile(const std::string& fileName); ///< a creature, simulation, visualization or skeleton format
		void openNextCreature(); ///< in data/creatures
		void openBody();
		void openNextBody(); ///< a body without a network, for the evolution, or the walker
		void openWalker(); ///< six legs on the ground, with a simple gait
		void followWalker(); ///< moves the camera along
		std::vector<std::string> sceneFiles() const; ///< in data/scenes, including those that were added while the app runs
		void openScene(const std::string& fileName); ///< a simulation for the stage. Keeps the current one if the file is not valid, and throws an exception
		void openNextScene();
		void selectScene(const std::string& name);
		void selectSceneState(const std::string& sceneName, const std::string& stateName); ///< of the current scene if its name is empty
		void closeScene(); ///< brings back the previous settings and look
		void showStage(); ///< camera
		void moveOutlines(); ///< instead of tracked persons
		void changeSceneState(int pState);
		void fadeScene(); ///< between two states
		void toggleEvolution(); ///< evolves the network of the first creature
		void selectFitness(int index); ///< what creatures evolve for
		std::string evolutionText() const;
		void startNetwork(); ///< receives commands and skeletons, and sends the state of creatures
		dab::pl::RenderSettings gatherSettings() const;
		void applySettings(const dab::pl::RenderSettings& settings);
		void toggleGround(); ///< together with gravity
		void applyGravity(); ///< the same acceleration in both media
		void drawGround() const;
		bool boxHasFriction() const; ///< creatures can stand on it
		void applyTexture(); ///< to all creatures, and those that are added later
		void applyRegion();
		void updateGlow(); ///< applies the values that can be changed with the keyboard

		dab::pl::ComManager mComManager;
		dab::pl::BodyRenderer mRenderer;
		dab::pl::BoundaryRenderer mBoundaryRenderer;
		dab::pl::SkeletonRenderer mSkeletonRenderer;
		dab::pl::PostProcessing mPostProcessing;
		ofEasyCam mCamera;
		bool mPaused = false;
		bool mShowSurface = true;
		bool mShowLongLines = false;
		bool mShowCrossLines = true;
		bool mShowTexture = false;
		bool mShowGlow = true;
		bool mShowRegion = false;
		bool mShowSkeleton = true;
		bool mShowBoundaries = true;
		bool mSkeletonMoves = false;
		float mSkeletonTime = 0.0f;
		float mLineWidth = 1.0f;
		int mCreatureIndex = -1;
		int mBodyIndex = -1;

		// scenes
		std::unique_ptr<dab::pl::Scene> mScene; ///< nullptr if none is open
		std::string mSceneFile; ///< the last one that was opened with a key or a command
		std::string mPreviousSimulation; ///< the settings and boundaries before the scene was opened
		std::string mPreviousVisualization;
		bool mOutlinesMove = true;
		float mOutlineTime = 0.0f;
		int mPreviousSceneState = 0;
		int mSceneState = 0;
		float mSceneFade = 1.0f; ///< 1: the state is reached
		float mSceneWidth = 1.0f; ///< of the segments in the file with the look
		float mSceneAlpha = 1.0f; ///< of the segments in the file with the look

		// the medium and ground before the walker was opened
		bool mWalkerOpen = false;
		dab::pl::Medium mPreviousMedium = dab::pl::Medium::Original;
		float mPreviousDrag = 0.0f;
		dab::pl::Ground mPreviousGround;
		std::unique_ptr<dab::pl::Boundary> mPreviousBox; ///< nullptr if there was none
		dab::pl::Vectorf<3> mPreviousGravity = dab::pl::Vectorf<3>::Zero();
		dab::pl::Vectorf<3> mWalkerPosition = dab::pl::Vectorf<3>::Zero();
		dab::pl::SpringType mBodySpringType = dab::pl::SpringType::Directed;
		int mFitnessIndex = 0;
		bool mFastEvolution = true; ///< as fast as possible, instead of real time
		std::string mMessage;
		std::string mNetworkInfo; ///< the ports
		std::string mNetworkMessage; ///< the ports, or the last error
};
