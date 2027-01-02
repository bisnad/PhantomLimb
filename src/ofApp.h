#pragma once

#include "ofMain.h"
#include "dab_pl_com_manager.h"
#include "dab_pl_scene_manager.h"
#include "dab_pl_sim_boundary.h"
#include "dab_pl_sim_spring_simulation.h"
#include "dab_pl_vis_manager.h"

/// Begins with an empty stage. Scenes are opened or built with OSC commands. The mouse turns and zooms the camera.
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
		void createBoundary(); ///< a box for the current creature, which can be switched on
		void toggleAttraction(); ///< pulls the tip of an arm towards a point
		void createSkeletonCreatures(); ///< a dancing skeleton with strings at its head and hands
		void moveSkeleton(); ///< instead of a tracking camera
		void removeCreatures();
		void saveAll(); ///< the simulation and the visualization
		void loadAll();
		void openFile(const std::string& fileName); ///< a creature, simulation, visualization or skeleton format
		void openNextCreature(); ///< in configs/creatures
		void openBody();
		void openNextBody(); ///< a body without a network, for the evolution
		static std::string configPath(const std::string& name); ///< a file or folder in configs, which is in the folder of the project
		std::vector<std::string> sceneFiles() const; ///< in configs/scenes, including those that were added while the app runs
		void setupScenes();
		void openNextScene();
		void onSceneChange(dab::pl::SceneManager::Change change); ///< camera, demonstration and message
		void moveOutlines(); ///< instead of tracked persons
		void toggleEvolution(); ///< evolves the network of the first creature
		void selectFitness(int index); ///< what creatures evolve for
		std::string evolutionText() const;
		void startNetwork(); ///< receives commands and skeletons, and sends the state of creatures
		void toggleGround(); ///< together with gravity
		void applyGravity(); ///< the same acceleration in both media
		bool boxHasFriction() const; ///< creatures can stand on it

		dab::pl::ComManager mComManager;
		dab::pl::VisualizationManager mVisualization;
		bool mPaused = false;
		bool mSkeletonMoves = false;
		float mSkeletonTime = 0.0f;
		int mCreatureIndex = -1;
		int mBodyIndex = -1;

		// scenes
		bool mOutlinesMove = true;
		float mOutlineTime = 0.0f;
		dab::pl::SpringType mBodySpringType = dab::pl::SpringType::Directed;
		int mFitnessIndex = 0;
		bool mFastEvolution = true; ///< as fast as possible, instead of real time
		std::string mMessage;
		std::string mNetworkInfo; ///< the ports
		std::string mNetworkMessage; ///< the ports, or the last error
};
