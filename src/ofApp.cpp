#include "ofApp.h"
#include "dab_pl_evo_exception.h"
#include "dab_pl_evo_manager.h"
#include "dab_pl_evo_movement_fitness.h"
#include "dab_pl_evo_creature.h"
#include "dab_pl_evo_network_builder.h"
#include "dab_pl_evo_walker_builder.h"
#include "dab_pl_math_tools.h"
#include "dab_pl_osc_message.h"
#include "dab_pl_serialize_tools.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_dir_motor.h"
#include "dab_pl_sim_neural_simulation.h"
#include "dab_pl_sim_neuron.h"
#include "dab_pl_sim_point_attraction.h"
#include "dab_pl_sim_spring_simulation.h"
#include "dab_pl_vis_body_visualization.h"

using namespace dab::pl;

//--------------------------------------------------------------
void ofApp::setup()
{
	ofSetFrameRate(33); // as in the original software
	ofBackground(0);

	if (!mRenderer.setup()) ofLogError("ofApp") << "shaders or textures are missing in " << ofToDataPath("", true);

	if (!mBoundaryRenderer.setup()) ofLogError("ofApp") << "boundaries can't be drawn";
	if (!mSkeletonRenderer.setup()) ofLogError("ofApp") << "skeletons can't be drawn";
	if (!mPostProcessing.setup(ofGetWidth(), ofGetHeight())) ofLogError("ofApp") << "the glow and focus effects are not available";
	updateGlow();
	mPostProcessing.focus().mDistance = 0.9f;
	mPostProcessing.focus().mFalloff = 0.4f;

	mCamera.setNearClip(0.01f);
	mCamera.setFarClip(100.0f);
	mCamera.setPosition(0.0f, 0.65f, 0.85f);
	mCamera.lookAt(glm::vec3(0.0f, 0.05f, 0.0f));

	createCreature();
	createBoundary();
	BodyVisualization::get().update();
	applyTexture();
	applyRegion();
	startNetwork();
	selectFitness(0);
}

//--------------------------------------------------------------
void ofApp::startNetwork()
{
	mComManager.setErrorFunction([this](const std::string& error)
	{
		mNetworkMessage = error;
		ofLogWarning("ofApp") << error;
	});
	mComManager.controlListener().setDataFolder(ofToDataPath("", true));
	mComManager.controlListener().setRenderFunctions([this] { return gatherSettings(); }, [this](const RenderSettings& settings) { applySettings(settings); });

	mComManager.controlListener().setSceneFunctions([this](const std::string& scene) { selectScene(scene); }, [this](const std::string& scene, const std::string& state) { selectSceneState(scene, state); });

	try
	{
		mComManager.controlListener().setSkeletonFormat(0, "Kinect");
	}
	catch (const std::runtime_error& exception)
	{
		// the built-in format is the same
		ofLogWarning("ofApp") << exception.what();
	}

	try
	{
		mComManager.listenToCommands();
		mComManager.listenToSkeletons();
		mNetworkMessage = mNetworkInfo = "OSC: commands at port " + ofToString(ComManager::sControlPort) + ", skeletons at port " + ofToString(ComManager::sSkeletonPort);
		for (const std::string name : { "BodySender", "CollisionSender" }) mComManager.sender().addSender(name, "127.0.0.1", ComManager::sSendPort);
	}
	catch (const OscException& exception)
	{
		mNetworkMessage = exception.what();
		ofLogError("ofApp") << mNetworkMessage;
	}
}

//--------------------------------------------------------------
/// A jellyfish: arms around a short body, with wings in between. The arms bend together.
void ofApp::createCreature()
{
	const int armCount = 8;
	const int armSpringCount = 8;
	const int motorCount = 4; // per arm
	const float springLength = 0.05f;

	SpringSimulation3D::get().setGravity(Vectorf<3>::Zero());

	BodyVisualization& visualization = BodyVisualization::get();
	visualization.defaultSegmentStyle().mColor = { { 0.6f, 0.85f, 1.0f, 1.0f } };
	visualization.defaultSegmentStyle().mTextureScale = Vectorf<2>(0.05f, 1.0f / 6.0f);
	visualization.defaultSegmentStyle().mTextureAlphaScale = 0.0f;
	visualization.defaultWingStyle().mColor = { { 0.3f, 0.5f, 1.0f, 0.5f } };
	visualization.defaultWingStyle().mTextureAlphaScale = 0.0f;
	visualization.defaultWingStyle().mTextureScale = Vectorf<2>(1.0f / 8.0f, 1.0f / 64.0f);

	// its activity increases slowly until it fires
	new Neuron("pulse", 0.0f, 0.0f, 1.0f, 0.012f, 0.0f, 1.0f, 1.0f, 1);

	const Vectorf<3> down(0.0f, -1.0f, 0.0f);

	BodySegment* body = new BodySegment("body", Vectorf<3>(0.0f, 0.1f, 0.0f), Vectorf<3>(0.0f, springLength, 0.0f), 4.0f, 4.0f);
	body->fixRoot(true);

	std::vector<BodySegment*> arms;
	for (int aI = 0; aI < armCount; ++aI)
	{
		const std::string name = "arm" + ofToString(aI);
		const float angle = TWO_PI * aI / armCount;
		const Vectorf<3> direction(cos(angle), 0.2f, sin(angle));
		const Vectorf<3> relDirection = MathTools::abs2relDirection(Vectorf<3>(0.0f, 1.0f, 0.0f), direction.normalized());

		BodySegment* arm = new BodySegment(name, body, 1, relDirection * springLength, 4.0f, 3.0f);
		for (int sI = 1; sI < armSpringCount; ++sI) arm->extend(Vectorf<3>(springLength, 0.0f, 0.0f), 3.0f * (1.0f - static_cast<float>(sI) / armSpringCount));
		arms.push_back(arm);

		// the directions of a motor are relative to the previous spring
		const Vectorf<3> relaxed(1.0f, 0.0f, 0.0f);
		const Vectorf<3> bent = (relaxed + 0.9f * MathTools::abs2relDirection(direction.normalized(), down)).normalized();
		for (int mI = 0; mI < motorCount; ++mI)
		{
			DirMotor* motor = new DirMotor(name + "_motor" + ofToString(mI), "pulse", name, mI + 1);
			motor->setMinDirection(relaxed);
			motor->setMaxDirection(bent);
			motor->setEffectScale(0.2f);
		}
	}

	for (int aI = 0; aI < armCount; ++aI) visualization.addWing({ arms[aI], arms[(aI + 1) % armCount] });
}

//--------------------------------------------------------------
/// A box that is smaller than the creature. It is switched off at the beginning.
void ofApp::createBoundary()
{
	Boundary box("box", { { -0.28f, -0.3f }, { 0.28f, -0.3f }, { 0.28f, 0.3f }, { -0.28f, 0.3f } });
	box.setDepth(-0.28f, 0.28f);
	box.setRepulsionActive(true);
	box.setRepulsionDistance(0.04f);
	box.setRepulsionAmount(0.2f);
	box.setActive(false);

	BodySimulation::get().addBoundary(box);
	BodySimulation::get().addBoundaryAssignment("box");
}

//--------------------------------------------------------------
void ofApp::toggleAttraction()
{
	BodySimulation& simulation = BodySimulation::get();

	if (simulation.pointAttraction("attraction") != nullptr) simulation.removePointAttractions();
	else if (!simulation.bodySegments().empty()) new PointAttraction("attraction", simulation.bodySegments()[std::min<size_t>(3, simulation.bodySegments().size() - 1)]->name(), 8, Vectorf<3>(0.1f, 0.2f, 0.15f), 0.05f);
}

//--------------------------------------------------------------
void ofApp::createSkeletonCreatures()
{
	removeCreatures();
	BodySimulation& simulation = BodySimulation::get();
	if (simulation.skeletons().empty()) simulation.addSkeletons(1);
	mSkeletonMoves = true;
	mShowSkeleton = true;
	moveSkeleton();

	const SkeletonJoint joints[][2] = {
		{ SkeletonJoint::Neck, SkeletonJoint::Head },
		{ SkeletonJoint::LeftElbow, SkeletonJoint::LeftHand },
		{ SkeletonJoint::RightElbow, SkeletonJoint::RightHand } };

	for (int sI = 0; sI < 3; ++sI)
	{
		const std::string name = "string" + ofToString(sI);
		BodySegment* segment = new BodySegment(name, simulation.skeleton(0)->jointPosition(joints[sI][1]));
		for (int i = 0; i < 12; ++i) segment->extend(Vectorf<3>(0.02f, 0.0f, 0.0f), 3.0f * (1.0f - i / 12.0f));

		new SkeletonAttachment(name + "_attachment", name, 0, 0, joints[sI][0], joints[sI][1], 0.0f);
	}

	mCamera.setPosition(0.0f, 0.0f, 1.1f);
	mCamera.lookAt(glm::vec3(0.0f, 0.0f, 0.0f));
}

//--------------------------------------------------------------
void ofApp::moveSkeleton()
{
	mSkeletonTime += 1.0f / 60.0f;
	const float sway = 0.04f * sin(mSkeletonTime * 2.0f);

	SkeletonTrackData data;
	data.mValid = true;
	// in scenes that also use the outline, the person walks slowly to and fro
	const float walk = mScene != nullptr && mScene->usesOutlines() ? 0.12f * sin(mSkeletonTime * 0.3f) : 0.0f;
	// on the stage, the person is larger, in the middle of the front half, and y points downwards
	const auto set = [&](SkeletonJoint joint, float x, float y, float z)
	{
		data.position(joint) = mScene != nullptr ? Vectorf<3>(0.5f + walk + 1.5f * x, 1.0f - 1.5f * y, 1.5f * z) : Vectorf<3>(x, y, z);
	};
	set(SkeletonJoint::Torso, sway, 0.0f, 0.0f);
	set(SkeletonJoint::Neck, sway * 1.3f, 0.13f, 0.0f);
	set(SkeletonJoint::Head, sway * 1.8f, 0.2f, 0.0f);

	for (int side : { -1, 1 })
	{
		const bool left = side < 0;
		const float upperArm = 0.5f * sin(mSkeletonTime * 2.0f + (left ? 0.0f : 1.5f));
		const float lowerArm = upperArm + 0.8f * sin(mSkeletonTime * 3.0f);
		const float shoulder = sway * 1.3f + side * 0.07f;
		const float elbowX = shoulder + side * 0.1f * cos(upperArm);
		const float elbowY = 0.11f + 0.1f * sin(upperArm);
		set(left ? SkeletonJoint::LeftShoulder : SkeletonJoint::RightShoulder, shoulder, 0.11f, 0.0f);
		set(left ? SkeletonJoint::LeftElbow : SkeletonJoint::RightElbow, elbowX, elbowY, 0.0f);
		set(left ? SkeletonJoint::LeftHand : SkeletonJoint::RightHand, elbowX + side * 0.1f * cos(lowerArm), elbowY + 0.1f * sin(lowerArm), 0.05f * sin(mSkeletonTime));
		set(left ? SkeletonJoint::LeftHip : SkeletonJoint::RightHip, sway * 0.8f + side * 0.045f, -0.07f, 0.0f);
		set(left ? SkeletonJoint::LeftKnee : SkeletonJoint::RightKnee, sway * 0.5f + side * 0.055f, -0.2f, 0.02f);
		set(left ? SkeletonJoint::LeftFoot : SkeletonJoint::RightFoot, side * 0.055f, -0.33f, 0.0f);
	}

	BodySimulation::get().updateSkeleton(data);
}

//--------------------------------------------------------------
void ofApp::removeCreatures()
{
	EvolutionManager::get().stop();
	mSkeletonMoves = false;
	BodySimulation::get().removeSkeletons();
	BodySimulation::get().removeBodySegments();
	NeuralSimulation::get().removeNeurons();

	if (mWalkerOpen)
	{
		SpringSimulation3D& simulation = SpringSimulation3D::get();
		simulation.setMedium(mPreviousMedium);
		simulation.setDrag(mPreviousDrag);
		simulation.ground() = mPreviousGround;
		simulation.setGravity(mPreviousGravity);
		if (mPreviousBox != nullptr) BodySimulation::get().addBoundary(*mPreviousBox);
		else BodySimulation::get().removeBoundary("box");
		mWalkerOpen = false;
	}

	closeScene();
}

//--------------------------------------------------------------
std::vector<std::string> ofApp::sceneFiles() const
{
	ofDirectory folder("scenes");
	folder.allowExt("json");
	folder.listDir();
	folder.sort();

	std::vector<std::string> files;
	for (const ofFile& file : folder.getFiles()) files.push_back(file.getFileName());
	return files;
}

//--------------------------------------------------------------
void ofApp::openNextScene()
{
	const std::vector<std::string> files = sceneFiles();
	if (files.empty())
	{
		mMessage = "there are no files in " + ofToDataPath("scenes");
		return;
	}

	// a file that can't be opened is not tried again next time
	const auto next = std::upper_bound(files.begin(), files.end(), mSceneFile);
	mSceneFile = next == files.end() ? files.front() : *next;
	try
	{
		openScene(mSceneFile);
	}
	catch (const std::runtime_error& exception)
	{
		mMessage = exception.what();
		ofLogError("ofApp") << mMessage;
	}
}

//--------------------------------------------------------------
void ofApp::selectScene(const std::string& name)
{
	openScene(Scene::findFile(ofToDataPath("", true), sceneFiles(), name));
	if (!mNetworkInfo.empty()) mNetworkMessage = mNetworkInfo; // the last error doesn't matter any more
}

//--------------------------------------------------------------
void ofApp::selectSceneState(const std::string& sceneName, const std::string& stateName)
{
	if (sceneName.empty() && mScene == nullptr) throw OscException("no scene is open");

	// a scene that is open already continues
	std::string file;
	if (!sceneName.empty()) file = Scene::findFile(ofToDataPath("", true), sceneFiles(), sceneName);
	const bool open = !file.empty() && (mScene == nullptr || mScene->fileName() != file);

	// finds the state before anything changes
	std::unique_ptr<Scene> newScene;
	if (open) newScene = Scene::create(ofToDataPath("", true), file);
	const Scene& scene = open ? *newScene : *mScene;
	const int state = scene.findState(stateName);
	if (state < 0)
	{
		std::string names;
		for (int i = 0; i < scene.stateCount(); ++i) names += (i == 0 ? "" : ", ") + scene.stateName(i);
		throw OscException("the scene '" + scene.name() + "' has no state '" + stateName + "'. These exist: " + names);
	}

	if (open) openScene(file);
	changeSceneState(state);
	if (!mNetworkInfo.empty()) mNetworkMessage = mNetworkInfo;
}

//--------------------------------------------------------------
void ofApp::openScene(const std::string& fileName)
{
	std::unique_ptr<Scene> newScene = Scene::create(ofToDataPath("", true), fileName);
	mSceneFile = fileName;

	removeCreatures();
	SerializeTools& tools = SerializeTools::get();
	try
	{
		mPreviousSimulation = tools.serializeSimulation();
		mPreviousVisualization = tools.serializeVisualization(gatherSettings());
		mScene = std::move(newScene);
		Scene& scene = *mScene;
		BodySimulation::get().removeBoundaries();
		BodyVisualization::get().defaultSegmentStyle().mWidthScale = 6.0f; // the segments of the original creatures are thin
		scene.build();

		// the look of all original scenes
		BodyVisualization::get().update(); // creates the visual segments
		RenderSettings settings = tools.restoreVisualization(ofToDataPath("visualizations/visSave.json", true));
		settings.mLight = gatherSettings().mLight; // not part of these files
		settings.mShowBoundaries = mShowBoundaries;
		applySettings(settings);

		// the file contains only the first 16 creatures, and the others look the same
		const auto& segments = BodyVisualization::get().visualBodySegments();
		for (size_t i = 1; i < segments.size(); ++i) segments[i]->style() = segments[0]->style();
		if (!segments.empty()) BodyVisualization::get().defaultSegmentStyle() = segments[0]->style(); // for parts that break off later
		mSceneAlpha = segments.empty() ? 1.0f : segments[0]->style().mColor[3];
		mSceneWidth = segments.empty() ? 1.0f : segments[0]->style().mWidthScale;
		for (const auto& segment : segments)
		{
			segment->style().mColor[3] = mSceneAlpha * scene.segmentAlpha(segment->name(), 0);
			segment->style().mWidthScale = mSceneWidth * scene.widthScale(0);
		}

		mOutlineTime = 0.0f;
		mPreviousSceneState = mSceneState = 0;
		mSceneFade = 1.0f;
		showStage();
		mSkeletonMoves = scene.usesSkeletons() && mOutlinesMove && !mComManager.skeletonsReceived();
		if (mSkeletonMoves) mSkeletonTime = 0.0f;
		mMessage = "scene: " + scene.name() + (scene.usesSkeletons()
			? ". A demo dancer moves until you press y, or until a tracker sends a skeleton. j shows the skeleton."
			: scene.usesOutlines() ? ". Outlines of persons move through it until you press y, and can be set with OSC." : ".");
		if (scene.stateCount() > 1) mMessage += " 1 to " + ofToString(scene.stateCount()) + ": states.";
	}
	catch (const std::runtime_error& exception)
	{
		const std::string problem = exception.what();
		removeCreatures(); // a part of the scene can exist already
		throw std::runtime_error("scene file " + fileName + ": " + problem);
	}
}

//--------------------------------------------------------------
void ofApp::closeScene()
{
	if (mScene == nullptr) return;
	mScene.reset();
	mMessage.clear();

	BodySimulation::get().removeBoundaries();
	try
	{
		SerializeTools::get().deserializeSimulation(mPreviousSimulation);
		RenderSettings settings = SerializeTools::get().deserializeVisualization(mPreviousVisualization);
		settings.mLight = gatherSettings().mLight; // not part of these files
		settings.mShowBoundaries = mShowBoundaries;
		applySettings(settings);
	}
	catch (const std::runtime_error& exception)
	{
		ofLogError("ofApp") << "the settings before the scene can't be restored: " << exception.what();
	}

	mCamera.setFov(60.0f);
	mCamera.setTarget(glm::vec3(0.0f, 0.0f, 0.0f));
	mCamera.setPosition(0.0f, 0.65f, 0.85f);
	mCamera.lookAt(glm::vec3(0.0f, 0.05f, 0.0f));
}

//--------------------------------------------------------------
void ofApp::showStage()
{
	// the whole stage is visible in windows of any shape
	const glm::vec3 center(0.5f * Scene::width(), 0.5f * Scene::height(), 0.0f);
	const float aspect = static_cast<float>(ofGetWidth()) / std::max(1, ofGetHeight());
	const float height = std::max(Scene::height(), Scene::width() / aspect);
	mCamera.setFov(2.0f); // from far away, so that it looks flat, as in the original software
	const float distance = 0.5f * height / std::tan(0.5f * ofDegToRad(mCamera.getFov()));
	mCamera.setTarget(center);
	// the original view: x points to the right and y downwards
	mCamera.setPosition(center - glm::vec3(0.0f, 0.0f, distance));
	mCamera.lookAt(center, glm::vec3(0.0f, -1.0f, 0.0f));
}

//--------------------------------------------------------------
void ofApp::changeSceneState(int pState)
{
	if (mScene == nullptr) return;
	const Scene& scene = *mScene;
	if (pState >= scene.stateCount() || pState == mSceneState) return;

	if (mSceneFade < 1.0f) // finish the last fade
	{
		mSceneFade = 0.99999f;
		fadeScene();
	}
	mPreviousSceneState = mSceneState;
	mSceneState = pState;
	mSceneFade = 0.0f;
	mMessage = "scene: " + scene.name() + ", state " + ofToString(pState + 1) + ": " + scene.stateName(pState);
}

//--------------------------------------------------------------
void ofApp::fadeScene()
{
	if (mScene == nullptr || mSceneFade >= 1.0f) return;
	const Scene& scene = *mScene;
	mSceneFade = std::min(1.0f, mSceneFade + 1.0f / (33.0f * std::max(0.01f, scene.fadeTime(mSceneState))));
	scene.applyState(mPreviousSceneState, mSceneState, mSceneFade);

	const float fromWidth = scene.widthScale(mPreviousSceneState);
	const float toWidth = scene.widthScale(mSceneState);
	for (const auto& segment : BodyVisualization::get().visualBodySegments())
	{
		if (fromWidth != toWidth) segment->style().mWidthScale = mSceneWidth * (fromWidth + (toWidth - fromWidth) * mSceneFade);

		const float from = scene.segmentAlpha(segment->name(), mPreviousSceneState);
		const float to = scene.segmentAlpha(segment->name(), mSceneState);
		if (from != to) segment->style().mColor[3] = mSceneAlpha * (from + (to - from) * mSceneFade); // keeps colors from OSC commands otherwise
	}
}

//--------------------------------------------------------------
void ofApp::moveOutlines()
{
	if (mScene == nullptr || !mOutlinesMove || !mScene->usesOutlines()) return;
	mOutlineTime += 1.0f / 33.0f;

	// one person in each half of the stage, who walks from side to side. If there is a dancer, this is the one in the front
	const Skeleton* dancer = mScene->usesSkeletons() ? BodySimulation::get().skeleton(0) : nullptr;
	for (int half = 0; half < (dancer != nullptr ? 1 : 2); ++half)
	{
		Boundary* boundary = BodySimulation::get().boundary(Scene::trackBoundaryName(5 * half));
		if (boundary == nullptr) continue;

		float x = half + 0.5f - 0.6f * std::cos(mOutlineTime * (half == 0 ? 0.4f : 0.3f));
		if (dancer != nullptr) x = dancer->jointPosition(SkeletonJoint::Torso).x();
		std::vector<Vectorf<2>> vertices;
		for (int i = 0; i < 24; ++i)
		{
			const float angle = TWO_PI * i / 24;
			vertices.push_back(Vectorf<2>(x + 0.1f * std::cos(angle), 1.05f + 0.55f * std::sin(angle)));
		}
		boundary->setVertices(vertices);
		boundary->setActive(true);
	}
}

//--------------------------------------------------------------
RenderSettings ofApp::gatherSettings() const
{
	RenderSettings settings;
	mRenderer.gatherSettings(settings);
	mPostProcessing.gatherSettings(settings);
	settings.mShowSkeletons = mShowSkeleton;
	settings.mShowBoundaries = mShowBoundaries;
	return settings;
}

//--------------------------------------------------------------
void ofApp::applySettings(const RenderSettings& settings)
{
	mRenderer.applySettings(settings);
	mPostProcessing.applySettings(settings);
	mShowSkeleton = settings.mShowSkeletons;
	mShowBoundaries = settings.mShowBoundaries;
}

//--------------------------------------------------------------
void ofApp::saveAll()
{
	try
	{
		ofDirectory::createDirectory("saved", true, true);
		SerializeTools::get().saveSimulation(ofToDataPath("saved/simulation.json"));
		SerializeTools::get().saveVisualization(ofToDataPath("saved/visualization.json"), gatherSettings());
		mMessage = "saved";
	}
	catch (const SerializeException& exception)
	{
		mMessage = exception.what();
	}
}

//--------------------------------------------------------------
void ofApp::loadAll()
{
	openFile(ofToDataPath("saved/simulation.json"));
	if (ofFile::doesFileExist("saved/visualization.json")) openFile(ofToDataPath("saved/visualization.json"));
}

//--------------------------------------------------------------
void ofApp::openFile(const std::string& fileName)
{
	SerializeTools& tools = SerializeTools::get();

	try
	{
		const std::string text = ofBufferFromFile(fileName).getText();
		std::string note;

		if (text.find("\"GLPanelSettings\"") != std::string::npos)
		{
			RenderSettings settings = tools.deserializeVisualization(text);
			// not part of these files
			settings.mLight = gatherSettings().mLight;
			settings.mShowBoundaries = mShowBoundaries;
			applySettings(settings);
		}
		else if (text.find("\"GeneDescriptions\"") != std::string::npos)
		{
			// a generation of an evolution, which needs the creature it belongs to
			if (BodySimulation::get().bodySegments().empty()) throw EvolutionException("open a creature of this evolution first");
			EvolutionManager& evolution = EvolutionManager::get();
			evolution.stop();
			evolution.setFolder(""); // the files of this evolution are kept as they are
			evolution.resume(BodySimulation::get().bodySegments().front()->name(), fileName);
		}
		else if (text.find("\"SimulationSettings\"") != std::string::npos)
		{
			SerializeFormat::readSimulation(text); // if this fails, the current creatures are kept
			removeCreatures();
			BodySimulation::get().removeBoundaries();
			tools.deserializeSimulation(text);
		}
		else if (text.find("\"jointNames\"") != std::string::npos)
		{
			// for the next tracking data. Simulations can also contain formats, so they are recognised before.
			const auto format = SkeletonFormat::load(fileName);
			mComManager.skeletonTracker().setFormat(0, format);
			for (const std::string& warning : format->warnings()) ofLogWarning("ofApp") << ofFilePath::getFileName(fileName) << ": " << warning;
			if (!format->warnings().empty()) note = ". Warning: " + format->warnings().front();
		}
		else
		{
			const CreatureData creature = SerializeFormat::readCreature(text);
			removeCreatures();
			// the segments of the original creatures are thin
			BodyVisualization::get().defaultSegmentStyle().mWidthScale = 6.0f;
			tools.deserializeCreature(text, "creature0", Vectorf<3>::Zero(), Vectorf<3>::Zero(), 1.0f);
			BodySimulation::get().addBoundaryAssignment("box");

			mCamera.setTarget(glm::vec3(0.0f, 0.0f, 0.0f));
			// look at the creature from the front
			Eigen::AlignedBox3f box;
			for (const MassPointData& point : creature.mMassPoints) box.extend(point.mPosition);
			mCamera.setPosition(0.0f, 0.0f, std::max(0.05f, box.isEmpty() ? 0.0f : box.diagonal().norm()) * 1.2f);
			mCamera.lookAt(glm::vec3(0.0f, 0.0f, 0.0f));
		}
		mMessage = "loaded " + ofFilePath::getFileName(fileName) + note;
	}
	catch (const std::runtime_error& exception) // of the serialization or the evolution
	{
		mMessage = ofFilePath::getFileName(fileName) + ": " + exception.what();
		ofLogError("ofApp") << mMessage;
	}
}

//--------------------------------------------------------------
void ofApp::openNextCreature()
{
	ofDirectory directory("creatures");
	directory.allowExt("json");
	directory.listDir();
	directory.sort();
	if (directory.size() == 0) return;

	mCreatureIndex = (mCreatureIndex + 1) % static_cast<int>(directory.size());
	openFile(directory.getPath(mCreatureIndex));
}

//--------------------------------------------------------------
void ofApp::openNextBody()
{
	mBodyIndex = (mBodyIndex + 1) % 4;
	if (mBodyIndex == 3) openWalker();
	else openBody();
}

//--------------------------------------------------------------
void ofApp::openWalker()
{
	removeCreatures();

	SpringSimulation3D& simulation = SpringSimulation3D::get();
	mPreviousMedium = simulation.medium();
	mPreviousDrag = simulation.drag();
	mPreviousGround = simulation.ground();
	mPreviousGravity = simulation.gravity();
	mWalkerOpen = true;

	// nearly no resistance, as in air
	simulation.setMedium(Medium::Physical);
	simulation.setDrag(0.05f);
	simulation.ground() = Ground();

	// another box, with a floor and walls that have friction
	const Boundary* box = BodySimulation::get().boundary("box");
	mPreviousBox.reset(box != nullptr ? new Boundary(*box) : nullptr);
	BodySimulation::get().addBoundary(WalkerBuilder::box("box", 0.0f));
	applyGravity();

	BodyVisualization::get().defaultSegmentStyle().mWidthScale = 1.0f;
	WalkerBuilder::buildBody("creature0_", 0.0f);
	WalkerBuilder::buildGait("creature0_");
	BodySimulation::get().addBoundaryAssignment("box");
	mWalkerPosition = Creature("creature0_segment0").center();

	mCamera.setTarget(glm::vec3(0.0f, 0.0f, 0.0f));
	mCamera.setPosition(0.25f, 0.2f, 0.4f);
	mCamera.lookAt(glm::vec3(0.0f, 0.0f, 0.0f));
	mMessage = "this body walks in a box with a simple gait. Press v to let it evolve, and m before that to choose what it should achieve.";
}

//--------------------------------------------------------------
void ofApp::followWalker()
{
	if (!mWalkerOpen || BodySimulation::get().bodySegment("creature0_segment0") == nullptr) return;

	const Vectorf<3> position = Creature("creature0_segment0").center();
	const glm::vec3 movement(position.x() - mWalkerPosition.x(), 0.0f, position.z() - mWalkerPosition.z());
	mWalkerPosition = position;
	// the camera controls the position itself while a mouse button is pressed
	if (!std::isfinite(glm::length(movement)) || ofGetMousePressed()) return;

	const glm::quat orientation = mCamera.getOrientationQuat();
	mCamera.setTarget(mCamera.getTarget().getPosition() + movement);
	mCamera.setPosition(mCamera.getPosition() + movement);
	mCamera.setOrientation(orientation);
}

//--------------------------------------------------------------
/// Simple bodies of the original software: a worm, a creature with six legs, and a star.
void ofApp::openBody()
{
	removeCreatures();
	applyGravity();
	BodyVisualization::get().defaultSegmentStyle().mWidthScale = 1.0f;
	BodySegment::configureSpringType(mBodySpringType);

	const float springLength = 0.03f;
	const Vectorf<3> forward(springLength, 0.0f, 0.0f);
	const auto extend = [&](BodySegment* segment, int count)
	{
		for (int i = 0; i < count; ++i) segment->extend(forward, 3.0f * (1.0f - 0.5f * (i + 1) / count));
	};

	BodySegment* trunk = new BodySegment("creature0_segment0", Vectorf<3>(-0.06f, 0.0f, 0.0f), forward, 2.0f, 3.0f);
	if (mBodyIndex == 0) extend(trunk, 7);
	else if (mBodyIndex == 1)
	{
		extend(trunk, 3);
		for (int legIndex = 0; legIndex < 6; ++legIndex)
		{
			const float side = legIndex % 2 == 0 ? 1.0f : -1.0f;
			extend(new BodySegment("creature0_segment" + ofToString(legIndex + 1), trunk, 1 + legIndex / 2, Vectorf<3>(0.0f, side * springLength, 0.0f), 3.0f, 3.0f), 2);
		}
	}
	else
	{
		for (int armIndex = 1; armIndex < 6; ++armIndex)
		{
			// relative to the trunk, which ends in the middle of the star
			const float angle = PI + TWO_PI * armIndex / 6.0f;
			extend(new BodySegment("creature0_segment" + ofToString(armIndex), trunk, 1, Vectorf<3>(cos(angle), sin(angle), 0.0f) * springLength, 3.0f, 3.0f), 3);
		}
	}

	BodySegment::configureSpringType(SpringType::Directed);

	BodySimulation::get().addBoundaryAssignment("box");
	mCamera.setTarget(glm::vec3(0.0f, 0.0f, 0.0f));
	mCamera.setPosition(0.0f, 0.0f, 1.0f);
	mCamera.lookAt(glm::vec3(0.0f, 0.0f, 0.0f));
	mMessage = "this body with " + std::string(mBodySpringType == SpringType::Angled ? "angled" : "directed") + " springs has no neural network yet. Press v to let it evolve.";
}

//--------------------------------------------------------------
void ofApp::toggleEvolution()
{
	EvolutionManager& evolution = EvolutionManager::get();
	if (evolution.active())
	{
		evolution.stop();
		mMessage = "the creature keeps the best network";
		return;
	}
	if (BodySimulation::get().bodySegments().empty()) return;

	try
	{
		// a new folder each time, so that the results of earlier evolutions are never overwritten
		const std::string folder = "evolution/" + ofGetTimestampString("%Y-%m-%d_%H-%M-%S");
		ofDirectory::createDirectory(folder, true, true);
		evolution.setFolder(ofToDataPath(folder, true));

		const std::string segmentName = BodySimulation::get().bodySegments().front()->name();
		const Creature creature(segmentName);
		const bool hasNetwork = !creature.motors().empty();
		NetworkBuilderSettings networkSettings;
		networkSettings.mTouchSensors = GroundContactFitness::groundExists();
		if (!hasNetwork) NetworkBuilder::build(creature, networkSettings);

		// creatures on a ground turn around the vertical axis
		const EvolutionSettings defaults;
		EvolutionSettings& settings = evolution.settings();
		settings.mDirectionAxis = GroundContactFitness::groundExists() ? Vectorf<3>(0.0f, 1.0f, 0.0f) : defaults.mDirectionAxis;
		// enough time to reach a wall, from different sides
		const bool walksAround = mFitnessIndex == 4;
		settings.mDirectionCount = walksAround ? 3 : defaults.mDirectionCount;
		settings.mRandomDirection = walksAround || defaults.mRandomDirection;
		settings.mDurationSteps = walksAround ? 660 : defaults.mDurationSteps;

		// a creature that can move already starts with small variations
		evolution.start(segmentName, hasNetwork ? Population::Start::Variations : Population::Start::Random);
		mMessage = "results are saved in data/" + folder;
	}
	catch (const EvolutionException& exception)
	{
		mMessage = exception.what();
	}
}

//--------------------------------------------------------------
void ofApp::selectFitness(int index)
{
	Fitness& fitness = EvolutionManager::get().fitness();
	mFitnessIndex = index % 6;
	fitness.clear();

	// add your own fitness functions here. Several of them can be combined.
	if (mFitnessIndex == 0) fitness.add(std::make_unique<DistanceFitness>());
	else if (mFitnessIndex == 1) fitness.add(std::make_unique<DirectionFitness>(Vectorf<3>(0.0f, 1.0f, 0.0f)));
	else if (mFitnessIndex == 2) fitness.add(std::make_unique<ActivityFitness>());
	else if (mFitnessIndex == 3) 
	{
		// walks without hopping
		fitness.add(std::make_unique<DistanceFitness>());
		fitness.multiply(std::make_unique<GroundContactFitness>(), 4.0f);
	}
	else if (mFitnessIndex == 4)
	{
		// walks around in the box, with the antennae in front
		fitness.add(std::make_unique<NewAreaFitness>(0.1f));
		fitness.add(std::make_unique<ForwardFitness>());
		fitness.multiply(std::make_unique<GroundContactFitness>(), 4.0f);
	}
	else
	{
		// moves on the spot
		fitness.add(std::make_unique<ActivityFitness>(), 10.0f);
		fitness.add(std::make_unique<DistanceFitness>(), -1.0f);
	}
}

//--------------------------------------------------------------
std::string ofApp::evolutionText() const
{
	EvolutionManager& evolution = EvolutionManager::get();
	std::string text = "v: " + std::string(evolution.active() ? "stop" : "start") + " evolution   m: fitness (" + evolution.fitness().name() + ")   x: " + (mFastEvolution ? "fast" : "real time") + "   z: next body   u: its type of springs   i: skip   p: save individual";
	if (evolution.active())
	{
		text += "\ngeneration " + ofToString(evolution.generation()) + "   individual " + ofToString(evolution.individual() + 1) + " of " + ofToString(evolution.population().size());
		if (evolution.settings().mDirectionCount > 1) text += "   direction " + ofToString(evolution.direction() + 1) + " of " + ofToString(evolution.settings().mDirectionCount);
		if (!evolution.results().empty()) text += "   last generation: best " + ofToString(evolution.results().back().mBestFitness, 4) + ", average " + ofToString(evolution.results().back().mAverageFitness, 4);
	}
	if (!evolution.error().empty()) text += "\nevolution: " + evolution.error();
	return text;
}

//--------------------------------------------------------------
void ofApp::dragEvent(ofDragInfo info)
{
	for (const auto& file : info.files) openFile(ofToString(file));
}

//--------------------------------------------------------------
void ofApp::update()
{
	if (mComManager.skeletonsReceived())
	{
		mSkeletonMoves = false; // real people instead of the demonstration
		if (BodySimulation::get().skeletons().empty()) BodySimulation::get().addSkeletons(4, mComManager.skeletonTracker().settings(0)->mFormat);
	}
	mComManager.update();

	if (!mPaused)
	{
		EvolutionManager& evolution = EvolutionManager::get();
		const float startTime = ofGetElapsedTimef();
		do
		{
			if (mSkeletonMoves) moveSkeleton();
			moveOutlines();
			fadeScene();
			BodySimulation::get().update();
			evolution.update();
		}
		while (mFastEvolution && evolution.active() && ofGetElapsedTimef() - startTime < 0.02f); // leaves time for drawing
		mComManager.send();
	}
	followWalker();

	BodyVisualization::get().update();
	mRenderer.update(BodyVisualization::get());
}

//--------------------------------------------------------------
void ofApp::applyTexture()
{
	BodyVisualization& visualization = BodyVisualization::get();
	const float textureColorScale = mShowTexture ? 1.0f : 0.0f;
	visualization.defaultSegmentStyle().mTextureColorScale = textureColorScale;
	visualization.defaultWingStyle().mTextureColorScale = textureColorScale;
	for (const auto& segment : visualization.visualBodySegments()) segment->style().mTextureColorScale = textureColorScale;
	for (const auto& wing : visualization.visualBodyWings()) wing->style().mTextureColorScale = textureColorScale;
}

//--------------------------------------------------------------
void ofApp::toggleGround()
{
	Ground& ground = SpringSimulation3D::get().ground();
	ground.setActive(!ground.active());

	// below everything that is there already
	float height = -0.3f;
	for (const MassPoint* point : SpringSimulation3D::get().massPoints()) height = std::min(height, point->position().y());
	if (ground.active()) ground.setHeight(height);
	applyGravity();
}

//--------------------------------------------------------------
bool ofApp::boxHasFriction() const
{
	const Boundary* box = BodySimulation::get().boundary("box");
	return box != nullptr && box->friction() > 0.0f;
}

//--------------------------------------------------------------
void ofApp::applyGravity()
{
	SpringSimulation3D& simulation = SpringSimulation3D::get();
	const float acceleration = simulation.ground().active() || boxHasFriction() ? 0.001f : 0.0f;

	// in the original medium, gravity is a force. The bodies of this app have a mass of 0.1 at each point.
	simulation.setGravity(Vectorf<3>(0.0f, simulation.medium() == Medium::Physical ? -acceleration : -0.1f * acceleration, 0.0f));
}

//--------------------------------------------------------------
void ofApp::drawGround() const
{
	const Boundary* box = BodySimulation::get().boundary("box");
	if (box != nullptr && box->rubs())
	{
		// the floor of the box
		const Vectorf<2>& min = box->collisionContour().min();
		const Vectorf<2>& max = box->collisionContour().max();
		const int count = 20;
		ofSetColor(70);
		for (int i = 0; i <= count; ++i)
		{
			const float x = ofLerp(min.x(), max.x(), i / static_cast<float>(count));
			const float z = ofLerp(box->minDepth(), box->maxDepth(), i / static_cast<float>(count));
			ofDrawLine(glm::vec3(x, min.y(), box->minDepth()), glm::vec3(x, min.y(), box->maxDepth()));
			ofDrawLine(glm::vec3(min.x(), min.y(), z), glm::vec3(max.x(), min.y(), z));
		}
	}

	const Ground& ground = SpringSimulation3D::get().ground();
	if (!ground.active()) return;

	const Eigen::Matrix3f rotation = Eigen::Quaternionf::FromTwoVectors(Vectorf<3>::UnitY(), ground.normal()).toRotationMatrix();
	const auto corner = [&](float x, float z)
	{
		const Vectorf<3> position = ground.normal() * ground.height() + rotation * Vectorf<3>(x, 0.0f, z);
		return glm::vec3(position.x(), position.y(), position.z());
	};

	const int lineCount = 20; // on each side of the middle
	const float distance = 0.1f;
	const float size = lineCount * distance;
	ofSetColor(70);
	for (int i = -lineCount; i <= lineCount; ++i)
	{
		ofDrawLine(corner(i * distance, -size), corner(i * distance, size));
		ofDrawLine(corner(-size, i * distance), corner(size, i * distance));
	}
}

//--------------------------------------------------------------
void ofApp::applyRegion()
{
	VisualBoundary* box = BodyVisualization::get().visualBoundary("box");
	if (box != nullptr)
	{
		box->setRegionVisible(mShowRegion);
		box->setRegionColor({ { 0.3f, 0.0f, 0.3f, 0.5f } });
	}
}

//--------------------------------------------------------------
void ofApp::draw()
{
	// without this, the camera doesn't react to the mouse
	mCamera.begin();
	mCamera.end();

	mPostProcessing.render(mRenderer, mCamera);
	mPostProcessing.draw(0.0f, 0.0f, ofGetWidth(), ofGetHeight());

	// boundaries are drawn on top of the creatures
	mCamera.begin();
	drawGround();
	mBoundaryRenderer.renderRegions(BodyVisualization::get());
	if (mShowBoundaries) mBoundaryRenderer.renderLines(BodyVisualization::get());
	if (mShowSkeleton) mSkeletonRenderer.render(BodySimulation::get());
	for (const PointAttraction* attraction : BodySimulation::get().pointAttractions())
	{
		const Vectorf<3>& position = attraction->position();
		ofSetColor(255, 128, 0);
		ofDrawSphere(position.x(), position.y(), position.z(), 0.008f);
	}
	mCamera.end();

	const FocusSettings& focus = mPostProcessing.focus();
	ofSetColor(160);
	ofDrawBitmapString("s: surface   l: long lines   c: cross lines   t: texture   +/-: line width   space: pause", 20, 30);
	ofDrawBitmapString("g: glow   f: focus " + std::string(focus.mEnabled ? "on" : "off") + "   up/down: focal plane at " + ofToString(focus.mDistance, 2) + "   left/right: blur " + ofToString(focus.mMaxBlur, 0), 20, 50);
	ofDrawBitmapString("b: boundary   r: filled region   a: attraction   o: medium (" + std::string(SpringSimulation3D::get().medium() == Medium::Physical ? "physical" : "original") + ")   h: ground and gravity " + (SpringSimulation3D::get().ground().active() ? "on" : "off"), 20, 70);
	ofDrawBitmapString("w: save   e: load   n: next creature   d: next scene   k: skeleton   j: show/hide skeleton   or drop a file on the window", 20, 90);
	ofDrawBitmapString(mNetworkMessage, 20, 110);
	ofDrawBitmapString(mMessage, 20, 140);
	ofDrawBitmapString(evolutionText(), 20, 170);
}

//--------------------------------------------------------------
void ofApp::updateGlow()
{
	GlowSettings& glow = mPostProcessing.glow();
	glow.mSurfaceScale = mShowSurface ? 1.2f : 0.0f;
	glow.mLongWireScale = mShowLongLines ? 1.0f : 0.0f;
	glow.mTransWireScale = mShowCrossLines ? 1.0f : 0.0f;
	glow.mLineWidthScale = mLineWidth;

	const float glowScale = mShowGlow ? 1.5f : 0.0f;
	glow.mBlurSurfaceScale = glow.mSurfaceScale * glowScale;
	glow.mBlurLongWireScale = glow.mLongWireScale * glowScale;
	glow.mBlurTransWireScale = glow.mTransWireScale * glowScale;
	glow.mBlurLineWidthScale = mLineWidth * 2.0f;
	glow.mBlurRadius = 6;
	glow.mBlurPasses = 2;
}

//--------------------------------------------------------------
void ofApp::windowResized(int w, int h)
{
	mPostProcessing.resize(w, h);
}

//--------------------------------------------------------------
void ofApp::keyPressed(int key)
{
	FocusSettings& focus = mPostProcessing.focus();

	if (key == 's') mShowSurface = !mShowSurface;
	else if (key == 'l') mShowLongLines = !mShowLongLines;
	else if (key == 'c') mShowCrossLines = !mShowCrossLines;
	else if (key == 't')
	{
		mShowTexture = !mShowTexture;
		applyTexture();
	}
	else if (key == '+') mLineWidth = std::min(mLineWidth + 1.0f, 20.0f);
	else if (key == '-') mLineWidth = std::max(mLineWidth - 1.0f, 1.0f);
	else if (key == ' ') mPaused = !mPaused;
	else if (key == 'g') mShowGlow = !mShowGlow;
	else if (key == 'b')
	{
		Boundary* box = BodySimulation::get().boundary("box");
		if (boxHasFriction()) mMessage = "this creature stands on the box, so it can't be switched off";
		else if (box != nullptr) box->setActive(!box->active());
	}
	else if (key == 'w') saveAll();
	else if (key == 'e') loadAll();
	else if (key == 'n') openNextCreature();
	else if (key == 'k') createSkeletonCreatures();
	else if (key == 'v') toggleEvolution();
	else if (key == 'z') openNextBody();
	else if (key == 'd') openNextScene();
	else if (key >= '1' && key <= '9') changeSceneState(key - '1');
	else if (key == '0') changeSceneState(9);
	else if (key == 'y')
	{
		mOutlinesMove = !mOutlinesMove;
		if (mScene != nullptr) mSkeletonMoves = mOutlinesMove && mScene->usesSkeletons();
		for (int i = 0; i < 10 && mScene != nullptr && !mOutlinesMove; ++i)
		{
			Boundary* boundary = BodySimulation::get().boundary(Scene::trackBoundaryName(i));
			if (boundary != nullptr) boundary->setActive(false);
		}
	}
	else if (key == 'u' && mBodyIndex == 3) mMessage = "this body always has angled springs";
	else if (key == 'u' && mBodyIndex >= 0 && !EvolutionManager::get().active())
	{
		mBodySpringType = mBodySpringType == SpringType::Angled ? SpringType::Directed : SpringType::Angled;
		openBody();
	}
	else if (key == 'o')
	{
		SpringSimulation3D& simulation = SpringSimulation3D::get();
		if (EvolutionManager::get().active()) mMessage = "the medium can't be changed during an evolution";
		else
		{
			simulation.setMedium(simulation.medium() == Medium::Physical ? Medium::Original : Medium::Physical);
			if (simulation.ground().active() || boxHasFriction()) applyGravity();
		}
	}
	else if (key == 'h')
	{
		if (EvolutionManager::get().active()) mMessage = "the ground can't be changed during an evolution";
		else toggleGround();
	}
	else if (key == 'x') mFastEvolution = !mFastEvolution;
	else if (key == 'i') EvolutionManager::get().skipIndividual();
	else if (key == 'm')
	{
		if (EvolutionManager::get().active()) mMessage = "the fitness function can't be changed during an evolution";
		else selectFitness(mFitnessIndex + 1);
	}
	else if (key == 'p')
	{
		try
		{
			if (EvolutionManager::get().active()) mMessage = "saved " + ofFilePath::getFileName(EvolutionManager::get().saveIndividual());
		}
		catch (const SerializeException& exception)
		{
			mMessage = exception.what();
		}
	}
	else if (key == 'j') mShowSkeleton = !mShowSkeleton;
	else if (key == 'r')
	{
		mShowRegion = !mShowRegion;
		applyRegion();
	}
	else if (key == 'a') toggleAttraction();
	else if (key == 'f') focus.mEnabled = !focus.mEnabled;
	else if (key == OF_KEY_UP) focus.mDistance += 0.05f;
	else if (key == OF_KEY_DOWN) focus.mDistance = std::max(focus.mDistance - 0.05f, 0.05f);
	else if (key == OF_KEY_RIGHT) focus.mMaxBlur = std::min(focus.mMaxBlur + 2.0f, 40.0f);
	else if (key == OF_KEY_LEFT) focus.mMaxBlur = std::max(focus.mMaxBlur - 2.0f, 0.0f);

	// otherwise, the settings of a loaded file are kept
	if (std::string("slcg+-").find(static_cast<char>(key)) != std::string::npos && key < 128) updateGlow();
}
