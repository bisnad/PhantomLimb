#include "ofApp.h"
#include "dab_pl_math_tools.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_dir_motor.h"
#include "dab_pl_sim_neuron.h"
#include "dab_pl_sim_spring_simulation.h"
#include "dab_pl_vis_body_visualization.h"

using namespace dab::pl;

//--------------------------------------------------------------
void ofApp::setup()
{
	ofSetFrameRate(33); // as in the original software
	ofBackground(255);

	if (!mRenderer.setup()) ofLogError("ofApp") << "shaders or textures are missing in " << ofToDataPath("", true);

	mCamera.setNearClip(0.01f);
	mCamera.setFarClip(100.0f);
	mCamera.setPosition(0.0f, 0.65f, 0.85f);
	mCamera.lookAt(glm::vec3(0.0f, 0.05f, 0.0f));

	createCreature();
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
	visualization.defaultWingStyle().mColor = { { 0.2f, 0.4f, 0.8f, 0.3f } };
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
void ofApp::update()
{
	if (!mPaused) BodySimulation::get().update();

	const float textureColorScale = mShowTexture ? 1.0f : 0.0f;
	for (const auto& segment : BodyVisualization::get().visualBodySegments()) segment->style().mTextureColorScale = textureColorScale;
	for (const auto& wing : BodyVisualization::get().visualBodyWings()) wing->style().mTextureColorScale = textureColorScale;

	BodyVisualization::get().update();
	mRenderer.update(BodyVisualization::get());
}

//--------------------------------------------------------------
void ofApp::draw()
{
	mCamera.begin();
	if (mShowSurface) mRenderer.renderSurface();
	if (mShowLongLines) mRenderer.renderLongWire(mLineWidth);
	if (mShowCrossLines) mRenderer.renderTransWire(mLineWidth);
	mCamera.end();

	ofSetColor(80);
	ofDrawBitmapString("s: surface   l: long lines   c: cross lines   t: texture   +/-: line width   space: pause", 20, 30);
}

//--------------------------------------------------------------
void ofApp::keyPressed(int key)
{
	if (key == 's') mShowSurface = !mShowSurface;
	else if (key == 'l') mShowLongLines = !mShowLongLines;
	else if (key == 'c') mShowCrossLines = !mShowCrossLines;
	else if (key == 't') mShowTexture = !mShowTexture;
	else if (key == '+') mLineWidth = std::min(mLineWidth + 1.0f, 20.0f);
	else if (key == '-') mLineWidth = std::max(mLineWidth - 1.0f, 1.0f);
	else if (key == ' ') mPaused = !mPaused;
}
