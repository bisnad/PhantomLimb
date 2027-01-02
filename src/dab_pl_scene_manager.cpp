/** \file dab_pl_scene_manager.cpp
*/

#include "dab_pl_scene_manager.h"
#include "dab_pl_evo_manager.h"
#include "dab_pl_serialize_tools.h"
#include "dab_pl_sim_body_simulation.h"
#include "dab_pl_sim_neural_simulation.h"
#include "dab_pl_vis_body_visualization.h"

#include <algorithm>

using namespace dab;
using namespace dab::pl;

namespace
{

const float sStepsPerSecond = 33.0f; // as in the original software

} // namespace

void
SceneManager::setFiles(const std::string& pConfigFolder, const FileFunction& pFiles)
{
    mConfigFolder = pConfigFolder;
    mFiles = pFiles;
}

void
SceneManager::setRenderFunctions(const GatherSettings& pGather, const ApplySettings& pApply)
{
    mGatherSettings = pGather;
    mApplySettings = pApply;
}

void
SceneManager::open(const std::string& pFileName)
{
    open(Scene::create(mConfigFolder, pFileName));
}

void
SceneManager::openNext()
{
    const std::vector<std::string> files = mFiles ? mFiles() : std::vector<std::string>();
    if (files.empty()) throw std::runtime_error("there are no files in " + mConfigFolder + "/scenes");

    const auto next = std::upper_bound(files.begin(), files.end(), mFileName);
    mFileName = next == files.end() ? files.front() : *next;
    open(mFileName);
}

void
SceneManager::select(const std::string& pSceneName)
{
    open(Scene::findFile(mConfigFolder, mFiles ? mFiles() : std::vector<std::string>(), pSceneName));
}

void
SceneManager::selectState(const std::string& pSceneName, const std::string& pStateName)
{
    if (pSceneName.empty() && mScene == nullptr) throw std::runtime_error("no scene is open");

    std::unique_ptr<Scene> newScene;
    if (!pSceneName.empty())
    {
        const std::string file = Scene::findFile(mConfigFolder, mFiles ? mFiles() : std::vector<std::string>(), pSceneName);
        if (mScene == nullptr || mScene->fileName() != file) newScene = Scene::create(mConfigFolder, file);
    }

    // finds the state before anything changes
    const Scene& scene = newScene != nullptr ? *newScene : *mScene;
    const int state = scene.findState(pStateName);
    if (state < 0)
    {
        std::string names;
        for (int i = 0; i < scene.stateCount(); ++i) names += (i == 0 ? "" : ", ") + scene.stateName(i);
        throw std::runtime_error("the scene '" + scene.name() + "' has no state '" + pStateName + "'. These exist: " + names);
    }

    if (newScene != nullptr) open(std::move(newScene));
    selectState(state);
}

void
SceneManager::selectState(int pState)
{
    if (mScene == nullptr || pState < 0 || pState >= mScene->stateCount() || pState == mState) return;

    if (fading()) // finish the last fade
    {
        mFade = 0.99999f;
        update();
    }
    mPreviousState = mState;
    mState = pState;
    mFade = 0.0f;
    notify(Change::StateSelected);
}

void
SceneManager::update()
{
    if (mScene == nullptr || !fading()) return;
    mFade = std::min(1.0f, mFade + 1.0f / (sStepsPerSecond * std::max(0.01f, mScene->fadeTime(mState))));
    mScene->applyState(mPreviousState, mState, mFade);

    const float fromWidth = mScene->widthScale(mPreviousState);
    const float toWidth = mScene->widthScale(mState);
    for (const auto& segment : BodyVisualization::get().visualBodySegments())
    {
        if (fromWidth != toWidth) segment->style().mWidthScale = mWidth * (fromWidth + (toWidth - fromWidth) * mFade);

        const float from = mScene->segmentAlpha(segment->name(), mPreviousState);
        const float to = mScene->segmentAlpha(segment->name(), mState);
        if (from != to) segment->style().mColor[3] = mAlpha * (from + (to - from) * mFade); // keeps colors from OSC commands otherwise
    }
}

void
SceneManager::clear()
{
    EvolutionManager::get().stop();
    BodySimulation::get().removeSkeletons();
    BodySimulation::get().removeBodySegments();
    NeuralSimulation::get().removeNeurons();
    close();
}

void
SceneManager::open(std::unique_ptr<Scene> pScene)
{
    clear();
    mFileName = pScene->fileName();
    try
    {
        mPreviousSimulation = SerializeTools::get().serializeSimulation();
        mPreviousVisualization = SerializeTools::get().serializeVisualization(mGatherSettings ? mGatherSettings() : RenderSettings());
        mScene = std::move(pScene);
        mPreviousState = mState = 0;
        mFade = 1.0f;

        BodySimulation::get().removeBoundaries();
        BodyVisualization::get().defaultSegmentStyle().mWidthScale = 6.0f; // the segments of the original creatures are thin
        mScene->build();
        applyLook();
    }
    catch (const std::runtime_error& exception)
    {
        const std::string problem = exception.what();
        clear(); // a part of the scene can exist already
        throw std::runtime_error("scene file " + mFileName + ": " + problem);
    }

    notify(Change::Opened);
}

void
SceneManager::close()
{
    if (mScene == nullptr) return;
    mScene.reset();

    BodySimulation::get().removeBoundaries();
    try
    {
        SerializeTools::get().deserializeSimulation(mPreviousSimulation);
        applyVisualization(SerializeTools::get().deserializeVisualization(mPreviousVisualization));
    }
    catch (const std::runtime_error& exception)
    {
        if (mErrorFunction) mErrorFunction(std::string("the settings before the scene can't be restored: ") + exception.what());
    }

    notify(Change::Closed);
}

void
SceneManager::applyLook()
{
    BodyVisualization& visualization = BodyVisualization::get();
    visualization.update(); // creates the visual segments
    applyVisualization(SerializeTools::get().restoreVisualization(mConfigFolder + "/visualizations/visSave.json"));

    // the file contains only the first 16 creatures, and the others look the same
    const auto& segments = visualization.visualBodySegments();
    for (size_t i = 1; i < segments.size(); ++i) segments[i]->style() = segments[0]->style();
    if (!segments.empty()) visualization.defaultSegmentStyle() = segments[0]->style(); // for parts that break off later
    mAlpha = segments.empty() ? 1.0f : segments[0]->style().mColor[3];
    mWidth = segments.empty() ? 1.0f : segments[0]->style().mWidthScale;
    for (const auto& segment : segments)
    {
        segment->style().mColor[3] = mAlpha * mScene->segmentAlpha(segment->name(), 0);
        segment->style().mWidthScale = mWidth * mScene->widthScale(0);
    }
}

void
SceneManager::applyVisualization(RenderSettings pSettings)
{
    if (!mGatherSettings || !mApplySettings) return;

    const RenderSettings current = mGatherSettings();
    pSettings.mLight = current.mLight; // not part of these files
    pSettings.mShowBoundaries = current.mShowBoundaries;
    mApplySettings(pSettings);
}
