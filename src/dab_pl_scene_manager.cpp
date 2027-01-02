/** \file dab_pl_scene_manager.cpp
*/

#include "dab_pl_scene_manager.h"
#include "dab_pl_evo_manager.h"
#include "dab_pl_scene_custom.h"
#include "dab_pl_scene_file.h"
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

std::vector<std::string>
segmentNames(const SimulationData& pSimulation)
{
    std::vector<std::string> names;
    for (const SegmentData& segment : pSimulation.mCreatures.mSegments) names.push_back(segment.mName);
    return names;
}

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
    const std::vector<std::string> files = this->files();
    if (files.empty()) throw std::runtime_error("there are no files in " + mConfigFolder + "/scenes");

    const auto next = std::upper_bound(files.begin(), files.end(), mFileName);
    mFileName = next == files.end() ? files.front() : *next;
    open(mFileName);
}

void
SceneManager::select(const std::string& pSceneName)
{
    open(Scene::findFile(mConfigFolder, files(), pSceneName));
}

void
SceneManager::selectState(const std::string& pSceneName, const std::string& pStateName)
{
    if (pSceneName.empty() && mScene == nullptr) throw std::runtime_error("no scene is open");

    std::unique_ptr<Scene> newScene;
    if (!pSceneName.empty() || mCleared)
    {
        const std::string file = pSceneName.empty() ? mScene->fileName() : Scene::findFile(mConfigFolder, files(), pSceneName);
        if (mScene == nullptr || mCleared || mScene->fileName() != file) newScene = Scene::create(mConfigFolder, file);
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
    if (mScene == nullptr || pState < 0 || pState >= mScene->stateCount()) return;
    if (mCleared)
    {
        open(Scene::create(mConfigFolder, mScene->fileName()));
        if (pState >= mScene->stateCount()) return; // the file can have changed
    }
    const bool saved = mScene->snapshot(pState) != nullptr;
    if (pState == mState && (!saved || fading())) return;

    finishFade();
    mPreviousState = mState;
    if (saved || mScene->snapshot(mState) != nullptr)
    {
        EvolutionManager::get().stop(); // its creature can be created again
        mSnapshotFade = std::make_unique<SnapshotFade>(renderSettings(), saved ? *mScene->snapshot(pState) : *mReached);
        if (!saved) mPreviousState = std::max(0, mScene->findState(mReachedState)); // the file can have changed
        rememberCreatureSources(pState, segmentNames(saved ? mScene->snapshot(pState)->mSimulation : mReached->mSimulation));
    }
    mState = pState;
    mFade = 0.0f;
    notify(Change::StateSelected);
}

void
SceneManager::simulationCleared()
{
    mCreatureSources.clear();
    if (mScene == nullptr) return;
    mCleared = true;
    mSnapshotFade.reset(); // there is nothing left to fade
    mFade = 1.0f;
}

std::string
SceneManager::configFile(const std::string& pFileName) const
{
    std::string name = pFileName;
    std::replace(name.begin(), name.end(), '\\', '/');
    std::string folder = mConfigFolder + "/";
    std::replace(folder.begin(), folder.end(), '\\', '/');
    return name.compare(0, folder.size(), folder) == 0 ? name.substr(folder.size()) : "";
}

void
SceneManager::simulationRestored(const std::string& pFileName)
{
    mRestored.mSimulation = configFile(pFileName);
}

void
SceneManager::visualizationRestored(const std::string& pFileName)
{
    mRestored.mVisualization = configFile(pFileName);
}

void
SceneManager::creaturesRestored(const std::string& pFileName, const std::vector<std::string>& pSegments)
{
    // the names can have been used before
    for (auto& source : mCreatureSources) for (const std::string& segment : pSegments) source.second.erase(segment);

    const std::string file = configFile(pFileName);
    if (!file.empty() && !pSegments.empty()) mCreatureSources.push_back({ file, std::set<std::string>(pSegments.begin(), pSegments.end()) });
}

std::vector<SceneSnapshot::Files>
SceneManager::sharedFiles() const
{
    std::vector<SceneSnapshot::Files> files = { mRestored };
    if (mScene != nullptr && mScene->snapshot(mState) != nullptr) files.push_back(mScene->snapshot(mState)->mFiles);
    return files;
}

void
SceneManager::rememberCreatureSources(int pState, const std::vector<std::string>& pSegments)
{
    // it is not known which segment came from which file
    const std::set<std::string> segments(pSegments.begin(), pSegments.end());
    mCreatureSources.clear();
    if (mScene->snapshot(pState) != nullptr)
    {
        for (const std::string& file : mScene->snapshot(pState)->mCreatureSources) mCreatureSources.push_back({ file, segments });
    }
    else
    {
        for (const SceneSettings::Creatures& creatures : mScene->creatures()) mCreatureSources.push_back({ configFile(creatures.mFile), segments });
    }
}

std::vector<std::string>
SceneManager::creatureSources() const
{
    std::vector<std::string> files;
    for (const auto& source : mCreatureSources)
    {
        const bool exists = std::any_of(source.second.begin(), source.second.end(), [](const std::string& pName) { return BodySimulation::get().bodySegment(pName) != nullptr; });
        if (exists && !source.first.empty() && std::find(files.begin(), files.end(), source.first) == files.end()) files.push_back(source.first);
    }
    return files;
}

void
SceneManager::finishFade()
{
    if (!fading()) return;
    mFade = 1.0f;
    updateFade(0.0f);
}

void
SceneManager::update()
{
    if (mScene == nullptr || !fading()) return;
    updateFade(1.0f / (sStepsPerSecond * std::max(0.01f, mScene->fadeTime(mState))));
}

void
SceneManager::updateFade(float pStep)
{
    const float oldFade = mFade;
    mFade = std::min(1.0f, mFade + pStep);
    const bool saved = mScene->snapshot(mState) != nullptr;
    // the first half leads to the last state with settings, and the second half from there to this one
    const bool detour = mSnapshotFade != nullptr && !saved && mPreviousState != mState;

    if (mSnapshotFade != nullptr && !(detour && oldFade >= 0.5f && pStep > 0.0f)) applyRenderSettings(mSnapshotFade->update(detour ? 2.0f * mFade : mFade));
    if (mSnapshotFade == nullptr) applySceneState(mPreviousState, mState, mFade);
    else if (detour && mFade > 0.5f) applySceneState(mPreviousState, mState, 2.0f * mFade - 1.0f);

    if (fading()) return;
    mSnapshotFade.reset();
    if (!saved) rememberReachedState();
}

void
SceneManager::rememberReachedState()
{
    mReached = std::make_unique<SceneSnapshot>(SceneSnapshot::gather(renderSettings()));
    mReachedState = mScene->stateName(mState);
}

void
SceneManager::applySceneState(int pFromState, int pToState, float pMix)
{
    mScene->applyState(pFromState, pToState, pMix);

    const float fromWidth = mScene->widthScale(pFromState);
    const float toWidth = mScene->widthScale(pToState);
    for (const auto& segment : BodyVisualization::get().visualBodySegments())
    {
        if (fromWidth != toWidth) segment->style().mWidthScale = mWidth * (fromWidth + (toWidth - fromWidth) * pMix);

        const float from = mScene->segmentAlpha(segment->name(), pFromState);
        const float to = mScene->segmentAlpha(segment->name(), pToState);
        if (from != to) segment->style().mColor[3] = mAlpha * (from + (to - from) * pMix); // keeps colors from OSC commands otherwise
    }
}

void
SceneManager::clear()
{
    EvolutionManager::get().stop();
    mRestored = SceneSnapshot::Files();
    mCreatureSources.clear();
    BodySimulation::get().removeSkeletons();
    BodySimulation::get().removeBodySegments();
    NeuralSimulation::get().removeNeurons();
    close();
}

void
SceneManager::storeDefaults()
{
    mDefaultSimulation = SerializeTools::get().serializeSimulation();
    mDefaultVisualization = SerializeTools::get().serializeVisualization(renderSettings());
}

void
SceneManager::forgetDefaults()
{
    mDefaultSimulation.clear();
    mDefaultVisualization.clear();
}

void
SceneManager::startNew()
{
    const bool closes = mScene != nullptr;
    clear();
    BodySimulation::get().removeBoundaries();
    if (!mDefaultSimulation.empty())
    {
        SerializeTools::get().deserializeSimulation(mDefaultSimulation);
        applyVisualization(SerializeTools::readVisualization(mDefaultVisualization));
    }
    if (!closes) notify(Change::Closed);
}

void
SceneManager::save(const std::string& pSceneName)
{
    std::string file = SceneFile::fileName(pSceneName) + ".json";
    for (const std::string& existing : files())
    {
        bool same = SceneSettings::sameName(existing, file);
        try
        {
            same = same || SceneSettings::sameName(SceneSettings::loadHeader(mConfigFolder, existing).mName, pSceneName);
        }
        catch (const SerializeException&) {} // a file with mistakes. Its name is still important
        if (!same) continue;

        // also fails if there is a mistake, so that no work is lost
        const std::unique_ptr<Scene> scene = Scene::create(mConfigFolder, existing);
        if (scene->type() != CustomScene().type()) throw std::runtime_error("the scene '" + scene->name() + "' was not created with this command. Choose another name");
        if (scene->stateCount() > 1) throw std::runtime_error("the scene '" + scene->name() + "' has several states, which would get lost. Choose another name, or change its state '" + scene->stateName(0) + "'");
        file = existing;
    }

    SceneFile::State state;
    state.mName = "start";
    state.mFiles = SceneSnapshot::files(file.substr(0, file.rfind('.')), state.mName);
    SceneSettings::View view;
    const bool hasView = mGatherView && mGatherView(view);
    if (hasView && mScene != nullptr && mScene->view() != nullptr && BodySimulation::get().bodySegment(mScene->view()->mFollow) != nullptr) view.mFollow = mScene->view()->mFollow;

    state.mFiles = SceneSnapshot::gather(renderSettings()).save(mConfigFolder, state.mFiles, sharedFiles());
    state.mCreatureSources = creatureSources();
    SerializeTools::save(SceneFile::write(pSceneName, hasView ? &view : nullptr, state), mConfigFolder + "/scenes/" + file);

    std::unique_ptr<Scene> scene = Scene::create(mConfigFolder, file);
    if (mScene == nullptr) // what comes back when this scene is closed
    {
        mPreviousSimulation = mDefaultSimulation;
        mPreviousVisualization = mDefaultVisualization;
    }
    mScene = std::move(scene);
    mCleared = false;
    mFileName = file;
    mReached.reset();
    mSnapshotFade.reset();
    mPreviousState = mState = 0;
    mFade = 1.0f;
    notify(Change::Saved);
}

void
SceneManager::saveState(const std::string& pSceneName, const std::string& pStateName, float pFadeTime)
{
    if (pSceneName.empty() && mScene == nullptr) throw std::runtime_error("no scene is open. Save it as a scene first");
    if (!(pFadeTime >= 0.0f)) throw std::runtime_error("the fade time can't be negative");
    SceneFile::fileName(pStateName); // is it possible?

    const std::string file = pSceneName.empty() ? mScene->fileName() : Scene::findFile(mConfigFolder, files(), pSceneName);
    const std::unique_ptr<Scene> scene = Scene::create(mConfigFolder, file); // the file can be newer than the current scene
    const int index = scene->findState(pStateName);
    if (index >= 0 && scene->snapshot(index) == nullptr) throw std::runtime_error("the state '" + scene->stateName(index) + "' of the scene '" + scene->name() + "' was not created with this command. Choose another name");

    SceneFile::State state;
    state.mName = index >= 0 ? scene->stateName(index) : pStateName;
    state.mFadeTime = pFadeTime;
    state.mFiles = SceneSnapshot::files(file.substr(0, file.rfind('.')), SceneFile::fileName(state.mName));
    const std::string path = mConfigFolder + "/scenes/" + file;
    const std::string oldText = SerializeTools::load(path);
    SceneFile::setState(oldText, state, index); // is it possible? Nothing has been written yet

    state.mFiles = SceneSnapshot::gather(renderSettings()).save(mConfigFolder, state.mFiles, sharedFiles());
    state.mCreatureSources = creatureSources();
    SerializeTools::save(SceneFile::setState(oldText, state, index), path);
    if (mScene == nullptr || mScene->fileName() != file) return;

    mScene->load(mConfigFolder, file);
    mCleared = false;
    mSnapshotFade.reset();
    mPreviousState = mState = mScene->findState(state.mName);
    mFade = 1.0f;
    notify(Change::Saved);
}

void
SceneManager::open(std::unique_ptr<Scene> pScene)
{
    if (mDefaultSimulation.empty()) clear();
    else startNew(); // what was there before has no effect on the scene
    mFileName = pScene->fileName();
    try
    {
        mPreviousSimulation = SerializeTools::get().serializeSimulation();
        mPreviousVisualization = SerializeTools::get().serializeVisualization(renderSettings());
        mScene = std::move(pScene);
        mPreviousState = mState = 0;
        mFade = 1.0f;

        BodySimulation::get().removeBoundaries();
        BodyVisualization::get().defaultSegmentStyle().mWidthScale = 6.0f; // the segments of the original creatures are thin
        mScene->build();
        applyLook();
        rememberCreatureSources(0, segmentNames(SerializeTools::get().gatherSimulation()));
        if (mScene->snapshot(0) == nullptr) rememberReachedState();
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
    mCleared = false;
    mSnapshotFade.reset();
    mReached.reset();
    mFade = 1.0f;

    BodySimulation::get().removeBoundaries();
    try
    {
        if (!mPreviousSimulation.empty()) SerializeTools::get().deserializeSimulation(mPreviousSimulation);
        if (!mPreviousVisualization.empty()) applyVisualization(SerializeTools::readVisualization(mPreviousVisualization));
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
    if (mScene->snapshot(0) != nullptr)
    {
        applyVisualization(mScene->snapshot(0)->mVisualization);
        return;
    }

    visualization.update(); // creates the visual segments
    applyVisualization(SerializeTools::readVisualization(SerializeTools::load(mConfigFolder + "/visualizations/visSave.json")));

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
SceneManager::applyVisualization(const VisualizationData& pData)
{
    RenderSettings settings = SerializeTools::get().applyVisualization(pData);
    if (!pData.mLightKnown) settings.mLight = renderSettings().mLight;
    applyRenderSettings(settings);
}

void
SceneManager::applyRenderSettings(RenderSettings pSettings)
{
    if (!mGatherSettings || !mApplySettings) return;
    pSettings.mShowBoundaries = mGatherSettings().mShowBoundaries; // the choice of the user
    mApplySettings(pSettings);
}
