/** \file dab_pl_scene_manager.h
*/

#pragma once

#include "dab_singleton.h"
#include "dab_pl_scene.h"
#include "dab_pl_scene_snapshot.h"
#include "dab_pl_snapshot_fade.h"
#include "dab_pl_vis_render_settings.h"

#include <functional>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace dab
{

namespace pl
{

/// Opens one scene at a time, and fades between its states. When a scene is closed, the previous settings of the simulation
/// and the previous look come back.
///
/// Scenes can also be created while the app is running: what is in the simulation at the moment becomes a new scene, or a state
/// of an existing one.
///
/// All functions that open a scene throw a std::runtime_error if this isn't possible. If the scene or state doesn't exist, or
/// if the settings file contains a mistake, the current scene continues. If a problem is found later, such as a damaged creature
/// file, no scene is open afterwards.
class SceneManager : public Singleton<SceneManager>
{
public:
    enum class Change { Opened, StateSelected, Saved, Closed };

    using FileFunction = std::function<std::vector<std::string>()>;
    using GatherSettings = std::function<RenderSettings()>;
    using ApplySettings = std::function<void(const RenderSettings&)>;
    using GatherView = std::function<bool(SceneSettings::View&)>;
    using ChangeFunction = std::function<void(Change)>;
    using ErrorFunction = std::function<void(const std::string&)>;

    /// pConfigFolder contains the folders "scenes", "creatures", "simulations" and "visualizations". pFiles returns the names of
    /// all files in "scenes", in alphabetical order. It is called each time, so that files can be added while the app is running.
    void setFiles(const std::string& pConfigFolder, const FileFunction& pFiles);

    /// Without these functions, scenes only change the look of body segments.
    void setRenderFunctions(const GatherSettings& pGather, const ApplySettings& pApply);

    /// Returns false if the camera shows the stage. Without this function, new scenes always show the stage.
    void setViewFunction(const GatherView& pGather) { mGatherView = pGather; }

    /// The current settings are those of an empty scene, see startNew(). Without defaults, a new scene keeps the settings.
    void storeDefaults();
    void forgetDefaults();

    /// Is called after each change.
    void setChangeFunction(const ChangeFunction& pFunction) { mChangeFunction = pFunction; }

    /// Is called if the previous settings can't be restored.
    void setErrorFunction(const ErrorFunction& pFunction) { mErrorFunction = pFunction; }

    const Scene* scene() const { return mScene.get(); } ///< nullptr if none is open
    int state() const { return mState; } ///< the one that was selected last
    bool fading() const { return mFade < 1.0f; } ///< the state is not reached yet

    void open(const std::string& pFileName);
    void openNext(); ///< in the order of the files. Files with mistakes are left out the next time

    /// By name, see Scene::findFile(). If the scene is open already, it starts again with the current content of its file.
    void select(const std::string& pSceneName);

    /// Fades to a state. If pSceneName is empty, it belongs to the current scene. If this scene is open already, it continues.
    void selectState(const std::string& pSceneName, const std::string& pStateName);

    /// The same by index. Does nothing if the state doesn't exist, or if it is selected already. Saved states can be selected
    /// again to undo later changes.
    void selectState(int pState);

    /// The creatures of the scene were removed. The scene stays selected, so that what is built next can be saved as
    /// one of its states, but it is opened again when a state is selected.
    void simulationCleared();

    /// A file was restored while the app was running. If the settings are still the same when a scene is saved, the scene uses this
    /// file instead of a copy. pFileName: with its folders. Files outside of the config folder are ignored.
    void simulationRestored(const std::string& pFileName);
    void visualizationRestored(const std::string& pFileName);
    /// The origin of body segments, which is saved as an information.
    void creaturesRestored(const std::string& pFileName, const std::vector<std::string>& pSegments);

    /// Continues the fade. Call this before each simulation step.
    void update();

    /// Removes everything, and restores the default settings. Then, no scene is open.
    void startNew();

    /// Saves the simulation and its look as a new scene with one state, "start". It becomes the current scene, and continues.
    /// Replaces a scene with the same name if it was created in this way, and has no other states. Throws a std::runtime_error if
    /// this isn't possible. The other states of the current scene are not part of the new one.
    void save(const std::string& pSceneName);

    /// The same as a state of a scene that exists already. If pSceneName is empty, this is the current scene. Replaces a state
    /// with the same name if it was created in this way.
    void saveState(const std::string& pSceneName, const std::string& pStateName, float pFadeTime);

    /// Stops the evolution, removes all creatures and skeletons, and closes the scene.
    void clear();

protected:
    std::vector<std::string> files() const { return mFiles ? mFiles() : std::vector<std::string>(); }
    RenderSettings renderSettings() const { return mGatherSettings ? mGatherSettings() : RenderSettings(); }
    void open(std::unique_ptr<Scene> pScene);
    void close();
    void applyLook(); ///< the same one for all scenes
    void applyVisualization(const VisualizationData& pData);
    void applyRenderSettings(RenderSettings pSettings); ///< without the values that don't belong to a scene
    void applySceneState(int pFromState, int pToState, float pMix); ///< only for states with settings
    void rememberReachedState();
    void updateFade(float pStep);
    void finishFade();
    std::string configFile(const std::string& pFileName) const; ///< without the config folder. Empty if it is somewhere else
    std::vector<SceneSnapshot::Files> sharedFiles() const; ///< that could fit to the current settings
    void rememberCreatureSources(int pState, const std::vector<std::string>& pSegments);
    std::vector<std::string> creatureSources() const; ///< of the segments that still exist
    void notify(Change pChange) { if (mChangeFunction) mChangeFunction(pChange); }

    std::string mConfigFolder;
    FileFunction mFiles;
    GatherSettings mGatherSettings;
    ApplySettings mApplySettings;
    GatherView mGatherView;
    ChangeFunction mChangeFunction;
    ErrorFunction mErrorFunction;

    std::unique_ptr<Scene> mScene;
    std::string mFileName; ///< the last one that was opened, or that openNext() tried to open
    SceneSnapshot::Files mRestored; ///< the last ones
    std::vector<std::pair<std::string, std::set<std::string>>> mCreatureSources; ///< files, and the segments that came from them

    std::string mPreviousSimulation; ///< settings and boundaries before the scene was opened
    std::string mPreviousVisualization;
    std::string mDefaultSimulation; ///< empty: unknown
    std::string mDefaultVisualization;
    int mPreviousState = 0;
    int mState = 0;
    bool mCleared = false; ///< see simulationCleared()
    float mFade = 1.0f; ///< 1: the state is reached

    // Saved states contain everything, the others only some differences. To get from a saved state to another one, the scene
    // first has to return to the last of the others.
    std::unique_ptr<SnapshotFade> mSnapshotFade; ///< nullptr if none of the states that are involved was saved
    std::unique_ptr<SceneSnapshot> mReached; ///< the last state with settings, at the moment when it was reached
    std::string mReachedState;
    float mWidth = 1.0f; ///< of the segments in the file with the look
    float mAlpha = 1.0f;
};

} // namespace pl

} // namespace dab
