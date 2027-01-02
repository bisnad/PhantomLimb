/** \file dab_pl_scene_manager.h
*/

#pragma once

#include "dab_singleton.h"
#include "dab_pl_scene.h"
#include "dab_pl_vis_render_settings.h"

#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace dab
{

namespace pl
{

/// Opens one scene at a time, and fades between its states. When a scene is closed, the previous settings of the simulation
/// and the previous look come back.
///
/// All functions that open a scene throw a std::runtime_error if this isn't possible. If the scene or state doesn't exist, or
/// if the settings file contains a mistake, the current scene continues. If a problem is found later, such as a damaged creature
/// file, no scene is open afterwards.
class SceneManager : public Singleton<SceneManager>
{
public:
    enum class Change { Opened, StateSelected, Closed };

    using FileFunction = std::function<std::vector<std::string>()>;
    using GatherSettings = std::function<RenderSettings()>;
    using ApplySettings = std::function<void(const RenderSettings&)>;
    using ChangeFunction = std::function<void(Change)>;
    using ErrorFunction = std::function<void(const std::string&)>;

    /// pConfigFolder contains the folders "scenes", "creatures", "simulations" and "visualizations". pFiles returns the names of
    /// all files in "scenes", in alphabetical order. It is called each time, so that files can be added while the app is running.
    void setFiles(const std::string& pConfigFolder, const FileFunction& pFiles);

    /// Without these functions, scenes only change the look of body segments.
    void setRenderFunctions(const GatherSettings& pGather, const ApplySettings& pApply);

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

    /// The same by index. Does nothing if the state doesn't exist, or if it is selected already.
    void selectState(int pState);

    /// Continues the fade. Call this before each simulation step.
    void update();

    /// Stops the evolution, removes all creatures and skeletons, and closes the scene.
    void clear();

protected:
    void open(std::unique_ptr<Scene> pScene);
    void close();
    void applyLook(); ///< the same one for all scenes
    void applyVisualization(RenderSettings pSettings); ///< without the values that don't belong to these files
    void notify(Change pChange) { if (mChangeFunction) mChangeFunction(pChange); }

    std::string mConfigFolder;
    FileFunction mFiles;
    GatherSettings mGatherSettings;
    ApplySettings mApplySettings;
    ChangeFunction mChangeFunction;
    ErrorFunction mErrorFunction;

    std::unique_ptr<Scene> mScene;
    std::string mFileName; ///< the last one that was opened, or that openNext() tried to open
    std::string mPreviousSimulation; ///< settings and boundaries before the scene was opened
    std::string mPreviousVisualization;
    int mPreviousState = 0;
    int mState = 0;
    float mFade = 1.0f; ///< 1: the state is reached
    float mWidth = 1.0f; ///< of the segments in the file with the look
    float mAlpha = 1.0f;
};

} // namespace pl

} // namespace dab
