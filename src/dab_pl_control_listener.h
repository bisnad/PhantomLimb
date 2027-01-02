/** \file dab_pl_control_listener.h
*/

#pragma once

#include "dab_pl_osc_signature.h"
#include "dab_pl_vis_render_settings.h"

#include <functional>
#include <map>
#include <string>
#include <vector>

namespace dab
{

namespace pl
{

class SimulationSender;
class SkeletonTracker;

/// Executes commands such as "/SetNeuronActivity neuron0 0.5". It understands the messages of the original
/// software. A complete list is in docs/osc_commands.md.
///
/// Objects are selected by name or by index. A negative index selects all of them. A name that starts with
/// "_reg_" is a regular expression: "_reg_creature0" selects everything with "creature0" in its name.
///
/// Gradual changes are not supported yet: commands with a duration only work if it is zero or negative.
class ControlListener
{
public:
    using GatherSettings = std::function<RenderSettings()>;
    using ApplySettings = std::function<void(const RenderSettings&)>;

    using SelectScene = std::function<void(const std::string& pScene)>;
    using SelectSceneState = std::function<void(const std::string& pScene, const std::string& pState)>; ///< pScene is empty for the current scene

    using NewScene = std::function<void()>;
    using SaveScene = std::function<void(const std::string& pScene)>;
    using SaveSceneState = std::function<void(const std::string& pScene, const std::string& pState, float pFadeTime)>; ///< pScene is empty for the current scene

    /// Both must exist longer than the listener.
    ControlListener(SimulationSender& pSender, SkeletonTracker& pSkeletonTracker);

    ControlListener(const ControlListener& pListener) = delete;
    ControlListener& operator=(const ControlListener& pListener) = delete;

    /// Without these functions, commands that change how everything is drawn are not available.
    void setRenderFunctions(const GatherSettings& pGather, const ApplySettings& pApply);

    /// Without these functions, commands for scenes are not available. They can throw a std::runtime_error.
    void setSceneFunctions(const SelectScene& pSelectScene, const SelectSceneState& pSelectState);

    /// The same for commands that create scenes.
    void setSceneFileFunctions(const NewScene& pNewScene, const SaveScene& pSaveScene, const SaveSceneState& pSaveState);

    enum class FileKind { Simulation, Visualization, Creature };
    using Restored = std::function<void(FileKind pKind, const std::string& pFileName, const std::vector<std::string>& pNewSegments)>;

    /// Is called after a file was restored, with its path and the names of the body segments that were added.
    void setRestoredFunction(const Restored& pRestored) { mRestored = pRestored; }

    /// Is called after /ClearSimulation has removed everything, including the creatures of a scene.
    void setClearedFunction(const std::function<void()>& pCleared) { mCleared = pCleared; }

    /// Files are saved in the subfolder "saved" of this folder, no matter which path is in the message.
    /// Otherwise, every computer in the network could overwrite any file. Files to load can be anywhere. If
    /// they are not found, files with the same name in "saved", "creatures", "simulations" and
    /// "visualizations" are used.
    void setConfigFolder(const std::string& pConfigFolder) { mConfigFolder = pConfigFolder; }

    /// pName is a file, or the name of a format such as "Kinect" in the folder "skeleton". Throws an
    /// OscException if it is not found, or a SerializeException if it is not valid.
    void setSkeletonFormat(int pTrackerId, const std::string& pName);

    /// Throws an OscException if the message is not a valid command, or if it can't be executed. Don't call
    /// this while the simulation is updated.
    void execute(const OscMessage& pMessage);

    std::vector<std::string> commandNames() const; ///< without those that are not supported

protected:
    using Function = std::function<void(const OscArguments&)>;

    struct Command
    {
        std::string mSignatureText;
        OscSignature mSignature;
        Function mFunction;
    };

    void add(const std::string& pAddress, const std::string& pSignature, const Function& pFunction);
    void addSimulationCommands();
    void addSegmentCommands();
    void addStructureCommands();
    void addMovementCommands();
    void addNeuronCommands();
    void addMotorCommands();
    void addSensorCommands();
    void addBoundaryCommands();
    void addSkeletonCommands();
    void addFileCommands();
    void addSceneCommands();
    void addSenderCommands();
    void addRenderCommands();
    void addStyleCommands();
    void addUnsupportedCommands();

    void changeSettings(const std::function<void(RenderSettings&)>& pChange);
    std::string saveFileName(const std::string& pFileName) const;
    std::string loadFileName(const std::string& pFileName) const;
    std::string formatFileName(const std::string& pName) const; ///< of a skeleton format, such as "XSensLive"

    SimulationSender& mSender;
    SkeletonTracker& mSkeletonTracker;
    GatherSettings mGatherSettings;
    ApplySettings mApplySettings;
    SelectScene mSelectScene;
    SelectSceneState mSelectSceneState;
    NewScene mNewScene;
    SaveScene mSaveScene;
    SaveSceneState mSaveSceneState;
    std::function<void()> mCleared;
    Restored mRestored;
    void restore(FileKind pKind, const std::string& pFileName, const std::function<void(const std::string&)>& pRestore); ///< pRestore is called with the path of the file
    std::string mConfigFolder;
    std::multimap<std::string, Command> mCommands;
    std::map<std::string, std::string> mUnsupportedCommands; ///< with the reason
};

} // namespace pl

} // namespace dab
