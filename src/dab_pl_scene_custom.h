/** \file dab_pl_scene_custom.h
*/

#pragma once

#include "dab_pl_scene.h"

namespace dab
{

namespace pl
{

/// A scene that was built with OSC commands, or a changed version of another scene. SceneManager::save() creates its file.
/// Each of its states is a SceneSnapshot, so it has no behavior of its own.
class CustomScene : public Scene
{
public:
    std::string type() const override { return "custom"; }
    bool usesOutlines() const override; ///< if the outlines were part of the scene when it was saved
    bool usesSkeletons() const override;

protected:
    void buildScene() override {}
};

} // namespace pl

} // namespace dab
