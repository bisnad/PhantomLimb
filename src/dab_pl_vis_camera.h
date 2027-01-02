/** \file dab_pl_vis_camera.h
*/

#pragma once

#include "ofMain.h"
#include "dab_pl_math_tools.h"

namespace dab
{

namespace pl
{

class Scene;

/// Looks at single creatures or at a scene. The mouse turns and zooms it.
class Camera : public ofEasyCam
{
public:
    void setup();

    void showDefault(); ///< from the front and a little from above
    void showFront(float pDistance); ///< towards the origin

    /// The view of the scene, or the whole stage if it has none.
    void showScene(const Scene& pScene);

    /// Moves along with the creature that the view of the scene follows. Does nothing if there is none.
    void follow(const Scene& pScene);

protected:
    void showStage();

    Vectorf<3> mFollowedPosition = Vectorf<3>::Zero(); ///< of the creature
};

} // namespace pl

} // namespace dab
