/** \file dab_pl_vis_ground_renderer.h
*/

#pragma once

#include "ofMain.h"

namespace dab
{

namespace pl
{

/// Draws a grid on everything that creatures can stand on: the floor of a box with friction, and the ground plane.
/// Uses the current camera and blend settings of openFrameworks.
class GroundRenderer
{
public:
    void render() const;

protected:
    void renderFloor() const;
    void renderPlane() const;

    ofColor mColor = ofColor(70);
};

} // namespace pl

} // namespace dab
