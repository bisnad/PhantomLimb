/** \file dab_pl_sim_touch_sensor.h
*/

#pragma once

#include "dab_pl_sim_sensor_neuron.h"

namespace dab
{

namespace pl
{

/// Measures how long the end of a spring has touched the ground or the collision boundary of its segment: 0 if not at
/// all, 1 if during the whole frame. It doesn't measure how strong the pressure is.
///
/// This range can be changed. If the minimum is larger than the maximum, the sensor is active while nothing is touched.
/// Has no effect if they are equal. Fixed mass points don't touch the ground.
class TouchSensor : public SensorNeuron
{
public:
    TouchSensor(const std::string& pName, const std::string& pNeuronName, const std::string& pSegmentName, unsigned int pSpringIndex);
    TouchSensor(const std::string& pName, Neuron* pNeuron, DirSpring* pSpring);

    float minTouch() const { return mMinTouch; } ///< default: 0
    float maxTouch() const { return mMaxTouch; } ///< default: 1
    void setMinTouch(float pMinTouch) { mMinTouch = pMinTouch; }
    void setMaxTouch(float pMaxTouch) { mMaxTouch = pMaxTouch; }

    void update() override;

    operator std::string() const override;

protected:
    float mMinTouch;
    float mMaxTouch;
};

} // namespace pl

} // namespace dab
