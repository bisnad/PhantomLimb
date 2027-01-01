/** \file dab_pl_sim_angle_sensor.h
*/

#pragma once

#include "dab_pl_math_tools.h"
#include "dab_pl_sim_sensor_neuron.h"

namespace dab
{

namespace pl
{

/// Measures the differences between the rest angles and the current angles of an angled spring: angle 1, angle 2
/// and twist, in radians. Each one is scaled to its range, and the results are added up.
/// Angles for which minimum and maximum are equal are ignored.
/// Has no effect on other springs. For these, use a DirSensor.
class AngleSensor : public SensorNeuron
{
public:
    friend class AngleSensorSetting;
    friend class SimulationSettingsManager;

    AngleSensor(const std::string& pName, const std::string& pNeuronName, const std::string& pSegmentName, unsigned int pSpringIndex);
    AngleSensor(const std::string& pName, Neuron* pNeuron, DirSpring* pSpring);

    const Vectorf<3>& minAngles() const { return mMinAngles; }
    const Vectorf<3>& maxAngles() const { return mMaxAngles; }
    void setMinAngles(const Vectorf<3>& pMinAngles) { mMinAngles = pMinAngles; }
    void setMaxAngles(const Vectorf<3>& pMaxAngles) { mMaxAngles = pMaxAngles; }

    void update() override;

    operator std::string() const override;

protected:
    Vectorf<3> mMinAngles;
    Vectorf<3> mMaxAngles;
};

} // namespace pl

} // namespace dab
