/** \file dab_pl_sim_dir_sensor.h
*/

#pragma once

#include "dab_pl_math_tools.h"
#include "dab_pl_sim_sensor_neuron.h"

namespace dab
{

namespace pl
{

/// Measures the difference between the rest direction and the current direction of a spring.
/// Each component is scaled to its range, and the results are added up.
/// Components for which minimum and maximum are equal are ignored.
class DirSensor : public SensorNeuron
{
public:
    friend class DirSensorSetting;
    friend class SimulationSettingsManager;

    DirSensor(const std::string& pName, const std::string& pNeuronName, const std::string& pSegmentName, unsigned int pSpringIndex);
    DirSensor(const std::string& pName, Neuron* pNeuron, DirSpring* pSpring);

    const Vectorf<3>& minDirection() const { return mMinDir; }
    const Vectorf<3>& maxDirection() const { return mMaxDir; }
    void setMinDirection(const Vectorf<3>& pMinDir) { mMinDir = pMinDir; }
    void setMaxDirection(const Vectorf<3>& pMaxDir) { mMaxDir = pMaxDir; }

    void update() override;

    operator std::string() const override;

protected:
    Vectorf<3> mMinDir;
    Vectorf<3> mMaxDir;
};

} // namespace pl

} // namespace dab
