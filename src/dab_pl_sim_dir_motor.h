/** \file dab_pl_sim_dir_motor.h
*/

#pragma once

#include "dab_pl_math_tools.h"
#include "dab_pl_sim_motor_neuron.h"

namespace dab
{

namespace pl
{

/// Changes the rest direction of a spring.
/// Components for which minimum and maximum are equal are not controlled by the motor.
class DirMotor : public MotorNeuron
{
public:
    friend class DirMotorSetting;
    friend class SimulationSettingsManager;

    DirMotor(const std::string& pName, const std::string& pNeuronName, const std::string& pSegmentName, unsigned int pSpringIndex);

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
