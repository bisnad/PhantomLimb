/** \file dab_pl_sim_angle_motor.h
*/

#pragma once

#include "dab_pl_math_tools.h"
#include "dab_pl_sim_motor_neuron.h"

namespace dab
{

namespace pl
{

/// Changes the rest angles of an angled spring: angle 1, angle 2 and twist, in radians. See AngleSpring.
/// Angles for which minimum and maximum are equal are not controlled by the motor.
/// Has no effect on other springs. For these, use a DirMotor.
class AngleMotor : public MotorNeuron
{
public:
    friend class AngleMotorSetting;
    friend class SimulationSettingsManager;

    AngleMotor(const std::string& pName, const std::string& pNeuronName, const std::string& pSegmentName, unsigned int pSpringIndex);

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
