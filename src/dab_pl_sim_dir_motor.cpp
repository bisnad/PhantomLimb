/** \file dab_pl_sim_dir_motor.cpp
*/

#include "dab_pl_sim_dir_motor.h"
#include "dab_pl_sim_dir_spring.h"

#include <sstream>

using namespace dab;
using namespace dab::pl;

DirMotor::DirMotor(const std::string& pName, const std::string& pNeuronName, const std::string& pSegmentName, unsigned int pSpringIndex)
: MotorNeuron(pName, pNeuronName, pSegmentName, pSpringIndex)
, mMinDir(Vectorf<3>::Zero())
, mMaxDir(Vectorf<3>::Zero())
{}

void
DirMotor::update()
{
    if (mNeuron == nullptr || mSpring == nullptr || mEffectScale <= 0.0f) return;

    const float activity = limitedActivity();
    Vectorf<3> restDir = mSpring->restDir();

    for (int d = 0; d < 3; ++d)
    {
        if (mMinDir[d] == mMaxDir[d]) continue;

        const float newValue = mMinDir[d] + (mMaxDir[d] - mMinDir[d]) * activity;
        restDir[d] += (newValue - restDir[d]) * mEffectScale;
    }

    // halfway between two opposite directions there is no direction: keep the last one
    if (restDir.norm() > 1e-6f) mSpring->setRestDir(restDir);
}

DirMotor::operator std::string() const
{
    std::ostringstream stream;
    stream << "DirMotor\n" << MotorNeuron::operator std::string()
        << "minDir : " << mMinDir.transpose() << "\n"
        << "maxDir : " << mMaxDir.transpose() << "\n";

    return stream.str();
}
