/** \file dab_pl_evo_network_builder.cpp
*/

#include "dab_pl_evo_network_builder.h"
#include "dab_pl_evo_creature.h"
#include "dab_pl_sim_angle_motor.h"
#include "dab_pl_sim_angle_sensor.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_dir_motor.h"
#include "dab_pl_sim_dir_sensor.h"
#include "dab_pl_sim_dir_spring.h"
#include "dab_pl_sim_length_motor.h"
#include "dab_pl_sim_touch_sensor.h"
#include "dab_pl_sim_neural_simulation.h"
#include "dab_pl_sim_neuron.h"

using namespace dab;
using namespace dab::pl;

void
NetworkBuilder::build(const Creature& pCreature, const NetworkBuilderSettings& pSettings)
{
    pCreature.removeNetwork();

    std::vector<Neuron*> sensorNeurons, hiddenNeurons, motorNeurons;
    const auto addNeuron = [](std::vector<Neuron*>& pNeurons, const std::string& pName)
    {
        delete NeuralSimulation::get().neuron(pName); // without connections, it was not removed above
        pNeurons.push_back(new Neuron(pName, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f, 1.0f, 0));
        return pName;
    };

    // in a flat creature, the motors leave the Z component alone
    Vectorf<3> range = Vectorf<3>::Constant(pSettings.mDirectionRange);
    if (pCreature.isFlat()) range.z() = 0.0f;

    Vectorf<3> angleRange(pSettings.mAngleRange, pSettings.mAngleRange, pSettings.mTwistRange);
    if (pCreature.isFlat()) angleRange.tail<2>().setZero();

    for (BodySegment* segment : pCreature.segments())
    {
        const std::string& name = segment->name();
        for (int sI = 0; sI < static_cast<int>(segment->springs().size()); ++sI)
        {
            const DirSpring* spring = segment->springs()[sI];
            const Vectorf<3> restDir = spring->restDir().normalized(); // new segments have other lengths
            const std::string index = std::to_string(sI);

            if (spring->type() == SpringType::Angled)
            {
                AngleSensor* sensor = new AngleSensor(name + "_angleSensor" + index, addNeuron(sensorNeurons, name + "_angleSensorNeuron" + index), name, sI);
                sensor->setMaxAngles(angleRange);

                AngleMotor* angleMotor = new AngleMotor(name + "_angleMotor" + index, addNeuron(motorNeurons, name + "_angleMotorNeuron" + index), name, sI);
                angleMotor->setMinAngles(pCreature.restAngles(spring) - angleRange);
                angleMotor->setMaxAngles(pCreature.restAngles(spring) + angleRange);
            }
            else
            {
                DirSensor* sensor = new DirSensor(name + "_dirSensor" + index, addNeuron(sensorNeurons, name + "_dirSensorNeuron" + index), name, sI);
                sensor->setMaxDirection(range);

                DirMotor* dirMotor = new DirMotor(name + "_dirMotor" + index, addNeuron(motorNeurons, name + "_dirMotorNeuron" + index), name, sI);
                dirMotor->setMinDirection(restDir - range);
                dirMotor->setMaxDirection(restDir + range);
            }

            if (!pSettings.mLengthMotors) continue;

            LengthMotor* lengthMotor = new LengthMotor(name + "_lengthMotor" + index, addNeuron(motorNeurons, name + "_lengthMotorNeuron" + index), name, sI);
            lengthMotor->setMinLength(spring->restLength() * (1.0f - pSettings.mLengthRange));
            lengthMotor->setMaxLength(spring->restLength() * (1.0f + pSettings.mLengthRange));
        }
    }

    const size_t hiddenCount = pSettings.mHiddenNeurons >= 0 ? pSettings.mHiddenNeurons : sensorNeurons.size();
    for (size_t hI = 0; hI < hiddenCount; ++hI) addNeuron(hiddenNeurons, pCreature.namePrefix() + "hiddenNeuron" + std::to_string(hI));

    for (BodySegment* segment : pCreature.segments())
    {
        const std::string& name = segment->name();
        if (pSettings.mTouchSensors && !segment->springs().empty())
        {
            new TouchSensor(name + "_touchSensor", addNeuron(sensorNeurons, name + "_touchSensorNeuron"), name, static_cast<unsigned int>(segment->springs().size()) - 1);
        }
    }

    std::vector<Neuron*> inputNeurons = sensorNeurons;
    for (const std::string& name : pSettings.mInputNeurons)
    {
        if (Neuron* neuron = NeuralSimulation::get().neuron(name)) inputNeurons.push_back(neuron);
    }

    for (Neuron* hidden : hiddenNeurons)
    {
        for (Neuron* input : inputNeurons) input->connect(hidden, 0.0f, 0);
        for (Neuron* other : hiddenNeurons) hidden->connect(other, 0.0f, 0);
        for (Neuron* motor : motorNeurons) hidden->connect(motor, 0.0f, 0);
    }
}
