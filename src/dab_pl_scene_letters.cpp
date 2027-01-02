/** \file dab_pl_scene_letters.cpp
*/

#include "dab_pl_scene_letters.h"
#include "dab_pl_serialize_exception.h"
#include "dab_pl_sim_body_segment.h"
#include "dab_pl_sim_body_simulation.h"

using namespace dab;
using namespace dab::pl;

Vectorf<3>
LettersScene::creaturePosition(int pCreatureIndex) const
{
    const Boundary* box = BodySimulation::get().boundary(boxName(pCreatureIndex));
    if (box == nullptr) throw SerializeException("scenes/" + fileName() + ": each letter needs a boundary, " + boxName(pCreatureIndex) + " is missing");

    const Vectorf<2> center = 0.5f * (box->vertices()[0] + box->vertices()[2]);
    return Vectorf<3>(center.x(), center.y(), 0.0f);
}

void
LettersScene::buildScene()
{
    restoreCreatures(1);
    for (int letter = 0; letter < creatureCount(); ++letter)
    {
        const std::string prefix = "creature" + std::to_string(letter) + "_";
        for (BodySegment* segment : BodySimulation::get().bodySegments())
        {
            if (segment->name().compare(0, prefix.size(), prefix) == 0) BodySimulation::get().addBoundaryAssignment(segment->name(), boxName(letter));
        }
    }
}
