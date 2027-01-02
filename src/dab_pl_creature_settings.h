/** \file dab_pl_creature_settings.h
*/

#pragma once

#include "dab_singleton.h"
#include "dab_pl_serialize_data.h"

#include <map>
#include <string>

namespace dab
{

namespace pl
{

/// Stores the values of creatures under a name, and transfers them to other creatures with the same body, without
/// creating them again. In this way, a creature can take over the behavior of an evolved one while it is moving.
///
/// The values are those of neurons, connections, motors, sensors, springs and masses. Positions stay as they are.
/// Parts belong together if they have the same name (without the name of the creature). Parts that exist only on one side
/// are ignored. Neurons of skeletons don't change, because creatures share them.
///
/// Differs from the original software: mass points that are fixed (mass 0) stay fixed.
class CreatureSettingsManager : public Singleton<CreatureSettingsManager>
{
public:
    /// From a creature file. Replaces settings with the same name. If all segments in the file begin with the same name and
    /// "_", this is the name of the creature, and is ignored.
    void store(const std::string& pSettingsName, const std::string& pFileName);

    /// From a creature in the simulation. Its segments are called pCreatureName + "_...".
    void storeCreature(const std::string& pSettingsName, const std::string& pCreatureName);

    bool contains(const std::string& pSettingsName) const { return mSettings.count(pSettingsName) > 0; }
    void clear() { mSettings.clear(); }

    /// pMix is between 0 (nothing changes) and 1 (the creature gets the settings).
    /// Throws a SerializeException if the settings or the creature don't exist.
    void apply(const std::string& pSettingsName, const std::string& pCreatureName, float pMix = 1.0f) const;

    /// A mixture of two settings. 0: only the first ones, 1: only the second ones.
    void apply(const std::string& pSettingsName1, const std::string& pSettingsName2, const std::string& pCreatureName, float pMix) const;

    /// The same with data that contains the full names of everything, so it can belong to several creatures. Activities only
    /// change gradually for neurons without signals, sensors, gain and decay. The others continue as they are.
    static void fade(const CreatureData& pFrom, const CreatureData& pTo, float pMix);

protected:
    std::map<std::string, CreatureData> mSettings;

    const CreatureData& settings(const std::string& pName) const;
};

} // namespace pl

} // namespace dab
