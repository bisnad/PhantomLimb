/** \file dab_pl_scene_file.cpp
*/

#include "dab_pl_scene_file.h"
#include "dab_pl_json_writer.h"

#include <algorithm>
#include <cctype>
#include <sstream>
#include <utility>
#include <vector>

using namespace dab;
using namespace dab::pl;

namespace
{

/// With quotation marks.
std::string text(const std::string& pText) { return JsonWriter::toText(pText); }

std::string text(float pNumber)
{
    std::ostringstream stream;
    stream.precision(7);
    stream << pNumber;
    return stream.str();
}

std::string text(const Vectorf<3>& pVector) { return "[ " + text(pVector.x()) + ", " + text(pVector.y()) + ", " + text(pVector.z()) + " ]"; }

/// pIndent: spaces before each line except for the first one.
std::string stateText(const SceneFile::State& pState, const std::string& pIndent, const std::string& pLineEnd)
{
    const std::string line = pLineEnd + pIndent + "    ";
    std::string sources;
    for (const std::string& file : pState.mCreatureSources) sources += (sources.empty() ? "" : ", ") + text(file);
    if (!sources.empty()) sources = "," + line + "\"CreatureSources\": [ " + sources + " ]";

    return "{" + line + "\"Name\": " + text(pState.mName) + "," + line + "\"FadeTime\": " + text(pState.mFadeTime) + "," + line
        + "\"CreaturesFile\": " + text(pState.mFiles.mCreatures) + "," + line + "\"SimulationFile\": " + text(pState.mFiles.mSimulation) + "," + line
        + "\"VisualizationFile\": " + text(pState.mFiles.mVisualization) + sources + pLineEnd + pIndent + "}";
}

/// Where the states are in the text: the first character of each one, and the first one after it.
std::vector<std::pair<size_t, size_t>> findStates(const std::string& pText)
{
    std::vector<std::pair<size_t, size_t>> states;
    std::string key; // the last text in the upper level
    int depth = 0;
    bool inStates = false;
    for (size_t i = 0; i < pText.size(); ++i)
    {
        const char c = pText[i];
        if (c == '"')
        {
            const size_t start = i + 1;
            for (++i; i < pText.size() && pText[i] != '"'; ++i)
            {
                if (pText[i] == '\\') ++i;
            }
            if (depth == 1) key = pText.substr(start, i - start);
        }
        else if (c == ',' && depth == 1) key.clear();
        else if (c == '{' || c == '[')
        {
            if (depth == 1 && c == '[' && key == "States") inStates = true;
            else if (inStates && depth == 2) states.push_back({ i, i });
            ++depth;
        }
        else if (c == '}' || c == ']')
        {
            --depth;
            if (inStates && depth == 2) states.back().second = i + 1;
            if (inStates && depth == 1) break;
        }
    }

    return states;
}

} // namespace

std::string
SceneFile::fileName(const std::string& pName)
{
    if (pName.empty()) throw SerializeException("the name is empty");
    if (pName.size() > 64) throw SerializeException("the name is too long: " + pName);
    for (char c : pName)
    {
        const bool valid = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == ' ' || c == '_' || c == '-';
        if (!valid) throw SerializeException("a name can only contain letters, digits, spaces, '-' and '_': " + pName);
    }

    std::string result = pName;
    std::replace(result.begin(), result.end(), ' ', '_');

    // Windows doesn't allow files with these names
    std::string lower = result;
    std::transform(lower.begin(), lower.end(), lower.begin(), [](char c) { return static_cast<char>(std::tolower(static_cast<unsigned char>(c))); });
    const bool device = lower == "con" || lower == "prn" || lower == "aux" || lower == "nul"
        || (lower.size() == 4 && (lower.compare(0, 3, "com") == 0 || lower.compare(0, 3, "lpt") == 0) && lower[3] >= '0' && lower[3] <= '9');
    if (device) throw SerializeException("this name is not possible: " + pName);

    return result;
}

std::string
SceneFile::write(const std::string& pName, const SceneSettings::View* pView, const State& pState)
{
    std::string result = "{\n    \"Name\": " + text(pName) + ",\n    \"Type\": \"custom\",\n";
    if (pView != nullptr)
    {
        result += "    \"View\": { \"Position\": " + text(pView->mPosition) + ", \"Target\": " + text(pView->mTarget) + ", \"Up\": " + text(pView->mUp) + ", \"FieldOfView\": " + text(pView->mFieldOfView);
        if (!pView->mFollow.empty()) result += ", \"Follow\": " + text(pView->mFollow);
        result += " },\n";
    }
    return result + "    \"States\": [\n        " + stateText(pState, "        ", "\n") + "\n    ]\n}\n";
}

std::string
SceneFile::setState(const std::string& pText, const State& pState, int pIndex)
{
    const std::vector<std::pair<size_t, size_t>> states = findStates(pText);
    if (states.empty() || pIndex >= static_cast<int>(states.size())) throw SerializeException("the states were not found in the file");

    const std::pair<size_t, size_t>& place = pIndex < 0 ? states.back() : states[pIndex];
    const std::string lineEnd = pText.find("\r\n") != std::string::npos ? "\r\n" : "\n";
    const size_t lineStart = pText.find_last_of('\n', place.first) + 1; // 0 if there is none
    const std::string before = pText.substr(lineStart, place.first - lineStart);
    const std::string indent = before.find_first_not_of(" \t") == std::string::npos ? before : "        ";

    std::string result = pText;
    if (pIndex < 0) result.insert(place.second, "," + lineEnd + indent + stateText(pState, indent, lineEnd));
    else result.replace(place.first, place.second - place.first, stateText(pState, indent, lineEnd));
    return result;
}
