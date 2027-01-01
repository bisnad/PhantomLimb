/** \file dab_pl_osc_signature.cpp
*/

#include "dab_pl_osc_signature.h"

#include <cmath>
#include <sstream>

using namespace dab;
using namespace dab::pl;

std::vector<float>
OscArguments::numbers(size_t pIndex) const
{
    std::vector<float> result;
    for (const OscValue& value : mArguments[pIndex]) result.push_back(value.mFloat);
    return result;
}

std::vector<std::string>
OscArguments::texts(size_t pIndex) const
{
    std::vector<std::string> result;
    for (const OscValue& value : mArguments[pIndex]) result.push_back(value.mText);
    return result;
}

OscSignature::OscSignature(const std::string& pSignature)
{
    std::istringstream stream(pSignature);
    std::string token;

    while (stream >> token)
    {
        const bool repeated = token.back() == '*';
        const std::string count = token.substr(1, token.size() - (repeated ? 2 : 1));
        mTokens.push_back({ token[0], count.empty() ? 1 : std::stoi(count), repeated });
    }
}

int
OscSignature::match(const OscMessage& pMessage, OscArguments& pArguments) const
{
    std::vector<Value> values;
    bool first = true;

    for (const OscValue& value : pMessage.mValues)
    {
        // a regular expression can also contain these characters, so the whole text must match
        const bool separator = value.mType == OscValue::Type::Text && !value.mText.empty() && value.mText.find_first_not_of(",[]") == std::string::npos;
        if (separator) first = true;
        else
        {
            values.push_back({ &value, first });
            first = false;
        }
    }

    pArguments.mArguments.assign(mTokens.size(), std::vector<OscValue>());
    return match(values, 0, 0, pArguments);
}

int
OscSignature::match(const std::vector<Value>& pValues, size_t pValueIndex, size_t pTokenIndex, OscArguments& pArguments) const
{
    if (pTokenIndex == mTokens.size()) return pValueIndex == pValues.size() ? 0 : -1;

    const Token& token = mTokens[pTokenIndex];
    std::vector<OscValue> argument;
    int conversionCount = 0;
    size_t vI = pValueIndex;

    const auto matchRest = [&]
    {
        OscArguments arguments = pArguments;
        const int restCount = match(pValues, vI, pTokenIndex + 1, arguments);
        if (restCount < 0) return -1;

        arguments.mArguments[pTokenIndex] = argument;
        pArguments = arguments;
        return restCount + conversionCount;
    };

    if (!token.mRepeated)
    {
        for (int i = 0; i < token.mCount; ++i, ++vI)
        {
            if (vI >= pValues.size() || !convert(*pValues[vI].mValue, token.mType, argument, conversionCount)) return -1;
        }
        return matchRest();
    }

    // The argument ends before a separator. Without one, it can also end where the type changes. Pairs can
    // end anywhere, because a single value after them can't belong to them.
    for (; vI < pValues.size(); ++vI)
    {
        const bool start = vI == pValueIndex;
        if (!start && pValues[vI].mFirst) break;
        if (!start && argument.size() % token.mCount == 0 && (token.mCount > 1 || pValues[vI].mValue->mType != pValues[vI - 1].mValue->mType))
        {
            const int result = matchRest();
            if (result >= 0) return result;
        }
        if (!convert(*pValues[vI].mValue, token.mType, argument, conversionCount)) break;
    }

    return argument.empty() || argument.size() % token.mCount != 0 ? -1 : matchRest();
}

bool
OscSignature::convert(const OscValue& pValue, char pType, std::vector<OscValue>& pArgument, int& pConversionCount)
{
    const bool isText = pValue.mType == OscValue::Type::Text;
    const bool isInt = pValue.mType == OscValue::Type::Int;
    if (!isText && !std::isfinite(pValue.mFloat)) return false;

    if (pType == 's' || (pType == 't' && isText))
    {
        if (!isText) return false;
        pArgument.push_back(pValue);
        return true;
    }
    if (isText) return false;

    if (pType == 'f')
    {
        if (isInt) ++pConversionCount;
        pArgument.push_back(pValue.mFloat);
        return true;
    }

    // integers
    if (isInt) pArgument.push_back(pValue);
    else
    {
        if (std::floor(pValue.mFloat) != pValue.mFloat || std::fabs(pValue.mFloat) > 1.0e6f) return false;
        pArgument.push_back(static_cast<int>(pValue.mFloat));
        ++pConversionCount;
    }
    return true;
}
