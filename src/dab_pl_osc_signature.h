/** \file dab_pl_osc_signature.h
*/

#pragma once

#include "dab_pl_math_tools.h"
#include "dab_pl_osc_message.h"

#include <string>
#include <vector>

namespace dab
{

namespace pl
{

/// The values of a message, arranged according to an OscSignature.
class OscArguments
{
public:
    friend class OscSignature;

    bool isText(size_t pIndex) const { return mArguments[pIndex][0].mType == OscValue::Type::Text; }
    const std::string& text(size_t pIndex) const { return mArguments[pIndex][0].mText; }
    int integer(size_t pIndex) const { return mArguments[pIndex][0].mInt; }
    bool flag(size_t pIndex) const { return integer(pIndex) != 0; }
    float number(size_t pIndex) const { return mArguments[pIndex][0].mFloat; }

    std::vector<float> numbers(size_t pIndex) const;
    std::vector<std::string> texts(size_t pIndex) const;

    /// The first numbers of an argument.
    template<int Dim>
    Vectorf<Dim>
    vector(size_t pIndex) const
    {
        Vectorf<Dim> result;
        for (int d = 0; d < Dim; ++d) result[d] = mArguments[pIndex][d].mFloat;
        return result;
    }

protected:
    std::vector<std::vector<OscValue>> mArguments;
};

/// Describes the values of a message, for example "s i f3 f". The types are:
///
/// - s: text, i: integer, f: number
/// - t: text or integer, for objects that are selected by name or index
/// - f3: three numbers, and so on
/// - s*, f*: one or more, f2*: one or more pairs
///
/// "[", "]" and "," in a message separate its values, such as in: name [ 0 0 1 1 ] [ 2000 ]. This is only
/// necessary after s* or f*, if more values of the same kind follow.
class OscSignature
{
public:
    explicit OscSignature(const std::string& pSignature);

    /// Returns the number of values whose type had to be converted, or -1 if the message doesn't match.
    /// Programs such as Max often send 1 instead of 1.0. Numbers must be finite.
    int match(const OscMessage& pMessage, OscArguments& pArguments) const;

protected:
    struct Token
    {
        char mType;
        int mCount;
        bool mRepeated; ///< also accepts multiples of the count
    };

    struct Value
    {
        const OscValue* mValue;
        bool mFirst; ///< after a separator
    };

    int match(const std::vector<Value>& pValues, size_t pValueIndex, size_t pTokenIndex, OscArguments& pArguments) const;
    static bool convert(const OscValue& pValue, char pType, std::vector<OscValue>& pArgument, int& pConversionCount);

    std::vector<Token> mTokens;
};

} // namespace pl

} // namespace dab
