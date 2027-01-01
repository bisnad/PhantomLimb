/** \file dab_pl_osc_message.h
*/

#pragma once

#include <stdexcept>
#include <string>
#include <vector>

namespace dab
{

namespace pl
{

class OscException : public std::runtime_error
{
public:
    explicit OscException(const std::string& pMessage)
    : std::runtime_error(pMessage)
    {}
};

/// A single argument of a message.
struct OscValue
{
    enum class Type
    {
        Int,
        Float,
        Text
    };

    OscValue(int pValue) : mType(Type::Int), mInt(pValue), mFloat(static_cast<float>(pValue)) {}
    OscValue(float pValue) : mType(Type::Float), mFloat(pValue) {}
    OscValue(const std::string& pValue) : mType(Type::Text), mText(pValue) {}
    OscValue(const char* pValue) : mType(Type::Text), mText(pValue) {}

    Type mType;
    int mInt = 0;
    float mFloat = 0.0f; ///< also valid for integers
    std::string mText;
};

/// A message of the Open Sound Control protocol, for example "/SetNeuronActivity", "neuron0", 0.5.
///
/// The other number types of the protocol are converted to int or float. Arrays become "[", values, "]".
struct OscMessage
{
    OscMessage() {}
    explicit OscMessage(const std::string& pAddress) : mAddress(pAddress) {}
    OscMessage(const std::string& pAddress, const std::vector<OscValue>& pValues) : mAddress(pAddress), mValues(pValues) {}

    /// Reads a network packet: one message, or a bundle of messages. Time tags of bundles are ignored.
    /// Also understands the arrays of ofxDabOsc, but not its messages that are split into several packets.
    /// Throws an OscException if the packet is damaged.
    static std::vector<OscMessage> parse(const char* pData, size_t pSize);

    std::string toPacket() const;

    std::string mAddress;
    std::vector<OscValue> mValues;
};

} // namespace pl

} // namespace dab
