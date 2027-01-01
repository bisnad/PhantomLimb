/** \file dab_pl_osc_message.cpp
*/

#include "dab_pl_osc_message.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>

using namespace dab;
using namespace dab::pl;

namespace
{

const int sMaxBundleDepth = 8;

/// Reads the values of a packet one after the other, and never more than there are.
class PacketReader
{
public:
    PacketReader(const char* pData, size_t pSize)
    : mData(pData)
    , mSize(pSize)
    , mPosition(0)
    {}

    bool atEnd() const { return mPosition >= mSize; }

    /// pCount bytes, followed by zeros up to a multiple of 4.
    const char* bytes(size_t pCount)
    {
        if (pCount > mSize - mPosition) throw OscException("the OSC packet is too short");

        const char* result = mData + mPosition;
        mPosition = std::min(mSize, mPosition + (pCount + 3) / 4 * 4);
        return result;
    }

    uint32_t uint32()
    {
        const unsigned char* data = reinterpret_cast<const unsigned char*>(bytes(4));
        return static_cast<uint32_t>(data[0]) << 24 | static_cast<uint32_t>(data[1]) << 16 | static_cast<uint32_t>(data[2]) << 8 | data[3];
    }

    uint64_t uint64()
    {
        const uint64_t high = uint32();
        return high << 32 | uint32();
    }

    std::string text()
    {
        const char* begin = mData + mPosition;
        const char* end = std::find(begin, mData + mSize, '\0');

        bytes(end - begin + 1); // also fails if the text has no end
        return std::string(begin, end);
    }

protected:
    const char* mData;
    size_t mSize;
    size_t mPosition;
};

template<typename Target, typename Source>
Target
sameBits(Source pValue)
{
    static_assert(sizeof(Target) == sizeof(Source), "different sizes");
    Target result;
    std::memcpy(&result, &pValue, sizeof(Target));
    return result;
}

OscValue
number(int64_t pValue)
{
    if (pValue < std::numeric_limits<int>::min() || pValue > std::numeric_limits<int>::max()) return static_cast<float>(pValue);
    return static_cast<int>(pValue);
}

/// Arrays of ofxDabOsc. They contain the bytes as they are in the memory of the sender.
template<typename Type>
void
readArray(const char* pData, size_t pSize, std::vector<OscValue>& pValues)
{
    pValues.push_back("[");
    for (size_t position = 0; position + sizeof(Type) <= pSize; position += sizeof(Type))
    {
        Type value;
        std::memcpy(&value, pData + position, sizeof(Type));
        pValues.push_back(value);
    }
    pValues.push_back("]");
}

OscMessage
parseMessage(const char* pData, size_t pSize)
{
    PacketReader reader(pData, pSize);
    OscMessage message(reader.text());
    if (message.mAddress.empty() || message.mAddress[0] != '/') throw OscException("the OSC packet doesn't start with an address");
    if (reader.atEnd()) return message;

    const std::string tags = reader.text();
    if (tags.empty() || tags[0] != ',') throw OscException(message.mAddress + ": the types of the values are missing");

    std::vector<OscValue>& values = message.mValues;
    std::string arrayTags; // only used by ofxDabOsc
    size_t arrayIndex = 0;

    for (size_t tI = 1; tI < tags.size(); ++tI)
    {
        switch (tags[tI])
        {
            case 'i': values.push_back(sameBits<int32_t>(reader.uint32())); break;
            case 'f': values.push_back(sameBits<float>(reader.uint32())); break;
            case 'd': values.push_back(static_cast<float>(sameBits<double>(reader.uint64()))); break;
            case 'h': values.push_back(number(sameBits<int64_t>(reader.uint64()))); break;
            case 'T': values.push_back(1); break;
            case 'F': values.push_back(0); break;
            case 's':
            case 'S': values.push_back(reader.text()); break;
            case '[': values.push_back("["); break;
            case ']': values.push_back("]"); break;
            case 'c':
            {
                const int character = sameBits<int32_t>(reader.uint32());
                if (tI == 1 && character == 'e' && tags.size() > 2 && tags[2] == 's')
                {
                    arrayTags = reader.text();
                    ++tI;
                }
                else values.push_back(character);
                break;
            }
            case 'b':
            {
                const size_t size = reader.uint32();
                const char* data = reader.bytes(size);
                const char arrayTag = arrayIndex < arrayTags.size() ? arrayTags[arrayIndex++] : ' ';
                if (arrayTag == 'f') readArray<float>(data, size, values);
                else if (arrayTag == 'i') readArray<int>(data, size, values);
                else throw OscException(message.mAddress + ": blobs are not supported");
                break;
            }
            default: throw OscException(message.mAddress + ": values of type '" + tags[tI] + "' are not supported");
        }
    }

    return message;
}

void
parsePacket(const char* pData, size_t pSize, int pDepth, std::vector<OscMessage>& pMessages)
{
    const size_t headerSize = 8;
    if (pSize < headerSize || std::memcmp(pData, "#bundle", headerSize) != 0)
    {
        pMessages.push_back(parseMessage(pData, pSize));
        return;
    }
    if (pDepth >= sMaxBundleDepth) throw OscException("too many OSC bundles inside each other");

    PacketReader reader(pData + headerSize, pSize - headerSize);
    reader.uint64(); // time tag
    while (!reader.atEnd())
    {
        const size_t size = reader.uint32();
        parsePacket(reader.bytes(size), size, pDepth + 1, pMessages);
    }
}

void
writeUint32(uint32_t pValue, std::string& pPacket)
{
    for (int shift = 24; shift >= 0; shift -= 8) pPacket.push_back(static_cast<char>(pValue >> shift & 0xFF));
}

void
writeText(const std::string& pText, std::string& pPacket)
{
    pPacket += pText.c_str(); // the text ends at the first zero
    pPacket.append(4 - pPacket.size() % 4, '\0');
}

} // namespace

std::vector<OscMessage>
OscMessage::parse(const char* pData, size_t pSize)
{
    std::vector<OscMessage> messages;
    parsePacket(pData, pSize, 0, messages);
    return messages;
}

std::string
OscMessage::toPacket() const
{
    std::string tags = ",";
    std::string data;

    for (const OscValue& value : mValues)
    {
        switch (value.mType)
        {
            case OscValue::Type::Int:
                tags += 'i';
                writeUint32(sameBits<uint32_t>(static_cast<int32_t>(value.mInt)), data);
                break;
            case OscValue::Type::Float:
                tags += 'f';
                writeUint32(sameBits<uint32_t>(value.mFloat), data);
                break;
            case OscValue::Type::Text:
                tags += 's';
                writeText(value.mText, data);
                break;
        }
    }

    std::string packet;
    writeText(mAddress, packet);
    writeText(tags, packet);
    return packet + data;
}
