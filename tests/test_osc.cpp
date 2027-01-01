/** \file test_osc.cpp
*   Messages of the Open Sound Control protocol, and sending them over the network.
*/

#include "doctest.h"
#include "dab_pl_osc_receiver.h"
#include "dab_pl_osc_sender.h"
#include "dab_pl_osc_signature.h"

#include <chrono>
#include <cstring>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <thread>
#include <vector>

using namespace dab::pl;

namespace
{

/// A packet, written as text. "|" stands for a zero byte.
std::string
bytes(std::string pText)
{
    for (char& character : pText)
    {
        if (character == '|') character = '\0';
    }
    return pText;
}

std::vector<OscMessage> parse(const std::string& pPacket) { return OscMessage::parse(pPacket.data(), pPacket.size()); }

/// For example "/a i:1 f:0.500000 s:text"
std::string
describe(const OscMessage& pMessage)
{
    std::string result = pMessage.mAddress;
    for (const OscValue& value : pMessage.mValues)
    {
        if (value.mType == OscValue::Type::Int) result += " i:" + std::to_string(value.mInt);
        else if (value.mType == OscValue::Type::Float) result += " f:" + std::to_string(value.mFloat);
        else result += " s:" + value.mText;
    }
    return result;
}

std::string
size(unsigned char pSize)
{
    return std::string(3, '\0') + static_cast<char>(pSize);
}

std::string bundle(const std::string& pContent) { return bytes("#bundle||||||||") + std::string(1, '\1') + pContent; }

int
match(const std::string& pSignature, const std::vector<OscValue>& pValues)
{
    OscArguments arguments;
    return OscSignature(pSignature).match(OscMessage("/a", pValues), arguments);
}

/// Opens a port that no other test uses. Several test programs can run at the same time.
std::unique_ptr<OscReceiver>
openReceiver()
{
    std::random_device random;
    for (int i = 0; i < 50; ++i)
    {
        try
        {
            return std::unique_ptr<OscReceiver>(new OscReceiver(20000 + random() % 20000, true));
        }
        catch (const OscException&)
        {}
    }
    return nullptr;
}

/// Waits until the messages have arrived.
std::vector<OscMessage>
waitForMessages(OscReceiver& pReceiver, size_t pCount)
{
    std::vector<OscMessage> result;
    for (int i = 0; i < 500 && result.size() < pCount; ++i)
    {
        for (const OscMessage& message : pReceiver.messages()) result.push_back(message);
        if (result.size() < pCount) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return result;
}

} // namespace

TEST_SUITE("Osc messages")
{
    TEST_CASE("a message is written as the protocol requires")
    {
        // the example of the OSC 1.0 specification
        const std::string packet = OscMessage("/foo", { 1000, -1, "hello", 1.234f, 5.678f }).toPacket();
        const unsigned char expected[] = {
            0x2f, 0x66, 0x6f, 0x6f, 0, 0, 0, 0, 0x2c, 0x69, 0x69, 0x73, 0x66, 0x66, 0, 0,
            0, 0, 0x3, 0xe8, 0xff, 0xff, 0xff, 0xff, 0x68, 0x65, 0x6c, 0x6c, 0x6f, 0, 0, 0,
            0x3f, 0x9d, 0xf3, 0xb6, 0x40, 0xb5, 0xb2, 0x2d };
        REQUIRE(packet.size() == sizeof(expected));
        CHECK(std::memcmp(packet.data(), expected, sizeof(expected)) == 0);
    }

    TEST_CASE("a message that is written can be read")
    {
        for (const OscMessage& message : {
            OscMessage("/a"),
            OscMessage("/abc", { "", "a", "ab", "abc", "abcd" }),
            OscMessage("/abcd", { 0, std::numeric_limits<int>::min(), std::numeric_limits<int>::max(), -0.25f }),
            OscMessage("/long", { std::string(10000, 'x'), 3 }) })
        {
            const std::string packet = message.toPacket();
            CHECK(packet.size() % 4 == 0);
            const std::vector<OscMessage> messages = parse(packet);
            REQUIRE(messages.size() == 1);
            CHECK(describe(messages[0]) == describe(message));
        }
    }

    TEST_CASE("other types of values are converted")
    {
        const std::string header = bytes("/a||");
        const auto values = [&](const std::string& pRest) { return describe(parse(header + pRest)[0]); };

        CHECK(values(bytes(",TF|")) == "/a i:1 i:0");
        CHECK(values(bytes(",[i]||||") + size(7)) == "/a s:[ i:7 s:]");
        CHECK(values(bytes(",S||sym|")) == "/a s:sym");
        CHECK(values(bytes(",c||") + size(65)) == "/a i:65");
        CHECK(values(bytes(",d||") + std::string("\x3f\xe0\0\0\0\0\0\0", 8)) == "/a f:0.500000");
        CHECK(values(bytes(",h||") + std::string("\0\0\0\0\0\0\0\x05", 8)) == "/a i:5");
        CHECK(values(bytes(",h||") + std::string("\xff\xff\xff\xff\xff\xff\xff\xfe", 8)) == "/a i:-2");
        CHECK(values(bytes(",h||") + std::string("\0\0\0\x01\0\0\0\0", 8)) == "/a f:4294967296.000000");
    }

    TEST_CASE("old programs leave out the types if there are no values")
    {
        CHECK(describe(parse(bytes("/a||"))[0]) == "/a");
    }

    TEST_CASE("all messages of a bundle are read")
    {
        const std::string a = bytes("/a||,i||") + size(1);
        const std::string b = bytes("/b||,|||");
        const std::string inner = bundle(size(8) + b);

        CHECK(parse(bundle("")).empty());
        const std::vector<OscMessage> messages = parse(bundle(size(12) + a + size(static_cast<unsigned char>(inner.size())) + inner + size(12) + a));
        REQUIRE(messages.size() == 3);
        CHECK(describe(messages[0]) == "/a i:1");
        CHECK(describe(messages[1]) == "/b");
        CHECK(describe(messages[2]) == "/a i:1");
    }

    TEST_CASE("the arrays of ofxDabOsc are read")
    {
        const float floats[] = { 0.5f, -2.0f };
        const int ints[] = { 7 };
        const std::string packet = bytes("/a||,csbb|||") + size('e') + bytes("fi||")
            + size(8) + std::string(reinterpret_cast<const char*>(floats), 8) + size(4) + std::string(reinterpret_cast<const char*>(ints), 4);
        CHECK(describe(parse(packet)[0]) == "/a s:[ f:0.500000 f:-2.000000 s:] s:[ i:7 s:]");
    }

    TEST_CASE("damaged packets are rejected")
    {
        CHECK_THROWS_AS(parse(""), OscException);
        CHECK_THROWS_AS(parse("/abc"), OscException); // no end
        CHECK_THROWS_AS(parse(bytes("abc|")), OscException); // not an address
        CHECK_THROWS_AS(parse(bytes("/a||abc|")), OscException); // no types
        CHECK_THROWS_AS(parse(bytes("/a||,i||")), OscException); // no value
        CHECK_THROWS_AS(parse(bytes("/a||,i||||")), OscException);
        CHECK_THROWS_AS(parse(bytes("/a||,i|")), OscException); // ends within a group of 4 bytes
        CHECK_THROWS_AS(parse(bytes("/a||,s||text")), OscException);
        CHECK_THROWS_AS(parse(bytes("/a||,x||")), OscException); // unknown type
        CHECK_THROWS_AS(parse(bytes("/a||,b||") + size(4) + "data"), OscException);
        CHECK_THROWS_AS(parse(bytes("/a||,b||") + std::string(4, '\xff') + "data"), OscException);
        CHECK_THROWS_AS(parse(bundle(size(100) + bytes("/a||"))), OscException);
        CHECK_THROWS_AS(parse(bundle(std::string(4, '\xff') + bytes("/a||"))), OscException);
        CHECK_THROWS_AS(parse(bundle(size(0))), OscException);
        CHECK_THROWS_AS(parse(bytes("#bundle|")), OscException);
    }

    TEST_CASE("bundles inside each other have a limit")
    {
        std::string packet = bytes("/a||,|||");
        for (int i = 0; i < 8; ++i) packet = bundle(size(static_cast<unsigned char>(packet.size())) + packet);
        CHECK(parse(packet).size() == 1);
        CHECK_THROWS_AS(parse(bundle(size(static_cast<unsigned char>(packet.size())) + packet)), OscException);
    }

    TEST_CASE("random changes of a packet never cause a crash")
    {
        std::mt19937 random(1);
        const std::string message = OscMessage("/abc", { 1, "text", 0.5f, "[", 2, "]" }).toPacket();
        const std::string original = bundle(size(static_cast<unsigned char>(message.size())) + message + size(static_cast<unsigned char>(message.size())) + message);

        int validCount = 0;
        for (int i = 0; i < 20000; ++i)
        {
            std::string packet = original.substr(0, random() % 4 == 0 ? random() % original.size() : original.size());
            for (int c = random() % 4; c > 0 && !packet.empty(); --c) packet[random() % packet.size()] = static_cast<char>(random() % 256);
            // a copy with the exact size, so that reading too far is noticed by tools
            const std::vector<char> copy(packet.begin(), packet.end());
            try
            {
                OscMessage::parse(copy.data(), copy.size());
                ++validCount;
            }
            catch (const OscException&)
            {}
        }
        CHECK(validCount > 1000);
        CHECK(validCount < 19000);
    }
}

TEST_SUITE("Osc signatures")
{
    TEST_CASE("number and type of the values must match")
    {
        CHECK(match("", {}) == 0);
        CHECK(match("", { 1 }) == -1);
        CHECK(match("s i f", { "a", 1, 0.5f }) == 0);
        CHECK(match("s i f", { "a", 1 }) == -1);
        CHECK(match("s i f", { "a", 1, 0.5f, 2 }) == -1);
        CHECK(match("s i f", { 1, 1, 0.5f }) == -1);
        CHECK(match("s", { 1 }) == -1);
        CHECK(match("f", { "1" }) == -1);
        CHECK(match("f3", { 1.0f, 2.0f, 3.0f }) == 0);
        CHECK(match("f3", { 1.0f, 2.0f }) == -1);
        CHECK(match("t", { "a" }) == 0);
        CHECK(match("t", { 3 }) == 0);
    }

    TEST_CASE("integers and floats are converted if nothing is lost")
    {
        CHECK(match("f", { 1 }) == 1);
        CHECK(match("i", { 2.0f }) == 1);
        CHECK(match("t", { -1.0f }) == 1);
        CHECK(match("f3", { 1, 0.5f, 0 }) == 2);
        CHECK(match("i", { 2.5f }) == -1);
        CHECK(match("i", { 1.0e20f }) == -1);

        OscArguments arguments;
        REQUIRE(OscSignature("i f").match(OscMessage("/a", { -3.0f, 4 }), arguments) == 2);
        CHECK(arguments.integer(0) == -3);
        CHECK(arguments.number(1) == 4.0f);
    }

    TEST_CASE("numbers must be finite")
    {
        CHECK(match("f", { std::numeric_limits<float>::quiet_NaN() }) == -1);
        CHECK(match("f*", { 1.0f, std::numeric_limits<float>::infinity() }) == -1);
        CHECK(match("i", { std::numeric_limits<float>::infinity() }) == -1);
    }

    TEST_CASE("lists end at a separator, or where the type changes")
    {
        OscArguments arguments;
        const OscSignature signature("s f* f*");
        REQUIRE(signature.match(OscMessage("/a", { "n", "[", 1.0f, 2.0f, "]", "[", 3.0f, "]" }), arguments) == 0);
        CHECK(arguments.numbers(1) == std::vector<float>{ 1.0f, 2.0f });
        CHECK(arguments.numbers(2) == std::vector<float>{ 3.0f });
        REQUIRE(signature.match(OscMessage("/a", { "n", 1.0f, ",", 2.0f, 3.0f }), arguments) == 0);
        CHECK(arguments.numbers(2).size() == 2);

        CHECK(signature.match(OscMessage("/a", { "n", 1.0f, 2.0f }), arguments) == -1);
        CHECK(signature.match(OscMessage("/a", { "n", "[", "]", 2.0f }), arguments) == -1);

        REQUIRE(OscSignature("s* f").match(OscMessage("/a", { "a", "b", 1.0f }), arguments) == 0);
        CHECK(arguments.texts(0) == std::vector<std::string>{ "a", "b" });

        // integers in between don't end the list if the rest would not match
        REQUIRE(OscSignature("f*").match(OscMessage("/a", { 0, 0.5f, 1 }), arguments) == 2);
        CHECK(arguments.numbers(0) == std::vector<float>{ 0.0f, 0.5f, 1.0f });
    }

    TEST_CASE("a single value after pairs doesn't need a separator")
    {
        OscArguments arguments;
        const OscSignature pairs("f2*");
        const OscSignature pairsAndFlag("f2* i");
        const OscMessage contour("/a", { 0, 0.5f, 1, 2 });
        const OscMessage contourAndFlag("/a", { 0, 0.5f, 1, 2, 1 });

        CHECK(pairs.match(contour, arguments) == 3);
        CHECK(pairsAndFlag.match(contour, arguments) == -1);
        CHECK(pairs.match(contourAndFlag, arguments) == -1);
        REQUIRE(pairsAndFlag.match(contourAndFlag, arguments) >= 0);
        CHECK(arguments.numbers(0).size() == 4);
        CHECK(arguments.integer(1) == 1);
    }

    TEST_CASE("names can contain the characters of separators")
    {
        OscArguments arguments;
        REQUIRE(OscSignature("s f").match(OscMessage("/a", { "_reg_neuron[0-3]", "[", 1.0f, "]" }), arguments) == 0);
        CHECK(arguments.text(0) == "_reg_neuron[0-3]");
        CHECK(match("s", { "" }) == 0);
    }
}

TEST_SUITE("Osc network")
{
    TEST_CASE("messages arrive in the order in which they are sent")
    {
        const std::unique_ptr<OscReceiver> receiver = openReceiver();
        REQUIRE(receiver != nullptr);
        OscSender sender("127.0.0.1", receiver->port());

        for (int i = 0; i < 100; ++i) sender.send(OscMessage("/count", { i, "text", 0.5f }));
        const std::vector<OscMessage> messages = waitForMessages(*receiver, 100);
        REQUIRE(messages.size() == 100);
        for (int i = 0; i < 100; ++i) CHECK(describe(messages[i]) == "/count i:" + std::to_string(i) + " s:text f:0.500000");
        CHECK(receiver->messages().empty());
        CHECK(receiver->error().empty());
    }

    TEST_CASE("damaged packets are reported, and the next ones still arrive")
    {
        const std::unique_ptr<OscReceiver> receiver = openReceiver();
        REQUIRE(receiver != nullptr);
        OscSender sender("localhost", receiver->port());

        sender.send(OscMessage("no address"));
        sender.send(OscMessage("/a"));
        CHECK(waitForMessages(*receiver, 1).size() == 1);
        CHECK(receiver->error() == "the OSC packet doesn't start with an address");
        CHECK(receiver->error().empty());
    }

    TEST_CASE("a receiver can be closed at any time")
    {
        for (int i = 0; i < 50; ++i)
        {
            const std::unique_ptr<OscReceiver> receiver = openReceiver();
            REQUIRE(receiver != nullptr);
            if (i % 2 == 0) std::this_thread::sleep_for(std::chrono::milliseconds(i % 5));
        }
    }

    TEST_CASE("a port can only be opened once, but again after it was closed")
    {
        std::unique_ptr<OscReceiver> receiver = openReceiver();
        REQUIRE(receiver != nullptr);
        const int port = receiver->port();
        CHECK_THROWS_AS(OscReceiver(port, true), OscException);
        receiver.reset();
        CHECK_NOTHROW(OscReceiver(port, true));
    }

    TEST_CASE("ports and hosts that don't exist are rejected")
    {
        CHECK_THROWS_AS(OscReceiver(0), OscException);
        CHECK_THROWS_AS(OscReceiver(65536), OscException);
        CHECK_THROWS_AS(OscSender("127.0.0.1", 0), OscException);
        CHECK_THROWS_AS(OscSender("", 7400), OscException);
    }
}
