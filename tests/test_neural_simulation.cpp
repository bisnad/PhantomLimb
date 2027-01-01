/** \file test_neural_simulation.cpp
*/

#include "doctest.h"
#include "dab_pl_sim_neural_simulation.h"

#include <cmath>
#include <string>
#include <vector>

using namespace dab::pl;

namespace
{

/// Neurons register themselves with the global simulation. This removes them again after each test.
struct Network
{
    Network()
    : sim(NeuralSimulation::get())
    {
        clear();
    }

    ~Network()
    {
        clear();
    }

    void clear()
    {
        while (!sim.neurons().empty()) delete sim.neurons().back();
    }

    /// A neuron without any activity of its own. It fires at an activity of 0.5, and then drops by 1.
    Neuron* add(const std::string& pName, float pActivity = 0.0f, int pRefractoryPeriod = 0)
    {
        return new Neuron(pName, pActivity, 0.0f, 1.0f, 0.0f, 0.0f, 0.5f, 1.0f, pRefractoryPeriod);
    }

    void step(int pCount = 1)
    {
        for (int i = 0; i < pCount; ++i) sim.update();
    }

    NeuralSimulation& sim;
};

/// Number of steps until the activity of the neuron rises above zero, or -1.
int
stepsUntilActive(Network& pNetwork, const Neuron* pNeuron)
{
    for (int step = 1; step <= 50; ++step)
    {
        pNetwork.step();
        if (pNeuron->activity() > 0.0f) return step;
    }

    return -1;
}

} // namespace

TEST_SUITE("Neuron")
{

TEST_CASE("neurons register and unregister themselves")
{
    Network network;
    Neuron* a = network.add("a");
    Neuron* b = network.add("b");

    REQUIRE(network.sim.neurons().size() == 2);
    CHECK(network.sim.neuron(0u) == a);
    CHECK(network.sim.neuron(2u) == nullptr);
    CHECK(network.sim.neuron("b") == b);
    CHECK(network.sim.neuron("c") == nullptr);

    delete a;
    CHECK(network.sim.neurons().size() == 1);
    CHECK(network.sim.neuron("a") == nullptr);
    CHECK(network.sim.neuron("b") == b);
}

TEST_CASE("neurons without a name get a unique one")
{
    Network network;
    Neuron* a = new Neuron();
    Neuron* b = new Neuron(0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.5f, 1.0f, 0);

    CHECK(a->name() != b->name());
    CHECK(network.sim.neurons().size() == 2);
}

TEST_CASE("deleting a neuron with a name that is already taken does not affect the first one")
{
    Network network;
    Neuron* first = network.add("a");
    Neuron* second = network.add("a"); // is not registered
    CHECK(network.sim.neurons().size() == 1);

    delete second;
    CHECK(network.sim.neurons().size() == 1);
    CHECK(network.sim.neuron("a") == first);
}

TEST_CASE("a new activity takes effect with the next step")
{
    Network network;
    Neuron* neuron = network.add("a");
    neuron->setActivity(0.2f);
    neuron->addActivity(0.1f);
    CHECK(neuron->activity() == 0.0f);

    network.step();
    CHECK(neuron->activity() == doctest::Approx(0.3f));
}

TEST_CASE("the activity changes by gain and decay, and stays within its limits")
{
    Network network;
    Neuron* neuron = new Neuron("a", 0.5f, 0.2f, 0.9f, 0.0f, 0.0f, 10.0f, 1.0f, 0);

    SUBCASE("gain and decay")
    {
        neuron->setGain(0.3f);
        neuron->setDecay(0.1f);
        network.step();
        CHECK(neuron->activity() == doctest::Approx(0.7f));
    }
    SUBCASE("limited after the gain, before the decay")
    {
        neuron->setGain(5.0f);
        neuron->setDecay(0.1f);
        network.step();
        CHECK(neuron->activity() == doctest::Approx(0.8f));
    }
    SUBCASE("lower limit")
    {
        neuron->setDecay(5.0f);
        network.step();
        CHECK(neuron->activity() == doctest::Approx(0.2f));
    }
}

// Unusual as well, but creatures were tuned with it: many of their activities are beyond the limits.
TEST_CASE("original behaviour: incoming signals can go beyond the limits for one step")
{
    // a signal that arrives after the target was updated is not limited before the next step
    Network network;
    Neuron* target = network.add("target");
    Neuron* source = network.add("source", 1.0f);
    target->setFireThreshold(10.0f);
    source->connect(target, 3.0f, 0);

    network.step();
    CHECK(target->activity() == doctest::Approx(3.0f));
    network.step();
    CHECK(target->activity() == doctest::Approx(1.0f));
}

TEST_CASE("a neuron fires from its threshold on")
{
    Network network;
    Neuron* source = network.add("source");
    Neuron* target = network.add("target");
    target->setFireThreshold(10.0f);
    source->connect(target, 0.5f, 0);

    SUBCASE("below the threshold")
    {
        source->setActivity(0.49f);
        network.step(5);
        CHECK(target->activity() == 0.0f);
        CHECK(source->activity() == doctest::Approx(0.49f));
    }
    SUBCASE("at the threshold: passes on its activity, and drops by the fire decay")
    {
        source->setActivity(0.5f);
        source->setFireDecay(0.3f);
        network.step(2);
        CHECK(target->activity() == doctest::Approx(0.25f));
        CHECK(source->activity() == doctest::Approx(0.2f));
    }
}

TEST_CASE("a neuron does not fire again during its refractory period")
{
    const int expectedFireCounts[][2] = { { 0, 12 }, { 1, 12 }, { 2, 6 }, { 3, 4 }, { 4, 3 } }; // period, count in 12 steps

    for (const int* expected : expectedFireCounts)
    {
        CAPTURE(expected[0]);
        Network network;
        Neuron* source = new Neuron("source", 1.0f, 1.0f, 1.0f, 0.0f, 0.0f, 0.5f, 0.0f, expected[0]); // always active
        Neuron* target = new Neuron("target", 0.0f, 0.0f, 1000.0f, 0.0f, 0.0f, 10000.0f, 0.0f, 0);
        source->connect(target, 1.0f, 0);
        network.step(12);

        CHECK(target->activity() == doctest::Approx(static_cast<float>(expected[1])));
    }
}

}

TEST_SUITE("NeuralConnection")
{

TEST_CASE("connecting and disconnecting neurons")
{
    Network network;
    Neuron* a = network.add("a");
    Neuron* b = network.add("b");
    NeuralConnection* connection = a->connect(b, 0.7f, 3);

    REQUIRE(connection != nullptr);
    CHECK(connection->neuron1() == a);
    CHECK(connection->neuron2() == b);
    CHECK(connection->scale() == 0.7f);
    CHECK(connection->delay() == 3);
    CHECK(a->outputConnectionCount() == 1);
    CHECK(a->inputConnectionCount() == 0);
    CHECK(b->inputConnectionCount() == 1);
    CHECK(a->isConnected(b));
    CHECK(b->isConnected(a));
    CHECK(network.sim.connections().size() == 1);

    // connecting again changes the existing connection
    CHECK(a->connect(b, 0.2f, 1) == nullptr);
    CHECK(connection->scale() == 0.2f);
    CHECK(connection->delay() == 1);
    CHECK(network.sim.connections().size() == 1);

    b->disconnect(a); // there is no connection in this direction
    CHECK(a->isConnected(b));
    a->disconnect(b);
    CHECK_FALSE(a->isConnected(b));
    CHECK(b->inputConnectionCount() == 0);
    CHECK(network.sim.connections().empty());
}

TEST_CASE("deleting a neuron removes its connections")
{
    Network network;
    Neuron* a = network.add("a");
    Neuron* b = network.add("b");
    Neuron* c = network.add("c");
    a->connect(b);
    b->connect(c);
    b->connect(b);
    c->connect(a);
    CHECK(network.sim.connections().size() == 4);

    delete b;
    REQUIRE(network.sim.connections().size() == 1);
    CHECK(network.sim.connections()[0]->neuron1() == c);
    CHECK(a->outputConnectionCount() == 0);
    CHECK(c->inputConnectionCount() == 0);
    network.step(3);
}

TEST_CASE("connections can be found by the names of their neurons")
{
    Network network;
    Neuron* a = network.add("a");
    Neuron* b = network.add("b");
    NeuralConnection* connection = a->connect(b);

    CHECK(connection->name() == "a_b");
    CHECK(network.sim.connection("a_b") == connection);
    CHECK(network.sim.connection("a", "b") == connection);
    CHECK(network.sim.connection("b", "a") == nullptr);
}

TEST_CASE("signals of two sources add up")
{
    Network network;
    Neuron* a = network.add("a", 0.5f);
    Neuron* b = network.add("b", 1.0f);
    Neuron* target = network.add("target");
    target->setFireThreshold(10.0f);
    a->connect(target, 0.4f, 0);
    b->connect(target, 0.3f, 0);
    network.step();

    CHECK(target->activity() == doctest::Approx(0.5f));
}

TEST_CASE("a negative scale inhibits")
{
    Network network;
    Neuron* source = network.add("source", 1.0f);
    Neuron* target = network.add("target", 0.4f);
    source->connect(target, -0.3f, 0);
    network.step();

    CHECK(target->activity() == doctest::Approx(0.1f));
}

TEST_CASE("signals that are on their way can be removed")
{
    Network network;
    Neuron* source = network.add("source", 1.0f);
    Neuron* target = network.add("target");
    NeuralConnection* connection = source->connect(target, 0.3f, 10);
    network.step();
    CHECK(connection->signalQueue().size() == 1);

    connection->clearQueue();
    network.step(20);
    CHECK(target->activity() == 0.0f);
}

// This is unusual, but the original software has it and its creatures were tuned with it.
TEST_CASE("original behaviour: signals travel twice per step, so the delays are half as long")
{
    const int expectedSteps[][2] = { { 0, 1 }, { 1, 2 }, { 2, 2 }, { 3, 3 }, { 4, 3 }, { 9, 6 }, { 10, 6 } }; // delay, steps

    for (const int* expected : expectedSteps)
    {
        CAPTURE(expected[0]);
        Network network;
        Neuron* source = network.add("source", 1.0f);
        Neuron* target = network.add("target");
        source->connect(target, 0.3f, expected[0]);

        CHECK(stepsUntilActive(network, target) == expected[1]);
    }
}

}

TEST_SUITE("NeuralSimulation")
{

TEST_CASE("neurons can be found with regular expressions")
{
    Network network;
    Neuron* a = network.add("creature0_neuron1");
    Neuron* b = network.add("creature0_neuron2");
    network.add("creature1_neuron1");

    CHECK(network.sim.neurons("creature0") == std::vector<Neuron*>{ a, b });
    CHECK(network.sim.neurons("^creature.*2$") == std::vector<Neuron*>{ b });
    CHECK(network.sim.neurons("").size() == 3);
}

TEST_CASE("an invalid regular expression finds nothing")
{
    // patterns also come in over the network, so they must not stop the software
    Network network;
    network.add("a")->connect(network.add("b"));

    std::vector<Neuron*> neurons;
    std::vector<NeuralConnection*> connections;
    CHECK_NOTHROW(neurons = network.sim.neurons("a("));
    CHECK_NOTHROW(connections = network.sim.connections("", "a("));
    CHECK(neurons.empty());
    CHECK(connections.empty());
}

// The evolution relies on this: it looks for connections("creature0", ""),
// which also has to find connections from the skeleton to the creature.
TEST_CASE("original behaviour: both patterns are searched within the whole connection name")
{
    Network network;
    Neuron* skeleton = network.add("Skeleton0_neuron0");
    Neuron* creature = network.add("creature0_neuron0");
    Neuron* other = network.add("creature1_neuron0");
    NeuralConnection* in = skeleton->connect(creature);
    NeuralConnection* own = creature->connect(creature);
    skeleton->connect(other);

    CHECK(network.sim.connections("creature0", "") == std::vector<NeuralConnection*>{ in, own }); // sorted by name
    CHECK(network.sim.connections("creature0", "Skeleton0") == std::vector<NeuralConnection*>{ in });
}

TEST_CASE("removeNeurons() keeps the neurons of external sensors")
{
    Network network;
    Neuron* skeleton = network.add("Skeleton0_neuron0");
    Neuron* imu = network.add("leftIMU0");
    Neuron* creature = network.add("creature0_Skeleton");
    skeleton->connect(creature);
    network.sim.removeNeurons();

    CHECK(network.sim.neurons() == std::vector<Neuron*>{ skeleton, imu });
    CHECK(network.sim.connections().empty());
    CHECK(skeleton->outputConnectionCount() == 0);
}

TEST_CASE("removeIsolatedNeurons() deletes neurons without a path to a used neuron")
{
    Network network;
    Neuron* used = network.add("used");
    Neuron* before = network.add("before");
    Neuron* after = network.add("after");
    Neuron* sideBranch = network.add("sideBranch");
    Neuron* alone = network.add("alone");
    Neuron* pair1 = network.add("pair1");
    Neuron* pair2 = network.add("pair2");
    before->connect(used);
    used->connect(after);
    sideBranch->connect(after); // linked to the used neuron through another one
    pair1->connect(pair2);
    pair2->connect(pair1);
    alone->connect(alone);

    SUBCASE("one used neuron")
    {
        network.sim.removeIsolatedNeurons({ used });
        CHECK(network.sim.neurons() == std::vector<Neuron*>{ used, before, after, sideBranch });
        CHECK(network.sim.connections().size() == 3);
    }
    SUBCASE("several used neurons")
    {
        network.sim.removeIsolatedNeurons({ after, pair2 });
        CHECK(network.sim.neurons() == std::vector<Neuron*>{ used, before, after, sideBranch, pair1, pair2 });
    }
    SUBCASE("no used neurons")
    {
        network.sim.removeIsolatedNeurons({});
        CHECK(network.sim.neurons().empty());
        CHECK(network.sim.connections().empty());
    }

    network.step();
}

// Recorded with the code as ported from the original software, before it was refactored.
// If this fails, neural networks behave differently than before.
TEST_CASE("reference run: a network behaves as recorded")
{
    struct Record { int step; double activities[8]; };
    const Record records[] =
    {
        { 5, { 0.644160569, 0.481520832, -0.154395655, 0, 0.0821100622, 0, 0.0425999984, 0.532800972 } },
        { 50, { 0, 0.454996437, 0.0106724817, 0.65150106, 0, 0, 0.312391877, 0.434010595 } },
        { 500, { 0, 0.548312545, 0.410744697, 0.579576015, 0, 0, 0.552505851, 0.0811706558 } },
    };

    Network network;
    std::vector<Neuron*> neurons;
    for (int i = 0; i < 8; ++i)
    {
        neurons.push_back(new Neuron("neuron_" + std::to_string(i), 0.137f * i, 0.0f, 1.0f, 0.0213f * (i % 4), 0.0117f * (i % 3), 0.5f + 0.0531f * (i % 5), 0.617f, i % 4));
    }
    for (int i = 0; i < 8; ++i)
    {
        for (int j = 1; j <= 3; ++j) neurons[i]->connect(neurons[(i * j + j) % 8], (i + j) % 3 == 0 ? -0.307f : 0.153f * j, (i * j) % 6);
    }

    int step = 0;
    for (const Record& record : records)
    {
        network.step(record.step - step);
        step = record.step;

        for (int i = 0; i < 8; ++i)
        {
            CAPTURE(step);
            CAPTURE(i);
            CHECK(std::abs(neurons[i]->activity() - record.activities[i]) < 1e-4);
        }
    }
}

}
