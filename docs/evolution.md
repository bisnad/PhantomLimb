# Evolution

A creature keeps its body, and its neural network evolves. Each network is tried out by the creature in the
simulation, and the best ones become the parents of the next generation.

## In the app

| Key | |
|---|---|
| z | next body: worm, six legs, star (all without a network). For the walker, see below |
| n | next creature with a network, or drop a creature file on the window |
| u | directed or angled springs for these bodies |
| m | what the creature should achieve (only before the start) |
| v | start and stop. When you stop, the creature keeps the best network. |
| o | original or physical medium (see below) |
| h | ground and gravity (see below) |
| x | as fast as possible, or in real time |
| i | skip this individual: it gets the worst fitness |
| p | save this individual ("Handpicked") |

Use the Release version of the app. The Debug version is about 100 times slower.

A body without a network starts with random networks. A creature that has one already starts with variations of it.

Each evolution has its own folder in `bin/data/evolution`:

- `Generation3_Phenotype12.json`: the best creature of generation 3. It can be opened like any other creature.
- `genotypes_generation3.json`: all genotypes at the beginning of generation 3. To continue from there, first drop a
  creature of the same evolution on the window, and then this file.

Genotype files of the original software can't be opened. Instead, open its best creature (`Generation..._Phenotype....json`)
and let it evolve further.

## Fitness functions

| Class | The creature |
|---|---|
| DistanceFitness | moves as far away as possible (used last in the original software) |
| DirectionFitness | moves in one direction, and not to the side |
| ForwardFitness | moves in the direction of its body. Backward movement is subtracted |
| NewAreaFitness | gets to many new places. Coming back or moving in circles brings nothing more |
| PathFitness | moves along a long path, which doesn't have to lead anywhere. With an interval such as 66 steps, rocking on the spot doesn't count |
| GroundContactFitness | touches the ground all the time instead of hopping. Use it as a factor (needs the ground or a boundary with friction) |
| ActivityFitness | moves its body a lot, also on the spot |
| SkeletonSensorFitness | has sensors that are as active as those of a tracked person |
| SkeletonSpreadFitness | spreads its springs like the arms and legs of a tracked person |
| CustomFitness | does whatever you measure in your own function |

Each function measures one thing. Combine those that fit the task. They are added up with weights, and a negative weight
makes a value as small as possible:

```cpp
Fitness& fitness = EvolutionManager::get().fitness();
fitness.add(std::make_unique<DistanceFitness>());
fitness.add(std::make_unique<ActivityFitness>(), -0.5f);
fitness.add(std::make_unique<CustomFitness>("height", [](const Creature& creature) { return creature.center().y(); }), 2.0f);
```

Conditions can be used as factors. Their values are between 0 and 1, and with a larger strictness, small values reduce the
fitness more. This creature explores its surroundings, prefers to move forward, and must not hop:

```cpp
fitness.add(std::make_unique<NewAreaFitness>());
fitness.add(std::make_unique<ForwardFitness>(), 0.5f);
fitness.multiply(std::make_unique<GroundContactFitness>(), 4.0f); // strictness
// (new area + 0.5 forward) * ground contact^4
```

The functions for tracked persons need a skeleton that moves in the same way for each individual. Put a recording into
`EvolutionManager::get().skeletonRecorder()`. To let a creature react to the person, its network needs connections to
the skeleton: see `NetworkBuilderSettings::mInputNeurons`.

## Medium

Creatures swim in one of two media. Key `o`, `/SetMedium` or `SpringSimulation::setMedium()` changes it. Simulation
files contain the medium, creature files don't.

- **Original** (default): the formulas of the original software. They always push a spring towards its first point, so
  nearly any movement makes a creature swim. They are not physical.
- **Physical**: a thick fluid, in which nothing glides on. It only resists movements, across the body twice as much as
  along it. To get ahead, a creature needs a wave that runs along its body. Moving to and fro leads nowhere. Creatures
  are much slower and need more generations.

Creatures have to evolve in the medium they are used in. For the physical medium, use angled springs: directed springs
can turn a creature without touching the medium.

With `/SetMediumDragRatio`, swimming gets easier (more than 2, as if the body had fins) or nearly impossible (1).

Example: `simulations/physical_worm.json` (drop it on the window), which evolved for 30 generations.

## Ground

Key `h` or `/SetGroundActive 1` adds a flat, endless ground with friction. It works in both media, and needs gravity:
key `h` also switches it on, and with OSC, use `/SetGravity 0. -0.001 0.`. Simulation files contain the ground,
creature files don't.

- A foot stands still as long as it is not pulled sideways too strongly, and slides otherwise. With the default friction
  of 0.8, a body starts to slide on a slope of 39 degrees.
- The mass points touch the ground, not the surface of the body.
- For a creature that walks on land, use the physical medium with little resistance: `/SetMedium Physical` and
  `/SetMediumDrag 0.05`. With more, it walks on the bottom of a thick fluid.
- The joints must be strong enough to carry the body. A stiffness (`/SetBodySegmentSpringDirStiffness`) of 1 is enough
  for a small creature with six legs and a gravity of 0.001.
- Use angled springs. Directed springs can turn a creature without touching the ground.

### Boxes with friction

A boundary with friction is a solid surface, with the same laws as the ground. So creatures can walk on the floor of a
box, and its walls stop them: `/SetBoundaryFriction box 0.8`. It needs gravity, but no ground. Files contain the friction.

- Boundaries have no friction by default. Then they work as in the original software, and swimming creatures move as before.
- Only creatures that are assigned to the boundary feel it.
- As soon as a creature is assigned to a boundary with friction, or if the ground is on, all forces are calculated
  together. This slightly changes how all creatures move.

### Touch sensors

A touch sensor measures how long the end of a spring has touched the ground during the last frame, from 0 (not at all)
to 1 (all the time). It also feels the collision boundaries of its segment, but not how strong the pressure is. If its
minimum is larger than its maximum, it is active while nothing is touched.

A body without a network gets one at the end of each segment if the ground is on, or if a boundary has friction, when its evolution starts.

### The walker

The scene `walker` (`/SelectScene walker`, or key `d`) is a creature with six legs in a box with friction, 1.2 wide and deep.
The settings file `scenes/walker.json` contains everything that belongs to it: gravity, a physical medium with little resistance, the box,
and the camera, which follows the creature. Its body and gait are in `creatures/walkers/walker.json`. The next scene or creature
gets the previous settings back. `simulations/walker.json` contains the same as a complete simulation.

It walks with a simple gait from the beginning, about 4 times the length of its trunk in 8 seconds. Like an insect, it
stands on three legs while the other three move forward. The gait comes from only eight neurons: one clock for
each group of legs on each side, and one neuron that lifts them. If the clocks of one side are inhibited, the walker turns
to this side. The feet have touch sensors, and so have the
two antennae at its front, which feel walls but not the floor. They have no effect on the gait until evolution finds a
use for them. Key `v` starts an evolution with variations of this gait. `WalkerBuilder` in the source code created it.

### Walking around in the box

The box is small, so that the walker often gets to a wall. This limits the distance it can walk. To evolve a fast walker,
use a larger box (`Area` and `Depth` of `box` in `scenes/walker.json`) or the endless ground.

With the fitness "(new area + forward) * ground contact^4" (key `m`), the walker has to turn when it gets to a wall. In the app, each network
is then tried out in three directions for 24 seconds each, and the average counts. The directions change with each
generation, so that it can't learn by heart when to turn. This takes about 6 times longer than the other fitness
functions. In your own programs:

```cpp
EvolutionSettings& settings = EvolutionManager::get().settings();
settings.mDirectionCount = 3;
settings.mDirectionAxis = Vectorf<3>::UnitY(); // creatures on a ground turn around the vertical axis
settings.mRandomDirection = true;
settings.mDurationSteps = 660;
```

## Two kinds of evolution

**Existing network** (used by the app): neurons and connections stay the same, and only their values evolve.

```cpp
NetworkBuilder::build(Creature("creature0_segment0")); // only if the creature has no network yet
EvolutionManager::get().start("creature0_segment0");
```

Directed springs get direction motors and sensors, and angled springs get angle motors and sensors, which can also
twist the springs of a creature that is not flat. New networks start without twist, and evolution adds it where it
helps. To start with twist, set `NetworkBuilderSettings::mTwistRange`. Creatures that have a network already keep the motors they have.

**New network**: evolution also decides which neurons are connected, and which springs get sensors and motors.

```cpp
EvolutionManager& evolution = EvolutionManager::get();
Genotype genotype = Genotype::newNetwork(Creature("creature0_segment0"), evolution.random());
evolution.start("creature0_segment0", genotype, Population::Start::Random);
```

The range and the mutation of each value can be changed before the start:

```cpp
genotype.connections().configure("scale", -1.0f, 1.0f, 0.1f, 0.2f); // minimum, maximum, probability, largest change
```

Population size, duration of the evaluation and similar values are in `EvolutionManager::get().settings()`. Time is
counted in steps of the simulation, and 33 steps are one second.
