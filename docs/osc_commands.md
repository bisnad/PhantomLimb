# Commands of PhantomLimb

The app receives commands as OSC messages at port **7400**, and tracked skeletons at port **7600**. It sends to
port **57120** on the same computer, which is the port of SuperCollider.

Example: `/SetBodySegmentSpringLength _reg_creature0 -1 0.02`

The Max patch `max/PhantomLimb_control.maxpat` has buttons and fields for all these commands, see [max_patch.md](max_patch.md).

## Values

- `s`: text, `i`: integer, `f`: number, `f3`: three numbers, `f2*`: one or more pairs of numbers, `f*`: one or more numbers
- `t` selects objects: a name, an index, or a negative index for all of them. A name that starts with `_reg_` is
  a regular expression. `_reg_creature0` selects everything that has "creature0" in its name.
- A spring or mass point is selected by its index. The first one is 0. Commands for their values (`/SetBodySegment...`)
  also accept a negative index for all of them. In others, -1 is the tip where this is mentioned.
- Values in `[...]` can be left out.
- `1` and `1.0` mean the same.
- `[`, `]` and `,` can separate values. This is only necessary between two `f*`.
- Most commands also accept a **duration** in milliseconds at the end, as in the original software. Gradual changes
  are not supported yet, so it must be 0. Other values cause an error.

Errors are shown in the window of the app, and in its console.

## Simulation

<!-- table: Simulation 1 -->
| Command | Parameters | What it does |
|---|---|---|
| /SetSpringSimStepSize | **f** step size | Duration of a simulation step. Larger: faster movements, but the simulation can become unstable |
| /SetSpringSimStepCount | **i** steps (0 to 1000) | Number of simulation steps in each frame. Larger: faster movements, but more computing time. 0: everything stands still |
| /SetGravity | **f3** gravity | Direction and strength of the gravity. In the scenes on the stage, positive y is down. With the ground plane, whose normal points along positive y, gravity needs a negative y, such as -0.001 |
| /SetMedium | **s** medium (`Original` or `Physical`) | How the water slows down and propels creatures: as in the original software, or physically more correct, see [evolution.md](evolution.md#medium) |
| /SetDamping | **f** damping | How much all movements are slowed down (only for the original medium) |
| /SetViscosityScale | **f** viscosity | Viscosity of the water (only for the original medium) |
| /SetPropulsionScale | **f** propulsion | How strongly body movements propel a creature (only for the original medium) |
| /SetMediumDrag | **f** drag (not negative) | Resistance of the water along the body (only for the physical medium) |
| /SetMediumDragRatio | **f** ratio (not negative) | How much larger the resistance across the body is (only for the physical medium) |
| /SetGroundActive | **i** active (1: yes, 0: no) | Switches the ground plane on or off, see [evolution.md](evolution.md#ground) |
| /SetGroundHeight | **f** height | Distance of the ground plane from the origin, along its normal |
| /SetGroundNormal | **f3** normal (not zero) | Direction that points upwards, away from the ground. Can make a slope |
| /SetGroundFriction | **f** friction (not negative) | How well creatures can push themselves off the ground. 0: ice, 1: rubber |
| /ClearSimulation |  | Removes all creatures, neurons, motors, sensors and boundaries, but keeps the settings. Selecting a state of the scene opens it again |
| /RemoveCreature | **s** name (regular expression without `_reg_`) | Removes all segments and neurons whose names contain this text |

## Body segments

### Springs and mass points

<!-- table: Body segments 1 -->
| Command | Parameters | What it does |
|---|---|---|
| /SetBodySegmentSpringLength | **t** segment, **i** spring, **f** length | Rest length of a spring |
| /SetBodySegmentSpringLengthStiffness | **t** segment, **i** spring, **f** stiffness | How strongly a spring returns to its rest length |
| /SetBodySegmentSpringDirStiffness | **t** segment, **i** spring, **f** stiffness | How strongly a spring returns to its rest direction. Small: soft, large: stiff |
| /SetBodySegmentSpringDamping | **t** segment, **i** spring, **f** damping | How much oscillations of a spring are reduced |
| /SetBodySegmentSpringTwistStiffness | **t** segment, **i** spring, **f** stiffness | How strongly a spring resists twisting (only for an AngleSpring) |
| /SetBodySegmentSpringType | **t** segment, **i** spring, **s** type (`DirSpring` or `AngleSpring`) | Type of a spring: with a rest direction (DirSpring), or with two rest angles and a twist (AngleSpring) |
| /SetBodySegmentPointMass | **t** segment, **i** mass point, **f** mass | Mass of a mass point. Releases it if it was fixed |
| /SetBodySegmentWidth | **t** segment, **i** mass point, **f** width | Width of a segment at a mass point |
| /SetBodySegmentWidth | **t** segment, **f*** widths | Widths of the mass points, from the root to the tip. If there are fewer values than points, the last one is repeated |
| /SetBodySegmentDir | **t** segment, **i** spring, **f3** direction | Rest direction of a spring, relative to the previous one |
| /SetBodySegmentSpringDir | **t** segment, **i** spring, **f3** direction | The same as /SetBodySegmentDir |
| /AddBodySegmentDir | **t** segment, **i** spring, **f3** change | Adds something to the rest direction of a spring |

### Values for springs that are added later

<!-- table: Body segments 2 -->
| Command | Parameters | What it does |
|---|---|---|
| /ConfigureBodySegmentPointMass | **t** segment, **f** mass | Mass of the mass points that are added later |
| /ConfigureBodySegmentSpringLength | **t** segment, **f** length | Rest length of the springs that are added later |
| /ConfigureBodySegmentSpringLengthStiffness | **t** segment, **f** stiffness | Length stiffness of the springs that are added later |
| /ConfigureBodySegmentSpringDirStiffness | **t** segment, **f** stiffness | Direction stiffness of the springs that are added later |
| /ConfigureBodySegmentSpringDamping | **t** segment, **f** damping | Damping of the springs that are added later |
| /ConfigureBodySegmentWidth | **t** segment, **f** width | Width of what is added later |
| /ConfigureBodySegmentSpringTwistStiffness | **t** segment, **f** stiffness | Twist stiffness of the springs that are added later |
| /ConfigureBodySegmentSpringType | **t** segment, **s** type (`DirSpring` or `AngleSpring`) | Type of the springs that are added later |
| /ConfigureBodySegmentProperties | **t** segment, **f** mass, **f** length, **f** length stiffness, **f** direction stiffness, **f** damping, **f** width | All these values for what is added later, in one message |

### Structure

<!-- table: Body segments 3 -->
| Command | Parameters | What it does |
|---|---|---|
| /AddBodySegment | **f3** position (of the root), **f3** direction (also sets the length of the first spring), **i** fixed (1: the root can't move), **f** width, **f** duration (must be 0) | Creates a body segment with one spring, and gives it a name such as segment0 |
| /AddBodySegment | **s** name (must be new), **f3** position (of the root), **f3** direction (also sets the length of the first spring), **i** fixed (1: the root can't move), **f** width, **f** duration (must be 0) | Creates a body segment with one spring |
| /AddBodySegment | **s** name (must be new), **f3** direction (relative to the previous segment), **f** width, **s** previous segment, **i** mass point (-1: tip), **f** duration (must be 0) | Creates a body segment that grows out of another one |
| /AddBodySegment | **s** name (must be new), **s** previous segment, **i** mass point (-1: tip), **f3** direction, **f** width, **f** width at the root, **f** duration (must be 0) | The same, with a separate width at the root |
| /ExtendBodySegment | **t** segment, **f3** direction, **f** duration (must be 0) | Adds a spring at the tip of a segment. The direction is relative to the last spring, and its length is the length of the new spring |
| /ExtendBodySegment | **t** segment, **f3** direction, **f** width (at the new tip), **f** previous width (at the previous tip, negative: keep), **f** duration (must be 0) | The same, with widths |
| /ExtendBodySegment | **t** segment, **f3** direction, **f** width, **f** previous width (negative: keep), **f** mass, **f** length stiffness, **f** direction stiffness, **f** damping, **f** duration (must be 0) | The same, with all properties of the new spring |
| /ShrinkBodySegment | **t** segment, [**i** springs (default: 1)], **f** duration (must be 0) | Removes springs at the tip. If none are left, the whole segment is removed |
| /RemoveBodySegment | **t** segment | Removes body segments |
| /FractureBodySegment | **s** segment, **i** mass point (not the first or last one), **s** new name | Breaks a segment into two at a mass point |
| /AppendBodySegments | **t** segment, **t** other segment | Moves the other segment to the tip of the first one, and makes them a single segment |
| /AttachBodySegments | **t** segment, **t** other segment, [**i** mass point (of the first segment, -1 or left out: tip)] | Attaches the root of the other segment to the first one |
| /DetachBodySegments | **t** segment | Detaches a segment from all others |
| /DetachBodySegments | **t** segment, **t** other segment | Detaches two segments from each other |
| /ChangeBodySegment | **t** segment, **f*** masses, **f*** lengths, **f*** directions (three numbers for each spring), **f*** widths, **f*** length stiffnesses, **f*** direction stiffnesses, **f*** dampings | Gives a segment a new shape. There must be one more mass and width than springs |

`/ShrinkBodySegment` also accepts a width before the duration, as in the original software, which has no effect.

New body segments start with a DirSpring. To build a segment of AngleSprings, change the type of all its springs (-1),
which is also used for those that are added later:

    /AddBodySegment arm 0. 0. 0. 0.05 0. 0. 1 3. 0
    /SetBodySegmentSpringType arm -1 AngleSpring
    /SetBodySegmentSpringTwistStiffness arm -1 0.2
    /ExtendBodySegment arm 0.05 0. 0. 0

Springs keep their values, motors and sensors when their type changes. An AngleMotor or AngleSensor has no effect on a
DirSpring.

## Movement

<!-- table: Movement 1 -->
| Command | Parameters | What it does |
|---|---|---|
| /SetBodySegmentPosition | **t** segment, **f3** center | Moves segments. Several segments are moved together |
| /SetBodySegmentDirection | **t** segment, **f3** direction (not zero) | Turns segments around their center |
| /SetPointPosition | **t** segment, **i** mass point, **f3** position | Moves a mass point to a position |
| /ChangePointPosition | **t** segment, **i** mass point, **f3** offset | Moves a mass point by an offset |
| /SetBodySegmentAttraction | **t** segment, **i** mass point, **f3** position, **f** force | Pulls a mass point towards a position, for one simulation step only. A negative force pushes it away |
| /AddPointAttraction | **s** name, **s** segment, **i** mass point, **f3** position, **f** force | Pulls a mass point towards a position, until the attraction is removed. Replaces an attraction with the same name |
| /ChangePointAttraction | **t** attraction, **f3** position, **f** force | Changes position and force of an attraction |
| /RemovePointAttraction | **t** attraction | Removes an attraction |

## Neurons

<!-- table: Neurons 1 -->
| Command | Parameters | What it does |
|---|---|---|
| /CreateNeuron | **f** activity, **f** minimum, **f** maximum, **f** gain, **f** decay, **f** fire threshold, **f** fire decay, **i** refractory period (steps) | Creates a neuron, and gives it a name such as neuron0. The values are explained below |
| /CreateNeuron | **s** name (must be new), **f** activity, **f** minimum, **f** maximum, **f** gain, **f** decay, **f** fire threshold, **f** fire decay, **i** refractory period (steps) | Creates a neuron |
| /RemoveNeuron | **t** neuron | Removes a neuron, and also the motor and sensor with the same name |
| /SetNeuronActivity | **t** neuron, **f** activity | Current activity |
| /AddNeuronActivity | **t** neuron, **f** activity | Adds something to the current activity |
| /SetNeuronMinActivity | **t** neuron, **f** minimum | Lower limit of the activity |
| /SetNeuronMaxActivity | **t** neuron, **f** maximum | Upper limit of the activity |
| /SetNeuronGain | **t** neuron, **f** gain | Activity that is added in each step |
| /SetNeuronDecay | **t** neuron, **f** decay | Activity that is subtracted in each step |
| /SetNeuronFireThreshold | **t** neuron, **f** threshold | Activity at which the neuron fires, and sends its activity to its connections |
| /SetNeuronFireDecay | **t** neuron, **f** decay | Activity that the neuron loses when it fires |
| /SetNeuronRefractoryPeriod | **t** neuron, **i** steps (0 to 1000000) | Steps after firing in which the neuron can't fire again |
| /ConnectNeurons | **t** from neuron, **t** to neuron, **f** scale, **i** delay (steps) | Connects neurons. With patterns, all of the first are connected with all of the second ones |
| /DisconnectNeurons | **t** from neuron, **t** to neuron | Removes the connections between neurons |
| /SetNeuralConnectionScale | **t** from neuron, **t** to neuron, **f** scale | Strength of a connection. Negative: reduces the activity of the second neuron |
| /SetNeuralConnectionDelay | **t** from neuron, **t** to neuron, **i** delay (0 to 1000000) | Number of steps until a signal arrives |

In each step, a neuron gets its gain, and loses its decay. Its activity always stays between minimum and maximum. When it
reaches the fire threshold, the neuron fires: it sends its activity, multiplied by the scale of each connection, to other
neurons, and loses its fire decay. During the refractory period, it can't fire again.

## Motors and sensors

### Motors

<!-- table: Motors and sensors 1 -->
| Command | Parameters | What it does |
|---|---|---|
| /CreateDirMotor | **s** name (must be new), **s** neuron, **s** segment, **i** spring, **f3** minimum direction, **f3** maximum direction | A neuron controls the rest direction of a spring |
| /CreateAngleMotor | **s** name (must be new), **s** neuron, **s** segment, **i** spring, **f3** minimum angles, **f3** maximum angles (angle 1, angle 2 and twist in radians) | A neuron controls the rest angles of a spring (only for an AngleSpring) |
| /CreateLengthMotor | **s** name (must be new), **s** neuron, **s** segment, **i** spring, **f** minimum length, **f** maximum length | A neuron controls the rest length of a spring |
| /RemoveMotor | **t** motor | Removes motors |
| /SetMotorDir | **t** motor, **f3** minimum direction, **f3** maximum direction | Directions for the neural activities 0 and 1 |
| /SetMotorAngle | **t** motor, **f3** minimum angles, **f3** maximum angles (radians) | Angles for the neural activities 0 and 1 |
| /SetMotorLength | **t** motor, **f** minimum length, **f** maximum length | Lengths for the neural activities 0 and 1 |
| /SetMotorEffectScale | **t** motor, **f** scale | How fast the motor is. 0: it does nothing, 1: it reaches its new value in one step |

### Sensors

<!-- table: Motors and sensors 2 -->
| Command | Parameters | What it does |
|---|---|---|
| /CreateDirSensor | **s** name (must be new), **s** neuron, **s** segment, **i** spring, **f3** minimum direction, **f3** maximum direction | A neuron feels how much the direction of a spring differs from its rest direction. Components with equal minimum and maximum are ignored |
| /CreateAngleSensor | **s** name (must be new), **s** neuron, **s** segment, **i** spring, **f3** minimum angles, **f3** maximum angles (angle 1, angle 2 and twist in radians) | A neuron feels how much the angles of a spring differ from its rest angles (only for an AngleSpring) |
| /CreateLengthSensor | **s** name (must be new), **s** neuron, **s** segment, **i** spring, **f** minimum length, **f** maximum length | A neuron feels how much shorter than its rest length a spring is (negative: longer) |
| /CreateTouchSensor | **s** name (must be new), **s** neuron, **s** segment, **i** spring, [**f** minimum touch (default: 0)], [**f** maximum touch (default: 1)] | A neuron feels how long the end of a spring touches the ground or a boundary in each frame, see [evolution.md](evolution.md#touch-sensors) |
| /RemoveSensor | **t** sensor | Removes sensors |
| /SetSensorDir | **t** sensor, **f3** minimum direction, **f3** maximum direction | Differences that correspond to the lowest and highest neural activity |
| /SetSensorAngle | **t** sensor, **f3** minimum angles, **f3** maximum angles (radians) | Differences that correspond to the lowest and highest neural activity |
| /SetSensorLength | **t** sensor, **f** minimum length, **f** maximum length | Differences that correspond to the lowest and highest neural activity |
| /SetSensorTouch | **t** sensor, **f** minimum touch, **f** maximum touch (0: not at all, 1: during the whole frame) | Durations of touch that correspond to the lowest and highest neural activity. If the minimum is larger, the sensor is active while nothing is touched |

## Boundaries

<!-- table: Boundaries 1 -->
| Command | Parameters | What it does |
|---|---|---|
| /AddBoundary | **s** name, **f2*** points (x and y of each point), [**i** outer (1: creatures stay inside, 0: outside)] | Creates a boundary. If one with this name exists, it gets the new points |
| /RemoveBoundary | **t** boundary | Removes boundaries |
| /SetBoundaryContour | **t** boundary, **f2*** points (x and y of each point) | Changes the points of a boundary |
| /SetBoundaryDepth | **t** boundary, **f2** minimum and maximum | Extent of a boundary along z |
| /SetBoundaryOuter | **t** boundary, **i** outer (1: creatures stay inside, 0: outside) | On which side of the boundary creatures stay |
| /SetBoundaryActive | **t** boundary, **i** active (1: yes, 0: no) | Switches a boundary on or off |
| /SetBoundaryCollisionActive | **t** boundary, **i** active (1: yes, 0: no) | Whether creatures collide with the boundary |
| /SetBoundaryRepulsionActive | **t** boundary, **i** active (1: yes, 0: no) | Whether the boundary pushes creatures away from a distance |
| /SetBoundaryWrapActive | **t** boundary, **i** active (1: yes, 0: no) | Whether creatures that leave on one side come back on the other side. Only works without collisions |
| /SetBoundaryRepulsionDistance | **t** boundary, **f** distance | Distance at which the repulsion begins |
| /SetBoundaryRepulsionAmount | **t** boundary, **f** amount | Force of the repulsion at the boundary. It decreases to zero at the repulsion distance |
| /SetBoundaryFriction | **t** boundary, **f** friction | 0: collisions as in the original software. Larger: a solid surface on which creatures can walk, see [evolution.md](evolution.md#boxes-with-friction) |
| /AddBoundaryAssignment | **s** boundary | The boundary affects all segments, also those that are added later |
| /AddBoundaryAssignment | **t** segment, **s** boundary | The boundary affects these segments |
| /RemoveBoundaryAssignment |  | Boundaries don't affect anything any more |
| /RemoveBoundaryAssignment | **s** boundary | The boundary doesn't affect any segments any more |
| /RemoveBoundaryAssignment | **t** segment, **s** boundary | The boundary doesn't affect these segments any more |
| /SetBoundaryRegionColor | **f4** red green blue alpha | Color of the area of all boundaries |
| /SetBoundaryRegionColor | **t** boundary, **f4** red green blue alpha | Color of the area of a boundary |
| /SetBoundaryRegionVisibility | **i** visible (1: yes, 0: no) | Shows or hides the areas of all boundaries |
| /SetBoundaryRegionVisibility | **t** boundary, **i** visible (1: yes, 0: no) | Shows or hides the area of a boundary |

## Skeletons

Port 7600 expects `/tracker0/skeleton0`, i visible, and x, y, z of each joint. Number and order of the joints depend on
the format of the tracker. See [skeleton_formats.md](skeleton_formats.md).

<!-- table: Skeletons 1 -->
| Command | Parameters | What it does |
|---|---|---|
| /SetSkeletonFormat | **i** tracker, **s** format (`Kinect`, `Mediapipe`, `XSensLive`, or another file) | Names and order of the joints that the tracker sends |
| /SetSkeletonTrackerActive | **i** tracker, **i** active (1: yes, 0: no) | Shows or hides the skeletons of a tracker |
| /SetSkeletonTrackerPositionOffset | **i** tracker, **f3** offset | Moves the skeletons, after scaling |
| /SetSkeletonTrackerPositionScale | **i** tracker, **f3** scale | Scales the skeletons. Negative values mirror them |
| /SetSkeletonXYFlipped | **i** tracker, **i** flipped (1: yes, 0: no) | Exchanges x and y |
| /AddSkeletonAttachment | **s** name, **s** segment, **i** mass point, **i** skeleton, **s** joint | A mass point follows a joint of a skeleton |
| /AddSkeletonAttachment | **s** name, **s** segment, **i** spring, **i** skeleton, **s** joint 1, **s** joint 2, **f** offset (distance between joint 2 and the spring), **i** mirrored (1: the spring is turned around) | A spring extends the bone between two joints |
| /SetSkeletonAttachmentOffset | **t** attachment, **f** offset | Changes the distance between joint 2 and the spring |
| /RemoveSkeletonAttachment | **t** attachment | Removes attachments |

## Files

<!-- table: Files 1 -->
| Command | Parameters | What it does |
|---|---|---|
| /SaveSimulation | **s** file | Saves all creatures, neurons, boundaries and settings of the simulation in `configs/saved` |
| /RestoreSimulation | **s** file | Adds the creatures, neurons and boundaries of the file, and replaces the settings. Press `/ClearSimulation` first if something exists already |
| /SaveVisualization | **s** file | Saves the appearance: colors, line widths, glow, light and wings |
| /RestoreVisualization | **s** file | Restores the appearance from a file, without the light |
| /SaveCreature | **s** segment (any segment of the creature), **s** file | Saves a whole creature with its neurons, motors and sensors |
| /RestoreCreature | **s** name (beginning of the names of its segments and neurons), **f3** position, **f3** direction, [**f** scale (size, default: 1)], **s** file | Adds a creature from a file |
| /StoreCreatureSettings | **s** settings (name for the values), **s** file | Reads the values of a creature file, such as stiffnesses and neurons, and keeps them under a name |
| /ApplyCreatureSettings | **s** settings, **s** creature, [**f** mix (0: no change, 1: completely, default: 1)] | Transfers stored values to a creature with the same body |
| /ApplyCreatureSettings | **s** settings 1, **s** settings 2, **s** creature, **f** mix (0: the first settings, 1: the second ones) | Gives a creature a mixture of two stored settings |
| /StoreCreatureData | **s** creature | Has no effect, and is not necessary any more. The original software needed it |

Files are always saved in `configs/saved`, and their names must end with `.json`. Folders in the name are ignored,
because otherwise every computer in the network could overwrite any file. Files to load can be anywhere. If a file
is not found, one with the same name in the folders `saved`, `creatures`, `simulations` or `visualizations` of
`configs` is used. So the paths in the original Max patches still work.

## Scenes

<!-- table: Scenes 1 -->
| Command | Parameters | What it does |
|---|---|---|
| /SelectScene | **s** scene | Opens a scene in its first state. If it is open already, it starts again with the current content of its file |
| /SelectSceneState | **s** state | Changes the current scene to one of its states, within the `FadeTime` of the state |
| /SelectSceneState | **s** scene, **s** state | Opens the scene if it is not open yet, and then changes it to this state |
| /NewScene |  | Removes everything, and restores the settings from the start of the app. Then, a new scene can be built |
| /SaveScene | **s** scene | Saves what is there at the moment as a new scene, which becomes the current one |
| /SaveSceneState | **s** state, [**f** fade time (seconds, default: 0)] | Saves what is there at the moment as a state of the current scene |
| /SaveSceneState | **s** scene, **s** state, [**f** fade time (seconds, default: 0)] | Saves what is there at the moment as a state of a scene that exists already |

Examples: `/SelectScene strings`, `/SelectSceneState floating`, `/SelectSceneState pole_dance swinging`

- The names are those in the files in `configs/scenes` (`Name` at the beginning of the file, and in each state). If no file
  contains the name of a scene, one that is called like this is used. New files are found while the app is running.
- Upper and lower case make no difference, and `_` is the same as a space. In Max, a name with spaces must be in quotation
  marks, or written with `_`: `lifted_up`. Otherwise, it arrives as two names.
- If the scene or the state doesn't exist, or if there is a mistake in the file, the current scene continues.
- Names of saved scenes and states can only contain letters, digits, spaces, `-` and `_`.

See [scenes.md](scenes.md#own-scenes) for more about saved scenes, and [scenes.md](scenes.md) for the scenes and their states.

## What the app sends

The senders `BodySender` and `CollisionSender` send to port 57120.

<!-- table: What the app sends 1 -->
| Command | Parameters | What it does |
|---|---|---|
| /RegisterBodySegment | **s** sender (`BodySender` or `CollisionSender`), **t** segment | Sends `/name` with x, y, z of each mass point of these segments |
| /DeregisterBodySegment | **s** sender (`BodySender` or `CollisionSender`), **t** segment | Stops sending them |
| /RegisterNeuron | **s** sender (`BodySender` or `CollisionSender`), **t** neuron | Sends `/name` with the activity of these neurons |
| /DeregisterNeuron | **s** sender (`BodySender` or `CollisionSender`), **t** neuron | Stops sending them |
| /RegisterCollisions | **s** sender (`CollisionSender` or `BodySender`), **t** segment, **s** boundary | Sends `/Collision` with segment, mass point, boundary and position when these segments touch the boundary |
| /DeregisterCollisions | [**s** sender (`CollisionSender` or `BodySender`)], **t** segment, **s** boundary | Stops sending them |
| /RegisterRepulsions | **s** sender (`CollisionSender` or `BodySender`), **t** segment, **s** boundary | Sends `/Repulsion` with segment, mass point, boundary, position and force |
| /DeregisterRepulsions | [**s** sender (`CollisionSender` or `BodySender`)], **t** segment, **s** boundary | Stops sending them |

These messages are sent in each frame. If a segment is assigned to a boundary, x and y are between 0 and 1 within the rectangle around the first one.

## Appearance

### Whole picture

<!-- table: Appearance 1 -->
| Command | Parameters | What it does |
|---|---|---|
| /HrSurfaceScale | **f** brightness | Surfaces in the sharp picture |
| /HrTransWireScale | **f** brightness | Lines across the body in the sharp picture |
| /HrLongWireScale | **f** brightness | Lines along the body in the sharp picture |
| /HRLineWidthScale | **f** width | Width of the lines in the sharp picture |
| /BlurLrSurfaceScale | **f** brightness | Surfaces in the glow |
| /BlurLrTransWireScale | **f** brightness | Lines across the body in the glow |
| /BlurLrLongWireScale | **f** brightness | Lines along the body in the glow |
| /LRLineWidthScale | **f** width | Width of the lines in the glow |
| /FinalScale | **f** brightness | Brightness of the whole picture, including the background |
| /SegmentLineWidth | **f** width | Width of the lines of body segments |
| /WingLineWidth | **f** width | Width of the lines of wings |
| /SetBGColor | **f4** red green blue alpha | Color of the background. Alpha has no effect |
| /SetLightPos | **f3** position | Position of the light, relative to the camera |
| /SetLightDiffuseScale | **f** diffuse | Strength of the light on surfaces that face it |
| /SetLightAmbientScale | **f** ambient | Strength of the light that is everywhere |
| /SetLightSpecularScale | **f** specular | Strength of the highlights |
| /SetLightSpecularPow | **f** power | Size of the highlights. Larger: smaller highlights |
| /SetSegmentImageIndex | **i** image (0: the first one) | Selects the texture of body segments. Only visible if the texture has an influence on the color or transparency |
| /SetWingImageIndex | **i** image (0: the first one) | Selects the texture of wings. Only visible if the texture has an influence on the color or transparency |
| /ToggleRenderBoundaries |  | Shows or hides the lines of the boundaries |
| /ToggleRenderSkeletons |  | Shows or hides the skeletons |

### Body segments and wings

<!-- table: Appearance 2 -->
| Command | Parameters | What it does |
|---|---|---|
| /SegmentColor | **f4** red green blue alpha, **t** segment | Color of body segments |
| /SegmentTextureOffset | **f2** offset, **t** segment | Where the texture begins. Only visible if the texture has an influence on the color or transparency |
| /SegmentTextureScale | **f2** scale, **t** segment | How quickly the texture changes along and across the segment. Only visible if the texture has an influence on the color or transparency |
| /SegmentTextureColorScale | **f** scale, **t** segment | Influence of the texture on the color. 0: none, 1: full |
| /SegmentTextureAlphaScale | **f** scale, **t** segment | Influence of the texture on the transparency. 0: none, 1: full. Dark parts of the texture become transparent |
| /SegmentWidthScale | **f** scale, **t** segment | Width with which segments are drawn |
| /SegmentTwistStripeScale | **f** scale, **t** segment | Visibility of the stripes that show the twist of AngleSprings. 0: none, 1: full |
| /AddWing | **s*** segments (at least two) | Creates a wing, a surface between these segments |
| /RemoveWing | **s*** segments | Removes the wing between these segments |
| /WingColor | **f4** red green blue alpha, **i or s*** wing (index, -1 for all, the names of its segments, or `_reg_...` for one of them) | Color of wings |
| /WingTextureOffset | **f2** offset, **i or s*** wing (index, -1 for all, the names of its segments, or `_reg_...` for one of them) | Where the texture begins. Only visible if the texture has an influence on the color or transparency |
| /WingTextureScale | **f2** scale, **i or s*** wing (index, -1 for all, the names of its segments, or `_reg_...` for one of them) | How quickly the texture changes. Only visible if the texture has an influence on the color or transparency |
| /WingTextureColorScale | **f** scale, **i or s*** wing (index, -1 for all, the names of its segments, or `_reg_...` for one of them) | Influence of the texture on the color. 0: none, 1: full |
| /WingTextureAlphaScale | **f** scale, **i or s*** wing (index, -1 for all, the names of its segments, or `_reg_...` for one of them) | Influence of the texture on the transparency. 0: none, 1: full. Dark parts of the texture become transparent |

## Not supported yet

- `/SetContourTracker...`
- `/AddSkeletonTraceControl`, `/RemoveSkeletonTraceControl`
- `/ViewScale`, `/ViewTranslation`, `/SetVisPerspective`, `/SetVisTranslation`, `/SetVisOrientation`

`/LrSurfaceScale`, `/LrTransWireScale`, `/LrLongWireScale` and `/BlurHr...` have no effect any more, because the
picture is not drawn in a second resolution.
