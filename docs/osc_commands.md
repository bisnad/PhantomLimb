# Commands of PhantomLimb

The app receives commands as OSC messages at port **7400**, and tracked skeletons at port **7600**. It sends to
port **57120** on the same computer, which is the port of SuperCollider.

Example: `/SetBodySegmentSpringLength _reg_creature0 -1 0.02`

## Values

- `s`: text, `i`: integer, `f`: number, `f3`: three numbers, `f2*`: one or more pairs of numbers, `f*`: one or more numbers
- `t` selects objects: a name, an index, or a negative index for all of them. A name that starts with `_reg_` is
  a regular expression. `_reg_creature0` selects everything that has "creature0" in its name.
- `1` and `1.0` mean the same.
- `[`, `]` and `,` can separate values. This is only necessary between two `f*`.
- Most commands also accept a **duration** in milliseconds at the end, as in the original software. Gradual changes
  are not supported yet, so it must be 0. Other values cause an error.

Errors are shown in the window of the app, and in its console.

## Simulation

| Command | Values |
|---|---|
| /SetSpringSimStepSize | f |
| /SetSpringSimStepCount | i |
| /SetMedium | s medium: `Original` (default) or `Physical`, see [evolution.md](evolution.md#medium) |
| /SetDamping, /SetViscosityScale, /SetPropulsionScale | f (only for the original medium) |
| /SetMediumDrag | f resistance along the body (only for the physical medium, default: 3) |
| /SetMediumDragRatio | f how much larger the resistance across the body is (only for the physical medium, default: 2) |
| /SetGravity | f3 |
| /SetGroundActive | i (1: on, 0: off), see [evolution.md](evolution.md#ground) |
| /SetGroundHeight, /SetGroundFriction | f |
| /SetGroundNormal | f3 direction that points upwards, to make a slope |
| /ClearSimulation | |
| /RemoveCreature | s (regular expression without `_reg_`) |

## Body segments

| Command | Values |
|---|---|
| /SetBodySegmentSpringLength, ...SpringLengthStiffness, ...SpringDirStiffness, ...SpringDamping | t segment, i spring, f value |
| /SetBodySegmentSpringType | t segment, i spring, s type: `DirSpring` or `AngleSpring` |
| /SetBodySegmentSpringTwistStiffness | t segment, i spring, f value (only for an AngleSpring) |
| /SetBodySegmentPointMass | t segment, i mass point, f mass |
| /SetBodySegmentWidth | t segment, i mass point, f width |
| /SetBodySegmentWidth | t segment, f* width of each mass point |
| /SetBodySegmentDir or /SetBodySegmentSpringDir, /AddBodySegmentDir | t segment, i spring, f3 direction |
| /ConfigureBodySegmentPointMass, ...SpringLength, ...SpringLengthStiffness, ...SpringDirStiffness, ...SpringDamping, ...Width | t segment, f value for springs that are added later |
| /ConfigureBodySegmentSpringType | t segment, s type for springs that are added later |
| /ConfigureBodySegmentSpringTwistStiffness | t segment, f value for springs that are added later |
| /ConfigureBodySegmentProperties | t segment, f mass, f length, f length stiffness, f direction stiffness, f damping, f width |
| /ChangeBodySegment | t segment, f* masses, f* lengths, f* directions, f* widths, f* length stiffnesses, f* direction stiffnesses, f* dampings |
| /AddBodySegment | [s name], f3 position, f3 direction, i fixed, f width, f duration |
| /AddBodySegment | s name, f3 direction, f width, s previous segment, i mass point (-1: tip), f duration |
| /AddBodySegment | s name, s previous segment, i mass point, f3 direction, f width, f width at the root, f duration |
| /ExtendBodySegment | t segment, f3 direction, f duration |
| /ExtendBodySegment | t segment, f3 direction, f width, f previous width (negative: keep), f duration |
| /ExtendBodySegment | t segment, f3 direction, f width, f previous width, f mass, f length stiffness, f direction stiffness, f damping, f duration |
| /ShrinkBodySegment | t segment, [i number of springs], [f width], f duration |
| /RemoveBodySegment | t segment |
| /FractureBodySegment | s segment, i mass point, s name of the new segment |
| /AppendBodySegments | t segment, t segment that is moved to the tip of the first one |
| /AttachBodySegments | t segment, t segment, [i mass point] |
| /DetachBodySegments | t segment, [t segment] |

New body segments start with a DirSpring. To build a segment of AngleSprings, change the type of all its springs (-1),
which is also used for those that are added later:

    /AddBodySegment arm 0. 0. 0. 0.05 0. 0. 1 3. 0
    /SetBodySegmentSpringType arm -1 AngleSpring
    /SetBodySegmentSpringTwistStiffness arm -1 0.2
    /ExtendBodySegment arm 0.05 0. 0. 0

Springs keep their values, motors and sensors when their type changes. An AngleMotor or AngleSensor has no effect on a
DirSpring.

## Movement

| Command | Values |
|---|---|
| /SetBodySegmentPosition | t segment, f3 center |
| /SetBodySegmentDirection | t segment, f3 direction |
| /SetPointPosition, /ChangePointPosition | t segment, i mass point, f3 position or offset |
| /SetBodySegmentAttraction | t segment, i mass point, f3 position, f force (only for one simulation step) |
| /AddPointAttraction | s name, s segment, i mass point, f3 position, f force |
| /ChangePointAttraction | t attraction, f3 position, f force |
| /RemovePointAttraction | t attraction |

## Neurons

| Command | Values |
|---|---|
| /CreateNeuron | [s name], f activity, f min, f max, f gain, f decay, f fire threshold, f fire decay, i refractory period |
| /RemoveNeuron | t neuron (also removes the motor and sensor with the same name) |
| /ConnectNeurons | t neuron, t neuron, f scale, i delay |
| /DisconnectNeurons | t neuron, t neuron |
| /SetNeuronActivity, /AddNeuronActivity, /SetNeuronMinActivity, ...MaxActivity, ...Gain, ...Decay, ...FireThreshold, ...FireDecay | t neuron, f value |
| /SetNeuronRefractoryPeriod | t neuron, i steps |
| /SetNeuralConnectionScale | t neuron, t neuron, f scale |
| /SetNeuralConnectionDelay | t neuron, t neuron, i delay |

## Motors and sensors

| Command | Values |
|---|---|
| /CreateDirMotor, /CreateDirSensor | s name, s neuron, s segment, i spring, f3 min direction, f3 max direction |
| /CreateAngleMotor, /CreateAngleSensor | s name, s neuron, s segment, i spring, f3 min angles, f3 max angles (angle 1, angle 2 and twist in radians, only for angled springs) |
| /CreateLengthMotor, /CreateLengthSensor | s name, s neuron, s segment, i spring, f min length, f max length |
| /CreateTouchSensor | s name, s neuron, s segment, i spring, f min touch, f max touch (optional, default: 0 and 1), see [evolution.md](evolution.md#touch-sensors) |
| /RemoveMotor, /RemoveSensor | t |
| /SetMotorDir, /SetSensorDir | t, f3 min direction, f3 max direction |
| /SetMotorAngle, /SetSensorAngle | t, f3 min angles, f3 max angles |
| /SetMotorLength, /SetSensorLength | t, f min length, f max length |
| /SetSensorTouch | t, f min touch, f max touch |
| /SetMotorEffectScale | t motor, f scale |

## Boundaries

| Command | Values |
|---|---|
| /AddBoundary | s name, f2* points, [i 1: creatures stay inside, 0: outside] |
| /RemoveBoundary | t boundary |
| /SetBoundaryContour | t boundary, f2* points |
| /SetBoundaryDepth | t boundary, f2 min and max |
| /SetBoundaryOuter, ...Active, ...CollisionActive, ...RepulsionActive, ...WrapActive | t boundary, i 0 or 1 |
| /SetBoundaryRepulsionDistance, /SetBoundaryRepulsionAmount | t boundary, f value |
| /SetBoundaryFriction | t boundary, f friction. 0: collisions as in the original software. Larger: a solid surface on which creatures can walk, see [evolution.md](evolution.md#boxes-with-friction) |
| /AddBoundaryAssignment, /RemoveBoundaryAssignment | t segment, s boundary |
| /AddBoundaryAssignment, /RemoveBoundaryAssignment | s boundary (for all segments) |
| /RemoveBoundaryAssignment | |
| /SetBoundaryRegionColor | [t boundary], f4 color |
| /SetBoundaryRegionVisibility | [t boundary], i 0 or 1 |

## Skeletons

Port 7600 expects `/tracker0/skeleton0`, i visible, and x, y, z of each joint. Number and order of the joints depend on
the format of the tracker. See [skeleton_formats.md](skeleton_formats.md).

| Command | Values |
|---|---|
| /SetSkeletonFormat | i tracker, s format: `Kinect`, `Mediapipe`, `XSensLive`, or another file |
| /SetSkeletonTrackerActive | i tracker, i 0 or 1 |
| /SetSkeletonTrackerPositionOffset, /SetSkeletonTrackerPositionScale | i tracker, f3 |
| /SetSkeletonXYFlipped | i tracker, i 0 or 1 |
| /AddSkeletonAttachment | s name, s segment, i mass point, i skeleton, s joint |
| /AddSkeletonAttachment | s name, s segment, i spring, i skeleton, s joint, s joint, f offset, i mirrored |
| /SetSkeletonAttachmentOffset | t attachment, f offset |
| /RemoveSkeletonAttachment | t attachment |

## Files

| Command | Values |
|---|---|
| /SaveSimulation, /SaveVisualization | s file |
| /RestoreSimulation, /RestoreVisualization | s file |
| /SaveCreature | s segment, s file |
| /RestoreCreature | s name, f3 position, f3 direction, [f scale], s file |
| /StoreCreatureSettings | s settings, s creature file. Stores its values under a name |
| /ApplyCreatureSettings | s settings, s creature, [f mix]. An existing creature with the same body gets the stored values. 0: no change, 1: completely |
| /ApplyCreatureSettings | s settings, s settings, s creature, f mix. 0: the first settings, 1: the second ones |
| /StoreCreatureData | s creature. Has no effect, and is not necessary any more |

Files are always saved in `configs/saved`, and their names must end with `.json`. Folders in the name are ignored,
because otherwise every computer in the network could overwrite any file. Files to load can be anywhere. If a file
is not found, one with the same name in the folders `saved`, `creatures`, `simulations` or `visualizations` of
`configs` is used. So the paths in the original Max patches still work.

## Scenes

| Command | Values |
|---|---|
| /SelectScene | s scene. Opens it in its first state. If it is open already, it starts again with the current content of its file |
| /SelectSceneState | s state. Changes the current scene to this state, within the `FadeTime` of the state |
| /SelectSceneState | s scene, s state. Opens the scene if it is not open yet, and then changes it to this state |
| /NewScene | removes everything, and restores the settings from the start of the app. Then, a new scene can be built |
| /SaveScene | s scene. Saves what is there at the moment as a new scene, which becomes the current one |
| /SaveSceneState | [s scene], s state, [f fade time in seconds]. Saves what is there at the moment as a state of a scene that exists already. Without a scene, this is the current one. Without a fade time, it is 0 |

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

| Command | Values | Messages that are sent in each frame |
|---|---|---|
| /RegisterBodySegment | s sender, t segment | `/name`, x, y, z of each mass point |
| /RegisterNeuron | s sender, t neuron | `/name`, activity |
| /RegisterCollisions | s sender, t segment, s boundary | `/Collision`, segment, mass point, boundary, position |
| /RegisterRepulsions | s sender, t segment, s boundary | `/Repulsion`, segment, mass point, boundary, position, force |

`/DeregisterBodySegment` and the others have the same values. For collisions and repulsions, the sender can be left
out. If a segment is assigned to a boundary, x and y are between 0 and 1 within the rectangle around the first one.

## Appearance

| Command | Values |
|---|---|
| /HrSurfaceScale, /HrTransWireScale, /HrLongWireScale, /HRLineWidthScale | f (sharp picture) |
| /BlurLrSurfaceScale, /BlurLrTransWireScale, /BlurLrLongWireScale, /LRLineWidthScale | f (glow) |
| /FinalScale | f |
| /SegmentLineWidth, /WingLineWidth | f |
| /SetBGColor | f4 |
| /SetLightPos | f3 |
| /SetLightDiffuseScale, /SetLightAmbientScale, /SetLightSpecularScale, /SetLightSpecularPow | f |
| /SetSegmentImageIndex, /SetWingImageIndex | i |
| /ToggleRenderBoundaries, /ToggleRenderSkeletons | |
| /SegmentColor, /SegmentTextureOffset, /SegmentTextureScale | f4 or f2, t segment |
| /SegmentTextureColorScale, /SegmentTextureAlphaScale, /SegmentWidthScale | f, t segment |
| /SegmentTwistStripeScale | f, t segment. Visibility of the stripes that show the twist of AngleSprings, 0: none, 1: full |
| /WingColor, /WingTextureOffset, ... | the same, but with the index of a wing, the names of its segments, or `_reg_...` for one of them |
| /AddWing, /RemoveWing | s* segments |

## Not supported yet

- `/SetContourTracker...`
- `/AddSkeletonTraceControl`, `/RemoveSkeletonTraceControl`
- `/ViewScale`, `/ViewTranslation`, `/SetVisPerspective`, `/SetVisTranslation`, `/SetVisOrientation`

`/LrSurfaceScale`, `/LrTransWireScale`, `/LrLongWireScale` and `/BlurHr...` have no effect any more, because the
picture is not drawn in a second resolution.
