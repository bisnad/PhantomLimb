# Scenes

Scenes are simulations for the stage. In the original software, each of them was a separate program (folder `scenes`). Key `d`
in the app opens the next one, in the alphabetical order of the files. The next creature (`n`) gets the previous settings and look
back. The app begins with an empty stage, and new scenes can be [built with OSC messages](#own-scenes).

During a performance, scenes and their states are selected with OSC messages at port 7400:

```
/SelectScene strings
/SelectSceneState floating
/SelectSceneState pole_dance swinging
```

See [osc_commands.md](osc_commands.md#scenes) for details.

| Scene | Original | Content |
| --- | --- | --- |
| strings | Scene1_Wall, Scene8_Strings (identical) | 24 vertical strings, fixed at both ends. Persons push them aside |
| hair | Scene13_Hair | 15 hairs in the front half that grow up from the floor like grass. Persons push them aside |
| pole dance | Scene16_PoleDance | 8 poles between the joints of a dancer, which continue as flexible strings |
| hand | Scene3_Hand, Scene21_TwoHand (same setup) | A swimming creature with six fingers that becomes the left hand of a dancer |
| humanoid | Scene19_Humanoid | A human shape that grows from a small point, follows a dancer, and then moves on its own |
| jelly | Scene9_Jelly | A jellyfish with 24 tentacles that breaks into small ones, which gather at a dancer |
| small strings | Scene11_SmallStrings (v3) | 16 tiny strings that begin as a point in the head of a person, come out, are pushed aside, and swim away |
| flock of poles | Scene4_Flock1 | 15 evolved poles that wait beside the stage, and cross it when they are released |
| flock of forks | Scene4_Flock2 | 15 evolved forks that do the same in the other direction |
| rain | Scene5_Rain | 40 triangles that fall slowly through the whole stage, and can bounce off persons |
| letters | Scene10_Letters | Eight stars in small boxes that look like letters |
| monster | Scene24_Monster | A large creature with many arms that becomes thicker and wild |
| walker | none (new) | A creature with six legs that walks in a box with friction, see [evolution.md](evolution.md#the-walker) |

## Own scenes

A scene can be built with [OSC commands](osc_commands.md), and then be saved:

```
/NewScene                                                 only necessary if there is something already
/RestoreCreature star 0.5 0.8 0. 1. 0. 0. 1. creatures/stick.json
/SetGravity 0. 0.00001 0.
/SaveScene falling_star
/SetGravity 0. -0.00001 0.
/SegmentColor 1. 0.3 0. 1. -1
/SaveSceneState rising 4.
/SelectSceneState start
/SelectSceneState rising
```

`/SaveScene` creates a scene with one state called `start`. It contains everything: creatures with their positions and neurons,
boundaries, attractions, attachments to skeletons, settings of the simulation, colors, wings, light, glow, and the camera if the
mouse has moved it. The creatures continue, and the new scene is the current one.

The scene file itself contains no settings, only the names of three files in which they are:

- `SimulationFile` is the file that was restored with `/RestoreSimulation`, as long as the settings, boundaries, attractions and
  attachments are still the same as in this file. Otherwise, it is a file that belongs to the scene:
  `configs/simulations/scenes/<scene>/<state>.json`. Persons who are tracked while the scene is saved also count as a change.
- `VisualizationFile` is the same for `/RestoreVisualization`. Creatures that existed before this command keep their look, which
  counts as a change, so restore the look before the creatures. The light is usually not in these files. If it was changed, the
  scene gets its own file.
- `CreaturesFile` always belongs to the scene, because creatures have moved since they were added.
- `CreatureSources` only tells from which files the creatures came. It has no effect, and is missing if nothing is known.

Restored files are never changed by saving a scene. But if such a file is changed in another way, for example by
`/SaveSimulation` with the same name, this changes all scenes that use it. Files that belong to another scene are always copied.
If a scene no longer needs its own file, the old one stays in its folder, and can be deleted.

`/SaveSceneState` adds a state with the same content, apart from the camera. This also works with the scenes in the table above.
To change one of them without changing its file, open it, change it, and save it with `/SaveScene` and another name.

- Only the current situation is saved with `/SaveScene`, not the other states of the scene that was open before.
- A scene or state with the same name is replaced if it was saved in this way. Scenes that have several states are not replaced,
  because the states would get lost. Save the first state again instead: `/SaveSceneState start`. This can also give it a fade time.
- The fade begins with the current values, and the creatures continue to move. Numbers change gradually. Something is switched
  on at the end, and switched off at the beginning. Fixed mass points move to their saved places, the others stay where they are.
- If a state has other body segments, neurons, motors or sensors, its creatures are created again at the beginning of the fade.
  Parts that exist already keep their positions, and new ones become visible gradually.
- `/SelectSceneState` with the name of the current state undoes later changes, if the state was saved in this way.
- A state with settings in the scenes above only changes some values. From a saved state, the scene first returns to the last
  one of these states (first half of the fade time), and then continues to the new one.
- Whether the lines of the boundaries are visible is not part of a scene.

A scene consists of several files, so that creatures and settings are separate:

| File | Content |
| --- | --- |
| `configs/scenes/<scene>.json` | `Name`, `Type` (`custom`), `View`, and for each state `Name`, `FadeTime`, its three files, and `CreatureSources` |
| `configs/creatures/scenes/<scene>/<state>.json` | all creatures. `/RestoreCreature` can use it, too |
| `configs/simulations/scenes/<scene>/<state>.json` | settings of the simulation, boundaries, attractions, skeletons and attachments |
| `configs/visualizations/scenes/<scene>/<state>.json` | colors, wings, light, glow |

To delete a scene, delete its file and these folders.

## The stage

All scenes except the walker show an area that is 2 wide and 1.6 high: the front from x = 0 to 1, and the back from 1 to 2. As in an image, y
points downwards. They share these objects:

- four skeletons for tracked persons
- `trackBoundary0` to `trackBoundary9` for the outlines of persons. 0 to 4 are for the front, 5 to 9 for the back
- `boundary0` around the whole stage, `boundary1` around the front, `boundary2` around the back

There is no contour tracker yet. Until then, the app moves an outline through each half, or a dancer in scenes that use a
skeleton. Press `y` to switch this off. Skeletons from a tracker at port 7600 replace the dancer. Outlines can be set with OSC
commands:

```
/SetBoundaryContour trackBoundary0 [ 0.4 0.1 0.6 0.1 0.6 1.2 0.4 1.2 ]
/SetBoundaryActive trackBoundary0 1
```

## Strings

The scene has five states from the original control patch (`Scene8_Strings_control`). Keys `1` to `5` fade to them:

| State | Name in the patch | Fade | Strings |
| --- | --- | --- | --- |
| 1 straight | Start | 4 s (not in the patch) | tight and straight. Persons only push them gently, and can walk through them |
| 2 floating | floating strings | 4 s | short bright strings between long thin ends. They collide with persons |
| 3 lifted up | strings liftup | 4 s | the bright part becomes longer |
| 4 amoeba | amoeba | 0.05 s | long and loose. They stay inside of the persons |
| 5 falling | string release and fall down | 0.5 s | springs have no effect, and gravity pulls them down |

The original patch also enlarged the outlines of persons (by 0.022 in state 2 and 0.52 in state 3). This was done by the
contour tracker, and is still missing.

## Hair

The original control patch (`Scene13_Hair_control`) contains nine states for this scene. The hair begins short and fixed to the
floor, becomes longer, and is then released and collected inside of the persons. The scene begins with long hair that is
fixed. These commands lead to the other states:

```
/SetMotorLength _reg_segment1_lengthMotor 0. 0.0437      short hair. 0. 0.108 is the length at the beginning
/SetBodySegmentPointMass _reg_segment0 0 0.1             releases the hair. A mass of 0. fixes it again
/SetBoundaryOuter _reg_trackBoundary 1                   hair stays inside of the persons. 0: outside
/SetGravity 0. -0.00093 0.                               upwards
```

## Pole dance

Each pole begins as a straight line between two joints, and its middle segment continues beyond the second one. In the
original software, 24 commands from the patch `Scene16_PoleDance_control` attached the poles. Now the scene does this. The
length beyond the joint was controlled with a slider for each pole. It begins with 0.03, and the slider went up to 0.1:

```
/SetMotorLength _reg_creature0_segment1_lengthMotor 0. 0.06
/RemoveSkeletonAttachment skelAttachment0                 pole 0 has the attachments 0 to 2, pole 1 has 3 to 5 ...
```

The strings can take over the movements of evolved poles. Keys `1` to `5` do this for all of them: still, swinging, lively,
trembling, lashing. The settings are called `settings0` to `settings4`, so OSC commands can change single poles, as in the
original software:

```
/ApplyCreatureSettings settings1 creature0                pole 0 begins to swing
/ApplyCreatureSettings settings1 settings2 creature0 0.5  halfway between two settings
```

The three files of the original scene are lost. The new ones in `configs/creatures/poles` are from a similar evolution
(`Evol_Pole_Creature_Movement_Soft_v1_21.12.2014`).

## Hand

The creature has an invisible center (segment 0) and six fingers (segments 1 to 6). The scene has four states, which follow the
stages in the original control patch (`Scene3_Hand_control`). Keys `1` to `4` fade to them:

| State | Name in the patch | Fade | Creature |
| --- | --- | --- | --- |
| 1 swimming | creature transformation | 1 s | swims freely in the front half, with the settings of an evolved creature |
| 2 attached | creature slowdown before attachment | 3 s | slows down, then all fingers move to the left hand |
| 3 stiff hand | hand transformation and stiffness | 2 s | straight, stiff fingers that continue the lower arm |
| 4 soft hand | softness and boundary0 | 0.05 s | fingers bend and trail behind. They can also reach the back half |

In the original software, sliders were moved by hand to get to states 2 and 3, so these fade times are new. The time for
state 1 is new too. The fingers were attached with a stiffness that increased over up to 100 s. Here it takes 1.5 s.

`hand_base_soft.json` was still in the old project. The four evolved files of the original scene are lost. The new ones in
`configs/creatures/hands` are from a similar evolution (`Evo_Hand_Creature_Movement_Soft_v1`, 24 and 25.12.2014). State 1 uses
`settings3`, as in the original patch. OSC commands can change to the other ones:

```
/ApplyCreatureSettings settings1 creature0                settings0 is the creature without evolution, which doesn't move
```

The patch also contained commands that attach single fingers to other joints. They are not part of the states.

## Humanoid

The creature consists of a spine, two arms and two legs. In the original control patch (`Scene19_Humanoid_control`), each
step was started by hand, and two presets contained the values for a still and a swimming humanoid. Here, the steps are states
with the keys `1` to `6`:

| State | Fade | Creature |
| --- | --- | --- |
| 1 seed | 1 s | a small point |
| 2 growing | 7 s | first the spine grows from the head downwards, then arms and legs, with the times of the patch |
| 3 dancer | 2 s | 15 points follow the joints of the dancer |
| 4 calm | 2 s | moves on its own in the front half, with the settings of an evolved creature |
| 5 lively | 2 s | the same with more movement |
| 6 wild | 2 s | the same with the most movement. In 2 of 8 tests it came to rest after state 3, but never (24 tests) after state 4 or 5 |

The patch has no times for the states 1 and 3 to 6, so these are new.

`humanoid_base_soft.json` was still in the old project. The evolved files of the original scene are lost. The new ones in
`configs/creatures/humanoids` are from another evolution in the old project (`humanoid_evo_tmp`). They are called `settings1` to
`settings3`, and `settings0` is the creature without evolution.

Differences from the original:

- The creatures in the files stand on their heads, because y points downwards on the stage. The scene turns the first spring of
  the spine around. In the original software, this was done with `/SetBodySegmentDirection`.
- The springs keep their lengths with a stiffness of 1 instead of 0.1 in the states 1 to 3, and very short springs are kept
  straight during growth. Otherwise, joints overtake each other and stay folded.

## Jelly

One neuron sends regular pulses along the spine, so the tentacles beat one after the other. The height of the dancer's left hand
bends the spine. The states follow the stages of the original control patch (`Scene9_Jelly_control`):

| State | Name in the patch | Fade | Creature |
| --- | --- | --- | --- |
| 1 jellyfish | Center Creature | 1 s | begins in the middle of the front half, and swims there |
| 2 broken | Fracture Creature | 0.5 s | the spine breaks into six small jellyfish with four tentacles each, and a short piece |
| 3 foot | Foot Attachment | 1 s | all tentacles continue the left lower leg |
| 4 hand | Hand Attachment | 1 s | the left lower arm |
| 5 head | Head Attachment | 1 s | the neck |

- The patch doesn't say which foot and hand it used, so the left ones are a guess. The fade times are new. The patch names
  5 seconds for the states 3 to 5, which probably means how long they lasted.
- Damping, propulsion and viscosity are from the two presets of the patch. It doesn't say when they were used. Here, the first one
  belongs to state 1, and the second one to all others.
- From the other states, state 1 joins the parts again. The original creature stayed broken.
- The short piece of the spine has no tentacles. It stays behind when the others gather at the dancer, as in the original.

## Small strings

16 strings, 7 cm high, in the middle of the front half. They need both the skeleton and the outline (`trackBoundary0`) of the
same person. The states follow the stages of the original control patch (`Scene11_SmallStrings_control`). Keys `1` to `9` and
`0` fade to them:

| State | Stage in the patch | Fade | Strings |
| --- | --- | --- | --- |
| 1 point | single point inside contour | 1 s (new) | all at the head of the person |
| 2 two points | double point inside contour | 1 s | as points inside of the outline |
| 3 filling | filling head | 1 s | become longer, and stay inside |
| 4 strings | external strings visible | 4 s | also the ends are visible, which are outside |
| 5 no interaction | no interaction | 4 s | straight. Persons can walk through them |
| 6 slight repulsion | slight repulsion | 1 s | persons push them a little |
| 7 strong repulsion | strong repulsion | 1 s | they stay outside of persons |
| 8 curly | strong repulsion and curly strings | 2 s (new) | longer |
| 9 moving strings | strong repulsion and moving strings | 2 s (new) | longer and stiffer, in a medium |
| 10 creatures (key `0`) | moving creatures | 2 s (new) | the ends are free, and they swim away |

- The eight evolved files of the original scene are lost. `settings0` is `pole.json`, and `settings1` to `settings4` are the
  evolved poles of the pole dance. The creatures use `settings2`, the number in the patch.
- Nothing keeps the creatures on the stage, as in the original. The other states bring them back.
- The patch sent messages to another computer for the sound (`/StringsSpread`, `/StringsWeakRepulsion`,
  `/StringsStrongRepulsion`). They are not sent.

## Flocks of poles and forks

15 creatures of the same kind cross the stage. They don't react to persons. Both scenes have two states:

| State | Fade | Creatures |
| --- | --- | --- |
| 1 waiting | none | they swim in an area beside the stage (`boundary3`), where nobody sees them, so the stage is empty |
| 2 released | 3 s (new) | they cross both halves of the stage, and leave it. Most of them need 10 to 15 s on the stage |

The poles wait on the left, and swim to the right. The forks wait at the lower right, and swim to the upper left.

- The evolved creatures of the original scenes (`Generation11_Phenotype28_Handpicked.json` and
  `Generation4_Phenotype3_Handpicked.json`) are lost. Of the 23 poles and 11 forks that are left,
  `poles/Generation64_Phenotype16.json` and `forks/Generation44_Phenotype5.json` were the best replacements. They are fast, but
  slowly turn to the left (3 to 4, and about 2 degrees per second).
- That is why each creature is turned towards the stage when it is released. This is new. The scene measures in the 3 seconds
  before in which direction it swims. In tests, all forks and at least 13 of 15 poles crossed the stage. Some swim above or
  below it for a while.
- The waiting areas are 30 cm farther away from the stage than in the original. Otherwise, parts of the creatures could be visible.
- It takes 1 to 2 seconds to open these scenes, because the creatures swim for 10 seconds before.
- State 1 brings them back to the waiting area. The original had no way back.

## Rain

Gravity pulls 40 triangles slowly downwards through both halves of the stage. Each one needs about 11 s. The states follow the
stages of the original control patch (`Scene5_Rain_control`). They change at once, as in the original. All
values are in `configs/scenes/rain.json`:

| State | Stage in the patch | Triangles |
| --- | --- | --- |
| 1 rain | 1 and 3, no interaction | fall through persons. Those that leave the stage come back at the other side |
| 2 persons | 2, interaction | bounce off persons in the front half (`trackBoundary0` and `trackBoundary1`) |
| 3 end | 4, remove boundary wrap | fall out of the stage and don't come back. It is empty after about 10 s |

- The evolved triangle of the original scene (`Generation5_Phenotype29.json`) is lost. All 16 triangles that are left fall equally
  well.
- Gravity, damping and the other values are from the presets of the patch. They replaced the ones in the source code.
- The triangles begin in the whole stage. In the original, most of them began in the front half.
- From state 3, state 1 brings all triangles back at once.
- Triangles can get stuck in the outline of a person for a moment, and are stretched until they are free (up to 1.4 s in tests).
  This happens if they are at the outline when state 2 begins, and sometimes if they come back where a person is standing.

## Letters

Eight stars are squeezed into boxes of 10 x 20 cm (`boundary3` to `boundary10`) in the back half, where they look like letters
that change all the time. They don't react to persons. The states follow the last version of the control patch
(`Scene10_Letters`, July 2015):

| State | Name in the patch | Fade | Letters |
| --- | --- | --- | --- |
| 1 first letter | only one letter at the beginning | 1 s (new) | one letter at the lower right |
| 2 letter moves up | letter up | 5 s | it moves to its place in the second row |
| 3 all letters | All Letters Appear | 4 s | two rows of four letters |
| 4 small letters | Letters Shrinking | 20 s | shrink inside of their boxes, and become dots that move |
| 5 gone | Letter Line Width Shrinks | 5 s | the lines become thinner and vanish |

- The evolved star of the original scene (`Generation0_Phenotype15_Handpicked.json`) is lost. Of the eight stars that are left,
  `stars/Generation48_Phenotype0.json` moves the most.
- The boxes are flat. In the original, they were 1 m deep. Here, the stars then stretched away from the viewer, and were hard to see.
- The patch could change the sizes during the performance. Use `/SetMotorLength _reg_lengthMotor [ 0. ] [ x ]` with x from 0.4 to
  0.6 for large letters, and 0.01 to 0.1 for small ones.
- An older version also had a stage where all letters moved down into one box of 26 x 59 cm, as a cage for the dancers. The last
  version doesn't have it any more.

## Monster

A large creature with 28 arms in the whole stage. It doesn't react to persons. The first three states follow the last version
of the control patch (`Scene24_Monster_control_new`, October 2017):

| State | Fade | Creature |
| --- | --- | --- |
| 1 monster | 1 s (new) | compact, moves its arms |
| 2 thicker | 10 s | lines are 2.6 times wider ("Thickness Increase") |
| 3 very thick | 10 s | lines are 4.4 times wider. In the patch ("Size Increase"), this followed automatically |
| 4 wild | 5 s (new) | the springs stretch until the creature fills the stage |
| 5 small | 5 s (new) | shorter arms, thin lines (preset 4 of the patch) |

- The evolved creature of the original scene (`Generation5_Phenotype7_Handpicked.json`, with soft springs) is lost. Of the three
  similar ones that are left, `monsters/Generation2_Phenotype5_Handpicked.json` moves the most while it is compact.
- The original used a step size of 0.0555, and had buttons for values from 0.054 to 0.058. With the available creatures, the
  simulation gets unstable above 0.045, and the springs stretch until the walls stop them. Therefore, the step size is 0.04, and
  the state "wild" uses 0.05 on purpose. `/SetSpringSimStepSize 0.0555` makes it much wilder.
- After "wild", it takes about 10 s until the creature is compact again.

## Settings files

The values of each scene are in `configs/scenes`, such as `pole_dance.json`. The app reads a file each time the scene is opened, so it
doesn't have to be built or started again after a change. `/SelectScene` with the name of the current scene loads it again.

| Part | Content |
| --- | --- |
| `Name` | selects the scene, for example with `/SelectScene`. Any text |
| `Type` | which scene this is, from the table at the top. It decides about the behavior that is not in the file |
| `View` | only for scenes that don't show the flat stage: `Position` and `Target` of the camera, `FieldOfView` in degrees, `Up`: the direction at the top (`[ 0, 1, 0 ]` if it is missing), and `Follow`, a body segment whose creature the camera follows |
| `SimulationFile` | settings of the simulation, such as `simulations/softSim2.json` |
| `Simulation` | values that replace those of this file: `SpringStepSize`, `SpringStepCount`, `Gravity`, `Damping`, `ViscosityScale`, `PropulsionScale`, and for the [physical medium](evolution.md#medium) `Medium` (`Original` or `Physical`, the same in all states), `Drag`, `DragRatio` |
| `OutlinesAreObstacles` | `true`: creatures stay outside of the outlines of persons. `false`: inside |
| `Boundaries` | `Name`, `Area`, `Depth`, `Active`, `OuterBoundary` (`true`: creatures stay inside), `CollisionActive`, `RepulsionActive`, `WrapActive`, `RepulsionDistance`, `RepulsionAmount`, `Friction` (larger than 0: a solid surface to walk on). `trackBoundary0` to `trackBoundary9` exist in all scenes, and need no `Area` |
| `Creatures` | `File`, `Count`, `Scale`, `Direction` (`[ 0, 0, 0 ]`: as in the file), and where they start: the center of each creature is at a `Position` (the same for all), on a `Line` from one point to another, or anywhere in an `Area`. Another `RandomSeed` leads to other places in this area |
| `CreatureSettings` | files of other creatures whose behavior can be used in the states, with a name for each |
| `Segments` | values for body segments: `SpringLength`, `SpringLengthStiffness`, `SpringDirStiffness`, `SpringDamping`, `PointMass`, `MotorMinLength`, `MotorMaxLength`, `Alpha` (0: not visible), and the `Boundaries` that affect them |
| `Special` | values that only this scene knows, see below |
| `States` | `Name`, `FadeTime` in seconds, `LineWidth`, and everything in `Simulation`, `Boundaries`, `Segments`, `Special` and `CreatureSettings` that is different in this state. States that were saved with `/SaveSceneState` only have a `Name`, a `FadeTime`, three files and `CreatureSources` |

- A scene can have several files: copy one of them, and change its `Name`, but not its `Type`.
- An `Area` is `[ x1, y1, x2, y2 ]`, with the smaller values first. y points downwards.
- All states begin with the values in the upper part of the file, not with those of the state before.
- Numbers change gradually during a fade. As in the original software, something is switched on at the end of a fade, and switched
  off at its beginning.
- Creatures are called `creature0`, `creature1` and so on, and their segments `creature0_segment0`. In the names of segments and
  boundaries, `*` stands for any text: `*_segment1` is the second segment of all creatures. A list of names is possible, too.
- If several entries fit to a segment, the last one that contains a value counts.
- Values that are left out keep those of the simulation file, the creature, or the defaults of a boundary.
- If there is a mistake, such as an unknown name, the scene isn't opened, and the app shows where it is.
- `settings0` is the creature of the scene itself if it isn't in `CreatureSettings`. In the pole dance and the humanoid, `Segments`
  only affect these settings. The other ones bring their own values.

Values in `Special`:

| Scene | Values |
| --- | --- |
| strings | `PullDown`: how far the lower ends are pulled down in the beginning |
| hair | `Bend`: how much it can be bent, `RandomSeed`: for other hair, `MoveDown`: from the top to the floor |
| pole dance | `StartJoints`, `EndJoints`: one for each pole |
| hand | `Joints`: the lower arm, `Attached`, `FrontOnly`: stays in the front half |
| humanoid | `SpineLengths`, `ArmLengths`, `LegLengths`: of the springs, `SpineJoints`, `ArmJoints`, `LegJoints`: which the mass points follow (empty: none), `SpineGrowTimes`, `LimbGrowTime`: seconds for each spring (relative to the `FadeTime`), `Grown`, `Attached` |
| jelly | `Joints`: the bone that the tentacles continue, `Broken`, `Attached` |
| small strings | `Height`: distance between the ends, `FreeMass`: of the ends when they are released, `Joint`, `Attached`, `PersonActive`: the outline has an effect, `Swims` |
| flocks | `Target`: where they swim, `StartAngle`: added to this direction, because they don't swim straight |

What happens with these values is in the class of the scene. Some classes need certain creatures, for example poles with three
segments.

## Adding a scene

Derive a class from `Scene`, and add it to `Scene::all()`. Its files are in two folders:

- `configs/creatures/<type>`: bodies with their neurons, motors and sensors. Key `n` only opens the files directly in
  `creatures`, not those in the folders for the scenes. `originals` contains creature files of the original software, which are not in git.
- `configs/simulations`: step size, damping, viscosity, gravity and so on. The files for the scenes contain no creatures. Their
  lists of neurons and segments are empty, but belong to the original format.

All other values are in a settings file with the `Type` of the class. `buildScene()` adds the creatures with
`restoreCreatures()`. The simplest example is `MonsterScene`. `SceneManager` opens
scenes, fades between their states, and brings back the previous settings afterwards.

## Differences from the original software

- `hairSim.json`, which contained the settings of the strings and the hair, is lost. Springs, boundaries and gravity use the
  values of the control patches, which replaced the ones of this file. The strings have the step size and the damping of
  `ultrastiffNoSwim.json`, as in an older version.
