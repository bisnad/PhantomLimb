# Scenes

Scenes are simulations for the stage. In the original software, each of them was a separate program (folder `scenes`). Key `d`
in the app opens the next one. The next creature (`n`) gets the previous settings and look back.

| Scene | Original | Content |
| --- | --- | --- |
| strings | Scene1_Wall, Scene8_Strings (identical) | 24 vertical strings, fixed at both ends. Persons push them aside |
| hair | Scene13_Hair | 15 hairs in the front half that grow up from the floor like grass. Persons push them aside |
| pole dance | Scene16_PoleDance | 8 poles between the joints of a dancer, which continue as flexible strings |

## The stage

All scenes show an area that is 2 wide and 1.6 high: the front from x = 0 to 1, and the back from 1 to 2. As in an image, y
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

The original poles could also take over the behavior of evolved creatures (`/ApplyCreatureSettings`). This is still missing.

## Adding a scene

Derive a class from `Scene`, and add it to `Scene::all()`. The files it loads are in `bin/data/scenes`.

## Differences from the original software

- `hairSim.json`, which contained the settings of the strings and the hair, is lost. The strings use `ultrastiffNoSwim.json`
  instead, as an older version did. They might have been softer or stiffer. The hair uses the values of its control patch.
- The textures `segmentTexture_2_2.jpg` and following are not loaded.
