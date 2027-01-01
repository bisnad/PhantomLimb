# Skeleton formats

Tracking systems send different joints. A format describes which ones, in which order, and how they are connected.
The app starts with `Kinect_config.json`. Its 15 joints are the ones of the original software. If the file is missing, a
built-in copy is used. Files without a format also have this one.

## Select a format

- OSC: `/SetSkeletonFormat 0 Mediapipe` (tracker, format).
- or drop the file on the window, for tracker 0

Formats are searched in `bin/data/skeletons` and `configs/skeleton`, with or without the ending `_config.json`. A path
to a file works too. Each tracker has its own format, so several systems can be used at the same time.

The tracking messages don't change: `/tracker0/skeleton0`, i visible, and x, y, z of each joint in the order of
`jointNames`. That is 15 * 3 = 45 numbers for Kinect, 99 for Mediapipe, and 69 for XSensLive.

## Add a format

```json
{
	"jointNames": [ "hip", "knee", "foot" ],
	"jointChildren": [ [1], [2], [] ],
	"jointParents": [ -1, 0, 1 ]
}
```

One of the two lists of connections is enough. If they contradict each other, the children are used. There must be
exactly one joint without a parent, and all others must be connected to it.

These lists are optional. See `Kinect_config.json` for an example.

| List | Values |
|---|---|
| boneNames | for each joint, the name of the bone to its parent, which is part of the sensor name. Otherwise the name of the joint |
| sensorRanges | for each joint, min x, min y, max x, max y of the sensor. Otherwise all directions |
| limbs | the joints at the end of each arm and leg bone, for SkeletonSpreadFitness. Otherwise all joints |
| additionalLines | pairs of joints that are also connected when the skeleton is drawn |
| startPositions | for each joint, x, y, z until the first data arrives |

## What the joints are used for

- Attachments: `/AddSkeletonAttachment string creature0 0 0 left_wrist`
- Neurons: each joint has one, such as `Skeleton0_left_wristNeuron`. Except for the root, a sensor such as
  `Skeleton0_left_wristDirSensor` changes its activity depending on the direction from the parent to the joint. Most
  ranges in the Kinect format were measured with real people. Sensors without a range cover all directions, so the same
  movement causes smaller changes.
- In the original software, three Kinect bones were wrong: TorsoNeck ended at the head, and the two HipKnee bones
  started at the hands. This is corrected, so the neurons of neck, head, knees and feet behave differently than
  before. NeckHead, HipKnee and KneeFoot have no measured range any more, because it depended on the wrong bones.

If the format changes, the skeletons get new neurons. Connections from joints that don't exist in the new format are
lost, and attachments to them have no effect until the joints are there again. Creatures with a network for the
Kinect format, such as `humanoid.json`, therefore only respond to skeletons with the same joint names.

Simulations and recordings contain the format of their skeletons, and don't need its file.
