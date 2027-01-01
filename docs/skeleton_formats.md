# Skeleton formats

Tracking systems send different joints. A format describes which ones, in which order, and how they are connected.
The **standard** format with 15 joints is the one of the original software, and is used unless you select another one.

## Select a format

- OSC: `/SetSkeletonFormat 0 Mediapipe` (tracker, format). `standard` goes back to the 15 joints.
- or drop the file on the window, for tracker 0

Formats are searched in `bin/data/skeletons` and `configs/skeleton`, with or without the ending `_config.json`. A path
to a file works too. Each tracker has its own format, so several systems can be used at the same time.

The tracking messages don't change: `/tracker0/skeleton0`, i visible, and x, y, z of each joint in the order of
`jointNames`. That is 15 * 3 = 45 numbers for the standard format, 99 for Mediapipe, and 69 for XSensLive.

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

## What the joints are used for

- Attachments: `/AddSkeletonAttachment string creature0 0 0 left_wrist`
- Neurons: each joint has one, such as `Skeleton0_left_wristNeuron`. Except for the root, a sensor such as
  `Skeleton0_left_wristDirSensor` changes its activity depending on the direction from the parent to the joint. The
  sensors of the standard format have ranges that were measured with real people. In other formats, they cover all
  directions, so the same movement causes smaller changes.

If the format changes, the skeletons get new neurons. Connections from joints that don't exist in the new format are
lost, and attachments to them have no effect until the joints are there again. Creatures with a network for the
standard format, such as `humanoid.json`, therefore only respond to skeletons with the same joint names.

Simulations and recordings contain the format of their skeletons, and don't need its file.
