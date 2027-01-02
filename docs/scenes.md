# Scenes

Scenes are simulations for the stage. In the original software, each of them was a separate program (folder `scenes`). Key `d`
in the app opens the next one. The next creature (`n`) gets the previous settings and look back.

| Scene | Original | Content |
| --- | --- | --- |
| strings | Scene1_Wall, Scene8_Strings (identical) | 24 vertical strings, fixed at both ends. Persons push them aside |

## The stage

All scenes show an area that is 2 wide and 1.6 high: the front from x = 0 to 1, and the back from 1 to 2. As in an image, y
points downwards. They share these objects:

- four skeletons for tracked persons
- `trackBoundary0` to `trackBoundary9` for the outlines of persons. 0 to 4 are for the front, 5 to 9 for the back
- `boundary0` around the whole stage, `boundary1` around the front, `boundary2` around the back

There is no contour tracker yet. Until then, the app moves an outline through each half. Press `y` to switch this off, and set
the outlines with OSC commands:

```
/SetBoundaryContour trackBoundary0 [ 0.4 0.1 0.6 0.1 0.6 1.2 0.4 1.2 ]
/SetBoundaryActive trackBoundary0 1
```

## Adding a scene

Derive a class from `Scene`, and add it to `Scene::all()`. The files it loads are in `bin/data/scenes`.

## Differences from the original software

- `hairSim.json`, which contained the settings of the strings, is lost. The scene uses `ultrastiffNoSwim.json` instead, as an
  older version did. The strings might have been softer or stiffer.
- The textures `segmentTexture_2_2.jpg` and following are not loaded.
