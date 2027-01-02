# Max patch

`max/PhantomLimb_control.maxpat` sends all [OSC commands](osc_commands.md) to the app. It needs Max 8 or newer. The presets are in
`max/PhantomLimb_control.json`, which must stay in the same folder.

## Use

- The commands are on 14 pages. A command is sent by its button, which also shows its name. The fields next to it are its
  values. The mouse over a button or field shows an explanation.
- **Green switch** next to a button (auto): the command is sent at once when one of its numbers, switches or menus changes. A
  changed text is only sent with the button. At the beginning, these switches are on for the values that affect the whole
  simulation or picture (pages Simulation, Look and Styles), and off for commands that affect particular objects.
- **segment, neuron, motor...** can be a name, `-1` for all, or a pattern such as `_reg_creature0`. Names with spaces must be in
  quotation marks in these fields. `_` can be used instead for scenes and states.
- **send** at the top left switches the whole output on or off. `computer` and `port` are the destination, confirmed with return.
- **other message** sends anything else, for example a command that was added later.
- The names in the fields are examples. They fit together: `/AddBodySegment` creates the segment `arm`, `/CreateNeuron` the neuron
  `neuron0`, and `/CreateDirMotor` connects them.

- The menus for scenes, states, creatures, simulations and visualizations show what is in the folder `configs`, including your own
  scenes and the suitable files in `configs/saved`. The folder is searched when the patch opens, and after the commands that save
  something. This needs the file `max/file_menu.js`, and the patch in its place in the project. Otherwise, the menus
  show what existed when the patch was generated.

## Presets

A preset contains all fields and switches of all pages.

- **Store**: enter number and name, and press `store`. Or shift-click on a square, which doesn't change its name.
- **Recall**: click on a square, or enter a number and press `recall`. All fields change, and **all commands whose green switch is
  on are sent**. The others are not sent, so a preset can't create or remove anything.
- **Save**: stored presets are only in the memory of Max until `save` writes them into the file. Max asks when the patch is closed.

When the patch opens, it recalls preset 1 (`defaults`) without sending it. These are the values with which the app starts.
Since a scene also has its own simulation and look, recall a preset after selecting a scene, not before.
A recall then also replaces the colors and widths of the scene. To keep them, switch off the green switches on the page Styles first.

## Styles

- `-1` means all segments or wings. New ones also get the values.
- A command sends all its values. If only the red of a color is changed, the green, blue and alpha of the patch are sent too.
- Offset, scale and image of the texture are only visible if `/SegmentTextureColorScale` or `/SegmentTextureAlphaScale` is larger than 0.
  With dark textures, a large influence on the transparency makes the segments disappear.
- The commands for wings need a wing, which `/AddWing` creates. The scenes have none.

## Changes

The patch is generated from the table `max/generator/commands.txt`, which also contains the explanations in
[osc_commands.md](osc_commands.md). After a new command was added to the table:

    perl max/generator/generate.pl

This replaces the patch, so changes that were made to it in Max are lost. The presets are kept. A test compares the table with the
commands of the app (`tests/test_control_listener.cpp`).
