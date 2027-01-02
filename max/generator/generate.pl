# Creates the Max patch and its presets file from commands.txt, and updates the tables in docs/osc_commands.md.
#
# Usage, in the folder of the project: perl max/generator/generate.pl
# For tests: perl max/generator/generate.pl <folder> <port>   (only creates the patch, which sends to another port)
#
# Changes that were made to the patch in Max are lost. The presets file is only created if it doesn't exist.

use strict;
use warnings;
use File::Basename;
use JSON::PP;

my $folder = dirname(__FILE__);
my $output = $ARGV[0] || "$folder/..";
my $port = $ARGV[1] || 7400;
my $name = "PhantomLimb_control";
my $sendName = "pl_control_out";   # all messages
my $updateName = "pl_control_update"; # sends all commands whose "auto" switch is on

my $rowHeight = 40;
my $gap = 6;
my $pageWidth = 1260;
my $pageTop = 92;

# Menus that the patch fills itself when it is opened, and after one of these commands has saved a file. See file_menu.js.
my %fileMenus = (
    simulations => [qw(/SaveSimulation /SaveScene /SaveSceneState)],
    visualizations => [qw(/SaveVisualization /SaveScene /SaveSceneState)],
    creatures => [qw(/SaveCreature /SaveScene /SaveSceneState)],
    scenes => [qw(/SaveScene)],
    states => [qw(/SaveScene /SaveSceneState)]);

sub configFiles { my $kind = shift; return map { "$kind/" . basename($_) } sort glob("$folder/../../configs/$kind/*.json"); }

# suggestions for text fields
my %lists = (
    simulations => [configFiles("simulations")],
    visualizations => [configFiles("visualizations")],
    scenes => [qw(flock_of_forks flock_of_poles hair hand humanoid jelly letters monster pole_dance rain small_strings strings walker)],
    creatures => [qw(creatures/angled_worm.json creatures/angled_sixlegs.json creatures/angled_sixlegs_3d.json creatures/humanoid.json creatures/stick.json
        creatures/forks/Generation44_Phenotype5.json creatures/hands/hand_base_soft.json creatures/humanoids/humanoid_base_soft.json creatures/jellies/Jelly.json
        creatures/poles/pole.json creatures/stars/Generation48_Phenotype0.json creatures/triangles/Generation14_Phenotype4.json creatures/walkers/walker.json)],
    formats => [qw(Kinect Mediapipe XSensLive)],
    joints => [qw(Torso Head Neck LeftShoulder RightShoulder LeftElbow RightElbow LeftHand RightHand LeftHip RightHip LeftKnee RightKnee LeftFoot RightFoot)]);

# ---------------------------------------------------------------- commands

my (@sections, @pages, %page);
open(my $in, "<", "$folder/commands.txt") or die "commands.txt: $!";
while (<$in>)
{
    s/\s+$//;
    next if /^#/ || /^$/;
    if (/^== (.*)$/)
    {
        my ($tab, $docSection, $table) = split(/ \| /, $1);
        push @sections, { tab => $tab, doc => $docSection, table => $table, commands => [] };
        if (!$page{$tab}) { $page{$tab} = { name => $tab, sections => [] }; push @pages, $page{$tab}; }
        push @{$page{$tab}{sections}}, $sections[-1];
        next;
    }

    my ($address, $auto, $parameterText, $explanation) = /^(\S+) \| (\S) \|(?: (.*?))? \| (.*)$/ or die "can't read: $_";
    my @parameters;
    for my $text (split(/;\s*/, $parameterText // ""))
    {
        if ($text =~ /^\s*0$/) { push @parameters, { type => "0", name => "duration" }; next; }
        $text =~ /^\s*(\??)(\S+) ([^=(~]+?)(?:=([^(~]*?))?(?: ~([-\d.]+),([-\d.]+))?(?: \((.*)\))?$/ or die "$address: can't read the parameter: $text";
        my $p = { optional => $1 ne "", type => $2, name => $3, default => $4, min => $5, max => $6, hint => $7 };
        if ($p->{type} =~ /^m:(.*)/) { $p->{options} = [split(/,/, $1)]; $p->{type} = "m"; }
        if ($p->{type} =~ /^p:(.*)/) { $p->{list} = $lists{$1} or die "no list $1"; $p->{listName} = $1; $p->{type} = "s"; }
        if ($p->{type} =~ /^(l|L)$/ && $p->{name} =~ s/^(\S+\*) //) { $p->{kind} = $1; }
        push @parameters, $p;
    }
    push @{$sections[-1]{commands}}, { address => $address, auto => $auto, parameters => \@parameters, explanation => $explanation };
}
close $in;

# ---------------------------------------------------------------- patch

my %defaults; # of the first preset

sub number { my $value = shift; return $value + 0.0; }

# A patcher to which boxes and lines are added.
sub newPatcher
{
    my ($width, $height) = @_;
    return {
        fileversion => 1,
        appversion => { major => 8, minor => 6, revision => 0, architecture => "x64", modernui => 1 },
        classnamespace => "box",
        rect => [60, 90, $width, $height],
        openinpresentation => 1,
        default_fontsize => 11, default_fontface => 0, default_fontname => "Arial",
        gridonopen => 1, gridsize => [15, 15], toolbarvisible => 1,
        bglocked => 0, boxes => [], lines => [] };
}

# pRect is its place in the presentation. Objects without one are only visible in the patching mode.
sub addBox
{
    my ($patcher, $class, $inlets, $outlets, $patchingRect, $rect, %attributes) = @_;
    my $id = "obj-" . (@{$patcher->{boxes}} + 1);
    my $box = { id => $id, maxclass => $class, numinlets => $inlets, numoutlets => $outlets, patching_rect => $patchingRect, %attributes };
    $box->{outlettype} = [("") x $outlets] if $outlets && !$box->{outlettype};
    if ($rect) { $box->{presentation} = 1; $box->{presentation_rect} = $rect; }
    push @{$patcher->{boxes}}, { box => $box };
    return $id;
}

sub addObject
{
    my ($patcher, $text, $inlets, $outlets, $x, $y) = @_;
    return addBox($patcher, "newobj", $inlets, $outlets, [$x, $y, 20 + 6.5 * length($text), 21], undef, text => $text);
}

sub addMessage
{
    my ($patcher, $text, $x, $y) = @_;
    return addBox($patcher, "message", 2, 1, [$x, $y, 20 + 6.5 * length($text), 21], undef, text => $text);
}

sub connectBoxes
{
    my ($patcher, $source, $outlet, $target, $inlet) = @_;
    push @{$patcher->{lines}}, { patchline => { source => [$source, $outlet], destination => [$target, $inlet] } };
}

sub addLabel
{
    my ($patcher, $text, $rect, $patchingRect, %attributes) = @_;
    return addBox($patcher, "comment", 1, 0, $patchingRect, $rect, text => $text, fontsize => 9, textcolor => [0.35, 0.35, 0.35, 1.0], %attributes);
}

sub plain { my $text = shift; $text =~ s/\[([^\]]*)\]\([^)]*\)/docs\/$1/g; $text =~ s/`//g; return $text; }

sub dimension { return $_[0]{type} =~ /^f([234])$/ ? $1 : 1; }

# the widgets of a parameter and their widths
sub widgetWidths
{
    my ($p) = @_;
    my $type = $p->{type};
    return () if $type eq "0";
    return (44) x dimension($p) if $type =~ /^f[234]$/;
    return (50, defined $p->{min} ? 66 : ()) if $type eq "f";
    return (38, defined $p->{min} ? 66 : ()) if $type eq "i";
    return (20) if $type eq "b";
    return (100) if $type eq "m";
    return (110) if $type eq "L";
    return (230) if $type eq "l";
    return (86) if $type =~ /^[tw]$/;
    return (($p->{name} eq "file" ? 210 : 90), $p->{list} ? 18 : ()) if $type eq "s";
    die "unknown type $type";
}

sub labelWidth { return 8 + 4.7 * length($_[0]); }

sub parameterWidth
{
    my ($p) = @_;
    my $width = 0;
    $width += $_ + 2 for widgetWidths($p);
    my $label = $width ? labelWidth($p->{name}) : 0;
    return $width > $label ? $width : $label;
}

sub buttonWidth { my $width = 12 + 5.5 * length($_[0]{address}); return $width < 110 ? 110 : $width; }

# Distributes commands over columns. Returns the number of rows, and for each command its row and x coordinate.
sub arrange
{
    my ($commands, $columnCount, $buttonWidth) = @_;
    my $columnWidth = ($pageWidth - 2 * $gap) / $columnCount;
    my ($row, $column, @places) = (0, 0);
    for my $command (@$commands)
    {
        my $width = commandWidth($command, $buttonWidth);
        my $span = 1;
        $span++ while $span < $columnCount && $width > $span * $columnWidth - 8;
        return if $width > $columnCount * $columnWidth;
        if ($column + $span > $columnCount) { $column = 0; $row++; }
        push @places, [$row, $gap + $column * $columnWidth];
        $column += $span;
    }
    return ($row + 1, \@places);
}

# The arrangement with the fewest rows. If there are several, one with aligned parameters, and with few columns.
sub bestArrangement
{
    my ($commands) = @_;
    my $commonWidth = 0;
    for (@$commands) { my $width = buttonWidth($_); $commonWidth = $width if $width > $commonWidth; }
    my ($bestRows, $bestPlaces, $bestWidth);
    for my $buttonWidth ($commonWidth, 0)
    {
        for my $columnCount (1 .. 3)
        {
            my ($rows, $places) = arrange($commands, $columnCount, $buttonWidth);
            next if !$rows || (defined $bestRows && $rows >= $bestRows);
            ($bestRows, $bestPlaces, $bestWidth) = ($rows, $places, $buttonWidth);
        }
    }
    die "a command is too wide" if !defined $bestRows;
    return ($bestRows, $bestPlaces, $bestWidth);
}

sub commandWidth
{
    my ($command, $buttonWidth) = @_; # 0: as wide as its text
    my $width = ($buttonWidth || buttonWidth($command)) + 24;
    for my $p (@{$command->{parameters}}) { my $w = parameterWidth($p); $width += $w + 5 if $w; }
    return $width;
}

# Adds the widgets and the logic of a command. The address is the first item of a "join" object, and triggers it.
sub addCommand
{
    my ($patcher, $pageName, $command, $variable, $x, $y, $buttonWidth, $px, $py) = @_;
    my $hint = plain($command->{explanation});
    my @parameters = @{$command->{parameters}};
    $buttonWidth ||= buttonWidth($command);

    my $button = addBox($patcher, "textbutton", 1, 3, [$px, $py, $buttonWidth, 20], [$x, $y + 14, $buttonWidth, 20],
        outlettype => ["", "", "int"], parameter_enable => 0, text => $command->{address}, hint => $hint, fontsize => 10, rounded => 4);

    my @values; # [box, outlet, needs bang, line for changes]
    my $fx = $x + $buttonWidth + 24;
    my $pfx = $px;
    for my $p (@parameters)
    {
        next if $p->{type} eq "0";
        my @widths = widgetWidths($p);
        my $type = $p->{type};
        my $base = $p->{name};
        $base =~ s/[^A-Za-z0-9]+/_/g;
        my $widgetHint = plain($p->{name} . ($p->{hint} ? ": $p->{hint}" : ""));
        addLabel($patcher, $p->{name}, [$fx - 2, $y, labelWidth($p->{name}) + 6, 15], [$pfx, $py + 25, 90, 15]);

        my @default = defined $p->{default} ? split(/,/, $p->{default}) : ();
        my $wx = $fx;
        my $rect = [$wx, $y + 14, $widths[0], 20];
        my $patchingRect = [$pfx, $py + 42, $widths[0], 20];

        if ($type =~ /^(f[234]?|i)$/)
        {
            my $dimension = dimension($p);
            for my $d (0 .. $dimension - 1)
            {
                my $varname = "${variable}_$base" . ($dimension > 1 ? $d + 1 : "");
                my $class = $type eq "i" ? "number" : "flonum";
                my $box = addBox($patcher, $class, 1, 2, [$pfx, $py + 42, $widths[$d], 20], [$wx, $y + 14, $type =~ /^[fi]$/ ? $widths[0] : $widths[$d], 20],
                    outlettype => ["", "bang"], parameter_enable => 0, varname => $varname, hint => $widgetHint, fontsize => 10, $type eq "i" ? () : (format => 6));
                $defaults{"${pageName}::$varname"} = [$type eq "i" ? int($default[$d]) : number($default[$d])];
                push @values, [$box, 0, 0, $type eq "i" ? "change" : "change 0."];

                if (defined $p->{min})
                {
                    my $slider = addBox($patcher, "slider", 1, 1, [$pfx, $py + 100, 66, 14], [$wx + $widths[0] + 2, $y + 16, 66, 16],
                        orientation => 1, floatoutput => $type eq "i" ? 0 : 1, min => number($p->{min}), size => number($p->{max} - $p->{min} + ($type eq "i" ? 1 : 0)), parameter_enable => 0, hint => $widgetHint);
                    my $set = addObject($patcher, "prepend set", 1, 1, $pfx, $py + 72);
                    connectBoxes($patcher, $box, 0, $set, 0);
                    connectBoxes($patcher, $set, 0, $slider, 0);
                    connectBoxes($patcher, $slider, 0, $box, 0);
                }
                $wx += $widths[$d] + 2;
                $pfx += 90;
            }
        }
        elsif ($type eq "b")
        {
            my $varname = "${variable}_$base";
            my $box = addBox($patcher, "toggle", 1, 1, $patchingRect, $rect, outlettype => ["int"], parameter_enable => 0, varname => $varname, hint => $widgetHint);
            $defaults{"${pageName}::$varname"} = [int($default[0])];
            push @values, [$box, 0, 0, "change"];
            $pfx += 90;
        }
        elsif ($type eq "m")
        {
            my $varname = "${variable}_$base";
            my @items = map { ($_, ",") } @{$p->{options}};
            pop @items;
            my $box = addBox($patcher, "umenu", 1, 3, $patchingRect, $rect, outlettype => ["int", "", ""], parameter_enable => 0, items => \@items, varname => $varname, hint => $widgetHint, fontsize => 10);
            $defaults{"${pageName}::$varname"} = [0];
            push @values, [$box, 1, 1, "change"];
            $pfx += 110;
        }
        else # text
        {
            my $symbol = $type eq "s";
            my $varname = "${variable}_$base";
            my $box = addBox($patcher, "textedit", 1, 4, $patchingRect, $rect, outlettype => ["", "int", "", ""], parameter_enable => 0, varname => $varname, hint => $widgetHint,
                keymode => 1, lines => 1, wordwrap => 0, outputmode => $symbol ? 1 : 0, text => $p->{default}, fontsize => 10, rounded => 0);
            my $route = addObject($patcher, "route text", 2, 2, $pfx, $py + 72);
            connectBoxes($patcher, $box, 0, $route, 0);
            my $last = $route;
            if ($type eq "L")
            {
                my $open = addObject($patcher, "prepend [", 1, 1, $pfx, $py + 97);
                $last = addObject($patcher, "append ]", 1, 1, $pfx, $py + 122);
                connectBoxes($patcher, $route, 0, $open, 0);
                connectBoxes($patcher, $open, 0, $last, 0);
            }
            $defaults{"${pageName}::$varname"} = [$p->{default}];
            push @values, [$last, 0, 0, undef, $box];
            if ($p->{list})
            {
                my @items = map { ($_, ",") } @{$p->{list}};
                pop @items;
                my $menu = addBox($patcher, "umenu", 1, 3, [$pfx, $py + 130, 90, 20], [$wx + $widths[0] + 1, $y + 14, 18, 20], outlettype => ["int", "", ""], parameter_enable => 0, items => \@items, hint => "suggestions", fontsize => 10);
                my $set = addObject($patcher, "prepend set", 1, 1, $pfx, $py + 155);
                connectBoxes($patcher, $menu, 1, $set, 0);
                connectBoxes($patcher, $set, 0, $box, 0);
                fillMenu($patcher, $menu, $p->{listName}, $pfx + 120, $py + 30);
            }
            $pfx += 110;
        }
        $fx += parameterWidth($p) + 5;
    }

    # logic
    my $ly = $py + 185;
    my $send = addObject($patcher, "s $sendName", 1, 0, $px, $ly + 130);
    my $trigger = addObject($patcher, "t $command->{address} b", 1, 2, $px, $ly);
    connectBoxes($patcher, $button, 0, $trigger, 0);
    if (!@values)
    {
        connectBoxes($patcher, $trigger, 0, $send, 0);
        return;
    }

    my $join = addObject($patcher, "join " . (@values + 1) . " \@triggers 0", @values + 1, 1, $px, $ly + 50);
    connectBoxes($patcher, $trigger, 0, $join, 0);
    for my $i (0 .. $#values)
    {
        my ($box, $outlet, $bang, $change, $source) = @{$values[$i]};
        connectBoxes($patcher, $box, $outlet, $join, $i + 1);
        connectBoxes($patcher, $trigger, 1, $source || $box, 0) if $bang || $source;
    }
    my $last = $join;
    if ($parameters[-1]{type} eq "0")
    {
        $last = addObject($patcher, "append 0.", 1, 1, $px, $ly + 85);
        connectBoxes($patcher, $join, 0, $last, 0);
    }
    connectBoxes($patcher, $last, 0, $send, 0);

    # Changes that arrive within 20 ms, such as those of a preset, are sent together.
    return if $command->{auto} eq "-";
    my $autoName = "${variable}_auto";
    my $ax = $px + 330;
    my $auto = addBox($patcher, "toggle", 1, 1, [$ax, $py, 18, 18], [$x + $buttonWidth + 3, $y + 15, 18, 18], outlettype => ["int"], parameter_enable => 0, varname => $autoName,
        hint => "auto: changes are sent at once, also when a preset is recalled", checkedcolor => [0.1, 0.65, 0.3, 1.0]);
    $defaults{"${pageName}::$autoName"} = [$command->{auto} eq "A" ? 1 : 0];
    my $once = addObject($patcher, "onebang 1", 2, 2, $ax, $ly + 25);
    my $delay = addObject($patcher, "delay 20", 2, 1, $ax, $ly + 50);
    my $rearm = addObject($patcher, "t b b", 1, 2, $ax, $ly + 75);
    my $gate = addObject($patcher, "gate", 2, 1, $ax, $ly + 100);
    my $receive = addObject($patcher, "r $updateName", 0, 1, $ax + 100, $ly);
    connectBoxes($patcher, $receive, 0, $once, 0);
    connectBoxes($patcher, $once, 0, $delay, 0);
    connectBoxes($patcher, $delay, 0, $rearm, 0);
    connectBoxes($patcher, $rearm, 1, $once, 1);
    connectBoxes($patcher, $rearm, 0, $gate, 1);
    connectBoxes($patcher, $auto, 0, $gate, 0);
    connectBoxes($patcher, $gate, 0, $trigger, 0);
    my %changes;
    for my $value (@values)
    {
        my ($box, $outlet, $bang, $change) = @$value;
        next if !$change;
        my $object = addObject($patcher, $change, 1, 3, $ax + 100 + 70 * keys(%changes), $ly + 25);
        my $onlyBang = addObject($patcher, "t b", 1, 1, $ax + 100 + 70 * keys(%changes), $ly + 50);
        $changes{$object} = 1;
        connectBoxes($patcher, $box, 0, $object, 0);
        connectBoxes($patcher, $object, 0, $onlyBang, 0);
        connectBoxes($patcher, $onlyBang, 0, $once, 0);
    }
}

# Returns the patcher of a page and its height.
sub createPage
{
    my ($pPage) = @_;
    my $patcher = newPatcher($pageWidth, 700);
    addObject($patcher, "autopattr", 1, 4, 20, 20);

    my ($y, $count, %variables) = ($gap, 0);
    for my $section (@{$pPage->{sections}})
    {
        if (@{$pPage->{sections}} > 1)
        {
            addLabel($patcher, $section->{doc}, [$gap, $y, 300, 20], [20, 60, 200, 20], fontsize => 12, fontface => 1);
            $y += 22;
        }
        if ($section->{doc} eq "Scenes") { $y = addScenePicker($patcher, $y); }

        my ($rows, $places, $buttonWidth) = bestArrangement($section->{commands});
        for my $index (0 .. $#{$section->{commands}})
        {
            my $command = $section->{commands}[$index];
            my ($row, $x) = @{$places->[$index]};

            my $variable = substr($command->{address}, 1);
            $variables{$variable}++;
            $variable .= "_v$variables{$variable}" if $variables{$variable} > 1;
            addCommand($patcher, $pPage->{name}, $command, $variable, $x, $y + $row * $rowHeight, $buttonWidth, 20 + 1100 * ($count % 4), 110 + 360 * int($count / 4));
            ++$count;
        }
        $y += $rows * $rowHeight + 10;
    }
    return ($patcher, $y);
}

# Connects a menu with the script that fills it. Does nothing for menus whose content is fixed.
sub fillMenu
{
    my ($patcher, $menu, $kind, $x, $y) = @_;
    my $commands = $fileMenus{$kind} or return;
    my $receive = addObject($patcher, "r $sendName", 0, 1, $x, $y);
    my $saved = addObject($patcher, "route @$commands", @$commands + 1, @$commands + 1, $x, $y + 25);
    my $bang = addObject($patcher, "t b", 1, 1, $x, $y + 50);
    my $wait = addObject($patcher, "delay 1000", 2, 1, $x, $y + 75); # until the app has written the file
    my $files = addObject($patcher, "js file_menu.js $kind", 1, 1, $x, $y + 100);
    connectBoxes($patcher, $receive, 0, $saved, 0);
    connectBoxes($patcher, $saved, $_, $bang, 0) for 0 .. $#$commands;
    connectBoxes($patcher, $bang, 0, $wait, 0);
    connectBoxes($patcher, $wait, 0, $files, 0);
    connectBoxes($patcher, $files, 0, $menu, 0);
}

# a menu with all states of the scenes of the project
sub addScenePicker
{
    my ($patcher, $y) = @_;
    my @items;
    for my $file (sort glob("$folder/../../configs/scenes/*.json"))
    {
        open(my $scene, "<", $file) or die "$file: $!";
        my $data = JSON::PP->new->relaxed->decode(do { local $/; <$scene> });
        next if ($data->{Type} // "") eq "custom";
        for my $state (@{$data->{States} || []})
        {
            (my $sceneName = $data->{Name}) =~ s/ /_/g;
            (my $stateName = $state->{Name}) =~ s/ /_/g;
            push @items, "$sceneName $stateName", ",";
        }
    }
    pop @items;
    addLabel($patcher, "go to a scene and its state at once", [$gap - 2, $y, 260, 15], [700, 20, 200, 15]);
    my $menu = addBox($patcher, "umenu", 1, 3, [700, 40, 250, 20], [$gap, $y + 14, 250, 20], outlettype => ["int", "", ""], parameter_enable => 0, items => \@items, fontsize => 10, hint => "sends /SelectSceneState");
    my $prepend = addObject($patcher, "prepend /SelectSceneState", 1, 1, 700, 65);
    my $send = addObject($patcher, "s $sendName", 1, 0, 700, 90);
    my $split = addObject($patcher, "fromsymbol", 1, 1, 960, 40); # scene and state are two values
    connectBoxes($patcher, $menu, 1, $split, 0);
    connectBoxes($patcher, $split, 0, $prepend, 0);
    connectBoxes($patcher, $prepend, 0, $send, 0);
    fillMenu($patcher, $menu, "states", 1200, 40);
    return $y + $rowHeight;
}

# ---------------------------------------------------------------- main window

my @created = map { [$_->{name}, createPage($_)] } @pages;
my $pageHeight = 0;
for (@created) { $pageHeight = $_->[2] if $_->[2] > $pageHeight; }
my $main = newPatcher($pageWidth + 12, $pageTop + $pageHeight + 6);
$main->{title} = "PhantomLimb control";

# connection
my $mx = 20;
addLabel($main, "send", [6, 2, 40, 15], [20, 20, 40, 15]);
my $enable = addBox($main, "toggle", 1, 1, [20, 40, 20, 20], [8, 17, 20, 20], outlettype => ["int"], parameter_enable => 0, hint => "nothing is sent while this is off", checkedcolor => [0.1, 0.65, 0.3, 1.0]);
addLabel($main, "computer", [34, 2, 80, 15], [120, 20, 80, 15]);
my $host = addBox($main, "textedit", 1, 4, [120, 40, 90, 20], [36, 17, 90, 20], outlettype => ["", "int", "", ""], parameter_enable => 0, keymode => 1, lines => 1, outputmode => 1, text => "127.0.0.1", fontsize => 10, rounded => 0, hint => "address of the computer on which PhantomLimb runs. Press return after a change");
addLabel($main, "port", [128, 2, 40, 15], [330, 20, 40, 15]);
my $portBox = addBox($main, "number", 1, 2, [330, 40, 50, 20], [130, 17, 50, 20], outlettype => ["", "bang"], parameter_enable => 0, fontsize => 10);
my $hostRoute = addObject($main, "route text", 2, 2, 120, 70);
my $hostPrepend = addObject($main, "prepend host", 1, 1, 120, 95);
my $portMessage = addMessage($main, "port \$1", 330, 95);
my $receive = addObject($main, "r $sendName", 0, 1, 20, 95);
my $gate = addObject($main, "gate", 2, 1, 20, 125);
my $udp = addObject($main, "udpsend 127.0.0.1 $port", 1, 0, 20, 160);
connectBoxes($main, $enable, 0, $gate, 0);
connectBoxes($main, $receive, 0, $gate, 1);
connectBoxes($main, $gate, 0, $udp, 0);
connectBoxes($main, $host, 0, $hostRoute, 0);
connectBoxes($main, $hostRoute, 0, $hostPrepend, 0);
connectBoxes($main, $hostPrepend, 0, $udp, 0);
connectBoxes($main, $portBox, 0, $portMessage, 0);
connectBoxes($main, $portMessage, 0, $udp, 0);

# the last message
addLabel($main, "last message", [188, 2, 120, 15], [20, 190, 120, 15]);
my $setLast = addObject($main, "prepend set", 1, 1, 110, 125);
my $last = addBox($main, "message", 2, 1, [20, 210, 480, 21], [188, 17, 482, 20], text => "", fontsize => 10);
connectBoxes($main, $gate, 0, $setLast, 0);
connectBoxes($main, $setLast, 0, $last, 0);

# any other message
addLabel($main, "other message", [188, 38, 120, 15], [20, 245, 120, 15]);
my $other = addBox($main, "textedit", 1, 4, [20, 265, 430, 20], [188, 53, 430, 20], outlettype => ["", "int", "", ""], parameter_enable => 0, keymode => 1, lines => 1, outputmode => 0, text => "/SetNeuronActivity neuron0 0.5", fontsize => 10, rounded => 0, hint => "Press return to send it");
my $otherButton = addBox($main, "textbutton", 1, 3, [460, 265, 44, 20], [622, 53, 48, 20], outlettype => ["", "", "int"], parameter_enable => 0, text => "send", fontsize => 10, rounded => 4);
my $otherRoute = addObject($main, "route text", 2, 2, 20, 295);
my $otherSend = addObject($main, "s $sendName", 1, 0, 20, 320);
connectBoxes($main, $otherButton, 0, $other, 0);
connectBoxes($main, $other, 0, $otherRoute, 0);
connectBoxes($main, $otherRoute, 0, $otherSend, 0);

# presets
my $sx = 560;
addLabel($main, "presets: click to recall, shift-click to store", [686, 2, 260, 15], [$sx, 20, 260, 15]);
addBox($main, "preset", 1, 5, [$sx, 40, 250, 54], [688, 17, 250, 56], outlettype => ["preset", "int", "preset", "int", ""], pattrstorage => $name, bubblesize => 14);
addLabel($main, "number", [946, 2, 50, 15], [$sx, 110, 60, 15]);
my $index = addBox($main, "number", 1, 2, [$sx, 130, 44, 20], [948, 17, 44, 20], outlettype => ["", "bang"], parameter_enable => 0, minimum => 1, fontsize => 10);
addLabel($main, "name", [994, 2, 50, 15], [$sx + 60, 110, 60, 15]);
my $presetName = addBox($main, "textedit", 1, 4, [$sx + 60, 130, 150, 20], [996, 17, 150, 20], outlettype => ["", "int", "", ""], parameter_enable => 0, keymode => 1, lines => 1, outputmode => 1, text => "defaults", fontsize => 10, rounded => 0);

my $storage = addBox($main, "newobj", 1, 1, [$sx, 300, 260, 21], undef, text => "pattrstorage $name \@savemode 1", varname => $name, autorestore => "$name.json",
    saved_object_attributes => { client_rect => [4, 44, 358, 172], parameter_enable => 0, parameter_mappable => 0, storage_rect => [583, 69, 1034, 197] });
my $setIndex = addObject($main, "int 1", 2, 1, $sx, 180);
connectBoxes($main, $index, 0, $setIndex, 1);

my @buttons = (
    ["recall", 948, 46, "recall \$1", 1, "recalls the preset with this number"],
    ["store", 998, 44, "store \$1", 1, "stores all parameters under this number and name"],
    ["delete", 1046, 48, "delete \$1", 1, "deletes the preset with this number"],
    ["open...", 1098, 48, "read", 0, "opens a file with presets"],
    ["save", 1150, 40, "writeagain", 0, "saves all presets in the file from which they were opened"],
    ["save as...", 1194, 58, "write", 0, "saves all presets in a new file"]);
my $button;
my $bx = $sx;
for (@buttons)
{
    my ($text, $x, $width, $message, $indexed, $hint) = @$_;
    my $box = addBox($main, "textbutton", 1, 3, [$bx, 205, $width, 20], [$x, 53, $width, 20], outlettype => ["", "", "int"], parameter_enable => 0, text => $text, fontsize => 10, rounded => 4, hint => $hint);
    my $messageBox = addMessage($main, $message, $bx, 265);
    connectBoxes($main, $messageBox, 0, $storage, 0);
    if (!$indexed) { connectBoxes($main, $box, 0, $messageBox, 0); }
    else
    {
        my $number = addObject($main, "int 1", 2, 1, $bx, 235);
        connectBoxes($main, $index, 0, $number, 1);
        if ($text eq "store") # then also the name
        {
            my $order = addObject($main, "t b b", 1, 2, $bx, 180);
            connectBoxes($main, $box, 0, $order, 0);
            connectBoxes($main, $order, 1, $number, 0);
            connectBoxes($main, $order, 0, $presetName, 0);
        }
        else { connectBoxes($main, $box, 0, $number, 0); }
        connectBoxes($main, $number, 0, $messageBox, 0);
    }
    $bx += 90;
}
my $nameRoute = addObject($main, "route text", 2, 2, $sx + 560, 130);
my $nameOrder = addObject($main, "t b l", 1, 2, $sx + 560, 155);
my $nameJoin = addObject($main, "join 2 \@triggers 0", 2, 1, $sx + 560, 205);
my $nameIndex = addObject($main, "int 1", 2, 1, $sx + 560, 180);
my $nameMessage = addObject($main, "prepend slotname", 1, 1, $sx + 560, 235);
connectBoxes($main, $index, 0, $nameIndex, 1);
connectBoxes($main, $presetName, 0, $nameRoute, 0);
connectBoxes($main, $nameRoute, 0, $nameOrder, 0);
connectBoxes($main, $nameOrder, 1, $nameJoin, 1);
connectBoxes($main, $nameOrder, 0, $nameIndex, 0);
connectBoxes($main, $nameIndex, 0, $nameJoin, 0);
connectBoxes($main, $nameJoin, 0, $nameMessage, 0);
connectBoxes($main, $nameMessage, 0, $storage, 0);

# after recalling a preset: show its number and name, and send all commands whose "auto" switch is on
my $routeStorage = addObject($main, "route recall slotname", 3, 3, $sx, 335);
my $unpack = addObject($main, "unpack i", 1, 1, $sx, 360);
my $recalled = addObject($main, "t b i i", 1, 3, $sx, 385);
my $getName = addMessage($main, "getslotname \$1", $sx + 120, 410);
my $later = addObject($main, "delay 60", 2, 1, $sx, 410);
my $update = addObject($main, "s $updateName", 1, 0, $sx, 460);
my $dropIndex = addObject($main, "zl slice 1", 2, 2, $sx + 260, 360);
my $setName = addObject($main, "prepend set", 1, 1, $sx + 260, 385);
connectBoxes($main, $storage, 0, $routeStorage, 0);
connectBoxes($main, $routeStorage, 0, $unpack, 0);
connectBoxes($main, $unpack, 0, $recalled, 0);
connectBoxes($main, $recalled, 2, $index, 0);
connectBoxes($main, $recalled, 1, $getName, 0);
connectBoxes($main, $recalled, 0, $later, 0);
connectBoxes($main, $getName, 0, $storage, 0);
connectBoxes($main, $routeStorage, 1, $dropIndex, 0);
connectBoxes($main, $dropIndex, 1, $setName, 0);
connectBoxes($main, $setName, 0, $presetName, 0);

# The patch starts with the first preset. Sending is switched on by the end of this first recall, not after a fixed time, because
# loading can take longer than expected, and the values of the preset would then replace those of the running scene.
my $load = addObject($main, "loadbang", 0, 1, 20, 370);
my $loadOrder = addObject($main, "t b b", 1, 2, 20, 395);
my $loadDelay = addObject($main, "delay 300", 2, 1, 20, 420);
my $loadRecall = addMessage($main, "recall 1", 20, 445);
my $recallOrder = addObject($main, "t b b", 1, 2, $sx, 435);
my $firstRecall = addObject($main, "onebang 1", 2, 2, 130, 370);
my $enableDelay = addObject($main, "delay 200", 2, 1, 130, 395);
my $enableLater = addObject($main, "deferlow", 1, 1, 130, 420);
my $enableMessage = addMessage($main, "1", 130, 445);
my $portStart = addMessage($main, "set $port", 250, 420);
connectBoxes($main, $load, 0, $loadOrder, 0);
connectBoxes($main, $loadOrder, 0, $loadDelay, 0);
connectBoxes($main, $loadOrder, 1, $portStart, 0);
connectBoxes($main, $loadDelay, 0, $loadRecall, 0);
connectBoxes($main, $loadRecall, 0, $storage, 0);
connectBoxes($main, $later, 0, $recallOrder, 0);
connectBoxes($main, $recallOrder, 1, $update, 0);
connectBoxes($main, $recallOrder, 0, $firstRecall, 0);
connectBoxes($main, $firstRecall, 0, $enableDelay, 0);
connectBoxes($main, $enableDelay, 0, $enableLater, 0);
connectBoxes($main, $enableLater, 0, $enableMessage, 0);
connectBoxes($main, $enableMessage, 0, $enable, 0);
connectBoxes($main, $portStart, 0, $portBox, 0);

# pages
my @tabs = map { ($_->{name}, ",") } @pages;
pop @tabs;
my $tab = addBox($main, "tab", 1, 3, [20, 500, 900, 22], [6, 78 - 1, $pageWidth, 22 - 8 + 4], outlettype => ["int", "", ""], parameter_enable => 0, fontsize => 11, tabs => [map { $_->{name} } @pages], varname => "page_tabs");
my $select = addObject($main, "sel " . join(" ", 0 .. $#pages), scalar(@pages) + 1, scalar(@pages) + 1, 20, 530);
my $thisPatcher = addObject($main, "thispatcher", 1, 2, 20, 600);
connectBoxes($main, $tab, 0, $select, 0);
for my $i (0 .. $#created)
{
    my ($pageName, $patcher, $height) = @{$created[$i]};
    addBox($main, "bpatcher", 0, 0, [20 + 1300 * ($i % 3), 700 + 750 * int($i / 3), $pageWidth, $pageHeight], [6, $pageTop + 6, $pageWidth, $pageHeight],
        embed => 1, patcher => $patcher, varname => $pageName, enablehscroll => 0, enablevscroll => 0, border => 0, bgmode => 0, clickthrough => 0, lockeddragscroll => 0, offset => [0, 0], viewvisibility => 1, $i > 0 ? (hidden => 1) : ());
    my $message = addMessage($main, join(", ", (map { "script hide $_->[0]" } grep { $_->[0] ne $pageName } @created), "script show $pageName"), 20 + 130 * $i, 565);
    connectBoxes($main, $select, $i, $message, 0);
    connectBoxes($main, $message, 0, $thisPatcher, 0);
}

my $json = JSON::PP->new->pretty->canonical->indent_length(1);
sub writeFile { my ($file, $text) = @_; open(my $out, ">:raw", $file) or die "$file: $!"; print $out $text; close $out; }
writeFile("$output/$name.maxpat", $json->encode({ patcher => $main }));
if (@ARGV || !-e "$output/$name.json")
{
    writeFile("$output/$name.json", $json->encode({ pattrstorage => { name => $name, slots => { 1 => { id => 1, name => "defaults", data => \%defaults } } } }));
}

# ---------------------------------------------------------------- documentation

exit if @ARGV;
my $docFile = "$folder/../../docs/osc_commands.md";
open(my $docIn, "<:raw", $docFile) or die "$docFile: $!";
my $doc = do { local $/; <$docIn> };
close $docIn;
my $lineEnd = $doc =~ /\r\n/ ? "\r\n" : "\n";
$doc =~ s/\r\n/\n/g;

for my $section (@sections)
{
    my $table = "| Command | Parameters | What it does |\n|---|---|---|\n";
    for my $command (@{$section->{commands}})
    {
        my @texts;
        for my $p (@{$command->{parameters}})
        {
            my $type = $p->{type} eq "0" ? "f" : $p->{type} eq "m" ? "s" : $p->{type} eq "b" ? "i" : $p->{type} eq "L" ? "f*" : $p->{type} eq "l" ? $p->{kind} : $p->{type};
            my $options = $p->{options} ? join(" or ", map { "`$_`" } @{$p->{options}}) : $p->{type} eq "0" ? "must be 0" : $p->{type} eq "b" && !$p->{hint} ? "1: yes, 0: no" : "";
            my $hint = join(", ", grep { $_ } $options, $p->{hint});
            if ($p->{type} eq "w") { $type = "i or s*"; $hint = "index, -1 for all, the names of its segments, or `_reg_...` for one of them"; }
            my $text = "**$type** $p->{name}" . ($hint ? " ($hint)" : "");
            push @texts, $p->{optional} ? "[$text]" : $text;
        }
        $table .= "| $command->{address} | " . join(", ", @texts) . " | $command->{explanation} |\n";
    }
    my $marker = "<!-- table: $section->{doc} $section->{table} -->\n";
    $doc =~ s/\Q$marker\E(\|.*\n)*/$marker$table/ or die "the documentation has no table $section->{doc} $section->{table}\n";
}
$doc =~ s/\n/$lineEnd/g;
writeFile($docFile, $doc);
