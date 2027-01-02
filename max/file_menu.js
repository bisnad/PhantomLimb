// Fills a menu with the config files of PhantomLimb, for max/PhantomLimb_control.maxpat.
//
// Argument: what the menu contains
//   simulations, visualizations, creatures: files in this folder of "configs", and files of this kind in "configs/saved"
//   scenes: names of the scenes
//   states: the name of a scene and of one of its states
// The menu doesn't change if nothing is found, such as on another computer.
// bang: searches again

autowatch = 0;
inlets = 1;
outlets = 1;

var kind = jsarguments[1];

// The folder "saved" contains files of all kinds. Simulations also contain creatures.
var markers = { simulations: "SimulationSettings", visualizations: "GLPanelSettings", creatures: "BodyNodes" };

function loadbang() { bang(); }

function bang()
{
    var configs = configFolder();
    if (configs === "") return;

    var items = [];
    if (kind === "scenes" || kind === "states") items = sceneItems(configs);
    else items = savedFiles(configs).concat(findFiles(configs, kind));
    if (items.length === 0) return;

    outlet(0, "clear");
    for (var i = 0; i < items.length; ++i) outlet(0, "append", items[i]);
}

// "configs" is next to the folder of the patch
function configFolder()
{
    var top = this.patcher;
    while (top.parentpatcher) top = top.parentpatcher;
    var parts = String(top.filepath).replace(/\\/g, "/").split("/");
    if (parts.length < 3) return "";
    return parts.slice(0, parts.length - 2).join("/") + "/configs";
}

// The files in a folder and the folders in it, both in alphabetical order.
function list(path)
{
    var content = { files: [], folders: [] };
    var folder = new Folder(path);
    while (!folder.end)
    {
        var name = folder.filename;
        if (folder.filetype === "fold") content.folders.push(name);
        else if (/\.json$/i.test(name)) content.files.push(name);
        folder.next();
    }
    folder.close();
    content.files.sort();
    content.folders.sort();
    return content;
}

// Paths relative to "configs", including subfolders. The large collection in "originals" comes last.
function findFiles(configs, path)
{
    var content = list(configs + "/" + path);
    var files = [];
    var last = [];
    for (var i = 0; i < content.files.length; ++i) files.push(path + "/" + content.files[i]);
    for (var f = 0; f < content.folders.length; ++f)
    {
        var found = findFiles(configs, path + "/" + content.folders[f]);
        if (content.folders[f] === "originals") last = found;
        else files = files.concat(found);
    }
    return files.concat(last);
}

function savedFiles(configs)
{
    var files = findFiles(configs, "saved");
    var suitable = [];
    for (var i = 0; i < files.length; ++i)
    {
        var text = read(configs + "/" + files[i]);
        if (text.indexOf(markers[kind]) < 0) continue;
        if (kind === "creatures" && text.indexOf(markers.simulations) >= 0) continue;
        suitable.push(files[i]);
    }
    return suitable;
}

function sceneItems(configs)
{
    var files = list(configs + "/scenes").files;
    var items = [];
    for (var i = 0; i < files.length; ++i)
    {
        if (kind === "scenes")
        {
            items.push(files[i].replace(/\.json$/i, ""));
            continue;
        }
        try
        {
            var scene = JSON.parse(read(configs + "/scenes/" + files[i]));
            for (var s = 0; s < scene.States.length; ++s) items.push(oneWord(scene.Name) + " " + oneWord(scene.States[s].Name));
        }
        catch (error) {} // a file with a mistake, which the app reports when it is opened
    }
    return items;
}

// the app accepts "_" instead of spaces
function oneWord(name) { return String(name).replace(/ /g, "_"); }

function read(path)
{
    var file = new File(path, "read");
    if (!file.isopen) return "";

    var parts = [];
    while (file.position < file.eof)
    {
        var part = file.readstring(16000);
        if (!part) break;
        parts.push(part);
    }
    file.close();
    return parts.join("");
}
