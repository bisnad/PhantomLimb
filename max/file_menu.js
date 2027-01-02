// Fills a menu with the config files of PhantomLimb, for max/PhantomLimb_control.maxpat.
//
// Arguments: folder in "configs", and a text that all suitable files contain. The folder "saved" is also searched, where
// files of all kinds are. The menu doesn't change if there are no files, such as on another computer.
// bang: searches again

autowatch = 0;
inlets = 1;
outlets = 1;

var folderName = jsarguments[1];
var marker = jsarguments[2];

function loadbang() { bang(); }

function bang()
{
    var configs = configFolder();
    if (configs === "") return;

    var files = findFiles(configs, folderName).concat(findFiles(configs, "saved"));
    var suitable = [];
    for (var i = 0; i < files.length; ++i)
    {
        if (contains(configs + "/" + files[i], marker)) suitable.push(files[i]);
    }
    if (suitable.length === 0) return;

    outlet(0, "clear");
    for (var s = 0; s < suitable.length; ++s) outlet(0, "append", suitable[s]);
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

// Paths relative to "configs", including subfolders, in alphabetical order.
function findFiles(configs, path)
{
    var files = [];
    var folders = [];
    var folder = new Folder(configs + "/" + path);
    while (!folder.end)
    {
        var name = folder.filename;
        if (folder.filetype === "fold") folders.push(path + "/" + name);
        else if (/\.json$/i.test(name)) files.push(path + "/" + name);
        folder.next();
    }
    folder.close();

    files.sort();
    folders.sort();
    for (var i = 0; i < folders.length; ++i) files = files.concat(findFiles(configs, folders[i]));
    return files;
}

function contains(path, text)
{
    var file = new File(path, "read");
    if (!file.isopen) return false;

    var found = false;
    var rest = "";
    while (!found && file.position < file.eof)
    {
        var part = file.readstring(16000);
        if (!part) break;
        part = rest + part;
        found = part.indexOf(text) >= 0;
        rest = part.slice(-text.length); // the text can be in two parts
    }
    file.close();
    return found;
}
