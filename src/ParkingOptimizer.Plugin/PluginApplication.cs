using Autodesk.AutoCAD.ApplicationServices;
using Autodesk.AutoCAD.Runtime;

[assembly: ExtensionApplication(typeof(ParkingOptimizer.Plugin.PluginApplication))]
[assembly: CommandClass(typeof(ParkingOptimizer.Plugin.ParkingCommands))]

namespace ParkingOptimizer.Plugin;

/// <summary>
/// Plugin entry point. Prints a short load message to the active
/// document's command line.
/// </summary>
public sealed class PluginApplication : IExtensionApplication
{
    public void Initialize()
    {
        Document? document = Application.DocumentManager.MdiActiveDocument;
        document?.Editor.WriteMessage("\nParkingOptimizer loaded. Type PK_OPT to run.");
    }

    public void Terminate()
    {
    }
}
