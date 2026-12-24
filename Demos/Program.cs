using BepuUtilities;
using DemoContentLoader;
using DemoUtilities;
using OpenTK;

namespace Demos;

class Program
{
    static void Main(string[] args)
    {
        var window = new Window("pretty cool multicolored window",
            new Int2((int)(DisplayDevice.Default.Width * 0.75f), (int)(DisplayDevice.Default.Height * 0.75f)), WindowMode.Windowed);
        var loop = new GameLoop(window);
        ContentArchive content;
        using (var stream = typeof(Program).Assembly.GetManifestResourceStream("Demos.Demos.contentarchive"))
        {
            content = ContentArchive.Load(stream);
        }
        //HeadlessTest.Test<ShapePileTestDemo>(content, 4, 32, 512);
        var demo = new DemoHarness(loop, content);
        //The name of a demo can be given to start with it.
        for (int i = 0; args.Length > 0 && i < demo.demoSet.Count; ++i)
        {
            if (demo.demoSet.GetName(i) == args[0])
                demo.TryChangeToDemo(i);
        }
        loop.Run(demo);
        loop.Dispose();
        window.Dispose();
    }
}