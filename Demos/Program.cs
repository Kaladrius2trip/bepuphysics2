using BepuUtilities;
using DemoContentLoader;
using DemoUtilities;
using OpenTK;

namespace Demos;

class Program
{
#if OPENGL
    [System.Runtime.InteropServices.DllImport("libc", EntryPoint = "setenv")]
    static extern int SetNativeVariable(string name, string value, int overwrite);

    /// <summary>
    /// Asks for the NVIDIA GPU on Linux computers that also have an integrated one, which would be used by default. Variables that are already set win.
    /// </summary>
    /// <remarks>OpenGL reads the environment of the process, which .NET's own function for setting variables doesn't change.</remarks>
    static void PreferNvidiaGpu()
    {
        if (!System.OperatingSystem.IsLinux() || !System.IO.File.Exists("/proc/driver/nvidia/version"))
            return;
        //The kernel module can be there without its OpenGL library, for example in a container. Asking for a missing library would leave no OpenGL at all.
        if (!System.Runtime.InteropServices.NativeLibrary.TryLoad("libGLX_nvidia.so.0", out var library))
            return;
        System.Runtime.InteropServices.NativeLibrary.Free(library);
        SetNativeVariable("__NV_PRIME_RENDER_OFFLOAD", "1", 0);
        SetNativeVariable("__GLX_VENDOR_LIBRARY_NAME", "nvidia", 0);
    }
#endif

    static void Main(string[] args)
    {
#if OPENGL
        PreferNvidiaGpu();
#endif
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