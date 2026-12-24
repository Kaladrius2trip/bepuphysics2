using System;
using System.Collections.Generic;
using System.Numerics;
using System.Runtime.InteropServices;
using BepuUtilities;
using DemoContentLoader;
using OpenTK.Graphics.OpenGL4;

namespace DemoRenderer.ShapeDrawing
{
    /// <summary>
    /// Vertex of an undeformed tire, relative to the axle.
    /// </summary>
    [StructLayout(LayoutKind.Sequential)]
    public struct TireVertex
    {
        /// <summary>
        /// Angle around the axle in turns, from the local X axis of the wheel.
        /// </summary>
        public float Turns;
        /// <summary>
        /// Point of the surface that the vertex follows, from 0 at the bead at -Y to 16 at the bead at +Y. See <see cref="TireMesh.Profile"/>.
        /// </summary>
        public float Row;
        public float Radius;
        public float Lateral;
        /// <summary>
        /// Normal along the radius, along the axle and along the tangent.
        /// </summary>
        public Vector3 Normal;
        public uint PackedColor;
    }

    /// <summary>
    /// Shape of an undeformed tire. Triangles are clockwise when seen from the front, like those of all other shapes.
    /// </summary>
    public sealed class TireMesh
    {
        /// <summary>
        /// Number of points of the profile.
        /// </summary>
        public const int Rows = 17;
        public readonly TireVertex[] Vertices;
        /// <summary>
        /// Smooth surface below the lugs from bead to bead: 0 to 5 are the sidewall at -Y, 6 to 10 the tread and 11 to 16 the sidewall at +Y.
        /// X is the radius, Y the position along the axle, Z how far a point of the sidewall follows the tread (0 to 1), and W how far it bulges (0 to 1).
        /// </summary>
        public readonly Vector4[] Profile;

        public TireMesh(TireVertex[] vertices, Vector4[] profile)
        {
            if (profile.Length != Rows)
                throw new ArgumentException($"The profile needs {Rows} points.");
            Vertices = vertices;
            Profile = profile;
        }
    }

    /// <summary>
    /// Contact of a tire that pulls its rubber along.
    /// </summary>
    [StructLayout(LayoutKind.Sequential)]
    public struct TirePatchInstance
    {
        /// <summary>
        /// Center relative to the wheel.
        /// </summary>
        public Vector3 Center;
        /// <summary>
        /// Distance from the center at which the rubber no longer moves.
        /// </summary>
        public float Reach;
        /// <summary>
        /// Normal of the surface toward the tire.
        /// </summary>
        public Vector3 Normal;
        public float Weight;
        /// <summary>
        /// Motion of the rubber along the surface.
        /// </summary>
        public Vector3 Shear;
        /// <summary>
        /// Turn of the rubber about the normal.
        /// </summary>
        public float Twist;
    }

    /// <summary>
    /// A tire to draw. All directions are in world space.
    /// </summary>
    public struct TireInstance
    {
        public Vector3 Position;
        /// <summary>
        /// Axle of the wheel, its local Y axis.
        /// </summary>
        public Vector3 Axle;
        /// <summary>
        /// Direction in which the first sector of cells begins. The cells don't spin with the wheel.
        /// </summary>
        public Vector3 Up;
        /// <summary>
        /// Angle from <see cref="Up"/> to the local X axis of the wheel in turns.
        /// </summary>
        public float Spin;
        /// <summary>
        /// Position between the last two timesteps, from 0 to 1.
        /// </summary>
        public float Weight;
        public float Radius, HalfWidth, RimRadius, Crown;
        public int Sectors, Lanes, Rings;
        /// <summary>
        /// Bulge of the sidewall per unit of compression above it.
        /// </summary>
        public float BulgeGain;
        public float MaximumBulge;
        /// <summary>
        /// Compression of the sidewall at which it no longer bulges.
        /// </summary>
        public float ContactFade;
        /// <summary>
        /// Largest change of a compression per timestep that is continued until the next one.
        /// </summary>
        public float MaximumChange;
        /// <summary>
        /// Distance over which deep dents pull the rubber around them along.
        /// </summary>
        public float TensionRange;
        /// <summary>
        /// Compression at which that distance is half of <see cref="TensionRange"/>. Shallow dents, like those on flat ground, stay narrow.
        /// </summary>
        public float TensionCompression;
        /// <summary>
        /// 1 to color the tire by its deformation, 0 for its own colors.
        /// </summary>
        public float ShowDeformation;
    }

    /// <summary>
    /// Draws soft tires. Compute shaders turn the compression of their cells into the motion of the surface, and the vertex shader applies it to the mesh.
    /// </summary>
    public sealed class TireRenderer : Disposable
    {
        const int Columns = 120, Density = 3, GroupSize = 8, MaximumCells = 4096;

        [StructLayout(LayoutKind.Sequential)]
        struct GpuWheel
        {
            public Vector4 Center, Up, Axle, Size, Wall;
            public int Sectors, Lanes, Rings, CompressionStart;
            public int ProfileStart, PatchStart, PatchCount, Padding;
            public Vector4 Tension;
        }

        sealed class UploadedMesh
        {
            public StructuredBuffer<TireVertex> Vertices;
            public int LastFrame;
        }

        readonly Shader stretch, build, refine, draw;
        readonly ConstantsBuffer<RasterizedVertexConstants> constants;
        readonly StructuredBuffer<GpuWheel> wheelBuffer = new(BufferTarget.ShaderStorageBuffer, 16, "Tire Wheels");
        readonly StructuredBuffer<float> compressionBuffer = new(BufferTarget.ShaderStorageBuffer, 65536, "Tire Compressions");
        readonly StructuredBuffer<float> stretchedBuffer = new(BufferTarget.ShaderStorageBuffer, MaximumCells * 16, "Stretched Tire Compressions");
        readonly StructuredBuffer<Vector4> profileBuffer = new(BufferTarget.ShaderStorageBuffer, 16 * TireMesh.Rows, "Tire Profiles");
        readonly StructuredBuffer<TirePatchInstance> patchBuffer = new(BufferTarget.ShaderStorageBuffer, 256, "Tire Patches");
        readonly List<TireMesh> meshes = new();
        readonly List<GpuWheel> wheels = new();
        readonly List<float> compressions = new();
        readonly List<Vector4> profiles = new();
        readonly List<TirePatchInstance> patches = new();
        readonly Dictionary<TireMesh, UploadedMesh> uploaded = new();
        readonly List<TireMesh> unused = new();
        int coarseField, field, layers, frame;

        public TireRenderer(ContentArchive content)
        {
            string Load(string name) => content.Load<GLSLContent>(@"ShapeDrawing\" + name).Source;
            stretch = new Shader(Load("StretchTires.glcs"));
            build = new Shader(Load("BuildTires.glcs"));
            refine = new Shader(Load("RefineTires.glcs"));
            draw = new Shader(Load("RenderTires.glvs"), Load("RenderTires.glfs"));
            constants = new ConstantsBuffer<RasterizedVertexConstants>(BufferTarget.UniformBuffer, "Tire Renderer Vertex Constants");
        }

        /// <summary>
        /// Adds a tire to the next frame.
        /// </summary>
        /// <param name="previous">Compression of all cells before <paramref name="current"/>. For each sector, there is a value per lane from -Y to +Y, then one per ring of the sidewall at -Y from the axle outward, then the same for +Y.</param>
        /// <param name="current">Compression of all cells that was measured last.</param>
        public void Add(TireMesh mesh, in TireInstance tire, ReadOnlySpan<float> previous, ReadOnlySpan<float> current, ReadOnlySpan<TirePatchInstance> tirePatches)
        {
            var count = tire.Sectors * (tire.Lanes + 2 * tire.Rings);
            if (previous.Length != count || current.Length != count)
                throw new ArgumentException("The compressions must match the numbers of cells.");
            if (count > MaximumCells)
                throw new ArgumentException($"A tire can't have more than {MaximumCells} cells.");
            meshes.Add(mesh);
            wheels.Add(new GpuWheel
            {
                Center = new Vector4(tire.Position, tire.Spin),
                Up = new Vector4(tire.Up, tire.Weight),
                Axle = new Vector4(tire.Axle, tire.ShowDeformation),
                Size = new Vector4(tire.Radius, tire.HalfWidth, tire.RimRadius, tire.Crown),
                Wall = new Vector4(tire.BulgeGain, tire.MaximumBulge, tire.ContactFade, tire.MaximumChange),
                Sectors = tire.Sectors, Lanes = tire.Lanes, Rings = tire.Rings, CompressionStart = compressions.Count,
                ProfileStart = profiles.Count, PatchStart = patches.Count, PatchCount = tirePatches.Length,
                Tension = new Vector4(tire.TensionRange, tire.TensionCompression, 0, 0)
            });
            compressions.AddRange(previous);
            compressions.AddRange(current);
            profiles.AddRange(mesh.Profile);
            patches.AddRange(tirePatches);
        }

        /// <summary>
        /// Forgets all tires that were added.
        /// </summary>
        public void ClearInstances()
        {
            meshes.Clear();
            wheels.Clear();
            compressions.Clear();
            profiles.Clear();
            patches.Clear();
        }

        static void Upload<T>(StructuredBuffer<T> buffer, List<T> values) where T : struct
        {
            if (values.Count > buffer.Capacity)
                buffer.SetCapacityWithoutCopy((int)BitOperations.RoundUpToPowerOf2((uint)values.Count));
            if (values.Count > 0)
                buffer.Update(CollectionsMarshal.AsSpan(values));
        }

        static int CreateField(int width, int height, int layers)
        {
            GL.CreateTextures(TextureTarget.Texture2DArray, 1, out int texture);
            GL.TextureStorage3D(texture, 1, SizedInternalFormat.Rgba32f, width, height, layers);
            GL.TextureParameter(texture, TextureParameterName.TextureMinFilter, (int)TextureMinFilter.Linear);
            GL.TextureParameter(texture, TextureParameterName.TextureMagFilter, (int)TextureMagFilter.Linear);
            //Around the tire, the last column is next to the first one.
            GL.TextureParameter(texture, TextureParameterName.TextureWrapS, (int)TextureWrapMode.Repeat);
            GL.TextureParameter(texture, TextureParameterName.TextureWrapT, (int)TextureWrapMode.ClampToEdge);
            return texture;
        }

        static int GetGroups(int count) => (count + GroupSize - 1) / GroupSize;

        public void Render(Camera camera)
        {
            ++frame;
            if (wheels.Count > 0)
            {
                if (wheels.Count > layers)
                {
                    DeleteFields();
                    layers = (int)BitOperations.RoundUpToPowerOf2((uint)wheels.Count);
                    coarseField = CreateField(Columns, TireMesh.Rows, layers);
                    field = CreateField(Columns * Density, (TireMesh.Rows - 1) * Density + 1, layers);
                }
                //Like all other shapes, tires are drawn relative to the camera to keep precision.
                foreach (ref var wheel in CollectionsMarshal.AsSpan(wheels))
                    wheel.Center -= new Vector4(camera.Position, 0);
                Upload(wheelBuffer, wheels);
                Upload(compressionBuffer, compressions);
                Upload(profileBuffer, profiles);
                Upload(patchBuffer, patches);

                if (stretchedBuffer.Capacity < wheels.Count * MaximumCells)
                    stretchedBuffer.SetCapacityWithoutCopy((int)BitOperations.RoundUpToPowerOf2((uint)(wheels.Count * MaximumCells)));
                stretch.Use();
                wheelBuffer.Bind(0);
                compressionBuffer.Bind(1);
                stretchedBuffer.Bind(4);
                GL.DispatchCompute(wheels.Count, 1, 1);
                GL.MemoryBarrier(MemoryBarrierFlags.ShaderStorageBarrierBit);

                build.Use();
                stretchedBuffer.Bind(1);
                profileBuffer.Bind(2);
                patchBuffer.Bind(3);
                GL.BindImageTexture(0, coarseField, 0, true, 0, TextureAccess.WriteOnly, SizedInternalFormat.Rgba32f);
                GL.DispatchCompute(GetGroups(Columns), GetGroups(TireMesh.Rows), wheels.Count);
                GL.MemoryBarrier(MemoryBarrierFlags.TextureFetchBarrierBit);

                refine.Use();
                GL.BindTextureUnit(0, coarseField);
                GL.BindImageTexture(0, field, 0, true, 0, TextureAccess.WriteOnly, SizedInternalFormat.Rgba32f);
                GL.DispatchCompute(GetGroups(Columns * Density), GetGroups((TireMesh.Rows - 1) * Density + 1), wheels.Count);
                GL.MemoryBarrier(MemoryBarrierFlags.TextureFetchBarrierBit);

                draw.Use();
                var constantsData = new RasterizedVertexConstants
                {
                    Projection = camera.Projection,
                    CameraPosition = camera.Position,
                    CameraRight = camera.Right,
                    CameraUp = camera.Up,
                    CameraBackward = camera.Backward,
                };
                constants.Update(ref constantsData);
                constants.Bind(0);
                wheelBuffer.Bind(0);
                profileBuffer.Bind(2);
                GL.BindTextureUnit(0, field);
                for (int i = 0; i < wheels.Count; ++i)
                {
                    var mesh = meshes[i];
                    if (!uploaded.TryGetValue(mesh, out var target))
                    {
                        target = new UploadedMesh { Vertices = new StructuredBuffer<TireVertex>(BufferTarget.ShaderStorageBuffer, mesh.Vertices.Length, "Tire Vertices") };
                        target.Vertices.Update(mesh.Vertices);
                        uploaded.Add(mesh, target);
                    }
                    target.LastFrame = frame;
                    target.Vertices.Bind(1);
                    GL.Uniform1(0, i);
                    GL.DrawArrays(PrimitiveType.Triangles, 0, mesh.Vertices.Length);
                }
                GL.BindTextureUnit(0, 0);
                ClearInstances();
            }
            //Meshes belong to demos, which don't tell when they are gone.
            const int framesToKeep = 600;
            foreach (var (mesh, target) in uploaded)
            {
                if (frame - target.LastFrame > framesToKeep)
                    unused.Add(mesh);
            }
            foreach (var mesh in unused)
            {
                uploaded[mesh].Vertices.Dispose();
                uploaded.Remove(mesh);
            }
            unused.Clear();
        }

        void DeleteFields()
        {
            if (layers == 0)
                return;
            GL.DeleteTexture(coarseField);
            GL.DeleteTexture(field);
        }

        protected override void DoDispose()
        {
            DeleteFields();
            foreach (var target in uploaded.Values)
                target.Vertices.Dispose();
            wheelBuffer.Dispose();
            compressionBuffer.Dispose();
            stretchedBuffer.Dispose();
            profileBuffer.Dispose();
            patchBuffer.Dispose();
            constants.Dispose();
            stretch.Dispose();
            build.Dispose();
            refine.Dispose();
            draw.Dispose();
        }
    }
}
