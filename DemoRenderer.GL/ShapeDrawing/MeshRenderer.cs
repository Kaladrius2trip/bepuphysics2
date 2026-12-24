using BepuUtilities;
using BepuUtilities.Collections;
using DemoContentLoader;
using System;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using OpenTK.Graphics.OpenGL4;

namespace DemoRenderer.ShapeDrawing
{
    [StructLayout(LayoutKind.Explicit, Size = 48)]
    public struct MeshInstance
    {
        [FieldOffset(0)]
        public Vector3 Position;
        [FieldOffset(12)]
        public uint PackedColor;
        [FieldOffset(16)]
        public ulong PackedOrientation;
        [FieldOffset(24)]
        public int VertexStart;
        [FieldOffset(28)]
        public int VertexCount;
        [FieldOffset(32)]
        public Vector3 Scale;
    }
    public class MeshRenderer : Shader
    {
        private readonly MeshCache meshCache;
        private readonly ConstantsBuffer<RasterizedVertexConstants> vertexConstants;
        private readonly StructuredBuffer<MeshInstance> instances;
        private readonly int instanceAlignment = StructuredBuffer<MeshInstance>.GetRangeAlignment();

        public MeshRenderer(MeshCache meshCache, ContentArchive content, int maximumInstancesPerDraw = 2048) : base(
            content.Load<GLSLContent>(@"ShapeDrawing\RenderMeshes.glvs").Source,
            content.Load<GLSLContent>(@"ShapeDrawing\RenderMeshes.glfs").Source
        )
        {
            this.meshCache = meshCache;
            instances = new StructuredBuffer<MeshInstance>(BufferTarget.ShaderStorageBuffer, maximumInstancesPerDraw, $"Mesh Instances");
            vertexConstants = new ConstantsBuffer<RasterizedVertexConstants>(BufferTarget.UniformBuffer, debugName: $"Mesh Renderer Vertex Constants");
        }

        int Align(int start) => (start + instanceAlignment - 1) / instanceAlignment * instanceAlignment;

        public unsafe void Render(Camera camera, Int2 screenResolution, Span<MeshInstance> instances, int start, int count)
        {
            Use();
            vertexConstants.Bind(0);
            meshCache.TriangleBuffer.Bind(1);

            //Examine the set of instances and batch them into groups using the same mesh data.
            var batches = new QuickDictionary<ulong, QuickList<MeshInstance>, PrimitiveComparer<ulong>>(16, meshCache.Pool);
            var end = start + count;
            for (int i = start; i < end; ++i)
            {
                ref var instance = ref instances[i];
                ref var id = ref Unsafe.As<int, ulong>(ref instance.VertexStart);

                if (batches.GetTableIndices(ref id, out var tableIndex, out var elementIndex))
                {
                    //The id was already present.
                    batches.Values[elementIndex].Add(instance, meshCache.Pool);
                }
                else
                {
                    //There is no batch for this vertex region, so create one.
                    var newCount = batches.Count + 1;
                    if (newCount > batches.Keys.Length)
                    {
                        batches.Resize(newCount, meshCache.Pool);
                        //Resizing will change the table indices, so we have to grab it again.
                        batches.GetTableIndices(ref id, out tableIndex, out _);
                    }
                    batches.Keys[batches.Count] = id;
                    ref var listSlot = ref batches.Values[batches.Count];
                    listSlot = new QuickList<MeshInstance>(64, meshCache.Pool);
                    listSlot.Add(instance, meshCache.Pool);
                    batches.Table[tableIndex] = newCount;
                    batches.Count = newCount;
                }
            }

            var vertexConstantsData = new RasterizedVertexConstants {
                Projection = camera.Projection,
                CameraPosition = camera.Position,
                CameraRight = camera.Right,
                CameraUp = camera.Up,
                CameraBackward = camera.Backward,
            };
            vertexConstants.Update(ref vertexConstantsData);

            //All batches are uploaded at once. One upload per batch would make the driver wait for the previous draw again and again when there are hundreds of different meshes.
            var totalCount = 0;
            for (int i = 0; i < batches.Count; ++i)
                totalCount = Align(totalCount) + batches.Values[i].Count;
            if (totalCount > 0)
            {
                if (totalCount > this.instances.Capacity)
                    this.instances.SetCapacityWithoutCopy((int)BitOperations.RoundUpToPowerOf2((uint)totalCount));
                meshCache.Pool.Take<MeshInstance>(totalCount, out var sorted);
                var batchStart = 0;
                for (int i = 0; i < batches.Count; ++i)
                {
                    ref var batch = ref batches.Values[i];
                    batchStart = Align(batchStart);
                    batch.Span.CopyTo(0, sorted, batchStart, batch.Count);
                    batchStart += batch.Count;
                }
                this.instances.Update(new Span<MeshInstance>(sorted.Memory, totalCount));
                meshCache.Pool.Return(ref sorted);
                batchStart = 0;
                for (int i = 0; i < batches.Count; ++i)
                {
                    ref var batch = ref batches.Values[i];
                    batchStart = Align(batchStart);
                    this.instances.Bind(0, batchStart, batch.Count);
                    GL.DrawArraysInstanced(PrimitiveType.Triangles, 0, batch[0].VertexCount, batch.Count);
                    batchStart += batch.Count;
                    batch.Dispose(meshCache.Pool);
                }
            }
            batches.Dispose(meshCache.Pool);
        }

        protected override void DoDispose()
        {
            instances.Dispose();
            vertexConstants.Dispose();
            base.DoDispose();
        }
    }
}
