package me.mzy.tawami.minecraft.client.render;

import me.mzy.tawami.visuals.render.TransformFeedbackShaderLoader;
import com.mojang.blaze3d.systems.RenderSystem;
import me.mzy.tawami.minecraft.Tawami;
import me.mzy.tawami.assets.material.MaterialRenderPlan;
import me.mzy.tawami.assets.material.RgbaColor;
import me.mzy.tawami.visuals.model.DaeMeshLoader;
import me.mzy.tawami.simulation.physics.FlexbodyContainer;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.gl.ShaderProgram;
import net.minecraft.client.gl.VertexBuffer;
import net.minecraft.client.util.BufferAllocator;
import net.minecraft.client.render.BufferBuilder;
import net.minecraft.client.render.OverlayTexture;
import net.minecraft.client.render.Tessellator;
import net.minecraft.client.render.VertexFormat;
import net.minecraft.client.render.VertexFormatElement;
import net.minecraft.client.render.VertexFormats;
import org.lwjgl.opengl.GL;
import org.lwjgl.opengl.GL11;
import org.lwjgl.opengl.GL12;
import org.lwjgl.opengl.GL13;
import org.lwjgl.opengl.GL15;
import org.lwjgl.opengl.GL20;
import org.lwjgl.opengl.GL21;
import org.lwjgl.opengl.GL30;
import org.lwjgl.opengl.GL31;
import org.lwjgl.opengl.GL32;
import org.lwjgl.opengl.GL40;
import org.lwjgl.system.MemoryUtil;
import org.joml.Matrix4f;

import java.io.IOException;
import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.FloatBuffer;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * GPU-only soft-body skinning for Minecraft's OpenGL renderer.
 *
 * <p>The class name is retained for source compatibility, but the implementation
 * deliberately does not use an OpenGL 4.3 compute shader. An OpenGL 3.2 vertex
 * shader performs the same calculation under rasterizer discard and Transform
 * Feedback writes the result into the position/normal VBO.</p>
 */
public class ComputeSkinningPipeline {

    private enum State {
        NEW,
        READY,
        FAILED,
        CLOSED
    }

    private enum Mode {
        TRANSFORM_FEEDBACK,
        DIRECT_DRAW,
        CPU
    }

    /**
     * One drawable sub-mesh: a contiguous range of the combined index buffer.
     * {@link #combinedStartIndex} is the index offset into the combined EBO
     * (already rebased to absolute render-vertex indices, so no base vertex is
     * needed), {@link #indexCount} the number of indices, and
     * {@link #materialName} the DAE material name for scoped material lookup,
     * and {@link #meshIndex} the owning flexbody used for damage-material state.
     *
     * <p>{@link #centerX}/{@link #centerY}/{@link #centerZ} is the model-space
     * centroid of the range's vertices, computed during the index build from the
     * rest-pose skinned positions (see {@link #computeRangeCentroids}); it is
     * only meaningful when {@link #hasCentroid} is true. The centroid backs the
     * back-to-front sort of translucent sub-meshes: transforming it by the
     * vehicle's model-view matrix yields a view-space depth without touching the
     * GPU buffers.
     */
    public static final class SubMeshRange {
        public final String materialName;
        public final int meshIndex;
        public final int combinedStartIndex;
        public final int indexCount;
        /** Model-space centroid of the range's vertices; valid when {@link #hasCentroid}. */
        public float centerX, centerY, centerZ;
        public boolean hasCentroid;

        public SubMeshRange(String materialName, int combinedStartIndex, int indexCount) {
            this(materialName, -1, combinedStartIndex, indexCount);
        }

        public SubMeshRange(String materialName, int meshIndex, int combinedStartIndex, int indexCount) {
            this.materialName = materialName;
            this.meshIndex = meshIndex;
            this.combinedStartIndex = combinedStartIndex;
            this.indexCount = indexCount;
        }

        @Override
        public String toString() {
            return "SubMeshRange[" + materialName + ", mesh=" + meshIndex + ", "
                    + combinedStartIndex + "+" + indexCount
                    + (hasCentroid ? ", centroid=(" + centerX + ", " + centerY + ", " + centerZ + ")" : "")
                    + ']';
        }
    }

    /**
     * Pure, unit-tested: rebases a geometry's relative {@code SubMesh} ranges
     * (startIndex/indexCount relative to that geometry's own index array) into
     * the combined index buffer space by adding {@code combinedIndexStart}.
     * Invalid/empty ranges are skipped, and ranges that would overflow an int or
     * run past the geometry's own {@code geometryIndexCount} (into a neighbouring
     * geometry's slice of the combined buffer) are rejected, all checked with
     * {@code long} arithmetic so the guards themselves cannot overflow.
     */
    public static List<SubMeshRange> rebaseSubMeshRanges(
            List<DaeMeshLoader.SubMesh> subMeshes, int combinedIndexStart, int geometryIndexCount) {
        return rebaseSubMeshRanges(subMeshes, -1, combinedIndexStart, geometryIndexCount);
    }

    static List<SubMeshRange> rebaseSubMeshRanges(
            List<DaeMeshLoader.SubMesh> subMeshes, int meshIndex,
            int combinedIndexStart, int geometryIndexCount) {
        List<SubMeshRange> out = new ArrayList<>();
        if (subMeshes == null) {
            return out;
        }
        for (DaeMeshLoader.SubMesh sm : subMeshes) {
            if (sm == null || sm.indexCount <= 0 || sm.startIndex < 0) {
                continue;
            }
            long relativeEnd = (long) sm.startIndex + sm.indexCount;
            if (relativeEnd > geometryIndexCount) {
                continue; // cross-geometry range
            }
            long combinedStart = (long) combinedIndexStart + sm.startIndex;
            long combinedEnd = combinedStart + sm.indexCount;
            if (combinedStart > Integer.MAX_VALUE || combinedEnd > Integer.MAX_VALUE) {
                continue; // int overflow in the rebased range
            }
            out.add(new SubMeshRange(sm.materialName, meshIndex, (int) combinedStart, sm.indexCount));
        }
        return out;
    }

    /**
     * Pure, unit-tested: returns a new list of translucent ranges sorted
     * back-to-front for alpha blending, using each range's model-space centroid
     * (see {@link SubMeshRange#hasCentroid}) transformed into view space by
     * {@code modelView}. The OpenGL camera looks down -Z, so the most-negative
     * view-space depth is the farthest range and is drawn first; ascending sort
     * therefore yields far-to-near order.
     *
     * <p>Ranges without a centroid (should not occur after the index build)
     * sort to the front of the list and are drawn first, treated as farthest.
     * The sort is stable, and the input list is not modified. When
     * {@code modelView} is null the input order is preserved.
     */
    public static List<SubMeshRange> sortTranslucentBackToFront(List<SubMeshRange> ranges, Matrix4f modelView) {
        List<SubMeshRange> out = new ArrayList<>(ranges);
        if (modelView == null) {
            return out;
        }
        out.sort((a, b) -> Float.compare(viewSpaceDepth(modelView, a), viewSpaceDepth(modelView, b)));
        return out;
    }

    private static float viewSpaceDepth(Matrix4f modelView, SubMeshRange range) {
        if (!range.hasCentroid) {
            return Float.NEGATIVE_INFINITY;
        }
        org.joml.Vector4f viewPos = new org.joml.Vector4f(range.centerX, range.centerY, range.centerZ, 1f);
        modelView.transform(viewPos);
        return viewPos.z;
    }

    private static final int RIG_VERTEX_STRIDE_BYTES = 13 * Float.BYTES;
    private static final int DIRECT_RIG_VERTEX_STRIDE_BYTES = 15 * Float.BYTES;
    private static final int TEXTURE_UNIT_NODES = 0;
    static final int DIRECT_NODE_TEXTURE_WIDTH = 256;
    private static final int DIRECT_UNIT_DIFFUSE = 0;
    private static final int DIRECT_UNIT_LIGHTMAP = 1;
    private static final int DIRECT_UNIT_NODES = 2;

    private VertexBuffer mcVbo;
    private int customPosNormVbo = -1;
    private int rigVbo = -1;

    private int nodeBuffer = -1;
    private int nodeTexture = -1;
    private int transformProgramId = -1;
    private int transformVao = -1;

    private int directProgramId = -1;
    private int directVao = -1;
    private int directEbo = -1;
    private int nodeTexture2D = -1;
    private int nodeTexture2DHeight;
    private int directModelViewLoc = -1;
    private int directProjLoc = -1;
    private int directColorLoc = -1;
    private int directLightUvLoc = -1;
    private int directAlphaCutoffLoc = -1;
    private final float[] matrixScratch = new float[16];

    private int totalVertices;
    private int totalIndexCount;
    private VertexFormat.IndexType indexType;
    private int indexSizeBytes;
    private int maxNodeCount;
    private int lightAttributeIndex = -1;
    private final List<SubMeshRange> subMeshRanges = new ArrayList<>();
    private ByteBuffer nodeUploadBuffer;

    private int requiredNodes;
    private Mode mode = Mode.TRANSFORM_FEEDBACK;
    private State state = State.NEW;
    private boolean hasValidOutput;
    private long lastRenderMoment = Long.MIN_VALUE;
    private FlexbodyContainer cpuFlex;
    private ByteBuffer cpuPosNormData;
    private FloatBuffer cpuPosNormBuffer;

    public boolean init(FlexbodyContainer flex, int requestedNodeCapacity) {
        RenderSystem.assertOnRenderThread();
        if (state != State.NEW) {
            return state == State.READY;
        }

        totalVertices = flex.totalVertexCount;
        maxNodeCount = Math.max(1, requestedNodeCapacity);
        if (totalVertices <= 0) {
            state = State.FAILED;
            return false;
        }

        int array = GL11.glGetInteger(GL15.GL_ARRAY_BUFFER_BINDING);
        int elementArray = GL11.glGetInteger(GL15.GL_ELEMENT_ARRAY_BUFFER_BINDING);
        int vao = GL11.glGetInteger(GL30.GL_VERTEX_ARRAY_BINDING);
        int activeTexture = GL11.glGetInteger(GL13.GL_ACTIVE_TEXTURE);
        int tex2D = GL11.glGetInteger(GL11.GL_TEXTURE_BINDING_2D);
        boolean hasGl31 = GL.getCapabilities().OpenGL31;
        int buffer = hasGl31 ? GL11.glGetInteger(GL31.GL_TEXTURE_BUFFER) : 0;
        int texture = hasGl31 ? GL11.glGetInteger(GL31.GL_TEXTURE_BINDING_BUFFER) : 0;
        boolean forceDirect = Boolean.getBoolean("tawami.forceDirectGpuSkinning");

        try {
            if (!forceDirect) {
                if (feedbackInUse()) {
                    return false;
                }
                try {
                    initTransformFeedbackPath(flex);
                    mode = Mode.TRANSFORM_FEEDBACK;
                    state = State.READY;
                    Tawami.LOGGER.info(
                            "Initialized OpenGL 3.2 GPU skinning for {} vertices on {} / {} ({})",
                            totalVertices,
                            GL11.glGetString(GL11.GL_VENDOR),
                            GL11.glGetString(GL11.GL_RENDERER),
                            GL11.glGetString(GL11.GL_VERSION)
                    );
                    return true;
                } catch (RuntimeException | IOException tfException) {
                    Tawami.LOGGER.warn(
                            "OpenGL 3.2 Transform Feedback skinning unavailable ({}); trying OpenGL 3.1 single-pass GPU skinning fallback",
                            tfException.getMessage()
                    );
                    releaseGlResources();
                    requiredNodes = 0;
                }
            }

            initDirectDrawPath(flex);
            mode = Mode.DIRECT_DRAW;
            state = State.READY;
            Tawami.LOGGER.info(
                    "Initialized OpenGL 3.1 single-pass GPU skinning for {} vertices on {} / {} ({})",
                    totalVertices,
                    GL11.glGetString(GL11.GL_VENDOR),
                    GL11.glGetString(GL11.GL_RENDERER),
                    GL11.glGetString(GL11.GL_VERSION)
            );
            return true;
        } catch (RuntimeException | IOException exception) {
            Tawami.LOGGER.warn(
                    "GPU soft-body skinning unavailable ({}); switching to CPU skinning fallback",
                    exception.getMessage()
            );
            releaseGlResources();
            requiredNodes = 0;
            try {
                initializeCpuSkinning(flex);
                mode = Mode.CPU;
                state = State.READY;
                Tawami.LOGGER.info(
                        "Initialized CPU soft-body skinning fallback for {} vertices on {} ({})",
                        totalVertices,
                        GL11.glGetString(GL11.GL_VENDOR),
                        GL11.glGetString(GL11.GL_RENDERER)
                );
                return true;
            } catch (RuntimeException cpuFailure) {
                Tawami.LOGGER.error("Failed to initialize CPU soft-body skinning fallback; this vehicle will no longer be rendered", cpuFailure);
                releaseGlResources();
                state = State.FAILED;
                return false;
            }
        } catch (Error error) {
            state = State.FAILED;
            releaseGlResources();
            throw error;
        } finally {
            GL30.glBindVertexArray(vao);
            GL15.glBindBuffer(GL15.GL_ARRAY_BUFFER, array);
            GL15.glBindBuffer(GL15.GL_ELEMENT_ARRAY_BUFFER, elementArray);
            GL13.glActiveTexture(activeTexture);
            GL11.glBindTexture(GL11.GL_TEXTURE_2D, tex2D);
            if (hasGl31) {
                GL15.glBindBuffer(GL31.GL_TEXTURE_BUFFER, buffer);
                GL11.glBindTexture(GL31.GL_TEXTURE_BUFFER, texture);
            }
        }
    }

    private void initTransformFeedbackPath(FlexbodyContainer flex) throws IOException {
        validateCapabilities();
        Math.multiplyExact(totalVertices, RIG_VERTEX_STRIDE_BYTES);
        Math.multiplyExact(maxNodeCount, 16);
        transformProgramId = TransformFeedbackShaderLoader.compile(
                loadShaderSource("/assets/tawami/shaders/softbody_transform.vsh"));
        configureSamplerUnits();
        transformVao = GL30.glGenVertexArrays();
        createRigVertexBuffer(flex);
        createNodeStream();
        createMinecraftVertexBuffer(flex);
        createOutputBufferAndConfigureVertexArray();
    }

    private void initDirectDrawPath(FlexbodyContainer flex) throws IOException {
        validateDirectCapabilities();
        Math.multiplyExact(totalVertices, DIRECT_RIG_VERTEX_STRIDE_BYTES);
        int rows = directNodeTextureHeight(maxNodeCount);
        Math.multiplyExact(Math.multiplyExact(DIRECT_NODE_TEXTURE_WIDTH, rows), 16);

        directProgramId = TransformFeedbackShaderLoader.compileGraphicsProgram(
                loadShaderSource("/assets/tawami/shaders/softbody_direct.vsh"),
                loadShaderSource("/assets/tawami/shaders/softbody_direct.fsh")
        );
        configureDirectUniforms();

        int[] indices = buildCombinedIndices(flex);
        if (indices.length < totalVertices) {
            throw new IllegalStateException("Indexed vehicle mesh contains unused render vertices");
        }
        indexType = VertexFormat.IndexType.smallestFor(indices.length);
        indexSizeBytes = indexType.size;

        directVao = GL30.glGenVertexArrays();
        createDirectRigAndIndexBuffers(flex, indices);
        createNodeTexture2D(rows);
    }

    private void initializeCpuSkinning(FlexbodyContainer flex) {
        cpuFlex = flex;
        createMinecraftVertexBuffer(flex);
        createOutputBufferAndConfigureVertexArray();
        int bytes = Math.multiplyExact(Math.multiplyExact(totalVertices, 6), Float.BYTES);
        cpuPosNormData = MemoryUtil.memAlloc(bytes);
        cpuPosNormBuffer = MemoryUtil.memFloatBuffer(MemoryUtil.memAddress(cpuPosNormData), totalVertices * 6);
    }

    /** True when the GL 3.2/3.1 GPU paths were unavailable and positions are skinned on the CPU. */
    public boolean usesCpuSkinning() {
        return mode == Mode.CPU;
    }

    public boolean isReady() {
        return state == State.READY;
    }

    public boolean hasValidOutput() {
        return state == State.READY && hasValidOutput;
    }

    /**
     * Per-material drawable index ranges, in combined index-buffer order.
     * Unmodifiable view: callers may iterate but never mutate the internal list.
     */
    public List<SubMeshRange> getSubMeshRanges() {
        return Collections.unmodifiableList(subMeshRanges);
    }

    private void validateCapabilities() {
        validateCapabilities(
                GL.getCapabilities().OpenGL32,
                GL11.glGetInteger(GL31.GL_MAX_TEXTURE_BUFFER_SIZE),
                GL11.glGetInteger(GL20.GL_MAX_VERTEX_TEXTURE_IMAGE_UNITS),
                maxNodeCount
        );
    }

    static void validateCapabilities(
            boolean openGl32,
            int maxTextureBufferTexels,
            int vertexTextureUnits,
            int requiredNodeTexels
    ) {
        if (!openGl32) {
            throw new IllegalStateException("Tawami GPU skinning requires OpenGL 3.2, "
                    + "which is also Minecraft 1.21's minimum graphics API");
        }

        if (requiredNodeTexels > maxTextureBufferTexels) {
            throw new IllegalStateException("Vehicle requires " + requiredNodeTexels
                    + " node texture-buffer texels, but this GPU supports " + maxTextureBufferTexels);
        }

        if (vertexTextureUnits < 1) {
            throw new IllegalStateException("GPU skinning requires at least one vertex texture unit, but this GPU supports "
                    + vertexTextureUnits);
        }
    }

    private void validateDirectCapabilities() {
        validateDirectCapabilities(
                GL.getCapabilities().OpenGL31,
                GL11.glGetInteger(GL11.GL_MAX_TEXTURE_SIZE),
                GL11.glGetInteger(GL20.GL_MAX_VERTEX_TEXTURE_IMAGE_UNITS),
                maxNodeCount
        );
    }

    static int directNodeTextureHeight(int nodeCount) {
        return Math.max(1, (Math.max(1, nodeCount) + DIRECT_NODE_TEXTURE_WIDTH - 1) / DIRECT_NODE_TEXTURE_WIDTH);
    }

    static void validateDirectCapabilities(
            boolean openGl31,
            int maxTextureSize,
            int vertexTextureUnits,
            int requiredNodeTexels
    ) {
        if (!openGl31) {
            throw new IllegalStateException("Direct GPU skinning fallback requires at least OpenGL 3.1");
        }
        int requiredRows = directNodeTextureHeight(requiredNodeTexels);
        if (maxTextureSize < DIRECT_NODE_TEXTURE_WIDTH || requiredRows > maxTextureSize) {
            throw new IllegalStateException("Vehicle node texture (" + DIRECT_NODE_TEXTURE_WIDTH + "x" + requiredRows
                    + ") exceeds GPU max texture size " + maxTextureSize);
        }
        if (vertexTextureUnits < 1) {
            throw new IllegalStateException("Direct GPU skinning requires at least one vertex texture unit, but this GPU supports "
                    + vertexTextureUnits);
        }
    }

    private String loadShaderSource(String path) throws IOException {
        try (InputStream stream = getClass().getResourceAsStream(path)) {
            if (stream == null) {
                throw new IOException("Missing shader resource " + path);
            }
            return new String(stream.readAllBytes(), StandardCharsets.UTF_8);
        }
    }

    private void configureDirectUniforms() {
        int previousProgram = GL11.glGetInteger(GL20.GL_CURRENT_PROGRAM);
        try {
            GL20.glUseProgram(directProgramId);
            setProgramSampler(directProgramId, "uSampler0", DIRECT_UNIT_DIFFUSE);
            setProgramSampler(directProgramId, "uSampler2", DIRECT_UNIT_LIGHTMAP);
            setProgramSampler(directProgramId, "uPhysicsNodes2D", DIRECT_UNIT_NODES);
            directModelViewLoc = requireUniformLocation(directProgramId, "uModelViewMat");
            directProjLoc = requireUniformLocation(directProgramId, "uProjMat");
            directColorLoc = requireUniformLocation(directProgramId, "uColorModulator");
            directLightUvLoc = requireUniformLocation(directProgramId, "uLightUV");
            directAlphaCutoffLoc = requireUniformLocation(directProgramId, "uAlphaCutoff");
        } finally {
            GL20.glUseProgram(previousProgram);
        }
    }

    private void setProgramSampler(int programId, String name, int textureUnit) {
        int location = requireUniformLocation(programId, name);
        GL20.glUniform1i(location, textureUnit);
    }

    private int requireUniformLocation(int programId, String name) {
        int location = GL20.glGetUniformLocation(programId, name);
        if (location < 0) {
            throw new IllegalStateException("Missing GPU skinning uniform " + name);
        }
        return location;
    }

    private int requireAttribLocation(int programId, String name) {
        int location = GL20.glGetAttribLocation(programId, name);
        if (location < 0) {
            throw new IllegalStateException("Missing GPU skinning vertex attribute " + name);
        }
        return location;
    }

    private void configureSamplerUnits() {
        int previousProgram = GL11.glGetInteger(GL20.GL_CURRENT_PROGRAM);
        try {
            GL20.glUseProgram(transformProgramId);
            setSampler("uPhysicsNodes", TEXTURE_UNIT_NODES);
        } finally {
            GL20.glUseProgram(previousProgram);
        }
    }

    private void setSampler(String name, int textureUnit) {
        int location = GL20.glGetUniformLocation(transformProgramId, name);
        if (location < 0) {
            throw new IllegalStateException("Missing GPU skinning sampler " + name);
        }
        GL20.glUniform1i(location, textureUnit);
    }

    private int requireAttribLocation(String name) {
        return requireAttribLocation(transformProgramId, name);
    }

    private void requireNode(int index) {
        // Shader converts float indices with int(value + 0.5).
        if (index < 0 || index >= maxNodeCount || index >= (1 << 23)) {
            throw new IllegalArgumentException("Invalid rig node " + index);
        }
        requiredNodes = Math.max(requiredNodes, index + 1);
    }

    private void createRigVertexBuffer(FlexbodyContainer flex) {
        int weightsLocation = requireAttribLocation("aRigWeights");
        int normalsLocation = requireAttribLocation("aRigNormals");
        int offsetsLocation = requireAttribLocation("aRigOffsets");
        int vzLocation = requireAttribLocation("aRigVz");

        ByteBuffer rigData = null;
        try {
            rigData = MemoryUtil.memAlloc(Math.multiplyExact(totalVertices, RIG_VERTEX_STRIDE_BYTES));
            for (int i = 0; i < totalVertices; i++) {
                boolean usesDeformBasis = flex.vUseCrossZ[i] || flex.vVzNode[i] >= 0;
                requireNode(flex.vCenterNode[i]);
                if (usesDeformBasis) {
                    requireNode(flex.vVxNode[i]);
                    requireNode(flex.vVyNode[i]);
                    if (flex.vVzNode[i] >= 0) requireNode(flex.vVzNode[i]);
                }
                rigData.putFloat(flex.vWeightX[i]);
                rigData.putFloat(flex.vWeightY[i]);
                rigData.putFloat(flex.vWeightZ[i]);
                rigData.putFloat(flex.vCenterNode[i]);

                rigData.putFloat(flex.vNormWeightX[i]);
                rigData.putFloat(flex.vNormWeightY[i]);
                rigData.putFloat(flex.vNormWeightZ[i]);
                rigData.putFloat(usesDeformBasis ? flex.vVxNode[i] : -1.0f);

                rigData.putFloat(usesDeformBasis ? flex.vRestCrossLength[i] : flex.skinnedPosX[i]);
                rigData.putFloat(usesDeformBasis ? 0.0f : flex.skinnedPosY[i]);
                rigData.putFloat(usesDeformBasis ? 0.0f : flex.skinnedPosZ[i]);
                rigData.putFloat(usesDeformBasis ? flex.vVyNode[i] : -1.0f);

                rigData.putFloat(flex.vVzNode[i]);
            }
            rigData.flip();

            rigVbo = GL15.glGenBuffers();
            GL30.glBindVertexArray(transformVao);
            GL15.glBindBuffer(GL15.GL_ARRAY_BUFFER, rigVbo);
            GL15.glBufferData(GL15.GL_ARRAY_BUFFER, rigData, GL15.GL_STATIC_DRAW);

            GL20.glEnableVertexAttribArray(weightsLocation);
            GL20.glVertexAttribPointer(weightsLocation, 4, GL11.GL_FLOAT, false, RIG_VERTEX_STRIDE_BYTES, 0L);
            GL20.glEnableVertexAttribArray(normalsLocation);
            GL20.glVertexAttribPointer(normalsLocation, 4, GL11.GL_FLOAT, false, RIG_VERTEX_STRIDE_BYTES, 16L);
            GL20.glEnableVertexAttribArray(offsetsLocation);
            GL20.glVertexAttribPointer(offsetsLocation, 4, GL11.GL_FLOAT, false, RIG_VERTEX_STRIDE_BYTES, 32L);
            GL20.glEnableVertexAttribArray(vzLocation);
            GL20.glVertexAttribPointer(vzLocation, 1, GL11.GL_FLOAT, false, RIG_VERTEX_STRIDE_BYTES, 48L);

            GL15.glBindBuffer(GL15.GL_ARRAY_BUFFER, 0);
            GL30.glBindVertexArray(0);
        } finally {
            MemoryUtil.memFree(rigData);
        }
    }

    private void createNodeStream() {
        nodeUploadBuffer = MemoryUtil.memAlloc(maxNodeCount * 16);

        nodeBuffer = GL15.glGenBuffers();
        GL15.glBindBuffer(GL31.GL_TEXTURE_BUFFER, nodeBuffer);
        GL15.glBufferData(GL31.GL_TEXTURE_BUFFER, (long) maxNodeCount * 16, GL15.GL_STREAM_DRAW);

        nodeTexture = GL11.glGenTextures();
        GL11.glBindTexture(GL31.GL_TEXTURE_BUFFER, nodeTexture);
        GL31.glTexBuffer(GL31.GL_TEXTURE_BUFFER, GL30.GL_RGBA32F, nodeBuffer);

        GL11.glBindTexture(GL31.GL_TEXTURE_BUFFER, 0);
        GL15.glBindBuffer(GL31.GL_TEXTURE_BUFFER, 0);
    }

    private void createDirectRigAndIndexBuffers(FlexbodyContainer flex, int[] indices) {
        int weightsLocation = requireAttribLocation(directProgramId, "aRigWeights");
        int normalsLocation = requireAttribLocation(directProgramId, "aRigNormals");
        int offsetsLocation = requireAttribLocation(directProgramId, "aRigOffsets");
        int vzLocation = requireAttribLocation(directProgramId, "aRigVz");
        int uvLocation = requireAttribLocation(directProgramId, "aUv0");

        ByteBuffer rigData = null;
        ByteBuffer indexData = null;
        try {
            rigData = MemoryUtil.memAlloc(Math.multiplyExact(totalVertices, DIRECT_RIG_VERTEX_STRIDE_BYTES));
            for (int i = 0; i < totalVertices; i++) {
                boolean usesDeformBasis = flex.vUseCrossZ[i] || flex.vVzNode[i] >= 0;
                requireNode(flex.vCenterNode[i]);
                if (usesDeformBasis) {
                    requireNode(flex.vVxNode[i]);
                    requireNode(flex.vVyNode[i]);
                    if (flex.vVzNode[i] >= 0) requireNode(flex.vVzNode[i]);
                }
                rigData.putFloat(flex.vWeightX[i]);
                rigData.putFloat(flex.vWeightY[i]);
                rigData.putFloat(flex.vWeightZ[i]);
                rigData.putFloat(flex.vCenterNode[i]);

                rigData.putFloat(flex.vNormWeightX[i]);
                rigData.putFloat(flex.vNormWeightY[i]);
                rigData.putFloat(flex.vNormWeightZ[i]);
                rigData.putFloat(usesDeformBasis ? flex.vVxNode[i] : -1.0f);

                rigData.putFloat(usesDeformBasis ? flex.vRestCrossLength[i] : flex.skinnedPosX[i]);
                rigData.putFloat(usesDeformBasis ? 0.0f : flex.skinnedPosY[i]);
                rigData.putFloat(usesDeformBasis ? 0.0f : flex.skinnedPosZ[i]);
                rigData.putFloat(usesDeformBasis ? flex.vVyNode[i] : -1.0f);

                rigData.putFloat(flex.vVzNode[i]);
                rigData.putFloat(flex.uvU[i]);
                rigData.putFloat(flex.uvV[i]);
            }
            rigData.flip();

            int bytesPerIndex = indexType == VertexFormat.IndexType.SHORT ? Short.BYTES : Integer.BYTES;
            indexData = MemoryUtil.memAlloc(Math.multiplyExact(indices.length, bytesPerIndex));
            if (indexType == VertexFormat.IndexType.SHORT) {
                for (int index : indices) {
                    indexData.putShort((short) index);
                }
            } else {
                for (int index : indices) {
                    indexData.putInt(index);
                }
            }
            indexData.flip();

            rigVbo = GL15.glGenBuffers();
            directEbo = GL15.glGenBuffers();
            GL30.glBindVertexArray(directVao);
            GL15.glBindBuffer(GL15.GL_ARRAY_BUFFER, rigVbo);
            GL15.glBufferData(GL15.GL_ARRAY_BUFFER, rigData, GL15.GL_STATIC_DRAW);

            GL20.glEnableVertexAttribArray(weightsLocation);
            GL20.glVertexAttribPointer(weightsLocation, 4, GL11.GL_FLOAT, false, DIRECT_RIG_VERTEX_STRIDE_BYTES, 0L);
            GL20.glEnableVertexAttribArray(normalsLocation);
            GL20.glVertexAttribPointer(normalsLocation, 4, GL11.GL_FLOAT, false, DIRECT_RIG_VERTEX_STRIDE_BYTES, 16L);
            GL20.glEnableVertexAttribArray(offsetsLocation);
            GL20.glVertexAttribPointer(offsetsLocation, 4, GL11.GL_FLOAT, false, DIRECT_RIG_VERTEX_STRIDE_BYTES, 32L);
            GL20.glEnableVertexAttribArray(vzLocation);
            GL20.glVertexAttribPointer(vzLocation, 1, GL11.GL_FLOAT, false, DIRECT_RIG_VERTEX_STRIDE_BYTES, 48L);
            GL20.glEnableVertexAttribArray(uvLocation);
            GL20.glVertexAttribPointer(uvLocation, 2, GL11.GL_FLOAT, false, DIRECT_RIG_VERTEX_STRIDE_BYTES, 52L);

            GL15.glBindBuffer(GL15.GL_ELEMENT_ARRAY_BUFFER, directEbo);
            GL15.glBufferData(GL15.GL_ELEMENT_ARRAY_BUFFER, indexData, GL15.GL_STATIC_DRAW);

            GL30.glBindVertexArray(0);
            GL15.glBindBuffer(GL15.GL_ARRAY_BUFFER, 0);
            GL15.glBindBuffer(GL15.GL_ELEMENT_ARRAY_BUFFER, 0);
        } finally {
            MemoryUtil.memFree(rigData);
            MemoryUtil.memFree(indexData);
        }
    }

    private void createNodeTexture2D(int rows) {
        nodeTexture2DHeight = rows;
        int capacityBytes = Math.multiplyExact(Math.multiplyExact(DIRECT_NODE_TEXTURE_WIDTH, rows), 16);
        nodeUploadBuffer = MemoryUtil.memAlloc(capacityBytes);
        nodeTexture2D = GL11.glGenTextures();
        GL11.glBindTexture(GL11.GL_TEXTURE_2D, nodeTexture2D);
        GL11.glTexParameteri(GL11.GL_TEXTURE_2D, GL11.GL_TEXTURE_MIN_FILTER, GL11.GL_NEAREST);
        GL11.glTexParameteri(GL11.GL_TEXTURE_2D, GL11.GL_TEXTURE_MAG_FILTER, GL11.GL_NEAREST);
        GL11.glTexParameteri(GL11.GL_TEXTURE_2D, GL11.GL_TEXTURE_WRAP_S, GL12.GL_CLAMP_TO_EDGE);
        GL11.glTexParameteri(GL11.GL_TEXTURE_2D, GL11.GL_TEXTURE_WRAP_T, GL12.GL_CLAMP_TO_EDGE);
        GL11.glTexImage2D(GL11.GL_TEXTURE_2D, 0, GL30.GL_RGBA32F,
                DIRECT_NODE_TEXTURE_WIDTH, rows, 0, GL11.GL_RGBA, GL11.GL_FLOAT, (ByteBuffer) null);
        GL11.glBindTexture(GL11.GL_TEXTURE_2D, 0);
    }

    private void createMinecraftVertexBuffer(FlexbodyContainer flex) {
        int[] indices = buildCombinedIndices(flex);
        if (indices.length < totalVertices) {
            throw new IllegalStateException("Indexed vehicle mesh contains unused render vertices");
        }

        mcVbo = new VertexBuffer(VertexBuffer.Usage.STATIC);
        Tessellator tessellator = Tessellator.getInstance();
        BufferBuilder builder = tessellator.begin(
                VertexFormat.DrawMode.TRIANGLES,
                VertexFormats.POSITION_COLOR_TEXTURE_OVERLAY_LIGHT_NORMAL
        );

        for (int i = 0; i < totalVertices; i++) {
            builder.vertex(0, 0, 0)
                    .color(255, 255, 255, 255)
                    .texture(flex.uvU[i], flex.uvV[i])
                    .overlay(OverlayTexture.DEFAULT_UV)
                    .light(0)
                    .normal(0, 1, 0);
        }
        // BufferBuilder controls VertexBuffer's private draw parameters. Pad
        // with unreferenced vertices so its index count equals our real EBO
        // count; only the compact vertices above are addressed by that EBO.
        for (int i = totalVertices; i < indices.length; i++) {
            builder.vertex(0, 0, 0)
                    .color(255, 255, 255, 255)
                    .texture(0, 0)
                    .overlay(OverlayTexture.DEFAULT_UV)
                    .light(0)
                    .normal(0, 1, 0);
        }

        var meshData = builder.end();
        if (meshData == null) {
            throw new IllegalStateException("Minecraft produced no mesh data for a non-empty vehicle");
        }

        mcVbo.bind();
        mcVbo.upload(meshData);
        indexType = VertexFormat.IndexType.smallestFor(indices.length);
        indexSizeBytes = indexType.size;
        uploadIndexBuffer(indices, indexType);
        VertexBuffer.unbind();
    }

    private int[] buildCombinedIndices(FlexbodyContainer flex) {
        subMeshRanges.clear();
        int totalIndexCount = 0;
        for (int mesh = 0; mesh < flex.meshCount; mesh++) {
            DaeMeshLoader.RawGeometry geometry = findGeometry(flex, mesh);
            if (geometry != null) {
                if (geometry.indexCount < 0 || geometry.indexCount > geometry.indices.length) {
                    throw new IllegalArgumentException("Invalid mesh index count");
                }
                totalIndexCount = Math.addExact(totalIndexCount, geometry.indexCount);
            }
        }

        Math.multiplyExact(totalIndexCount, VertexFormats.POSITION_COLOR_TEXTURE_OVERLAY_LIGHT_NORMAL.getVertexSizeByte());
        int[] combined = new int[totalIndexCount];
        int indexOffset = 0;
        int vertexOffset = 0;
        for (int mesh = 0; mesh < flex.meshCount; mesh++) {
            DaeMeshLoader.RawGeometry geometry = findGeometry(flex, mesh);
            if (geometry == null) {
                continue;
            }
            if (geometry.vertexCount < 0 || geometry.vertexCount > totalVertices - vertexOffset) {
                throw new IllegalArgumentException("Invalid mesh vertex count");
            }
            int geometryIndexStart = indexOffset;
            for (int index = 0; index < geometry.indexCount; index++) {
                java.util.Objects.checkIndex(geometry.indices[index], geometry.vertexCount);
                combined[indexOffset++] = vertexOffset + geometry.indices[index];
            }
            subMeshRanges.addAll(rebaseSubMeshRanges(
                    geometry.subMeshes, mesh, geometryIndexStart, geometry.indexCount));
            vertexOffset += geometry.vertexCount;
        }

        if (vertexOffset != totalVertices || indexOffset != combined.length) {
            throw new IllegalStateException("DAE geometry changed while the GPU skinning pipeline was initialized");
        }
        this.totalIndexCount = combined.length;
        computeRangeCentroids(flex, combined);
        return combined;
    }

    /**
     * Fills each {@link SubMeshRange}'s model-space centroid from the rest-pose
     * skinned positions. The centroid is the mean position of the range's
     * vertices; it is used only for the translucent back-to-front sort, so it is
     * computed once at init time and never updated as the vehicle deforms (glass
     * panels move with the body, so the rest-pose ordering stays defensible).
     */
    private void computeRangeCentroids(FlexbodyContainer flex, int[] combined) {
        for (SubMeshRange range : subMeshRanges) {
            float sx = 0f, sy = 0f, sz = 0f;
            int count = 0;
            int end = range.combinedStartIndex + range.indexCount;
            for (int i = range.combinedStartIndex; i < end; i++) {
                int v = combined[i];
                if (v < 0 || v >= totalVertices) {
                    continue;
                }
                sx += flex.skinnedPosX[v];
                sy += flex.skinnedPosY[v];
                sz += flex.skinnedPosZ[v];
                count++;
            }
            if (count > 0) {
                range.centerX = sx / count;
                range.centerY = sy / count;
                range.centerZ = sz / count;
                range.hasCentroid = true;
            }
        }
    }

    private DaeMeshLoader.RawGeometry findGeometry(FlexbodyContainer flex, int mesh) {
        if (flex.meshName[mesh].isEmpty()) {
            return null;
        }
        return DaeMeshLoader.resolveMesh(flex.vehicleNamespace, flex.meshName[mesh]);
    }

    private void uploadIndexBuffer(int[] indices, VertexFormat.IndexType indexType) {
        int bytesPerIndex = indexType == VertexFormat.IndexType.SHORT
                ? Short.BYTES
                : Integer.BYTES;
        int byteCount = Math.multiplyExact(indices.length, bytesPerIndex);

        try (BufferAllocator allocator = new BufferAllocator(byteCount)) {
            long address = allocator.allocate(byteCount);
            ByteBuffer indexData = MemoryUtil.memByteBuffer(address, byteCount);
            if (indexType == VertexFormat.IndexType.SHORT) {
                for (int index : indices) {
                    indexData.putShort((short) index);
                }
            } else {
                for (int index : indices) {
                    indexData.putInt(index);
                }
            }

            BufferAllocator.CloseableBuffer allocated = allocator.getAllocated();
            if (allocated == null) {
                throw new IllegalStateException("Failed to allocate the vehicle index buffer");
            }
            mcVbo.uploadIndexBuffer(allocated);
        }
    }

    private void createOutputBufferAndConfigureVertexArray() {
        customPosNormVbo = GL15.glGenBuffers();
        GL15.glBindBuffer(GL15.GL_ARRAY_BUFFER, customPosNormVbo);
        GL15.glBufferData(GL15.GL_ARRAY_BUFFER, (long) totalVertices * 6 * Float.BYTES, GL15.GL_STREAM_DRAW);
        GL15.glBindBuffer(GL15.GL_ARRAY_BUFFER, 0);

        VertexFormat format = VertexFormats.POSITION_COLOR_TEXTURE_OVERLAY_LIGHT_NORMAL;
        int positionIndex = requireAttributeIndex(format, VertexFormatElement.POSITION);
        int normalIndex = requireAttributeIndex(format, VertexFormatElement.NORMAL);
        lightAttributeIndex = requireAttributeIndex(format, VertexFormatElement.UV_2);

        // This VAO belongs exclusively to mcVbo, so the dynamic bindings can be
        // installed once rather than mutating and restoring them on every draw.
        mcVbo.bind();
        GL15.glBindBuffer(GL15.GL_ARRAY_BUFFER, customPosNormVbo);
        GL20.glEnableVertexAttribArray(positionIndex);
        GL20.glVertexAttribPointer(positionIndex, 3, GL11.GL_FLOAT, false, 24, 0L);
        GL20.glEnableVertexAttribArray(normalIndex);
        GL20.glVertexAttribPointer(normalIndex, 3, GL11.GL_FLOAT, false, 24, 12L);
        GL20.glDisableVertexAttribArray(lightAttributeIndex);
        GL15.glBindBuffer(GL15.GL_ARRAY_BUFFER, 0);
        VertexBuffer.unbind();
    }

    private int requireAttributeIndex(VertexFormat format, VertexFormatElement element) {
        int index = format.getElements().indexOf(element);
        if (index < 0) {
            throw new IllegalStateException("Minecraft vertex format is missing required element " + element);
        }
        return index;
    }

    public boolean updateGpuSkinning(
            float[] interpX,
            float[] interpY,
            float[] interpZ,
            int activeNodes,
            long renderMoment
    ) {
        RenderSystem.assertOnRenderThread();
        if (state != State.READY || activeNodes <= 0) {
            return false;
        }
        if (mode == Mode.TRANSFORM_FEEDBACK && feedbackInUse()) {
            return false;
        }
        if (hasValidOutput && lastRenderMoment == renderMoment) {
            return true;
        }
        if (mode == Mode.CPU) {
            try {
                updateCpuSkinning(interpX, interpY, interpZ, activeNodes);
                hasValidOutput = true;
                lastRenderMoment = renderMoment;
                return true;
            } catch (RuntimeException exception) {
                Tawami.LOGGER.error("CPU soft-body skinning failed; this vehicle will no longer be rendered", exception);
                hasValidOutput = false;
                state = State.FAILED;
                releaseGlResources();
                return false;
            }
        }

        try {
            if (activeNodes < requiredNodes || activeNodes > interpX.length
                    || activeNodes > interpY.length || activeNodes > interpZ.length) {
                throw new IllegalArgumentException("Invalid active node count " + activeNodes);
            }
            if (mode == Mode.DIRECT_DRAW) {
                ensureDirectNodeCapacity(activeNodes);
                uploadNodes2D(interpX, interpY, interpZ, activeNodes);
            } else {
                int previousBuffer = GL11.glGetInteger(GL31.GL_TEXTURE_BUFFER);
                try {
                    ensureNodeCapacity(activeNodes);
                    uploadNodes(interpX, interpY, interpZ, activeNodes);
                } finally {
                    GL15.glBindBuffer(GL31.GL_TEXTURE_BUFFER, previousBuffer);
                }
                runTransformFeedback();
            }
            hasValidOutput = true;
            lastRenderMoment = renderMoment;
            return true;
        } catch (RuntimeException exception) {
            Tawami.LOGGER.error("GPU soft-body skinning failed; this vehicle will no longer be rendered", exception);
            hasValidOutput = false;
            state = State.FAILED;
            releaseGlResources();
            return false;
        }
    }

    /**
     * CPU implementation of the same skinning formula as the GPU shader. Android
     * OpenGL 3.1 translation layers may expose no texture-buffer or 2D-float
     * node texture path, so the rest-pose rig and node positions are evaluated
     * here and uploaded to the same position/normal VBO the entity shader draws.
     */
    private void updateCpuSkinning(float[] interpX, float[] interpY, float[] interpZ, int activeNodes) {
        FlexbodyContainer flex = cpuFlex;
        int total = totalVertices;
        int nodeLimit = Math.min(activeNodes, Math.min(interpX.length, Math.min(interpY.length, interpZ.length)));
        FloatBuffer out = cpuPosNormBuffer;
        cpuPosNormData.clear();
        out.clear();

        for (int i = 0; i < total; i++) {
            int centerNode = flex.vCenterNode[i];
            float cx = cpuNode(interpX, centerNode, nodeLimit);
            float cy = cpuNode(interpY, centerNode, nodeLimit);
            float cz = cpuNode(interpZ, centerNode, nodeLimit);
            float px;
            float py;
            float pz;
            float nx;
            float ny;
            float nz;
            float vzNodeValue = flex.vVzNode[i];
            boolean streamDeform = flex.vUseCrossZ[i] || vzNodeValue >= 0.0f;
            boolean usesDeformBasis = streamDeform && flex.vVxNode[i] >= 0;
            if (usesDeformBasis) {
                int vxNode = flex.vVxNode[i];
                int vyNode = flex.vVyNode[i];
                float vxx = cpuNode(interpX, vxNode, nodeLimit) - cx;
                float vxy = cpuNode(interpY, vxNode, nodeLimit) - cy;
                float vxz = cpuNode(interpZ, vxNode, nodeLimit) - cz;
                float vyx = cpuNode(interpX, vyNode, nodeLimit) - cx;
                float vyy = cpuNode(interpY, vyNode, nodeLimit) - cy;
                float vyz = cpuNode(interpZ, vyNode, nodeLimit) - cz;
                float bx = vxy * vyz - vxz * vyy;
                float by = vxz * vyx - vxx * vyz;
                float bz = vxx * vyy - vxy * vyx;
                float basisLengthSquared = bx * bx + by * by + bz * bz;
                float basisLength = (float) Math.sqrt(basisLengthSquared);
                if (basisLengthSquared > 1.0e-10f) {
                    float invBasis = 1.0f / basisLength;
                    bx *= invBasis;
                    by *= invBasis;
                    bz *= invBasis;
                } else {
                    bx = 0.0f;
                    by = 0.0f;
                    bz = 0.0f;
                }

                float restBasisLength = Math.max(flex.vRestCrossLength[i], 1.0e-6f);
                float collapseT = Math.max(0.0f, Math.min(1.0f, (basisLength / restBasisLength - 0.05f) / 0.2f));
                float crossThicknessScale = collapseT * collapseT * (3.0f - 2.0f * collapseT);
                float vzx;
                float vzy;
                float vzz;
                if (vzNodeValue >= 0.0f) {
                    int vzNode = (int) (vzNodeValue + 0.5f);
                    vzx = cpuNode(interpX, vzNode, nodeLimit) - cx;
                    vzy = cpuNode(interpY, vzNode, nodeLimit) - cy;
                    vzz = cpuNode(interpZ, vzNode, nodeLimit) - cz;
                } else {
                    vzx = bx * crossThicknessScale;
                    vzy = by * crossThicknessScale;
                    vzz = bz * crossThicknessScale;
                }

                float wx = flex.vWeightX[i];
                float wy = flex.vWeightY[i];
                float wz = flex.vWeightZ[i];
                px = cx + vxx * wx + vyx * wy + vzx * wz;
                py = cy + vxy * wx + vyy * wy + vzy * wz;
                pz = cz + vxz * wx + vyz * wy + vzz * wz;
                float nwx = flex.vNormWeightX[i];
                float nwy = flex.vNormWeightY[i];
                float nwz = flex.vNormWeightZ[i];
                float rnx = vxx * nwx + vyx * nwy + vzx * nwz;
                float rny = vxy * nwx + vyy * nwy + vzy * nwz;
                float rnz = vxz * nwx + vyz * nwy + vzz * nwz;
                float normalLengthSquared = rnx * rnx + rny * rny + rnz * rnz;
                if (normalLengthSquared > 1.0e-10f) {
                    float invNormal = 1.0f / (float) Math.sqrt(normalLengthSquared);
                    nx = rnx * invNormal;
                    ny = rny * invNormal;
                    nz = rnz * invNormal;
                } else {
                    float vxLengthSquared = vxx * vxx + vxy * vxy + vxz * vxz;
                    float vyLengthSquared = vyx * vyx + vyy * vyy + vyz * vyz;
                    float sx;
                    float sy;
                    float sz;
                    float survivingLengthSquared;
                    if (vxLengthSquared >= vyLengthSquared) {
                        sx = vxx;
                        sy = vxy;
                        sz = vxz;
                        survivingLengthSquared = vxLengthSquared;
                    } else {
                        sx = vyx;
                        sy = vyy;
                        sz = vyz;
                        survivingLengthSquared = vyLengthSquared;
                    }
                    if (survivingLengthSquared > 1.0e-10f) {
                        float invSurviving = 1.0f / (float) Math.sqrt(survivingLengthSquared);
                        nx = sx * invSurviving;
                        ny = sy * invSurviving;
                        nz = sz * invSurviving;
                    } else {
                        nx = 0.0f;
                        ny = 1.0f;
                        nz = 0.0f;
                    }
                }
            } else {
                float auxX = streamDeform ? flex.vRestCrossLength[i] : flex.skinnedPosX[i];
                float auxY = streamDeform ? 0.0f : flex.skinnedPosY[i];
                float auxZ = streamDeform ? 0.0f : flex.skinnedPosZ[i];
                px = cx + auxX;
                py = cy + auxY;
                pz = cz + auxZ;
                float nwx = flex.vNormWeightX[i];
                float nwy = flex.vNormWeightY[i];
                float nwz = flex.vNormWeightZ[i];
                float normalLengthSquared = nwx * nwx + nwy * nwy + nwz * nwz;
                if (normalLengthSquared > 1.0e-10f) {
                    float invNormal = 1.0f / (float) Math.sqrt(normalLengthSquared);
                    nx = nwx * invNormal;
                    ny = nwy * invNormal;
                    nz = nwz * invNormal;
                } else {
                    nx = 0.0f;
                    ny = 1.0f;
                    nz = 0.0f;
                }
            }

            out.put(px);
            out.put(py);
            out.put(pz);
            out.put(nx);
            out.put(ny);
            out.put(nz);
        }

        out.flip();
        int previousBuffer = GL11.glGetInteger(GL15.GL_ARRAY_BUFFER_BINDING);
        GL15.glBindBuffer(GL15.GL_ARRAY_BUFFER, customPosNormVbo);
        GL15.glBufferSubData(GL15.GL_ARRAY_BUFFER, 0L, cpuPosNormData);
        GL15.glBindBuffer(GL15.GL_ARRAY_BUFFER, previousBuffer);
    }

    private static float cpuNode(float[] positions, int node, int limit) {
        return node >= 0 && node < limit ? positions[node] : 0.0f;
    }

    private void ensureNodeCapacity(int activeNodes) {
        if (activeNodes <= maxNodeCount) {
            return;
        }

        int limit = Math.min(Integer.MAX_VALUE / 16, GL11.glGetInteger(GL31.GL_MAX_TEXTURE_BUFFER_SIZE));
        if (activeNodes > limit) {
            throw new IllegalStateException("Vehicle node count exceeds GPU texture-buffer capacity");
        }
        int newCapacity = Math.min(limit, Math.max(activeNodes, maxNodeCount * 2));
        ByteBuffer replacement = MemoryUtil.memAlloc(newCapacity * 16);
        MemoryUtil.memFree(nodeUploadBuffer);
        nodeUploadBuffer = replacement;
        maxNodeCount = newCapacity;
    }

    private void uploadNodes(float[] interpX, float[] interpY, float[] interpZ, int activeNodes) {
        nodeUploadBuffer.clear();
        for (int i = 0; i < activeNodes; i++) {
            nodeUploadBuffer.putFloat(interpX[i]);
            nodeUploadBuffer.putFloat(interpY[i]);
            nodeUploadBuffer.putFloat(interpZ[i]);
            nodeUploadBuffer.putFloat(0.0f);
        }
        nodeUploadBuffer.flip();

        GL15.glBindBuffer(GL31.GL_TEXTURE_BUFFER, nodeBuffer);
        GL15.glBufferData(GL31.GL_TEXTURE_BUFFER, (long) maxNodeCount * 16, GL15.GL_STREAM_DRAW);
        GL15.glBufferSubData(GL31.GL_TEXTURE_BUFFER, 0, nodeUploadBuffer);
        GL15.glBindBuffer(GL31.GL_TEXTURE_BUFFER, 0);
    }

    private void ensureDirectNodeCapacity(int activeNodes) {
        int neededRows = directNodeTextureHeight(activeNodes);
        if (neededRows <= nodeTexture2DHeight) {
            return;
        }
        int maxTextureSize = GL11.glGetInteger(GL11.GL_MAX_TEXTURE_SIZE);
        if (neededRows > maxTextureSize) {
            throw new IllegalStateException("Vehicle node count exceeds GPU 2D texture capacity");
        }
        int newRows = Math.min(maxTextureSize, Math.max(neededRows, nodeTexture2DHeight * 2));
        int newBytes = Math.multiplyExact(Math.multiplyExact(DIRECT_NODE_TEXTURE_WIDTH, newRows), 16);
        ByteBuffer replacement = MemoryUtil.memAlloc(newBytes);
        MemoryUtil.memFree(nodeUploadBuffer);
        nodeUploadBuffer = replacement;
        nodeTexture2DHeight = newRows;
        maxNodeCount = Math.multiplyExact(DIRECT_NODE_TEXTURE_WIDTH, newRows);

        int previousTex2D = GL11.glGetInteger(GL11.GL_TEXTURE_BINDING_2D);
        try {
            GL11.glBindTexture(GL11.GL_TEXTURE_2D, nodeTexture2D);
            GL11.glTexImage2D(GL11.GL_TEXTURE_2D, 0, GL30.GL_RGBA32F,
                    DIRECT_NODE_TEXTURE_WIDTH, newRows, 0, GL11.GL_RGBA, GL11.GL_FLOAT, (ByteBuffer) null);
        } finally {
            GL11.glBindTexture(GL11.GL_TEXTURE_2D, previousTex2D);
        }
    }

    private void uploadNodes2D(float[] interpX, float[] interpY, float[] interpZ, int activeNodes) {
        int rows = directNodeTextureHeight(activeNodes);
        int paddedTexels = Math.multiplyExact(rows, DIRECT_NODE_TEXTURE_WIDTH);
        nodeUploadBuffer.clear();
        for (int i = 0; i < activeNodes; i++) {
            nodeUploadBuffer.putFloat(interpX[i]);
            nodeUploadBuffer.putFloat(interpY[i]);
            nodeUploadBuffer.putFloat(interpZ[i]);
            nodeUploadBuffer.putFloat(0.0f);
        }
        for (int i = activeNodes; i < paddedTexels; i++) {
            nodeUploadBuffer.putFloat(0.0f);
            nodeUploadBuffer.putFloat(0.0f);
            nodeUploadBuffer.putFloat(0.0f);
            nodeUploadBuffer.putFloat(0.0f);
        }
        nodeUploadBuffer.flip();

        int previousTex2D = GL11.glGetInteger(GL11.GL_TEXTURE_BINDING_2D);
        int previousUnpackPbo = GL11.glGetInteger(GL21.GL_PIXEL_UNPACK_BUFFER_BINDING);
        int previousAlignment = GL11.glGetInteger(GL11.GL_UNPACK_ALIGNMENT);
        int previousRowLength = GL11.glGetInteger(GL11.GL_UNPACK_ROW_LENGTH);
        int previousSkipRows = GL11.glGetInteger(GL11.GL_UNPACK_SKIP_ROWS);
        int previousSkipPixels = GL11.glGetInteger(GL11.GL_UNPACK_SKIP_PIXELS);
        try {
            if (previousUnpackPbo != 0) {
                GL15.glBindBuffer(GL21.GL_PIXEL_UNPACK_BUFFER, 0);
            }
            GL11.glPixelStorei(GL11.GL_UNPACK_ALIGNMENT, 4);
            GL11.glPixelStorei(GL11.GL_UNPACK_ROW_LENGTH, 0);
            GL11.glPixelStorei(GL11.GL_UNPACK_SKIP_ROWS, 0);
            GL11.glPixelStorei(GL11.GL_UNPACK_SKIP_PIXELS, 0);
            GL11.glBindTexture(GL11.GL_TEXTURE_2D, nodeTexture2D);
            GL11.glTexSubImage2D(GL11.GL_TEXTURE_2D, 0, 0, 0,
                    DIRECT_NODE_TEXTURE_WIDTH, rows, GL11.GL_RGBA, GL11.GL_FLOAT, nodeUploadBuffer);
        } finally {
            GL11.glBindTexture(GL11.GL_TEXTURE_2D, previousTex2D);
            GL11.glPixelStorei(GL11.GL_UNPACK_ALIGNMENT, previousAlignment);
            GL11.glPixelStorei(GL11.GL_UNPACK_ROW_LENGTH, previousRowLength);
            GL11.glPixelStorei(GL11.GL_UNPACK_SKIP_ROWS, previousSkipRows);
            GL11.glPixelStorei(GL11.GL_UNPACK_SKIP_PIXELS, previousSkipPixels);
            if (previousUnpackPbo != 0) {
                GL15.glBindBuffer(GL21.GL_PIXEL_UNPACK_BUFFER, previousUnpackPbo);
            }
        }
    }

    private static boolean feedbackInUse() {
        // Only transform_feedback2 and later expose the active flag.
        var caps = GL.getCapabilities();
        return (caps.OpenGL40 || caps.GL_ARB_transform_feedback2)
                && GL11.glGetBoolean(GL40.GL_TRANSFORM_FEEDBACK_BUFFER_ACTIVE);
    }

    private void runTransformFeedback() {
        int previousProgram = GL11.glGetInteger(GL20.GL_CURRENT_PROGRAM);
        int previousVao = GL11.glGetInteger(GL30.GL_VERTEX_ARRAY_BINDING);
        int previousActiveTexture = GL11.glGetInteger(GL13.GL_ACTIVE_TEXTURE);
        int previousTransformFeedbackBuffer = GL30.glGetIntegeri(
                GL30.GL_TRANSFORM_FEEDBACK_BUFFER_BINDING, 0
        );
        int genericFeedback = GL11.glGetInteger(GL30.GL_TRANSFORM_FEEDBACK_BUFFER_BINDING);
        long start = GL32.glGetInteger64i(GL30.GL_TRANSFORM_FEEDBACK_BUFFER_START, 0);
        long size = GL32.glGetInteger64i(GL30.GL_TRANSFORM_FEEDBACK_BUFFER_SIZE, 0);
        boolean rasterizerDiscardWasEnabled = GL11.glIsEnabled(GL30.GL_RASTERIZER_DISCARD);
        int previousNodeTextureBinding = -1;

        try {
            GL13.glActiveTexture(GL13.GL_TEXTURE0 + TEXTURE_UNIT_NODES);
            previousNodeTextureBinding = GL11.glGetInteger(GL31.GL_TEXTURE_BINDING_BUFFER);
            GL11.glBindTexture(GL31.GL_TEXTURE_BUFFER, nodeTexture);

            GL20.glUseProgram(transformProgramId);
            GL30.glBindVertexArray(transformVao);
            GL30.glBindBufferBase(GL30.GL_TRANSFORM_FEEDBACK_BUFFER, 0, customPosNormVbo);
            GL11.glEnable(GL30.GL_RASTERIZER_DISCARD);
            GL30.glBeginTransformFeedback(GL11.GL_POINTS);
            try {
                GL11.glDrawArrays(GL11.GL_POINTS, 0, totalVertices);
            } finally {
                GL30.glEndTransformFeedback();
            }
        } finally {
            if (!rasterizerDiscardWasEnabled) {
                GL11.glDisable(GL30.GL_RASTERIZER_DISCARD);
            }
            if (previousTransformFeedbackBuffer != 0 && size > 0) {
                GL30.glBindBufferRange(GL30.GL_TRANSFORM_FEEDBACK_BUFFER, 0, previousTransformFeedbackBuffer, start, size);
            } else {
                GL30.glBindBufferBase(GL30.GL_TRANSFORM_FEEDBACK_BUFFER, 0, previousTransformFeedbackBuffer);
            }
            GL15.glBindBuffer(GL30.GL_TRANSFORM_FEEDBACK_BUFFER, genericFeedback);
            GL30.glBindVertexArray(previousVao);
            GL20.glUseProgram(previousProgram);

            if (previousNodeTextureBinding != -1) {
                GL13.glActiveTexture(GL13.GL_TEXTURE0 + TEXTURE_UNIT_NODES);
                GL11.glBindTexture(GL31.GL_TEXTURE_BUFFER, previousNodeTextureBinding);
            }
            GL13.glActiveTexture(previousActiveTexture);
        }
    }

    /**
     * Draws the latest skinned output. Keeping the raw OpenGL vertex attribute
     * operation here gives a future non-OpenGL backend a single replacement
     * boundary instead of leaking GL details into the entity renderer.
     */
    public void draw(Matrix4f modelView, Matrix4f projection, ShaderProgram shader, int packedLight) {
        RenderSystem.assertOnRenderThread();
        if (!hasValidOutput()) {
            return;
        }
        if (mode == Mode.DIRECT_DRAW) {
            float[] color = RenderSystem.getShaderColor();
            drawDirect(0, totalIndexCount, RenderSystem.getShaderTexture(0),
                    color[0], color[1], color[2], color[3], 0.1f, modelView, projection, packedLight);
            return;
        }

        mcVbo.bind();
        try {
            int blockLight = packedLight & 0xFFFF;
            int skyLight = packedLight >>> 16 & 0xFFFF;
            GL30.glVertexAttribI2i(lightAttributeIndex, blockLight, skyLight);
            mcVbo.draw(modelView, projection, shader);
        } finally {
            VertexBuffer.unbind();
        }
    }

    /**
     * Draws one sub-mesh range with its material's diffuse texture through the
     * vanilla Minecraft entity cutout shader. Replicates {@code mcVbo.draw}'s
     * uniform setup and shader bind, then issues a {@code glDrawElements} over
     * the range's byte-sliced index offset. The range is validated defensively;
     * invalid ranges are skipped rather than drawn.
     *
     * <p>This deliberately uses the standard vanilla entity-shader conventions
     * (no custom uniforms or samplers) so Iris and other shader pipelines can
     * substitute and manage the entity shader in both the normal and shadow
     * passes. The diffuse texture is bound as vanilla {@code Sampler0} through
     * {@link RenderSystem#setShaderTexture(int, int)}, and the material's RGBA
     * factor is applied as the shader's {@code ColorModulator} through
     * {@link RenderSystem#setShaderColor(float, float, float, float)} before the
     * uniform set is initialised. Both are read back and restored afterwards, so
     * this draw never leaks a per-material colour or texture into the next draw.
     *
     * <p>The caller must have the overlay and lightmap textures bound as vanilla
     * {@code Sampler1}/{@code Sampler2} (e.g. via
     * {@link net.minecraft.client.render.OverlayTexture} {@code setupOverlayColor}
     * and {@code LightmapTextureManager#enable}), exactly as the vanilla entity
     * cutout render layer does. {@code ShaderProgram#bind()} assigns each sampler
     * its actual GL unit from the loaded sampler list and binds the tracked
     * texture there; {@code unbind()} restores the post-draw state, leaving the
     * same GL state as {@code mcVbo.draw} does.
     */
    public void drawRange(SubMeshRange range, int diffuseTextureId, MaterialRenderPlan plan,
                          Matrix4f modelView, Matrix4f projection, ShaderProgram shader, int packedLight) {
        RenderSystem.assertOnRenderThread();
        if (!hasValidOutput() || shader == null || range == null) {
            return;
        }
        if (range.indexCount <= 0 || range.combinedStartIndex < 0
                || (long) range.combinedStartIndex + range.indexCount > totalIndexCount) {
            return; // defensive: never draw an out-of-range slice
        }
        if (mode == Mode.DIRECT_DRAW) {
            RgbaColor factor = plan.colorFactor();
            float alphaCutoff = plan.mode() == MaterialRenderPlan.RenderMode.TRANSLUCENT ? 0.0f : 0.1f;
            drawDirect(range.combinedStartIndex, range.indexCount, diffuseTextureId,
                    factor.r(), factor.g(), factor.b(), factor.a(), alphaCutoff, modelView, projection, packedLight);
            return;
        }

        mcVbo.bind();
        try {
            int blockLight = packedLight & 0xFFFF;
            int skyLight = packedLight >>> 16 & 0xFFFF;
            GL30.glVertexAttribI2i(lightAttributeIndex, blockLight, skyLight);

            float[] previousColor = RenderSystem.getShaderColor();
            float prevR = previousColor[0], prevG = previousColor[1];
            float prevB = previousColor[2], prevA = previousColor[3];
            int previousTexture0 = RenderSystem.getShaderTexture(0);
            RgbaColor factor = plan.colorFactor();

            try {
                RenderSystem.setShaderTexture(0, diffuseTextureId);
                RenderSystem.setShaderColor(factor.r(), factor.g(), factor.b(), factor.a());
                shader.initializeUniforms(VertexFormat.DrawMode.TRIANGLES, modelView, projection,
                        MinecraftClient.getInstance().getWindow());
                boolean bound = false;
                try {
                    shader.bind();
                    bound = true;
                    long byteOffset = (long) range.combinedStartIndex * indexSizeBytes;
                    GL11.glDrawElements(VertexFormat.DrawMode.TRIANGLES.glMode,
                            range.indexCount, indexType.glType, byteOffset);
                } finally {
                    if (bound) {
                        shader.unbind(); // also runs if the draw throws
                    }
                }
            } finally {
                RenderSystem.setShaderColor(prevR, prevG, prevB, prevA);
                RenderSystem.setShaderTexture(0, previousTexture0);
            }
        } finally {
            VertexBuffer.unbind();
        }
    }

    private void drawDirect(
            int startIndex,
            int indexCount,
            int diffuseTextureId,
            float r,
            float g,
            float b,
            float a,
            float alphaCutoff,
            Matrix4f modelView,
            Matrix4f projection,
            int packedLight
    ) {
        int previousProgram = GL11.glGetInteger(GL20.GL_CURRENT_PROGRAM);
        int previousVao = GL11.glGetInteger(GL30.GL_VERTEX_ARRAY_BINDING);
        int previousActiveTexture = GL11.glGetInteger(GL13.GL_ACTIVE_TEXTURE);
        int[] previousTex2D = {-1, -1, -1};
        int lightmapTextureId = RenderSystem.getShaderTexture(2);
        int blockLight = packedLight & 0xFFFF;
        int skyLight = (packedLight >>> 16) & 0xFFFF;
        float lightU = Math.min(15.5f / 16.0f, Math.max(0.5f / 16.0f, (blockLight + 8.0f) / 256.0f));
        float lightV = Math.min(15.5f / 16.0f, Math.max(0.5f / 16.0f, (skyLight + 8.0f) / 256.0f));

        try {
            GL20.glUseProgram(directProgramId);
            GL20.glUniformMatrix4fv(directModelViewLoc, false, modelView.get(matrixScratch));
            GL20.glUniformMatrix4fv(directProjLoc, false, projection.get(matrixScratch));
            GL20.glUniform4f(directColorLoc, r, g, b, a);
            GL20.glUniform2f(directLightUvLoc, lightU, lightV);
            GL20.glUniform1f(directAlphaCutoffLoc, alphaCutoff);

            bindDirectTexture2D(DIRECT_UNIT_DIFFUSE, diffuseTextureId, previousTex2D);
            bindDirectTexture2D(DIRECT_UNIT_LIGHTMAP, lightmapTextureId, previousTex2D);
            bindDirectTexture2D(DIRECT_UNIT_NODES, nodeTexture2D, previousTex2D);

            GL30.glBindVertexArray(directVao);
            long byteOffset = (long) startIndex * indexSizeBytes;
            GL11.glDrawElements(VertexFormat.DrawMode.TRIANGLES.glMode, indexCount, indexType.glType, byteOffset);
        } finally {
            GL30.glBindVertexArray(previousVao);
            GL20.glUseProgram(previousProgram);
            for (int unit = 0; unit < previousTex2D.length; unit++) {
                if (previousTex2D[unit] == -1) continue;
                GL13.glActiveTexture(GL13.GL_TEXTURE0 + unit);
                GL11.glBindTexture(GL11.GL_TEXTURE_2D, previousTex2D[unit]);
            }
            GL13.glActiveTexture(previousActiveTexture);
        }
    }

    private static void bindDirectTexture2D(int unit, int textureId, int[] previousBindings) {
        GL13.glActiveTexture(GL13.GL_TEXTURE0 + unit);
        previousBindings[unit] = GL11.glGetInteger(GL11.GL_TEXTURE_BINDING_2D);
        GL11.glBindTexture(GL11.GL_TEXTURE_2D, textureId);
    }

    public void free() {
        if (!RenderSystem.isOnRenderThread()) {
            RenderSystem.recordRenderCall(this::free);
            return;
        }
        if (state == State.CLOSED) {
            return;
        }
        state = State.CLOSED;
        hasValidOutput = false;
        releaseGlResources();
    }

    private void releaseGlResources() {
        if (transformProgramId != -1) {
            GL20.glDeleteProgram(transformProgramId);
            transformProgramId = -1;
        }
        if (transformVao != -1) {
            GL30.glDeleteVertexArrays(transformVao);
            transformVao = -1;
        }
        if (directProgramId != -1) {
            GL20.glDeleteProgram(directProgramId);
            directProgramId = -1;
        }
        if (directVao != -1) {
            GL30.glDeleteVertexArrays(directVao);
            directVao = -1;
        }
        if (directEbo != -1) {
            GL15.glDeleteBuffers(directEbo);
            directEbo = -1;
        }
        if (nodeTexture2D != -1) {
            GL11.glDeleteTextures(nodeTexture2D);
            nodeTexture2D = -1;
        }
        nodeTexture2DHeight = 0;

        if (rigVbo != -1) {
            GL15.glDeleteBuffers(rigVbo);
            rigVbo = -1;
        }

        if (nodeTexture != -1) {
            GL11.glDeleteTextures(nodeTexture);
            nodeTexture = -1;
        }
        if (nodeBuffer != -1) {
            GL15.glDeleteBuffers(nodeBuffer);
            nodeBuffer = -1;
        }
        if (customPosNormVbo != -1) {
            GL15.glDeleteBuffers(customPosNormVbo);
            customPosNormVbo = -1;
        }
        if (mcVbo != null) {
            mcVbo.close();
            mcVbo = null;
        }
        if (nodeUploadBuffer != null) {
            MemoryUtil.memFree(nodeUploadBuffer);
            nodeUploadBuffer = null;
        }
        if (cpuPosNormData != null) {
            MemoryUtil.memFree(cpuPosNormData);
            cpuPosNormData = null;
            cpuPosNormBuffer = null;
        }
        cpuFlex = null;
    }
}
