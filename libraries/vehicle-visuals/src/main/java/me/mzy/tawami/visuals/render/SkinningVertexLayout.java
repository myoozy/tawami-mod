package me.mzy.tawami.visuals.render;

import org.lwjgl.opengl.GL11;
import org.lwjgl.opengl.GL20;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;

/**
 * Declarative vertex buffer layout for GPU soft-body skinning.
 *
 * <p>Computes attribute byte offsets and total stride from a single ordered
 * specification so VBO packing, VAO attribute pointers, and Transform Feedback
 * varyings cannot drift out of sync.</p>
 */
public final class SkinningVertexLayout {

    public static final String ATTR_RIG_WEIGHTS = "aRigWeights";
    public static final String ATTR_RIG_NORMALS = "aRigNormals";
    public static final String ATTR_RIG_OFFSETS = "aRigOffsets";
    public static final String ATTR_RIG_VZ = "aRigVz";
    public static final String ATTR_UV0 = "aUv0";
    public static final String VARYING_POSITION = "tfPosition";
    public static final String VARYING_NORMAL = "tfNormal";

    /** Per-vertex rig stream shared by Transform Feedback and direct-draw paths. */
    public static final SkinningVertexLayout RIG_INPUT = builder()
            .floatVec(ATTR_RIG_WEIGHTS, 4)
            .floatVec(ATTR_RIG_NORMALS, 4)
            .floatVec(ATTR_RIG_OFFSETS, 4)
            .floatVec(ATTR_RIG_VZ, 1)
            .build();

    /** Per-vertex static UV0 stream shared by Transform Feedback and direct-draw paths. */
    public static final SkinningVertexLayout STATIC_UV = builder()
            .floatVec(ATTR_UV0, 2)
            .build();

    /** Interleaved Transform Feedback output buffer layout (skinned position + normal). */
    public static final SkinningVertexLayout TRANSFORM_OUTPUT = builder()
            .floatVec(VARYING_POSITION, 3)
            .floatVec(VARYING_NORMAL, 3)
            .build();

    public record Attribute(
            String name,
            int components,
            int glType,
            boolean normalized,
            int offsetBytes,
            int byteSize
    ) {}

    private final List<Attribute> attributes;
    private final Map<String, Attribute> byName;
    private final int strideBytes;

    private SkinningVertexLayout(List<Attribute> attributes, int strideBytes) {
        this.attributes = List.copyOf(attributes);
        Map<String, Attribute> lookup = new HashMap<>(attributes.size() * 2);
        for (Attribute attr : this.attributes) {
            lookup.put(attr.name(), attr);
        }
        this.byName = Map.copyOf(lookup);
        this.strideBytes = strideBytes;
    }

    public static Builder builder() {
        return new Builder();
    }

    public List<Attribute> attributes() {
        return attributes;
    }

    public int strideBytes() {
        return strideBytes;
    }

    public Attribute attribute(String name) {
        Attribute attr = byName.get(name);
        if (attr == null) {
            throw new IllegalArgumentException("Unknown vertex layout attribute: " + name);
        }
        return attr;
    }

    public String[] attributeNames() {
        String[] names = new String[attributes.size()];
        for (int i = 0; i < attributes.size(); i++) {
            names[i] = attributes.get(i).name();
        }
        return names;
    }

    public int bufferSizeBytesExact(int vertexCount) {
        if (vertexCount < 0) {
            throw new IllegalArgumentException("Negative vertex count: " + vertexCount);
        }
        return Math.multiplyExact(vertexCount, strideBytes);
    }

    public long bufferSizeBytesLong(int vertexCount) {
        if (vertexCount < 0) {
            throw new IllegalArgumentException("Negative vertex count: " + vertexCount);
        }
        return (long) vertexCount * strideBytes;
    }

    /**
     * Binds every attribute in this layout to its named vertex attribute
     * location in {@code programId}, assuming the target VAO and VBO are
     * currently bound.
     */
    public void bindAllToProgram(int programId) {
        for (Attribute attr : attributes) {
            int location = GL20.glGetAttribLocation(programId, attr.name());
            if (location < 0) {
                throw new IllegalStateException("Missing GPU skinning vertex attribute " + attr.name());
            }
            bindAttribute(location, attr);
        }
    }

    /**
     * Binds a single named attribute from this layout to {@code location},
     * assuming the target VAO and VBO are currently bound.
     */
    public void bindAttribute(int location, String name) {
        bindAttribute(location, attribute(name));
    }

    private void bindAttribute(int location, Attribute attr) {
        GL20.glEnableVertexAttribArray(location);
        GL20.glVertexAttribPointer(
                location,
                attr.components(),
                attr.glType(),
                attr.normalized(),
                strideBytes,
                attr.offsetBytes()
        );
    }

    static int glTypeByteSize(int glType) {
        return switch (glType) {
            case GL11.GL_BYTE, GL11.GL_UNSIGNED_BYTE -> Byte.BYTES;
            case GL11.GL_SHORT, GL11.GL_UNSIGNED_SHORT -> Short.BYTES;
            case GL11.GL_INT, GL11.GL_UNSIGNED_INT -> Integer.BYTES;
            case GL11.GL_FLOAT -> Float.BYTES;
            default -> throw new IllegalArgumentException("Unsupported GL attribute type: " + glType);
        };
    }

    public static final class Builder {
        private final List<Attribute> attributes = new ArrayList<>();
        private final Map<String, Boolean> seenNames = new HashMap<>();
        private int currentOffset;

        private Builder() {}

        public Builder floatVec(String name, int components) {
            return add(name, components, GL11.GL_FLOAT, false);
        }

        public Builder add(String name, int components, int glType, boolean normalized) {
            Objects.requireNonNull(name, "Attribute name must not be null");
            if (name.isEmpty()) {
                throw new IllegalArgumentException("Attribute name must not be empty");
            }
            if (components < 1 || components > 4) {
                throw new IllegalArgumentException("Attribute components must be in [1, 4], got " + components);
            }
            if (seenNames.putIfAbsent(name, Boolean.TRUE) != null) {
                throw new IllegalArgumentException("Duplicate attribute name: " + name);
            }
            int byteSize = Math.multiplyExact(components, glTypeByteSize(glType));
            int nextOffset = Math.addExact(currentOffset, byteSize);
            attributes.add(new Attribute(name, components, glType, normalized, currentOffset, byteSize));
            currentOffset = nextOffset;
            return this;
        }

        public SkinningVertexLayout build() {
            if (attributes.isEmpty()) {
                throw new IllegalStateException("SkinningVertexLayout must contain at least one attribute");
            }
            return new SkinningVertexLayout(attributes, currentOffset);
        }
    }
}
