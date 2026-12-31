package me.mzy.tawami.visuals.render;

import org.lwjgl.opengl.GL11;
import org.lwjgl.opengl.GL20;
import org.lwjgl.opengl.GL30;

import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;

/**
 * Compiles GPU skinning shader programs:
 * <ul>
 *   <li>{@link #compile(String)}: OpenGL 3.2 vertex program used with Transform Feedback.</li>
 *   <li>{@link #compileGraphicsProgram(String, String)}: OpenGL 3.1+ vertex+fragment program
 *       used for single-pass direct GPU skinning when Transform Feedback is unavailable.</li>
 * </ul>
 * Both resolve {@code // @include <file>} directives from {@code /assets/tawami/shaders/}
 * so the two paths share a single GLSL skinning implementation.
 */
public final class TransformFeedbackShaderLoader {

    private static final String SHADER_ROOT = "/assets/tawami/shaders/";
    private static final String INCLUDE_PREFIX = "// @include ";

    private TransformFeedbackShaderLoader() {
    }

    public static String resolveIncludes(String shaderSource) {
        StringBuilder out = new StringBuilder(shaderSource.length() + 1024);
        String[] lines = shaderSource.split("\r?\n", -1);
        for (int i = 0; i < lines.length; i++) {
            String line = lines[i];
            String trimmed = line.trim();
            if (trimmed.startsWith(INCLUDE_PREFIX)) {
                String includeName = trimmed.substring(INCLUDE_PREFIX.length()).trim();
                out.append(loadShaderInclude(includeName));
            } else {
                out.append(line);
            }
            if (i + 1 < lines.length) {
                out.append('\n');
            }
        }
        return out.toString();
    }

    private static String loadShaderInclude(String includeName) {
        String path = SHADER_ROOT + includeName;
        try (InputStream stream = TransformFeedbackShaderLoader.class.getResourceAsStream(path)) {
            if (stream == null) {
                throw new IllegalStateException("Missing shader include resource " + path);
            }
            return new String(stream.readAllBytes(), StandardCharsets.UTF_8);
        } catch (IOException e) {
            throw new IllegalStateException("Failed to read shader include " + path, e);
        }
    }

    public static int compile(String shaderSource) {
        return compile(shaderSource, SkinningVertexLayout.TRANSFORM_OUTPUT);
    }

    public static int compile(String shaderSource, SkinningVertexLayout outputLayout) {
        int shaderId = GL20.glCreateShader(GL20.GL_VERTEX_SHADER);
        int programId = 0;

        try {
            GL20.glShaderSource(shaderId, resolveIncludes(shaderSource));
            GL20.glCompileShader(shaderId);

            if (GL20.glGetShaderi(shaderId, GL20.GL_COMPILE_STATUS) == GL11.GL_FALSE) {
                throw new IllegalStateException("GPU skinning shader compilation failed:\n"
                        + GL20.glGetShaderInfoLog(shaderId));
            }

            programId = GL20.glCreateProgram();
            GL20.glAttachShader(programId, shaderId);
            GL30.glTransformFeedbackVaryings(
                    programId,
                    outputLayout.attributeNames(),
                    GL30.GL_INTERLEAVED_ATTRIBS
            );
            GL20.glLinkProgram(programId);

            if (GL20.glGetProgrami(programId, GL20.GL_LINK_STATUS) == GL11.GL_FALSE) {
                throw new IllegalStateException("GPU skinning program link failed:\n"
                        + GL20.glGetProgramInfoLog(programId));
            }

            return programId;
        } catch (RuntimeException exception) {
            if (programId != 0) {
                GL20.glDeleteProgram(programId);
            }
            throw exception;
        } finally {
            GL20.glDeleteShader(shaderId);
        }
    }

    public static int compileGraphicsProgram(String vertexSource, String fragmentSource) {
        int vertexShaderId = GL20.glCreateShader(GL20.GL_VERTEX_SHADER);
        int fragmentShaderId = GL20.glCreateShader(GL20.GL_FRAGMENT_SHADER);
        int programId = 0;

        try {
            GL20.glShaderSource(vertexShaderId, resolveIncludes(vertexSource));
            GL20.glCompileShader(vertexShaderId);
            if (GL20.glGetShaderi(vertexShaderId, GL20.GL_COMPILE_STATUS) == GL11.GL_FALSE) {
                throw new IllegalStateException("Direct GPU skinning vertex shader compilation failed:\n"
                        + GL20.glGetShaderInfoLog(vertexShaderId));
            }

            GL20.glShaderSource(fragmentShaderId, resolveIncludes(fragmentSource));
            GL20.glCompileShader(fragmentShaderId);
            if (GL20.glGetShaderi(fragmentShaderId, GL20.GL_COMPILE_STATUS) == GL11.GL_FALSE) {
                throw new IllegalStateException("Direct GPU skinning fragment shader compilation failed:\n"
                        + GL20.glGetShaderInfoLog(fragmentShaderId));
            }

            programId = GL20.glCreateProgram();
            GL20.glAttachShader(programId, vertexShaderId);
            GL20.glAttachShader(programId, fragmentShaderId);
            GL30.glBindFragDataLocation(programId, 0, "fragColor");
            GL20.glLinkProgram(programId);

            if (GL20.glGetProgrami(programId, GL20.GL_LINK_STATUS) == GL11.GL_FALSE) {
                throw new IllegalStateException("Direct GPU skinning program link failed:\n"
                        + GL20.glGetProgramInfoLog(programId));
            }

            return programId;
        } catch (RuntimeException exception) {
            if (programId != 0) {
                GL20.glDeleteProgram(programId);
            }
            throw exception;
        } finally {
            GL20.glDeleteShader(vertexShaderId);
            GL20.glDeleteShader(fragmentShaderId);
        }
    }
}
