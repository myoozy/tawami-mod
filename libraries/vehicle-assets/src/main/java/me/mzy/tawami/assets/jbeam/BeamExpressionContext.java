package me.mzy.tawami.assets.jbeam;

import java.util.Map;

/**
 * Typed resolver used by {@link JBeamExpressionEvaluator} to look up variables
 * during expression evaluation.
 *
 * <p>Values returned are the evaluator's value model: {@code Double} for numbers,
 * {@code String}, {@code Boolean}, {@code null} for {@code nil}. Dotted names
 * (e.g. {@code components.foo.bar} for {@code $components.foo.bar}) are resolved
 * against the context's root object when available; the legacy flat
 * {@code Map<String,Double>} path only knows plain (non-dotted) variable names
 * and yields {@code nil} for anything unknown.
 */
public interface BeamExpressionContext {

    /**
     * Resolve a variable by its name without the leading {@code '$'}.
     * The name may contain dots for component-style access
     * ({@code "components.wheelsR.duallyR"}).
     *
     * @return the value, or {@code null} for {@code nil} (undefined variable)
     */
    Object get(String name);

    /** Wrap a flat variable map (jbeam {@code variables} defaults). Dotted names resolve to nil. */
    static BeamExpressionContext ofVariables(Map<String, Double> vars) {
        return new FlatContext(vars);
    }

    /** Wrap flat numeric variables plus a root object for dotted access. Dotted paths are
     * resolved by walking nested {@code Map<String,Object>} values; if the walk fails,
     * the full dotted name is looked up in the flat map; otherwise nil.
     */
    static BeamExpressionContext of(Map<String, Double> vars, Map<String, Object> root) {
        return new RootedContext(vars, root);
    }

    /** Layer per-slot local variable overrides (e.g. slot {@code variables}) ahead of a base context. */
    static BeamExpressionContext overlay(Map<String, Object> localOverrides, BeamExpressionContext fallback) {
        if (localOverrides == null || localOverrides.isEmpty()) return fallback;
        return new OverlayContext(localOverrides, fallback == null ? FlatContext.EMPTY : fallback);
    }

    /** Empty context: every variable is nil. */
    static BeamExpressionContext empty() {
        return FlatContext.EMPTY;
    }

    final class OverlayContext implements BeamExpressionContext {
        private final Map<String, Object> localOverrides;
        private final BeamExpressionContext fallback;

        OverlayContext(Map<String, Object> localOverrides, BeamExpressionContext fallback) {
            this.localOverrides = localOverrides;
            this.fallback = fallback;
        }

        @Override
        public Object get(String name) {
            if (name == null) return null;
            if (localOverrides.containsKey(name)) return localOverrides.get(name);
            return fallback.get(name);
        }
    }

    final class FlatContext implements BeamExpressionContext {
        static final BeamExpressionContext EMPTY = new FlatContext(Map.of());
        private final Map<String, Double> vars;

        FlatContext(Map<String, Double> vars) {
            this.vars = vars == null ? Map.of() : vars;
        }

        @Override
        public Object get(String name) {
            if (name == null || name.indexOf('.') >= 0) return null; // flat map has no dotted keys
            Double v = vars.get(name);
            return v;
        }
    }

    final class RootedContext implements BeamExpressionContext {
        private static final int MAX_NESTED_EVAL_DEPTH = 4;
        private final Map<String, Double> vars;
        private final Map<String, Object> root;
        private final int depth;

        RootedContext(Map<String, Double> vars, Map<String, Object> root) {
            this(vars, root, 0);
        }

        private RootedContext(Map<String, Double> vars, Map<String, Object> root, int depth) {
            this.vars = vars == null ? Map.of() : vars;
            this.root = root == null ? Map.of() : root;
            this.depth = depth;
        }

        @Override
        @SuppressWarnings("unchecked")
        public Object get(String name) {
            if (name == null) return null;
            Object resolved = null;
            if (name.indexOf('.') >= 0) {
                String[] parts = name.split("\\.");
                Object cur = root.get(parts[0]);
                for (int i = 1; i < parts.length && cur != null; i++) {
                    if (!(cur instanceof Map)) { cur = null; break; }
                    cur = ((Map<String, Object>) cur).get(parts[i]);
                }
                resolved = cur != null ? cur : vars.get(name);
            } else {
                Object direct = root.get(name);
                resolved = direct != null ? direct : vars.get(name);
            }
            if (resolved instanceof String s && s.startsWith("$=") && depth < MAX_NESTED_EVAL_DEPTH) {
                var outcome = JBeamExpressionEvaluator.evaluate(s, new RootedContext(vars, root, depth + 1));
                return outcome.ok() ? outcome.value() : null;
            }
            return resolved;
        }
    }
}
