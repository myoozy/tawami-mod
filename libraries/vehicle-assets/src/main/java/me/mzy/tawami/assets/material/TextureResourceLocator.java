package me.mzy.tawami.assets.material;

import me.mzy.tawami.assets.vehicle.AssetScanner;
import me.mzy.tawami.assets.vehicle.AssetSource;
import me.mzy.tawami.assets.vehicle.NamespaceScan;
import me.mzy.tawami.assets.vehicle.ResolvedEntry;

import java.io.File;
import java.io.FileNotFoundException;
import java.io.IOException;
import java.io.InputStream;
import java.nio.file.DirectoryStream;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Enumeration;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.stream.Stream;
import java.util.zip.ZipEntry;
import java.util.zip.ZipFile;

/**
 * Resolves a logical BeamNG texture path (e.g. {@code /vehicles/foo/foo_d.png})
 * against the ZIP archives and loose folders that {@link MaterialLibrary}
 * indexes, mirroring {@code DaeMeshLoader}'s discovery scope.
 *
 * <p>Resolution rules:
 * <ul>
 *   <li>Leading slashes are stripped and backslashes normalised to forward
 *       slashes, so both {@code /vehicles/...} and {@code vehicles/...} work.</li>
 *   <li>Matching is case-insensitive while retaining the archive's real entry
 *       name for later reads.</li>
 *   <li>Paths covered by a namespace scan use its conflict winner. Registered
 *       containers also provide compatibility lookups for paths outside scans.</li>
 *   <li>A logical {@code *.png} reference falls back to the same-stem
 *       {@code *.dds} entry, because BeamNG material JSON paths usually say
 *       {@code .png} while archives ship {@code .dds}.</li>
 *   <li>A {@code @name} reference is BeamNG's shorthand for a file-name tail, not a
 *       path: {@code "@licenseplate-default"} is shipped as
 *       {@code premade@licenseplate-default.dds}. This is resolved by matching the
 *       name tail, again preferring the built {@code .dds}.</li>
 * </ul>
 *
 * <p><b>Path safety</b>: logical paths are rejected when they contain an empty,
 * {@code .} or {@code ..} segment or a drive-letter {@code :}, so resolution
 * can never escape a registered source. Loose-folder matches are additionally
 * verified to stay inside the registered canonical root. The returned
 * {@link TextureResource} is an opaque handle that callers can only obtain
 * from this class and hand back to {@link #readBytes}; it cannot be forged to
 * point at arbitrary files.
 *
 * <p>No texture bytes are loaded eagerly, and no {@link ZipFile} handle is kept
 * open: ZIP entry names are indexed lazily on first use (the handle is closed
 * immediately after), and {@link #readBytes} re-opens the archive transiently
 * per call. A successful {@link #resolve} returns a stable
 * {@link TextureResource} that can be read later.
 *
 * <p>Sources are reference-counted: {@link #registerSource} may be called once
 * per owning namespace and {@link #unregisterSource} must be called the same
 * number of times. Only the final unregister drops the source and its lazily
 * built ZIP index, so releasing one namespace never disturbs another that
 * shares the same physical source.
 * Resolution hits and misses are cached until the registered source set changes;
 * editing loose files requires releasing and re-registering their source.
 */
final class TextureResourceLocator {

    /** BeamNG's marker for a material-to-texture reference given as a file-name tail. */
    private static final String AT_REFERENCE_PREFIX = "@";
    /** Extensions tried for an {@code @name} reference, the built texture first. */
    private static final String[] AT_REFERENCE_EXTENSIONS = {".dds", ".png", ".jpg", ".jpeg"};

    private static final class Source {
        final File file;
        final boolean zip;
        // Lazy, case-insensitive ZIP entry index: lowercase entry name -> real entry name.
        Map<String, String> zipIndex;
        // Same for a loose folder, but only built when an @name reference needs it.
        Map<String, String> folderIndex;

        Source(File file, boolean zip) {
            this.file = file;
            this.zip = zip;
        }
    }

    private record ScanIndex(List<AssetSource> sources, Map<String, ResolvedEntry> entries) {}

    private final List<Source> sources = new ArrayList<>();
    private final Map<String, Source> byCanonicalPath = new HashMap<>();
    private final Map<String, Integer> refCounts = new HashMap<>();
    private final Map<String, ScanIndex> scans = new HashMap<>();
    // Null values cache misses too: unresolved material paths are requested every frame.
    private final Map<String, TextureResource> resolutions = new HashMap<>();

    void registerScan(NamespaceScan scan) {
        String namespace = scan.namespace();
        unregisterScan(namespace);
        Map<String, ResolvedEntry> entries = new HashMap<>();
        for (ResolvedEntry entry : scan.entries()) {
            entries.put(entry.logicalPath(), entry);
        }
        scans.put(namespace, new ScanIndex(scan.sources(), entries));
        for (AssetSource source : scan.sources()) {
            registerSource(source.file());
        }
        resolutions.clear();
    }

    void unregisterScan(String namespace) {
        ScanIndex scan = scans.remove(namespace);
        if (scan != null) {
            for (AssetSource source : scan.sources()) {
                unregisterSource(source.file());
            }
            resolutions.clear();
        }
    }

    /**
     * Indexes an archive or folder for later lookups, for one owning namespace.
     * Idempotent by canonical path; registering the same path again only bumps
     * its reference count. A {@code .zip} file is treated as a ZIP archive,
     * anything else as a loose folder whose relative layout mirrors the logical
     * {@code vehicles/...} tree.
     */
    void registerSource(File file) {
        if (file == null || !file.exists()) return;
        File canonical;
        try {
            canonical = file.getCanonicalFile();
        } catch (IOException e) {
            // Not resolvable; fail soft and ignore this source.
            return;
        }
        String key = canonical.getPath();
        Integer existing = refCounts.get(key);
        if (existing != null) {
            refCounts.put(key, existing + 1);
            return;
        }
        boolean zip = file.isFile() && file.getName().toLowerCase(Locale.ROOT).endsWith(".zip");
        Source source = new Source(canonical, zip);
        sources.add(source);
        byCanonicalPath.put(key, source);
        refCounts.put(key, 1);
        resolutions.clear();
    }

    /**
     * Releases one owner of a source. Only when the reference count drops to
     * zero is the source dropped and its lazily built ZIP index reclaimed;
     * re-registering later rebuilds the index from the (possibly changed)
     * archive or folder.
     */
    void unregisterSource(File file) {
        if (file == null) return;
        File canonical;
        try {
            canonical = file.getCanonicalFile();
        } catch (IOException e) {
            return;
        }
        String key = canonical.getPath();
        Integer count = refCounts.get(key);
        if (count == null) {
            return;
        }
        if (count > 1) {
            refCounts.put(key, count - 1);
            return;
        }
        refCounts.remove(key);
        Source source = byCanonicalPath.remove(key);
        if (source != null) {
            sources.remove(source);
            resolutions.clear();
        }
    }

    /** Number of distinct registered sources (diagnostic). */
    int getSourceCount() {
        return sources.size();
    }

    /**
     * Resolves a logical texture path to a {@link TextureResource}, or returns
     * null when no indexed source contains it (exact or same-stem {@code .dds}).
     * Returns null for any path that is absolute, drive-styled, or contains a
     * traversal or empty segment.
     */
    TextureResource resolve(String logicalPath) {
        String normalized = normalize(logicalPath);
        if (normalized == null) {
            return null;
        }
        String key = normalized.toLowerCase(Locale.ROOT);
        TextureResource cached = resolutions.get(key);
        if (cached != null || resolutions.containsKey(key)) {
            return cached;
        }
        TextureResource found = lookup(normalized);
        if (found == null && key.endsWith(".png")) {
            found = lookup(normalized.substring(0, normalized.length() - 4) + ".dds");
        }
        if (found == null && normalized.startsWith(AT_REFERENCE_PREFIX)) {
            found = lookupByFileTail(stripTextureExtension(normalized));
        }
        resolutions.put(key, found);
        return found;
    }

    /**
     * Resolves BeamNG's {@code @name} texture shorthand by file-name tail.
     *
     * <p>A material stage saying {@code "@licenseplate-default"} is not naming a path:
     * the stock asset ships the texture as {@code premade@licenseplate-default.dds}, so
     * the reference is the tail of a file name. Extensions are tried in order so the
     * built DDS wins over the source image, mirroring the {@code .png} to {@code .dds}
     * rule above.
     *
     * <p>A loose folder needs a full walk to answer this, so its index is built lazily
     * and only for a container that actually uses the shorthand.
     */
    private TextureResource lookupByFileTail(String tail) {
        String lowerTail = tail.toLowerCase(Locale.ROOT);
        for (String extension : AT_REFERENCE_EXTENSIONS) {
            String suffix = lowerTail + extension;
            for (Source source : sources) {
                Map<String, String> index = source.zip ? zipIndex(source) : folderIndex(source);
                String realEntry = smallestTailMatch(index, suffix);
                if (realEntry != null) {
                    TextureResource winner = scanWinner(realEntry);
                    return winner != null ? winner : new TextureResource(source.file, realEntry, source.zip);
                }
            }
        }
        return null;
    }

    /** Drops a trailing texture extension, so {@code @foo.png} and {@code @foo} search alike. */
    private static String stripTextureExtension(String reference) {
        String lower = reference.toLowerCase(Locale.ROOT);
        for (String extension : AT_REFERENCE_EXTENSIONS) {
            if (lower.endsWith(extension)) {
                return reference.substring(0, reference.length() - extension.length());
            }
        }
        return reference;
    }

    /**
     * The lexicographically first entry whose file name ends with {@code suffix}. Several
     * assets can share a tail ({@code licenseplate-default} is also a prefix of
     * {@code -specular} and {@code -normal}), and picking the first map entry would make
     * the choice depend on hash order.
     */
    private static String smallestTailMatch(Map<String, String> index, String suffix) {
        String best = null;
        for (String realEntry : index.values()) {
            int slash = realEntry.lastIndexOf('/');
            String name = (slash < 0 ? realEntry : realEntry.substring(slash + 1)).toLowerCase(Locale.ROOT);
            if (name.endsWith(suffix) && (best == null || realEntry.compareTo(best) < 0)) {
                best = realEntry;
            }
        }
        return best;
    }

    /**
     * Lazy case-insensitive index of a loose folder, built on the first {@code @name}
     * lookup. Normal path lookups keep using {@link #caseInsensitivePath}, so a folder
     * is never walked unless the shorthand asks for it.
     */
    private Map<String, String> folderIndex(Source source) {
        if (source.folderIndex != null) {
            return source.folderIndex;
        }
        Map<String, String> index = new HashMap<>();
        Path root = source.file.toPath();
        try (Stream<Path> paths = Files.walk(root)) {
            paths.filter(Files::isRegularFile).forEach(path -> {
                String relative = root.relativize(path).toString().replace('\\', '/');
                index.put(relative.toLowerCase(Locale.ROOT), relative);
            });
        } catch (IOException e) {
            System.err.println("⚠️ [Materials] Failed to index folder " + source.file.getAbsolutePath()
                    + ": " + e.getMessage());
        }
        source.folderIndex = index;
        return index;
    }

    /** Reads the full texture bytes for a resolved resource. */
    byte[] readBytes(TextureResource resource) throws IOException {
        if (resource == null) {
            throw new FileNotFoundException("Null texture resource");
        }
        requireSafeEntry(resource.entryPath());
        if (resource.zip()) {
            try (ZipFile zipFile = new ZipFile(resource.source())) {
                ZipEntry entry = zipFile.getEntry(resource.entryPath());
                if (entry == null) {
                    throw new FileNotFoundException("Missing ZIP entry " + resource.entryPath()
                            + " in " + resource.sourceId());
                }
                try (InputStream in = zipFile.getInputStream(entry)) {
                    return in.readAllBytes();
                }
            }
        }
        Path sourceRoot = resource.source().toPath().toAbsolutePath().normalize();
        Path target = sourceRoot.resolve(resource.entryPath()).toAbsolutePath().normalize();
        if (!target.startsWith(sourceRoot)) {
            throw new FileNotFoundException("Texture path escapes source root: " + resource.describe());
        }
        return Files.readAllBytes(target);
    }

    private static String normalize(String path) {
        if (path == null || path.isEmpty()) {
            return null;
        }
        String p = path.replace('\\', '/');
        if (p.indexOf(':') >= 0) return null; // Drive or URI prefix.
        int start = 0, end = p.length();
        while (start < end && p.charAt(start) == '/') start++;
        while (end > start && p.charAt(end - 1) == '/') end--;
        if (start == end || !validSegments(p, start, end)) return null;
        return p.substring(start, end);
    }

    private static boolean validSegments(String p, int start, int end) {
        // Even cache hits pass through here every frame. Check segment boundaries
        // in place so canonical paths need no split array or rebuilt string.
        for (int i = start; i < end; ) {
            int slash = p.indexOf('/', i);
            int length = (slash < 0 ? end : slash) - i;
            if (length == 0 || (length == 1 && p.charAt(i) == '.')
                    || (length == 2 && p.startsWith("..", i))) return false;
            if (slash < 0) break;
            i = slash + 1;
        }
        return true;
    }

    private static void requireSafeEntry(String entryPath) throws FileNotFoundException {
        for (String segment : entryPath.split("/")) {
            if (segment.isEmpty() || segment.equals(".") || segment.equals("..")) {
                throw new FileNotFoundException("Unsafe texture entry path: " + entryPath);
            }
        }
    }

    private TextureResource lookup(String normalized) {
        TextureResource winner = scanWinner(normalized);
        if (winner != null) {
            return winner;
        }
        String zipKey = null;
        String[] segments = null;
        for (Source source : sources) {
            if (source.zip) {
                if (zipKey == null) zipKey = normalized.toLowerCase(Locale.ROOT);
                String realEntry = zipIndex(source).get(zipKey);
                if (realEntry != null) {
                    return new TextureResource(source.file, realEntry, true);
                }
            } else {
                Path root = source.file.toPath();
                if (segments == null) segments = normalized.split("/");
                Path resolved = caseInsensitivePath(root, segments);
                if (resolved != null && isUnder(root, resolved)) {
                    String relative = root.relativize(resolved).toString().replace('\\', '/');
                    return new TextureResource(source.file, relative, false);
                }
            }
        }
        return null;
    }

    private TextureResource scanWinner(String path) {
        String key = AssetScanner.logicalPath(path);
        ResolvedEntry entry = null;
        if (key.startsWith("vehicles/")) {
            int namespaceEnd = key.indexOf('/', "vehicles/".length());
            if (namespaceEnd >= 0) {
                String namespace = key.substring("vehicles/".length(), namespaceEnd);
                entry = scanEntry(namespace, key);
            }
        }
        if (entry == null) {
            entry = scanEntry("common", key);
        }
        if (entry == null || normalize(entry.entryName()) == null) {
            return null;
        }
        return new TextureResource(new File(entry.source().id()), entry.entryName(), entry.isZip());
    }

    private ResolvedEntry scanEntry(String namespace, String key) {
        ScanIndex scan = scans.get(namespace);
        return scan == null ? null : scan.entries().get(key);
    }

    private Map<String, String> zipIndex(Source source) {
        if (source.zipIndex != null) {
            return source.zipIndex;
        }
        Map<String, String> index = new HashMap<>();
        try (ZipFile zipFile = new ZipFile(source.file)) {
            Enumeration<? extends ZipEntry> entries = zipFile.entries();
            while (entries.hasMoreElements()) {
                ZipEntry entry = entries.nextElement();
                if (entry.isDirectory()) {
                    continue;
                }
                String name = entry.getName();
                index.put(name.toLowerCase(Locale.ROOT), name);
            }
        } catch (IOException e) {
            System.err.println("⚠️ [Materials] Failed to index ZIP " + source.file.getAbsolutePath() + ": " + e.getMessage());
        }
        source.zipIndex = index;
        return index;
    }

    private static boolean isUnder(Path root, Path candidate) {
        return candidate.toAbsolutePath().normalize().startsWith(root.toAbsolutePath().normalize());
    }

    private static Path caseInsensitivePath(Path root, String[] segments) {
        Path current = root;
        for (int i = 0; i < segments.length; i++) {
            String segment = segments[i];
            if (segment.isEmpty()) {
                return null;
            }
            boolean leaf = (i == segments.length - 1);
            Path exact = current.resolve(segment);
            if (leaf ? Files.isRegularFile(exact) : Files.isDirectory(exact)) {
                current = exact;
                continue;
            }
            Path matched = matchChildIgnoreCase(current, segment, leaf);
            if (matched == null) {
                return null;
            }
            current = matched;
        }
        return Files.isRegularFile(current) ? current : null;
    }

    private static Path matchChildIgnoreCase(Path parent, String segment, boolean leaf) {
        try (DirectoryStream<Path> children = Files.newDirectoryStream(parent)) {
            for (Path child : children) {
                String name = child.getFileName().toString();
                if (name.equalsIgnoreCase(segment)) {
                    if (leaf ? Files.isRegularFile(child) : Files.isDirectory(child)) {
                        return child;
                    }
                }
            }
        } catch (IOException e) {
            // Fall through to null.
        }
        return null;
    }
}
