package me.mzy.tawami.assets.vehicle;

import java.io.IOException;
import java.io.InputStream;
import java.nio.file.Files;
import java.util.zip.ZipEntry;
import java.util.zip.ZipFile;

/**
 * One conflict-resolved asset file inside a {@link AssetSource}. Instances are
 * produced by {@link AssetScanner}; callers read bytes with {@link #open()} or
 * {@link #readBytes()}.
 *
 * <p>{@link #entryName()} preserves the archive's real casing for opening; the
 * lowercased {@link #logicalPath()} is the conflict/dedupe key.
 */
public final class ResolvedEntry {

    private final AssetSource source;
    private final String entryName;
    private final String logicalPath;
    private final long lastModified;

    ResolvedEntry(AssetSource source, String entryName, String logicalPath, long lastModified) {
        this.source = source;
        this.entryName = entryName;
        this.logicalPath = logicalPath;
        this.lastModified = lastModified;
    }

    public AssetSource source() {
        return source;
    }

    /** Real (case-preserving) entry name relative to the container. */
    public String entryName() {
        return entryName;
    }

    /** Lowercased logical vehicle path with optional mod wrappers removed (the dedupe key). */
    public String logicalPath() {
        return logicalPath;
    }

    /** Last-modified epoch millis; {@code -1} when unknown (zip entries without a timestamp). */
    public long lastModified() {
        return lastModified;
    }

    public boolean isZip() {
        return source.isZip();
    }

    /** Human-readable address for conflict messages: {@code <zip>!<entry>} or absolute file path. */
    public String sourceAddress() {
        if (source.isZip()) {
            return source.file().getAbsolutePath() + "!" + entryName;
        }
        return source.file().toPath().resolve(entryName).toAbsolutePath().normalize().toString();
    }

    /** Opens a fresh stream over the entry bytes. Closing it releases any backing {@link ZipFile}. */
    public InputStream open() throws IOException {
        if (source.isZip()) {
            ZipFile zipFile = new ZipFile(source.file());
            ZipEntry entry = zipFile.getEntry(entryName);
            if (entry == null) {
                zipFile.close();
                throw new IOException("Missing zip entry " + entryName + " in " + source.file());
            }
            return new ZipEntryInputStream(zipFile, zipFile.getInputStream(entry));
        }
        return Files.newInputStream(source.file().toPath().resolve(entryName));
    }

    /** Reads the full entry bytes. */
    public byte[] readBytes() throws IOException {
        try (InputStream in = open()) {
            return in.readAllBytes();
        }
    }

    /** Stream wrapper that also closes the owning {@link ZipFile}. */
    private static final class ZipEntryInputStream extends InputStream {
        private final ZipFile zipFile;
        private final InputStream delegate;

        ZipEntryInputStream(ZipFile zipFile, InputStream delegate) {
            this.zipFile = zipFile;
            this.delegate = delegate;
        }

        @Override
        public int read() throws IOException {
            return delegate.read();
        }

        @Override
        public int read(byte[] b, int off, int len) throws IOException {
            return delegate.read(b, off, len);
        }

        @Override
        public void close() throws IOException {
            try {
                delegate.close();
            } finally {
                zipFile.close();
            }
        }
    }
}
