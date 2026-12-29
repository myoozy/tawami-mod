package me.mzy.tawami.assets.material;

import me.mzy.tawami.assets.vehicle.AssetScanner;
import me.mzy.tawami.assets.vehicle.ConflictPolicy;
import me.mzy.tawami.assets.vehicle.ConflictStrategy;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.attribute.FileTime;
import java.util.List;
import java.util.Map;
import java.util.zip.ZipEntry;
import java.util.zip.ZipOutputStream;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Direct tests for {@link TextureResourceLocator} — the class every material texture
 * path resolves through, which was only ever covered indirectly.
 *
 * <p>Focused on BeamNG's {@code @name} shorthand: a material stage saying
 * {@code "@licenseplate-default"} names the tail of a file name, not a path, and the
 * stock assets ship it as {@code premade@licenseplate-default.dds}. Next to it, the
 * plain path and {@code .png} rules it has to keep working.
 */
class TextureResourceLocatorTest {

    @TempDir
    Path root;

    private static TextureResourceLocator locatorFor(Path container) {
        TextureResourceLocator locator = new TextureResourceLocator();
        locator.registerSource(container.toFile());
        return locator;
    }

    private static void write(Path container, String relative, String content) throws IOException {
        Path file = container.resolve(relative);
        Files.createDirectories(file.getParent());
        Files.writeString(file, content, StandardCharsets.UTF_8);
    }

    private static void writeZip(Path zip, Map<String, String> entries) throws IOException {
        try (ZipOutputStream out = new ZipOutputStream(Files.newOutputStream(zip))) {
            for (Map.Entry<String, String> entry : entries.entrySet()) {
                ZipEntry member = new ZipEntry(entry.getKey());
                member.setTime(1_000_000_000_000L);
                out.putNextEntry(member);
                out.write(entry.getValue().getBytes(StandardCharsets.UTF_8));
                out.closeEntry();
            }
        }
    }

    @Test
    void repeatedCacheHitsDoNotRehashTheSourcePath() {
        class CountingFile extends File {
            int calls;

            CountingFile() {
                super("SyntheticPack.zip");
            }

            @Override
            public int hashCode() {
                calls++;
                return super.hashCode();
            }
        }
        CountingFile source = new CountingFile();
        String entry = "vehicles/synthetic/panel.dds";
        TextureResource handle = new TextureResource(source, entry, true);
        TextureResource equivalent = new TextureResource(new File(source.getPath()), entry, true);
        Map<TextureResource, String> cache = new java.util.HashMap<>();
        cache.put(equivalent, "panel");

        assertEquals("panel", cache.get(handle));
        assertEquals("panel", cache.get(handle));
        assertEquals(1, source.calls);
        assertNotEquals(handle, new TextureResource(source, entry, false));
        assertNotEquals(handle, new TextureResource(source, "other.dds", true));
        assertNotEquals(handle, new TextureResource(new File("OtherPack.zip"), entry, true));
    }

    @Test
    void repeatedNormalizedPathUsesCachedHandleWithoutCheckingTheFileAgain() throws IOException {
        write(root, "vehicles/x/body.dds", "body");
        TextureResourceLocator locator = locatorFor(root);
        TextureResource resource = locator.resolve("/vehicles/x/body.png");
        assertNotNull(resource);
        Files.delete(root.resolve("vehicles/x/body.dds"));

        assertSame(resource, locator.resolve("VEHICLES\\x\\BODY.PNG"));
    }

    @Test
    void validatesSegmentsEvenWhenTheNormalizedHandleIsCached() throws IOException {
        write(root, "vehicles/synth/.trim.dds", "swatch");
        TextureResourceLocator locator = locatorFor(root);
        TextureResource handle = locator.resolve("vehicles/synth/.trim.dds");
        assertNotNull(handle);
        assertSame(handle, locator.resolve("//vehicles/synth/.trim.dds/"));
        assertNull(locator.resolve("vehicles//synth/.trim.dds"));
        assertNull(locator.resolve("vehicles/./synth/.trim.dds"));
        assertNull(locator.resolve("vehicles/synth/../synth/.trim.dds"));
        assertNull(locator.resolve("///"));
    }

    @Test
    void mixedCasePngPrefersExactExtensionBeforeDdsAcrossArchives() throws IOException {
        Path first = root.resolve("first.zip");
        Path second = root.resolve("second.zip");
        writeZip(first, Map.of("vehicles/synth/Panel.DDS", "fallback"));
        writeZip(second, Map.of("vehicles/synth/panel.PNG", "exact"));
        TextureResourceLocator locator = locatorFor(first);
        String request = "//Vehicles\\Synth/Panel.PnG///";
        assertEquals("vehicles/synth/Panel.DDS", locator.resolve(request).entryPath());

        locator.registerSource(second.toFile());
        TextureResource exact = locator.resolve(request);
        assertEquals("vehicles/synth/panel.PNG", exact.entryPath());
        assertSame(exact, locator.resolve("vehicles/synth/panel.png"));
        assertArrayEquals("exact".getBytes(StandardCharsets.UTF_8), locator.readBytes(exact));
    }

    @Test
    void rejectsInvalidSegmentsEvenWhenZipContainsMatchingEntries() throws IOException {
        Path zip = root.resolve("paths.zip");
        List<String> invalid = List.of("a:b.dds", "a//b.dds", "./b.dds", "../b.dds",
                "a/./b.dds", "a/../b.dds", "a/.", "a/..");
        Map<String, String> entries = new java.util.HashMap<>();
        for (String name : invalid) entries.put(name, "invalid");
        writeZip(zip, entries);
        TextureResourceLocator locator = locatorFor(zip);
        for (String name : invalid) assertNull(locator.resolve(name), name);
    }

    @Test
    void missingPathStaysCachedUntilSourcesChange() throws IOException {
        TextureResourceLocator locator = locatorFor(root);
        assertNull(locator.resolve("vehicles/x/missing.png"));
        write(root, "vehicles/x/missing.dds", "added later");
        assertNull(locator.resolve("/VEHICLES/x/missing.PNG"));

        locator.unregisterSource(root.toFile());
        locator.registerSource(root.toFile());
        assertNotNull(locator.resolve("vehicles/x/missing.png"));
    }

    @Test
    void registeringNewSourceInvalidatesMissingAtReference() throws IOException {
        Path first = Files.createDirectory(root.resolve("first"));
        TextureResourceLocator locator = locatorFor(first);
        assertNull(locator.resolve("@screen"));
        Path zip = root.resolve("second.zip");
        writeZip(zip, Map.of("vehicles/x/premade@screen.dds", "screen"));

        locator.registerSource(zip.toFile());
        TextureResource resource = locator.resolve("@screen");
        assertNotNull(resource);
        assertSame(resource, locator.resolve("@SCREEN"));
    }

    @Test
    void onlyFinalSourceReleaseInvalidatesCachedWinner() throws IOException {
        Path first = root.resolve("first");
        Path second = root.resolve("second");
        write(first, "vehicles/x/body.dds", "first");
        write(second, "vehicles/x/body.dds", "second");
        TextureResourceLocator locator = locatorFor(first);
        locator.registerSource(second.toFile());
        TextureResource resource = locator.resolve("vehicles/x/body.dds");
        locator.registerSource(first.toFile());
        assertSame(resource, locator.resolve("vehicles/x/body.dds"));
        locator.unregisterSource(first.toFile());
        assertSame(resource, locator.resolve("vehicles/x/body.dds"));

        locator.unregisterSource(first.toFile());
        TextureResource replacement = locator.resolve("vehicles/x/body.dds");
        assertNotNull(replacement);
        assertArrayEquals("second".getBytes(StandardCharsets.UTF_8), locator.readBytes(replacement));
        locator.unregisterSource(second.toFile());
        assertNull(locator.resolve("vehicles/x/body.dds"));
    }

    @Test
    void resolvesAPlainPathToTheRealFile() throws IOException {
        write(root, "vehicles/x/body.dds", "body");
        TextureResourceLocator locator = locatorFor(root);

        TextureResource resource = locator.resolve("/vehicles/x/body.dds");

        assertNotNull(resource);
        assertEquals("vehicles/x/body.dds", resource.entryPath());
        assertArrayEquals("body".getBytes(StandardCharsets.UTF_8), locator.readBytes(resource));
    }

    @ParameterizedTest
    @CsvSource({"EARLIER_ROOT, loose", "LATER_ROOT, zip", "NEWER, loose"})
    void partialOverlapUsesScannerWinnerForPathAndFileNameTail(ConflictStrategy strategy, String expected)
            throws IOException {
        Path earlier = Files.createDirectory(root.resolve("earlier"));
        Path later = Files.createDirectory(root.resolve("later"));
        String overlap = "vehicles/x/textures/surface@panel.dds";
        write(earlier, overlap, "loose");
        write(earlier, "vehicles/x/earlier.dds", "earlier only");
        writeZip(later.resolve("bundle.zip"), Map.of(
                "wrapper/VEHICLES/x/textures/surface@panel.dds", "zip",
                "vehicles/x/later.dds", "later only"));
        Files.setLastModifiedTime(earlier.resolve(overlap), FileTime.fromMillis(1_100_000_000_000L));

        var scan = AssetScanner.INSTANCE.scan(List.of(earlier.toFile(), later.toFile()), "x",
                new ConflictPolicy(strategy, false));
        TextureResourceLocator locator = new TextureResourceLocator();
        locator.registerScan(scan);
        assertEquals(2, locator.getSourceCount());

        TextureResource texture = locator.resolve("/vehicles/x/textures/surface@panel.png");
        assertArrayEquals(expected.getBytes(StandardCharsets.UTF_8), locator.readBytes(texture));
        assertEquals(texture, locator.resolve("@panel"));
        assertNotNull(locator.resolve("vehicles/x/earlier.dds"));
        assertNotNull(locator.resolve("vehicles/x/later.dds"));

        locator.unregisterScan("x");
        assertNull(locator.resolve(overlap));
        assertNull(locator.resolve("@panel"));
    }

    @Test
    void resolvesAnAtReferenceThroughTheFileNameTail() throws IOException {
        write(root, "vehicles/common/licenseplates/premade@licenseplate-default.dds", "plate");
        TextureResourceLocator locator = locatorFor(root);

        TextureResource resource = locator.resolve("@licenseplate-default");

        assertNotNull(resource, "@name must resolve through the file-name tail");
        assertEquals("vehicles/common/licenseplates/premade@licenseplate-default.dds", resource.entryPath());
        assertArrayEquals("plate".getBytes(StandardCharsets.UTF_8), locator.readBytes(resource));
    }

    @Test
    void prefersTheBuiltDdsOverTheSourceImage() throws IOException {
        write(root, "vehicles/x/premade@screen.png", "png");
        write(root, "vehicles/x/premade@screen.dds", "dds");

        TextureResource resource = locatorFor(root).resolve("@screen");

        assertNotNull(resource);
        assertEquals("vehicles/x/premade@screen.dds", resource.entryPath());
    }

    @Test
    void acceptsAnAtReferenceThatCarriesAnExtension() throws IOException {
        write(root, "vehicles/x/premade@screen.dds", "dds");

        TextureResource resource = locatorFor(root).resolve("@screen.png");

        assertNotNull(resource, "a suffix on the reference must not defeat the tail match");
        assertEquals("vehicles/x/premade@screen.dds", resource.entryPath());
    }

    @Test
    void doesNotMatchALongerNameThatMerelySharesThePrefix() throws IOException {
        write(root, "vehicles/x/premade@licenseplate-default-specular.dds", "spec");

        assertNull(locatorFor(root).resolve("@licenseplate-default"),
                "-specular is a different texture, not the one referenced");
    }

    @Test
    void picksTheLexicographicallyFirstMatchRegardlessOfIndexOrder() throws IOException {
        // Same tail in two containers built in opposite orders: the pick must come from
        // the rule, not from hash iteration order.
        Path first = root.resolve("first");
        write(first, "vehicles/x/a@wheel.dds", "a");
        write(first, "vehicles/x/b@wheel.dds", "b");

        Path second = root.resolve("second");
        write(second, "vehicles/x/b@wheel.dds", "b");
        write(second, "vehicles/x/a@wheel.dds", "a");

        assertEquals("vehicles/x/a@wheel.dds", locatorFor(first).resolve("@wheel").entryPath());
        assertEquals("vehicles/x/a@wheel.dds", locatorFor(second).resolve("@wheel").entryPath());
    }

    @Test
    void resolvesAnAtReferenceInsideAZip() throws IOException {
        Path zip = root.resolve("common.zip");
        writeZip(zip, Map.of("vehicles/common/premade@plate.dds", "zipped"));

        TextureResource resource = locatorFor(zip).resolve("@plate");

        assertNotNull(resource);
        assertEquals("vehicles/common/premade@plate.dds", resource.entryPath());
        assertTrue(resource.zip());
    }

    @Test
    void unknownAtReferenceResolvesToNull() throws IOException {
        write(root, "vehicles/x/other.dds", "x");

        assertNull(locatorFor(root).resolve("@missing"));
    }

    @Test
    void atReferenceInAContainerThatDoesNotUseItStaysUnresolved() throws IOException {
        // The folder index is only built when the shorthand is used; a container with
        // ordinary files must not accidentally satisfy an @name.
        write(root, "vehicles/x/licenseplate-default.dds", "plain");

        assertNull(locatorFor(root).resolve("@licenseplate-default"),
                "the tail must include the @ marker");
    }
}
