package me.mzy.tawami.assets.vehicle;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.attribute.FileTime;
import java.util.List;
import java.util.Map;
import java.util.concurrent.CopyOnWriteArrayList;
import java.util.zip.ZipEntry;
import java.util.zip.ZipOutputStream;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Unit tests for the unified {@link AssetScanner}: segment-boundary namespace
 * matching (a {@code vehicles/solaratest2/} path never matches {@code solaratest}),
 * outer container names being irrelevant, all three conflict strategies, the
 * legacy {@code common}/{@code common.zip} all-entries fallback, canonical-path
 * container dedupe, and the one-time chat notification gate.
 */
class AssetScannerTest {

    @TempDir
    Path root;

    @AfterEach
    void resetReporter() {
        ConflictReporter.INSTANCE.setChatSink(null);
    }

    private static void write(Path file, String content) throws IOException {
        Files.createDirectories(file.getParent());
        Files.writeString(file, content, StandardCharsets.UTF_8);
    }

    private static void writeZip(Path zip, Map<String, String> entries) throws IOException {
        try (ZipOutputStream out = new ZipOutputStream(Files.newOutputStream(zip))) {
            for (Map.Entry<String, String> e : entries.entrySet()) {
                out.putNextEntry(new ZipEntry(e.getKey()));
                out.write(e.getValue().getBytes(StandardCharsets.UTF_8));
                out.closeEntry();
            }
        }
    }

    private static String content(NamespaceScan scan) throws IOException {
        assertEquals(1, scan.entries().size());
        return new String(scan.entries().get(0).readBytes(), StandardCharsets.UTF_8);
    }

    @Test
    void segmentBoundaryDoesNotMatchSiblingNamespace() throws IOException {
        write(root.resolve("solaratest2/vehicles/solaratest2/body.jbeam"), "{}");

        NamespaceScan forSolaraTest = scan("solaratest", ConflictStrategy.LATER_ROOT);
        assertTrue(forSolaraTest.entries().isEmpty(),
                "vehicles/solaratest2/ must not satisfy namespace solaratest");

        NamespaceScan forSolaraTest2 = scan("solaratest2", ConflictStrategy.LATER_ROOT);
        assertEquals(1, forSolaraTest2.entries().size());
    }

    @Test
    void outerContainerNameIsIrrelevant() throws IOException {
        write(root.resolve("arbitrary_container/vehicles/mocktruck/body.jbeam"), "{}");
        assertEquals(1, scan("mocktruck", ConflictStrategy.LATER_ROOT).entries().size());
    }

    @Test
    void laterRootWins() throws IOException {
        Path r1 = root.resolve("r1");
        Path r2 = root.resolve("r2");
        write(r1.resolve("a/vehicles/mocktruck/body.jbeam"), "A");
        write(r2.resolve("b/vehicles/mocktruck/body.jbeam"), "B");
        assertEquals("B", content(scanAcross(List.of(r1, r2), ConflictStrategy.LATER_ROOT)));
    }

    @Test
    void earlierRootWins() throws IOException {
        Path r1 = root.resolve("r1");
        Path r2 = root.resolve("r2");
        write(r1.resolve("a/vehicles/mocktruck/body.jbeam"), "A");
        write(r2.resolve("b/vehicles/mocktruck/body.jbeam"), "B");
        assertEquals("A", content(scanAcross(List.of(r1, r2), ConflictStrategy.EARLIER_ROOT)));
    }

    @Test
    void newerFileWins() throws IOException {
        Path r1 = root.resolve("r1");
        Path r2 = root.resolve("r2");
        Path oldFile = r1.resolve("a/vehicles/mocktruck/body.jbeam");
        Path newFile = r2.resolve("b/vehicles/mocktruck/body.jbeam");
        write(oldFile, "old");
        write(newFile, "new");
        Files.setLastModifiedTime(oldFile, FileTime.fromMillis(1_000));
        Files.setLastModifiedTime(newFile, FileTime.fromMillis(2_000));
        assertEquals("new", content(scanAcross(List.of(r1, r2), ConflictStrategy.NEWER)));
    }

    @Test
    void zipEntryConflictResolvesByStrategy() throws IOException {
        Path r1 = root.resolve("r1");
        Path r2 = root.resolve("r2");
        Files.createDirectories(r1);
        Files.createDirectories(r2);
        writeZip(r1.resolve("a.zip"), Map.of("vehicles/mocktruck/body.jbeam", "A"));
        writeZip(r2.resolve("b.zip"), Map.of("vehicles/mocktruck/body.jbeam", "B"));
        assertEquals("B", content(scanAcross(List.of(r1, r2), ConflictStrategy.LATER_ROOT)));
    }

    @Test
    void legacyCommonContainerAcceptsAllEntries() throws IOException {
        write(root.resolve("common/vehicles/common/shared.jbeam"), "{}");
        write(root.resolve("common/loose.jbeam"), "{}"); // legacy: everything under common/ is common
        assertEquals(2, scan("common", ConflictStrategy.LATER_ROOT).entries().size());
    }

    @Test
    void sameCanonicalContainerViaTwoRootsCountsOnce() throws IOException {
        Path veh = root.resolve("veh");
        write(veh.resolve("mocktruck/vehicles/mocktruck/body.jbeam"), "{}");
        List<File> roots = List.of(veh.toFile(), veh.toFile());
        NamespaceScan scan = AssetScanner.INSTANCE.scan(roots, "mocktruck",
                new ConflictPolicy(ConflictStrategy.LATER_ROOT, false));
        assertEquals(1, scan.entries().size());
        assertEquals(1, scan.sources().size());
    }

    @Test
    void conflictChatNotificationIsDeduplicatedPerLogicalPath() throws IOException {
        Path r1 = root.resolve("r1");
        Path r2 = root.resolve("r2");
        write(r1.resolve("a/vehicles/mocktruck/body.jbeam"), "A");
        write(r2.resolve("b/vehicles/mocktruck/body.jbeam"), "B");
        List<String> chats = new CopyOnWriteArrayList<>();
        ConflictReporter.INSTANCE.setChatSink(chats::add);
        ConflictPolicy notifyPolicy = new ConflictPolicy(ConflictStrategy.LATER_ROOT, true);

        AssetScanner.INSTANCE.scan(List.of(r1.toFile(), r2.toFile()), "mocktruck", notifyPolicy);
        AssetScanner.INSTANCE.scan(List.of(r1.toFile(), r2.toFile()), "mocktruck", notifyPolicy);

        assertEquals(1, chats.size(), "the same conflict path must be notified once");
    }

    private NamespaceScan scan(String ns, ConflictStrategy strategy) {
        return AssetScanner.INSTANCE.scan(List.of(root.toFile()), ns,
                new ConflictPolicy(strategy, false));
    }

    @Test
    void nestedZipIsOpenedAndPhysicalEntriesAreNotDuplicatedByOverlappingRoots() throws IOException {
        Path repo = root.resolve("mods/repo/deep");
        Files.createDirectories(repo);
        writeZip(repo.resolve("ccf.zip"), Map.of("wrapped/vehicles/ccf/body.jbeam", "CCF"));
        var result = AssetScanner.INSTANCE.scan(List.of(root.resolve("mods").toFile(), repo.toFile()), "ccf",
                new ConflictPolicy(ConflictStrategy.LATER_ROOT, false));
        assertEquals("CCF", content(result));
        assertEquals("vehicles/ccf/body.jbeam", result.entries().getFirst().logicalPath());
        assertTrue(result.entries().getFirst().isZip());
    }

    @Test
    void directVehiclesRootOverridesWrappedConfigAndRetainsReadablePhysicalPath() throws IOException {
        Path mods = root.resolve("mods");
        Files.createDirectories(mods);
        writeZip(mods.resolve("car.zip"), Map.of("wrapped/vehicles/ccf/Tune.pc", "stock"));
        Path vehicles = root.resolve("user/vehicles");
        write(vehicles.resolve("ccf/Tune.pc"), "custom");
        assertEquals("custom", content(AssetScanner.INSTANCE.scan(List.of(mods.toFile(), vehicles.toFile()), "ccf",
                new ConflictPolicy(ConflictStrategy.LATER_ROOT, false))));
        assertEquals("stock", content(AssetScanner.INSTANCE.scan(List.of(mods.toFile(), vehicles.toFile()), "ccf",
                new ConflictPolicy(ConflictStrategy.EARLIER_ROOT, false))));
    }

    @Test
    void userFolderRootAndVehiclesRootFindTheSameFileOnce() throws IOException {
        Path user = root.resolve("user");
        write(user.resolve("vehicles/ccf/Tune.pc"), "custom");
        assertEquals("custom", content(AssetScanner.INSTANCE.scan(
                List.of(user.toFile(), user.resolve("vehicles").toFile()), "ccf",
                new ConflictPolicy(ConflictStrategy.LATER_ROOT, false))));
    }

    @Test
    void historicalDefaultVehiclesRootStillSupportsWrappedFoldersAndLegacyCommon() throws IOException {
        Path vehicles = root.resolve("mods/tawami/vehicles");
        write(vehicles.resolve("arbitrary/vehicles/ccf/body.jbeam"), "CCF");
        write(vehicles.resolve("common/loose.jbeam"), "shared");
        var roots = List.of(vehicles.toFile());
        assertEquals("CCF", content(AssetScanner.INSTANCE.scan(roots, "ccf")));
        assertEquals("shared", content(AssetScanner.INSTANCE.scan(roots, "common")));
        assertTrue(VehicleCatalog.scan(roots).vehicleNames().contains("ccf"));
    }

    private NamespaceScan scanAcross(List<Path> roots, ConflictStrategy strategy) {
        return AssetScanner.INSTANCE.scan(roots.stream().map(p -> p.toFile()).toList(), "mocktruck",
                new ConflictPolicy(strategy, false));
    }
}
