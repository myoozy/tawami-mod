package me.mzy.tawami.assets.vehicle;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.zip.ZipEntry;
import java.util.zip.ZipOutputStream;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

class VehicleCatalogTest {
    @TempDir
    Path tempDir;

    @Test
    void indexesFolderAndZipContainersWithoutParsingTheirContents() throws IOException {
        Path folderContainer = tempDir.resolve("folder-mod");
        write(folderContainer.resolve("vehicles/Mocktruck/mocktruck.jbeam"));
        write(folderContainer.resolve("vehicles/Mocktruck/Alpha.pc"));
        write(folderContainer.resolve("vehicles/Mocktruck/offroad.PC"));
        write(folderContainer.resolve("vehicles/common/shared.jbeam"));
        write(folderContainer.resolve("vehicles/mesh_only/model.dae"));

        Path zipContainer = tempDir.resolve("wrapped-mod.zip");
        try (ZipOutputStream zip = new ZipOutputStream(Files.newOutputStream(zipContainer))) {
            add(zip, "wrapped/vehicles/democar/democar.jbeam");
            add(zip, "wrapped/vehicles/democar/Beta.pc");
        }

        VehicleCatalog catalog = VehicleCatalog.scan(List.of(tempDir.toFile()));

        assertEquals(List.of("democar", "mocktruck"), catalog.vehicleNames());
        assertEquals(List.of("Beta.pc"), catalog.pcFiles("DEMOCAR"));
        assertEquals(List.of("Alpha.pc", "offroad.PC"), catalog.pcFiles("mocktruck"));
        assertEquals(List.of(), catalog.pcFiles("common"));
        assertEquals(List.of(), catalog.pcFiles("mesh_only"));
    }

    private static void write(Path path) throws IOException {
        Files.createDirectories(path.getParent());
        Files.writeString(path, "not parsed");
    }

    @Test
    void indexesNestedArchivesAndDirectUserVehiclesRootTogether() throws IOException {
        Path mods = tempDir.resolve("mods");
        Files.createDirectories(mods.resolve("repo/deep"));
        try (ZipOutputStream zip = new ZipOutputStream(Files.newOutputStream(mods.resolve("repo/deep/ccf.zip")))) {
            add(zip, "vehicles/ccf/ccf.jbeam");
            add(zip, "vehicles/ccf/Base.pc");
        }
        Path vehicles = tempDir.resolve("user/vehicles");
        write(vehicles.resolve("ccf/MyTune.pc"));
        write(vehicles.resolve("config_only/Lonely.pc"));

        VehicleCatalog catalog = VehicleCatalog.scan(List.of(mods.toFile(), vehicles.toFile()));
        assertEquals(List.of("ccf"), catalog.vehicleNames());
        assertEquals(List.of("Base.pc", "MyTune.pc"), catalog.pcFiles("ccf"));
    }

    @Test
    void resolvesDefaultAndPerConfigPreviewsSkippingMaterialTextures() throws IOException {
        Path pack = tempDir.resolve("synthetic-pack");
        write(pack.resolve("vehicles/synth_sedan/synth_sedan.jbeam"));
        write(pack.resolve("vehicles/synth_sedan/base.pc"));
        write(pack.resolve("vehicles/synth_sedan/sport.pc"));
        write(pack.resolve("vehicles/synth_sedan/default.png"));
        write(pack.resolve("vehicles/synth_sedan/sport.jpg"));
        write(pack.resolve("vehicles/synth_sedan/body.color.png"));
        write(pack.resolve("vehicles/synth_sedan/textures/nested_only.png"));

        write(pack.resolve("vehicles/synth_coupe/synth_coupe.jbeam"));
        write(pack.resolve("vehicles/synth_coupe/body.normal.png"));

        VehicleCatalog catalog = VehicleCatalog.scan(List.of(tempDir.toFile()));

        ResolvedEntry defaultPreview = catalog.defaultPreview("synth_sedan");
        assertNotNull(defaultPreview);
        assertTrue(defaultPreview.entryName().endsWith("default.png"));

        ResolvedEntry sportPreview = catalog.configPreview("synth_sedan", "sport.pc");
        assertNotNull(sportPreview);
        assertTrue(sportPreview.entryName().endsWith("sport.jpg"));

        ResolvedEntry baseFallback = catalog.configPreview("synth_sedan", "base.pc");
        assertNotNull(baseFallback);
        assertTrue(baseFallback.entryName().endsWith("default.png"));

        assertNull(catalog.defaultPreview("synth_coupe"));
    }

    @Test
    void resolvesDefaultPcFromInfoJsonWithTolerantFallback() throws IOException {
        Path pack = tempDir.resolve("default-pc-pack");

        // 1. Standard info.json with default_pc (spaces, case-insensitive, no .pc suffix)
        write(pack.resolve("vehicles/synth_rally/synth_rally.jbeam"));
        write(pack.resolve("vehicles/synth_rally/alpha.pc"));
        write(pack.resolve("vehicles/synth_rally/Rally Special.pc"));
        Files.writeString(pack.resolve("vehicles/synth_rally/info.json"),
                "{\"Name\": \"Synth Rally\", \"default_pc\": \"rally special\"}");

        // 2. Malformed info.json with comments and stray trailing brace
        write(pack.resolve("vehicles/synth_sedan/synth_sedan.jbeam"));
        write(pack.resolve("vehicles/synth_sedan/alpha.pc"));
        write(pack.resolve("vehicles/synth_sedan/Touring.pc"));
        Files.writeString(pack.resolve("vehicles/synth_sedan/info.json"),
                "{\n  // comment\n  \"default_pc\": \"Touring\",\n  \"paints\": {}\n  }\n}\n");

        // 3. Missing info.json or unmatched default_pc falls back to first .pc
        write(pack.resolve("vehicles/synth_fallback/synth_fallback.jbeam"));
        write(pack.resolve("vehicles/synth_fallback/base.pc"));
        write(pack.resolve("vehicles/synth_fallback/sport.pc"));
        Files.writeString(pack.resolve("vehicles/synth_fallback/info.json"),
                "{\"default_pc\": \"does_not_exist\"}");

        // 4. Vehicle with no .pc files returns null
        write(pack.resolve("vehicles/synth_nopc/synth_nopc.jbeam"));

        VehicleCatalog catalog = VehicleCatalog.scan(List.of(tempDir.toFile()));

        assertEquals("Rally Special.pc", catalog.defaultPc("synth_rally"));
        assertEquals("Touring.pc", catalog.defaultPc("SYNTH_SEDAN"));
        assertEquals("base.pc", catalog.defaultPc("synth_fallback"));
        assertNull(catalog.defaultPc("synth_nopc"));
        assertNull(catalog.defaultPc("unknown_vehicle"));
    }

    private static void add(ZipOutputStream zip, String path) throws IOException {
        zip.putNextEntry(new ZipEntry(path));
        zip.write("not parsed".getBytes());
        zip.closeEntry();
    }
}
