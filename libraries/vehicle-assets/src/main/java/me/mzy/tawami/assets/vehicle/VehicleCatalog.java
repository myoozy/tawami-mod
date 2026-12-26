package me.mzy.tawami.assets.vehicle;

import java.io.File;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.TreeMap;

/**
 * Lightweight client-side index used by command completion.
 *
 * <p>Only path names are inspected; JBeam and PC contents are not parsed. The
 * result is immutable and intended to be built once after asset roots have been
 * configured, rather than rescanning folders and archives for every Tab press.
 */
public final class VehicleCatalog {
    private final Map<String, List<String>> pcFilesByVehicle;
    private final Map<String, Map<String, ResolvedEntry>> previewsByVehicle;

    private VehicleCatalog(Map<String, List<String>> pcFilesByVehicle,
                           Map<String, Map<String, ResolvedEntry>> previewsByVehicle) {
        this.pcFilesByVehicle = pcFilesByVehicle;
        this.previewsByVehicle = previewsByVehicle;
    }

    public static VehicleCatalog scan(List<File> roots) {
        Map<String, MutableVehicle> discovered = new TreeMap<>(String.CASE_INSENSITIVE_ORDER);
        AssetDiscovery.visit(roots, entry -> collect(entry, discovered));

        Map<String, List<String>> result = new LinkedHashMap<>();
        Map<String, Map<String, ResolvedEntry>> previews = new LinkedHashMap<>();
        for (Map.Entry<String, MutableVehicle> entry : discovered.entrySet()) {
            MutableVehicle vehicle = entry.getValue();
            if (vehicle.hasJbeam) {
                result.put(entry.getKey(), List.copyOf(vehicle.pcFiles.values()));
                previews.put(entry.getKey(), Collections.unmodifiableMap(new LinkedHashMap<>(vehicle.previews)));
            }
        }
        return new VehicleCatalog(
                Collections.unmodifiableMap(new LinkedHashMap<>(result)),
                Collections.unmodifiableMap(previews));
    }

    public List<String> vehicleNames() {
        return List.copyOf(pcFilesByVehicle.keySet());
    }

    public List<String> pcFiles(String vehicleName) {
        if (vehicleName == null) {
            return List.of();
        }
        for (Map.Entry<String, List<String>> entry : pcFilesByVehicle.entrySet()) {
            if (entry.getKey().equalsIgnoreCase(vehicleName)) {
                return entry.getValue();
            }
        }
        return List.of();
    }

    /**
     * Resolves the best default preview image for a vehicle: {@code default.*},
     * {@code <vehicle>.*}, or the first {@code .pc} config that has a matching
     * preview image. Returns null when no preview exists.
     */
    public ResolvedEntry defaultPreview(String vehicleName) {
        Map<String, ResolvedEntry> previews = previewMap(vehicleName);
        if (previews.isEmpty()) {
            return null;
        }
        ResolvedEntry explicitDefault = previews.get("default");
        if (explicitDefault != null) {
            return explicitDefault;
        }
        ResolvedEntry selfNamed = previews.get(vehicleName.toLowerCase(Locale.ROOT));
        if (selfNamed != null) {
            return selfNamed;
        }
        for (String pcFile : pcFiles(vehicleName)) {
            ResolvedEntry match = previews.get(pcStem(pcFile));
            if (match != null) {
                return match;
            }
        }
        return previews.values().iterator().next();
    }

    /**
     * Resolves the preview image for a specific {@code .pc} configuration,
     * falling back to {@link #defaultPreview(String)} when no per-config image exists.
     */
    public ResolvedEntry configPreview(String vehicleName, String pcFileName) {
        if (pcFileName == null || pcFileName.isBlank()) {
            return defaultPreview(vehicleName);
        }
        Map<String, ResolvedEntry> previews = previewMap(vehicleName);
        ResolvedEntry exact = previews.get(pcStem(pcFileName));
        return exact != null ? exact : defaultPreview(vehicleName);
    }

    private Map<String, ResolvedEntry> previewMap(String vehicleName) {
        if (vehicleName == null) {
            return Map.of();
        }
        for (Map.Entry<String, Map<String, ResolvedEntry>> entry : previewsByVehicle.entrySet()) {
            if (entry.getKey().equalsIgnoreCase(vehicleName)) {
                return entry.getValue();
            }
        }
        return Map.of();
    }

    private static String pcStem(String pcFileName) {
        String lower = pcFileName.trim().toLowerCase(Locale.ROOT);
        return lower.endsWith(".pc") ? lower.substring(0, lower.length() - 3) : lower;
    }

    private static void collect(ResolvedEntry entry, Map<String, MutableVehicle> discovered) {
        String path = entry.logicalPath().replace('\\', '/');
        String[] segments = path.split("/");
        for (int i = 0; i + 2 < segments.length; i++) {
            if (!segments[i].equalsIgnoreCase("vehicles")) {
                continue;
            }
            String namespace = segments[i + 1].toLowerCase(Locale.ROOT);
            if (namespace.isBlank() || namespace.equals("common")) {
                return;
            }
            String realPath = entry.entryName().replace('\\', '/');
            String fileName = realPath.substring(realPath.lastIndexOf('/') + 1);
            String lowerFileName = fileName.toLowerCase(Locale.ROOT);
            MutableVehicle vehicle = discovered.computeIfAbsent(namespace, ignored -> new MutableVehicle());
            if (lowerFileName.endsWith(".jbeam")) {
                vehicle.hasJbeam = true;
            } else if (lowerFileName.endsWith(".pc")) {
                vehicle.pcFiles.putIfAbsent(lowerFileName, fileName);
            } else if (i + 3 == segments.length) {
                // Only inspect top-level images inside vehicles/<namespace>/ so
                // sub-folder material textures are never mistaken for thumbnails.
                String previewStem = previewStem(lowerFileName);
                if (previewStem != null) {
                    vehicle.previews.putIfAbsent(previewStem, entry);
                }
            }
            return;
        }
    }

    private static String previewStem(String lowerFileName) {
        if (lowerFileName.endsWith(".color.png")
                || lowerFileName.endsWith(".normal.png")
                || lowerFileName.endsWith(".data.png")) {
            return null;
        }
        if (lowerFileName.endsWith(".png") || lowerFileName.endsWith(".jpg")) {
            return lowerFileName.substring(0, lowerFileName.length() - 4);
        }
        if (lowerFileName.endsWith(".jpeg")) {
            return lowerFileName.substring(0, lowerFileName.length() - 5);
        }
        return null;
    }

    private static final class MutableVehicle {
        private boolean hasJbeam;
        private final Map<String, String> pcFiles = new TreeMap<>(String.CASE_INSENSITIVE_ORDER);
        private final Map<String, ResolvedEntry> previews = new TreeMap<>(String.CASE_INSENSITIVE_ORDER);
    }
}
