package me.mzy.tawami.assets.cache;

import org.junit.jupiter.api.Test;

import java.util.UUID;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

class VehicleLoadFailureCacheTest {

    @Test
    void suppressesOnlyTheSameFailedSetup() {
        VehicleLoadFailureCache cache = new VehicleLoadFailureCache();
        UUID entityUuid = UUID.randomUUID();

        assertTrue(cache.shouldAttempt(6, entityUuid, "demo_sedan", "sample_trim.pc"));
        cache.recordFailure(6, entityUuid, "demo_sedan", "sample_trim.pc");

        assertFalse(cache.shouldAttempt(6, entityUuid, "demo_sedan", "sample_trim.pc"));
        assertTrue(cache.shouldAttempt(6, entityUuid, "demo_sedan", "another.pc"));
        assertTrue(cache.shouldAttempt(6, UUID.randomUUID(), "demo_sedan", "sample_trim.pc"));
    }

    @Test
    void clearingWorldAllowsRetry() {
        VehicleLoadFailureCache cache = new VehicleLoadFailureCache();
        UUID entityUuid = UUID.randomUUID();
        cache.recordFailure(6, entityUuid, "demo_sedan", "broken.pc");

        cache.clear();

        assertTrue(cache.shouldAttempt(6, entityUuid, "demo_sedan", "broken.pc"));
    }
}
