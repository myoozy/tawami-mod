package me.mzy.tawami.minecraft.client.render;

import org.junit.jupiter.api.Test;

import java.nio.ByteBuffer;

import static me.mzy.tawami.minecraft.client.render.VehicleTextureUploader.checkedAddress;
import static org.junit.jupiter.api.Assertions.*;

class VehicleTextureUploaderTest {
    @Test
    void emptyDiffuseFallsBackOnlyForOpaqueDraws() {
        byte[] rgba = new byte[8];
        boolean empty = VehicleTextureUploader.isTransparentBlack(rgba);
        assertTrue(VehicleTextureUploader.useMaterialColor(true, empty));
        assertFalse(VehicleTextureUploader.useMaterialColor(false, empty));
        rgba[7] = (byte) 255;
        assertFalse(VehicleTextureUploader.isTransparentBlack(rgba));
        rgba[7] = 0;
        rgba[4] = 1;
        assertFalse(VehicleTextureUploader.isTransparentBlack(rgba));
    }

    @Test
    void respectsPositionAndLimitForOddWidthRows() {
        ByteBuffer data = ByteBuffer.allocateDirect(32);
        long base = checkedAddress(3, 2, data);
        data.position(5).limit(29);
        assertEquals(base + 5, checkedAddress(3, 2, data));
        data.limit(28);
        assertThrows(IllegalArgumentException.class, () -> checkedAddress(3, 2, data));
    }

    @Test
    void rejectsInvalidMemoryAndDimensionsBeforeGl() {
        ByteBuffer data = ByteBuffer.allocateDirect(4);
        assertThrows(IllegalArgumentException.class, () -> checkedAddress(1, 1, null));
        assertThrows(IllegalArgumentException.class, () -> checkedAddress(1, 1, ByteBuffer.allocate(4)));
        assertThrows(IllegalArgumentException.class, () -> checkedAddress(0, 1, data));
        assertThrows(IllegalArgumentException.class, () -> checkedAddress(1, -1, data));
        assertThrows(IllegalArgumentException.class, () -> checkedAddress(65536, 65536, data));
        assertThrows(IllegalArgumentException.class, () -> checkedAddress(Integer.MAX_VALUE, Integer.MAX_VALUE, data));
    }
}
