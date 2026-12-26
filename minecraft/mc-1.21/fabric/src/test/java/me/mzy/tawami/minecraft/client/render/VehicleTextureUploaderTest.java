package me.mzy.tawami.minecraft.client.render;

import me.mzy.tawami.assets.texture.DecodedImage;
import org.junit.jupiter.api.Test;

import java.nio.ByteBuffer;
import java.nio.ReadOnlyBufferException;

import static me.mzy.tawami.minecraft.client.render.VehicleTextureUploader.checkedAddress;
import static org.junit.jupiter.api.Assertions.*;

class VehicleTextureUploaderTest {
    @Test
    void emptyDiffuseFallsBackOnlyForOpaqueDraws() {
        byte[] rgba = new byte[8];
        ByteBuffer pixels = DecodedImage.of(2, 1, rgba, true).readOnlyPixels();
        boolean empty = VehicleTextureUploader.isTransparentBlack(pixels);
        assertEquals(0, pixels.position());
        assertTrue(VehicleTextureUploader.useMaterialColor(true, empty));
        assertFalse(VehicleTextureUploader.useMaterialColor(false, empty));
        rgba[7] = (byte) 255;
        assertFalse(VehicleTextureUploader.isTransparentBlack(ByteBuffer.wrap(rgba)));
        rgba[7] = 0;
        rgba[4] = 1;
        assertFalse(VehicleTextureUploader.isTransparentBlack(ByteBuffer.wrap(rgba)));
    }

    @Test
    void transparentBlackScanRespectsTheViewRangeAndPreservesItsCursor() {
        ByteBuffer view = ByteBuffer.wrap(new byte[]{1, 0, 0, 0, 0, 1}).asReadOnlyBuffer();
        view.position(1).limit(5);
        assertTrue(VehicleTextureUploader.isTransparentBlack(view));
        assertEquals(1, view.position());
        assertEquals(5, view.limit());
        view.limit(6);
        assertFalse(VehicleTextureUploader.isTransparentBlack(view));
        assertEquals(1, view.position());
    }

    @Test
    void readOnlyViewsUploadAllChannelsWithoutExposingTheImageArray() {
        byte[] rgba = {0, 0, 0, 0, 1, 2, (byte) 128, (byte) 255};
        DecodedImage image = DecodedImage.of(2, 1, rgba, false);
        ByteBuffer view = image.readOnlyPixels();
        assertTrue(view.isReadOnly());
        assertFalse(view.hasArray());
        assertThrows(ReadOnlyBufferException.class, () -> view.put(0, (byte) 1));
        assertFalse(VehicleTextureUploader.isTransparentBlack(view));
        ByteBuffer target = ByteBuffer.allocateDirect(view.remaining());
        target.put(view).flip();
        assertEquals(ByteBuffer.wrap(rgba), target);
        assertEquals(ByteBuffer.wrap(rgba), image.readOnlyPixels());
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
