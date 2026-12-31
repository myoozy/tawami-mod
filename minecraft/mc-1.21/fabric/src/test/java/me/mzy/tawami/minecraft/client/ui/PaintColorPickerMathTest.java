package me.mzy.tawami.minecraft.client.ui;

import me.mzy.tawami.assets.material.RgbaColor;
import me.mzy.tawami.assets.material.VehiclePaintColor;
import org.junit.jupiter.api.Test;

import java.util.Arrays;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;

class PaintColorPickerMathTest {
    @Test
    void hsvToArgbMatchesPrimaryAndGrayscaleColors() {
        assertEquals(0xFFFF0000, PaintColorPickerMath.hsvToArgb(0.0f, 1.0f, 1.0f));
        assertEquals(0xFFFF0000, PaintColorPickerMath.hsvToArgb(1.0f, 1.0f, 1.0f));
        assertEquals(0xFF00FF00, PaintColorPickerMath.hsvToArgb(1.0f / 3.0f, 1.0f, 1.0f));
        assertEquals(0xFF0000FF, PaintColorPickerMath.hsvToArgb(2.0f / 3.0f, 1.0f, 1.0f));
        assertEquals(0xFFFFFFFF, PaintColorPickerMath.hsvToArgb(0.5f, 0.0f, 1.0f));
        assertEquals(0xFF000000, PaintColorPickerMath.hsvToArgb(0.5f, 1.0f, 0.0f));
    }

    @Test
    void rgbToHsvRoundTripsWithVehiclePaintColor() {
        String[] samples = { "#ff0000", "#1e88e5", "#43a047", "#f4511e", "#8e24aa", "#334455" };
        for (String hex : samples) {
            RgbaColor parsed = VehiclePaintColor.parse(hex);
            assertNotNull(parsed);
            float[] hsv = PaintColorPickerMath.rgbToHsv(parsed.r(), parsed.g(), parsed.b(), 0.25f);
            int argb = PaintColorPickerMath.hsvToArgb(hsv[0], hsv[1], hsv[2]);
            assertEquals(hex, PaintColorPickerMath.toHex(argb));
        }
    }

    @Test
    void rgbToHsvPreservesFallbackHueForGrayscale() {
        float[] white = PaintColorPickerMath.rgbToHsv(1.0f, 1.0f, 1.0f, 0.42f);
        assertEquals(0.42f, white[0], 1e-5f);
        assertEquals(0.0f, white[1], 1e-5f);
        assertEquals(1.0f, white[2], 1e-5f);

        float[] black = PaintColorPickerMath.rgbToHsv(0.0f, 0.0f, 0.0f, 0.73f);
        assertEquals(0.73f, black[0], 1e-5f);
        assertEquals(0.0f, black[1], 1e-5f);
        assertEquals(0.0f, black[2], 1e-5f);
    }

    @Test
    void visibleConfigsOmitsBlankDefaultEntry() {
        List<String> configs = PaintColorPickerMath.visibleConfigs(
                Arrays.asList("", "   ", null, "base.pc", "sport.pc"));
        assertEquals(List.of("base.pc", "sport.pc"), configs);
        assertEquals(List.of(), PaintColorPickerMath.visibleConfigs(List.of()));
    }
}
