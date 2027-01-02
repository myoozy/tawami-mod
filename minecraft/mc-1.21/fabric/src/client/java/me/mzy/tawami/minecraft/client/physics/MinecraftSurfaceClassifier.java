package me.mzy.tawami.minecraft.client.physics;

import it.unimi.dsi.fastutil.objects.Reference2ByteOpenHashMap;
import me.mzy.tawami.simulation.physics.GroundSurface;
import net.minecraft.block.Block;
import net.minecraft.block.BlockState;
import net.minecraft.block.Blocks;
import net.minecraft.registry.tag.BlockTags;
import net.minecraft.sound.BlockSoundGroup;

/**
 * Classifies Minecraft {@link BlockState}s into {@link GroundSurface} IDs with an
 * O(1) per-{@link Block} reference-identity cache (client thread only).
 */
final class MinecraftSurfaceClassifier {
    private static final byte UNMAPPED = -1;

    private final Reference2ByteOpenHashMap<Block> cache = new Reference2ByteOpenHashMap<>();

    MinecraftSurfaceClassifier() {
        cache.defaultReturnValue(UNMAPPED);
    }

    byte classify(BlockState state) {
        Block block = state.getBlock();
        byte cached = cache.getByte(block);
        if (cached != UNMAPPED) return cached;
        byte surface = computeSurface(state, block);
        cache.put(block, surface);
        return surface;
    }

    private static byte computeSurface(BlockState state, Block block) {
        // 1. Explicit vanilla blocks with distinct surface behavior
        if (block == Blocks.BLUE_ICE) return GroundSurface.BLUE_ICE;
        if (block == Blocks.ICE || block == Blocks.PACKED_ICE || block == Blocks.FROSTED_ICE) {
            return GroundSurface.ICE;
        }
        if (block == Blocks.SLIME_BLOCK || block == Blocks.HONEY_BLOCK) {
            return GroundSurface.SLIME;
        }
        if (block == Blocks.MUD || block == Blocks.MUDDY_MANGROVE_ROOTS
                || block == Blocks.SOUL_SAND || block == Blocks.SOUL_SOIL || block == Blocks.CLAY) {
            return GroundSurface.MUD;
        }
        if (block == Blocks.GRAVEL || block == Blocks.SUSPICIOUS_GRAVEL) {
            return GroundSurface.GRAVEL;
        }
        if (block == Blocks.GRASS_BLOCK || block == Blocks.MOSS_BLOCK
                || block == Blocks.MOSS_CARPET || block == Blocks.HAY_BLOCK) {
            return GroundSurface.GRASS;
        }
        if (block == Blocks.FARMLAND || block == Blocks.DIRT_PATH
                || block == Blocks.PODZOL || block == Blocks.MYCELIUM) {
            return GroundSurface.DIRT;
        }

        // 2. Vanilla block tags (also covers modded blocks that join standard tags)
        if (state.isIn(BlockTags.ICE)) return GroundSurface.ICE;
        if (state.isIn(BlockTags.SNOW)) return GroundSurface.SNOW;
        if (state.isIn(BlockTags.SAND)) return GroundSurface.SAND;
        if (state.isIn(BlockTags.LEAVES)) return GroundSurface.GRASS;
        if (state.isIn(BlockTags.DIRT)) return GroundSurface.DIRT;
        if (state.isIn(BlockTags.PLANKS) || state.isIn(BlockTags.LOGS)
                || state.isIn(BlockTags.WOODEN_SLABS) || state.isIn(BlockTags.WOODEN_STAIRS)) {
            return GroundSurface.WOOD;
        }

        // 3. Slipperiness fallback (catches custom slippery blocks from other mods)
        float slipperiness = block.getSlipperiness();
        if (slipperiness >= 0.985f) return GroundSurface.BLUE_ICE;
        if (slipperiness >= 0.90f) return GroundSurface.ICE;
        if (slipperiness >= 0.75f) return GroundSurface.SLIME;

        // 4. Sound-group fallback (catches untagged modded sand, gravel, mud, snow, grass, wood, metal)
        BlockSoundGroup sound = state.getSoundGroup();
        if (sound == BlockSoundGroup.SAND) return GroundSurface.SAND;
        if (sound == BlockSoundGroup.GRAVEL) return GroundSurface.GRAVEL;
        if (sound == BlockSoundGroup.MUD || sound == BlockSoundGroup.MUDDY_MANGROVE_ROOTS
                || sound == BlockSoundGroup.SOUL_SAND || sound == BlockSoundGroup.SOUL_SOIL) {
            return GroundSurface.MUD;
        }
        if (sound == BlockSoundGroup.SNOW || sound == BlockSoundGroup.POWDER_SNOW) {
            return GroundSurface.SNOW;
        }
        if (sound == BlockSoundGroup.GRASS || sound == BlockSoundGroup.MOSS_BLOCK) {
            return GroundSurface.GRASS;
        }
        if (sound == BlockSoundGroup.WOOD || sound == BlockSoundGroup.CHERRY_WOOD
                || sound == BlockSoundGroup.BAMBOO_WOOD || sound == BlockSoundGroup.NETHER_WOOD) {
            return GroundSurface.WOOD;
        }
        if (sound == BlockSoundGroup.METAL || sound == BlockSoundGroup.COPPER
                || sound == BlockSoundGroup.ANVIL || sound == BlockSoundGroup.NETHERITE) {
            return GroundSurface.METAL;
        }

        return GroundSurface.DEFAULT;
    }
}
