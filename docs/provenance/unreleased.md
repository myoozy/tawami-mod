# Unreleased source notes

See the [source overview and versioned records](../../SOURCE_PROVENANCE.md).

## Part assembly and powertrain deduplication

- **Path-qualified `.pc` slot keys & duplicate mounts.** Informed by public
  format-2 vehicle configuration layouts and black-box observations of
  multi-parent slot trees; path lookup precedence, untransformed part-mount
  deduplication in `JBeamAssembler`, and idempotent cross-part device
  deduplication in `PowertrainInputAssembler` are original Tawami designs
  covered by synthetic regression tests.

## COLLADA mesh naming

- **Exact-name precedence over cleaned suffixes.** Informed by black-box
  observations of COLLADA scenes containing both exact and `.NNN`-suffixed
  sibling nodes; `PureJavaColladaLoader` retains exact-named geometry over
  later suffixed aliases while keeping raw names addressable.

## Uniform emissive materials

- **Textureless `emissive` / `emissiveFactor` fallback.** Informed by public
  [Materials 1.5](https://documentation.beamng.com/modding/materials/materials_1.5/)
  property names and black-box observations of lamp glow materials authored
  without `emissiveMap`; HDR peak normalization and the textureless additive
  renderer path are Tawami designs covered by synthetic tests.
