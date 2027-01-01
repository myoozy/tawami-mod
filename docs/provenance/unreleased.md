# Unreleased source notes

See the [source overview and versioned records](../../SOURCE_PROVENANCE.md).

## Part assembly and powertrain deduplication

- **Path-qualified `.pc` slot keys & duplicate mounts.** Informed by public
  format-2 vehicle configuration layouts and black-box observations of
  multi-parent slot trees; path lookup precedence, untransformed part-mount
  deduplication in `JBeamAssembler`, and idempotent cross-part device
  deduplication in `PowertrainInputAssembler` are original Tawami designs
  covered by synthetic regression tests.
