# Changelog

## 0.1.0

- First release: meshoptimizer 1.3's simplifier in C# - `Simplify`, `SimplifyWithAttributes`, `SimplifyWithUpdate`,
  `SimplifySloppy`, `SimplifyPrune`, `SimplifyPoints` and `SimplifyScale`, with every option and vertex flag.
- Bit-exact with meshoptimizer 1.3 (built without fused multiply-add) on 3,790 reference cases, and passes
  meshoptimizer's own simplifier tests.
