# Configurable target scale

Status: In progress. Implementation commit: Pending.

## Goal
Allow the target truck to be scaled uniformly in both the renderer and physical collision model by a single CLI value.

## Implementation
- Add `--target-scale` to the launcher and shell wrapper, with default `1.0` and validation for positive finite values.
- Pass the scale through the launcher renderer and Isaac renderer process.
- Apply uniform scale to the custom USD model and built-in Isaac truck geometry.
- Apply the same scale to Isaac and PyBullet collision geometry and renderer contact bounds.
- Use one public behavior seam: `CliParser().parse(['--target-scale', '2'])` and target geometry/contact checks.

## Interface
`--target-scale <float>`: positive uniform X/Y/Z scale; default `1.0`. Example: `--target-scale 2.0`.

## Verification
- Focused CLI tests for default and valid/invalid scales.
- Focused geometry tests showing 2× bounds and contact behavior.
- Existing launcher and target-contact test suites.

## Scope
This adds uniform scaling only. It does not infer non-uniform scales or add a target-scale option to Godot custom scenes.

## Status
Implementation pending.
