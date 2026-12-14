# M031 BSP SBOM scope and release readiness

- SBOM sync base: `14039966eeb207be101a34d1de4942fc09864af3`
- Formal source: `4dc3d5af62330f8a4366d2392c3b2f773200b3ab` (`V3.07.000-71-g4dc3d5af`)
- Release state: **blocked**
- Artifact closure: 45/45 Git-tracked `.a`, `.apk`, `.bin`, `.cat`, `.dll`, `.exe`, `.inf`, `.lib`, and `.sys` paths
- FreeRTOS aggregate: 171 files using `sha256-path-nul-content-nul-v1`

Durable exact-path and hash-bound license evidence is stored in `Document/SBOM/evidence/binary-license-database.json`. The reproducible FreeRTOS aggregate inventory is stored in `Document/SBOM/evidence/freertos-inventory.json`.

The two `*_SBOM_spdx.json` files are unsigned SPDX 2.3 review candidates derived from the corresponding CycloneDX snapshots, not separate scans or release approvals. Their hashes and source hashes are in the manifest's `spdxAlternatives`; the original CycloneDX files remain authoritative for format-specific metadata. Original component data, including evidence references and aggregate hashes, is retained in SPDX element comments. Aggregate directory hashes are not represented as hashes of individual files or archives. SPDX file entries include SHA-1 for specification conformance and SHA-256 for artifact integrity.

Run `python Document/SBOM/generate_spdx.py --check` to detect source or SPDX changes. When either CycloneDX source or a referenced artifact changes, regenerate both SPDX candidates and update their manifest hashes before release; the generator refuses to overwrite existing files. `NOASSERTION` preserves unresolved or unsupported license assertions and does not mean that no license applies. The candidates do not establish final package coverage for a particular customer or device.

FreeRTOS Kernel 10.4.3 is mapped to the NVD CPE dictionary using upstream source comparison documented in `Document/SBOM/components/TestSampleView/sca_freertos.md`.

Release remains blocked pending authoritative decisions for unresolved prebuilt-artifact licenses and Microsoft SDK provenance, final-candidate vulnerability scanning and coverage assessment, and an approved PSIRT/VEX assessment. Local scan, audit, and validation work products are not retained in the BSP repository. No `not_affected` assertion, PSIRT approval, release commit, or distribution commit is asserted.

Eight FMC IAP binaries were rebuilt as candidate artifacts; their build evidence is recorded in `Document/SBOM/evidence/fmc-iap-rebuild-evidence.json`. The external build archive must be retained for review. License verification and individual test coverage remain pending. The user confirmed the eight workspace hashes match the flashed files.

Three FMC IAP candidates use size-optimized builds; see `Document/SBOM/evidence/fmc-iap-size-optimization-evidence.json`. The original rebuild archive is historical for those three files. The optimized external archive must be retained. Linker settings do not enforce a 2 KiB limit; check load ranges after every build. The user reports passing hardware tests on all models in this context and confirmed the displayed workspace hashes match the flashed files. These statements were not independently verified; test procedures and individual coverage of the other five rebuilt binaries remain unconfirmed. License review remains pending.

FMC IAP source and runtime license investigation is in `Document/SBOM/evidence/fmc-iap-license-investigation.md`; its external IAR map audit archive and the original and size-optimized build archives must be retained. The investigation is not an approval; all eight BIN license decisions remain unresolved.

The eight unresolved FMC BIN components carry the CycloneDX expression `LicenseRef-Nuvoton-Proprietary` and the proposed license name `Nuvoton Proprietary`. Their `bsp:license-status` remains `unresolved`, the `LIC-01` release blocker and evidence links remain, and the SPDX conclusion is `NOASSERTION`. The name is not a license approval or confirmation that linked third-party runtime obligations are satisfied.
