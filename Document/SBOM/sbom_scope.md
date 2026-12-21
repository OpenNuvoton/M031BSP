# M031 BSP SBOM scope and release readiness

The Git root retains the current internal-test Product and TestSample
CycloneDX files (`M031BSP_Product_SBOM_cdx.json` and
`M031BSP_TestSample_SBOM_cdx.json`), SPDX files
(`M031BSP_Product_SBOM_spdx.json` and `M031BSP_TestSample_SBOM_spdx.json`),
and the manifest. Each scope has one SPDX JSON file and no detached `.sig`
file. The Product SPDX and CycloneDX remain unchanged; TestSample SPDX and
the corresponding CycloneDX installer mirrors have been updated. TestSample
CycloneDX was advanced to version 2, timestamped and re-signed with the same
internal-test key.

The historical M031-specific generation and test tools, four prior validation
reports and supporting evidence
are archived in the SVN version directory for the signed previous Git
revision `fdd6bb896d1e505ee9a6bdb242c077b4da58db3f`. Its historical SBOM inputs and evidence
come from Git commit `44a3250050e6fe065ddc488835de69e5daf54541`.
Reproduction also requires the input BSP commit and matching checkout files.
A shallow or offline checkout missing either commit cannot reproduce the files.
the older scripts in that historical commit are not the version used for
this delivery. The updated installer generator and tests are separately
retained validation artifacts, not included in this Git delivery or the
historical SVN archive. Reproduction requires those tools, their pinned
Git base and the matching checkout artifact bytes.
Signed SPDX source basenames refer to files at the historical commit, not
current files with the same names.

Evidence is archived in the SVN directory
`http://nthcrdvss01.nuvoton.com:9443/svn/SBOM/bsp/m031/V3.07.000-101-g44a32500/Document/SBOM/evidence/`.
Repository access is required. The manifest indexes all 15 evidence files by
SHA-256 and records SVN revision 68; use `svn cat -r 68` to retrieve that
revision and verify the corresponding hash. A bare URL identifies the archive
path, not an immutable revision. Archived reports refer to their historical
revision, not the current TestSample SPDX update.

The source identity and signed CycloneDX snapshots described below are
historical. The current internal-test review set uses BSP input commit
`be9f9d339547866b3958f680a7b61a76cce7657f`
(`V3.07.000-100-gbe9f9d33`); that input commit is not the eventual SBOM
generation or release commit. The review set is indexed by
`alignedInternalTestDelivery` in `M031BSP_SBOM_Manifest.json`. Reproducing
the M031-specific aligned SPDX and CycloneDX output requires the separately
retained tools; the standard MS00 generator alone does not reproduce this
SPDX. The manifest itself is unsigned. The SPDX JSON files have no detached
signatures, so detached-signature validation is not applicable and no SPDX
signature is claimed as valid. Any changed SPDX JSON requires an updated
manifest hash and separate format and semantic validation, not a detached
signature. The CycloneDX signatures remain embedded and use the internal-test
key only; they are not release approval. The public key is not included in
Git. Retrieve it from SVN revision 68 at
`http://nthcrdvss01.nuvoton.com:9443/svn/SBOM/bsp/m031/V3.07.000-101-g44a32500/Document/SBOM/m031bsp-internal-test-public.pem`
and verify its SHA-256
`5bbe466c739c4bcdfc94de5191ca0554c691966e2735afbb65f7ca49977d4147`
before verifying the CycloneDX signatures. Repository access and independent
verification of key ownership are required. Any prior SPDX signature-verification
result applies only to the signed previous revision, not this delivery.

The prior Giga `sbom-checker` v1.0.0 strict reports for the signed previous
revision report 3 errors and 0 warnings for each SPDX scope. Adding the source-backed
Nuvoton organization creator and verified upstream CMSIS 6.1.0 and jQuery
3.6.0 archive checksums removed the creator warning and those two package
errors. The remaining errors are missing package checksums for `MCU Driver`,
`M031 Device`, and `M031 StdDriver` in Product, and `MCU Test Sample`,
`M031 SampleCode`, and `FreeRTOS` in TestSample. No verified package archive
was established for those exact virtual or directory-scoped components.
Directory inventory hashes are not substituted for package artifact
checksums. The FreeRTOS upstream archive comparison is recorded as not
applicable in `http://nthcrdvss01.nuvoton.com:9443/svn/SBOM/bsp/m031/V3.07.000-101-g44a32500/Document/SBOM/evidence/package-artifact-checksums.json`.
Those archived results are historical records for the signed previous
revision, not new validation results for this delivery. The four reports are
preserved under SVN r69 and indexed by name and hash in the manifest; MS00's
`signatureVerified` field refers to the historical embedded CycloneDX
signatures, not SPDX detached signatures. Report target paths are normalized
to BOM basenames. Checksum evidence is also indexed in the manifest. The Giga
reports remain checker-failed; this delivery is not release-approved.

The archived NTIA Conformance Checker 6.1.0 report for the prior signed
revision reported the Product SPDX file
nonconformant and TestSample conformant to its 2021 NTIA profile; both were
nonconformant to its FSCT3-min and BSI profiles. These profile results are
not SPDX schema errors. They are historical and are not validation results
for this delivery. The aligned files have not been tested or
approved by WS, and the internal-test public key's owner has not been
independently verified.

The aligned candidates record the eight FMC BIN conclusions as Apache-2.0
per the user's report of WS's instruction. For `Nu_DFU.inf`, they retain the
header notice as `LicenseRef-libusbK-GNU-LGPL-version-unspecified` evidence
and conclude `LGPL-2.1-or-later` at the user's direction, adopting the
M2354BSP TestSample CycloneDX record for the same SHA-256. The M2354 SBOM's
referenced evidence file was not found in its cited commit, so the version
basis and applicable terms are not independently verified. The M2354 INF
Git blob is UTF-8 and has a different hash from the M031 UTF-16 file, though
their decoded text is identical. The two NUVPOS58 installers now have
conclusions for the installers themselves. The re-signed TestSample CycloneDX
mirrors these two conclusions and their limitations.

Aligned directory hashes use SHA-256 over each sorted repository-relative
UTF-8 path, NUL, the checked-out file bytes, and NUL. These are directory
inventory digests, not checksums of a distributed archive. Checkout
line-ending conversion affects byte-level hashes; a separate clean checkout
with the same checkout configuration reproduced the review set. Final
delivery-file checksums require the actual delivery files.

- SBOM sync base: `14039966eeb207be101a34d1de4942fc09864af3`
- Formal source: `4dc3d5af62330f8a4366d2392c3b2f773200b3ab` (`V3.07.000-71-g4dc3d5af`)
- Release state: **blocked**
- Artifact inventory: 45 Git-tracked `.a`, `.apk`, `.bin`, `.cat`, `.dll`, `.exe`, `.inf`, `.lib`, and `.sys` paths; 30 are individual SBOM components, 10 VCOM INF/CAT paths are represented at directory level, and 5 HID LIB paths are associated with their tool components.
- FreeRTOS aggregate: 171 files using `sha256-path-nul-content-nul-v1`

Durable exact-path and hash-bound license evidence is stored in `http://nthcrdvss01.nuvoton.com:9443/svn/SBOM/bsp/m031/V3.07.000-101-g44a32500/Document/SBOM/evidence/binary-license-database.json`. The reproducible FreeRTOS aggregate inventory is stored in `http://nthcrdvss01.nuvoton.com:9443/svn/SBOM/bsp/m031/V3.07.000-101-g44a32500/Document/SBOM/evidence/freertos-inventory.json`.

The CycloneDX SBOMs are signed with the `M031BSP-internal-test` key for internal testing only; this is not an approved release signing identity. Release and license review remain blocked.

The historical `*_SBOM_spdx.json` files at the historical source commit are unsigned SPDX 2.3 review candidates derived from the corresponding CycloneDX snapshots, not separate scans or release approvals. Their hashes and source hashes are in the manifest's `spdxAlternatives`; the historical CycloneDX files remain authoritative for format-specific metadata. Original component data, including evidence references and aggregate hashes, is retained in SPDX element comments. Aggregate directory hashes are not represented as hashes of individual files or archives. SPDX file entries include SHA-1 for specification conformance and SHA-256 for artifact integrity.

When either CycloneDX source or a referenced artifact changes, use the separately retained M031 tools to reassess the SPDX outputs and update their manifest hashes before release. `NOASSERTION` preserves unresolved or unsupported license assertions and does not mean that no license applies. The candidates do not establish final package coverage for a particular customer or device.

The candidate SPDXs use commit-pinned public source locations for 25 packages and PE version-resource copyright notices for 15 packages, supported by `http://nthcrdvss01.nuvoton.com:9443/svn/SBOM/bsp/m031/V3.07.000-101-g44a32500/Document/SBOM/evidence/spdx-package-source-locations.json`. The virtual root packages have no single identified download location. The `M031 StdDriver` package concludes Apache-2.0 from the SPDX identifiers and copyright notices in all 48 source headers; the path-and-content inventory digest is `84701cfd2bc3e8e0e6052abf985d2b5e0faf852e09cf0b8247460b98e2f46ca1`. The `Nu_DFU.inf` copyright field reproduces its own header. The unsigned CycloneDX candidates synchronize the source locations, copyrights and StdDriver conclusion; signed snapshots remain unchanged.

FreeRTOS Kernel 10.4.3 is mapped to the NVD CPE dictionary using upstream source comparison documented in `Document/SBOM/components/TestSampleView/sca_freertos.md`.

Release remains blocked pending authoritative decisions for unresolved prebuilt-artifact licenses and Microsoft SDK provenance, final-candidate vulnerability scanning and coverage assessment, and an approved PSIRT/VEX assessment. Local scan, audit, and validation work products are not retained in the BSP repository. No `not_affected` assertion, PSIRT approval, release commit, or distribution commit is asserted.

Eight FMC IAP binaries were rebuilt as candidate artifacts; their build evidence is recorded in `http://nthcrdvss01.nuvoton.com:9443/svn/SBOM/bsp/m031/V3.07.000-101-g44a32500/Document/SBOM/evidence/fmc-iap-rebuild-evidence.json`. Retaining the external build archive is recommended for traceability. License verification and individual test coverage remain pending. The user confirmed the eight workspace hashes match the flashed files.

Three FMC IAP candidates use size-optimized builds; see `http://nthcrdvss01.nuvoton.com:9443/svn/SBOM/bsp/m031/V3.07.000-101-g44a32500/Document/SBOM/evidence/fmc-iap-size-optimization-evidence.json`. The original rebuild archive is historical for those three files. Retaining the optimized external archive is recommended for traceability. Linker settings do not enforce a 2 KiB limit; check load ranges after every build. The user reports passing hardware tests on all models in this context and confirmed the displayed workspace hashes match the flashed files. These statements were not independently verified; test procedures and individual coverage of the other five rebuilt binaries remain unconfirmed. License review remains pending.

FMC IAP source and runtime license investigation is in `http://nthcrdvss01.nuvoton.com:9443/svn/SBOM/bsp/m031/V3.07.000-101-g44a32500/Document/SBOM/evidence/fmc-iap-license-investigation.md`. The unsigned follow-up `http://nthcrdvss01.nuvoton.com:9443/svn/SBOM/bsp/m031/V3.07.000-101-g44a32500/Document/SBOM/evidence/fmc-iap-license-follow-up.md` records later findings and distinguishes SPDX requirements from recommended evidence retention and distribution checks. Retaining the external IAR map audit, original build and size-optimized archives is recommended for traceability, unless a specific policy or customer requirement says otherwise. The investigations are not approvals; all eight BIN license decisions remain unresolved.

Historically, the eight unresolved FMC BIN components carried the CycloneDX expression `LicenseRef-Nuvoton-Proprietary` and the proposed license name `Nuvoton Proprietary`; the earlier SPDX conclusions were `NOASSERTION`. Their `bsp:license-status` remains `unresolved`, and the `LIC-01` release blocker and evidence links remain. The current SPDX Apache-2.0 conclusions follow the user-reported WS direction described above, not an independently verified notice in each BIN. The name is not a license approval or confirmation that linked third-party runtime obligations are satisfied.

The Test Sample SPDX adds seven archive-level runtime packages and 20 file-to-package `STATIC_LINK` relationships for the eight FMC IAP BINs. The separate unsigned CycloneDX candidate mirrors those runtime identities and dependencies; its per-edge `bsp:spdx-sync:static-link` properties distinguish static linkage from an external runtime load. The map paths, hashes, retained members, source and notice links, and limitations are in `http://nthcrdvss01.nuvoton.com:9443/svn/SBOM/bsp/m031/V3.07.000-101-g44a32500/Document/SBOM/evidence/fmc-iap-runtime-links.json` and the linked follow-up. Map archives remain external session artifacts; the IAR maps are from subsequent relinks whose BINs were reported byte-identical, not original build maps. No build-time runtime archive checksum or whole-archive license is asserted. These additions do not change the eight BIN license conclusions or the original signed snapshots.

The SPDX file `licenseComments` explicitly carries the user-requested CycloneDX label for these eight exact paths and hashes, records the user's confirmations of Nuvoton ownership and BSP delivery rights, and explains the `NOASSERTION` conclusion. The two IAR files also record the user's statement that the company purchased an IAR license and BIN distribution rights exist; the two Keil files record the user's confirmation of a purchased Keil license and the observed Microlib, application code and Cortex-M0 target. Applicable editions and terms have not been independently established. These confirmations are meaningful delivery-right evidence but do not identify a complete license expression for each linked binary. The M031 BSP README identifies Apache-2.0 for BSP files with third-party terms separate; the unsigned CycloneDX candidate records Apache-2.0 as supporting evidence for the Nuvoton sample portions, not a conclusion for each whole linked BIN. The SVN Nuvoton agreement is not established as applicable to these binaries. Neither supplies verified text for the proposed proprietary label. The label is therefore not presented as an SPDX license expression, and viewers that only display license expressions may still show `(none)`.

Ten VCOM INF/CAT paths are no longer individual SBOM components and are represented under `M031 SampleCode` at directory level, following the M2354 granularity. Their exact-path and hash-bound records, including original Git blob hashes for INF files, remain in the evidence database. Their `componentRef` identifies the former individual component; `sbomAggregateRef` identifies the current directory component. This does not establish that the directory's Apache-2.0 claim applies to these files, resolve their licenses, or confirm WS acceptance of this granularity. `LIC-01` remains blocking.

The signed-source DFU INF/CAT components carry the user-requested CycloneDX expression `LicenseRef-Microsoft-Software-License-Terms` as a candidate; no evidence currently establishes that it applies. The INF names `Nu_DFU.cat` as its catalog; local Authenticode verification reported a valid Nuvoton Technology Corporation signature. The user describes a Zadig-generated standard DFU INF driver, whose catalog was sent to CS00 for signing, and confirmed Nuvoton owns the CAT and may deliver it with the BSP or DFU driver. The CAT is not the INF; neither the signature nor Zadig's license alone establishes its license.

At the user's direction, the CAT's SPDX `licenseConcluded` uses `LicenseRef-Nuvoton-Software-License-Agreement`, matching the [NUC126BSP SPDX](https://github.com/OpenNuvoton/NUC126BSP/blob/2c62c03ab24a9da27c6b6cc78796232ccdfb42e8/nuc126bsp_TestSample_SBOM_spdx.json) for the same CAT SHA-256. The NUC126 SPDX includes the agreement text; it matches the previously retained text except for line endings and a final newline. The unsigned CycloneDX candidate records the same agreement as `concluded`. The source's earlier Microsoft candidate remains historical review information. `licenseInfoInFiles` remains `NOASSERTION`: the agreement text was not found inside the CAT. The precise applicable agreement edition and compliance with its distribution conditions have not been independently established. The root README's Apache-2.0 default and the three other same-hash BSP declarations remain context, not additional concluded licenses. See `http://nthcrdvss01.nuvoton.com:9443/svn/SBOM/bsp/m031/V3.07.000-101-g44a32500/Document/SBOM/evidence/dfu-cat-nuc126-spdx.md`. The original signed snapshot remains unchanged; the INF's conclusion and the ten aggregated driver files remain unresolved.

The CAT's primary and nested signatures, Windows trust checks and same-hash
published BSP comparison are documented in
`http://nthcrdvss01.nuvoton.com:9443/svn/SBOM/bsp/m031/V3.07.000-101-g44a32500/Document/SBOM/evidence/dfu-cat-signature-audit.md`. No Microsoft signer,
WHQL-specific signing EKU or repository HLK report was observed; this does not
rule out a separate submission or report.

The SPDX `licenseComments` preserve the DFU candidate label as historical review information. For the two NUVPOS58 X64/X86 installers, SPDX declares and concludes `LicenseRef-Nuvoton-Software-License-Agreement` for each installer itself: the public NUC123 forum ZIP contains the exact installer hashes, and OpenNuvoton M251BSP supplies the same two bytes beside its agreement. That agreement matches the retained M55M1 license text apart from line endings. The user reports that the author authorized both installers, and confirms that the included Microsoft DPInst and unidrv may be redistributed with them without an additional notice. The exact Microsoft file versions' terms have not been independently established; the installer conclusions do not establish embedded third-party licenses or complete distribution obligations. The signed TestSample CycloneDX now mirrors these conclusions and limitations. The Nuvoton agreement includes conditions on distribution and notices. See `http://nthcrdvss01.nuvoton.com:9443/svn/SBOM/bsp/m031/V3.07.000-101-g44a32500/Document/SBOM/evidence/nuvpos58-installer-investigation.md`; that evidence describes the earlier assessment and historical signed CycloneDX.

Separate Product and Test Sample CycloneDX review candidates synchronize all
corresponding SPDX license fields and comments as `bsp:spdx-sync:*` properties,
with a file name and SHA-256 reference to each full SPDX document and its
extracted license text. Ten original file license expressions are preserved
as historical candidate properties. The CAT has the user-directed Nuvoton
agreement as a native concluded license, supported by the same-hash NUC126
SPDX; agreement edition and distribution compliance remain unverified.
Existing package licenses are explicitly
marked `declared` in the native CycloneDX license field, not concluded.
The actual `Nu_DFU.inf` notice is also represented as
native CycloneDX license evidence without declaring a concluded license.
Component identity, version, path, hashes and dependencies are retained;
superseded CAT license-review properties are labeled as signed-source
information. The candidate BOMs have their own
serial numbers and are unsigned; the original internal-test-signed CycloneDX
snapshots remain unchanged. These candidates are not release approved and
viewers that ignore custom properties may not display the synchronized
information. Relevant review comments are also included in the native
component description, but a viewer may still show an absent license as
`(none)` or hide the description; actual viewer behavior has not been tested.
The M031-specific historical comparison tool is retained outside this Git
delivery.

The three Microsoft co-installer packages declare and conclude the CycloneDX `LicenseRef-Microsoft-Software-License-Terms` in SPDX. Microsoft [identifies the redistributable package](https://learn.microsoft.com/en-us/windows-hardware/drivers/wdf/installation-components-for-kmdf-drivers), and its [signed WDF 8.0.0.0 MSI](https://go.microsoft.com/fwlink/p/?LinkID=253170) has SHA-256 `29314207814ce9d5d73695f7e9239539cf37c79e750b9d5ea5a5ef5487a583d6`. Its `License.rtf` (SHA-256 `68421cbf5aff522e2660d812220458b475dfee6d2e66363cf66c7144e956529e`) supplies the terms, and x86 `redist.txt` (SHA-256 `215d0f7bcc12a13512a55fd0450b225c7481bf40392d9221d2a61d1d8723fa07`) lists both DLLs. The SPDX extracted text contains selected short excerpts, not the full terms; consult the MSI for the complete agreement and its distribution conditions. The MSI x86 WDF DLL SHA-256 is `c7649879a10c9332fc0f9744c7e3224647aee9e7e62c7e21cf9e987462e3dd06` and the x86 WinUSB DLL SHA-256 is `ebe3b7708dd974ee87efed3113028d266af87ca8dbae77c47c6f7612824d3d6c`, matching the three BSP paths. Both BSP WDF DLLs, including the one in `amd64`, are identical x86 PE files; the MSI x64 WDF file is different. This license conclusion does not establish that all distribution requirements are met or resolve the architecture discrepancy.

The user stated that the x86 DLL in the `amd64` directory is not a problem and has been validated in practice. This is the user's reported result, not an independently performed test; the test environment was not provided. `Nu_DFU.inf` points its amd64 source entry to that directory and has a generic `.NT.CoInstallers` section, but no separate `.NTAMD64.CoInstallers` section. The selected installation path and any resulting runtime impact have not been independently tested; no failure is asserted and the DLL has not been replaced.

The `Nu_DFU.inf` file itself contains the notice `; Copyright (c) 2011-2012 libusbK (GNU LGPL)`. SPDX `licenseInfoInFiles` records it as `LicenseRef-libusbK-GNU-LGPL-version-unspecified` with the exact notice as extracted text. The same notice appears in the upstream [libwdi 1.3.0 / Zadig 2.3 template](https://github.com/pbatard/libwdi/blob/v1.3.0/libwdi/libusbk.inf.in); neither notice specifies an LGPL version. The aligned candidate's `LGPL-2.1-or-later` conclusion is explicitly adopted from the same-hash M2354 SBOM record at commit `6fa7006571493f6ed58cf8048e055902cdbdac57`, not inferred from the header. Its referenced evidence ID `windowsdriver-nu-dfu-inf.md-deae0defba8d8bf6fc3323953dca65edf951b79e17b2564a640be8b4fea91754` was not found in that commit tree, so the basis is not independently verified. The M2354 Git blob is UTF-8, SHA-256 `00d4a0a5cbaa3237052b50c5feeb398506b83f72d6ad53d6adf8420544dcfc96`; its decoded lines match the M031 UTF-16 file (SHA-256 `b432a5cc7275d15d3fd05050642b6184fff94a8b9140ccc80ca15aa375cdd869`). This decision applies only to the INF and not the CAT, co-installers, or other package files.

The five HID LIB paths are no longer individual SBOM components; their unresolved, exact-path and hash-bound records are associated with the relevant HID tool component in the evidence database. Their `componentRef` identifies the former individual component; `sbomAggregateRef` identifies the associated tool. The association does not establish that the tool executable contains each library or that the executable's Apache-2.0 claim applies to the libraries. Microsoft SDK provenance and redistribution terms remain unconfirmed, and `LIC-02` remains blocking.

The SPDX declaration and conclusion for `SampleCode/StdDriver/USBD_Micro_Printer/Windows driver/NuvPos58_Driver.exe` use `LicenseRef-Nuvoton-Software-License-Agreement`: M55M1 provides a byte-identical executable (SHA-256 `911e4c166fe9b06c8e2e31ab46b56ef662c43cba208d2088ca1d41c6d584e183`) beside its `LICENSE.md`. The exact license text is preserved at `http://nthcrdvss01.nuvoton.com:9443/svn/SBOM/bsp/m031/V3.07.000-101-g44a32500/Document/SBOM/evidence/licenses/nuvpos58-m55m1-LICENSE.md` (SHA-256 `aa736bbf56948b7e7b4cd667a1d277b828545cde427a27bc772c2598b8547f10`). This conclusion does not resolve separate third-party obligations. The M031 directory itself does not contain the license file asserted by the earlier evidence. Other artifacts do not inherit this conclusion.

The M55M1 source paths were `SampleCode/StdDriver/USBD_MicroPrinter/Windows driver/NuvPos58_Driver.exe` and its sibling `LICENSE.md`; both were tracked and unmodified at observed M55M1 HEAD `9655e29deaeba90d412f452685f8445e56961b3f`. The license text differs from the agreement in the M031 SVN package.

Separate SPDX directory candidates derive from the original SPDX and CycloneDX
snapshots; they do not replace them or describe a released archive. CMSIS,
M031 Device, and M031 SampleCode use component-level representation with
`filesAnalyzed: false`, rather than a complete File inventory. The identified
jQuery copies are represented by a separate MIT package. Identified SampleCode
exceptions remain File entries, including the eight FMC BINs; WS directed
their Apache-2.0 conclusions, which are not inferred from the BINs or extended
to linked runtimes. Two printer PDFs, ten VCOM files and a sample ISO remain
in SampleCode scope but are not individually listed; their licenses remain
unresolved. VCOM paths, hashes and unresolved status remain in
`http://nthcrdvss01.nuvoton.com:9443/svn/SBOM/bsp/m031/V3.07.000-101-g44a32500/Document/SBOM/evidence/binary-license-database.json`.

The Test Sample directory candidate omits seven runtime packages and their
static-link relationships to align with the original CycloneDX scope. This
does not imply those links are absent or resolve their licensing; the original
SPDX and `http://nthcrdvss01.nuvoton.com:9443/svn/SBOM/bsp/m031/V3.07.000-101-g44a32500/Document/SBOM/evidence/fmc-iap-runtime-links.json` retain the
evidence. The hash-verified FreeRTOS V7.4.0 sample `FreeRTOSConfig.h` and
`ParTest.c` have manually assessed `GPL-2.0-only WITH freertos-exception-2.0`
conclusions. The corresponding upstream release text differs from the SPDX
exception by an apostrophe, so this is not a strict text match or legal
approval; `licenseInfoInFiles` remains `NOASSERTION`. Each File comment records
the evidence and limitation. The V10.0.0 sample `main.c` retains its separate
MIT-style LicenseRef.

The standalone SPDX directory candidate preserves `NOASSERTION` for
`Nu_DFU.inf` and its file-notice evidence. The separate aligned Product and
TestSample pair adopts the M2354 same-hash `LGPL-2.1-or-later` conclusion
for this INF only; the manifest and SPDX comment record that the cited
evidence file was not found and the basis remains independently unverified.
The original signed CycloneDX snapshot retains its historical Microsoft
candidate label unchanged. The historical signed CycloneDX retained
`NOASSERTION` SPDX mirrors for the two NUVPOS58 installers; the current
re-signed TestSample CycloneDX mirrors the SPDX conclusions.

Historical detached SPDX signatures used base64-encoded DER ECDSA P-256/SHA-256
over exact JSON bytes. They are not included in this delivery, and any prior
signature-verification result applies only to the signed previous revision.
Detached-signature validation for the current SPDX files is not applicable.
Product CycloneDX retains its signature and TestSample has a new embedded
signature using the same internal-test key; neither is release approval.
A changed SPDX file requires an updated
manifest hash and format/semantic validation. Independently confirm the
internal-test public key identity before trusting the CycloneDX signatures;
the other release blockers above remain applicable.
