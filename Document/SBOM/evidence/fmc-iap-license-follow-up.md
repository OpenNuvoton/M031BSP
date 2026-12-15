# FMC IAP binary provenance and license investigation: follow-up

This follow-up supplements `fmc-iap-license-investigation.md`, which is
preserved unchanged because its hash is referenced by signed CycloneDX
snapshots. Where that historical investigation describes approval or evidence
retention as mandatory, the practical distinctions below supersede that
wording; no company or customer policy is inferred.

Status: evidence for review; not a legal or release approval. The user
confirmed Nuvoton ownership of the eight BINs and that they may be delivered
with the BSP ("可隨BSP交付"). This does not imply ownership of third-party
runtime components linked into them.
This confirmation applies to the exact hashes below; it does not identify
license terms or determine compliance with third-party runtime conditions.
The user also confirmed that Nuvoton purchased Keil and IAR licenses, and
confirmed IAR BIN distribution rights. These are recorded as user-provided
facts and may be relied on as such; they do not identify the precise license
editions or a complete license expression for the linked binaries.
The eight SPDX file license conclusions remain `NOASSERTION`.

## Artifact and build evidence

These are the current workspace bytes, not the original release BINs. The user
reported that all models passed hardware tests and that the eight previously
displayed SHA-256 values match the files actually flashed. Neither statement
was independently verified. Details are in
`Document/SBOM/evidence/fmc-iap-hardware-test-report.json`.

| Variant | Build | BIN SHA-256 | Link evidence |
|---|---|---|---|
| RegBased | GCC | `107484331c6395c8b5c0a066065b49c3d1c9deb67179b0ed22017a203b12cfe3` | Original build archive, `maps/RegBased-GCC.map` |
| RegBased | IAR | `33dfa206319d0da55862a21e7c8e1c5f5e58cbe949071e3a1f3e84cf34313cc4` | IAR map audit archive, `RegBased.map` |
| RegBased | Keil | `84d9ee72a1e9899724d2dfbc4940b29fd587e38219ec44b4eb35333b653fcae9` | Size-optimized archive, `RegBased-KEIL/map.map` |
| RegBased | VSCode GNU | `29c0b2e2c74bb4ab27bd450364e09ae06dcd6194d59bd77e7153904ad47c1880` | Original build archive, `maps/RegBased-VSCode.map` |
| StdDriver | GCC | `4f2062007e86f79bf1808cdbcf6e6a4a7fb13800cdf9025611a44f7a5b79c087` | Original build archive, `maps/StdDriver-GCC.map` |
| StdDriver | IAR | `538ca33feacb989637a1fe6b4cbce51331d85a63d9196ff4c199441d68bf971b` | IAR map audit archive, `StdDriver.map` |
| StdDriver | Keil | `56f06ee8e6fcf27df8315f7e9bc79809df108333b05c9ca8a5db7556110adb21` | Size-optimized archive, `StdDriver-KEIL/map.map` |
| StdDriver | VSCode GNU | `4f2062007e86f79bf1808cdbcf6e6a4a7fb13800cdf9025611a44f7a5b79c087` | Size-optimized archive, `StdDriver-VSCode/map.map` |

Original build archive: `M031-FMC-IAP-rebuilt-candidates.zip`, SHA-256 is
recorded in `fmc-iap-rebuild-evidence.json`. The original Keil maps and
StdDriver VSCode map describe superseded candidates, not the current BINs.
Size-optimized archive: `M031-FMC-IAP-size-optimized-evidence.zip`, SHA-256 is
recorded in `fmc-iap-size-optimization-evidence.json`. Both archives are
external session artifacts; retaining them is recommended for traceability.

On review, all three archive hashes matched their evidence records. Each of the
eight current BIN hashes matched both its table entry and the corresponding BIN
in the applicable original or size-optimized archive. The GNU maps were checked
in the load-address section, excluding discarded sections. The IAR map archive
contains maps only; the byte-identical relink BIN observation below is recorded
by the earlier audit, not independently reproduced by this review.

The original IAR builds did not emit maps. The archived IAR map audit consists
of a subsequent relink using the retained original object files, compiler
8.42.1 and original link options with `--map` added. Each relinked ELF was
converted with `ielftool`; the resulting BIN was byte-for-byte identical to
the current respective IAR BIN. This does not claim that the map was produced
during the original build.

- IAR map audit archive: `M031-FMC-IAP-IAR-map-audit.zip`
- Archive SHA-256: `475cb9b0f74c955f03de68bd3d14d7e243e6b6a37dcd9fac9f5d4265fb9a7f1a`
- `RegBased.map` SHA-256: `118c3f19222a00f69687dc5748cbacc0c430314fab72e6a6a477f59978d71c9d`
- `StdDriver.map` SHA-256: `233067a32fd70b4f85b466704960127eae598e56a9a5813871098bf57b07cda7`

The two GCC/Eclipse BINs were manual reconstructions using project settings,
not Eclipse-managed builds. Baseline inputs and changed optimization settings
are recorded by hash in the two build-evidence JSON files; those records do
not establish the hash of every external compiler, pack, or runtime library
at the time of building.

## Source and linked components

- The user identified the firmware as compiled Nuvoton sample code. Repository
  `README.md` states M031 BSP files are Apache-2.0, with third-party terms
  specified separately. Both `FMC_IAP` LDROM main C files and
  `Library/Device/Nuvoton/M031/Source/system_M031Series.c` carry Apache-2.0
  identifiers. The StdDriver `fmc.c` and `sys.c` also carry Apache-2.0
  identifiers; not every object is necessarily retained in every output.
  Relevant startup assembly files identify Nuvoton copyright but do not
  themselves include an SPDX identifier; the repository-level statement is
  evidence of the default, not an independent review of third-party origins.
  CMSIS `core_cm0.h` identifies Arm copyright and Apache-2.0.
- The four GNU outputs use Arm GNU 14.3.1. The currently installed compiler
  identifies itself as Arm GNU Toolchain 14.3.Rel1, build arm-14.174. Its
  installation manifest declares a Windows package SHA-256 of
  `864c0c8815857d68a1bbba2e5e2782255bb922845c71c97636004a3d74f60986`;
  this matches the checksum published by Arm for the 14.3.rel1 Windows
  x86-64 `arm-none-eabi.zip` release. The original package and its signature
  were not independently recovered or verified, and the installed runtime
  library bytes were not captured at the original build time.
  Their map load-address sections identify retained members of `libgcc.a`
  (`_udivsi3.o`, `_dvmd_tls.o`), `libc_nano.a` (`libc_a-exit.o`,
  `libc_a-findfp.o`, `libc_a-init.o`, `libc_a-memset.o`) and `libnosys.a`
  (`_exit.o`).
  Newlib contains multiple copyright and license notices, so the exact
  source/version and notices applicable to the retained members still need
  review. The GCC Runtime Library Exception is conditional on the relevant
  file's notice and eligible compilation; it is not a blanket license for
  every library in the toolchain. The upstream GCC 14.3
  [`lib1funcs.S`](https://github.com/gcc-mirror/gcc/blob/releases/gcc-14.3.0/libgcc/config/arm/lib1funcs.S)
  identifies GPL-3.0-or-later with the GCC Runtime Library Exception 3.1 for
  that file. This is relevant division-runtime source evidence, not proof that
  the installed archive was built from unmodified upstream bytes. Newlib's
  [license overview](https://sourceware.org/newlib/COPYING.NEWLIB) states that
  individual files can carry different terms; identify the source revision
  and notices for retained Newlib and libnosys members before assembling
  final notice material.
- Both Keil outputs use Arm Compiler 6.22 and their maps identify members of
  `mc_p.l` (Arm Microlib), including nonzero code from `uidiv_div0.o`,
  `init.o`, and `handlers.o`. Installed Keil `license_terms/redistributables.txt`
  SHA-256: `0992315d796a924ac731e68c71acdcf89b733dd0db65546e65fa28eb0923c6f9`.
  Its target-library terms allow redistribution only as object code compiled
  and linked into a qualifying software application with substantial
  additional functionality, and impose further conditions. Whether the
  standalone example BINs and intended BSP distribution satisfy those
  conditions needs to be checked against the actual distribution.
- Both IAR outputs use IAR 8.42.1 and the relink maps identify `dl6M_tlf.a`,
  `rt6M_tl.a`, and `shb_l.a`: both maps list `exit.o` and `low_level_init.o`
  in the first, seven startup/division/initialization members in the second,
  and `exit.o` in the third. The installation directory identifies a
  **BETA** build; that name alone does not establish whether the license was
  an evaluation license. The installation's
  `common/doc/licenses/SoftwareLicenseAgreement.pdf` SHA-256 is
  `946d75f2c147f6d3f5a419ef4f44fe7c8122b6edd2f03be9231445c186826c1e`.
  Its section 3.12 restricts an evaluation license to testing and evaluation.
  A subsequent read-only IAR Light License Manager query identifies the
  8.42.1 BETA product as using a network license and finds a matching network
  license entry. A user-provided License Details screenshot shows the compiler,
  linker and library source features as `Network` with `PERMANENT` expiry.
  The screenshot reflects the displayed current state, not the entitlement at
  build time. Two subsequent user-provided limitation dialogs for the compiler
  and linker state that the license is limited to specific cores; neither
  dialog lists the covered cores.
  The license details screenshot contains sensitive information and is not
  included in this repository. Permanent
  expiry and network license type do not independently establish the agreement
  terms in effect at build time. The user has confirmed company IAR licensing
  and BIN distribution rights; this statement is not a determination of the
  exact agreement or its notice obligations. Review
  the agreement and conditions covering the runtime objects and intended
  distribution. The separately installed
  `IARSourceLicense.txt` (SHA-256
  `8496a901910e7938d17779ceb74678803b35634229c58c3186f5783cd9d71df1`)
  expressly covers startup code, `low_level_init.c`, and some other low-level
  runtime files. It permits source and binary redistribution subject to its
  conditions, including use of the source with IAR Embedded Workbench; it
  does not by itself establish the license of every archive member. The
  installation has similarly named source files, but byte-for-byte linkage
  between those files and the original runtime archives was not established.

## Runtime source and notice follow-up

[Arm's 14.3.rel1 release notes](https://gitlab.arm.com/tooling/gnu-toolchains-for-arm/-/raw/releases/14.3.rel1/release_notes.md)
identify GCC vendor revision `c6ee55bf5766d1d38e57d92e3a757fde4722d55d`
and Newlib/Newlib-nano revision `2f43c4b625a1f72dc794144c799bfa4d9e812716`;
Newlib is described as based on trunk, not a numbered release. The recorded
compiler version and current installation match this release designation.
The installed toolchain's manifest reports the Windows ZIP hash previously
noted, but the original ZIP and build-time archives were not retained or
independently verified. The current archives are therefore observations, not
proof of the exact library bytes linked at build time:

| Installed v6-m/nofp archive | Current SHA-256 |
|---|---|
| `libgcc.a` | `3d3b070602999b21ea243eb4a834896d739642498aecdd35cc36515616485241` |
| `libc_nano.a` | `bd953e6117b68728effa1d2bf010425712f995b8322152a2b564e97789ba0e0e` |
| `libnosys.a` | `5aec48e0631824ee994cb37bb5d7211577f35cbcd1a03c90b921ebce45c63ba8` |

The four GNU maps contain the same seven retained members. The following
source associations use the official release revisions and names in the maps;
they are not a build-time source-to-object hash proof:

| Retained member | Applicable source evidence and distribution follow-up |
|---|---|
| `libgcc.a(_udivsi3.o)`, `libgcc.a(_dvmd_tls.o)` | The currently installed members identify `lib1funcs.S` in debug strings. The [vendor revision's source](https://gnu.googlesource.com/gcc/+/c6ee55bf5766d1d38e57d92e3a757fde4722d55d/libgcc/config/arm/lib1funcs.S) states GPL-3.0-or-later with GCC Runtime Library Exception 3.1. Preserve the GPL and exception texts and applicable notices; the exception requires an eligible compilation and does not determine the licensing of independent modules. |
| `libc_nano.a(libc_a-findfp.o)` | Candidate [`findfp.c`](https://sourceware.org/git/?p=newlib-cygwin.git;a=blob_plain;f=newlib/libc/stdio/findfp.c;hb=2f43c4b625a1f72dc794144c799bfa4d9e812716) carries a specific University of California notice. Its conditions require reproducing its copyright and notice, acknowledging UC Berkeley in related documentation or other materials, and not using the university name for endorsement without permission. Do not replace this specific notice with a generic BSD label. |
| `libc_nano.a(libc_a-init.o)` | Candidate [`init.c`](https://sourceware.org/git/?p=newlib-cygwin.git;a=blob_plain;f=newlib/libc/misc/init.c;hb=2f43c4b625a1f72dc794144c799bfa4d9e812716) permits redistribution subject to preservation of its CodeSourcery copyright and permission notice in copies. |
| `libc_nano.a(libc_a-exit.o)` | Candidate [`exit.c`](https://sourceware.org/git/?p=newlib-cygwin.git;a=blob_plain;f=newlib/libc/stdlib/exit.c;hb=2f43c4b625a1f72dc794144c799bfa4d9e812716) contains a UC copyright and an unexpanded historical notice marker; confirm the applicable complete notice from the release source package before assigning a license. |
| `libc_nano.a(libc_a-memset.o)` | Candidate [`memset.c`](https://sourceware.org/git/?p=newlib-cygwin.git;a=blob_plain;f=newlib/libc/string/memset.c;hb=2f43c4b625a1f72dc794144c799bfa4d9e812716) has no explicit license in the file; examine the release's [COPYING.NEWLIB](https://sourceware.org/git/?p=newlib-cygwin.git;a=blob_plain;f=COPYING.NEWLIB;hb=2f43c4b625a1f72dc794144c799bfa4d9e812716) and applicable notices, rather than inventing a file-specific license. |
| `libnosys.a(_exit.o)` | Candidate [`_exit.c`](https://sourceware.org/git/?p=newlib-cygwin.git;a=blob_plain;f=libgloss/libnosys/_exit.c;hb=2f43c4b625a1f72dc794144c799bfa4d9e812716) has no explicit license notice; examine the release's [COPYING.LIBGLOSS](https://sourceware.org/git/?p=newlib-cygwin.git;a=blob_plain;f=COPYING.LIBGLOSS;hb=2f43c4b625a1f72dc794144c799bfa4d9e812716) and any applicable notices. |

The applicable notice texts and disclaimers must accompany a distribution
where required; links and this summary are not substitutes. These candidate
source notices are not yet a complete or verified notice bundle for the BINs.
Both COPYING files state that their listed copyright notices apply throughout
the respective subdirectory unless otherwise noted in a source file. They
collect multiple notices, including notices explicitly limited to other
targets. In particular, the `COPYING.NEWLIB` LGPL notice is marked for Linux
targets only, while `COPYING.LIBGLOSS`'s GPL-with-exception notice is marked
for specific sparc-leon, crx and cr16 targets only; neither target restriction
matches these Arm bare-metal builds. The lists do not establish which
additional, non-target-limited notices belong to each of the candidate files,
or whether the candidates match the originally linked object bytes.

### Newlib notice source index for the four GNU BINs

The original license notices and disclaimers are available at these pinned
upstream source links. These are a review index, not a complete notice bundle
and not proof that the notices have been included in a distribution.

| Retained member | Pinned source of notice or applicable default | Assessment |
|---|---|---|
| `libc_a-findfp.o` | [`newlib/libc/stdio/findfp.c`](https://raw.githubusercontent.com/RTEMS/sourceware-mirror-newlib-cygwin/2f43c4b625a1f72dc794144c799bfa4d9e812716/newlib/libc/stdio/findfp.c) | Its header contains the original 1990 UC copyright, permission, Berkeley acknowledgement, non-endorsement and warranty disclaimer. The matching source name is a reasoned association from the map, not a binary source hash. |
| `libc_a-init.o` | [`newlib/libc/misc/init.c`](https://raw.githubusercontent.com/RTEMS/sourceware-mirror-newlib-cygwin/2f43c4b625a1f72dc794144c799bfa4d9e812716/newlib/libc/misc/init.c) | Its header contains the original 2004 CodeSourcery copyright, permission and warranty disclaimer. Its source name is a map-based association. |
| `libc_a-exit.o` | [`newlib/libc/stdlib/exit.c`](https://raw.githubusercontent.com/RTEMS/sourceware-mirror-newlib-cygwin/2f43c4b625a1f72dc794144c799bfa4d9e812716/newlib/libc/stdlib/exit.c), [COPYING.NEWLIB](https://raw.githubusercontent.com/RTEMS/sourceware-mirror-newlib-cygwin/2f43c4b625a1f72dc794144c799bfa4d9e812716/COPYING.NEWLIB) | The file retains an unexpanded historical placeholder. Its text must not be replaced with a guessed notice; check the default notices and source provenance. |
| `libc_a-memset.o` | [`newlib/libc/string/memset.c`](https://raw.githubusercontent.com/RTEMS/sourceware-mirror-newlib-cygwin/2f43c4b625a1f72dc794144c799bfa4d9e812716/newlib/libc/string/memset.c), [COPYING.NEWLIB](https://raw.githubusercontent.com/RTEMS/sourceware-mirror-newlib-cygwin/2f43c4b625a1f72dc794144c799bfa4d9e812716/COPYING.NEWLIB) | No file-specific notice was found; the upstream default list contains several distinct notices, and their precise application is not established by the member name. |
| `libnosys.a(_exit.o)` | [`libgloss/libnosys/_exit.c`](https://raw.githubusercontent.com/RTEMS/sourceware-mirror-newlib-cygwin/2f43c4b625a1f72dc794144c799bfa4d9e812716/libgloss/libnosys/_exit.c), [COPYING.LIBGLOSS](https://raw.githubusercontent.com/RTEMS/sourceware-mirror-newlib-cygwin/2f43c4b625a1f72dc794144c799bfa4d9e812716/COPYING.LIBGLOSS) | No file-specific notice was found; the upstream default list contains several distinct notices. Target-restricted notices must not be attributed to this Arm object merely because they occur in the list. |

The raw original notices at the pinned links are required for an accurate
redistribution notice; the summaries here are not substitutes. Other
non-target-limited default notices and any incorporated headers remain to be
assessed; this index does not establish a complete, ready-to-ship notice list.

For practical handling, the source links above identify the original
copyright, permission and disclaimer texts for `findfp.c` and `init.c`
directly; the retained member names are common to all four GNU BINs. The
`exit.c`, `memset.c` and `libnosys/_exit.c` source links and corresponding
default notice files are also pinned, but they do not identify a unique
complete file-specific notice for those members. Do not treat the Linux-only
or non-Arm-target notices as applicable merely because they occur in those
default lists. No historical archive hash, complete commercial contract, or
additional legal approval is assumed to be a universal prerequisite for
recording or delivering these user-confirmed BINs.

### Keil target-library condition check

The local Keil `license_terms/redistributables.txt`, SHA-256
`0992315d796a924ac731e68c71acdcf89b733dd0db65546e65fa28eb0923c6f9`,
is the source for this condition-by-condition check. It lists target C
libraries in the compiler's `lib/armlib` and restricts their distribution to
object code in qualifying applications.

| Condition | Evidence and result |
|---|---|
| Object code compiled and linked by Arm Compiler for Embedded | Both current BINs match the size-optimized evidence archive. Its maps identify Arm Compiler for Embedded 6.22 `armlink` and nonzero `mc_p.l` object sections; satisfied for the recorded build. |
| Application developed by the licensee or permitted users, with substantial additional functionality | Both maps retain nonzero `ldrom_main.o` application code alongside Microlib. The source initializes clocks and UART, accepts a key, remaps the FMC vector to APROM, and resets. The BINs contain the corresponding sample banner and APROM prompt. These are real non-library functions and support the requirement, but whether this small demonstration meets the contractual word “substantial” for the intended distribution remains a judgment, not established by byte counts alone. |
| Execution only on Arm-licensed processors | Both Keil projects target `M032SE3AE` and `Cortex-M0`; [Nuvoton's product page](https://www.nuvoton.com/products/microcontrollers/arm-cortex-m0-mcus/m031-series/) describes M031/M032 as Cortex-M0 based. This supports the intended target; an actual downstream use on another processor is not controlled by the map. |
| Valid application copyright notices and preservation of library notices | The LDROM source headers identify Nuvoton copyright, and the BSP root identifies Apache-2.0 for BSP files with third-party terms separate. The currently installed `mc_p.l` contains a 2006 ARM Limited copyright notice; the checked retained-member candidates do not individually show it as printable text. These observations do not establish that the final delivered application preserves all required notices. |
| Do not use Arm or its licensors' names, logos or trademarks to market the application | The source and map do not establish how the final application will be marketed; check the actual distribution and promotional material. |
| Downstream redistribution limited to customers and authorized distributors, as part of applications and under the same conditions | The user has confirmed these BINs may be delivered with the BSP. The available repository does not establish downstream license terms, recipient categories, or subsequent redistribution restrictions; check the actual distribution terms rather than assuming compliance. |

The APROM sample separately demonstrates loading and verifying an LDROM image;
that functionality must not be attributed to the LDROM BIN alone. No new
confirmation of the user's existing IAR entitlement or eight-BIN delivery
statement is required by this check.

The installed Keil MDK `license_terms/license.rtf`, SHA-256
`6dcbd1d397def6bd6d5a898741d00170cd93c06d0bf74e5e3b5832bf84acd12f`,
and `supplementary_terms.txt`, SHA-256
`e6c4c787aed6c731f7b3f620bbc9b968507b0a5d48c93e13bce0853e7c1eb582`,
were also reviewed. The retained build logs identify Arm Compiler 6.22 at
the same Keil installation; this does not establish which license edition or
order-specific terms governed the original builds.

The EULA's sections 2.2 and 3.1 make permitted redistribution subject to
the applicable redistributables file and special conditions. Section 3.1
addresses downstream contractual obligations, Arm branding, and preserving
copyright notices. Section 3.2 restricts distribution of software developed
under a non-commercial-use license; the supplementary file also has specific
MDK-Community conditions. These restrictions are conditional: the available
evidence does not establish that either build used a non-commercial or
Community license. In particular, a free-of-charge tool is not by that fact
alone proven to be a non-commercial-use license under the EULA.

For these two BINs, the map/source evidence supports object-code linkage,
actual application functionality and the intended Cortex-M0 target. It does
not objectively settle whether the full conditions on substantial additional
functionality, notices, marketing, downstream terms and the applicable
license edition are met. The user's confirmation that both BINs may be
delivered with the BSP remains recorded; it is not itself a claim that each
specific condition was independently checked.

The current Keil `mc_p.l` SHA-256 is
`df502d9b78e46d4d27901db90dc6f478803e07c097b57e712282142647131665`;
the installed target-library terms identify C libraries under the compiler's
`lib/armlib` directory. They require object-code linkage into a qualifying
application with substantial additional functionality, Arm-licensed
processors, valid application copyright notices and preservation of library
notices, no use of Arm or its licensors' names, logos or trademarks to market
the application, and restrictions on downstream
redistribution. The accompanying EULA and supplementary terms also require
review. The current library hash is not a recorded build-time hash.

The current IAR `dl6M_tlf.a`, `rt6M_tl.a`, and `shb_l.a` SHA-256 values are
respectively `5d982570d0e2f48c8877b143073d00652b2fb69300147c1cb1f83563c35e80c6`,
`7fed6d0c29e1614f0f438f80104094a0f82390b2e7e39827c2b1517006bfa37a`, and
`b09cde653bcf7cdcb552ae4f0da686ed2ff30a409bdc39071e6181e86d72b3c7`.
These current hashes were not captured at the original build. The installed
IAR agreement defines executable software to include link-time and runtime
modules, and separately addresses source, third-party and evaluation terms;
it does not on its own establish a complete object-code notice list for the
three archives. For source covered by `IARSourceLicense.txt`, source must be
used with IAR Embedded Workbench, source distributions must retain the
specified notice and disclaimer, and endorsement restrictions apply. The
user-confirmed IAR entitlement and BIN distribution rights remain recorded;
the applicable agreement, scope and any additional notices still need review.
The installed `3rdpartyLicenses.html` SHA-256 is
`484083acde17b80c262d48c8bb7595d719bbd55634f6fea1f392593cf7f0a13c`;
its existence alone does not establish that every listed third-party license
applies to the linked archives.

## Review and distribution conditions

Apache-2.0 permits source and object distribution subject to its conditions,
including providing the license, marking modified files and retaining
applicable notices. Check for applicable third-party notices and any `NOTICE`
requirements in the actual final package. Runtime-specific conditions above
are additional and are not resolved merely by the Apache-2.0 source headers.

The maps, compiler versions, release-source notices, and user confirmations
are useful evidence; SPDX does not require the original archive hashes, a
complete commercial contract, or legal approval before an SBOM can be
produced. The Keil and IAR purchases and BIN distribution rights reported by
the user may be recorded and relied on as the user's confirmation without
independently obtaining the contract. A per-condition proof package or legal
approval is not assumed to be a universal release prerequisite. The available
facts do not identify a complete governing license expression for each linked
BIN; nor do they provide licensing text for the proposed Nuvoton proprietary
label. Accordingly, a new LicenseRef or native CycloneDX concluded license
would imply an identification not supported by this evidence.

For distribution, check the applicable notices and the Keil target-library
conditions against the actual package and intended use. Keep the existing
IAR confirmation; check any further agreement or notice detail only to the
extent needed by the actual distribution or a specific policy or customer
requirement. Preserving build archives and runtime hashes improves
traceability, but is not a universal SPDX or licensing prerequisite.
This investigation does not establish a company or customer approval policy;
any broader release blockers are recorded separately in `sbom_scope.md`.
No reviewer, approval date or permission has been inferred.

External references: [GCC Runtime Library Exception 3.1](https://www.gnu.org/licenses/gcc-exception-3.1.en.html),
[Newlib license overview](https://sourceware.org/newlib/COPYING.NEWLIB),
[Arm GNU Toolchain 14.3.rel1 release](https://gitlab.arm.com/tooling/gnu-toolchains-for-arm/-/tree/releases/14.3.rel1),
[Arm MDK redistributables](https://support.arm.com/documentation/101454/0108/License-Agreements-and-Terminologies/License-Agreement-MDK-v5-40-and-above/Redistributables),
and [IAR software license agreements](https://www.iar.com/support/software-license-agreement).
