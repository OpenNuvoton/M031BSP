# FMC IAP binary provenance and license investigation

Status: evidence for review; not a legal or release approval. The eight BINs
remain `NOASSERTION` and unresolved until the applicable terms and distribution
rights have been approved.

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
external session artifacts and must be retained for review.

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
  every library in the toolchain.
- Both Keil outputs use Arm Compiler 6.22 and their maps identify members of
  `mc_p.l` (Arm Microlib). Installed Keil `license_terms/redistributables.txt`
  SHA-256: `0992315d796a924ac731e68c71acdcf89b733dd0db65546e65fa28eb0923c6f9`.
  Its target-library terms allow redistribution only as object code compiled
  and linked into a qualifying software application with substantial
  additional functionality, and impose further conditions. Whether the
  standalone example BINs and intended BSP distribution satisfy those
  conditions needs an authorized review.
- Both IAR outputs use IAR 8.42.1 and the relink maps identify `dl6M_tlf.a`,
  `rt6M_tl.a`, and `shb_l.a`. The installation directory identifies a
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
  expiry and network license type do not establish whether the entitlement was an
  evaluation license,   whether it covered this build and distribution, or
  whether the current terms match the terms in effect at build time. Review
  the agreement and conditions covering the runtime objects and intended
  distribution. The separately installed
  `IARSourceLicense.txt` covers specific source files and cannot by itself
  establish redistribution rights for all three binary runtime archives.

## Review and distribution conditions

Apache-2.0 permits source and object distribution subject to its conditions,
including providing the license, marking modified files and retaining
applicable notices. Check for applicable third-party notices and any `NOTICE`
requirements in the actual final package. Runtime-specific conditions above
are additional and are not resolved merely by the Apache-2.0 source headers.

Before approving these exact eight hashes, an authorized reviewer must
confirm the applicable per-component license and notices, the IAR license
entitlement, the Keil target-library conditions, and final package
redistribution compliance. Preserve the three external evidence archives.
No reviewer, approval date or permission has been inferred.

External references: [GCC Runtime Library Exception 3.1](https://www.gnu.org/licenses/gcc-exception-3.1.en.html),
[Newlib license overview](https://sourceware.org/newlib/COPYING.NEWLIB),
[Arm GNU Toolchain 14.3.rel1 release](https://gitlab.arm.com/tooling/gnu-toolchains-for-arm/-/tree/releases/14.3.rel1),
[Arm MDK redistributables](https://support.arm.com/documentation/101454/0108/License-Agreements-and-Terminologies/License-Agreement-MDK-v5-40-and-above/Redistributables),
and [IAR software license agreements](https://www.iar.com/support/software-license-agreement).
