# NUVPOS58 installer provenance and license evidence

The user identified the two installers as originating from a Nuvoton sample
on the [NUC123 printer forum thread](https://www.nuvoton-mcu.com/forum.php?mod=viewthread&tid=670).
The post by Angus describes `NUC123_USB_Printer_V1.10.zip` as including a PC
printer driver. The public attachment was downloaded without running an
installer. Its SHA-256 is
`3a447c55fd84fb0d48160b7a3c701db91391a58ef3d35b658640ea7d2583b3f1`.
It is retained as a session artifact, not committed to this BSP.

The user also states that the author authorized both installers; this
statement does not specify the terms or establish third-party rights.
The supplied two-page `Readme_58mm.pdf` attachment, SHA-256
`ea7cf2feaa2326980c1d56b3dc52f545c80f375f0a9e02a853f517f687e91a3c`,
has extractable text instructing installation using `NuvPos58_Driver.exe`;
that text does not identify the two X64/X86 files or supply their license
terms. Embedded screenshots were not inspected. It differs from the M031
directory's PDF, whose SHA-256 is
`74d6f3ad93a43143991e71f125c3563a35c687abef595fdc219e1ec7c8367d46`.

The ZIP contains both installers with exactly the same bytes as the M031 BSP:

| Installer | SHA-256 |
|---|---|
| `NUVPOS58_X64.exe` | `ce0ed66a5db0a0c061fd92975939f48e93affad15f3f6e806d44b3e82078b3db` |
| `NUVPOS58_X86.exe` | `76e4d01dbf17ca7525e3a9156bd7e6274c5db0fff88a25943c25c8d2bdd38d92` |

This verifies the forum sample contains the same files, not that every file in
the sample has the same license. The post also offers other, separate source
archives; the availability of sample source does not establish that the PC
installer or every included third-party component is open source.

## License declaration evidence

At [OpenNuvoton M251BSP revision
`a30d15a87c13a2079b15d45f152bfbbb432c7b30`](https://github.com/OpenNuvoton/M251BSP/tree/a30d15a87c13a2079b15d45f152bfbbb432c7b30/SampleCode/StdDriver/USBD_Printer_And_HID_Transfer/Windows%20driver),
the same directory contains byte-identical copies of both installers and
[`LICENSE.md`](https://github.com/OpenNuvoton/M251BSP/blob/a30d15a87c13a2079b15d45f152bfbbb432c7b30/SampleCode/StdDriver/USBD_Printer_And_HID_Transfer/Windows%20driver/LICENSE.md).
The license file SHA-256 is
`ee61ebfcdb1c0f17b01f83d7e928711840b62cd58172276cb1a873ea2a13664d`.
Its text equals the already preserved M55M1
`licenses/nuvpos58-m55m1-LICENSE.md` after normalizing CRLF to LF; the latter's
byte SHA-256 is
`aa736bbf56948b7e7b4cd667a1d277b828545cde427a27bc772c2598b8547f10`.
The difference is line endings, not terms. This is evidence for an SPDX
`licenseDeclared` value, not proof of the forum package's original 2016
license or a complete license conclusion for all embedded components.

The Nuvoton agreement permits binary distribution subject to conditions
including use with Nuvoton products, no standalone distribution, and
reproduction of the agreement and applicable notices. It also recognizes
separate third-party terms. Check the actual distribution against the full
agreement; the existence of a declaration alone does not establish compliance.

## Static inspection of installer contents

Both EXEs identify Inno Setup 5.5.0. Their contents were listed and extracted
to the session workspace using innoextract 1.9; neither installer was executed.
Both EXEs are unsigned according to the local Authenticode check.

| Contained file | X64 installer SHA-256 | X86 installer SHA-256 | Observation |
|---|---|---|---|
| `DPInst.exe` | `5b8f31594f208e1bd15ba972b13b3142e7efb78560b8b3674ab6c09e589ece4e` | `5520c35127fbdc94322966486ca76f8075eb3f64655f000b1af16be635309287` | Microsoft Corporation, version 2.01; both locally report valid Microsoft Windows Component Publisher signatures. Exact redistribution terms are not established by the signature. |
| `unidrv.dll` | `ed9b0f49022686bb66c53002702b942920ceaa5be08e772e43bf3f111c1c4f0a` | Same as X64 | File metadata identifies Microsoft Corporation, version 6.0.6002.22136. Exact provenance and redistribution terms remain unconfirmed. |
| `nuvpos58.dll` | `598c177ca965d51416583f01736a9b0efa74e6cb016f1e6913f356f1f903a64b` | `265d2960a5e8141fd4b2a61d12b674020506fe8b93459602a75ed53d3a2466ba` | Distinct architecture-specific DLLs; metadata identifies a Windows 7 DDK provider, not a complete license declaration. |
| `NUVPOS58.GPD` | `c97c579e57fc853d724e3362f06093571f900c3b3e62a53a0c11a1024713efc3` | Same as X64 | Same printer description file. |
| `NUVPOS58.INF` | `2e4d5f0a3d809c29522d2ce4ec8c1f1cf20948b70bb5031160e3e4369a50f003` | `5e2080604a5c8cd1632dde3d37d41431079c78b0afccb45fe5e1445d466146e5` | Nuvoton provider; the INF references `NTPRINT.INF` and `UNIDRV.OEM`. |

Both contained `unidrv.dll` files have x86 PE machine type even in the X64
installer. Its INF copies the Nuvoton DLL and GPD and references the Windows
printer INF; installation behavior and impact were not tested. No failure is
asserted.

The forum ZIP also contains a separate VCOM driver folder including
`usbser.sys`; that is not evidence that it is inside either printer installer.
The user confirmed that the included Microsoft `DPInst.exe` and `unidrv.dll`
may be distributed with the printer installer without an additional notice.
This is the user's confirmation, not an independently verified license text
for these exact files.

## Microsoft component follow-up

[Microsoft's WDK 7.1 download](https://www.microsoft.com/en-us/download/details.aspx?id=11800)
provides an ISO containing `Redist.txt`, `license.rtf`, and DIFx component
packages. Relevant ranges were read directly from the official ISO without
executing its installer. Its `Redist.txt` lists x86 and amd64 `DPInst.exe`
in both EngMui and MultiLin variants. The accompanying license permits
distribution of listed object code subject to conditions, including adding
significant primary functionality, protecting Microsoft's rights in downstream
terms, displaying the program's own valid copyright notice, and not altering
copyright, trademark or patent notices in the distributable code. The WDK 7.1
text examined does not state a separate notice must be added to those files.
It is a reference for that WDK, not proof it governs the installers' files.

The four official WDK 7.1 x86/amd64 DPInst binaries report version 2.1, but
none matches the SHA-256 of either embedded 2.01 binary. Therefore, their exact
source WDK and applicable terms are not independently established by this
comparison. Microsoft's [DIFx guidelines](https://learn.microsoft.com/en-us/previous-versions/windows/drivers/install/difx-guidelines)
confirm DPInst is part of DIFx and describe WDK support, not a license grant
for those exact binary hashes.

The two `unidrv.dll` files have identical bytes, report version
`6.0.6002.22136 (vistasp2_ldr.090513-2347)`, and have no embedded
Authenticode signature according to the local check. The INF references the
Windows printer INF and does not list this DLL in its own `CopyFiles`; the
installer's actual behavior was not tested. Microsoft's
[core printer driver guidance](https://learn.microsoft.com/en-us/windows-hardware/drivers/print/constructing-a-package-aware-driver-with-updated-core-drivers)
describes Windows-supplied UniDrv and notes a separate redistribution
agreement for a particular QFE acquisition path. It does not establish that
this DLL came from that path or impose its terms here. A matching official
binary and its specific terms have not been independently identified.
