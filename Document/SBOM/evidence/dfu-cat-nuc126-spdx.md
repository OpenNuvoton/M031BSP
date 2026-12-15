# Nu_DFU.cat: NUC126 SPDX comparison

The user directed: "同檔案的 NUC126 SPDX 宣告，套用到 M031。"
The user previously confirmed Nuvoton ownership and BSP or DFU delivery
rights for this CAT.

The published NUC126BSP Test Sample SPDX 2.3 document at fixed revision
[`2c62c03ab24a9da27c6b6cc78796232ccdfb42e8`](https://github.com/OpenNuvoton/NUC126BSP/blob/2c62c03ab24a9da27c6b6cc78796232ccdfb42e8/nuc126bsp_TestSample_SBOM_spdx.json)
has SHA-256 `cc5100b21fe84784b0e0a77a273d332e9f8f62a0510429f86ae164d75fe907d4`.
It identifies `./SampleCode/ISP/ISP_DFU/WindowsDriver/Nu_DFU.cat` with
SHA-256 `5f9ae7e9ac3d3d0645c701f3be886d9cb4ea2c5090f40c6831879b7fbb2998c1`,
the same as the M031 CAT. Its file `licenseConcluded` is
`LicenseRef-Nuvoton-Software-License-Agreement`, `licenseInfoInFiles` is
`NOASSERTION`, and `copyrightText` is `NOASSERTION`. Its comment attributes
the conclusion to the source CycloneDX declaration and agreement. Its only
relationship involving the CAT is `DOCUMENT DESCRIBES`.

The NUC126 SPDX extracted text for this LicenseRef is the complete Nuvoton
Software License Agreement, UTF-8 SHA-256
`37b9c8e1f7a9b590567ed31f74cdf3f4b32044d0b003b2971cf92f01952f78fb`.
It matches the already retained
`Document/SBOM/evidence/licenses/nuvpos58-m55m1-LICENSE.md`
after normalizing line endings and removing its final newline. The retained file's byte SHA-256 is
`aa736bbf56948b7e7b4cd667a1d277b828545cde427a27bc772c2598b8547f10`.
The shared SPDX LicenseRef uses that retained genuine text; it is not claimed
to have been found inside the binary catalog.

The NUC126 conclusion and the user's instruction support applying this
conclusion to the matching M031 artifact. They do not independently establish
which agreement edition governs every distribution, resolve any third-party
terms, or establish that a specific distribution satisfies its conditions.
The M031 README's Apache-2.0 default and the three other same-hash BSP labels
remain contextual evidence, not additional concluded licenses.
