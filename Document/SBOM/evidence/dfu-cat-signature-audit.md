# Nu_DFU.cat signature and published SBOM comparison

The examined `SampleCode/ISP/ISP_DFU/WindowsDriver/Nu_DFU.cat` has SHA-256
`5f9ae7e9ac3d3d0645c701f3be886d9cb4ea2c5090f40c6831879b7fbb2998c1`.
It is the catalog named by `Nu_DFU.inf`; it is not the INF itself.

## Signature observations

The user stated that the catalog was sent to CS00 for signing and that
Windows driver signing may involve Microsoft or WHQL. The following
observations are from this exact catalog, not proof of its submission history.

- The primary SHA-1 CMS signature and a nested SHA-256 signature both name
  Nuvoton Technology Corporation, issued by DigiCert Trusted G4 Code Signing
  RSA4096 SHA384 2021 CA1. Both use the same signing certificate, whose
  enhanced key usage is Code Signing (`1.3.6.1.5.5.7.3.3`).
- Cryptographic verification of the primary signature succeeds. The nested
  signature is detached: verification succeeds when supplied the primary
  catalog content, whose SHA-256 matches the nested message digest. Verifying
  that nested CMS without its detached content fails and is not the correct
  verification method.
- Both signatures have DigiCert Timestamp 2022 - 2 timestamps with Time
  Stamping EKU. The primary countersignature verifies and states
  `2023-05-03T03:31:28Z`. The nested RFC 3161 token's cryptographic signature
  verifies, its imprint matches the nested signature, and its time is
  `2023-05-03T03:31:33Z`.
- Windows `Get-AuthenticodeSignature` reports `Valid` for the catalog. A
  chain built at the primary timestamp reaches DigiCert Trusted Root G4;
  that separate chain check did not perform revocation checking.
- A read-only Windows `WinVerifyTrust` check with cache-only URL retrieval
  reported one secondary signature. The generic Authenticode action returned
  success for index 0 and `0x800B0100` (`TRUST_E_NOSIGNATURE`) for index 1,
  even though the detached nested CMS cryptographic check above succeeds.
  The reason for this difference was not established.
- The Windows driver-policy action (`DRIVER_ACTION_VERIFY`) returned
  `0x800B0109` (`CERT_E_UNTRUSTEDROOT`) for both requested indices in this
  environment. Windows SDK `signtool` was not found. These results do not
  establish how every Windows version or configuration would handle the
  driver, nor whether another package or submission received attestation.

No Microsoft signer or WHQL-specific signing EKU was observed in the two
catalog signatures. A repository filename search and text search of common
document and metadata formats did not find an HLK/WHQL or attestation report.
This does not prove that no such report or separate submission exists. A
valid Nuvoton Authenticode signature is not by itself Microsoft attestation,
WHQL approval, a test signature, or a software license grant.

## Published same-hash comparison

The following published TestSample CycloneDX documents each contain a
`Nu_DFU driver catalog` file component, version `3.0.8.0`, at the same path
and with the same SHA-256 as this CAT. Each records native license expression
`LicenseRef-Nuvoton-Software-License-Agreement` and properties identifying a
first-party, proprietary, manual SHA-256-based mapping.

| Published BSP | BSP version | CycloneDX |
|---|---|---|
| M2354 | `3.00.006-42-g4f55b6f4` | [TestSample](https://github.com/OpenNuvoton/M2354BSP/blob/6fa7006571493f6ed58cf8048e055902cdbdac57/m2354bsp_TestSample_SBOM_cdx.json) |
| M460 | `v3.00.005-28-gb4c00335` | [TestSample](https://github.com/OpenNuvoton/M460BSP/blob/17e0321b3566718f6ac993c8a16510045272e8b5/m460bsp_TestSample_SBOM_cdx.json) |
| NUC1262 | `v3.00.004-5-gce3955c` | [TestSample](https://github.com/OpenNuvoton/NUC1262BSP/blob/f1b98216bca9dd594ec975d9d1b77842124d0c8e/nuc1262bsp_TestSample_SBOM_cdx.json) |

These three CycloneDX documents contain ES256 signature fields; their SBOM
signatures were not verified in this comparison. Their trees did not expose
the CAT-specific evidence file named in the component property or the
agreement text. Their root READMEs separately state an Apache-2.0 BSP default;
the specific same-hash catalog mappings make that general default insufficient
alone to establish the CAT's exact license. The published mappings are
evidence, not independent proof of the agreement's actual applicability.

M55M1 `V3.01.005`, M251 `V3.02.010`, and M480
`V3.07.000-12-ge3706f9d` contain the same CAT bytes at the same path, but
their published Product and TestSample CycloneDX files did not individually
list that CAT. The six compared repositories had no root-level BSP SPDX
SBOM; this does not imply the CAT is unlicensed. Their identical CAT copies
also returned `Valid` and the same Nuvoton signer under
`Get-AuthenticodeSignature`.

The current SPDX conclusion and file-internal license information are
`NOASSERTION`. This preserves the user's confirmations that Nuvoton owns
the CAT and that it may be delivered with the BSP or DFU driver.
