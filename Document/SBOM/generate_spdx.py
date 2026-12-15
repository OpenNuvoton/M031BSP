#!/usr/bin/env python3
"""Generate SPDX 2.3 alternatives from the checked-in CycloneDX snapshots."""

import argparse
import datetime
import hashlib
import json
import uuid
from functools import lru_cache
from pathlib import Path
from urllib.parse import quote

ROOT = Path(__file__).resolve().parents[2]
PAIRS = (
    ("M031BSP_Product_SBOM_cdx.json", "M031BSP_Product_SBOM_spdx.json"),
    ("M031BSP_TestSample_SBOM_cdx.json", "M031BSP_TestSample_SBOM_spdx.json"),
)
NUVPOS_PATH = "SampleCode/StdDriver/USBD_Micro_Printer/Windows driver/NuvPos58_Driver.exe"
NUVPOS_SHA256 = "911e4c166fe9b06c8e2e31ab46b56ef662c43cba208d2088ca1d41c6d584e183"
NUVPOS_LICENSE_REF = "LicenseRef-Nuvoton-Software-License-Agreement"
NUVPOS_LICENSE_PATH = ROOT / "Document/SBOM/evidence/licenses/nuvpos58-m55m1-LICENSE.md"
NUVPOS_LICENSE_SHA256 = "aa736bbf56948b7e7b4cd667a1d277b828545cde427a27bc772c2598b8547f10"
FMC_IAP_PATHS = {
    f"SampleCode/{kind}/FMC_IAP/{path}"
    for kind in ("RegBased", "StdDriver")
    for path in ("GCC/LDROM_iap/LDROM_iap.bin", "IAR/Release/Exe/fmc_ld_iap.bin",
                 "KEIL/Obj/fmc_ld_iap.bin", "VSCode/bin/fmc_ld_iap.bin")
}
FMC_IAP_SHA256 = dict(zip(
    (
        f"SampleCode/{kind}/FMC_IAP/{path}"
        for kind in ("RegBased", "StdDriver")
        for path in ("GCC/LDROM_iap/LDROM_iap.bin", "IAR/Release/Exe/fmc_ld_iap.bin",
                     "KEIL/Obj/fmc_ld_iap.bin", "VSCode/bin/fmc_ld_iap.bin")
    ),
    (
        "107484331c6395c8b5c0a066065b49c3d1c9deb67179b0ed22017a203b12cfe3",
        "33dfa206319d0da55862a21e7c8e1c5f5e58cbe949071e3a1f3e84cf34313cc4",
        "84d9ee72a1e9899724d2dfbc4940b29fd587e38219ec44b4eb35333b653fcae9",
        "29c0b2e2c74bb4ab27bd450364e09ae06dcd6194d59bd77e7153904ad47c1880",
        "4f2062007e86f79bf1808cdbcf6e6a4a7fb13800cdf9025611a44f7a5b79c087",
        "538ca33feacb989637a1fe6b4cbce51331d85a63d9196ff4c199441d68bf971b",
        "56f06ee8e6fcf27df8315f7e9bc79809df108333b05c9ca8a5db7556110adb21",
        "4f2062007e86f79bf1808cdbcf6e6a4a7fb13800cdf9025611a44f7a5b79c087",
    ),
))
MICROSOFT_REF = "LicenseRef-Microsoft-Software-License-Terms"
COINSTALLER_PATHS = {
    "SampleCode/ISP/ISP_DFU/WindowsDriver/amd64/WdfCoInstaller01011.dll",
    "SampleCode/ISP/ISP_DFU/WindowsDriver/x86/WdfCoInstaller01011.dll",
    "SampleCode/ISP/ISP_DFU/WindowsDriver/x86/winusbcoinstaller2.dll",
}
COINSTALLER_SHA256 = {
    "SampleCode/ISP/ISP_DFU/WindowsDriver/amd64/WdfCoInstaller01011.dll":
        "c7649879a10c9332fc0f9744c7e3224647aee9e7e62c7e21cf9e987462e3dd06",
    "SampleCode/ISP/ISP_DFU/WindowsDriver/x86/WdfCoInstaller01011.dll":
        "c7649879a10c9332fc0f9744c7e3224647aee9e7e62c7e21cf9e987462e3dd06",
    "SampleCode/ISP/ISP_DFU/WindowsDriver/x86/winusbcoinstaller2.dll":
        "ebe3b7708dd974ee87efed3113028d266af87ca8dbae77c47c6f7612824d3d6c",
}
MICROSOFT_LICENSE_NOTICE = (
    "MICROSOFT SOFTWARE LICENSE TERMS\n"
    "MICROSOFT WINDOWS DRIVER FRAMEWORKS 1.11\n"
    "The software is licensed, not sold."
)
NUVPOS_INSTALLER_SHA256 = {
    "SampleCode/StdDriver/USBD_Printer_And_HID_Transfer/Windows driver/NUVPOS58_X64.exe":
        "ce0ed66a5db0a0c061fd92975939f48e93affad15f3f6e806d44b3e82078b3db",
    "SampleCode/StdDriver/USBD_Printer_And_HID_Transfer/Windows driver/NUVPOS58_X86.exe":
        "76e4d01dbf17ca7525e3a9156bd7e6274c5db0fff88a25943c25c8d2bdd38d92",
}
NUVPOS_INSTALLER_PATHS = set(NUVPOS_INSTALLER_SHA256)
DFU_PATHS = {
    "SampleCode/ISP/ISP_DFU/WindowsDriver/Nu_DFU.inf",
    "SampleCode/ISP/ISP_DFU/WindowsDriver/Nu_DFU.cat",
}
DFU_INF_PATH = "SampleCode/ISP/ISP_DFU/WindowsDriver/Nu_DFU.inf"
DFU_INF_SHA256 = "b432a5cc7275d15d3fd05050642b6184fff94a8b9140ccc80ca15aa375cdd869"
DFU_CAT_PATH = "SampleCode/ISP/ISP_DFU/WindowsDriver/Nu_DFU.cat"
DFU_CAT_SHA256 = "5f9ae7e9ac3d3d0645c701f3be886d9cb4ea2c5090f40c6831879b7fbb2998c1"
DFU_CAT_EVIDENCE_PATH = ROOT / "Document/SBOM/evidence/dfu-cat-nuc126-spdx.md"
DFU_CAT_EVIDENCE_SHA256 = "0f44481e7bc953f8761a79f0990c8c67994452da0dcddb45dc4d8e507b34d009"
DFU_CAT_NUC126_URL = (
    "https://github.com/OpenNuvoton/NUC126BSP/blob/"
    "2c62c03ab24a9da27c6b6cc78796232ccdfb42e8/nuc126bsp_TestSample_SBOM_spdx.json"
)
DFU_CAT_NUC126_TEXT_SHA256 = "37b9c8e1f7a9b590567ed31f74cdf3f4b32044d0b003b2971cf92f01952f78fb"
BSP_README_SHA256 = "c8fdcf5776b373a407d7fbb47b6ef152635498d35bd00ecb9f100440f92817a1"
PACKAGE_EVIDENCE_PATH = ROOT / "Document/SBOM/evidence/spdx-package-source-locations.json"
PACKAGE_EVIDENCE_SHA256 = "fb8db44ebcf4ea5f00954950969a5ee6294bfe90bee433f86b587c5c7c82ef74"
FMC_RUNTIME_EVIDENCE = ROOT / "Document/SBOM/evidence/fmc-iap-runtime-links.json"
FMC_RUNTIME_EVIDENCE_SHA256 = "fd94baba9242e95f3cf89146e66b74fab80c01aa9a0e5399e79cb7b176f3197e"
STDDRIVER_PATH = "Library/StdDriver"
STDDRIVER_CONTENT_SHA256 = "84701cfd2bc3e8e0e6052abf985d2b5e0faf852e09cf0b8247460b98e2f46ca1"
DFU_INF_LICENSE_REF = "LicenseRef-libusbK-GNU-LGPL-version-unspecified"
DFU_INF_LICENSE_NOTICE = "; Copyright (c) 2011-2012 libusbK (GNU LGPL)"


def digest(data):
    return hashlib.sha256(data).hexdigest()


def component_id(component):
    return "SPDXRef-" + digest(component["bom-ref"].encode("utf-8"))


def runtime_id(key):
    return "SPDXRef-FMC-IAP-Runtime-" + key


@lru_cache(maxsize=1)
def runtime_evidence():
    content = FMC_RUNTIME_EVIDENCE.read_bytes()
    if digest(content) != FMC_RUNTIME_EVIDENCE_SHA256:
        raise ValueError("FMC runtime link evidence has changed")
    evidence = json.loads(content)
    if (set(evidence["builds"]) != {
            f"{kind}/{tool}" for kind in ("RegBased", "StdDriver")
            for tool in ("GCC", "VSCode", "IAR", "KEIL")}
            or len(evidence["runtimes"]) != 7):
        raise ValueError("Unexpected FMC runtime evidence coverage")
    used = {key for build in evidence["builds"].values() for key in build["runtimes"]}
    if used != set(evidence["runtimes"]):
        raise ValueError("FMC runtime evidence has unknown or unused components")
    return evidence


def runtime_build_key(path):
    parts = path.split("/")
    if path not in FMC_IAP_PATHS:
        raise ValueError(f"Unexpected FMC IAP path: {path}")
    return parts[1] + "/" + parts[3]


def runtime_link_comment(evidence, build, runtime):
    return (
        f"Static link evidence: {build['basis']}; {build['mapArchive']} "
        f"(SHA-256 {evidence['mapArchives'][build['mapArchive']]}), "
        f"{build['mapPath']} (SHA-256 {build['mapSha256']}). "
        f"Retained members: {', '.join(runtime['members'])}. "
        "Map archives are external session artifacts; see " + evidence["evidence"] + "."
    )


def add_fmc_runtimes(result, components):
    files = {c["name"]: c for c in components if c.get("name") in FMC_IAP_PATHS}
    if not files:
        return
    if set(files) != FMC_IAP_PATHS:
        raise ValueError("Expected all eight FMC IAP binaries")
    evidence = runtime_evidence()
    for key, runtime in evidence["runtimes"].items():
        result["packages"].append({
            "SPDXID": runtime_id(key),
            "name": runtime["name"],
            "downloadLocation": "NOASSERTION",
            "filesAnalyzed": False,
            "licenseConcluded": "NOASSERTION",
            "licenseDeclared": "NOASSERTION",
            "copyrightText": "NOASSERTION",
            "description": runtime["toolchain"] + ". Archive identity is map-based; build-time archive bytes were not retained.",
            "licenseComments": runtime["notice"] + " Sources: " + " ; ".join(runtime["references"]),
            "comment": "Evidence: Document/SBOM/evidence/fmc-iap-runtime-links.json; SHA-256: "
                       + FMC_RUNTIME_EVIDENCE_SHA256,
        })
    for path in sorted(files):
        build = evidence["builds"][runtime_build_key(path)]
        for key in build["runtimes"]:
            result["relationships"].append({
                "spdxElementId": component_id(files[path]),
                "relationshipType": "STATIC_LINK",
                "relatedSpdxElement": runtime_id(key),
                "comment": runtime_link_comment(evidence, build, evidence["runtimes"][key]),
            })


def component_comment(component):
    return "Original CycloneDX component (JSON): " + json.dumps(
        component, ensure_ascii=False, sort_keys=True, separators=(",", ":")
    )


def license_expression(component):
    licenses = component.get("licenses", [])
    if len(licenses) != 1:
        return "NOASSERTION"
    license_entry = licenses[0]
    expression = license_entry.get("expression") or license_entry.get("license", {}).get("id")
    properties = {p["name"]: p["value"] for p in component.get("properties", [])}
    path = properties.get("bsp:path")
    nuvpos_hashes = {NUVPOS_PATH: NUVPOS_SHA256, **NUVPOS_INSTALLER_SHA256}
    if expression == NUVPOS_LICENSE_REF and path in nuvpos_hashes:
        values = checksums(component)
        if values != [{"algorithm": "SHA256", "checksumValue": nuvpos_hashes[path]}]:
            raise ValueError(f"Unexpected NuvPos58 SHA-256: {path}")
        return expression
    if expression == MICROSOFT_REF and path in COINSTALLER_SHA256:
        if checksums(component) != [{"algorithm": "SHA256", "checksumValue": COINSTALLER_SHA256[path]}]:
            raise ValueError(f"Unexpected Microsoft co-installer SHA-256: {path}")
        return expression
    if not expression or "LicenseRef-" in expression:
        return "NOASSERTION"
    return expression


def checksums(component):
    return [
        {"algorithm": "SHA256", "checksumValue": item["content"].lower()}
        for item in component.get("hashes", [])
        if item["alg"] == "SHA-256"
    ]


def artifact_checksums(component, path):
    values = checksums(component)
    if len(values) != 1:
        raise ValueError(f"Expected exactly one SHA-256 for {path}")
    content = (ROOT / path).read_bytes()
    if digest(content) != values[0]["checksumValue"]:
        raise ValueError(f"Artifact does not match CycloneDX SHA-256: {path}")
    return values, hashlib.sha1(content).hexdigest()


@lru_cache(maxsize=1)
def package_source_evidence():
    content = PACKAGE_EVIDENCE_PATH.read_bytes()
    if digest(content) != PACKAGE_EVIDENCE_SHA256:
        raise ValueError("Package source evidence has changed")
    evidence = json.loads(content)
    entries = {item["path"]: item for item in evidence["packages"]}
    if len(entries) != len(evidence["packages"]):
        raise ValueError("Duplicate package source paths")
    return evidence, entries


def std_driver_copyright():
    root = ROOT / STDDRIVER_PATH
    files = sorted(path for path in root.rglob("*") if path.is_file())
    state = hashlib.sha256()
    notices = set()
    for path in files:
        content = path.read_bytes()
        state.update(path.relative_to(root).as_posix().encode("utf-8") + b"\0")
        state.update(content + b"\0")
        text = content.decode("utf-8-sig")
        if "SPDX-License-Identifier: Apache-2.0" not in text:
            raise ValueError(f"StdDriver file does not declare Apache-2.0: {path}")
        notices.update(line.strip() for line in text.splitlines() if "copyright" in line.lower())
    if len(files) != 48 or state.hexdigest() != STDDRIVER_CONTENT_SHA256 or not notices:
        raise ValueError("StdDriver licensing evidence has changed")
    return "\n".join(sorted(notices))


def make_package(component):
    package = {
        "SPDXID": component_id(component),
        "name": component["name"],
        "downloadLocation": "NOASSERTION",
        "filesAnalyzed": False,
        "licenseConcluded": "NOASSERTION",
        "licenseDeclared": license_expression(component),
        "copyrightText": "NOASSERTION",
        "comment": component_comment(component),
    }
    if component.get("version"):
        package["versionInfo"] = component["version"]
    if component.get("description"):
        package["description"] = component["description"]
    supplier = component.get("supplier", {}).get("name")
    if supplier:
        package["supplier"] = "Organization: " + supplier
    refs = []
    if component.get("purl"):
        refs.append({"referenceCategory": "PACKAGE-MANAGER", "referenceType": "purl",
                     "referenceLocator": component["purl"]})
    if component.get("cpe"):
        refs.append({"referenceCategory": "SECURITY", "referenceType": "cpe23Type",
                     "referenceLocator": component["cpe"]})
    if refs:
        package["externalRefs"] = refs
    properties = {p["name"]: p["value"] for p in component.get("properties", [])}
    path = properties.get("bsp:path")
    if not path and component["name"] == "CMSIS":
        path = properties.get("src_path")
    if path and (ROOT / path).is_file():
        package["packageFileName"] = path
        package["checksums"], _ = artifact_checksums(component, path)
    evidence, sources = package_source_evidence()
    if path in sources:
        source = sources[path]
        if (source["name"] != component["name"] or checksums(component) != [
                {"algorithm": "SHA256", "checksumValue": source["componentSha256"]}]):
            raise ValueError(f"Package source evidence does not match: {path}")
        package["downloadLocation"] = (
            f"git+{evidence['repository']}@{evidence['commit']}#{quote(path, safe='/')}"
        )
        if "copyrightText" in source:
            package["copyrightText"] = source["copyrightText"]
    if path == STDDRIVER_PATH:
        if package["licenseDeclared"] != "Apache-2.0":
            raise ValueError("Unexpected StdDriver declared license")
        package["licenseConcluded"] = "Apache-2.0"
        package["copyrightText"] = std_driver_copyright()
        package["licenseComments"] = (
            "All 48 StdDriver source and header files carry Apache-2.0 identifiers; "
            f"the reviewed path-and-content digest is {STDDRIVER_CONTENT_SHA256}."
        )
    if path == NUVPOS_PATH:
        if package["licenseDeclared"] != NUVPOS_LICENSE_REF or "checksums" not in package:
            raise ValueError(f"Cannot verify NuvPos58 Driver license: {path}")
        package["licenseConcluded"] = NUVPOS_LICENSE_REF
        package["licenseComments"] = (
            "The same executable is distributed beside this agreement in M55M1. "
            "The agreement recognizes separate third-party terms; this conclusion "
            "does not identify or resolve any such terms."
        )
    if path in COINSTALLER_PATHS or path in NUVPOS_INSTALLER_PATHS:
        expected = MICROSOFT_REF if path in COINSTALLER_PATHS else NUVPOS_LICENSE_REF
        if (component.get("licenses") != [{"expression": expected}]
                or properties.get("bsp:license-status") != "identified-from-formal-hash-bound-evidence"):
            raise ValueError(f"Unexpected license or evidence status: {path}")
        if "checksums" not in package:
            raise ValueError(f"Cannot verify artifact: {path}")
        if path in COINSTALLER_PATHS:
            package["licenseConcluded"] = expected
            package["licenseComments"] = (
                f"The source CycloneDX records {expected}. The declaration identifies "
                "the terms accompanying the Microsoft WDF 1.11 redistributable package "
                "containing a byte-identical x86 file. This conclusion does not "
                "determine whether redistribution requirements are satisfied."
            )
        else:
            package["licenseComments"] = (
                f"The source CycloneDX records {expected}. OpenNuvoton M251BSP "
                "provides a byte-identical installer beside a Nuvoton agreement "
                "matching the extracted text apart from line endings. The forum "
                "sample also contains this exact installer. The user reports "
                "that the author authorized this installer, without specifying "
                "the terms. The user confirmed that the included Microsoft "
                "DPInst.exe and unidrv.dll may be redistributed with the "
                "installer without an additional notice; this has not been "
                "independently verified for those exact files. This is a "
                "declared license, not a complete license conclusion."
            )
    return package


def make_file(component):
    values, sha1 = artifact_checksums(component, component["name"])
    values.append({"algorithm": "SHA1", "checksumValue": sha1})
    result = {
        "SPDXID": component_id(component),
        "fileName": component["name"],
        "checksums": values,
        "licenseConcluded": "NOASSERTION",
        "licenseInfoInFiles": ["NOASSERTION"],
        "copyrightText": "NOASSERTION",
        "comment": component_comment(component),
    }
    if component["name"] in FMC_IAP_PATHS:
        props = {p["name"]: p["value"] for p in component.get("properties", [])}
        if (component.get("licenses") != [{"expression": "LicenseRef-Nuvoton-Proprietary"}]
                or props.get("bsp:license-status") != "unresolved"):
            raise ValueError(f"Unexpected FMC IAP license or review status: {component['name']}")
        if values[0]["checksumValue"] != FMC_IAP_SHA256[component["name"]]:
            raise ValueError(f"Unexpected FMC IAP SHA-256: {component['name']}")
        if digest((ROOT / "README.md").read_bytes()) != BSP_README_SHA256:
            raise ValueError("BSP README license evidence has changed")
        result["licenseComments"] = (
            "The source CycloneDX records the user-requested label "
            "LicenseRef-Nuvoton-Proprietary (Nuvoton Proprietary). This is an "
            "unresolved label, not a concluded license or a claim that it covers "
            "third-party runtime components. The user confirmed that this BIN "
            "may be delivered with the BSP; this statement does not specify a "
            "license or establish compliance with third-party terms. Applicable "
            "toolchain and runtime terms and notices remain under review. "
            "The user confirmed Nuvoton ownership of these BINs. The BSP root "
            "README declares Apache-2.0 for M031 BSP files and notes that "
            "third-party licenses are specified separately "
            f"(README SHA-256 {BSP_README_SHA256}). This supports the "
            "Nuvoton sample portions, not a complete license conclusion "
            "for the linked third-party runtime components."
        )
        if "/IAR/" in component["name"]:
            result["licenseComments"] += (
                " The user reported that the company purchased an IAR license "
                "and that BIN distribution rights exist; the applicable "
                "entitlement and terms have not been independently verified."
            )
        if "/KEIL/" in component["name"]:
            result["licenseComments"] += (
                " The user confirmed that Nuvoton purchased a Keil license. "
                "The maps show linked Arm Microlib and application code for "
                "Cortex-M0. The installed target-library terms are conditional; "
                "the applicable license edition and complete terms have not been "
                "independently established."
            )
    if component["name"] in DFU_PATHS:
        props = {p["name"]: p["value"] for p in component.get("properties", [])}
        if (component.get("licenses") != [{"expression": MICROSOFT_REF}]
                or props.get("bsp:license-status") != "unresolved"):
            raise ValueError(f"Unexpected DFU license or review status: {component['name']}")
        result["licenseComments"] = (
            f"The source CycloneDX records the user-requested candidate {MICROSOFT_REF}. "
            "Its applicability to this artifact is unresolved; signer and copyright "
            "information alone do not establish the license."
        )
        if component["name"] == DFU_CAT_PATH:
            if values[0]["checksumValue"] != DFU_CAT_SHA256:
                raise ValueError(f"Unexpected DFU CAT SHA-256: {DFU_CAT_PATH}")
            if digest(DFU_CAT_EVIDENCE_PATH.read_bytes()) != DFU_CAT_EVIDENCE_SHA256:
                raise ValueError("NUC126 DFU CAT evidence has changed")
            result["licenseConcluded"] = NUVPOS_LICENSE_REF
            readme = (ROOT / "README.md").read_bytes()
            if digest(readme) != BSP_README_SHA256:
                raise ValueError("BSP README license evidence has changed")
            result["licenseComments"] += (
                " Nu_DFU.inf names this catalog in its CatalogFile directive. "
                "The local Authenticode verification reported a valid Nuvoton "
                "Technology Corporation signature. The user stated that the "
                "catalog corresponds to a standard DFU INF driver generated "
                "with Zadig and was sent to CS00 for signing. This source and "
                "signing account is user-provided; the catalog is not the INF "
                "and Zadig's license is not inferred to apply to it. "
                "The user confirmed that this CAT is owned by Nuvoton, may be "
                "delivered to customers with the BSP or DFU driver, and has an "
                "applicable license. The user also confirmed that a license or "
                "distribution statement is available to cite. "
                "The user directed applying the same-file NUC126 SPDX conclusion "
                "to M031; it concludes LicenseRef-Nuvoton-Software-License-Agreement "
                f"for the same CAT SHA-256. Source: {DFU_CAT_NUC126_URL} ; "
                "source SPDX SHA-256 cc5100b21fe84784b0e0a77a273d332e9f8f62a0510429f86ae164d75fe907d4. "
                "Its extracted agreement matches the retained LicenseRef text "
                "apart from line endings and a final newline; it is not as text found inside the CAT. "
                "The root README.md declares Apache-2.0 for M031 BSP files and "
                "notes that third-party licenses are specified separately "
                f"(README SHA-256 {BSP_README_SHA256}). The published M2354BSP, "
                "M460BSP and NUC1262BSP TestSample CycloneDX documents each "
                "identify the same CAT SHA-256 and mark it "
                "LicenseRef-Nuvoton-Software-License-Agreement as proprietary. "
                "Sources: https://github.com/OpenNuvoton/M2354BSP/blob/"
                "6fa7006571493f6ed58cf8048e055902cdbdac57/m2354bsp_TestSample_SBOM_cdx.json ; "
                "https://github.com/OpenNuvoton/M460BSP/blob/"
                "17e0321b3566718f6ac993c8a16510045272e8b5/m460bsp_TestSample_SBOM_cdx.json ; "
                "https://github.com/OpenNuvoton/NUC1262BSP/blob/"
                "f1b98216bca9dd594ec975d9d1b77842124d0c8e/nuc1262bsp_TestSample_SBOM_cdx.json . "
                "These sources and the user's instruction support this conclusion; "
                "the precise applicable agreement edition and compliance with its "
                "distribution conditions have not been independently established. "
                "The README default is contextual and not separately concluded. "
                "See Document/SBOM/evidence/dfu-cat-nuc126-spdx.md."
            )
        if component["name"] == DFU_INF_PATH:
            if values[0]["checksumValue"] != DFU_INF_SHA256:
                raise ValueError(f"Unexpected DFU INF SHA-256: {DFU_INF_PATH}")
            lines = (ROOT / DFU_INF_PATH).read_text(encoding="utf-16").splitlines()
            if not lines or lines[0].lstrip("\ufeff") != DFU_INF_LICENSE_NOTICE:
                raise ValueError("Expected libusbK license notice not found in DFU INF")
            result["licenseInfoInFiles"] = [DFU_INF_LICENSE_REF]
            result["copyrightText"] = lines[0].lstrip("\ufeff")
            result["licenseComments"] += (
                " The SPDX license is not concluded. The INF itself contains a libusbK GNU LGPL notice with no "
                "version specified. This observation does not establish a "
                "concluded license or apply to other driver package files."
            )
    return result


def convert(source_name, source_bytes, created):
    bom = json.loads(source_bytes)
    if bom["bomFormat"] != "CycloneDX" or bom["specVersion"] != "1.6":
        raise ValueError("Expected a CycloneDX 1.6 source")
    root = bom["metadata"]["component"]
    components = [root, *bom["components"]]
    ids = {c["bom-ref"]: component_id(c) for c in components}
    if len(ids) != len(components) or len(set(ids.values())) != len(components):
        raise ValueError("Duplicate component identity")
    namespace_id = uuid.uuid5(uuid.NAMESPACE_URL, f"{source_name}:{digest(source_bytes)}:{created}")
    result = {
        "spdxVersion": "SPDX-2.3",
        "dataLicense": "CC0-1.0",
        "SPDXID": "SPDXRef-DOCUMENT",
        "name": root["name"] + " (SPDX conversion candidate)",
        "documentNamespace": f"https://spdx.org/spdxdocs/m031bsp-{namespace_id}",
        "creationInfo": {
            "created": created,
            "creators": ["Tool: M031BSP-CycloneDX-to-SPDX-1.0"],
            "comment": f"Derived from {source_name}; SHA-256: {digest(source_bytes)}. "
                       "This document is unsigned and release is blocked. "
                       "Original CycloneDX component fields are preserved in SPDX comments. "
                       "NOASSERTION does not mean no license applies.",
        },
        "packages": [make_package(c) for c in components if c["type"] != "file"],
        "files": [make_file(c) for c in components if c["type"] == "file"],
        "relationships": [
            {"spdxElementId": "SPDXRef-DOCUMENT", "relationshipType": "DESCRIBES",
             "relatedSpdxElement": ids[root["bom-ref"]]}
        ],
    }
    cat_concluded = any(item["fileName"] == DFU_CAT_PATH
                        and item["licenseConcluded"] == NUVPOS_LICENSE_REF
                        for item in result["files"])
    if cat_concluded or any(package["licenseDeclared"] == NUVPOS_LICENSE_REF for package in result["packages"]):
        license_bytes = NUVPOS_LICENSE_PATH.read_bytes()
        if digest(license_bytes) != NUVPOS_LICENSE_SHA256:
            raise ValueError("M55M1 NuvPos58 license evidence has changed")
        if cat_concluded and digest(license_bytes.decode("utf-8-sig").replace("\r\n", "\n").rstrip("\n").encode("utf-8")) != DFU_CAT_NUC126_TEXT_SHA256:
            raise ValueError("Retained agreement does not match the NUC126 SPDX extracted text")
        result["hasExtractedLicensingInfos"] = [{
            "licenseId": NUVPOS_LICENSE_REF,
            "name": "Nuvoton Software License Agreement",
            "extractedText": license_bytes.decode("utf-8-sig"),
            "comment": (
                "Text from M55M1 SampleCode/StdDriver/USBD_MicroPrinter/Windows driver/"
                "LICENSE.md, supplied beside a byte-identical NuvPos58_Driver.exe. "
                "OpenNuvoton M251BSP supplies the same agreement text, apart from "
                "line endings, beside the byte-identical X64 and X86 installers. "
                "The agreement allows for separate third-party terms."
            ),
            "seeAlsos": [
                "https://github.com/OpenNuvoton/M251BSP/blob/"
                "a30d15a87c13a2079b15d45f152bfbbb432c7b30/"
                "SampleCode/StdDriver/USBD_Printer_And_HID_Transfer/"
                "Windows%20driver/LICENSE.md"
            ],
        }]
        if cat_concluded:
            info = result["hasExtractedLicensingInfos"][0]
            info["seeAlsos"].append(DFU_CAT_NUC126_URL)
            info["comment"] += (
                " NUC126BSP's same-hash DFU CAT SPDX conclusion uses the same "
                "agreement text except for line endings and a final newline; see "
                "Document/SBOM/evidence/dfu-cat-nuc126-spdx.md."
            )
    if any(DFU_INF_LICENSE_REF in item["licenseInfoInFiles"] for item in result["files"]):
        result.setdefault("hasExtractedLicensingInfos", []).append({
            "licenseId": DFU_INF_LICENSE_REF,
            "name": "libusbK GNU LGPL notice (version unspecified)",
            "extractedText": DFU_INF_LICENSE_NOTICE,
            "comment": (
                "Exact notice in Nu_DFU.inf; the notice does not specify an "
                "LGPL version. Microsoft license candidate and applicability "
                "to other files remain unresolved."
            ),
        })
    if any(package["licenseDeclared"] == MICROSOFT_REF for package in result["packages"]):
        result.setdefault("hasExtractedLicensingInfos", []).append({
            "licenseId": MICROSOFT_REF,
            "name": "Microsoft Windows Driver Frameworks 1.11 Software License Terms",
            "extractedText": MICROSOFT_LICENSE_NOTICE,
            "seeAlsos": ["https://go.microsoft.com/fwlink/p/?LinkID=253170"],
            "comment": (
                "Selected exact excerpts from License.rtf in Microsoft's signed WDF "
                "8.0.0.0 redistributable MSI, not the complete terms. The package's "
                "x86 REDIST.TXT lists both byte-identical DLLs. Consult the complete "
                "license and distribution requirements in that MSI."
            ),
        })
    for dependency in bom.get("dependencies", []):
        source_id = ids[dependency["ref"]]
        for target in dependency.get("dependsOn", []):
            result["relationships"].append({
                "spdxElementId": source_id,
                "relationshipType": "DEPENDS_ON",
                "relatedSpdxElement": ids[target],
            })
    add_fmc_runtimes(result, components)
    if not result["files"]:
        del result["files"]
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="Check outputs against current sources")
    args = parser.parse_args()
    now = datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    if not args.check:
        for _, output_name in PAIRS:
            if (ROOT / output_name).exists():
                raise FileExistsError(f"Refusing to overwrite {output_name}; move it first")
    else:
        manifest = json.loads((ROOT / "M031BSP_SBOM_Manifest.json").read_text(encoding="utf-8-sig"))
        entries = manifest["spdxAlternatives"]["artifacts"]
        if len(entries) != len(PAIRS):
            raise ValueError("Unexpected SPDX manifest entries")
    pending = []
    for source_name, output_name in PAIRS:
        source_bytes = (ROOT / source_name).read_bytes()
        output = ROOT / output_name
        if args.check:
            existing = json.loads(output.read_text(encoding="utf-8"))
            expected = convert(source_name, source_bytes, existing["creationInfo"]["created"])
            if existing != expected:
                raise ValueError(f"{output_name} is stale or modified")
            matching = [entry for entry in entries if entry["fileName"] == output_name]
            if len(matching) != 1 or matching[0] != {
                "fileName": output_name,
                "sha256": digest(output.read_bytes()),
                "sourceCycloneDX": source_name,
                "sourceSha256": digest(source_bytes),
            }:
                raise ValueError(f"Manifest entry is stale for {output_name}")
            print(f"{output_name}: consistent")
        else:
            result = convert(source_name, source_bytes, now)
            pending.append((output, json.dumps(result, indent=2, ensure_ascii=False) + "\n"))
    for output, content in pending:
        with output.open("x", encoding="utf-8", newline="\n") as stream:
            stream.write(content)
        print(f"{output.name}: SHA-256 {digest(output.read_bytes())}")


if __name__ == "__main__":
    main()
