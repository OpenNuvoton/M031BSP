#!/usr/bin/env python3
"""Apply evidence-guarded CycloneDX package and file conclusions to SPDX."""

import hashlib
import json
import re
import uuid


LICENSE_COMMENT = (
    "CycloneDX component license matched by exact file path and SHA-256."
)
FMC_BIN_PATHS = (
    "SampleCode/RegBased/FMC_IAP/GCC/LDROM_iap/LDROM_iap.bin",
    "SampleCode/RegBased/FMC_IAP/IAR/Release/Exe/fmc_ld_iap.bin",
    "SampleCode/RegBased/FMC_IAP/KEIL/Obj/fmc_ld_iap.bin",
    "SampleCode/RegBased/FMC_IAP/VSCode/bin/fmc_ld_iap.bin",
    "SampleCode/StdDriver/FMC_IAP/GCC/LDROM_iap/LDROM_iap.bin",
    "SampleCode/StdDriver/FMC_IAP/IAR/Release/Exe/fmc_ld_iap.bin",
    "SampleCode/StdDriver/FMC_IAP/KEIL/Obj/fmc_ld_iap.bin",
    "SampleCode/StdDriver/FMC_IAP/VSCode/bin/fmc_ld_iap.bin",
)
PRINTER_PDFS = (
    "SampleCode/StdDriver/USBD_Micro_Printer/Windows driver/Readme_58mm.pdf",
    "SampleCode/StdDriver/USBD_Printer_And_HID_Transfer/Windows driver/Readme_58mm.pdf",
)
SAMPLE_ISO_PATH = "SampleCode/StdDriver/USBD_Mass_Storage_CDROM/test.iso"
FREERTOS_SAMPLE_HASHES = {
    "SampleCode/FreeRTOS/FreeRTOSConfig.h":
        "c2a9d9a3f6205686b525a317df868af545070ff9151a203960f53ddfe9dcdf63",
    "SampleCode/FreeRTOS/ParTest.c":
        "535269e707d3dc1618af5fbd0d8868cb58de9ff6116b9201eeaba2da0c1f8e82",
    "SampleCode/FreeRTOS/main.c":
        "06b411cded19116e91bacdcc75a7047101c0abd6466a6f4060d4f6e9642e8ead",
}
VCOM_PATHS = (
    "SampleCode/StdDriver/USBD_VCOM_And_HID_Keyboard/Windows Driver/NuvotonCDC.inf",
    "SampleCode/StdDriver/USBD_VCOM_And_HID_Transfer/Windows Driver/NuvotonCDC.inf",
    "SampleCode/StdDriver/USBD_VCOM_And_Mass_Storage/Windows Driver/NuvotonCDC.inf",
    "SampleCode/StdDriver/USBD_VCOM_And_Mass_Storage/Windows Driver/nuvotoncdc.cat",
    "SampleCode/StdDriver/USBD_VCOM_DualPort/Windows Driver/Nuvoton_DUAL_CDC0.inf",
    "SampleCode/StdDriver/USBD_VCOM_DualPort/Windows Driver/Nuvoton_DUAL_CDC1.inf",
    "SampleCode/StdDriver/USBD_VCOM_DualPort/Windows Driver/nuvoton_daul_cdc0.cat",
    "SampleCode/StdDriver/USBD_VCOM_DualPort/Windows Driver/nuvoton_daul_cdc1.cat",
    "SampleCode/StdDriver/USBD_VCOM_SerialEmulator/Windows Driver/NuvotonCDC.inf",
    "SampleCode/StdDriver/USBD_VCOM_SerialEmulator/Windows Driver/nuvotoncdc.cat",
)
DIRECTORY_DEFAULT_COMMENT = (
    "Directory default from package licenseDeclared; not a file-content license finding."
)
CMSIS_LICENSE_COMMENT = (
    "Apache-2.0 conclusion for the CMSIS package is supported by the exact "
    "CMSIS 6.1.0 version in Library/CMSIS/Core/Include/cmsis_version.h, "
    "the original Product CycloneDX CMSIS component license and LICENSE "
    "evidence, and Arm CMSIS_6 v6.1.0 LICENSE (Apache-2.0). STMicroelectronics "
    "CMSIS-Core CycloneDX also lists CMSIS 6.4.0 as Apache-2.0 and jQuery "
    "3.6.0 separately as MIT. This package conclusion is not propagated to "
    "individual files; special and unverified files retain their own values. "
    "Sources: https://github.com/ARM-software/CMSIS_6/blob/"
    "b0bbb0423b278ca632cfe1474eb227961d835fd2/LICENSE; "
    "https://github.com/STMicroelectronics/cmsis-core/blob/master/sbom_cdx.json."
)


def _sha256(checksums, algorithm_key, value_key):
    values = [
        item[value_key].lower()
        for item in checksums
        if item.get(algorithm_key) in ("SHA-256", "SHA256")
    ]
    if len(values) != 1:
        raise ValueError("Expected exactly one SHA-256 checksum")
    return values[0]


def _license(component, extracted_license_ids):
    licenses = component.get("licenses", [])
    if len(licenses) != 1:
        return None
    item = licenses[0]
    value = item.get("expression") or item.get("license", {}).get("id")
    if not isinstance(value, str) or value in ("NOASSERTION", "NONE"):
        return None
    references = re.findall(r"LicenseRef-[A-Za-z0-9.-]+", value)
    if any(reference not in extracted_license_ids for reference in references):
        return None
    return value


def _components_by_file_path(cyclonedx):
    components = {}
    for component in cyclonedx.get("components", []):
        properties = {}
        for prop in component.get("properties", []):
            if prop.get("name") in ("bsp:path", "bsp:component-granularity"):
                properties.setdefault(prop["name"], []).append(prop.get("value"))
        paths = properties.get("bsp:path", [])
        granularities = properties.get("bsp:component-granularity", [])
        if len(paths) == 1 and len(granularities) == 1 and granularities[0] == "file":
            components.setdefault(paths[0], []).append(component)
    return components


def _properties(component):
    properties = {}
    for prop in component.get("properties", []):
        properties.setdefault(prop.get("name"), []).append(prop.get("value"))
    return properties


def _verify_license_evidence(component, source_root, fallback=None):
    properties = _properties(component)
    evidence_path = properties.get("bsp:license-evidence")
    evidence_sha = properties.get("bsp:license-evidence-sha256")
    if evidence_path is None and fallback is not None:
        evidence_path, evidence_sha = [fallback[0]], [fallback[1]]
    if not evidence_path or len(evidence_path) != 1 or not evidence_sha or len(evidence_sha) != 1:
        raise ValueError(f"Missing or ambiguous license evidence for {component.get('name')}")
    path = (source_root / evidence_path[0]).resolve()
    if not path.is_relative_to(source_root.resolve()) or not path.is_file():
        raise ValueError(f"License evidence file is missing or out of scope: {evidence_path[0]}")
    if sha256(path.read_bytes()) != evidence_sha[0].lower():
        raise ValueError(f"License evidence hash mismatch: {evidence_path[0]}")
    return evidence_path[0], evidence_sha[0].lower()


def _license_from_component(component, extracted_license_ids):
    value = _license(component, extracted_license_ids)
    if value is None:
        raise ValueError(f"Missing or ambiguous explicit license for {component.get('name')}")
    return value


def _refresh_namespace(document, label):
    seed = json.dumps(
        document, sort_keys=True, ensure_ascii=False, separators=(",", ":")
    )
    namespace_id = uuid.uuid5(uuid.NAMESPACE_URL, seed)
    document["documentNamespace"] = (
        f"https://spdx.org/spdxdocs/m031bsp-{label}-" + str(namespace_id)
    )


def apply_component_package_conclusions(document, cyclonedx, source_root, scope):
    extracted_ids = {
        item["licenseId"]
        for item in document.get("hasExtractedLicensingInfos", [])
    }
    root_component = cyclonedx.get("metadata", {}).get("component")
    if not isinstance(root_component, dict):
        raise ValueError("CycloneDX metadata component is required")
    root_packages = [
        item for item in document.get("packages", [])
        if item.get("name") == root_component.get("name")
    ]
    if len(root_packages) != 1:
        raise ValueError("Expected one SPDX package matching the CycloneDX metadata component")

    root_purl = root_component.get("purl")
    root_external_purls = [
        item.get("referenceLocator")
        for item in root_packages[0].get("externalRefs", [])
        if item.get("referenceCategory") == "PACKAGE-MANAGER"
        and item.get("referenceType") == "purl"
    ]
    if (
        not root_purl
        or root_external_purls != [root_purl]
        or root_packages[0].get("versionInfo") != root_component.get("version")
    ):
        raise ValueError("SPDX root package does not exactly match CycloneDX metadata component")

    root_license = _license_from_component(root_component, extracted_ids)
    root_evidence = _verify_license_evidence(root_component, source_root)
    changed = []
    mappings = [(root_packages[0], root_component, root_license, "top-level")]
    directory_names = {
        "Product": ("M031 Device",),
        "TestSample": ("M031 SampleCode", "FreeRTOS"),
    }
    if scope not in directory_names:
        raise ValueError(f"Unexpected SBOM scope: {scope}")

    for name in directory_names[scope]:
        packages = [item for item in document.get("packages", []) if item.get("name") == name]
        components = [item for item in cyclonedx.get("components", []) if item.get("name") == name]
        if len(packages) != 1 or len(components) != 1:
            raise ValueError(f"Expected one SPDX package and CycloneDX component for {name}")
        package, component = packages[0], components[0]
        properties = _properties(component)
        paths = properties.get("bsp:path", [])
        granularities = properties.get("bsp:component-granularity", [])
        if (
            len(paths) != 1
            or granularities != ["directory"]
            or package.get("packageFileName", "").removeprefix("./") != paths[0]
            or package.get("versionInfo") != component.get("version")
        ):
            raise ValueError(f"SPDX directory package does not exactly match CycloneDX: {name}")
        license_value = _license_from_component(component, extracted_ids)
        if name == "FreeRTOS":
            evidence = _verify_license_evidence(component, source_root)
        else:
            evidence = _verify_license_evidence(component, source_root, root_evidence)
        mappings.append((package, component, license_value, evidence[0]))

    for package, component, license_value, evidence_path in mappings:
        if package.get("licenseDeclared") != license_value:
            raise ValueError(f"Declared license does not match CycloneDX for {package['name']}")
        current = package.get("licenseConcluded", "NOASSERTION")
        if current != "NOASSERTION":
            raise ValueError(f"Expected NOASSERTION package conclusion for {package['name']}")
        package["licenseConcluded"] = license_value
        if package is root_packages[0]:
            package["licenseComments"] = (
                "Package-level conclusion maps the exact CycloneDX metadata component "
                f"{component['name']} version {component['version']} with the same "
                f"package URL. The root license is supported by {evidence_path}; "
                "this conclusion does not replace the independently licensed "
                "dependency packages."
            )
        else:
            properties = _properties(component)
            source = properties.get("bsp:component-source", [None])[0]
            upstream = properties.get("bsp:upstream-repository", [None])[0]
            package["licenseComments"] = (
                "Package-level conclusion maps the exact CycloneDX directory "
                f"component {component['name']} at {properties['bsp:path'][0]} "
                f"version {component['version']} with license {license_value}. "
                f"License evidence: {evidence_path}."
                + (f" Upstream source: {source}; {upstream}." if source or upstream else "")
                + " This conclusion is not propagated to individual File entries; "
                "file-level exceptions remain unchanged."
            )
        changed.append(package["name"])

    document["creationInfo"]["comment"] += (
        f" Package-level license conclusions were mapped from the exact "
        f"{scope} CycloneDX root and directory components; no file-level "
        "conclusions were inferred by this mapping."
    )
    _refresh_namespace(document, "component-package-licenses")
    return changed


def compact_directory_package(document, package_name, relative_path, expected_files):
    packages = [item for item in document.get("packages", []) if item.get("name") == package_name]
    if len(packages) != 1:
        raise ValueError(f"Expected one directory package: {package_name}")
    package = packages[0]
    if package.get("licenseConcluded") != "Apache-2.0":
        raise ValueError(f"Unexpected component license for {package_name}")

    package_id = package["SPDXID"]
    prefix = relative_path.rstrip("/") + "/"
    package_files = [
        item for item in document.get("files", [])
        if item["fileName"].removeprefix("./").startswith(prefix)
    ]
    if len(package_files) != expected_files or any(
        item.get("licenseConcluded") != "Apache-2.0" for item in package_files
    ):
        raise ValueError(f"Unexpected file inventory for {package_name}")
    file_ids = {item["SPDXID"] for item in package_files}
    related = []
    retained = []
    for relation in document.get("relationships", []):
        touches_file = (
            relation["spdxElementId"] in file_ids
            or relation["relatedSpdxElement"] in file_ids
        )
        if not touches_file:
            retained.append(relation)
        elif (
            relation["relationshipType"] == "CONTAINS"
            and relation["spdxElementId"] == package_id
            and relation["relatedSpdxElement"] in file_ids
        ):
            related.append(relation)
        else:
            raise ValueError(f"Unexpected relationship to {package_name} File")
    if len(related) != len(package_files):
        raise ValueError(f"Incomplete or ambiguous relationships for {package_name}")

    generated_note = re.compile(
        r"\s*Directory-package candidate for "
        + re.escape(relative_path)
        + r": [\d,]+ present worktree files; packageVerificationCode "
          r"[0-9a-f]+\. No formal delivery archive or release scope is "
          r"(?:verified|claimed)\."
    )
    comment, substitutions = generated_note.subn("", package.get("comment", ""))
    if substitutions != 1:
        raise ValueError(f"Expected one generated inventory note for {package_name}")
    package["comment"] = (
        comment.rstrip()
        + f" Represented at component/package granularity; the {expected_files}-File "
        "inventory is omitted because all entries match the package-level "
        "Apache-2.0 conclusion and no file-level exception was identified."
    )
    package["filesAnalyzed"] = False
    package.pop("packageFileName", None)
    package.pop("packageVerificationCode", None)
    document["files"] = [
        item for item in document["files"] if item["SPDXID"] not in file_ids
    ]
    document["relationships"] = retained
    document["creationInfo"]["comment"] += (
        f" {package_name} is represented as an Apache-2.0 component package; "
        f"its {expected_files} matching File entries and CONTAINS relationships "
        "are omitted. No file-level exceptions were identified."
    )
    _refresh_namespace(document, "component-package-licenses")
    return {"removedFileCount": len(package_files), "removedRelationshipCount": len(related)}


def compact_samplecode_directory(document):
    packages = [p for p in document.get("packages", []) if p.get("name") == "M031 SampleCode"]
    if len(packages) != 1:
        raise ValueError("Expected one M031 SampleCode package")
    package = packages[0]
    if package.get("filesAnalyzed") is not True or "packageVerificationCode" not in package:
        raise ValueError("Expected analyzed SampleCode package with verification code")
    package_id = package["SPDXID"]
    files = [
        f for f in document.get("files", [])
        if f.get("fileName", "").removeprefix("./").startswith("SampleCode/")
    ]
    if len(files) != 4808 or len({f["SPDXID"] for f in files}) != len(files):
        raise ValueError("Unexpected SampleCode File inventory")
    pdfs = [f for f in files if f["fileName"].removeprefix("./") in PRINTER_PDFS]
    if len(pdfs) != 2 or {f["fileName"].removeprefix("./") for f in pdfs} != set(PRINTER_PDFS):
        raise ValueError("Expected one File entry for each printer PDF")
    defaults = [f for f in files if f.get("licenseComments") == DIRECTORY_DEFAULT_COMMENT]
    if len(defaults) != 4764 or any(
        set(f) != {"SPDXID", "fileName", "checksums", "licenseConcluded",
                   "licenseInfoInFiles", "licenseComments", "copyrightText"}
        or f["licenseConcluded"] != "Apache-2.0"
        or f["licenseInfoInFiles"] != ["NOASSERTION"]
        or f["copyrightText"] != "NOASSERTION"
        for f in defaults
    ):
        raise ValueError("Unexpected default-only SampleCode File inventory")
    removed_ids = {f["SPDXID"] for f in defaults + pdfs}
    retained = [f for f in files if f["SPDXID"] not in removed_ids]
    if len(retained) != 42:
        raise ValueError("Unexpected exceptional SampleCode File inventory")
    file_ids = {f["SPDXID"] for f in files}
    contains = []
    relationships = []
    for relation in document.get("relationships", []):
        src, dst = relation["spdxElementId"], relation["relatedSpdxElement"]
        if src == package_id and relation["relationshipType"] == "CONTAINS":
            if dst not in file_ids:
                raise ValueError("Unexpected SampleCode CONTAINS relationship")
            contains.append(relation)
        elif src in removed_ids or dst in removed_ids:
            raise ValueError("Unexpected relationship to a removed SampleCode File")
        else:
            relationships.append(relation)
    if len(contains) != len(files) or {r["relatedSpdxElement"] for r in contains} != file_ids:
        raise ValueError("Incomplete or duplicate SampleCode File relationships")
    note_pattern = re.compile(
        r"\s*Directory-package candidate for SampleCode: 4,?808 present worktree files; "
        r"packageVerificationCode [0-9a-f]+\. No formal delivery archive or release scope is "
        r"(?:verified|claimed)\."
    )
    comment, count = note_pattern.subn("", package.get("comment", ""))
    if count != 1:
        raise ValueError("Expected SampleCode verification-code inventory note")
    package["comment"] = (
        comment.rstrip()
        + " SampleCode is represented at directory-component granularity; its "
        "default-only File inventory and the two printer PDF File entries "
        "are not listed individually. The PDFs remain in scope and no PDF license "
        "is inferred. Separately identified exceptional File records are retained; "
        "OTHER relationships identify their scope, not a complete file inventory."
    )
    package["filesAnalyzed"] = False
    package.pop("packageVerificationCode")
    package.pop("packageFileName", None)
    package.pop("licenseInfoFromFiles", None)
    document["files"] = [f for f in document["files"] if f["SPDXID"] not in removed_ids]
    relationships.extend({
        "spdxElementId": package_id,
        "relationshipType": "OTHER",
        "relatedSpdxElement": f["SPDXID"],
        "comment": "Exception record within SampleCode scope; not a complete package file inventory.",
    } for f in retained)
    document["relationships"] = relationships
    document["creationInfo"]["comment"] += (
        " M031 SampleCode is represented at directory-component granularity. "
        "Default-only File entries and two printer PDF entries are omitted; "
        "separately identified exceptional File records remain. The PDF licenses "
        "are not inferred."
    )
    _refresh_namespace(document, "samplecode-component-scope")
    return {"defaultFilesRemoved": len(defaults), "pdfFilesRemoved": len(pdfs),
            "exceptionFilesRetained": len(retained), "containsRemoved": len(contains)}


def aggregate_vcom_files(document, cyclonedx, source_root):
    packages = [p for p in document.get("packages", []) if p.get("name") == "M031 SampleCode"]
    components = [c for c in cyclonedx.get("components", []) if c.get("name") == "M031 SampleCode"]
    if len(packages) != 1 or len(components) != 1:
        raise ValueError("Expected one SampleCode package and CycloneDX component")
    package, component = packages[0], components[0]
    properties = _properties(component)
    evidence_path = "Document/SBOM/evidence/binary-license-database.json"
    if (
        package.get("filesAnalyzed") is not False
        or properties.get("bsp:path") != ["SampleCode"]
        or properties.get("bsp:component-granularity") != ["directory"]
        or properties.get("bsp:aggregated-artifact-evidence") != [evidence_path]
        or properties.get("bsp:aggregated-artifact-scope") != [
            "Ten VCOM INF/CAT artifacts are represented at directory level; "
            "their exact hashes and unresolved license records remain in the evidence database."
        ]
    ):
        raise ValueError("Unexpected SampleCode aggregate scope or evidence")
    evidence_bytes = (source_root / evidence_path).read_bytes()
    if properties.get("bsp:aggregated-artifact-evidence-sha256") != [sha256(evidence_bytes)]:
        raise ValueError("SampleCode aggregate evidence SHA-256 mismatch")
    evidence = json.loads(evidence_bytes)
    file_ids = set()
    for path in VCOM_PATHS:
        records = [r for r in evidence.get("records", []) if r.get("path") == path]
        files = [f for f in document.get("files", [])
                 if f.get("fileName", "").removeprefix("./") == path]
        if len(records) != 1 or len(files) != 1:
            raise ValueError(f"Expected one evidence record and File for {path}")
        record, file_entry = records[0], files[0]
        if (
            record.get("license") != "NOASSERTION"
            or record.get("status") != "unresolved"
            or record.get("sbomRepresentation") != "directory-aggregate"
            or record.get("sbomAggregateRef") != component.get("bom-ref")
            or file_entry.get("licenseConcluded") != "NOASSERTION"
            or record.get("sha256") != _sha256(file_entry.get("checksums", []), "algorithm", "checksumValue")
            or record.get("sha256") != sha256((source_root / path).read_bytes())
        ):
            raise ValueError(f"VCOM evidence, File or source hash mismatch: {path}")
        file_id = file_entry["SPDXID"]
        refs = [r for r in document.get("relationships", [])
                if file_id in (r["spdxElementId"], r["relatedSpdxElement"])]
        if len(refs) != 1 or not (
            refs[0]["spdxElementId"] == package["SPDXID"]
            and refs[0]["relatedSpdxElement"] == file_id
            and refs[0]["relationshipType"] == "OTHER"
        ):
            raise ValueError(f"Unexpected relationship to VCOM File: {path}")
        if any(p.get("packageFileName", "").removeprefix("./") == path
               for p in document.get("packages", [])):
            raise ValueError(f"Unexpected standalone VCOM package: {path}")
        file_ids.add(file_id)
    if len(file_ids) != len(VCOM_PATHS):
        raise ValueError("VCOM File IDs are not unique")
    document["files"] = [f for f in document["files"] if f["SPDXID"] not in file_ids]
    document["relationships"] = [
        r for r in document["relationships"]
        if r["spdxElementId"] not in file_ids and r["relatedSpdxElement"] not in file_ids
    ]
    package["comment"] += (
        " The ten VCOM INF/CAT files remain in SampleCode scope but are not "
        "individual SPDX elements. Their exact paths, SHA-256 values and unresolved "
        f"license records are retained in {evidence_path} (SHA-256 "
        f"{sha256(evidence_bytes)}); the directory license is not an individual "
        "license conclusion for these files."
    )
    document["creationInfo"]["comment"] += (
        " Ten VCOM INF/CAT files are represented at SampleCode component level; "
        "their individual licenses remain unresolved in the referenced evidence."
    )
    _refresh_namespace(document, "vcom-component-scope")
    return {"vcomFilesRemoved": len(file_ids), "relationshipsRemoved": len(file_ids)}


def apply_freertos_sample_notices(document, source_root):
    entries = {}
    source_text = {}
    for path, digest in FREERTOS_SAMPLE_HASHES.items():
        files = [f for f in document.get("files", [])
                 if f.get("fileName", "").removeprefix("./") == path]
        if len(files) != 1:
            raise ValueError(f"Expected one FreeRTOS sample File: {path}")
        file_entry = files[0]
        data = (source_root / path).read_bytes()
        if (
            sha256(data) != digest
            or _sha256(file_entry.get("checksums", []), "algorithm", "checksumValue") != digest
            or file_entry.get("licenseConcluded") != "NOASSERTION"
            or file_entry.get("licenseInfoInFiles") != ["NOASSERTION"]
        ):
            raise ValueError(f"FreeRTOS sample File or source hash mismatch: {path}")
        entries[path] = file_entry
        source_text[path] = data.decode("utf-8-sig")
    legacy_paths = tuple(FREERTOS_SAMPLE_HASHES)[:2]
    for path in legacy_paths:
        text = source_text[path]
        if ("FreeRTOS V7.4.0" not in text
                or "GNU General Public License (version 2)" not in text
                or "AND MODIFIED BY the FreeRTOS exception." not in text):
            raise ValueError(f"Unexpected legacy FreeRTOS notice: {path}")
    main_path = "SampleCode/FreeRTOS/main.c"
    text = source_text[main_path]
    if "FreeRTOS Kernel V10.0.0" not in text:
        raise ValueError("Unexpected FreeRTOS main.c version notice")
    start = text.index(" * Permission is hereby granted")
    end_marker = " * CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE."
    end = text.index(end_marker, start) + len(end_marker)
    extracted = "\n".join(line.removeprefix(" * ") if line != " *" else ""
                          for line in text[start:end].splitlines())
    if "If you wish to use our Amazon\nFreeRTOS name, please do so in a fair use way that does not cause confusion." not in extracted:
        raise ValueError("Missing FreeRTOS name fair-use language")
    license_id = "LicenseRef-scancode-freertos-mit"
    extracted_infos = document.setdefault("hasExtractedLicensingInfos", [])
    if any(item.get("licenseId") == license_id for item in extracted_infos):
        raise ValueError("Unexpected existing FreeRTOS MIT variant LicenseRef")
    extracted_infos.append({
        "licenseId": license_id,
        "name": "FreeRTOS MIT variant with name fair-use text",
        "extractedText": extracted,
        "seeAlsos": ["https://scancode-licensedb.aboutcode.org/freertos-mit.html"],
        "comment": "Exact license text extracted from the hash-verified FreeRTOS sample main.c header; "
                   "the additional name-use sentence prevents an unqualified SPDX MIT text match.",
    })
    for path in legacy_paths:
        entries[path]["licenseConcluded"] = "GPL-2.0-only WITH freertos-exception-2.0"
        entries[path]["licenseComments"] = (
            "The hash-verified FreeRTOS V7.4.0 header states GPL version 2 "
            "modified by the FreeRTOS exception, without an or-later option. "
            "The conclusion is a manual assessment using the V7.4.0 release "
            "license and the SPDX exception; their substantive conditions match. "
            "The release text says \"it's\" where the SPDX text says \"its\", "
            "so this is not a strict SPDX text match. The header does not include "
            "the full exception, and licenseInfoInFiles remains NOASSERTION. "
            "Release license: https://github.com/FreeRTOS/FreeRTOS/blob/"
            "ab65cc60c9e1d5a10fa960e3813fcb2ef3f3f723/FreeRTOS/License/license.txt "
            "(SHA-256 896c9971756a2b81f4faa919ab55aebe838affa29ed0e2c42e0ef4cc56227f56); "
            "SPDX exception: https://spdx.org/licenses/freertos-exception-2.0.html. "
            "This assessment is not legal approval."
        )
    main = entries[main_path]
    main["licenseConcluded"] = license_id
    main["licenseInfoInFiles"] = [license_id]
    main["licenseComments"] = (
        "The hash-verified FreeRTOS V10.0.0 header contains the FreeRTOS MIT "
        "variant, including the Amazon FreeRTOS name fair-use sentence. The "
        "complete license notice is reproduced in the extracted LicenseRef. "
        "It is not represented as an unqualified SPDX MIT match."
    )
    document["creationInfo"]["comment"] += (
        " Three FreeRTOS sample notices were reviewed against hash-verified "
        "source headers. The two GPLv2-plus-exception notices have manually "
        "assessed conclusions with a documented non-strict text match; "
        "main.c uses a LicenseRef for its MIT-style notice with name-use text."
    )
    _refresh_namespace(document, "freertos-sample-notices")
    return {"legacyConcluded": 2, "mitVariantConcluded": 1}


def aggregate_sample_iso(document, source_root):
    packages = [p for p in document.get("packages", []) if p.get("name") == "M031 SampleCode"]
    files = [f for f in document.get("files", [])
             if f.get("fileName", "").removeprefix("./") == SAMPLE_ISO_PATH]
    if len(packages) != 1 or len(files) != 1 or packages[0].get("filesAnalyzed") is not False:
        raise ValueError("Expected one SampleCode package and one ISO File")
    package, file_entry = packages[0], files[0]
    if (
        file_entry.get("licenseConcluded") != "NOASSERTION"
        or file_entry.get("licenseInfoInFiles") != ["NOASSERTION"]
        or _sha256(file_entry.get("checksums", []), "algorithm", "checksumValue")
        != sha256((source_root / SAMPLE_ISO_PATH).read_bytes())
    ):
        raise ValueError("ISO license or SHA-256 mismatch")
    if any(p.get("packageFileName", "").removeprefix("./") == SAMPLE_ISO_PATH
           for p in document.get("packages", [])):
        raise ValueError("Unexpected standalone ISO package")
    file_id = file_entry["SPDXID"]
    refs = [r for r in document.get("relationships", [])
            if file_id in (r["spdxElementId"], r["relatedSpdxElement"])]
    if len(refs) != 1 or not (
        refs[0]["spdxElementId"] == package["SPDXID"]
        and refs[0]["relatedSpdxElement"] == file_id
        and refs[0]["relationshipType"] == "OTHER"
    ):
        raise ValueError("Unexpected relationship to ISO File")
    document["files"] = [f for f in document["files"] if f["SPDXID"] != file_id]
    document["relationships"] = [
        r for r in document["relationships"]
        if r["spdxElementId"] != file_id and r["relatedSpdxElement"] != file_id
    ]
    package["comment"] += (
        " The mass-storage sample ISO remains in SampleCode scope but is not "
        "an individual SPDX element; its license remains unresolved and is not "
        "inferred from the directory license."
    )
    document["creationInfo"]["comment"] += (
        " The mass-storage sample ISO is represented at SampleCode component "
        "level; its individual license remains unresolved."
    )
    _refresh_namespace(document, "sample-iso-component-scope")
    return {"isoFilesRemoved": 1, "relationshipsRemoved": 1}


def apply_ws_fmc_bin_conclusions(document, cyclonedx, source_root):
    components = _components_by_file_path(cyclonedx)
    files = {
        item["fileName"].removeprefix("./"): item
        for item in document.get("files", [])
    }
    conclusions = []
    for path in FMC_BIN_PATHS:
        matches = components.get(path, [])
        if len(matches) != 1 or path not in files:
            raise ValueError(f"Expected one CycloneDX component and SPDX File for {path}")
        component = matches[0]
        license_items = component.get("licenses", [])
        if (
            len(license_items) != 1
            or (
                license_items[0].get("expression")
                != "LicenseRef-Nuvoton-Proprietary"
                and license_items[0].get("license", {}).get("id")
                != "LicenseRef-Nuvoton-Proprietary"
            )
        ):
            raise ValueError(f"Unexpected source CycloneDX label for {path}")
        file_entry = files[path]
        spdx_hash = _sha256(file_entry.get("checksums", []), "algorithm", "checksumValue")
        cdx_hash = _sha256(component.get("hashes", []), "alg", "content")
        actual_hash = sha256((source_root / path).read_bytes())
        if spdx_hash != cdx_hash or spdx_hash != actual_hash:
            raise ValueError(f"FMC BIN path or SHA-256 mismatch: {path}")
        if file_entry.get("licenseConcluded") != "NOASSERTION":
            raise ValueError(f"Expected NOASSERTION before applying WS direction: {path}")
        file_entry["licenseConcluded"] = "Apache-2.0"
        file_entry["licenseComments"] = (
            'Conclusion set to Apache-2.0 per the user-reported WS instruction: '
            '"ws指示FMC BIN用 APACHE 2.0". This is not a license notice verified '
            "from the BIN. The source CycloneDX component has the unresolved "
            "label LicenseRef-Nuvoton-Proprietary; that label is not the basis "
            "for this conclusion. This applies only to this FMC IAP BIN and is "
            "not extended to separately identified runtime components."
        )
        conclusions.append(path)

    document["creationInfo"]["comment"] += (
        " The eight FMC IAP BIN File licenseConcluded values are Apache-2.0 "
        "per the user-reported WS instruction; this source is not inferred "
        "from license text in the BIN and is not applied to separate runtime "
        "components."
    )
    _refresh_namespace(document, "ws-fmc-bin-license")
    return conclusions


def _apply_one(item, path, checksums, components, extracted_license_ids):
    matches = components.get(path, [])
    if not matches:
        return False
    if len(matches) != 1:
        return False

    component = matches[0]
    statuses = _properties(component).get("bsp:license-status", [])
    if len(statuses) > 1:
        raise ValueError(f"Ambiguous CycloneDX license status for {path}")
    if "unresolved" in statuses:
        return False
    license_value = _license(component, extracted_license_ids)
    if license_value is None:
        return False

    spdx_sha = _sha256(checksums, "algorithm", "checksumValue")
    component_sha = _sha256(component.get("hashes", []), "alg", "content")
    if spdx_sha != component_sha:
        raise ValueError(f"CycloneDX SHA-256 mismatch for {path}")

    current = item.get("licenseConcluded", "NOASSERTION")
    if current != "NOASSERTION":
        return False

    item["licenseConcluded"] = license_value
    item["licenseComments"] = LICENSE_COMMENT
    return True


def apply_conclusions(document, cyclonedx):
    components = _components_by_file_path(cyclonedx)
    explicitly_unconcluded = {
        package["packageFileName"].removeprefix("./")
        for package in document.get("packages", [])
        if package.get("packageFileName")
        and package.get("licenseConcluded") == "NOASSERTION"
        and package.get("licenseComments")
    }
    extracted_license_ids = {
        item["licenseId"]
        for item in document.get("hasExtractedLicensingInfos", [])
    }
    changed = {"packages": [], "files": []}

    for package in document.get("packages", []):
        path = package.get("packageFileName")
        if not path:
            continue
        path = path.removeprefix("./")
        if path in explicitly_unconcluded:
            continue
        if _apply_one(
            package, path, package.get("checksums", []), components, extracted_license_ids
        ):
            changed["packages"].append(path)

    for file_entry in document.get("files", []):
        path = file_entry["fileName"].removeprefix("./")
        if path in explicitly_unconcluded:
            continue
        if _apply_one(
            file_entry, path, file_entry.get("checksums", []), components, extracted_license_ids
        ):
            changed["files"].append(path)

    if any(changed.values()):
        document["creationInfo"]["comment"] += (
            " SPDX licenseConcluded values were updated only where one CycloneDX "
            "file-granularity component had one explicit license and an exact "
            "path and SHA-256 match. Directory components were not propagated "
            "to individual files."
        )
        namespace_seed = json.dumps(
            document, sort_keys=True, ensure_ascii=False, separators=(",", ":")
        )
        namespace_id = uuid.uuid5(uuid.NAMESPACE_URL, namespace_seed)
        document["documentNamespace"] = (
            "https://spdx.org/spdxdocs/m031bsp-cdx-license-map-" + str(namespace_id)
        )

    return changed


def apply_cmsis_package_conclusion(document, cyclonedx, cmsis_version_header):
    version_text = cmsis_version_header.decode("utf-8", errors="replace")
    if not re.search(r"#define\s+__CM_CMSIS_VERSION_MAIN\s+\(\s*6U\s*\)", version_text):
        raise ValueError("Unexpected CMSIS-Core main version")
    if not re.search(r"#define\s+__CM_CMSIS_VERSION_SUB\s+\(\s*1U\s*\)", version_text):
        raise ValueError("Unexpected CMSIS-Core sub version")

    packages = [item for item in document.get("packages", []) if item.get("name") == "CMSIS"]
    components = [item for item in cyclonedx.get("components", [])
                  if item.get("name") == "CMSIS"]
    if len(packages) != 1 or len(components) != 1:
        raise ValueError("Expected one CMSIS SPDX package and CycloneDX component")

    properties = {}
    for prop in components[0].get("properties", []):
        properties.setdefault(prop.get("name"), []).append(prop.get("value"))
    if properties.get("bsp:component-source") != ["Arm Ltd."]:
        raise ValueError("CycloneDX CMSIS source is not Arm Ltd.")
    if properties.get("bsp:upstream-repository") != [
        "https://github.com/ARM-software/CMSIS_6"
    ]:
        raise ValueError("CycloneDX CMSIS upstream repository mismatch")
    if properties.get("bsp:version-evidence") != [
        "Library/CMSIS/Core/Include/cmsis_version.h"
    ]:
        raise ValueError("CycloneDX CMSIS version evidence mismatch")
    if properties.get("bsp:license-evidence") != ["LICENSE"]:
        raise ValueError("CycloneDX CMSIS license evidence mismatch")
    licenses = components[0].get("licenses", [])
    if len(licenses) != 1 or licenses[0].get("license", {}).get("id") != "Apache-2.0":
        raise ValueError("CycloneDX CMSIS component does not declare Apache-2.0")

    package = packages[0]
    if package.get("licenseConcluded") != "NOASSERTION":
        if package.get("licenseConcluded") == "Apache-2.0":
            return False
        raise ValueError("Existing CMSIS package conclusion is not NOASSERTION")

    package["licenseConcluded"] = "Apache-2.0"
    package["licenseComments"] = CMSIS_LICENSE_COMMENT
    document["creationInfo"]["comment"] += (
        " CMSIS package licenseConcluded is Apache-2.0 based on the exact "
        "CMSIS-Core 6.1.0 version header, source CycloneDX CMSIS component, "
        "and Arm CMSIS_6 v6.1.0 LICENSE "
        "(https://github.com/ARM-software/CMSIS_6/blob/"
        "b0bbb0423b278ca632cfe1474eb227961d835fd2/LICENSE); "
        "ST CMSIS-Core CycloneDX reference "
        "(https://github.com/STMicroelectronics/cmsis-core/blob/master/"
        "sbom_cdx.json). No file-level license was inferred."
    )
    namespace_seed = json.dumps(
        document, sort_keys=True, ensure_ascii=False, separators=(",", ":")
    )
    namespace_id = uuid.uuid5(uuid.NAMESPACE_URL, namespace_seed)
    document["documentNamespace"] = (
        "https://spdx.org/spdxdocs/m031bsp-cmsis-license-" + str(namespace_id)
    )
    return True


def compact_cmsis_directory(document, cmsis_evidence):
    packages = [item for item in document.get("packages", []) if item.get("name") == "CMSIS"]
    roots = [item for item in document.get("packages", []) if item.get("name") == "MCU Driver"]
    if len(packages) != 1 or len(roots) != 1:
        raise ValueError("Expected one CMSIS package and one MCU Driver root package")

    cmsis = packages[0]
    root = roots[0]
    if cmsis.get("licenseConcluded") != "Apache-2.0":
        raise ValueError("CMSIS package conclusion must remain Apache-2.0")

    files = document.get("files", [])
    cmsis_files = [
        item for item in files
        if item["fileName"].removeprefix("./").startswith("Library/CMSIS/")
    ]
    jquery_files = [
        item for item in cmsis_files
        if item["fileName"].lower().endswith("/jquery.js")
    ]
    if not cmsis_files or not jquery_files:
        raise ValueError("Expected CMSIS directory files and jQuery evidence files")

    evidence = json.loads(cmsis_evidence) if isinstance(cmsis_evidence, bytes) else cmsis_evidence
    expected_hash = evidence.get("jqueryCoreSha256", "").lower()
    if not expected_hash or "/3.6.0/" not in evidence.get("jqueryCoreSource", ""):
        raise ValueError("CMSIS evidence does not identify jQuery 3.6.0")
    if "/3.6.0/" not in evidence.get("jqueryLicense", ""):
        raise ValueError("CMSIS evidence does not identify the jQuery 3.6.0 license")

    evidence_records = [
        record for record in evidence.get("records", [])
        if record.get("license") == "MIT"
        and any(path.endswith("/jquery.js") for path in record.get("paths", []))
    ]
    if len(evidence_records) != 1:
        raise ValueError("Expected one path-bound jQuery 3.6.0 MIT evidence record")
    evidence_paths = set(evidence_records[0]["paths"])
    candidate_paths = {
        item["fileName"].removeprefix("./") for item in jquery_files
    }
    if candidate_paths != evidence_paths:
        raise ValueError("Candidate jQuery paths do not match CMSIS 6.1.0 evidence")
    for item in jquery_files:
        if item.get("licenseConcluded") != "MIT":
            raise ValueError(f"jQuery license conclusion is not MIT: {item['fileName']}")
        if _sha256(item.get("checksums", []), "algorithm", "checksumValue") != evidence_records[0]["sha256"].lower():
            raise ValueError(f"jQuery file SHA-256 does not match evidence: {item['fileName']}")

    cmsis_id = cmsis["SPDXID"]
    removed_ids = {item["SPDXID"] for item in cmsis_files}
    remaining_files = [item for item in files if item["SPDXID"] not in removed_ids]
    if len(files) - len(remaining_files) != len(cmsis_files):
        raise ValueError("Duplicate SPDX file identities in CMSIS inventory")

    retained_relationships = []
    removed_relationships = []
    for relation in document.get("relationships", []):
        touches_removed = (
            relation["spdxElementId"] in removed_ids
            or relation["relatedSpdxElement"] in removed_ids
        )
        if not touches_removed:
            retained_relationships.append(relation)
        elif (
            relation["relationshipType"] == "CONTAINS"
            and relation["spdxElementId"] == cmsis_id
            and relation["relatedSpdxElement"] in removed_ids
        ):
            removed_relationships.append(relation)
        else:
            raise ValueError("Unexpected relationship references a removed CMSIS file")
    if len(removed_relationships) != len(cmsis_files):
        raise ValueError("CMSIS file references are incomplete or ambiguous")

    generated_note = re.compile(
        r"\s*Directory-package candidate for Library/CMSIS: [\d,]+ present worktree "
        r"files; packageVerificationCode [0-9a-f]+\. No formal delivery archive "
        r"or release scope is (?:verified|claimed)\."
    )
    old_comment = cmsis.get("comment", "")
    new_comment, substitutions = generated_note.subn("", old_comment)
    if substitutions != 1:
        raise ValueError("Expected one generated CMSIS directory inventory note")
    cmsis["comment"] = (
        new_comment.rstrip()
        + " Represented at component/package granularity; the previous 2,188-file "
        "directory expansion is omitted. Thirteen identical jQuery 3.6.0 "
        "documentation copies are represented by a separate MIT package. Other "
        "documentation assets are not assigned inferred licenses by this package."
    )
    cmsis["filesAnalyzed"] = False
    cmsis.pop("packageFileName", None)
    cmsis.pop("packageVerificationCode", None)

    jquery_id = "SPDXRef-" + uuid.uuid5(
        uuid.NAMESPACE_URL, "M031BSP:CMSIS:jquery:3.6.0"
    ).hex
    if any(item.get("SPDXID") == jquery_id for item in document.get("packages", [])):
        raise ValueError("Generated jQuery SPDX identifier already exists")
    jquery_package = {
        "SPDXID": jquery_id,
        "name": "jQuery",
        "versionInfo": "3.6.0",
        "downloadLocation": "https://github.com/jquery/jquery/tree/3.6.0",
        "filesAnalyzed": False,
        "licenseConcluded": "MIT",
        "licenseDeclared": "MIT",
        "copyrightText": "NOASSERTION",
        "licenseComments": (
            "MIT for the separately identified jQuery 3.6.0 component, based on "
            "the CMSIS 6.1.0 bundled-file and upstream license evidence. Thirteen "
            "identical documentation copies are represented as this single "
            "component; this does not assert that the bundled files contain no "
            "other libraries. See Document/SBOM/evidence/"
            "cmsis-documentation-license-evidence.json."
        ),
        "comment": (
            "Separate documentation component, following the component-level "
            "CMSIS-Core representation in the ST CMSIS-Core CycloneDX. Upstream "
            "sources: " + evidence["jqueryCoreSource"] + " and "
            + evidence["jqueryLicense"] + "; ST reference: "
            "https://github.com/STMicroelectronics/cmsis-core/blob/master/"
            "sbom_cdx.json."
        ),
        "externalRefs": [
            {
                "referenceCategory": "PACKAGE-MANAGER",
                "referenceType": "purl",
                "referenceLocator": "pkg:npm/jquery@3.6.0",
            }
        ],
    }
    document["packages"].append(jquery_package)
    if not any(
        item["spdxElementId"] == root["SPDXID"]
        and item["relatedSpdxElement"] == cmsis_id
        and item["relationshipType"] == "DEPENDS_ON"
        for item in retained_relationships
    ):
        raise ValueError("Missing existing root-to-CMSIS dependency")
    if any(
        item["spdxElementId"] == root["SPDXID"]
        and item["relatedSpdxElement"] == jquery_id
        for item in retained_relationships
    ):
        raise ValueError("Unexpected pre-existing jQuery relationship")
    retained_relationships.append({
        "spdxElementId": root["SPDXID"],
        "relationshipType": "DEPENDS_ON",
        "relatedSpdxElement": jquery_id,
    })

    document["files"] = remaining_files
    document["relationships"] = retained_relationships
    document["creationInfo"]["comment"] += (
        " CMSIS is represented as a component package without directory-expanded "
        "File entries; jQuery 3.6.0 is a separate MIT package with a root "
        "dependency relationship. Unidentified CMSIS documentation assets are "
        "not assigned inferred file-level licenses."
    )
    namespace_seed = json.dumps(
        document, sort_keys=True, ensure_ascii=False, separators=(",", ":")
    )
    namespace_id = uuid.uuid5(uuid.NAMESPACE_URL, namespace_seed)
    document["documentNamespace"] = (
        "https://spdx.org/spdxdocs/m031bsp-cmsis-component-" + str(namespace_id)
    )
    return {
        "removedFileCount": len(cmsis_files),
        "removedRelationshipCount": len(removed_relationships),
        "jqueryFileCount": len(jquery_files),
        "jqueryPackageSpdxId": jquery_id,
    }


def canonical_json(document):
    return (json.dumps(document, indent=2, ensure_ascii=False) + "\n").encode("utf-8")


def sha256(data):
    return hashlib.sha256(data).hexdigest()
