#!/usr/bin/env python3
"""Generate SPDX 2.3 alternatives from the checked-in CycloneDX snapshots."""

import argparse
import datetime
import hashlib
import json
import uuid
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
PAIRS = (
    ("M031BSP_Product_SBOM_cdx.json", "M031BSP_Product_SBOM_spdx.json"),
    ("M031BSP_TestSample_SBOM_cdx.json", "M031BSP_TestSample_SBOM_spdx.json"),
)


def digest(data):
    return hashlib.sha256(data).hexdigest()


def component_id(component):
    return "SPDXRef-" + digest(component["bom-ref"].encode("utf-8"))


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
    if path and (ROOT / path).is_file():
        package["packageFileName"] = path
        package["checksums"], _ = artifact_checksums(component, path)
    return package


def make_file(component):
    values, sha1 = artifact_checksums(component, component["name"])
    values.append({"algorithm": "SHA1", "checksumValue": sha1})
    return {
        "SPDXID": component_id(component),
        "fileName": component["name"],
        "checksums": values,
        "licenseConcluded": "NOASSERTION",
        "licenseInfoInFiles": ["NOASSERTION"],
        "copyrightText": "NOASSERTION",
        "comment": component_comment(component),
    }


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
    for dependency in bom.get("dependencies", []):
        source_id = ids[dependency["ref"]]
        for target in dependency.get("dependsOn", []):
            result["relationships"].append({
                "spdxElementId": source_id,
                "relationshipType": "DEPENDS_ON",
                "relatedSpdxElement": ids[target],
            })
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
