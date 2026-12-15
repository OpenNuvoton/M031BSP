#!/usr/bin/env python3
"""Generate unsigned CycloneDX review candidates synchronized with SPDX."""

import argparse
import copy
import datetime
import json
import uuid

import generate_spdx as spdx


ROOT = spdx.ROOT
PAIRS = (
    (spdx.PAIRS[0], "M031BSP_Product_SBOM_cdx_review_candidate.json"),
    (spdx.PAIRS[1], "M031BSP_TestSample_SBOM_cdx_review_candidate.json"),
)
PREFIX = "bsp:spdx-sync:"


def build(source_name, source_bytes, spdx_name, spdx_bytes, timestamp):
    source = json.loads(source_bytes)
    document = json.loads(spdx_bytes)
    if "signature" not in source:
        raise ValueError(f"Expected signed source snapshot: {source_name}")
    expected = spdx.convert(source_name, source_bytes, document["creationInfo"]["created"])
    if document != expected:
        raise ValueError(f"SPDX does not match signed source and conversion: {spdx_name}")

    candidate = copy.deepcopy(source)
    del candidate["signature"]
    serial = uuid.uuid5(uuid.NAMESPACE_URL, f"{source_name}:{spdx.digest(source_bytes)}:"
                                           f"{spdx_name}:{spdx.digest(spdx_bytes)}")
    candidate["serialNumber"] = f"urn:uuid:{serial}"
    candidate["version"] = 1
    metadata = candidate["metadata"]
    metadata["timestamp"] = timestamp
    properties = metadata.setdefault("properties", [])
    for prop in properties:
        if prop["name"] == "bsp:signature-purpose":
            prop["name"] = PREFIX + "signed-source-signature-purpose"
    properties.extend([
        {"name": PREFIX + "status", "value": "unsigned-review-candidate-not-release-approved"},
        {"name": PREFIX + "signed-source-file", "value": source_name},
        {"name": PREFIX + "signed-source-sha256", "value": spdx.digest(source_bytes)},
        {"name": PREFIX + "spdx-file", "value": spdx_name},
        {"name": PREFIX + "spdx-sha256", "value": spdx.digest(spdx_bytes)},
        {"name": PREFIX + "license-semantics",
         "value": "SPDX fields below are copied as review information, not additional license conclusions. "
                  "Extracted license texts remain in the hash-bound SPDX document."},
    ])
    elements = {item["SPDXID"]: item for item in document["packages"] + document.get("files", [])}
    components = [metadata["component"], *candidate["components"]]
    static_links = [r for r in document["relationships"] if r["relationshipType"] == "STATIC_LINK"]
    runtime_ids = {r["relatedSpdxElement"] for r in static_links}
    if len(components) + len(runtime_ids) != len(elements):
        raise ValueError("Component count differs between source and SPDX")
    for component in components:
        element = elements[spdx.component_id(component)]
        properties = component.setdefault("properties", [])
        if any(p["name"].startswith(PREFIX) for p in properties):
            raise ValueError("Source already contains reserved synchronization properties")
        status = next((p["value"] for p in properties if p["name"] == "bsp:license-status"), None)
        if status == "unresolved" and "licenses" in component:
            properties.append({
                "name": PREFIX + "unresolved-cyclonedx-license-candidate",
                "value": json.dumps(component.pop("licenses"), ensure_ascii=False, separators=(",", ":")),
            })
        elif element.get("licenseDeclared", "NOASSERTION") != "NOASSERTION":
            licenses = component.get("licenses", [])
            if len(licenses) != 1:
                raise ValueError(f"Unexpected license declaration: {component['name']}")
            entry = licenses[0]
            declaration = entry if "expression" in entry else entry.get("license", {})
            identifier = declaration.get("expression") or declaration.get("id")
            if identifier != element["licenseDeclared"] or declaration.get("acknowledgement") not in (None, "declared"):
                raise ValueError(f"Conflicting license declaration: {component['name']}")
            declaration["acknowledgement"] = "declared"
            if element["licenseConcluded"] != "NOASSERTION":
                if element["licenseConcluded"] != identifier:
                    raise ValueError(f"Unsupported license conclusion: {component['name']}")
                if "license" in entry:
                    licenses.append({"license": {"id": identifier, "acknowledgement": "concluded"}})
                else:
                    # CycloneDX allows only one expression in a license choice.
                    declaration["acknowledgement"] = "concluded"
        if component.get("name") == spdx.DFU_CAT_PATH:
            if status != "unresolved" or element["licenseConcluded"] != spdx.NUVPOS_LICENSE_REF:
                raise ValueError("Unexpected DFU CAT source status or conclusion")
            for prop in properties:
                if prop["name"] in ("bsp:license-status", "bsp:license-name"):
                    prop["name"] = PREFIX + "signed-source-" + prop["name"][4:]
            properties.extend([
                {"name": "bsp:license-status", "value": "concluded-from-same-hash-nuc126-spdx"},
                {"name": "bsp:license-name", "value": "Nuvoton Software License Agreement"},
            ])
            component["licenses"] = [{"license": {
                "name": "Nuvoton Software License Agreement", "acknowledgement": "concluded",
            }}]
        if component.get("name") == spdx.DFU_INF_PATH:
            info = next(x for x in document["hasExtractedLicensingInfos"]
                        if x["licenseId"] == spdx.DFU_INF_LICENSE_REF)
            evidence = component.setdefault("evidence", {})
            if "licenses" in evidence:
                raise ValueError("Unexpected existing DFU INF license evidence")
            evidence["licenses"] = [{"license": {
                "name": info["name"],
                "text": {"contentType": "text/plain", "content": info["extractedText"]},
            }}]
        if component.get("name") in spdx.FMC_IAP_PATHS:
            evidence = component.setdefault("evidence", {})
            if "licenses" in evidence:
                raise ValueError("Unexpected existing FMC IAP license evidence")
            evidence["licenses"] = [{"license": {"id": "Apache-2.0"}}]
        fields = {
            "id": element["SPDXID"],
            "license-concluded": element["licenseConcluded"],
        }
        if "downloadLocation" in element:
            fields["download-location"] = element["downloadLocation"]
        if element["copyrightText"] != "NOASSERTION":
            if "copyright" in component and component["copyright"] != element["copyrightText"]:
                raise ValueError(f"Conflicting copyright: {component['name']}")
            component["copyright"] = element["copyrightText"]
            fields["copyright-text"] = element["copyrightText"]
        if "licenseDeclared" in element:
            fields["license-declared"] = element["licenseDeclared"]
        if "licenseInfoInFiles" in element:
            fields["license-info-in-files"] = json.dumps(element["licenseInfoInFiles"], separators=(",", ":"))
        if "licenseComments" in element:
            fields["license-comments"] = element["licenseComments"]
            label = ("License review: " if element["licenseConcluded"] != "NOASSERTION"
                     else "License review (not a license conclusion): ")
            component["description"] = (
                component.get("description", "") + "\n" + label + element["licenseComments"]
            ).lstrip("\n")
        properties.extend({"name": PREFIX + name, "value": value} for name, value in fields.items())
    if static_links:
        evidence = spdx.runtime_evidence()
        properties = metadata["properties"]
        properties.extend([
            {"name": PREFIX + "fmc-runtime-evidence", "value": "Document/SBOM/evidence/fmc-iap-runtime-links.json"},
            {"name": PREFIX + "fmc-runtime-evidence-sha256", "value": spdx.FMC_RUNTIME_EVIDENCE_SHA256},
        ])
        for key, runtime in evidence["runtimes"].items():
            ref = spdx.runtime_id(key)
            if ref not in runtime_ids:
                raise ValueError(f"Unlinked runtime: {ref}")
            item = elements[ref]
            candidate["components"].append({
                "type": "library",
                "bom-ref": ref,
                "name": item["name"],
                "description": item["description"] + "\nLicense review (not a license conclusion): "
                               + item["licenseComments"],
                "externalReferences": [{"type": "license", "url": url} for url in runtime["references"]],
                "properties": [
                    {"name": PREFIX + "id", "value": ref},
                    {"name": PREFIX + "license-concluded", "value": item["licenseConcluded"]},
                    {"name": PREFIX + "license-declared", "value": item["licenseDeclared"]},
                    {"name": PREFIX + "license-comments", "value": item["licenseComments"]},
                    {"name": PREFIX + "runtime-toolchain", "value": runtime["toolchain"]},
                ],
            })
        by_id = {spdx.component_id(c): c for c in components}
        dependencies = {d["ref"]: d for d in candidate["dependencies"]}
        for link in static_links:
            component = by_id[link["spdxElementId"]]
            dependency = dependencies[component["bom-ref"]]
            target = link["relatedSpdxElement"]
            if target in dependency["dependsOn"]:
                raise ValueError(f"Runtime dependency already exists: {target}")
            dependency["dependsOn"].append(target)
            component["properties"].append({
                "name": PREFIX + "static-link",
                "value": json.dumps({"target": target, "comment": link["comment"]},
                                    ensure_ascii=False, separators=(",", ":")),
            })
        candidate["dependencies"].extend({"ref": ref, "dependsOn": []} for ref in sorted(runtime_ids))
    return candidate


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="Check existing review candidates")
    args = parser.parse_args()
    if not args.check:
        for _, name in PAIRS:
            if (ROOT / name).exists():
                raise FileExistsError(f"Refusing to overwrite {name}")
    else:
        manifest = json.loads((ROOT / "M031BSP_SBOM_Manifest.json").read_text(encoding="utf-8-sig"))
        entries = {item["fileName"]: item for item in manifest["cycloneDxReviewCandidates"]["artifacts"]}
        if set(entries) != {name for _, name in PAIRS}:
            raise ValueError("Manifest candidate list does not match expected outputs")
    timestamp = datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    for (source_name, spdx_name), name in PAIRS:
        path = ROOT / name
        if args.check:
            previous = json.loads(path.read_text(encoding="utf-8"))
            timestamp = previous["metadata"]["timestamp"]
        result = build(source_name, (ROOT / source_name).read_bytes(),
                       spdx_name, (ROOT / spdx_name).read_bytes(), timestamp)
        if args.check:
            if result != previous:
                raise ValueError(f"Review candidate is out of sync: {name}")
            entry = entries[name]
            expected = {
                "sha256": spdx.digest(path.read_bytes()),
                "sourceCycloneDX": source_name,
                "sourceSha256": spdx.digest((ROOT / source_name).read_bytes()),
                "sourceSpdx": spdx_name,
                "sourceSpdxSha256": spdx.digest((ROOT / spdx_name).read_bytes()),
            }
            if any(entry.get(key) != value for key, value in expected.items()):
                raise ValueError(f"Manifest candidate references are out of sync: {name}")
            print(f"{name}: consistent")
        else:
            path.write_text(json.dumps(result, indent=2, ensure_ascii=False) + "\n", encoding="utf-8", newline="\n")
            print(f"{name}: created")


if __name__ == "__main__":
    main()
