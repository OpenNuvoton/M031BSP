#!/usr/bin/env python3
"""Build aligned, internal-test SBOM candidates for a fixed BSP input snapshot."""

import argparse
import copy
import datetime
import hashlib
import json
import re
import subprocess
import uuid
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
INPUT_COMMIT = "be9f9d339547866b3958f680a7b61a76cce7657f"
INPUT_VERSION = "V3.07.000-100-gbe9f9d33"
HISTORICAL_VERSION = "V3.07.000-71-g4dc3d5af"
INF_PATH = "SampleCode/ISP/ISP_DFU/WindowsDriver/Nu_DFU.inf"
INF_LICENSE = "LicenseRef-libusbK-GNU-LGPL-version-unspecified"
INF_NOTICE = "; Copyright (c) 2011-2012 libusbK (GNU LGPL)"
INF_CONCLUSION = "LGPL-2.1-or-later"
M2354_COMMIT = "6fa7006571493f6ed58cf8048e055902cdbdac57"
M2354_SBOM_SHA256 = "ae60e71747082a8f352f5da4531bb2b898f8904005e06efd4211489fd2f64609"
M2354_INF_BLOB_SHA256 = "00d4a0a5cbaa3237052b50c5feeb398506b83f72d6ad53d6adf8420544dcfc96"
M2354_EVIDENCE_ID = (
    "windowsdriver-nu-dfu-inf.md-deae0defba8d8bf6fc3323953dca65edf951b79e17b2564a640be8b4fea91754"
)
PACKAGE_CHECKSUM_EVIDENCE = "Document/SBOM/evidence/package-artifact-checksums.json"
PACKAGE_CHECKSUM_EVIDENCE_SCHEMA = "m031-package-artifact-checksums-v1"
SCOPES = ("Library", "SampleCode", "ThirdParty", "Tool")
DIRECTORIES = {
    "M031 Device": "Library/Device",
    "M031 StdDriver": "Library/StdDriver",
    "CMSIS": "Library/CMSIS",
    "M031 SampleCode": "SampleCode",
    "FreeRTOS": "ThirdParty/FreeRTOS",
}


def digest(data):
    return hashlib.sha256(data).hexdigest()


def canonical(document):
    return (json.dumps(document, ensure_ascii=False, indent=2) + "\n").encode("utf-8")


def check_input_snapshot():
    command = ["git", "-C", str(ROOT)]
    subprocess.run(command + ["cat-file", "-e", INPUT_COMMIT + "^{commit}"], check=True)
    subprocess.run(command + ["diff", "--quiet", INPUT_COMMIT, "--", *SCOPES], check=True)
    untracked = subprocess.check_output(
        command + ["ls-files", "--others", "--exclude-standard", "-z", "--", *SCOPES]
    )
    if untracked:
        raise ValueError("Untracked files exist in the BSP input scope")


def directory_hash(relative_path):
    root = ROOT / relative_path
    files = sorted((p for p in root.rglob("*") if p.is_file()),
                   key=lambda p: p.relative_to(ROOT).as_posix())
    if not files:
        raise ValueError(f"Empty source directory: {relative_path}")
    expected = set(subprocess.check_output([
        "git", "-C", str(ROOT), "ls-tree", "-r", "--name-only", "-z",
        INPUT_COMMIT, "--", relative_path
    ]).decode("utf-8").split("\0")) - {""}
    actual = {p.relative_to(ROOT).as_posix() for p in files}
    if expected != actual:
        raise ValueError(f"Directory does not match tracked snapshot: {relative_path}")
    h = hashlib.sha256()
    for path in files:
        h.update(path.relative_to(ROOT).as_posix().encode("utf-8"))
        h.update(b"\0")
        h.update(path.read_bytes())
        h.update(b"\0")
    return h.hexdigest(), len(files)


def properties(component):
    result = {}
    for prop in component.get("properties", []):
        name = prop["name"]
        if name == "bsp:path" and name in result:
            raise ValueError(f"Duplicate property {name}")
        result[name] = prop.get("value")
    return result


def replace_property(component, name, value):
    items = component.setdefault("properties", [])
    matches = [p for p in items if p["name"] == name]
    if len(matches) > 1:
        raise ValueError(f"Duplicate property: {name}")
    if matches:
        matches[0]["value"] = value
    else:
        items.append({"name": name, "value": value})


def update_version(item):
    for field in ("version", "versionInfo"):
        if item.get(field) == HISTORICAL_VERSION:
            item[field] = INPUT_VERSION
    if "purl" in item:
        item["purl"] = item["purl"].replace("@" + HISTORICAL_VERSION, "@" + INPUT_VERSION)
    for ref in item.get("externalRefs", []):
        value = ref.get("referenceLocator", "")
        if ref.get("referenceType") == "purl":
            ref["referenceLocator"] = value.replace("@" + HISTORICAL_VERSION, "@" + INPUT_VERSION)
    if "downloadLocation" in item:
        item["downloadLocation"] = re.sub(
            r"(git\+https://github\.com/OpenNuvoton/M031BSP\.git@)[0-9a-f]{40}(?=#|$)",
            lambda match: match.group(1) + INPUT_COMMIT, item["downloadLocation"]
        )


def organization_creators(cdx):
    metadata = cdx.get("metadata", {})
    supplier_name = (metadata.get("supplier") or {}).get("name")
    if not supplier_name:
        return []
    return [
        "Organization: " + author["name"]
        for author in metadata.get("authors", [])
        if author.get("name") == supplier_name
    ]


def load_package_checksum_evidence():
    evidence_path = ROOT / PACKAGE_CHECKSUM_EVIDENCE
    evidence = json.loads(evidence_path.read_bytes())
    if evidence.get("schema") != PACKAGE_CHECKSUM_EVIDENCE_SCHEMA:
        raise ValueError("Unexpected package artifact checksum evidence schema")
    seen = set()
    for artifact in evidence.get("artifacts", []):
        key = (artifact.get("packageName"), artifact.get("version"))
        if (not all(key) or key in seen
                or artifact.get("checksumAlgorithm") != "SHA256"
                or not re.fullmatch(r"[0-9a-f]{64}", artifact.get("checksumValue", ""))
                or not artifact.get("downloadLocation", "").startswith("https://")):
            raise ValueError("Invalid or duplicate package artifact checksum evidence")
        seen.add(key)
    return evidence


def apply_package_checksum_evidence(document):
    evidence = load_package_checksum_evidence()
    for artifact in evidence["artifacts"]:
        matches = [package for package in document.get("packages", [])
                   if package.get("name") == artifact["packageName"]]
        if not matches:
            continue
        if len(matches) != 1 or matches[0].get("versionInfo") != artifact["version"]:
            raise ValueError(f"Package identity mismatch: {artifact['packageName']}")
        package = matches[0]
        checksums = package.setdefault("checksums", [])
        existing = [item.get("checksumValue", "").lower() for item in checksums
                    if item.get("algorithm") == "SHA256"]
        expected = artifact["checksumValue"]
        if any(value != expected for value in existing):
            raise ValueError(f"Conflicting package checksum: {artifact['packageName']}")
        if expected not in existing:
            checksums.append({
                "algorithm": "SHA256",
                "checksumValue": expected,
            })
        package["downloadLocation"] = artifact["downloadLocation"]


def align_spdx(document, timestamp, creator_organizations=()):
    result = copy.deepcopy(document)
    result["creationInfo"]["created"] = timestamp
    creators = result["creationInfo"].setdefault("creators", [])
    for creator in creator_organizations:
        if creator not in creators:
            creators.append(creator)
    result["creationInfo"]["comment"] = result["creationInfo"]["comment"].replace(
        "The source document was unsigned and release-blocked.",
        "The historical source document is signed for internal testing and release-blocked.",
    )
    for package in result["packages"]:
        update_version(package)
    apply_package_checksum_evidence(result)
    inf_files = [
        item for item in result.get("files", [])
        if item.get("fileName", "").removeprefix("./") == INF_PATH
    ]
    if len(inf_files) > 1:
        raise ValueError("Multiple SPDX file entries for Nu_DFU.inf")
    if inf_files:
        inf = inf_files[0]
        if INF_LICENSE not in inf.get("licenseInfoInFiles", []):
            raise ValueError("Nu_DFU.inf observed-license notice is missing")
        if inf.get("copyrightText") != INF_NOTICE:
            raise ValueError("Nu_DFU.inf original notice is missing")
        inf["licenseConcluded"] = INF_CONCLUSION
        inf["licenseComments"] = inf["licenseComments"].rstrip() + " " + (
            f"{INF_NOTICE} The header itself does not specify a GNU LGPL version. "
            f"At the user's direction, this conclusion adopts the M2354BSP "
            f"TestSample CycloneDX record (SHA-256 {M2354_SBOM_SHA256}) at "
            f"commit {M2354_COMMIT}, which assigns "
            f"{INF_CONCLUSION} to an artifact record with the same SHA-256 "
            f"{digest((ROOT / INF_PATH).read_bytes())}. The M2354 INF Git blob has "
            f"a different UTF-8 encoding and SHA-256 {M2354_INF_BLOB_SHA256}; "
            "its decoded text matches the M031 INF. The M2354 SBOM references "
            f"evidence ID {M2354_EVIDENCE_ID}, but that evidence file was not "
            "found in the commit tree, so the version basis and applicable terms "
            "were not independently verified. This is an adopted SBOM conclusion, "
            "not a version stated by the INF header."
        )
    result["creationInfo"]["comment"] += (
        f" Aligned internal-test candidate: BSP input snapshot {INPUT_COMMIT}, "
        f"version {INPUT_VERSION}; earlier source references are historical. "
        "This input commit is not the future commit containing this SBOM, "
        "and neither release nor distribution approval is asserted."
    )
    result["documentNamespace"] = "https://spdx.org/spdxdocs/m031bsp-aligned-" + str(
        uuid.uuid5(uuid.NAMESPACE_URL, json.dumps(
            result, sort_keys=True, ensure_ascii=False, separators=(",", ":")
        ))
    )
    return result


def component_spdx(component, document):
    path = properties(component).get("bsp:path")
    if path and component.get("name") not in DIRECTORIES:
        files = [f for f in document.get("files", [])
                 if f.get("fileName", "").removeprefix("./") == path]
        packages = [p for p in document["packages"]
                    if p.get("packageFileName", "").removeprefix("./") == path]
        if len(files) > 1 or len(packages) > 1:
            raise ValueError(f"Ambiguous SPDX counterpart: {path}")
        if files and packages and files[0].get("licenseConcluded") != packages[0].get("licenseConcluded"):
            raise ValueError(f"File and package conclusions disagree: {path}")
        matches = packages or files
        file_item = files[0] if files else None
    else:
        matches = [p for p in document["packages"] if p.get("name") == component.get("name")]
        file_item = None
    if len(matches) != 1:
        raise ValueError(f"Missing or ambiguous SPDX counterpart: {component.get('name')}")
    return matches[0], file_item, path


def verify_file_identity(component, item, path):
    source = ROOT / path
    if not source.is_file():
        raise ValueError(f"Missing source file: {path}")
    value = digest(source.read_bytes())
    cdx_hashes = [x["content"].lower() for x in component.get("hashes", [])
                  if x.get("alg") == "SHA-256"]
    spdx_hashes = [x["checksumValue"].lower() for x in item.get("checksums", [])
                   if x.get("algorithm") == "SHA256"]
    if cdx_hashes != [value] or spdx_hashes != [value]:
        raise ValueError(f"File checksum mismatch: {path}")


def verify_spdx_files(document):
    seen = set()
    for item in document.get("files", []):
        path = item["fileName"].removeprefix("./")
        source = (ROOT / path).resolve()
        if not source.is_relative_to(ROOT.resolve()) or path in seen:
            raise ValueError(f"Invalid or duplicate SPDX file: {path}")
        seen.add(path)
        if not source.is_file():
            raise ValueError(f"Missing SPDX file: {path}")
        hashes = [x["checksumValue"].lower() for x in item.get("checksums", [])
                  if x.get("algorithm") == "SHA256"]
        if hashes != [digest(source.read_bytes())]:
            raise ValueError(f"SPDX file checksum mismatch: {path}")


def align_licenses(component, item, file_item, path):
    old = component.pop("licenses", None)
    if old:
        replace_property(component, "bsp:historical-license-choice",
                         json.dumps(old, ensure_ascii=False, separators=(",", ":")))
    props = component.setdefault("properties", [])
    for prop in props:
        if prop["name"] in ("bsp:license-status", "bsp:license-source",
                            "bsp:license-match-method", "bsp:license-evidence",
                            "bsp:license-evidence-record", "bsp:license-evidence-sha256"):
            prop["name"] = prop["name"].replace("bsp:license-", "bsp:historical-license-", 1)
    concluded = item.get("licenseConcluded", "NOASSERTION")
    declared = item.get("licenseDeclared", "NOASSERTION")
    if concluded not in ("NOASSERTION", "NONE"):
        component["licenses"] = [{"expression": concluded, "acknowledgement": "concluded"}]
        replace_property(component, "bsp:license-status", "concluded-in-aligned-spdx")
    elif declared not in ("NOASSERTION", "NONE"):
        component["licenses"] = [{"expression": declared, "acknowledgement": "declared"}]
        replace_property(component, "bsp:license-status", "declared-not-concluded")
    else:
        replace_property(component, "bsp:license-status", "no-concluded-license")
    if path == INF_PATH:
        if (not file_item or file_item.get("licenseInfoInFiles") != [INF_LICENSE]
                or concluded != INF_CONCLUSION):
            raise ValueError("Unexpected INF license observation or conclusion")
        if INF_NOTICE not in (ROOT / INF_PATH).read_text(encoding="utf-16"):
            raise ValueError("INF license notice does not match")
        component.setdefault("evidence", {})["licenses"] = [{"expression": INF_LICENSE}]
        replace_property(component, "bsp:observed-license-notice", INF_NOTICE)
        replace_property(component, "bsp:license-conclusion-basis", "M2354BSP same-hash SBOM record")
        replace_property(component, "bsp:license-conclusion-reference",
                         f"M2354BSP TestSample CycloneDX at {M2354_COMMIT}")
        replace_property(component, "bsp:license-conclusion-reference-sha256", M2354_SBOM_SHA256)
        replace_property(component, "bsp:license-conclusion-expression", INF_CONCLUSION)
        replace_property(component, "bsp:license-conclusion-m2354-inf-git-blob-sha256",
                         M2354_INF_BLOB_SHA256)
        replace_property(component, "bsp:license-conclusion-m2354-inf-encoding",
                         "UTF-8; decoded 153 lines match M031 UTF-16 INF")
        replace_property(component, "bsp:license-conclusion-evidence-status",
                         f"Referenced evidence {M2354_EVIDENCE_ID} not found in that commit tree")
        replace_property(component, "bsp:license-conclusion-qualification",
                         "Adopted at user direction; applicable terms not independently verified")
    replace_property(component, "bsp:spdx-license-concluded", concluded)
    if "licenseComments" in item:
        replace_property(component, "bsp:spdx-license-comments", item["licenseComments"])


def align_cyclonedx(source, spdx, timestamp):
    if "signature" not in source:
        raise ValueError("Expected historical signed CycloneDX")
    result = copy.deepcopy(source)
    del result["signature"]
    result["serialNumber"] = "urn:uuid:" + str(uuid.uuid5(
        uuid.NAMESPACE_URL, INPUT_COMMIT + ":" + digest(canonical(spdx))))
    result["version"] = 1
    result["metadata"]["timestamp"] = timestamp
    root = result["metadata"]["component"]
    update_version(root)
    for prop in root.get("properties", []):
        if prop["name"] == "bsp:formal-source-commit":
            prop["name"] = "bsp:historical-formal-source-commit"
    replace_property(root, "bsp:input-source-commit", INPUT_COMMIT)
    replace_property(root, "bsp:input-source-version", INPUT_VERSION)
    replace_property(root, "bsp:input-source-status",
                     "SBOM input snapshot, not release or distribution approval")
    for component in result["components"]:
        item, file_item, path = component_spdx(component, spdx)
        update_version(component)
        if component.get("name") in DIRECTORIES:
            directory = DIRECTORIES[component["name"]]
            value, count = directory_hash(directory)
            component["hashes"] = [{"alg": "SHA-256", "content": value}]
            replace_property(component, "bsp:component-hash-algorithm",
                             "sha256-repo-relative-path-nul-content-nul-v1")
            replace_property(component, "bsp:component-hash-file-count", str(count))
        elif path:
            verify_file_identity(component, item, path)
            if file_item and item is not file_item:
                verify_file_identity(component, file_item, path)
        align_licenses(component, item, file_item, path)
    return result


def build(kind, timestamp):
    cdx_name = f"M031BSP_{kind}_SBOM_cdx.json"
    spdx_name = f"M031BSP_{kind}_SBOM_spdx_directory_candidate.json"
    cdx = json.loads((ROOT / cdx_name).read_bytes())
    spdx = align_spdx(
        json.loads((ROOT / spdx_name).read_bytes()),
        timestamp,
        creator_organizations=organization_creators(cdx),
    )
    verify_spdx_files(spdx)
    return align_cyclonedx(cdx, spdx, timestamp), spdx


def check_manifest(root):
    manifest = json.loads((root / "M031BSP_SBOM_Manifest.json").read_bytes())
    section = manifest["alignedInternalTestCandidates"]
    if (section["inputCommit"] != INPUT_COMMIT or section["inputVersion"] != INPUT_VERSION
            or section["status"] != "internal-test-only-not-release-approved"
            or section["manifestSignatureStatus"] != "unsigned"):
        raise ValueError("Unexpected aligned candidate identity or status")
    public_key = root / section["publicKey"]
    if digest(public_key.read_bytes()) != section["publicKeySha256"]:
        raise ValueError("Aligned candidate public key hash mismatch")
    entries = section["artifacts"]
    if len(entries) != 2 or {entry["scope"] for entry in entries} != {"Product", "TestSample"}:
        raise ValueError("Expected Product and TestSample manifest entries")
    for entry in entries:
        kind = entry["scope"]
        expected = {
            "cycloneDxSigned": f"M031BSP_{kind}_SBOM_cdx_aligned_internal_test_signed.json",
            "cycloneDxUnsignedInput": f"M031BSP_{kind}_SBOM_cdx_aligned_candidate.json",
            "spdx": f"M031BSP_{kind}_SBOM_spdx_aligned_candidate.json",
            "spdxSignature": f"M031BSP_{kind}_SBOM_spdx_aligned_candidate.json.sig",
            "sourceCycloneDx": f"M031BSP_{kind}_SBOM_cdx.json",
            "sourceSpdx": f"M031BSP_{kind}_SBOM_spdx_directory_candidate.json",
        }
        for field, name in expected.items():
            if entry[field] != name or digest((root / name).read_bytes()) != entry[field + "Sha256"]:
                raise ValueError(f"Manifest artifact mismatch: {field} ({kind})")
        signed = json.loads((root / entry["cycloneDxSigned"]).read_bytes())
        signature = signed.pop("signature")
        if (signature.get("algorithm") != section["signatureAlgorithm"]
                or signature.get("keyId") != section["keyId"]
                or signed != json.loads((root / entry["cycloneDxUnsignedInput"]).read_bytes())):
            raise ValueError(f"Signed CycloneDX content mismatch: {kind}")
    decision = section.get("licenseDecision", {})
    if (decision.get("path") != INF_PATH or decision.get("sha256") != digest(
            (root / INF_PATH).read_bytes())
            or decision.get("concluded") != INF_CONCLUSION
            or decision.get("licenseInfoInFiles") != INF_LICENSE
            or decision.get("m2354Commit") != M2354_COMMIT
            or decision.get("m2354SbomSha256") != M2354_SBOM_SHA256
            or decision.get("m2354InfGitBlobSha256") != M2354_INF_BLOB_SHA256
            or decision.get("m2354ReferencedEvidenceId") != M2354_EVIDENCE_ID
            or decision.get("m2354ReferencedEvidenceFound") is not False):
        raise ValueError("Nu_DFU.inf license-decision manifest is inconsistent")
    sample_spdx = json.loads((root / "M031BSP_TestSample_SBOM_spdx_aligned_candidate.json").read_bytes())
    inf_files = [item for item in sample_spdx["files"]
                 if item.get("fileName", "").removeprefix("./") == INF_PATH]
    if (len(inf_files) != 1 or inf_files[0].get("licenseConcluded") != INF_CONCLUSION
            or inf_files[0].get("licenseInfoInFiles") != [INF_LICENSE]
            or M2354_EVIDENCE_ID not in inf_files[0].get("licenseComments", "")):
        raise ValueError("Aligned SPDX Nu_DFU.inf conclusion or evidence is inconsistent")
    sample_cdx = json.loads((root / "M031BSP_TestSample_SBOM_cdx_aligned_candidate.json").read_bytes())
    inf_components = [
        item for item in sample_cdx["components"]
        if properties(item).get("bsp:path") == INF_PATH
    ]
    if (len(inf_components) != 1
            or inf_components[0].get("licenses") != [
                {"expression": INF_CONCLUSION, "acknowledgement": "concluded"}]
            or inf_components[0].get("evidence", {}).get("licenses") != [
                {"expression": INF_LICENSE}]
            or properties(inf_components[0]).get("bsp:license-conclusion-reference-sha256")
            != M2354_SBOM_SHA256):
        raise ValueError("Aligned CycloneDX Nu_DFU.inf conclusion or evidence is inconsistent")
    validation = section.get("validation", {})
    checksum_evidence = section.get("packageChecksumEvidence", {})
    evidence_path = root / PACKAGE_CHECKSUM_EVIDENCE
    if (checksum_evidence.get("fileName") != PACKAGE_CHECKSUM_EVIDENCE
            or digest(evidence_path.read_bytes()) != checksum_evidence.get("sha256")):
        raise ValueError("Package checksum evidence manifest mismatch")
    reports = validation.get("ms00Strict", [])
    if len(reports) != 2 or {report.get("scope") for report in reports} != {"Product", "TestSample"}:
        raise ValueError("Expected strict validation reports for both SBOM scopes")
    for report in reports:
        path = root / report["fileName"]
        details = json.loads(path.read_bytes())
        summary = details.get("summary", {})
        if (digest(path.read_bytes()) != report.get("sha256")
                or summary.get("total_errors") != report.get("errors")
                or summary.get("total_warnings") != report.get("warnings")
                or Path(details.get("target_file", "")).name
                != f"M031BSP_{report['scope']}_SBOM_cdx_aligned_internal_test_signed.json"
                or details.get("signature", {}).get("verified") is not True):
            raise ValueError(f"MS00 strict report mismatch: {report['scope']}")
    expected_failures = {
        "Product": {"MCU Driver", "M031 Device", "M031 StdDriver"},
        "TestSample": {"MCU Test Sample", "M031 SampleCode", "FreeRTOS"},
    }
    giga_reports = validation.get("gigaSpdxStrict", [])
    if (len(giga_reports) != 2
            or {report.get("scope") for report in giga_reports} != {"Product", "TestSample"}):
        raise ValueError("Expected Giga strict SPDX reports for both SBOM scopes")
    for report in giga_reports:
        path = root / report["fileName"]
        details = json.loads(path.read_bytes())
        summary = details.get("summary", {})
        failures = details.get("failures", [])
        components = {item.get("component") for item in failures}
        if (digest(path.read_bytes()) != report.get("sha256")
                or summary.get("total_errors") != report.get("errors")
                or summary.get("total_warnings") != report.get("warnings")
                or report.get("errors") != len(expected_failures[report["scope"]])
                or report.get("warnings") != 0
                or details.get("compliance_status") != "FAILED"
                or Path(details.get("target_file", "")).name
                != f"M031BSP_{report['scope']}_SBOM_spdx_aligned_candidate.json"
                or components != expected_failures[report["scope"]]):
            raise ValueError(f"Giga strict SPDX report mismatch: {report['scope']}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true")
    parser.add_argument("--update", action="store_true")
    parser.add_argument("--timestamp")
    parser.add_argument("--output-dir", required=True, type=Path)
    args = parser.parse_args()
    if args.check and args.update:
        parser.error("--check and --update are mutually exclusive")
    if args.check and args.timestamp:
        parser.error("--timestamp cannot be used with --check")
    check_input_snapshot()
    output = args.output_dir.resolve()
    if args.check:
        first = output / "M031BSP_Product_SBOM_spdx_aligned_candidate.json"
        timestamp = json.loads(first.read_bytes())["creationInfo"]["created"]
    elif args.timestamp:
        try:
            parsed = datetime.datetime.fromisoformat(args.timestamp.replace("Z", "+00:00"))
        except ValueError as exc:
            parser.error(f"invalid --timestamp: {exc}")
        if parsed.tzinfo is None:
            parser.error("--timestamp must include a timezone")
        timestamp = args.timestamp
    else:
        if args.update and output.is_dir():
            first = output / "M031BSP_Product_SBOM_spdx_aligned_candidate.json"
            timestamp = json.loads(first.read_bytes())["creationInfo"]["created"]
        else:
            timestamp = datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    if not args.check:
        if output.exists() and not args.update:
            raise FileExistsError(f"Refusing to overwrite: {output}")
        if args.update and not output.is_dir():
            raise FileNotFoundError(f"Cannot update missing output directory: {output}")
    candidates = {kind: build(kind, timestamp) for kind in ("Product", "TestSample")}
    if not args.check and not args.update:
        output.mkdir()
    for kind, (cdx, spdx) in candidates.items():
        for fmt, document in (("cdx", cdx), ("spdx", spdx)):
            path = output / f"M031BSP_{kind}_SBOM_{fmt}_aligned_candidate.json"
            if args.check:
                existing = json.loads(path.read_bytes())
                if fmt == "cdx":
                    existing.pop("signature", None)
                if existing != document:
                    raise ValueError(f"Out-of-sync aligned candidate: {path.name}")
                print(f"{path.name}: consistent")
            else:
                data = canonical(document)
                if path.exists() and path.read_bytes() == data:
                    print(f"{path.name}: unchanged")
                    continue
                if path.exists() and not args.update:
                    raise FileExistsError(f"Refusing to overwrite: {path}")
                temporary = path.with_suffix(path.suffix + ".tmp")
                if temporary.exists():
                    raise FileExistsError(f"Refusing to overwrite: {temporary}")
                temporary.write_bytes(data)
                temporary.replace(path)
                print(f"{path.name}: {'updated' if args.update else 'created'} (unsigned)")
    if args.check and output == ROOT.resolve():
        check_manifest(ROOT)
        print("Aligned manifest: consistent")


if __name__ == "__main__":
    main()
