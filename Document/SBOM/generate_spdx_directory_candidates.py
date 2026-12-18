#!/usr/bin/env python3
"""Generate separate SPDX directory-package candidates without changing signed sources."""

import argparse
import hashlib
import json
import re
import sys
import uuid
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
PAIRS = (
    ("M031BSP_Product_SBOM_spdx.json",
     "M031BSP_Product_SBOM_spdx_directory_candidate.json",
     (
         ("M031 Device", "Library/Device"),
         ("M031 StdDriver", "Library/StdDriver"),
         ("CMSIS", "Library/CMSIS"),
     )),
    ("M031BSP_TestSample_SBOM_spdx.json",
     "M031BSP_TestSample_SBOM_spdx_directory_candidate.json",
     (
         ("M031 SampleCode", "SampleCode"),
         ("FreeRTOS", "ThirdParty/FreeRTOS"),
     )),
)


def sha1(data):
    return hashlib.sha1(data).hexdigest()


def sha256(data):
    return hashlib.sha256(data).hexdigest()


def file_spdx_id(package_spdx_id, relative_name):
    seed = f"{package_spdx_id}:{relative_name}"
    return "SPDXRef-" + uuid.uuid5(uuid.NAMESPACE_URL, seed).hex


def file_package_licenses(document, cyclone_bytes, evidence_bytes, directories):
    if cyclone_bytes is None or evidence_bytes is None:
        return {}
    cyclone = json.loads(cyclone_bytes)
    evidence = json.loads(evidence_bytes)
    if sha256(cyclone_bytes) not in document["creationInfo"]["comment"]:
        raise ValueError("Source SPDX does not identify this CycloneDX SHA-256")
    components = {}
    for component in cyclone["components"]:
        properties = {p["name"]: p["value"] for p in component.get("properties", [])}
        path = properties.get("bsp:path")
        if path and properties.get("bsp:component-granularity") == "file":
            components.setdefault(path, []).append(component)
    records = {}
    for record in evidence["records"]:
        records.setdefault(record["path"], []).append(record)
    result = {}
    for package in document["packages"]:
        name = package.get("packageFileName", "").removeprefix("./")
        if not any(name.startswith(path + "/") for _, path in directories):
            continue
        checksums = [c["checksumValue"].lower() for c in package.get("checksums", [])
                     if c["algorithm"] == "SHA256"]
        if not checksums:
            continue
        if len(checksums) != 1 or not (ROOT / name).is_file():
            raise ValueError(f"Invalid file package SHA-256: {name}")
        digest = sha256((ROOT / name).read_bytes())
        license_value = package.get("licenseConcluded", "NOASSERTION")
        if digest != checksums[0]:
            raise ValueError(f"Unverified file package: {name}")
        if license_value in ("NOASSERTION", "NONE"):
            result[name] = license_value
            continue
        matches = records.get(name, [])
        if len(matches) != 1 or matches[0]["sha256"].lower() != digest:
            raise ValueError(f"Missing or mismatched binary evidence: {name}")
        evidence_license = {
            "Microsoft Software License Terms": "LicenseRef-Microsoft-Software-License-Terms",
            "Nuvoton Software License Agreement": "LicenseRef-Nuvoton-Software-License-Agreement",
        }.get(matches[0]["license"], matches[0]["license"])
        matching = components.get(name, [])
        if len(matching) != 1:
            raise ValueError(f"Missing or ambiguous CycloneDX file component: {name}")
        component = matching[0]
        hashes = [h["content"].lower() for h in component.get("hashes", [])
                  if h["alg"] == "SHA-256"]
        licenses = [item.get("expression") or item.get("license", {}).get("id")
                    for item in component.get("licenses", [])]
        if hashes != [digest] or licenses != [license_value]:
            raise ValueError(f"CycloneDX file hash or license mismatch: {name}")
        if evidence_license != license_value:
            raise ValueError(f"Binary evidence license mismatch: {name}")
        if name in result and result[name] != license_value:
            raise ValueError(f"Conflicting file package licenses: {name}")
        result[name] = license_value
    return result


def cmsis_documentation_licenses(evidence_bytes):
    if evidence_bytes is None:
        return {}
    evidence = json.loads(evidence_bytes)
    licenses = {}
    for record in evidence["records"]:
        if record["license"] not in ("Apache-2.0", "MIT"):
            raise ValueError("Unexpected CMSIS documentation license")
        for path in record["paths"]:
            if not path.startswith("Library/CMSIS/Documentation/") or path in licenses:
                raise ValueError(f"Invalid or duplicate CMSIS evidence path: {path}")
            licenses[path] = record
    return licenses


def directory_file_license(name, content, package, file_licenses, cmsis_licenses=None):
    if name in file_licenses:
        if file_licenses[name] in ("NOASSERTION", "NONE"):
            return file_licenses[name], "Source single-file package has no license conclusion."
        return file_licenses[name], (
            "Single-file package and CycloneDX component verified by path and SHA-256 "
            "against Document/SBOM/evidence/binary-license-database.json."
        )
    if name.startswith("SampleCode/FreeRTOS/") and name.rsplit("/", 1)[-1] in (
            "FreeRTOSConfig.h", "ParTest.c", "main.c"):
        return "NOASSERTION", "File contains a different FreeRTOS license notice; review separately."
    if Path(name).suffix.lower() == ".inf" and b"Copyright 2008 Recursion Co., Ltd." in content[:4096]:
        return "NOASSERTION", "Third-party Recursion copyright notice; license requires separate review."
    if name.startswith("Library/CMSIS/Documentation/") and Path(name).suffix.lower() in (
            ".js", ".css", ".png", ".svg"):
        record = (cmsis_licenses or {}).get(name)
        if record is not None:
            if sha256(content) != record["sha256"]:
                raise ValueError(f"CMSIS documentation evidence hash mismatch: {name}")
            return record["license"], record["comment"]
        if (Path(name).suffix.lower() == ".js"
                and b"The MIT License (MIT)" in content[:4096]
                and b"Permission is hereby granted, free of charge" in content[:4096]):
            return "MIT", "MIT notice in this documentation JavaScript file."
        return "NOASSERTION", "Documentation tooling or assets may include third-party material."
    if b"\x00" in content[:4096] or Path(name).suffix.lower() == ".bin":
        return "NOASSERTION", "Binary file lacks a verified single-file license conclusion."
    default = package.get("licenseConcluded", "NOASSERTION")
    field = "licenseConcluded"
    if default in ("NOASSERTION", "NONE"):
        default = package.get("licenseDeclared", "NOASSERTION")
        field = "licenseDeclared"
    if default in ("NOASSERTION", "NONE"):
        return "NOASSERTION", "No directory package license is available."
    header = content[:8192].decode("utf-8", errors="replace")
    if Path(name).suffix.lower() in (".c", ".h", ".s", ".inc"):
        identifiers = re.findall(r"SPDX-License-Identifier:[ \t]*([^\r\n*]+)", header, re.I)
        if any(identifier.strip() != default for identifier in identifiers):
            return "NOASSERTION", "File has a different SPDX license identifier; review separately."
        if re.search(r"GNU\s+(?:LESSER\s+)?GENERAL PUBLIC LICENSE|"
                     r"Permission is hereby granted, free of charge", header, re.I):
            if default not in ("MIT",):
                return "NOASSERTION", "File has a different license notice; review separately."
    return default, f"Directory default from package {field}; not a file-content license finding."


def build(source_bytes, source_name, directories, cyclone_bytes=None, evidence_bytes=None,
          cmsis_evidence_bytes=None):
    document = json.loads(source_bytes)
    if document.get("spdxVersion") != "SPDX-2.3":
        raise ValueError("Expected SPDX 2.3")
    file_licenses = file_package_licenses(document, cyclone_bytes, evidence_bytes, directories)
    cmsis_licenses = cmsis_documentation_licenses(cmsis_evidence_bytes)
    packages = {package["name"]: package for package in document["packages"]}
    existing_ids = {package["SPDXID"] for package in document["packages"]}
    existing_ids.update(file_entry["SPDXID"] for file_entry in document.get("files", []))
    existing_files = {}
    for file_entry in document.get("files", []):
        name = file_entry["fileName"].removeprefix("./")
        if name in existing_files:
            raise ValueError(f"Duplicate source file name: {name}")
        existing_files[name] = file_entry
    relationships = document["relationships"]
    contains = {
        (relation["spdxElementId"], relation["relatedSpdxElement"])
        for relation in relationships if relation["relationshipType"] == "CONTAINS"
    }
    for package_name, relative_path in directories:
        package = packages.get(package_name)
        if package is None:
            raise ValueError(f"Package not found: {package_name}")
        directory = ROOT / relative_path
        files = sorted(
            (path for path in directory.rglob("*") if path.is_file()),
            key=lambda path: path.relative_to(directory).as_posix(),
        )
        if not files:
            raise ValueError(f"Directory package is empty: {relative_path}")

        file_entries = []
        sha1_values = []
        package_file_ids = set()
        for path in files:
            content = path.read_bytes()
            relative_name = path.relative_to(ROOT).as_posix()
            sha1_value = sha1(content)
            sha1_values.append(sha1_value)
            file_entry = existing_files.get(relative_name)
            if file_entry is not None:
                checksums = {c["algorithm"]: c["checksumValue"].lower()
                             for c in file_entry["checksums"]}
                if checksums.get("SHA1") != sha1_value or checksums.get("SHA256") != sha256(content):
                    raise ValueError(f"Source file checksums do not match worktree: {relative_name}")
                spdx_id = file_entry["SPDXID"]
            else:
                spdx_id = file_spdx_id(package["SPDXID"], relative_name)
                if spdx_id in existing_ids:
                    raise ValueError(f"Duplicate SPDX file identity: {relative_name}")
                existing_ids.add(spdx_id)
                concluded, license_comment = directory_file_license(
                    relative_name, content, package, file_licenses, cmsis_licenses)
                file_entry = {
                    "SPDXID": spdx_id,
                    "fileName": "./" + relative_name,
                    "checksums": [
                        {"algorithm": "SHA1", "checksumValue": sha1_value},
                        {"algorithm": "SHA256", "checksumValue": sha256(content)},
                    ],
                    "licenseConcluded": concluded,
                    "licenseInfoInFiles": ["NOASSERTION"],
                    "licenseComments": license_comment,
                    "copyrightText": "NOASSERTION",
                }
                file_entries.append(file_entry)
                existing_files[relative_name] = file_entry
            edge = (package["SPDXID"], spdx_id)
            package_file_ids.add(spdx_id)
            if edge not in contains:
                relationships.append({
                    "spdxElementId": edge[0],
                    "relationshipType": "CONTAINS",
                    "relatedSpdxElement": edge[1],
                })
                contains.add(edge)
        if {target for owner, target in contains if owner == package["SPDXID"]} != package_file_ids:
            raise ValueError(f"Source contains relationship outside directory: {package_name}")
        verification_code = sha1("".join(sorted(sha1_values)).encode("ascii"))
        package["packageFileName"] = "./" + relative_path
        package["filesAnalyzed"] = True
        package["packageVerificationCode"] = {
            "packageVerificationCodeValue": verification_code
        }
        source_location = package["downloadLocation"]
        package["downloadLocation"] = "NOASSERTION"
        package["comment"] = (
            (package.get("comment", "").rstrip() + "\n").strip()
            + f" Directory-package candidate for {relative_path}: "
              f"{len(files)} present worktree files; packageVerificationCode "
              f"{verification_code}. No formal delivery archive or release scope "
              f"is claimed. Historical source download location: {source_location}."
        )
        document.setdefault("files", []).extend(file_entries)

    comment = document["creationInfo"]["comment"].replace(
        "so detached-signature status is tracked separately in the SBOM manifest.",
        "and its detached-signature status is tracked separately.",
    ).replace("This document is unsigned and release is blocked.",
              "The source document was unsigned and release-blocked.")
    document["creationInfo"]["comment"] = (
        comment.rstrip()
        + " Separate directory-package candidate fields and file inventory are derived "
          f"from the present M031 worktree; source {source_name} "
          f"SHA-256 {sha256(source_bytes)} remains unchanged. "
          "Candidate detached-signature status is tracked separately; this is not release approved."
    )
    if cyclone_bytes is not None and evidence_bytes is not None:
        document["creationInfo"]["comment"] += (
            f" CycloneDX SHA-256 {sha256(cyclone_bytes)}; binary license evidence "
            f"SHA-256 {sha256(evidence_bytes)}. Directory defaults are review assumptions, "
            "not findings of license text in each file."
        )
    if cmsis_evidence_bytes is not None:
        document["creationInfo"]["comment"] += (
            f" CMSIS documentation license evidence SHA-256 {sha256(cmsis_evidence_bytes)}."
        )
    document["documentNamespace"] = "https://spdx.org/spdxdocs/m031bsp-directory-" + str(
        uuid.uuid5(uuid.NAMESPACE_URL, json.dumps(
            document, sort_keys=True, ensure_ascii=False, separators=(",", ":")
        ))
    )
    return document


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true")
    parser.add_argument("--replace-expected-sha256", nargs=2, metavar=("PRODUCT", "TEST_SAMPLE"),
                        help="Replace both candidates only if their SHA-256 values match")
    args = parser.parse_args()
    try:
        if args.check and args.replace_expected_sha256:
            parser.error("--check cannot be combined with --replace-expected-sha256")
        if args.replace_expected_sha256:
            for (_, target_name, _), expected in zip(PAIRS, args.replace_expected_sha256):
                if sha256((ROOT / target_name).read_bytes()) != expected.lower():
                    raise ValueError(f"Refusing to overwrite changed candidate: {target_name}")
        for source_name, target_name, directories in PAIRS:
            source_path = ROOT / source_name
            target_path = ROOT / target_name
            cyclone_path = ROOT / source_name.replace("_spdx.json", "_cdx.json")
            evidence_path = ROOT / "Document/SBOM/evidence/binary-license-database.json"
            cmsis_evidence = None
            if any(path == "Library/CMSIS" for _, path in directories):
                cmsis_evidence = (ROOT / "Document/SBOM/evidence/"
                                  "cmsis-documentation-license-evidence.json").read_bytes()
            result = build(source_path.read_bytes(), source_name, directories,
                           cyclone_path.read_bytes(), evidence_path.read_bytes(), cmsis_evidence)
            if args.check:
                if not target_path.exists():
                    raise ValueError(f"Missing directory candidate: {target_name}")
                existing = json.loads(target_path.read_text(encoding="utf-8"))
                if existing != result:
                    raise ValueError(f"Directory candidate is stale: {target_name}")
                print(f"{target_name}: consistent")
            else:
                if target_path.exists() and not args.replace_expected_sha256:
                    raise FileExistsError(f"Refusing to overwrite {target_name}")
                target_path.write_text(
                    json.dumps(result, indent=2, ensure_ascii=False) + "\n",
                    encoding="utf-8",
                    newline="\n",
                )
                print(f"{target_name}: created")
    except (OSError, ValueError, KeyError, TypeError) as exc:
        print(f"SPDX directory candidate failed: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
