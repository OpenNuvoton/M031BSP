import hashlib
import json
import tempfile
import unittest
from pathlib import Path

import generate_spdx_directory_candidates as generator


class SpdxDirectoryCandidateTest(unittest.TestCase):
    def test_runtime_scope_removes_only_expected_packages_and_edges(self):
        source = json.loads((generator.ROOT / "M031BSP_TestSample_SBOM_spdx.json").read_bytes())
        cyclone = (generator.ROOT / "M031BSP_TestSample_SBOM_cdx.json").read_bytes()
        original = json.loads(json.dumps(source))
        generator.remove_runtime_packages(source, cyclone)
        self.assertEqual(source["packages"], [
            p for p in original["packages"] if p["SPDXID"] not in generator.RUNTIME_IDS])
        self.assertEqual(source["relationships"], [
            r for r in original["relationships"]
            if r["relatedSpdxElement"] not in generator.RUNTIME_IDS])
        self.assertEqual(len(original["packages"]) - len(source["packages"]), 7)
        self.assertEqual(len(original["relationships"]) - len(source["relationships"]), 20)
        unexpected = json.loads(json.dumps(original))
        unexpected["relationships"].append({
            "spdxElementId": next(iter(generator.RUNTIME_IDS)),
            "relationshipType": "DEPENDS_ON", "relatedSpdxElement": "SPDXRef-DOCUMENT"})
        with self.assertRaisesRegex(ValueError, "Unexpected relationship"):
            generator.remove_runtime_packages(unexpected, cyclone)
        altered_cdx = json.loads(cyclone)
        altered_cdx["components"].append({"name": "Arm GNU libgcc.a"})
        with self.assertRaisesRegex(ValueError, "exists in source CycloneDX"):
            generator.remove_runtime_packages(
                json.loads(json.dumps(original)), json.dumps(altered_cdx).encode())
        missing = json.loads(json.dumps(original))
        missing["packages"] = [p for p in missing["packages"]
                               if p["SPDXID"] != "SPDXRef-FMC-IAP-Runtime-gnu-libgcc"]
        with self.assertRaisesRegex(ValueError, "exactly seven"):
            generator.remove_runtime_packages(missing, cyclone)

    def test_build_preserves_virtual_root_packages_and_adds_directory_files(self):
        source = {
            "spdxVersion": "SPDX-2.3",
            "documentNamespace": "https://example.com/source",
            "creationInfo": {"comment": "SBOM generation context (CycloneDX lifecycle): pre-build. "
                             "so detached-signature status is tracked separately in the SBOM manifest."},
            "packages": [
                {"name": "MCU Driver", "SPDXID": "SPDXRef-root", "downloadLocation": "NOASSERTION",
                 "filesAnalyzed": False},
                {"name": "Directory", "SPDXID": "SPDXRef-directory", "downloadLocation": "NOASSERTION",
                 "filesAnalyzed": False},
            ],
            "relationships": [
                {"spdxElementId": "SPDXRef-DOCUMENT", "relationshipType": "DESCRIBES",
                 "relatedSpdxElement": "SPDXRef-root"},
                {"spdxElementId": "SPDXRef-directory", "relationshipType": "CONTAINS",
                 "relatedSpdxElement": "SPDXRef-existing"},
            ],
            "files": [
                {"SPDXID": "SPDXRef-existing", "fileName": "directory/a.txt",
                 "checksums": [{"algorithm": "SHA1", "checksumValue": hashlib.sha1(b"a").hexdigest()},
                               {"algorithm": "SHA256", "checksumValue": hashlib.sha256(b"a").hexdigest()}],
                 "licenseConcluded": "MIT", "licenseInfoInFiles": ["MIT"],
                 "copyrightText": "NOASSERTION"},
            ],
        }
        with tempfile.TemporaryDirectory() as name:
            directory = Path(name) / "directory"
            directory.mkdir()
            (directory / "b.txt").write_bytes(b"b")
            (directory / "a.txt").write_bytes(b"a")
            old_root = generator.ROOT
            generator.ROOT = Path(name)
            try:
                result = generator.build(json.dumps(source).encode(), "source.json",
                                         (("Directory", "directory"),))
                (directory / "a.txt").write_bytes(b"changed")
                changed = json.loads(json.dumps(source))
                with self.assertRaisesRegex(ValueError, "Source file checksums do not match"):
                    generator.build(json.dumps(changed).encode(), "source.json",
                                    (("Directory", "directory"),))
            finally:
                generator.ROOT = old_root
        directory_package = next(item for item in result["packages"] if item["name"] == "Directory")
        root_package = next(item for item in result["packages"] if item["name"] == "MCU Driver")
        self.assertTrue(directory_package["filesAnalyzed"])
        expected = hashlib.sha1("".join(sorted([
            hashlib.sha1(b"a").hexdigest(), hashlib.sha1(b"b").hexdigest()
        ])).encode("ascii")).hexdigest()
        self.assertEqual(directory_package["packageVerificationCode"]["packageVerificationCodeValue"], expected)
        self.assertNotIn("checksums", directory_package)
        self.assertEqual(root_package["filesAnalyzed"], False)
        self.assertNotEqual(result["documentNamespace"], source["documentNamespace"])
        self.assertIn("pre-build", result["creationInfo"]["comment"])
        self.assertIn("Candidate detached-signature status is tracked separately",
                      result["creationInfo"]["comment"])
        self.assertEqual(result["files"][0]["licenseConcluded"], "MIT")
        self.assertEqual(len(result["files"]), 2)
        contains = [item for item in result["relationships"] if item["relationshipType"] == "CONTAINS"]
        self.assertEqual(len(contains), 2)
        for item in result["files"]:
            self.assertEqual(len(item["checksums"]), 2)
            algorithms = {checksum["algorithm"] for checksum in item["checksums"]}
            self.assertEqual(algorithms, {"SHA1", "SHA256"})

    def test_real_candidates_have_expected_virtual_roots_and_directory_counts(self):
        for source_name, target_name, directories in generator.PAIRS:
            source = json.loads((generator.ROOT / source_name).read_bytes())
            cyclone_name = source_name.replace("_spdx.json", "_cdx.json")
            cyclone_bytes = (generator.ROOT / cyclone_name).read_bytes()
            evidence_bytes = (generator.ROOT / "Document/SBOM/evidence/binary-license-database.json").read_bytes()
            cmsis_evidence = None
            if any(path == "Library/CMSIS" for _, path in directories):
                cmsis_evidence = (generator.ROOT / "Document/SBOM/evidence/"
                                  "cmsis-documentation-license-evidence.json").read_bytes()
            result = generator.build((generator.ROOT / source_name).read_bytes(), source_name,
                                     directories, cyclone_bytes, evidence_bytes, cmsis_evidence)
            self.assertNotEqual(result["documentNamespace"], source["documentNamespace"])
            self.assertIn(generator.sha256(cyclone_bytes), result["creationInfo"]["comment"])
            files = {item["SPDXID"]: item for item in result["files"]}
            names = [item["fileName"].removeprefix("./") for item in result["files"]]
            self.assertEqual(len(names), len(set(names)))
            if cmsis_evidence is not None:
                by_name = {item["fileName"].removeprefix("./"): item for item in result["files"]}
                for path, record in generator.cmsis_documentation_licenses(cmsis_evidence).items():
                    self.assertEqual(by_name[path]["licenseConcluded"], record["license"])
                    self.assertEqual(by_name[path]["licenseInfoInFiles"], ["NOASSERTION"])
            for package_name, relative_path in directories:
                package = next(item for item in result["packages"] if item["name"] == package_name)
                present_count = sum(1 for path in (generator.ROOT / relative_path).rglob("*")
                                    if path.is_file())
                self.assertEqual(package["filesAnalyzed"], True)
                self.assertEqual(package["packageFileName"], "./" + relative_path)
                targets = [item["relatedSpdxElement"] for item in result["relationships"]
                           if item["relationshipType"] == "CONTAINS"
                           and item["spdxElementId"] == package["SPDXID"]]
                self.assertEqual(len(targets), present_count)
                self.assertEqual(len(targets), len(set(targets)))
                sha1_values = sorted(next(c["checksumValue"] for c in files[target]["checksums"]
                                          if c["algorithm"] == "SHA1")
                                     for target in targets)
                self.assertEqual(package["packageVerificationCode"]["packageVerificationCodeValue"],
                                 hashlib.sha1("".join(sha1_values).encode("ascii")).hexdigest())
            if source_name == generator.PAIRS[0][0]:
                self.assertFalse(next(item for item in result["packages"] if item["name"] == "MCU Driver")
                                 ["filesAnalyzed"])
            else:
                self.assertFalse(next(item for item in result["packages"]
                                      if item["name"] == "MCU Test Sample")["filesAnalyzed"])
            final = generator.finalize_candidate(result, cyclone_bytes, source_name)
            if source_name == generator.PAIRS[1][0]:
                final_files = {
                    item["fileName"].removeprefix("./"): item
                    for item in final["files"]
                }
                inf = final_files["SampleCode/ISP/ISP_DFU/WindowsDriver/Nu_DFU.inf"]
                self.assertEqual(inf["licenseConcluded"], "NOASSERTION")
                self.assertEqual(
                    inf["licenseInfoInFiles"],
                    ["LicenseRef-libusbK-GNU-LGPL-version-unspecified"],
                )
                self.assertIn("unresolved", inf["licenseComments"])
                for architecture in ("X64", "X86"):
                    path = ("SampleCode/StdDriver/USBD_Printer_And_HID_Transfer/"
                            f"Windows driver/NUVPOS58_{architecture}.exe")
                    package = next(
                        item for item in final["packages"]
                        if item.get("packageFileName") == path
                    )
                    self.assertEqual(package["licenseConcluded"], "NOASSERTION")
                    self.assertIn("not a complete license conclusion", package["licenseComments"])
                    self.assertEqual(final_files[path]["licenseConcluded"], "NOASSERTION")
            self.assertEqual(
                generator.conclusions.canonical_json(final),
                (generator.ROOT / target_name).read_bytes(),
            )

    def test_candidate_manifest_rejects_changed_signed_bytes(self):
        candidate, signature = b"candidate", b"signature"
        entry = {
            "fileName": "candidate.json",
            "sha256": generator.sha256(candidate),
            "signature": "candidate.json.sig",
            "signatureSha256": generator.sha256(signature),
        }
        generator.check_candidate_manifest(entry, "candidate.json", candidate, signature)
        with self.assertRaisesRegex(ValueError, "manifest entry is stale"):
            generator.check_candidate_manifest(entry, "candidate.json", b"changed", signature)
        with self.assertRaisesRegex(ValueError, "manifest entry is stale"):
            generator.check_candidate_manifest(entry, "candidate.json", candidate, b"changed")

    def test_file_licenses_use_verified_exceptions_and_preserve_existing(self):
        digest = hashlib.sha256(b"binary\0").hexdigest()
        cyclone = {"components": [{
            "properties": [{"name": "bsp:path", "value": "SampleCode/driver.dll"},
                           {"name": "bsp:component-granularity", "value": "file"}],
            "hashes": [{"alg": "SHA-256", "content": digest}],
            "licenses": [{"license": {"id": "MIT"}}],
        }]}
        cyclone_bytes = json.dumps(cyclone).encode()
        evidence = json.dumps({"records": [{"path": "SampleCode/driver.dll",
                                            "sha256": digest, "license": "MIT"}]}).encode()
        source = {
            "spdxVersion": "SPDX-2.3", "documentNamespace": "https://example.com/source",
            "creationInfo": {"comment": "CycloneDX SHA-256 " + generator.sha256(cyclone_bytes)},
            "packages": [
                {"name": "Directory", "SPDXID": "SPDXRef-dir", "downloadLocation": "NOASSERTION",
                 "licenseDeclared": "Apache-2.0", "licenseConcluded": "Apache-2.0"},
                {"name": "Driver", "SPDXID": "SPDXRef-driver", "packageFileName": "SampleCode/driver.dll",
                 "checksums": [{"algorithm": "SHA256", "checksumValue": digest}],
                 "licenseConcluded": "MIT"},
            ],
            "files": [{
                "SPDXID": "SPDXRef-existing", "fileName": "SampleCode/existing.txt",
                "checksums": [{"algorithm": "SHA1", "checksumValue": generator.sha1(b"existing")},
                              {"algorithm": "SHA256", "checksumValue": generator.sha256(b"existing")}],
                "licenseConcluded": "GPL-2.0-only", "licenseInfoInFiles": ["GPL-2.0-only"],
                "copyrightText": "NOASSERTION",
            }],
            "relationships": [],
        }
        with tempfile.TemporaryDirectory() as name:
            root = Path(name)
            directory = root / "SampleCode"
            directory.mkdir()
            for filename, content in {"driver.dll": b"binary\0", "normal.c": b"int x;",
                                      "unknown.bin": b"firmware", "existing.txt": b"existing",
                                      "thirdparty.inf": b"; (c) Copyright 2008 Recursion Co., Ltd.\n",
                                      "different.c": b"// SPDX-License-Identifier: MIT\n"}.items():
                (directory / filename).write_bytes(content)
            old_root = generator.ROOT
            generator.ROOT = root
            try:
                args = (json.dumps(source).encode(), "source.json", (("Directory", "SampleCode"),))
                result = generator.build(*args, cyclone_bytes, evidence)
                files = {f["fileName"].removeprefix("./"): f for f in result["files"]}
                self.assertEqual(files["SampleCode/normal.c"]["licenseConcluded"], "Apache-2.0")
                self.assertEqual(files["SampleCode/driver.dll"]["licenseConcluded"], "MIT")
                self.assertEqual(files["SampleCode/driver.dll"]["licenseInfoInFiles"], ["NOASSERTION"])
                self.assertEqual(files["SampleCode/unknown.bin"]["licenseConcluded"], "NOASSERTION")
                self.assertEqual(files["SampleCode/different.c"]["licenseConcluded"], "NOASSERTION")
                self.assertEqual(files["SampleCode/thirdparty.inf"]["licenseConcluded"], "NOASSERTION")
                self.assertEqual(files["SampleCode/existing.txt"]["licenseConcluded"], "GPL-2.0-only")
                self.assertEqual(files["SampleCode/existing.txt"]["licenseInfoInFiles"], ["GPL-2.0-only"])
                (directory / "driver.dll").write_bytes(b"changed")
                with self.assertRaisesRegex(ValueError, "Unverified file package"):
                    generator.build(*args, cyclone_bytes, evidence)
                (directory / "driver.dll").write_bytes(b"binary\0")
                conflicting = json.loads(json.dumps(source))
                conflicting["packages"].append(dict(conflicting["packages"][1], licenseConcluded="GPL-2.0-only"))
                with self.assertRaisesRegex(ValueError, "license mismatch"):
                    generator.build(json.dumps(conflicting).encode(), "source.json", args[2],
                                    cyclone_bytes, evidence)
                bad_evidence = json.dumps({"records": [{"path": "SampleCode/driver.dll",
                                                        "sha256": "0" * 64, "license": "MIT"}]}).encode()
                with self.assertRaisesRegex(ValueError, "binary evidence"):
                    generator.build(*args, cyclone_bytes, bad_evidence)
            finally:
                generator.ROOT = old_root

    def test_unknown_file_package_preserves_source_conclusion(self):
        name = "SampleCode/unknown.c"
        content = b"int x;"
        digest = generator.sha256(content)
        cyclone = {"components": [{
            "properties": [{"name": "bsp:path", "value": name},
                           {"name": "bsp:component-granularity", "value": "file"}],
            "hashes": [{"alg": "SHA-256", "content": digest}],
            "licenses": [{"license": {"id": "MIT"}}],
        }]}
        cyclone_bytes = json.dumps(cyclone).encode()
        source = {
            "creationInfo": {"comment": generator.sha256(cyclone_bytes)},
            "packages": [{"packageFileName": name, "licenseConcluded": "NOASSERTION",
                          "checksums": [{"algorithm": "SHA256", "checksumValue": digest}]}],
        }
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            (root / "SampleCode").mkdir()
            (root / name).write_bytes(content)
            old_root = generator.ROOT
            generator.ROOT = root
            try:
                directories = (("SampleCode", "SampleCode"),)
                evidence = {"records": []}
                licenses = generator.file_package_licenses(
                    source, cyclone_bytes, json.dumps(evidence).encode(), directories)
                self.assertEqual(generator.directory_file_license(
                    name, content, {"licenseConcluded": "Apache-2.0"}, licenses)[0], "NOASSERTION")
                evidence["records"].append({"path": name, "sha256": digest, "license": "MIT"})
                licenses = generator.file_package_licenses(
                    source, cyclone_bytes, json.dumps(evidence).encode(), directories)
                self.assertEqual(licenses[name], "NOASSERTION")
                evidence["records"][0]["sha256"] = "0" * 64
                licenses = generator.file_package_licenses(
                    source, cyclone_bytes, json.dumps(evidence).encode(), directories)
                self.assertEqual(licenses[name], "NOASSERTION")
                (root / name).write_bytes(b"modified")
                with self.assertRaisesRegex(ValueError, "Unverified file package"):
                    generator.file_package_licenses(
                        source, cyclone_bytes, b'{"records":[]}', directories)
            finally:
                generator.ROOT = old_root

    def test_documentation_assets_are_not_given_directory_license(self):
        package = {"licenseConcluded": "Apache-2.0"}
        self.assertEqual(generator.directory_file_license(
            "Library/CMSIS/Documentation/html/Core/jquery.js", b"jquery", package, {})[0], "NOASSERTION")
        mit_notice = b"The MIT License (MIT)\nPermission is hereby granted, free of charge"
        self.assertEqual(generator.directory_file_license(
            "Library/CMSIS/Documentation/html/Core/navtree.js", mit_notice, package, {})[0], "MIT")

    def test_documentation_evidence_requires_exact_path_and_content(self):
        path = "Library/CMSIS/Documentation/html/Core/jquery.js"
        evidence = {"records": [{"paths": [path], "sha256": generator.sha256(b"bundle"),
                                  "license": "MIT", "comment": "Reviewed bundled licenses."}]}
        licenses = generator.cmsis_documentation_licenses(json.dumps(evidence).encode())
        package = {"licenseConcluded": "Apache-2.0"}
        self.assertEqual(generator.directory_file_license(path, b"bundle", package, {}, licenses),
                         ("MIT", "Reviewed bundled licenses."))
        with self.assertRaisesRegex(ValueError, "evidence hash mismatch"):
            generator.directory_file_license(path, b"changed", package, {}, licenses)
        self.assertEqual(generator.directory_file_license(
            "Library/CMSIS/Documentation/html/Other/jquery.js", b"bundle",
            package, {}, licenses)[0], "NOASSERTION")
        evidence["records"].append(evidence["records"][0])
        with self.assertRaisesRegex(ValueError, "duplicate CMSIS evidence path"):
            generator.cmsis_documentation_licenses(json.dumps(evidence).encode())


if __name__ == "__main__":
    unittest.main()
