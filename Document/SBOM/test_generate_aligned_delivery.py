import copy
import json
import unittest
from unittest.mock import patch

import generate_aligned_delivery as aligned


class AlignmentTests(unittest.TestCase):
    def test_spdx_creator_uses_source_author_matching_supplier(self):
        cdx = {
            "metadata": {
                "authors": [
                    {"name": "Nuvoton Technology Corp."},
                    {"name": "Unrelated Author"},
                ],
                "supplier": {"name": "Nuvoton Technology Corp."},
            }
        }
        self.assertEqual(aligned.organization_creators(cdx),
                         ["Organization: Nuvoton Technology Corp."])

    def test_only_verified_upstream_package_artifacts_get_checksums(self):
        source = {
            "creationInfo": {"created": "2026-01-01T00:00:00Z", "comment": ""},
            "packages": [
                {"name": "CMSIS", "versionInfo": "6.1.0"},
                {"name": "jQuery", "versionInfo": "3.6.0"},
                {"name": "M031 StdDriver", "versionInfo": aligned.INPUT_VERSION},
                {"name": "FreeRTOS", "versionInfo": "10.4.3"},
            ],
            "files": [],
            "relationships": [],
        }
        original = copy.deepcopy(source)
        result = aligned.align_spdx(source, "2026-02-01T00:00:00Z")
        packages = {package["name"]: package for package in result["packages"]}
        evidence = {
            artifact["packageName"]: artifact
            for artifact in aligned.load_package_checksum_evidence()["artifacts"]
        }
        for name in ("CMSIS", "jQuery"):
            self.assertEqual(packages[name]["checksums"], [{
                "algorithm": "SHA256",
                "checksumValue": evidence[name]["checksumValue"],
            }])
            self.assertEqual(packages[name]["downloadLocation"],
                             evidence[name]["downloadLocation"])
        self.assertNotIn("checksums", packages["M031 StdDriver"])
        self.assertNotIn("checksums", packages["FreeRTOS"])
        self.assertEqual(source, original)

    def test_in_file_notice_and_adopted_conclusion_are_distinguished(self):
        component = {"properties": [{"name": "bsp:license-status", "value": "unresolved"}],
                     "licenses": [{"license": {"name": "Microsoft"}}]}
        package = {"licenseConcluded": aligned.INF_CONCLUSION, "licenseDeclared": "NOASSERTION",
                   "licenseComments": f"{aligned.INF_NOTICE} Adopted from same-hash M2354 SBOM."}
        file_item = {"licenseInfoInFiles": [aligned.INF_LICENSE]}
        aligned.align_licenses(component, package, file_item, aligned.INF_PATH)
        self.assertEqual(component["licenses"], [
            {"expression": aligned.INF_CONCLUSION, "acknowledgement": "concluded"}])
        self.assertEqual(component["evidence"]["licenses"], [{"expression": aligned.INF_LICENSE}])
        self.assertEqual(aligned.properties(component)["bsp:spdx-license-concluded"],
                         aligned.INF_CONCLUSION)
        props = aligned.properties(component)
        self.assertEqual(props["bsp:license-conclusion-reference-sha256"],
                         aligned.M2354_SBOM_SHA256)
        self.assertEqual(props["bsp:license-conclusion-m2354-inf-git-blob-sha256"],
                         aligned.M2354_INF_BLOB_SHA256)
        self.assertIn("not found", props["bsp:license-conclusion-evidence-status"])
        self.assertIn("Microsoft", aligned.properties(component)["bsp:historical-license-choice"])

    def test_spdx_infers_only_the_user_directed_same_hash_basis(self):
        source = {
            "creationInfo": {"created": "2026-01-01T00:00:00Z", "comment": ""},
            "packages": [],
            "files": [{
                "fileName": "./" + aligned.INF_PATH,
                "licenseConcluded": "NOASSERTION",
                "licenseInfoInFiles": [aligned.INF_LICENSE],
                "copyrightText": aligned.INF_NOTICE,
                "licenseComments": aligned.INF_NOTICE + " Notice does not state version.",
            }],
            "relationships": [],
        }
        original = copy.deepcopy(source)
        result = aligned.align_spdx(source, "2026-02-01T00:00:00Z")
        inf = result["files"][0]
        self.assertEqual(inf["licenseConcluded"], aligned.INF_CONCLUSION)
        self.assertEqual(inf["licenseInfoInFiles"], [aligned.INF_LICENSE])
        self.assertIn(aligned.M2354_COMMIT, inf["licenseComments"])
        self.assertIn(aligned.M2354_INF_BLOB_SHA256, inf["licenseComments"])
        self.assertIn(aligned.M2354_EVIDENCE_ID, inf["licenseComments"])
        self.assertIn("not independently verified", inf["licenseComments"])
        self.assertEqual(source, original)

    def test_declared_license_does_not_become_conclusion(self):
        component = {}
        package = {"licenseConcluded": "NOASSERTION", "licenseDeclared": "LicenseRef-Nuvoton-Agreement"}
        aligned.align_licenses(component, package, None, "installer.exe")
        self.assertEqual(component["licenses"], [
            {"expression": "LicenseRef-Nuvoton-Agreement", "acknowledgement": "declared"}])
        self.assertEqual(aligned.properties(component)["bsp:spdx-license-concluded"], "NOASSERTION")

    def test_matching_package_and_file_must_agree(self):
        component = {"name": "example", "properties": [{"name": "bsp:path", "value": "file.bin"}]}
        document = {"packages": [{"packageFileName": "file.bin", "licenseConcluded": "MIT"}],
                    "files": [{"fileName": "./file.bin", "licenseConcluded": "Apache-2.0"}]}
        with self.assertRaisesRegex(ValueError, "conclusions disagree"):
            aligned.component_spdx(component, document)

    def test_purl_version_is_updated_before_query(self):
        item = {"purl": "pkg:generic/example@" + aligned.HISTORICAL_VERSION + "?path=file"}
        aligned.update_version(item)
        self.assertEqual(item["purl"], "pkg:generic/example@" + aligned.INPUT_VERSION + "?path=file")

    def test_untrusted_or_changed_file_is_rejected(self):
        item = {"fileName": "../outside", "checksums": []}
        with self.assertRaisesRegex(ValueError, "Invalid"):
            aligned.verify_spdx_files({"files": [item]})
        item = {"fileName": "./LICENSE", "checksums": [{"algorithm": "SHA256", "checksumValue": "0"}]}
        with self.assertRaisesRegex(ValueError, "checksum mismatch"):
            aligned.verify_spdx_files({"files": [item]})

    def test_version_update_does_not_modify_original(self):
        source = {
            "creationInfo": {"created": "2026-01-01T00:00:00Z", "comment": "historical"},
            "packages": [],
            "files": [{
                "fileName": "./" + aligned.INF_PATH,
                "licenseConcluded": "NOASSERTION",
                "licenseInfoInFiles": [aligned.INF_LICENSE],
                "copyrightText": aligned.INF_NOTICE,
                "licenseComments": aligned.INF_NOTICE,
            }],
            "relationships": [],
        }
        original = copy.deepcopy(source)
        aligned.align_spdx(source, "2026-01-01T00:00:00Z")
        self.assertEqual(source, original)

    def test_manifest_binds_candidate_sources_and_signatures(self):
        aligned.check_manifest(aligned.ROOT)
        manifest_path = aligned.ROOT / "M031BSP_SBOM_Manifest.json"
        manifest = json.loads(manifest_path.read_bytes())
        manifest["alignedInternalTestCandidates"]["artifacts"][0]["spdxSha256"] = "0" * 64
        original_read_bytes = type(manifest_path).read_bytes

        def altered_read_bytes(path):
            if path == manifest_path:
                return json.dumps(manifest).encode()
            return original_read_bytes(path)

        with patch.object(type(manifest_path), "read_bytes", altered_read_bytes):
            with self.assertRaisesRegex(ValueError, "Manifest artifact mismatch"):
                aligned.check_manifest(aligned.ROOT)

        original_manifest = json.loads(original_read_bytes(manifest_path))
        manifest["alignedInternalTestCandidates"]["artifacts"][0]["spdxSha256"] = (
            original_manifest["alignedInternalTestCandidates"]["artifacts"][0]["spdxSha256"])
        manifest["alignedInternalTestCandidates"]["licenseDecision"]["concluded"] = "LGPL-3.0-only"
        with patch.object(type(manifest_path), "read_bytes", altered_read_bytes):
            with self.assertRaisesRegex(ValueError, "license-decision manifest"):
                aligned.check_manifest(aligned.ROOT)


if __name__ == "__main__":
    unittest.main()
