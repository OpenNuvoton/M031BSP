import copy
import hashlib
import json
import tempfile
import unittest
from pathlib import Path

from map_cyclonedx_conclusions import (
    FMC_BIN_PATHS,
    VCOM_PATHS,
    SAMPLE_ISO_PATH,
    FREERTOS_SAMPLE_HASHES,
    PRINTER_PDFS,
    DIRECTORY_DEFAULT_COMMENT,
    apply_cmsis_package_conclusion,
    apply_component_package_conclusions,
    apply_conclusions,
    apply_ws_fmc_bin_conclusions,
    compact_cmsis_directory,
    compact_samplecode_directory,
    aggregate_vcom_files,
    aggregate_sample_iso,
    apply_freertos_sample_notices,
)


def checksums(value):
    return [{"algorithm": "SHA256", "checksumValue": value}]


def component(path, granularity, digest, license_value):
    return {
        "properties": [
            {"name": "bsp:path", "value": path},
            {"name": "bsp:component-granularity", "value": granularity},
        ],
        "hashes": [{"alg": "SHA-256", "content": digest}],
        "licenses": [{"license": {"id": license_value}}],
    }


def samplecode_inventory():
    files = [{
        "SPDXID": f"SPDXRef-default-{i}",
        "fileName": f"./SampleCode/default-{i}.c",
        "checksums": checksums("a" * 64),
        "licenseConcluded": "Apache-2.0",
        "licenseInfoInFiles": ["NOASSERTION"],
        "licenseComments": DIRECTORY_DEFAULT_COMMENT,
        "copyrightText": "NOASSERTION",
    } for i in range(4764)]
    files.extend({
        "SPDXID": f"SPDXRef-special-{i}",
        "fileName": "./" + path,
        "licenseConcluded": "Apache-2.0" if path in FMC_BIN_PATHS else "NOASSERTION",
        "licenseComments": "independent evidence",
    } for i, path in enumerate(
        list(FMC_BIN_PATHS) + [f"SampleCode/special-{i}" for i in range(34)]
    ))
    files.extend({
        "SPDXID": f"SPDXRef-pdf-{i}",
        "fileName": "./" + path,
        "licenseConcluded": "NOASSERTION",
    } for i, path in enumerate(PRINTER_PDFS))
    return {
        "documentNamespace": "https://example.test/old",
        "creationInfo": {"comment": "input scope hash"},
        "packages": [{
            "SPDXID": "SPDXRef-samplecode",
            "name": "M031 SampleCode",
            "filesAnalyzed": True,
            "packageFileName": "./SampleCode",
            "packageVerificationCode": {"packageVerificationCodeValue": "a" * 40},
            "comment": "Directory-package candidate for SampleCode: 4,808 present worktree files; "
                       "packageVerificationCode " + "a" * 40 + ". No formal delivery archive or release scope is claimed.",
        }],
        "files": files,
        "relationships": [{
            "spdxElementId": "SPDXRef-samplecode",
            "relationshipType": "CONTAINS",
            "relatedSpdxElement": file["SPDXID"],
        } for file in files],
    }


def vcom_inventory(root):
    digest = hashlib.sha256(b"driver").hexdigest()
    files = []
    records = []
    for i, path in enumerate(VCOM_PATHS):
        target = root / path
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(b"driver")
        files.append({
            "SPDXID": f"SPDXRef-vcom-{i}",
            "fileName": "./" + path,
            "checksums": checksums(digest),
            "licenseConcluded": "NOASSERTION",
        })
        records.append({
            "path": path, "sha256": digest, "license": "NOASSERTION",
            "status": "unresolved", "sbomRepresentation": "directory-aggregate",
            "sbomAggregateRef": "samplecode",
        })
    evidence_path = root / "Document" / "SBOM" / "evidence" / "binary-license-database.json"
    evidence_path.parent.mkdir(parents=True)
    evidence_path.write_text(json.dumps({"records": records}), encoding="utf-8")
    component = {
        "name": "M031 SampleCode", "bom-ref": "samplecode",
        "properties": [
            {"name": "bsp:path", "value": "SampleCode"},
            {"name": "bsp:component-granularity", "value": "directory"},
            {"name": "bsp:aggregated-artifact-evidence",
             "value": "Document/SBOM/evidence/binary-license-database.json"},
            {"name": "bsp:aggregated-artifact-evidence-sha256",
             "value": hashlib.sha256(evidence_path.read_bytes()).hexdigest()},
            {"name": "bsp:aggregated-artifact-scope",
             "value": "Ten VCOM INF/CAT artifacts are represented at directory level; "
                      "their exact hashes and unresolved license records remain in the evidence database."},
        ],
    }
    document = {
        "documentNamespace": "https://example.test/old",
        "creationInfo": {"comment": "input scope hash"},
        "packages": [{"name": "M031 SampleCode", "SPDXID": "SPDXRef-sample",
                      "filesAnalyzed": False, "comment": "scope"}],
        "files": files + [{"SPDXID": "SPDXRef-other", "fileName": "./SampleCode/other.bin"}],
        "relationships": [{
            "spdxElementId": "SPDXRef-sample", "relationshipType": "OTHER",
            "relatedSpdxElement": file["SPDXID"],
        } for file in files],
    }
    return document, {"components": [component]}, evidence_path


class CycloneDXConclusionMappingTests(unittest.TestCase):
    def setUp(self):
        self.document = {
            "documentNamespace": "https://example.test/old",
            "creationInfo": {"comment": "input scope hash"},
            "packages": [
                {
                    "name": "Single file",
                    "packageFileName": "Sample/single.bin",
                    "checksums": checksums("a" * 64),
                    "licenseConcluded": "NOASSERTION",
                },
                {
                    "name": "Directory",
                    "packageFileName": "./Sample",
                    "checksums": [],
                    "licenseConcluded": "NOASSERTION",
                },
            ],
            "files": [
                {
                    "fileName": "./Sample/single.bin",
                    "checksums": checksums("a" * 64),
                    "licenseConcluded": "NOASSERTION",
                },
                {
                    "fileName": "./Sample/unlisted.c",
                    "checksums": checksums("b" * 64),
                    "licenseConcluded": "NOASSERTION",
                },
            ],
        }
        self.cyclonedx = {
            "components": [
                component("Sample/single.bin", "file", "a" * 64, "MIT"),
                component("Sample", "directory", "c" * 64, "Apache-2.0"),
            ]
        }

    def test_only_exact_defined_file_component_maps_to_package_and_file(self):
        changed = apply_conclusions(self.document, self.cyclonedx)
        self.assertEqual(changed, {
            "packages": ["Sample/single.bin"],
            "files": ["Sample/single.bin"],
        })
        self.assertEqual(self.document["packages"][0]["licenseConcluded"], "MIT")
        self.assertEqual(self.document["files"][0]["licenseConcluded"], "MIT")
        self.assertEqual(self.document["packages"][1]["licenseConcluded"], "NOASSERTION")
        self.assertEqual(self.document["files"][1]["licenseConcluded"], "NOASSERTION")
        self.assertNotEqual(self.document["documentNamespace"], "https://example.test/old")

    def test_hash_mismatch_fails_closed(self):
        document = copy.deepcopy(self.document)
        document["files"][0]["checksums"] = checksums("d" * 64)
        with self.assertRaisesRegex(ValueError, "SHA-256 mismatch"):
            apply_conclusions(document, self.cyclonedx)

    def test_unresolved_candidate_does_not_replace_noassertion(self):
        self.cyclonedx["components"][0]["properties"].append({
            "name": "bsp:license-status", "value": "unresolved",
        })
        self.document["files"][0]["licenseComments"] = "Unresolved candidate."
        changed = apply_conclusions(self.document, self.cyclonedx)
        self.assertEqual(changed, {"packages": [], "files": []})
        self.assertEqual(self.document["files"][0]["licenseConcluded"], "NOASSERTION")
        self.assertEqual(self.document["files"][0]["licenseComments"], "Unresolved candidate.")

    def test_explicit_unconcluded_package_protects_file_and_comment(self):
        self.document["packages"][0]["licenseComments"] = "Declared, not concluded."
        changed = apply_conclusions(self.document, self.cyclonedx)
        self.assertEqual(changed, {"packages": [], "files": []})
        self.assertEqual(self.document["packages"][0]["licenseComments"], "Declared, not concluded.")
        self.assertEqual(self.document["packages"][0]["licenseConcluded"], "NOASSERTION")
        self.assertEqual(self.document["files"][0]["licenseConcluded"], "NOASSERTION")

    def test_conflicting_license_status_fails_closed(self):
        self.cyclonedx["components"][0]["properties"].extend([
            {"name": "bsp:license-status", "value": "declared"},
            {"name": "bsp:license-status", "value": "concluded"},
        ])
        with self.assertRaisesRegex(ValueError, "Ambiguous CycloneDX license status"):
            apply_conclusions(self.document, self.cyclonedx)

    def test_samplecode_compaction_preserves_special_files_and_scope(self):
        document = samplecode_inventory()
        original_special = copy.deepcopy(document["files"][4764:4806])
        result = compact_samplecode_directory(document)
        self.assertEqual(result, {
            "defaultFilesRemoved": 4764, "pdfFilesRemoved": 2,
            "exceptionFilesRetained": 42, "containsRemoved": 4808,
        })
        self.assertEqual(document["files"], original_special)
        self.assertFalse(document["packages"][0]["filesAnalyzed"])
        self.assertNotIn("packageVerificationCode", document["packages"][0])
        self.assertEqual(len(document["relationships"]), 42)
        self.assertEqual(
            {r["relatedSpdxElement"] for r in document["relationships"]},
            {f["SPDXID"] for f in original_special},
        )
        self.assertTrue(all(r["relationshipType"] == "OTHER" for r in document["relationships"]))

    def test_samplecode_compaction_rejects_external_reference_to_removed_file(self):
        document = samplecode_inventory()
        document["relationships"].append({
            "spdxElementId": "SPDXRef-other",
            "relationshipType": "DEPENDS_ON",
            "relatedSpdxElement": document["files"][0]["SPDXID"],
        })
        with self.assertRaisesRegex(ValueError, "Unexpected relationship"):
            compact_samplecode_directory(document)

    def test_vcom_aggregation_preserves_evidence_and_unrelated_files(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            document, cyclone, evidence = vcom_inventory(root)
            original = evidence.read_bytes()
            self.assertEqual(aggregate_vcom_files(document, cyclone, root), {
                "vcomFilesRemoved": 10, "relationshipsRemoved": 10,
            })
            self.assertEqual(evidence.read_bytes(), original)
            self.assertEqual(document["files"], [{
                "SPDXID": "SPDXRef-other", "fileName": "./SampleCode/other.bin",
            }])
            self.assertFalse(document["relationships"])
            self.assertIn("individual license conclusion", document["packages"][0]["comment"])
            self.assertIn("unresolved", document["packages"][0]["comment"])

    def test_vcom_aggregation_rejects_stale_file_hash(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            document, cyclone, _ = vcom_inventory(root)
            (root / VCOM_PATHS[0]).write_bytes(b"changed")
            with self.assertRaisesRegex(ValueError, "hash mismatch"):
                aggregate_vcom_files(document, cyclone, root)
            self.assertEqual(len(document["files"]), 11)

    def test_sample_iso_aggregation_preserves_physical_and_unrelated_files(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            iso = root / SAMPLE_ISO_PATH
            iso.parent.mkdir(parents=True)
            iso.write_bytes(b"iso")
            document = {
                "documentNamespace": "https://example.test/old",
                "creationInfo": {"comment": "input scope hash"},
                "packages": [{
                    "name": "M031 SampleCode", "SPDXID": "SPDXRef-sample",
                    "filesAnalyzed": False, "comment": "scope",
                }],
                "files": [
                    {"SPDXID": "SPDXRef-iso", "fileName": "./" + SAMPLE_ISO_PATH,
                     "checksums": checksums(hashlib.sha256(b"iso").hexdigest()),
                     "licenseConcluded": "NOASSERTION", "licenseInfoInFiles": ["NOASSERTION"]},
                    {"SPDXID": "SPDXRef-other", "fileName": "./SampleCode/other"},
                ],
                "relationships": [{
                    "spdxElementId": "SPDXRef-sample", "relationshipType": "OTHER",
                    "relatedSpdxElement": "SPDXRef-iso",
                }],
            }
            self.assertEqual(aggregate_sample_iso(document, root), {
                "isoFilesRemoved": 1, "relationshipsRemoved": 1,
            })
            self.assertEqual(iso.read_bytes(), b"iso")
            self.assertEqual(document["files"], [{
                "SPDXID": "SPDXRef-other", "fileName": "./SampleCode/other",
            }])
            self.assertFalse(document["relationships"])
            self.assertIn("license remains unresolved", document["packages"][0]["comment"])

    def test_sample_iso_aggregation_rejects_stale_hash(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            iso = root / SAMPLE_ISO_PATH
            iso.parent.mkdir(parents=True)
            iso.write_bytes(b"changed")
            document = {
                "packages": [{"name": "M031 SampleCode", "filesAnalyzed": False}],
                "files": [{"fileName": "./" + SAMPLE_ISO_PATH,
                           "checksums": checksums("a" * 64),
                           "licenseConcluded": "NOASSERTION",
                           "licenseInfoInFiles": ["NOASSERTION"]}],
            }
            with self.assertRaisesRegex(ValueError, "SHA-256 mismatch"):
                aggregate_sample_iso(document, root)
            self.assertEqual(len(document["files"]), 1)

    def test_freertos_sample_notice_conclusions_and_exact_extracted_text(self):
        source = Path(__file__).resolve().parents[2]
        document = {
            "documentNamespace": "https://example.test/old",
            "creationInfo": {"comment": "input scope hash"},
            "files": [{
                "SPDXID": f"SPDXRef-notice-{i}", "fileName": "./" + path,
                "checksums": checksums(digest), "licenseConcluded": "NOASSERTION",
                "licenseInfoInFiles": ["NOASSERTION"],
            } for i, (path, digest) in enumerate(FREERTOS_SAMPLE_HASHES.items())],
        }
        self.assertEqual(apply_freertos_sample_notices(document, source), {
            "legacyConcluded": 2, "mitVariantConcluded": 1,
        })
        for file in document["files"][:2]:
            self.assertEqual(
                file["licenseConcluded"], "GPL-2.0-only WITH freertos-exception-2.0"
            )
            self.assertEqual(file["licenseInfoInFiles"], ["NOASSERTION"])
            self.assertIn("full exception", file["licenseComments"])
            self.assertIn("not a strict SPDX text match", file["licenseComments"])
            self.assertIn("ab65cc60c9e1d5a10fa960e3813fcb2ef3f3f723", file["licenseComments"])
        main = document["files"][2]
        self.assertEqual(main["licenseConcluded"], "LicenseRef-scancode-freertos-mit")
        self.assertEqual(main["licenseInfoInFiles"], ["LicenseRef-scancode-freertos-mit"])
        info = document["hasExtractedLicensingInfos"][0]
        self.assertEqual(info["licenseId"], main["licenseConcluded"])
        self.assertIn("If you wish to use our Amazon\nFreeRTOS name", info["extractedText"])
        self.assertTrue(info["extractedText"].endswith(
            "CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE."
        ))

    def test_freertos_sample_notice_rejects_unmatched_spdx_hash(self):
        source = Path(__file__).resolve().parents[2]
        document = {
            "creationInfo": {"comment": "input scope hash"},
            "files": [{
                "fileName": "./" + path, "checksums": checksums("a" * 64),
                "licenseConcluded": "NOASSERTION", "licenseInfoInFiles": ["NOASSERTION"],
            } for path in FREERTOS_SAMPLE_HASHES],
        }
        with self.assertRaisesRegex(ValueError, "source hash mismatch"):
            apply_freertos_sample_notices(document, source)
        self.assertNotIn("hasExtractedLicensingInfos", document)

    def test_existing_conclusion_is_preserved(self):
        document = copy.deepcopy(self.document)
        document["packages"][0]["licenseConcluded"] = "GPL-2.0-only"
        changed = apply_conclusions(document, self.cyclonedx)
        self.assertNotIn("Sample/single.bin", changed["packages"])
        self.assertEqual(document["packages"][0]["licenseConcluded"], "GPL-2.0-only")

    def test_ambiguous_component_is_not_mapped(self):
        cyclonedx = copy.deepcopy(self.cyclonedx)
        cyclonedx["components"].append(
            component("Sample/single.bin", "file", "a" * 64, "MIT")
        )
        changed = apply_conclusions(copy.deepcopy(self.document), cyclonedx)
        self.assertEqual(changed, {"packages": [], "files": []})

    def test_unresolved_license_ref_is_not_concluded(self):
        document = copy.deepcopy(self.document)
        document["hasExtractedLicensingInfos"] = []
        cyclonedx = {
            "components": [
                component(
                    "Sample/single.bin",
                    "file",
                    "a" * 64,
                    "LicenseRef-Nuvoton-Proprietary",
                )
            ]
        }
        changed = apply_conclusions(document, cyclonedx)
        self.assertEqual(changed, {"packages": [], "files": []})
        self.assertEqual(document["files"][0]["licenseConcluded"], "NOASSERTION")

    def test_cmsis_package_conclusion_uses_exact_version_and_preserves_files(self):
        document = {
            "documentNamespace": "https://example.test/old",
            "creationInfo": {"comment": "input scope hash"},
            "packages": [
                {"name": "CMSIS", "licenseConcluded": "NOASSERTION"},
            ],
            "files": [
                {"fileName": "Library/CMSIS/known.js", "licenseConcluded": "MIT"},
                {"fileName": "Library/CMSIS/unknown.js", "licenseConcluded": "NOASSERTION"},
            ],
        }
        cyclone = {
            "components": [{
                "name": "CMSIS",
                "properties": [
                    {"name": "bsp:component-source", "value": "Arm Ltd."},
                    {"name": "bsp:upstream-repository",
                     "value": "https://github.com/ARM-software/CMSIS_6"},
                    {"name": "bsp:version-evidence",
                     "value": "Library/CMSIS/Core/Include/cmsis_version.h"},
                    {"name": "bsp:license-evidence", "value": "LICENSE"},
                ],
                "licenses": [{"license": {"id": "Apache-2.0"}}],
            }]
        }
        version = b"#define __CM_CMSIS_VERSION_MAIN  ( 6U)\n#define __CM_CMSIS_VERSION_SUB   ( 1U)\n"
        self.assertTrue(apply_cmsis_package_conclusion(document, cyclone, version))
        self.assertEqual(document["packages"][0]["licenseConcluded"], "Apache-2.0")
        self.assertIn("Arm CMSIS_6 v6.1.0 LICENSE", document["packages"][0]["licenseComments"])
        self.assertEqual(document["files"][0]["licenseConcluded"], "MIT")
        self.assertEqual(document["files"][1]["licenseConcluded"], "NOASSERTION")

    def test_cmsis_package_conclusion_rejects_unexpected_version(self):
        document = {
            "documentNamespace": "https://example.test/old",
            "creationInfo": {"comment": "input scope hash"},
            "packages": [{"name": "CMSIS", "licenseConcluded": "NOASSERTION"}],
        }
        cyclone = {
            "components": [{
                "name": "CMSIS",
                "properties": [
                    {"name": "bsp:component-source", "value": "Arm Ltd."},
                    {"name": "bsp:upstream-repository",
                     "value": "https://github.com/ARM-software/CMSIS_6"},
                    {"name": "bsp:version-evidence",
                     "value": "Library/CMSIS/Core/Include/cmsis_version.h"},
                    {"name": "bsp:license-evidence", "value": "LICENSE"},
                ],
                "licenses": [{"license": {"id": "Apache-2.0"}}],
            }]
        }
        with self.assertRaisesRegex(ValueError, "sub version"):
            apply_cmsis_package_conclusion(
                document,
                cyclone,
                b"#define __CM_CMSIS_VERSION_MAIN  ( 6U)\n"
                b"#define __CM_CMSIS_VERSION_SUB   ( 2U)\n",
            )

    def test_cmsis_directory_is_compacted_and_jquery_is_separate_package(self):
        digest = "a" * 64
        jquery_paths = [
            "Library/CMSIS/Documentation/html/Core/jquery.js",
            "Library/CMSIS/Documentation/html/General/jquery.js",
        ]
        files = [
            {
                "SPDXID": f"SPDXRef-jquery-{index}",
                "fileName": "./" + path,
                "checksums": checksums(digest),
                "licenseConcluded": "MIT",
            }
            for index, path in enumerate(jquery_paths)
        ]
        files.extend([
            {
                "SPDXID": "SPDXRef-cmsis-unknown",
                "fileName": "./Library/CMSIS/Documentation/html/unknown.js",
                "checksums": checksums("b" * 64),
                "licenseConcluded": "NOASSERTION",
            },
            {
                "SPDXID": "SPDXRef-other",
                "fileName": "./Library/StdDriver/test.c",
                "checksums": checksums("c" * 64),
                "licenseConcluded": "Apache-2.0",
            },
        ])
        document = {
            "documentNamespace": "https://example.test/old",
            "creationInfo": {"comment": "input scope hash"},
            "packages": [
                {"name": "MCU Driver", "SPDXID": "SPDXRef-root", "filesAnalyzed": False},
                {
                    "name": "CMSIS",
                    "SPDXID": "SPDXRef-cmsis",
                    "filesAnalyzed": True,
                    "packageFileName": "./Library/CMSIS",
                    "packageVerificationCode": {"packageVerificationCodeValue": "1234"},
                    "licenseConcluded": "Apache-2.0",
                    "comment": (
                        "Original metadata. Directory-package candidate for "
                        "Library/CMSIS: 4 present worktree files; "
                        "packageVerificationCode 1234. No formal delivery "
                        "archive or release scope is verified."
                    ),
                },
                {"name": "Other", "SPDXID": "SPDXRef-other-package"},
            ],
            "files": files,
            "relationships": [
                {
                    "spdxElementId": "SPDXRef-DOCUMENT",
                    "relationshipType": "DESCRIBES",
                    "relatedSpdxElement": "SPDXRef-root",
                },
                {
                    "spdxElementId": "SPDXRef-root",
                    "relationshipType": "DEPENDS_ON",
                    "relatedSpdxElement": "SPDXRef-cmsis",
                },
                *[
                    {
                        "spdxElementId": "SPDXRef-cmsis",
                        "relationshipType": "CONTAINS",
                        "relatedSpdxElement": item["SPDXID"],
                    }
                    for item in files[:3]
                ],
                {
                    "spdxElementId": "SPDXRef-other-package",
                    "relationshipType": "CONTAINS",
                    "relatedSpdxElement": "SPDXRef-other",
                },
            ],
        }
        evidence = {
            "jqueryCoreSha256": "f" * 64,
            "jqueryCoreSource": "https://github.com/jquery/jquery/blob/3.6.0/dist/jquery.min.js",
            "jqueryLicense": "https://github.com/jquery/jquery/blob/3.6.0/LICENSE.txt",
            "records": [{
                "license": "MIT",
                "sha256": digest,
                "paths": jquery_paths,
            }],
        }

        result = compact_cmsis_directory(document, evidence)
        self.assertEqual(result["removedFileCount"], 3)
        self.assertEqual(result["removedRelationshipCount"], 3)
        self.assertEqual(result["jqueryFileCount"], 2)
        cmsis = next(item for item in document["packages"] if item["name"] == "CMSIS")
        self.assertFalse(cmsis["filesAnalyzed"])
        self.assertNotIn("packageFileName", cmsis)
        self.assertNotIn("packageVerificationCode", cmsis)
        jquery = next(item for item in document["packages"] if item["name"] == "jQuery")
        self.assertEqual(jquery["versionInfo"], "3.6.0")
        self.assertEqual(jquery["licenseConcluded"], "MIT")
        self.assertEqual(jquery["licenseDeclared"], "MIT")
        self.assertEqual(
            [item["fileName"] for item in document["files"]],
            ["./Library/StdDriver/test.c"],
        )
        self.assertTrue(any(
            item["spdxElementId"] == "SPDXRef-root"
            and item["relatedSpdxElement"] == jquery["SPDXID"]
            and item["relationshipType"] == "DEPENDS_ON"
            for item in document["relationships"]
        ))
        ids = {item["SPDXID"] for item in document["packages"] + document["files"]}
        ids.add("SPDXRef-DOCUMENT")
        self.assertTrue(all(
            item[key] in ids
            for item in document["relationships"]
            for key in ("spdxElementId", "relatedSpdxElement")
        ))

    def test_cmsis_compaction_rejects_unverified_jquery_bytes(self):
        document = {
            "documentNamespace": "https://example.test/old",
            "creationInfo": {"comment": "input scope hash"},
            "packages": [
                {"name": "MCU Driver", "SPDXID": "SPDXRef-root"},
                {
                    "name": "CMSIS",
                    "SPDXID": "SPDXRef-cmsis",
                    "filesAnalyzed": True,
                    "packageFileName": "./Library/CMSIS",
                    "packageVerificationCode": {"packageVerificationCodeValue": "1234"},
                    "licenseConcluded": "Apache-2.0",
                    "comment": (
                        "Directory-package candidate for Library/CMSIS: 1 present "
                        "worktree files; packageVerificationCode 1234. No formal "
                        "delivery archive or release scope is verified."
                    ),
                },
            ],
            "files": [{
                "SPDXID": "SPDXRef-jquery",
                "fileName": "./Library/CMSIS/Documentation/html/Core/jquery.js",
                "checksums": checksums("a" * 64),
                "licenseConcluded": "MIT",
            }],
            "relationships": [{
                "spdxElementId": "SPDXRef-cmsis",
                "relationshipType": "CONTAINS",
                "relatedSpdxElement": "SPDXRef-jquery",
            }],
        }
        evidence = {
            "jqueryCoreSha256": "f" * 64,
            "jqueryCoreSource": "https://github.com/jquery/jquery/blob/3.6.0/dist/jquery.min.js",
            "jqueryLicense": "https://github.com/jquery/jquery/blob/3.6.0/LICENSE.txt",
            "records": [{
                "license": "MIT",
                "sha256": "b" * 64,
                "paths": ["Library/CMSIS/Documentation/html/Core/jquery.js"],
            }],
        }
        with self.assertRaisesRegex(ValueError, "SHA-256 does not match evidence"):
            compact_cmsis_directory(document, evidence)

    def test_exact_cyclonedx_root_and_directory_package_conclusions(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            license_text = b"Apache License 2.0"
            (root / "LICENSE").write_bytes(license_text)
            cdx = {
                "metadata": {
                    "component": {
                        "name": "MCU Driver",
                        "version": "V1",
                        "purl": "pkg:generic/nuvoton/mcu-driver@V1",
                        "licenses": [{"license": {"id": "Apache-2.0"}}],
                        "properties": [
                            {"name": "bsp:license-evidence", "value": "LICENSE"},
                            {"name": "bsp:license-evidence-sha256",
                             "value": hashlib.sha256(license_text).hexdigest()},
                        ],
                    }
                },
                "components": [{
                    "name": "M031 Device",
                    "version": "V1",
                    "licenses": [{"license": {"id": "Apache-2.0"}}],
                    "properties": [
                        {"name": "bsp:path", "value": "Library/Device"},
                        {"name": "bsp:component-granularity", "value": "directory"},
                        {"name": "bsp:license-evidence", "value": "LICENSE"},
                        {"name": "bsp:license-evidence-sha256",
                         "value": hashlib.sha256(license_text).hexdigest()},
                    ],
                }],
            }
            document = {
                "documentNamespace": "https://example.test/old",
                "creationInfo": {"comment": "input scope hash"},
                "hasExtractedLicensingInfos": [],
                "packages": [
                    {
                        "name": "MCU Driver",
                        "versionInfo": "V1",
                        "externalRefs": [{
                            "referenceCategory": "PACKAGE-MANAGER",
                            "referenceType": "purl",
                            "referenceLocator": "pkg:generic/nuvoton/mcu-driver@V1",
                        }],
                        "licenseDeclared": "Apache-2.0",
                        "licenseConcluded": "NOASSERTION",
                    },
                    {
                        "name": "M031 Device",
                        "versionInfo": "V1",
                        "packageFileName": "./Library/Device",
                        "licenseDeclared": "Apache-2.0",
                        "licenseConcluded": "NOASSERTION",
                    },
                ],
                "files": [{
                    "SPDXID": "SPDXRef-Device-file",
                    "fileName": "./Library/Device/device.h",
                    "licenseConcluded": "Apache-2.0",
                }],
            }
            original_files = copy.deepcopy(document["files"])
            changed = apply_component_package_conclusions(
                document, cdx, root, "Product"
            )
            self.assertEqual(changed, ["MCU Driver", "M031 Device"])
            self.assertEqual(
                [item["licenseConcluded"] for item in document["packages"]],
                ["Apache-2.0", "Apache-2.0"],
            )
            self.assertEqual(document["files"], original_files)

    def test_ws_fmc_instruction_is_limited_to_eight_hash_matched_bins(self):
        content = b"linked firmware image"
        digest = hashlib.sha256(content).hexdigest()
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            components = []
            files = []
            for index, path in enumerate(FMC_BIN_PATHS):
                target = root / path
                target.parent.mkdir(parents=True, exist_ok=True)
                target.write_bytes(content)
                components.append({
                    "name": "FMC binary",
                    "properties": [
                        {"name": "bsp:path", "value": path},
                        {"name": "bsp:component-granularity", "value": "file"},
                    ],
                    "hashes": [{"alg": "SHA-256", "content": digest}],
                    "licenses": [{"expression": "LicenseRef-Nuvoton-Proprietary"}],
                })
                files.append({
                    "SPDXID": f"SPDXRef-bin-{index}",
                    "fileName": "./" + path,
                    "checksums": checksums(digest),
                    "licenseConcluded": "NOASSERTION",
                    "licenseInfoInFiles": ["NOASSERTION"],
                })
            files.append({
                "SPDXID": "SPDXRef-unrelated",
                "fileName": "./SampleCode/other.bin",
                "checksums": checksums(digest),
                "licenseConcluded": "NOASSERTION",
                "licenseInfoInFiles": ["NOASSERTION"],
            })
            document = {
                "documentNamespace": "https://example.test/old",
                "creationInfo": {"comment": "input scope hash"},
                "files": files,
            }
            changed = apply_ws_fmc_bin_conclusions(
                document, {"components": components}, root
            )
            self.assertEqual(changed, list(FMC_BIN_PATHS))
            for file_entry in document["files"][:8]:
                self.assertEqual(file_entry["licenseConcluded"], "Apache-2.0")
                self.assertEqual(file_entry["licenseInfoInFiles"], ["NOASSERTION"])
                self.assertIn("not a license notice verified", file_entry["licenseComments"])
                self.assertIn("not extended to separately identified runtime", file_entry["licenseComments"])
            self.assertEqual(document["files"][8]["licenseConcluded"], "NOASSERTION")

    def test_test_sample_directory_packages_use_independent_evidence(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            root_license = b"Apache License 2.0"
            freertos_license = b"MIT License"
            (root / "LICENSE").write_bytes(root_license)
            task_header = root / "ThirdParty" / "FreeRTOS" / "Source" / "include" / "task.h"
            task_header.parent.mkdir(parents=True)
            task_header.write_bytes(freertos_license)
            root_sha = hashlib.sha256(root_license).hexdigest()
            freertos_sha = hashlib.sha256(freertos_license).hexdigest()
            cdx = {
                "metadata": {
                    "component": {
                        "name": "MCU Test Sample",
                        "version": "V1",
                        "purl": "pkg:generic/nuvoton/mcu-test-sample@V1",
                        "licenses": [{"license": {"id": "Apache-2.0"}}],
                        "properties": [
                            {"name": "bsp:license-evidence", "value": "LICENSE"},
                            {"name": "bsp:license-evidence-sha256", "value": root_sha},
                        ],
                    }
                },
                "components": [
                    {
                        "name": "M031 SampleCode",
                        "version": "V1",
                        "licenses": [{"license": {"id": "Apache-2.0"}}],
                        "properties": [
                            {"name": "bsp:path", "value": "SampleCode"},
                            {"name": "bsp:component-granularity", "value": "directory"},
                        ],
                    },
                    {
                        "name": "FreeRTOS",
                        "version": "10.4.3",
                        "licenses": [{"license": {"id": "MIT"}}],
                        "properties": [
                            {"name": "bsp:path", "value": "ThirdParty/FreeRTOS"},
                            {"name": "bsp:component-granularity", "value": "directory"},
                            {"name": "bsp:license-evidence",
                             "value": "ThirdParty/FreeRTOS/Source/include/task.h"},
                            {"name": "bsp:license-evidence-sha256", "value": freertos_sha},
                        ],
                    },
                ],
            }
            document = {
                "documentNamespace": "https://example.test/old",
                "creationInfo": {"comment": "input scope hash"},
                "hasExtractedLicensingInfos": [],
                "packages": [
                    {
                        "name": "MCU Test Sample",
                        "versionInfo": "V1",
                        "externalRefs": [{
                            "referenceCategory": "PACKAGE-MANAGER",
                            "referenceType": "purl",
                            "referenceLocator": "pkg:generic/nuvoton/mcu-test-sample@V1",
                        }],
                        "licenseDeclared": "Apache-2.0",
                        "licenseConcluded": "NOASSERTION",
                    },
                    {
                        "name": "M031 SampleCode",
                        "versionInfo": "V1",
                        "packageFileName": "./SampleCode",
                        "licenseDeclared": "Apache-2.0",
                        "licenseConcluded": "NOASSERTION",
                    },
                    {
                        "name": "FreeRTOS",
                        "versionInfo": "10.4.3",
                        "packageFileName": "./ThirdParty/FreeRTOS",
                        "licenseDeclared": "MIT",
                        "licenseConcluded": "NOASSERTION",
                    },
                ],
                "files": [{
                    "SPDXID": "SPDXRef-exception",
                    "fileName": "./SampleCode/special.bin",
                    "licenseConcluded": "NOASSERTION",
                }],
            }
            original_files = copy.deepcopy(document["files"])
            changed = apply_component_package_conclusions(
                document, cdx, root, "TestSample"
            )
            self.assertEqual(
                changed, ["MCU Test Sample", "M031 SampleCode", "FreeRTOS"]
            )
            self.assertEqual(
                [item["licenseConcluded"] for item in document["packages"]],
                ["Apache-2.0", "Apache-2.0", "MIT"],
            )
            self.assertEqual(document["files"], original_files)

    def test_ws_fmc_instruction_rejects_path_hash_mismatch(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            path = FMC_BIN_PATHS[0]
            target = root / path
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(b"actual binary")
            document = {
                "creationInfo": {"comment": "input scope hash"},
                "files": [{
                    "SPDXID": "SPDXRef-bin",
                    "fileName": "./" + path,
                    "checksums": checksums("0" * 64),
                    "licenseConcluded": "NOASSERTION",
                }],
            }
            cdx = {
                "components": [{
                    "properties": [
                        {"name": "bsp:path", "value": path},
                        {"name": "bsp:component-granularity", "value": "file"},
                    ],
                    "hashes": [{"alg": "SHA-256", "content": "0" * 64}],
                    "licenses": [{"expression": "LicenseRef-Nuvoton-Proprietary"}],
                }]
            }
            with self.assertRaisesRegex(ValueError, "SHA-256 mismatch"):
                apply_ws_fmc_bin_conclusions(document, cdx, root)


if __name__ == "__main__":
    unittest.main()
