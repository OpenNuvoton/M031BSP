import hashlib
import importlib.util
import json
import unittest
from pathlib import Path


HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
spec = importlib.util.spec_from_file_location("generate_spdx", HERE / "generate_spdx.py")
converter = importlib.util.module_from_spec(spec)
spec.loader.exec_module(converter)


class SpdxConversionTest(unittest.TestCase):
    def test_components_and_relationships_are_preserved(self):
        for source_name, output_name in converter.PAIRS:
            with self.subTest(source=source_name):
                source = json.loads((ROOT / source_name).read_text(encoding="utf-8-sig"))
                output = json.loads((ROOT / output_name).read_text(encoding="utf-8"))
                components = [source["metadata"]["component"], *source["components"]]
                elements = {item["SPDXID"]: item for item in output["packages"] + output.get("files", [])}
                self.assertEqual(len(elements), len(components))
                for component in components:
                    item = elements[converter.component_id(component)]
                    prefix = "Original CycloneDX component (JSON): "
                    self.assertTrue(item["comment"].startswith(prefix))
                    self.assertEqual(json.loads(item["comment"][len(prefix):]), component)
                expected = {
                    (converter.component_id(next(c for c in components if c["bom-ref"] == d["ref"])),
                     converter.component_id(next(c for c in components if c["bom-ref"] == target)))
                    for d in source["dependencies"] for target in d.get("dependsOn", [])
                }
                actual = {(r["spdxElementId"], r["relatedSpdxElement"])
                          for r in output["relationships"] if r["relationshipType"] == "DEPENDS_ON"}
                self.assertEqual(expected, actual)

    def test_exact_artifacts_and_unresolved_licenses(self):
        source = json.loads((ROOT / converter.PAIRS[1][0]).read_text(encoding="utf-8-sig"))
        output = json.loads((ROOT / converter.PAIRS[1][1]).read_text(encoding="utf-8"))
        elements = {item["SPDXID"]: item for item in output["packages"] + output["files"]}
        database = json.loads((HERE / "evidence" / "binary-license-database.json").read_text(encoding="utf-8-sig"))
        by_ref = {c["bom-ref"]: c for c in source["components"]}
        self.assertEqual(len(database["records"]), 45)
        unresolved = 0
        proposed_windows_licenses = 0
        aggregated_vcom = 0
        associated_hid = 0
        for record in database["records"]:
            actual = hashlib.sha256((ROOT / record["path"]).read_bytes()).hexdigest()
            self.assertEqual(actual, record["sha256"])
            if record["status"] == "unresolved":
                unresolved += 1
            if record.get("proposedLicenseName") == "Microsoft Software License Terms":
                proposed_windows_licenses += 1
            if record.get("sbomRepresentation") == "directory-aggregate":
                aggregated_vcom += 1
                self.assertIn("/USBD_VCOM_", record["path"])
                self.assertTrue(record["path"].lower().endswith((".inf", ".cat")))
                self.assertNotIn(record["componentRef"], by_ref)
                self.assertEqual(record["sbomAggregateRef"], "m031bsp:test-sample-component:samplecode")
                self.assertIn(record["sbomAggregateRef"], by_ref)
                self.assertEqual(record["status"], "unresolved")
                self.assertEqual(record["license"], "NOASSERTION")
                self.assertIn("LIC-01", record["blockerIds"])
                entry = next(e for e in database["entries"] if e["path"] == record["path"])
                self.assertEqual(entry["sbomRepresentation"], record["sbomRepresentation"])
                self.assertEqual(entry["sbomAggregateRef"], record["sbomAggregateRef"])
                if record["path"].lower().endswith(".inf"):
                    self.assertEqual(entry["sourceGitBlobSha256"], record["sourceGitBlobSha256"])
                    self.assertEqual(entry["artifactHashBasis"], record["artifactHashBasis"])
                continue
            if record.get("sbomRepresentation") == "tool-associated":
                associated_hid += 1
                tool_name = record["path"].split("/")[1]
                tool = next(c for c in source["components"] if c.get("name") == tool_name)
                self.assertIn(tool_name, ("HIDCtrlTransferTest", "HIDTransferTest"))
                self.assertTrue(record["path"].lower().endswith(".lib"))
                self.assertNotIn(record["componentRef"], by_ref)
                self.assertEqual(record["sbomAggregateRef"], tool["bom-ref"])
                self.assertEqual(record["status"], "unresolved")
                self.assertEqual(record["license"], "NOASSERTION")
                self.assertIn("LIC-02", record["blockerIds"])
                entry = next(e for e in database["entries"] if e["path"] == record["path"])
                self.assertEqual(entry["sbomRepresentation"], record["sbomRepresentation"])
                self.assertEqual(entry["sbomAggregateRef"], record["sbomAggregateRef"])
                continue
            component = by_ref[record["componentRef"]]
            item = elements[converter.component_id(component)]
            self.assertIn({"algorithm": "SHA256", "checksumValue": actual}, item["checksums"])
            if record["status"] == "unresolved":
                self.assertEqual(item.get("licenseConcluded"), "NOASSERTION")
                if "FMC_IAP" in record["path"]:
                    self.assertEqual(component.get("licenses"),
                                     [{"expression": "LicenseRef-Nuvoton-Proprietary"}])
                    self.assertIn('"value":"Nuvoton Proprietary"', item["comment"])
                    self.assertEqual(record["proposedLicenseName"], "Nuvoton Proprietary")
                    self.assertNotIn("LicenseRef-Unresolved-Pending-Evidence", item["comment"])
                    self.assertIn('"bsp:license-status","value":"unresolved"', item["comment"])
                else:
                    if record["path"].lower().endswith((".inf", ".cat")):
                        self.assertEqual(record["proposedLicenseName"], "Microsoft Software License Terms")
                        self.assertEqual(record["license"], "NOASSERTION")
                        self.assertEqual(component.get("licenses"),
                                         [{"expression": "LicenseRef-Microsoft-Software-License-Terms"}])
                        self.assertIn('"value":"Microsoft Software License Terms"', item["comment"])
                        self.assertIn('"bsp:license-status","value":"unresolved"', item["comment"])
                        entry = next(e for e in database["entries"] if e["path"] == record["path"])
                        self.assertEqual(entry["proposedLicenseName"], record["proposedLicenseName"])
                        self.assertEqual(entry["proposedLicenseBasis"], record["proposedLicenseBasis"])
                    else:
                        self.assertIn("LicenseRef-Unresolved-Pending-Evidence", item["comment"])
        self.assertEqual(unresolved, 25)
        self.assertEqual(proposed_windows_licenses, 12)
        self.assertEqual(aggregated_vcom, 10)
        self.assertEqual(associated_hid, 5)
        for item in output["files"]:
            actual = hashlib.sha1((ROOT / item["fileName"]).read_bytes()).hexdigest()
            self.assertIn({"algorithm": "SHA1", "checksumValue": actual}, item["checksums"])

    def test_unresolved_and_proprietary_license_refs_are_not_invented(self):
        for expression in ("LicenseRef-Unresolved-Pending-Evidence",
                           "LicenseRef-Microsoft-Software-License-Terms"):
            self.assertEqual(converter.license_expression({"licenses": [{"expression": expression}]}),
                             "NOASSERTION")
        self.assertEqual(converter.license_expression({"licenses": [{"license": {"id": "MIT"}}]}), "MIT")


if __name__ == "__main__":
    unittest.main()
