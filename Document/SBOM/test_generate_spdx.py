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
        for record in database["records"]:
            component = by_ref[record["componentRef"]]
            item = elements[converter.component_id(component)]
            actual = hashlib.sha256((ROOT / record["path"]).read_bytes()).hexdigest()
            self.assertEqual(actual, record["sha256"])
            self.assertIn({"algorithm": "SHA256", "checksumValue": actual}, item["checksums"])
            if record["status"] == "unresolved":
                unresolved += 1
                self.assertEqual(item.get("licenseConcluded"), "NOASSERTION")
                if "FMC_IAP" in record["path"]:
                    self.assertEqual(component.get("licenses"),
                                     [{"expression": "LicenseRef-Nuvoton-Proprietary"}])
                    self.assertIn('"value":"Nuvoton Proprietary"', item["comment"])
                    self.assertEqual(record["proposedLicenseName"], "Nuvoton Proprietary")
                    self.assertNotIn("LicenseRef-Unresolved-Pending-Evidence", item["comment"])
                    self.assertIn('"bsp:license-status","value":"unresolved"', item["comment"])
                else:
                    self.assertIn("LicenseRef-Unresolved-Pending-Evidence", item["comment"])
        self.assertEqual(unresolved, 25)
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
