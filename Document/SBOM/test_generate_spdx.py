import hashlib
import importlib.util
import json
import unittest
from pathlib import Path
from unittest.mock import patch


HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
spec = importlib.util.spec_from_file_location("generate_spdx", HERE / "generate_spdx.py")
converter = importlib.util.module_from_spec(spec)
spec.loader.exec_module(converter)


class SpdxConversionTest(unittest.TestCase):
    def test_verified_package_locations_and_copyrights(self):
        source, entries = converter.package_source_evidence()
        self.assertEqual(len(entries), 25)
        seen = 0
        for source_name, output_name in converter.PAIRS:
            document = json.loads((ROOT / output_name).read_text(encoding="utf-8"))
            for package in document["packages"]:
                path = next((p for p in entries if entries[p]["name"] == package["name"]
                             and package["downloadLocation"].endswith(
                                 "#" + converter.quote(p, safe="/"))), None)
                if path:
                    seen += 1
                    self.assertIn(source["commit"], package["downloadLocation"])
                    if "copyrightText" in entries[path]:
                        self.assertEqual(package["copyrightText"], entries[path]["copyrightText"])
                elif package["name"] in ("MCU Driver", "MCU Test Sample"):
                    self.assertEqual(package["downloadLocation"], "NOASSERTION")
        self.assertEqual(seen, 25)

    def test_std_driver_license_conclusion_is_bound_to_files(self):
        document = json.loads((ROOT / converter.PAIRS[0][1]).read_text(encoding="utf-8"))
        item = next(p for p in document["packages"] if p["name"] == "M031 StdDriver")
        self.assertEqual(item["licenseDeclared"], "Apache-2.0")
        self.assertEqual(item["licenseConcluded"], "Apache-2.0")
        self.assertEqual(item["copyrightText"], converter.std_driver_copyright())
        with patch.object(converter, "STDDRIVER_CONTENT_SHA256", "0" * 64):
            with self.assertRaisesRegex(ValueError, "licensing evidence has changed"):
                converter.std_driver_copyright()

    def test_components_and_relationships_are_preserved(self):
        for source_name, output_name in converter.PAIRS:
            with self.subTest(source=source_name):
                source = json.loads((ROOT / source_name).read_text(encoding="utf-8-sig"))
                output = json.loads((ROOT / output_name).read_text(encoding="utf-8"))
                components = [source["metadata"]["component"], *source["components"]]
                elements = {item["SPDXID"]: item for item in output["packages"] + output.get("files", [])}
                runtime_count = 7 if source_name == converter.PAIRS[1][0] else 0
                self.assertEqual(len(elements), len(components) + runtime_count)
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

    def test_fmc_runtime_links_are_evidenced_and_file_licenses_unchanged(self):
        source = json.loads((ROOT / converter.PAIRS[1][0]).read_text(encoding="utf-8-sig"))
        output = json.loads((ROOT / converter.PAIRS[1][1]).read_text(encoding="utf-8"))
        files = {c["name"]: c for c in source["components"] if c.get("name") in converter.FMC_IAP_PATHS}
        evidence = converter.runtime_evidence()
        links = [r for r in output["relationships"] if r["relationshipType"] == "STATIC_LINK"]
        expected = set()
        elements = {x["SPDXID"]: x for x in output["packages"] + output["files"]}
        for path, component in files.items():
            build = evidence["builds"][converter.runtime_build_key(path)]
            item = elements[converter.component_id(component)]
            self.assertEqual(item["licenseConcluded"], "NOASSERTION")
            self.assertEqual(item["licenseInfoInFiles"], ["NOASSERTION"])
            for key in build["runtimes"]:
                expected.add((converter.component_id(component), converter.runtime_id(key)))
                relation = next(r for r in links if r["spdxElementId"] == converter.component_id(component)
                                and r["relatedSpdxElement"] == converter.runtime_id(key))
                self.assertEqual(relation["comment"], converter.runtime_link_comment(
                    evidence, build, evidence["runtimes"][key]))
                self.assertIn(build["mapSha256"], relation["comment"])
                if "/IAR/" in path:
                    self.assertIn("subsequent relink", relation["comment"])
        self.assertEqual(len(files), 8)
        self.assertEqual(len(links), 20)
        self.assertEqual({(r["spdxElementId"], r["relatedSpdxElement"]) for r in links}, expected)
        for key in evidence["runtimes"]:
            package = elements[converter.runtime_id(key)]
            self.assertEqual(package["licenseConcluded"], "NOASSERTION")
            self.assertEqual(package["licenseDeclared"], "NOASSERTION")
            self.assertNotIn("checksums", package)
            for url in evidence["runtimes"][key]["references"]:
                self.assertIn(url, package["licenseComments"])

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
                self.assertEqual(item.get("licenseConcluded"),
                                 converter.NUVPOS_LICENSE_REF if record["path"] == converter.DFU_CAT_PATH
                                 else "NOASSERTION")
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

    def test_nuvpos_license_is_limited_to_the_hash_bound_artifact(self):
        source = json.loads((ROOT / converter.PAIRS[1][0]).read_text(encoding="utf-8-sig"))
        output = json.loads((ROOT / converter.PAIRS[1][1]).read_text(encoding="utf-8"))
        component = next(c for c in source["components"]
                         if any(p.get("name") == "bsp:path" and p.get("value") == converter.NUVPOS_PATH
                                for p in c.get("properties", [])))
        package = next(p for p in output["packages"] if p["SPDXID"] == converter.component_id(component))
        self.assertEqual(package["licenseDeclared"], converter.NUVPOS_LICENSE_REF)
        self.assertEqual(package["licenseConcluded"], converter.NUVPOS_LICENSE_REF)
        self.assertIn("separate third-party terms", package["licenseComments"])
        evidence = next(x for x in output["hasExtractedLicensingInfos"]
                        if x["licenseId"] == converter.NUVPOS_LICENSE_REF)
        self.assertEqual(evidence["extractedText"], converter.NUVPOS_LICENSE_PATH.read_bytes().decode("utf-8-sig"))
        other = {"licenses": component["licenses"],
                 "properties": [{"name": "bsp:path", "value": "another.exe"}],
                 "hashes": component["hashes"]}
        self.assertEqual(converter.license_expression(other), "NOASSERTION")
        altered = dict(component, hashes=[{"alg": "SHA-256", "content": "0" * 64}])
        with self.assertRaises(ValueError):
            converter.license_expression(altered)

    def test_fmc_labels_are_preserved_without_claiming_a_concluded_license(self):
        source = json.loads((ROOT / converter.PAIRS[1][0]).read_text(encoding="utf-8-sig"))
        output = json.loads((ROOT / converter.PAIRS[1][1]).read_text(encoding="utf-8"))
        files = {item["fileName"]: item for item in output["files"]}
        self.assertEqual(set(files).intersection(converter.FMC_IAP_PATHS), converter.FMC_IAP_PATHS)
        self.assertEqual(set(converter.FMC_IAP_SHA256), converter.FMC_IAP_PATHS)
        self.assertEqual(sum("/KEIL/" in path for path in converter.FMC_IAP_PATHS), 2)
        for path in converter.FMC_IAP_PATHS:
            item = files[path]
            self.assertEqual(item["licenseInfoInFiles"], ["NOASSERTION"])
            self.assertEqual(item["licenseConcluded"], "NOASSERTION")
            self.assertIn("LicenseRef-Nuvoton-Proprietary", item["licenseComments"])
            self.assertIn("not a concluded license", item["licenseComments"])
            self.assertIn("may be delivered with the BSP", item["licenseComments"])
            self.assertIn("does not specify a license", item["licenseComments"])
            self.assertIn("Nuvoton ownership", item["licenseComments"])
            self.assertIn("not a complete license conclusion", item["licenseComments"])
            self.assertIn(converter.BSP_README_SHA256, item["licenseComments"])
            self.assertEqual("the company purchased an IAR license" in item["licenseComments"],
                             "/IAR/" in path)
            self.assertEqual("Nuvoton purchased a Keil license" in item["licenseComments"],
                             "/KEIL/" in path)
        for path in set(files) - converter.FMC_IAP_PATHS - converter.DFU_PATHS:
            self.assertNotIn("licenseComments", files[path])
        component = next(c for c in source["components"] if c.get("name") in converter.FMC_IAP_PATHS)
        altered = dict(component, licenses=[{"expression": "MIT"}])
        with self.assertRaises(ValueError):
            converter.make_file(altered)
        with patch.object(converter, "artifact_checksums",
                          return_value=([{"algorithm": "SHA256", "checksumValue": "0" * 64}], "0" * 40)):
            with self.assertRaisesRegex(ValueError, "Unexpected FMC IAP SHA-256"):
                converter.make_file(component)
        self.assertNotIn("LicenseRef-Nuvoton-Proprietary",
                         {item["licenseId"] for item in output.get("hasExtractedLicensingInfos", [])})

    def test_driver_and_installer_labels_preserve_evidence_status(self):
        source = json.loads((ROOT / converter.PAIRS[1][0]).read_text(encoding="utf-8-sig"))
        output = json.loads((ROOT / converter.PAIRS[1][1]).read_text(encoding="utf-8"))
        components = {p["value"]: c for c in source["components"]
                      for p in c.get("properties", []) if p.get("name") == "bsp:path"}
        items = {item["SPDXID"]: item for item in output["packages"] + output["files"]}
        for path in converter.COINSTALLER_PATHS | converter.NUVPOS_INSTALLER_PATHS:
            component = components[path]
            item = items[converter.component_id(component)]
            expected = (converter.MICROSOFT_REF if path in converter.COINSTALLER_PATHS
                        else converter.NUVPOS_LICENSE_REF)
            self.assertEqual(item["licenseDeclared"], expected)
            self.assertEqual(item["licenseConcluded"],
                             expected if path in converter.COINSTALLER_PATHS else "NOASSERTION")
            self.assertIn(component["licenses"][0]["expression"], item["licenseComments"])
            if path in converter.COINSTALLER_PATHS:
                self.assertIn("byte-identical x86 file", item["licenseComments"])
                self.assertIn("does not determine whether redistribution requirements", item["licenseComments"])
                altered_hash = dict(component, hashes=[{"alg": "SHA-256", "content": "0" * 64}])
                with self.assertRaises(ValueError):
                    converter.make_package(altered_hash)
            else:
                self.assertIn("byte-identical installer", item["licenseComments"])
                self.assertIn("author authorized this installer", item["licenseComments"])
                self.assertIn("without an additional notice", item["licenseComments"])
                self.assertIn("not been independently verified", item["licenseComments"])
                altered_hash = dict(component, hashes=[{"alg": "SHA-256", "content": "0" * 64}])
                with self.assertRaisesRegex(ValueError, "Unexpected NuvPos58 SHA-256"):
                    converter.license_expression(altered_hash)
            altered = dict(component, licenses=[{"expression": "MIT"}])
            with self.assertRaises(ValueError):
                converter.make_package(altered)
        for path in converter.DFU_PATHS:
            component = components[path]
            item = items[converter.component_id(component)]
            expected = [converter.DFU_INF_LICENSE_REF] if path == converter.DFU_INF_PATH else ["NOASSERTION"]
            self.assertEqual(item["licenseInfoInFiles"], expected)
            self.assertEqual(item["licenseConcluded"], converter.NUVPOS_LICENSE_REF
                             if path == converter.DFU_CAT_PATH else "NOASSERTION")
            self.assertIn(converter.MICROSOFT_REF, item["licenseComments"])
            self.assertIn("candidate", item["licenseComments"])
            self.assertIn("unresolved", item["licenseComments"])
            if path == converter.DFU_CAT_PATH:
                self.assertIn("CatalogFile directive", item["licenseComments"])
                self.assertIn("valid Nuvoton", item["licenseComments"])
                self.assertIn("generated with Zadig", item["licenseComments"])
                self.assertIn("sent to CS00 for signing", item["licenseComments"])
                self.assertIn("catalog is not the INF", item["licenseComments"])
                self.assertIn("owned by Nuvoton", item["licenseComments"])
                self.assertIn("delivered to customers", item["licenseComments"])
                self.assertIn("applicable license", item["licenseComments"])
                self.assertIn("distribution statement is available to cite", item["licenseComments"])
                self.assertIn("root README.md declares Apache-2.0", item["licenseComments"])
                self.assertIn(converter.BSP_README_SHA256, item["licenseComments"])
                self.assertIn("M2354BSP, M460BSP and NUC1262BSP", item["licenseComments"])
                self.assertIn("LicenseRef-Nuvoton-Software-License-Agreement", item["licenseComments"])
                self.assertIn("user directed applying the same-file NUC126 SPDX conclusion",
                              item["licenseComments"])
                self.assertIn("not as text found inside the CAT", item["licenseComments"])
                self.assertIn(converter.DFU_CAT_NUC126_URL, item["licenseComments"])
                self.assertIn("precise applicable agreement edition", item["licenseComments"])
                info = next(x for x in output["hasExtractedLicensingInfos"]
                            if x["licenseId"] == converter.NUVPOS_LICENSE_REF)
                self.assertIn(converter.DFU_CAT_NUC126_URL, info["seeAlsos"])
                self.assertEqual(converter.digest(info["extractedText"].replace("\r\n", "\n").rstrip("\n").encode("utf-8")),
                                 converter.DFU_CAT_NUC126_TEXT_SHA256)
                with patch.object(converter, "DFU_CAT_NUC126_TEXT_SHA256", "0" * 64):
                    with self.assertRaisesRegex(ValueError, "does not match the NUC126 SPDX"):
                        converter.convert(converter.PAIRS[1][0], (ROOT / converter.PAIRS[1][0]).read_bytes(),
                                          output["creationInfo"]["created"])
                with patch.object(converter, "DFU_CAT_EVIDENCE_SHA256", "0" * 64):
                    with self.assertRaisesRegex(ValueError, "NUC126 DFU CAT evidence has changed"):
                        converter.make_file(component)
                with patch.object(converter, "artifact_checksums",
                                  return_value=([{"algorithm": "SHA256", "checksumValue": "0" * 64}],
                                                "0" * 40)):
                    with self.assertRaisesRegex(ValueError, "Unexpected DFU CAT SHA-256"):
                        converter.make_file(component)
                with patch.object(converter, "BSP_README_SHA256", "0" * 64):
                    with self.assertRaisesRegex(ValueError, "README license evidence has changed"):
                        converter.make_file(component)
            altered = dict(component, licenses=[{"expression": "MIT"}])
            with self.assertRaises(ValueError):
                converter.make_file(altered)

    def test_microsoft_terms_are_limited_to_hash_bound_coinstallers(self):
        source = json.loads((ROOT / converter.PAIRS[1][0]).read_text(encoding="utf-8-sig"))
        output = json.loads((ROOT / converter.PAIRS[1][1]).read_text(encoding="utf-8"))
        info = next(x for x in output["hasExtractedLicensingInfos"]
                    if x["licenseId"] == converter.MICROSOFT_REF)
        self.assertEqual(info["extractedText"], converter.MICROSOFT_LICENSE_NOTICE)
        self.assertIn("not the complete terms", info["comment"])
        components = {p["value"]: c for c in source["components"]
                      for p in c.get("properties", []) if p.get("name") == "bsp:path"}
        self.assertEqual(set(converter.COINSTALLER_SHA256), converter.COINSTALLER_PATHS)
        component = components[next(iter(converter.COINSTALLER_PATHS))]
        unrelated = dict(component, properties=[{"name": "bsp:path", "value": "other.dll"}])
        self.assertEqual(converter.license_expression(unrelated), "NOASSERTION")

    def test_dfu_inf_notice_is_exact_and_version_unspecified(self):
        output = json.loads((ROOT / converter.PAIRS[1][1]).read_text(encoding="utf-8"))
        info = next(x for x in output["hasExtractedLicensingInfos"]
                    if x["licenseId"] == converter.DFU_INF_LICENSE_REF)
        actual_lines = (ROOT / converter.DFU_INF_PATH).read_text(encoding="utf-16").splitlines()
        self.assertEqual(info["extractedText"], actual_lines[0].lstrip("\ufeff"))
        self.assertEqual(info["extractedText"], converter.DFU_INF_LICENSE_NOTICE)
        self.assertIn("version unspecified", info["name"])
        self.assertIn("does not specify", info["comment"])

    def test_evidence_database_hash_matches_cyclonedx_references(self):
        source = json.loads((ROOT / converter.PAIRS[1][0]).read_text(encoding="utf-8-sig"))
        database_hash = hashlib.sha256((HERE / "evidence" / "binary-license-database.json").read_bytes()).hexdigest()

        def verify_references(value):
            if isinstance(value, list):
                return sum(verify_references(item) for item in value)
            if not isinstance(value, dict):
                return 0
            props = {p["name"]: p["value"] for p in value.get("properties", [])}
            found = props.get("bsp:license-evidence") == "Document/SBOM/evidence/binary-license-database.json"
            if found:
                self.assertEqual(props.get("bsp:license-evidence-sha256"), database_hash)
            return int(found) + sum(verify_references(item) for item in value.values())

        self.assertGreaterEqual(verify_references(source), 8)
        fmc_components = [c for c in source["components"]
                          if c["type"] == "file" and "/FMC_IAP/" in c["name"]]
        self.assertEqual(len(fmc_components), 8)
        for component in fmc_components:
            self.assertEqual(verify_references(component), 1)


if __name__ == "__main__":
    unittest.main()
