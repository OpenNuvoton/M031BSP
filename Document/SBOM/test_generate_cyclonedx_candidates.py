import copy
import json
import unittest
from pathlib import Path

import generate_cyclonedx_candidates as sync
import generate_spdx as spdx


ROOT = Path(__file__).resolve().parents[2]
TIMESTAMP = "2026-01-01T00:00:00Z"


class CycloneDxCandidateTest(unittest.TestCase):
    def test_all_components_and_licenses_are_synchronized(self):
        for (source_name, spdx_name), _ in sync.PAIRS:
            with self.subTest(source=source_name):
                source_bytes = (ROOT / source_name).read_bytes()
                spdx_bytes = (ROOT / spdx_name).read_bytes()
                source = json.loads(source_bytes)
                doc = json.loads(spdx_bytes)
                result = sync.build(source_name, source_bytes, spdx_name, spdx_bytes, TIMESTAMP)
                self.assertNotIn("signature", result)
                self.assertIn("signature", source)
                self.assertNotEqual(source["serialNumber"], result["serialNumber"])
                metadata_props = {p["name"]: p["value"] for p in result["metadata"]["properties"]}
                self.assertNotIn("bsp:signature-purpose", metadata_props)
                self.assertEqual(metadata_props[sync.PREFIX + "signed-source-signature-purpose"],
                                 "Internal test only; not an approved release signing identity.")
                self.assertEqual(metadata_props[sync.PREFIX + "status"],
                                 "unsigned-review-candidate-not-release-approved")
                originals = [source["metadata"]["component"], *source["components"]]
                candidates = [result["metadata"]["component"], *result["components"]]
                elements = {x["SPDXID"]: x for x in doc["packages"] + doc.get("files", [])}
                runtime_count = 7 if source_name == spdx.PAIRS[1][0] else 0
                self.assertEqual(len(candidates), len(originals) + runtime_count)
                links = [r for r in doc["relationships"] if r["relationshipType"] == "STATIC_LINK"]
                component_by_id = {spdx.component_id(c): c for c in originals}
                extra_edges = {(component_by_id[r["spdxElementId"]]["bom-ref"], r["relatedSpdxElement"])
                               for r in links}
                source_edges = {(d["ref"], target) for d in source["dependencies"]
                                for target in d.get("dependsOn", [])}
                candidate_edges = {(d["ref"], target) for d in result["dependencies"]
                                   for target in d.get("dependsOn", [])}
                self.assertEqual(candidate_edges, source_edges | extra_edges)
                self.assertEqual(len(extra_edges), 20 if runtime_count else 0)
                for relation in links:
                    component = next(c for c in candidates
                                     if c["bom-ref"] == component_by_id[relation["spdxElementId"]]["bom-ref"])
                    properties = [json.loads(p["value"]) for p in component["properties"]
                                  if p["name"] == sync.PREFIX + "static-link"]
                    self.assertIn({"target": relation["relatedSpdxElement"], "comment": relation["comment"]},
                                  properties)
                for original, candidate in zip(originals, candidates):
                    item = elements[spdx.component_id(original)]
                    if original["type"] == "file":
                        self.assertEqual(item["fileName"], original["name"])
                    else:
                        self.assertEqual(item["name"], original["name"])
                        if "version" in original:
                            self.assertEqual(item["versionInfo"], original["version"])
                        paths = [p["value"] for p in original.get("properties", [])
                                 if p["name"] == "bsp:path"]
                        if "packageFileName" in item:
                            self.assertEqual(item["packageFileName"], paths[0])
                    for checksum in spdx.checksums(original):
                        if "checksums" in item:
                            self.assertIn(checksum, item["checksums"])
                    props = {p["name"]: p["value"] for p in candidate["properties"]
                             if p["name"].startswith(sync.PREFIX)}
                    self.assertEqual(props[sync.PREFIX + "license-concluded"], item["licenseConcluded"])
                    if "downloadLocation" in item:
                        self.assertEqual(props[sync.PREFIX + "download-location"], item["downloadLocation"])
                    if item["copyrightText"] != "NOASSERTION":
                        self.assertEqual(candidate["copyright"], item["copyrightText"])
                        self.assertEqual(props[sync.PREFIX + "copyright-text"], item["copyrightText"])
                    for field, key in (("licenseDeclared", "license-declared"),
                                       ("licenseComments", "license-comments")):
                        if field in item:
                            self.assertEqual(props[sync.PREFIX + key], item[field])
                    if "licenseInfoInFiles" in item:
                        self.assertEqual(json.loads(props[sync.PREFIX + "license-info-in-files"]),
                                         item["licenseInfoInFiles"])
                    restored = copy.deepcopy(candidate)
                    if item["copyrightText"] != "NOASSERTION" and "copyright" not in original:
                        del restored["copyright"]
                    if "licenseComments" in item:
                        self.assertIn(item["licenseComments"], candidate["description"])
                        if "description" in original:
                            restored["description"] = original["description"]
                        else:
                            del restored["description"]
                    if item.get("licenseDeclared", "NOASSERTION") != "NOASSERTION":
                        entry = candidate["licenses"][0]
                        declared = entry if "expression" in entry else entry["license"]
                        if "expression" in entry and item["licenseConcluded"] != "NOASSERTION":
                            self.assertEqual(declared["acknowledgement"], "concluded")
                            self.assertEqual(len(candidate["licenses"]), 1)
                        else:
                            self.assertEqual(declared["acknowledgement"], "declared")
                        if "license" in entry and item["licenseConcluded"] != "NOASSERTION":
                            self.assertEqual(candidate["licenses"][1], {"license": {
                                "id": item["licenseConcluded"], "acknowledgement": "concluded"}})
                        restored["licenses"] = copy.deepcopy(original["licenses"])
                    restored["properties"] = [p for p in restored["properties"]
                                              if not p["name"].startswith(sync.PREFIX)]
                    if not restored["properties"] and "properties" not in original:
                        del restored["properties"]
                    pending = sync.PREFIX + "unresolved-cyclonedx-license-candidate"
                    if pending in props:
                        if original.get("name") == spdx.DFU_CAT_PATH:
                            self.assertEqual(candidate["licenses"], [{"license": {
                                "name": "Nuvoton Software License Agreement", "acknowledgement": "concluded",
                            }}])
                            current = {p["name"]: p["value"] for p in candidate["properties"]}
                            self.assertEqual(current["bsp:license-status"], "concluded-from-same-hash-nuc126-spdx")
                            self.assertEqual(props[sync.PREFIX + "signed-source-license-status"], "unresolved")
                            self.assertEqual(props[sync.PREFIX + "signed-source-license-name"],
                                             "Microsoft Software License Terms")
                            restored["properties"] = copy.deepcopy(original["properties"])
                        else:
                            self.assertNotIn("licenses", candidate)
                        restored["licenses"] = json.loads(props[pending])
                    if original.get("name") == spdx.DFU_INF_PATH:
                        evidence = restored["evidence"].pop("licenses")
                        self.assertEqual(evidence[0]["license"]["text"]["content"],
                                         spdx.DFU_INF_LICENSE_NOTICE)
                    if original.get("name") in spdx.FMC_IAP_PATHS:
                        evidence = restored["evidence"].pop("licenses")
                        self.assertEqual(evidence, [{"license": {"id": "Apache-2.0"}}])
                    self.assertEqual(restored, original)
                expected_edges = {(spdx.component_id(next(c for c in originals if c["bom-ref"] == d["ref"])),
                                   spdx.component_id(next(c for c in originals if c["bom-ref"] == target)))
                                  for d in source["dependencies"] for target in d.get("dependsOn", [])}
                actual_edges = {(r["spdxElementId"], r["relatedSpdxElement"])
                                for r in doc["relationships"] if r["relationshipType"] == "DEPENDS_ON"}
                self.assertEqual(expected_edges, actual_edges)

    def test_changed_spdx_and_unsigned_source_are_rejected(self):
        (source_name, spdx_name), _ = sync.PAIRS[1]
        source = (ROOT / source_name).read_bytes()
        document = json.loads((ROOT / spdx_name).read_text(encoding="utf-8"))
        document["files"][0]["licenseConcluded"] = "MIT"
        with self.assertRaisesRegex(ValueError, "does not match"):
            sync.build(source_name, source, spdx_name, json.dumps(document).encode(), TIMESTAMP)
        document = (ROOT / spdx_name).read_bytes()
        unsigned = json.loads(source)
        del unsigned["signature"]
        with self.assertRaisesRegex(ValueError, "Expected signed source"):
            sync.build(source_name, json.dumps(unsigned).encode(), spdx_name, document, TIMESTAMP)


if __name__ == "__main__":
    unittest.main()
