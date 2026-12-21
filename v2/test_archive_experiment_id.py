import json,tempfile,unittest
from pathlib import Path
from archive import artifact_experiment_id
class ExperimentIndexTests(unittest.TestCase):
    def test_multiple_upstream_plans(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d);(p/'normalization').mkdir();(p/'replay').mkdir()
            (p/'normalization'/'resolved-plan.json').write_text(json.dumps({'experiment_id':'V2-P1-06-C3-A'}))
            (p/'replay'/'resolved-plan.json').write_text(json.dumps({'request':{'experiment_id':'V2-P1-06-C3-B-B-R'}}))
            self.assertEqual(artifact_experiment_id(p,[{'name':'V2-P1-06-C3-B-B-R reliable replay'}]),'V2-P1-06-C3-B-B-R')
    def test_subarm_and_missing(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d);run=[{'name':'V2-P1-06-C3-D candidate'}]
            self.assertEqual(artifact_experiment_id(p,run),'V2-P1-06-C3-D')
            (p/'qualification.json').write_text(json.dumps({'experiment_id':'V2-P1-06-C3-D2'}))
            self.assertEqual(artifact_experiment_id(p,run),'V2-P1-06-C3-D2')
    def test_unrelated_ambiguity(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d);(p/'qualification.json').write_text(json.dumps({'experiment_id':'V2-P1-06-C3-D2'}))
            self.assertEqual(artifact_experiment_id(p,[{'name':'generic'}]),'V2-P1-06-C3-D2')
            (p/'resolved-plan.json').write_text(json.dumps({'experiment_id':'V2-P1-06-C3-A'}))
            self.assertIsNone(artifact_experiment_id(p,[{'name':'generic'}]))
