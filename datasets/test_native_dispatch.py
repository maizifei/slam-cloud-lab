"""Exercise all five reviewed native routes without running ROS."""
import copy
import unittest

from datasets import native_dispatch as nd


def row(adapter, r):
    return dict(r, adapter=adapter)


def env(r):
    return {v: str(r[k]) for k, v in nd.FIELDS.items()}


def plan(rows):
    return {"native_matrix": {"include": rows}, "native_count": len(rows),
            "promotion": False, "generic_execution": False}


class NativeDispatchTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rows = [row(adapter, r) for adapter in nd.ADAPTERS
                    for r in nd.original_plan(adapter)["cases"]]

    def test_all_five_original_routes(self):
        self.assertEqual(len(self.rows), 5)
        for r in self.rows:
            self.assertEqual(nd.selected_row(plan([r]), env(r)), r)
            self.assertEqual(nd.selected_row(plan(self.rows), env(r)), r)

    def test_selected_subset_only(self):
        a, b = self.rows[:2]
        with self.assertRaises(ValueError):
            nd.selected_row(plan([a]), env(b))
        with self.assertRaises(ValueError):
            nd.selected_row(plan([]), env(a))
        with self.assertRaises(ValueError):
            nd.selected_row(plan([a, a]), env(a))

    def test_matrix_must_match_original_route(self):
        for r in self.rows:
            for field, replacement in (("key", "bad"), ("snapshot", "bad"), ("hz", 99),
                                       ("transport", "bad"), ("kind", "bad"), ("id", "bad")):
                changed = dict(r, **{field: replacement})
                with self.assertRaises(ValueError):
                    nd.selected_row(plan([changed]), env(changed))
            wrong = dict(r, adapter="runtime_extension" if r["adapter"] == "runtime_native" else "runtime_native")
            with self.assertRaises(ValueError):
                nd.selected_row(plan([wrong]), env(wrong))

    def test_environment_and_policy_rechecked(self):
        r = self.rows[0]
        for key in nd.FIELDS.values():
            bad = dict(env(r), **{key: "changed"})
            with self.assertRaises(ValueError):
                nd.selected_row(plan([r]), bad)
        for flag in ("promotion", "generic_execution"):
            p = plan([r])
            p[flag] = True
            with self.assertRaises(ValueError):
                nd.selected_row(p, env(r))

    def test_frozen_commands_preserve_both_policies(self):
        for r in self.rows:
            for action in ("case-check", "publish", "restore", "finish"):
                self.assertEqual(nd.command_for(action, r)[1:], ["-m", "datasets." + r["adapter"], action])
            self.assertEqual(nd.command_for("configure", r)[1:],
                             [str(nd.RUNNER), "configure", "--kind", r["kind"]])
            for action in ("prepare", "validate"):
                expected = ([str(nd.RUNNER), action] if r["adapter"] == "runtime_native"
                            else ["-m", "datasets.runtime_extension", action])
                self.assertEqual(nd.command_for(action, r)[1:], expected)


if __name__ == "__main__":
    unittest.main()
