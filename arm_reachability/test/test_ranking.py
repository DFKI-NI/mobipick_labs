import os, sys, unittest
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from arm_reachability.push_hook import PathReach                       # noqa: E402
from arm_reachability.ranking import NOT_USED, SCORED, after_ranking, rank_again_without_reach, reach_for_ranking   # noqa: E402
from arm_reachability.service_client import ServiceReach               # noqa: E402
from test_push_hook import band_map                                    # noqa: E402


class T(unittest.TestCase):
    def test_no_map_or_no_service_means_reach_none_and_a_sentence(self):
        for r in (PathReach(None), ServiceReach(None, 'map'), None):
            fn, text = reach_for_ranking(r)
            self.assertIsNone(fn); self.assertIn(NOT_USED, text)

    def test_a_working_callable_is_passed_on(self):
        r = PathReach(band_map())
        fn, text = reach_for_ranking(r)
        self.assertIs(fn, r); self.assertEqual(text, SCORED)

    def test_every_candidate_failing_with_an_error_says_not_used_with_the_cause(self):
        r = PathReach(band_map(), lambda: None)
        r([0.05, 0.05, 0.05], [0.45, 0.05, 0.05])
        self.assertIn('no transform', after_ranking(r, 4, 4)); self.assertIn(NOT_USED, after_ranking(r, 4, 4))
        ok = PathReach(band_map()); ok([0.05, 0.05, 0.05], [0.95, 0.05, 0.05])       # genuinely out of reach, no error
        self.assertEqual(after_ranking(ok, 4, 4), SCORED)
        self.assertEqual(after_ranking(r, 4, 2), SCORED)                              # only some failed: ranked as usual

    def test_the_skill_is_told_to_rank_again_without_reach_exactly_then(self):
        bad = PathReach(band_map(), lambda: None); bad([0.05, 0.05, 0.05], [0.45, 0.05, 0.05])
        self.assertTrue(rank_again_without_reach(bad, 4, 4))
        self.assertFalse(rank_again_without_reach(bad, 4, 2))                         # some candidates fine: ranked as usual
        self.assertFalse(rank_again_without_reach(bad, 0, 0))                         # no candidates at all
        ok = PathReach(band_map()); ok([0.05, 0.05, 0.05], [0.95, 0.05, 0.05])
        self.assertFalse(rank_again_without_reach(ok, 4, 4))                          # truly out of reach: no error, no rerank
        self.assertFalse(rank_again_without_reach(None, 4, 4))

    def test_a_proxy_that_raises_gives_the_same_feasible_count_as_reach_none(self):
        # the way a planner uses it: rank with the callable, rank again without it when told to
        def rank(reach, cands):
            return [c for c in cands if reach is None or reach(c, c) is not None]
        class Down(PathReach):
            def __call__(self, a, b):
                self.last_error = 'service not available'
                return None
        down = Down(band_map())
        cands = [[0.05, 0.05, 0.05]] * 4
        feasible = rank(down, cands)
        if rank_again_without_reach(down, len(cands), len(cands) - len(feasible)):
            feasible = rank(None, cands)
        self.assertEqual(len(feasible), len(rank(None, cands)))
        self.assertIn(NOT_USED, after_ranking(down, 4, 4))


if __name__ == '__main__':
    unittest.main()
