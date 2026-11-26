"""How a planner should take the reachability callables (PathReach / ServiceReach): a missing map, service or transform must
mean "reachability not used in the ranking" (reach=None, said in the result), never "every candidate is out of reach"."""
from typing import Callable, Optional, Tuple

SCORED = 'reachability scored'
NOT_USED = 'reachability not used in the ranking'


def reach_for_ranking(reach) -> Tuple[Optional[Callable], str]:
    """(callable to pass as `reach=` or None, sentence for the result). None when the object has no map / service
    (its `status` is not 'reachability scored'); the sentence then says so."""
    if reach is None:
        return None, NOT_USED + ' (none given)'
    if getattr(reach, 'status', SCORED) != SCORED:
        return None, getattr(reach, 'status', NOT_USED)
    return reach, SCORED


def after_ranking(reach, n_candidates: int, n_unreachable: int) -> str:
    """Sentence for the result after the candidates were ranked: when every candidate failed and the callable has an error
    (no transform, service call failed), the cause is that error and reachability was not used, not 'out of reach'."""
    if rank_again_without_reach(reach, n_candidates, n_unreachable):
        return '%s (%s)' % (NOT_USED, reach.last_error)
    return SCORED if reach is not None else NOT_USED


def rank_again_without_reach(reach, n_candidates: int, n_unreachable: int) -> bool:
    """True when the ranking must be done once more with reach=None: every candidate failed and the callable has an error
    (the service is down, no transform), so 'out of reach' would be a wrong answer and the push goes on without reachability.
    The sentence for the result is then `after_ranking`."""
    err = getattr(reach, 'last_error', '') if reach is not None else ''
    return bool(err) and n_candidates > 0 and n_unreachable == n_candidates
