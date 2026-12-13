"""Map bookkeeping shared by the supervisor, VehicleEnv and PitWall."""

import pytest


def test_checkpoint_counts_match_tracks(config_for):
    c = config_for("cameo")
    from controller_world_supervisor.checkpoint_manager import tracks

    assert len(tracks) == c.n_map
    assert tuple(len(t) for t in tracks) == tuple(c.N_CHECKPOINTS_PER_MAP)


@pytest.mark.parametrize("map_id, ranks, expected", [(1, [0, 1, 5], [1, 1, 1]), (None, [0, 1, 5], [0, 1, 1])])
def test_map_index(config_for, monkeypatch, map_id, ranks, expected):
    c = config_for("cameo")
    monkeypatch.setattr(c, "map_id", map_id)
    assert [c.map_index(r) for r in ranks] == expected
