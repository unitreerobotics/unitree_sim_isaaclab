import json

import numpy as np
import pytest
import torch

from tools.data_json_load import load_robot_data, load_robot_data2, parse_nested_sim_state


@pytest.mark.parametrize("outer_string", [False, True])
@pytest.mark.parametrize("inner_string", [False, True])
def test_replay_state_representations(tmp_path, outer_string, inner_string):
    initial = {"robot": {"joint_pos": [[1.0, 2.0]]}}
    state = {"task_name": "demo", "init_state": json.dumps(initial) if inner_string else initial}
    raw = json.dumps(state) if outer_string else state
    frame = {
        "actions": {"left_arm": {"qpos": [1]}, "right_arm": {"qpos": [2]}},
        "sim_state": raw,
    }
    path = tmp_path / "data.json"
    path.write_text(json.dumps({"info": {"sim_state": raw}, "data": [frame]}), encoding="utf-8")

    arms, _, states, tasks, recorded = load_robot_data(path)
    np.testing.assert_array_equal(arms[0], [1, 2])
    assert tasks == ["demo"]
    assert recorded == [raw]
    torch.testing.assert_close(states[0]["robot"]["joint_pos"], torch.tensor([[1.0, 2.0]]))

    _, _, episode_state, task = load_robot_data2(path)
    assert task == "demo"
    torch.testing.assert_close(episode_state["robot"]["joint_pos"], states[0]["robot"]["joint_pos"])


@pytest.mark.parametrize("state", ["[]", {}, {"init_state": "null"}, {"init_state": []}])
def test_invalid_state_objects(state):
    with pytest.raises(ValueError, match="state"):
        parse_nested_sim_state(state)
