import os
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest

from hongkong_deploy.config import policy_config
from hongkong_deploy.observations import History

REPO = Path(__file__).resolve().parents[2]
PROFILE = REPO / "deploy/configs/task_policy.yaml"


def test_profile_matches_urdf():
    profile = policy_config(PROFILE)
    urdf = ET.parse(REPO / "assets/HongKong_Hand/urdf/HongKong_Hand.urdf")
    joints = urdf.findall("joint")
    assert len(joints) == 17
    for axis, xml in zip(profile["joints"], joints):
        assert axis["name"] == xml.get("name")
        assert (axis["lower"], axis["upper"]) == tuple(float(xml.find("limit").get(k)) for k in ("lower", "upper"))


def test_real_checkpoint_matches_training_actor(tmp_path, capsys):
    torch = pytest.importorskip("torch")
    path = os.environ.get("HONGKONG_STAGE2_CHECKPOINT")
    if not path:
        pytest.skip("provide HONGKONG_STAGE2_CHECKPOINT for the training checkpoint parity check")
    from hora.algo.models.models import ActorCritic
    from hora.algo.models.running_mean_std import RunningMeanStd
    from hongkong_deploy.cli import main
    from hongkong_deploy.commands import policy_target
    from hongkong_deploy.policy import Policy

    torch.set_num_threads(1)
    state = torch.load(path, map_location="cpu", weights_only=True)
    model = ActorCritic(dict(actions_num=17, input_shape=(102,), actor_units=[512,256,128],
                             priv_mlp_units=[256,128,8], priv_info=True, proprio_adapt=True,
                             priv_info_dim=9, proprio_hist_shape=(30,34))).eval()
    model.load_state_dict(state["model"])
    normalizers = [RunningMeanStd(shape).eval() for shape in ((102,), (30, 34))]
    for norm, key in zip(normalizers, ("running_mean_std", "sa_mean_std")):
        norm.load_state_dict(state[key])
    policy = Policy(policy_config(PROFILE), path)
    history = History()
    history.seed((.3,) * 17, (.3,) * 17)
    recording = [{"kind": "profile", "checkpoint_sha256": policy.sha256}]
    for i in range(45):
        measured, committed = (.3 + i * .002,) * 17, (.3 + i * .002,) * 17
        history.append(measured, committed)
        obs, frames = history.inputs()
        ref = model.act_inference({"obs": normalizers[0](torch.tensor([obs])),
                                   "proprio_hist": normalizers[1](torch.tensor([frames]))})
        action = policy.predict(obs, frames)
        torch.testing.assert_close(torch.tensor(action), ref[0], rtol=0, atol=1e-6)
        recording.append(dict(kind="tick", index=i, measured=measured, committed=committed,
                              action=action, sim_target=policy_target(action, committed)))
    with pytest.raises(ValueError, match="shape|expected"):
        policy.predict((0.,) * 96, frames)
    output = tmp_path / "session.jsonl"
    output.write_text("\n".join(map(json.dumps, recording)), encoding="utf-8")
    capsys.readouterr()
    assert main(["replay", str(output), "--policy-config", str(PROFILE), "--checkpoint", path]) == 0
    assert json.loads(capsys.readouterr().out)["verified_ticks"] == 45
