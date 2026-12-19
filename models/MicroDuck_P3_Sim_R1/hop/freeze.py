"""Export a selected controller to a local copy of weights.json."""

import hashlib
import sys

import numpy as np

from assess import Plant, save
from domain import WORK, XML


def pack(k, p):
    with np.load(WORK / (k + ".npz")) as x:
        data = dict(
            training_run=k,
            names=p.names,
            offset=x["offset"],
            x=x["x"],
            xml_sha256=hashlib.sha256(XML.read_bytes()).hexdigest(),
        )
        if "coef" in x.files:
            data["observer"] = {j: x[j] for j in ["mean", "coef", "bias"]}
            data["lower"] = p.bounds[:, 0] - p.template.key_qpos[0, 7:]
            data["upper"] = p.bounds[:, 1] - p.template.key_qpos[0, 7:]
        return data


def freeze(k):
    save(WORK / (k + "_weights.json"), pack(k, Plant()))


if __name__ == "__main__":
    freeze(sys.argv[1])
