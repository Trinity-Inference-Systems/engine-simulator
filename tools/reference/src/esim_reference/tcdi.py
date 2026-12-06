"""LiU Diesel (EGR and VGT) parameter file as JSON.

Unpacks the stored release of the Wahlström and Eriksson model (source record
`liu-tcdi-egr-vgt-software-2011`) and writes its parameter file `parameterData.mat` as JSON
with exact values. The DT 466 parameter build reads the VGT effective-area function and the
actuator time constants from it; the values stay under the package's LGPL-3.0 licence and
enter the simulator only through `data/reference/liu-tcdi-egr-vgt/`.
"""

from __future__ import annotations

import json
import tempfile
from pathlib import Path

import scipy.io

from srcdb.repo import Repo, SrcdbError

from .blobs import safe_extract_zip, stored_blob
from .liu import plain

RECORD_ID = "liu-tcdi-egr-vgt-software-2011"
OUT = Path("data/reference/liu-tcdi-egr-vgt/tcdi_param.json")


def generate(repo: Repo) -> list[Path]:
    """Writes the parameter JSON of the stored release; returns its path."""
    zip_path, _ = stored_blob(repo, RECORD_ID, expected_ext="zip")
    out = repo.root / OUT
    out.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp:
        work = Path(tmp)
        safe_extract_zip(zip_path, work)
        mat_path = next(work.rglob("parameterData.mat"), None)
        if mat_path is None:
            raise SrcdbError(f"{RECORD_ID}: archive does not contain parameterData.mat")
        mat = scipy.io.loadmat(mat_path, squeeze_me=True, struct_as_record=False)
        out.write_text(json.dumps(plain(mat["model"]), indent=1) + "\n", encoding="utf-8")
    return [out]
