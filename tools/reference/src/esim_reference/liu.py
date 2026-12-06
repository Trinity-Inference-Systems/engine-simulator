"""LiU Diesel 2 reference evaluations, computed by the original model code.

Unpacks the stored release of LiU Diesel 2 (source record `liu-diesel2-software-2018`),
writes its parameter file as JSON with exact values, and runs the original Matlab code in
GNU Octave at quasi-random operating points and along a fixed-step RK4 trajectory. The Rust
port in crates/esim-liu is tested against these outputs.
"""

from __future__ import annotations

import json
import shutil
import subprocess
import tempfile
from pathlib import Path
from typing import Any

import numpy as np
import scipy.io

from srcdb.repo import Repo, SrcdbError

from .blobs import octave_str, safe_extract_zip, stored_blob

RECORD_ID = "liu-diesel2-software-2018"

# Operating-point box: p_c, p_im, p_em [Pa], w_tc [rad/s], u_f [mg/cycle], u_thr, u_wg [-],
# N_ice [rpm]. Points where the original model returns complex or non-finite values (outside
# the compressor map's valid region) are dropped by the driver.
BOX = (
    (1.05e5, 3.2e5),
    (0.95e5, 3.1e5),
    (1.10e5, 3.6e5),
    (3.0e3, 1.2e4),
    (20.0, 250.0),
    (0.05, 1.0),
    (0.0, 1.0),
    (600.0, 2200.0),
)
SAMPLES = 6000
PRIMES = (2, 3, 5, 7, 11, 13, 17, 19)

DRIVER = r"""
addpath(genpath('{model}'));
s = load(fullfile('{model}', 'ice_param.mat'));
param = s.ice_param;
P = dlmread('{points_in}', ',', 1, 0);
fid = fopen('{points_out}', 'w');
first = true;
for i = 1:rows(P)
  X = P(i, 1:4)'; U = P(i, 5:7)'; N = P(i, 8);
  [dX, c, sig] = liuDiesel2(X, U, N, param);
  names = fieldnames(sig);
  vals = cell2mat(cellfun(@(n) double(sig.(n)), names, 'UniformOutput', false));
  row = [P(i, :), dX', c', vals'];
  if ~isreal(row) || any(~isfinite(row))
    continue;
  end
  if first
    head = [{{'p_c','p_im','p_em','w_tc','u_f','u_thr','u_wg','N_ice', ...
              'dp_c','dp_im','dp_em','dw_tc'}}, ...
            arrayfun(@(k) sprintf('c%d', k), 1:numel(c), 'UniformOutput', false), ...
            cellfun(@(n) ['s_' n], names', 'UniformOutput', false)];
    fprintf(fid, '%s\n', strjoin(head, ','));
    first = false;
  end
  fprintf(fid, '%s\n', strjoin(arrayfun(@(v) sprintf('%.17g', v), row, ...
                                        'UniformOutput', false), ','));
end
fclose(fid);

function U = inputs(t)
  U = [100; 1.0; 0.3];
  if t >= 2, U(1) = 180; end
  if t >= 5, U(3) = 0.1; end
  if t >= 7, U(2) = 0.6; end
end
function N = speed(t)
  N = 1200;
  if t >= 8, N = 1500; end
end

h = {step};
n = {steps};
X = [1.6e5; 1.55e5; 1.8e5; 6000];
fid = fopen('{trajectory_out}', 'w');
fprintf(fid, 't,p_c,p_im,p_em,w_tc,u_f,u_thr,u_wg,N_ice\n');
for k = 0:n
  t = k * h;
  U = inputs(t); N = speed(t);
  if mod(k, {stride}) == 0
    fprintf(fid, '%s\n', strjoin(arrayfun(@(v) sprintf('%.17g', v), [t; X; U; N]', ...
                                          'UniformOutput', false), ','));
  end
  if k == n, break; end
  k1 = liuDiesel2(X, U, N, param);
  k2 = liuDiesel2(X + h/2*k1, U, N, param);
  k3 = liuDiesel2(X + h/2*k2, U, N, param);
  k4 = liuDiesel2(X + h*k3, U, N, param);
  X = X + h/6*(k1 + 2*k2 + 2*k3 + k4);
  if ~isreal(X) || any(~isfinite(X))
    error('trajectory left the valid region at t = %g', t);
  end
end
fclose(fid);
"""


def _halton(index: int, base: int) -> float:
    result, f = 0.0, 1.0
    while index > 0:
        f /= base
        result += f * (index % base)
        index //= base
    return result


def _points() -> list[list[float]]:
    rows = []
    for i in range(1, SAMPLES + 1):
        rows.append(
            [lo + (hi - lo) * _halton(i, p) for (lo, hi), p in zip(BOX, PRIMES, strict=True)]
        )
    return rows


def plain(value: Any) -> Any:
    """JSON-ready copy of a loadmat value; floats keep their exact binary64 value."""
    if hasattr(value, "_fieldnames"):
        return {name: plain(getattr(value, name)) for name in value._fieldnames}
    if isinstance(value, np.ndarray):
        return [plain(v) for v in value.tolist()]
    if isinstance(value, np.generic):
        return value.item()
    return value


def generate(
    repo: Repo, step: float = 1e-3, duration: float = 10.0, stride: int = 10
) -> list[Path]:
    """Writes the parameter JSON, the point evaluations and the trajectory; returns them."""
    if shutil.which("octave") is None:
        raise SrcdbError("GNU Octave is required to run the original model")
    zip_path, _ = stored_blob(repo, RECORD_ID, expected_ext="zip")
    fixtures = repo.root / "crates" / "esim-liu" / "tests" / "fixtures"
    fixtures.mkdir(parents=True, exist_ok=True)
    params_out = fixtures / "ice_param.json"
    points_out = fixtures / "points.csv"
    trajectory_out = fixtures / "trajectory.csv"
    with tempfile.TemporaryDirectory() as tmp:
        work = Path(tmp)
        safe_extract_zip(zip_path, work)
        model_file = next(work.rglob("liuDiesel2.m"), None)
        if model_file is None:
            raise SrcdbError(f"{RECORD_ID}: archive does not contain liuDiesel2.m")
        model = model_file.parent
        mat = scipy.io.loadmat(model / "ice_param.mat", squeeze_me=True, struct_as_record=False)
        params_out.write_text(
            json.dumps(plain(mat["ice_param"]), indent=1) + "\n", encoding="utf-8"
        )
        points_in = work / "points_in.csv"
        lines = ["p_c,p_im,p_em,w_tc,u_f,u_thr,u_wg,N_ice"]
        lines += [",".join(repr(v) for v in row) for row in _points()]
        points_in.write_text("\n".join(lines) + "\n", encoding="utf-8")
        script = work / "driver.m"
        script.write_text(
            DRIVER.format(
                model=octave_str(model),
                points_in=octave_str(points_in),
                points_out=octave_str(points_out),
                trajectory_out=octave_str(trajectory_out),
                step=repr(step),
                steps=round(duration / step),
                stride=stride,
            ),
            encoding="utf-8",
        )
        result = subprocess.run(
            ["octave", "--no-gui", "--quiet", "--no-window-system", str(script)],
            capture_output=True,
            text=True,
            check=False,
        )
        if result.returncode != 0:
            raise SrcdbError(f"octave failed: {result.stderr.strip()[-2000:]}")
    return [params_out, points_out, trajectory_out]
