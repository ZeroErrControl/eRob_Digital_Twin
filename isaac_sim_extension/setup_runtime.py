"""Configure zeroerr.erob.twin, fetch/link the HF 1.0.2 USD model, and run the 3-mode self-test."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import urllib.request

EXT_ROOT = Path(__file__).resolve().parent
MODEL_DIR = EXT_ROOT / "model"

HF_DATASET = "zeroerr/simready-erob"
HF_REVISION = "1e4a71dfe69e616565cc35d309d5a5657013d998"
HF_SUBDIR = "erob110i_v6_brake_joint/simready_usd"

HF_MODEL_FILES = {
    "erob110i_v6_brake_joint.usdc": "0eaac03fdd6184a5ea609a8ad44624222cc0ad0b5d26bf3f375ed55a73dc9099",
    "machining_maps/material_aluminium_milled_Albedo.png": "9630ab1ccf928ee5493d556632623f9f45c1cb75bb0aeddbe23f590cb6d9b352",
    "machining_maps/material_aluminium_milled_Roughness.png": "13b3ea4942b7fe6e18e96c092a9cf2d00d16fb5947374f18bde8920250384b28",
    "machining_maps/material_aluminium_turned_Albedo.png": "f02996aaa036f69dde229df896eedc30507b408031b18318a77c5276ab48238b",
    "machining_maps/material_aluminium_turned_Roughness.png": "db48332225cb7884f57e02debff25d66e20c4f2c20e39cc8afc81c362b25373c",
    "machining_maps/material_steel_machined_Albedo.png": "d9a0432ad87628bf88ab81a03e1eddc744fbbc3d84d54c1dc4cf8e73b379b855",
    "machining_maps/material_steel_machined_Roughness.png": "27dfea4b8b080b74452946f3ae0155bd559e6dbb1c3f873b880b508966f94efe",
}


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def verify_model_files(base_dir: Path, strict_hash: bool = True) -> dict:
    status = {}
    for rel, expected in HF_MODEL_FILES.items():
        target = base_dir / rel
        if not target.is_file():
            raise FileNotFoundError(f"Missing USD asset file: {target}")
        actual = sha256_file(target)
        if strict_hash and actual != expected:
            raise ValueError(f"SHA-256 mismatch for {rel}: expected {expected}, got {actual}")
        status[rel] = {"bytes": target.stat().st_size, "sha256": actual, "matches_hf_1_0_2": actual == expected}
    return status


def fetch_hf_model(endpoint: str) -> dict:
    base_url = f"{endpoint.rstrip('/')}/datasets/{HF_DATASET}/resolve/{HF_REVISION}/{HF_SUBDIR}"
    downloaded = []
    for rel, expected in HF_MODEL_FILES.items():
        dst = MODEL_DIR / rel
        dst.parent.mkdir(parents=True, exist_ok=True)
        if dst.is_file() and sha256_file(dst) == expected:
            continue
        url = f"{base_url}/{rel}"
        print(f"[fetch] {url}", flush=True)
        req = urllib.request.Request(url, headers={"User-Agent": "ZeroErr-eRob-Twin-Setup/2.0"})
        tmp = dst.with_suffix(dst.suffix + ".part")
        with urllib.request.urlopen(req, timeout=120) as resp, tmp.open("wb") as out:
            shutil.copyfileobj(resp, out, length=1 << 20)
        actual = sha256_file(tmp)
        if actual != expected:
            tmp.unlink(missing_ok=True)
            raise ValueError(f"Downloaded {rel} failed SHA-256 check: expected {expected}, got {actual}")
        tmp.replace(dst)
        downloaded.append(rel)
    summary = verify_model_files(MODEL_DIR, strict_hash=True)
    return {
        "source": f"{endpoint.rstrip('/')}/datasets/{HF_DATASET}@{HF_REVISION}",
        "downloaded_count": len(downloaded),
        "verified_files": len(summary),
    }


def copy_local_model(model_dir: Path) -> dict:
    candidates = [
        model_dir,
        model_dir / "simready_usd",
        model_dir / "erob110i_v6_brake_joint" / "simready_usd",
    ]
    src_root = None
    for cand in candidates:
        if (cand / "erob110i_v6_brake_joint.usdc").is_file():
            src_root = cand
            break
    if src_root is None:
        raise FileNotFoundError(
            f"Could not find erob110i_v6_brake_joint.usdc under {model_dir} "
            "(checked directory, simready_usd/, and erob110i_v6_brake_joint/simready_usd/)."
        )
    for rel in HF_MODEL_FILES:
        src = src_root / rel
        if not src.is_file():
            raise FileNotFoundError(f"Missing expected model file in local directory: {src}")
        dst = MODEL_DIR / rel
        dst.parent.mkdir(parents=True, exist_ok=True)
        if src.resolve() != dst.resolve():
            shutil.copy2(src, dst)
    summary = verify_model_files(MODEL_DIR, strict_hash=False)
    return {
        "source": str(src_root.resolve()),
        "verified_files": len(summary),
        "all_match_hf_1_0_2": all(v["matches_hf_1_0_2"] for v in summary.values()),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--python", default=sys.executable, help="Python interpreter with numpy/scipy/numba.")
    parser.add_argument(
        "--repo-root",
        default=str(EXT_ROOT.parent),
        help="Path to ZeroErrControl/eRob_Digital_Twin root containing engine/ and parameters/.",
    )
    model_grp = parser.add_mutually_exclusive_group()
    model_grp.add_argument(
        "--fetch-hf-model",
        action="store_true",
        help="Anonymously download the public Hugging Face 1.0.2_00 eRob110I V6 USD asset into model/.",
    )
    model_grp.add_argument(
        "--model-dir",
        help="Copy the eRob110I V6 USD asset (erob110i_v6_brake_joint.usdc + machining_maps/) from a local download.",
    )
    parser.add_argument(
        "--hf-endpoint",
        default=os.environ.get("HF_ENDPOINT", "https://huggingface.co"),
        help="Hugging Face endpoint URL for --fetch-hf-model (default: https://huggingface.co).",
    )
    args = parser.parse_args()

    # Use abspath (not resolve) so Linux venv bin/python symlinks preserve pyvenv.cfg site-packages.
    py_path = Path(os.path.abspath(args.python))
    repo_root = Path(args.repo_root).resolve()
    if not py_path.is_file():
        sys.exit(f"Python interpreter not found: {py_path}")
    if not (repo_root / "engine" / "joint.py").is_file():
        sys.exit(f"Invalid repo root (missing engine/joint.py): {repo_root}")

    model_info = None
    if args.fetch_hf_model:
        model_info = fetch_hf_model(args.hf_endpoint)
    elif args.model_dir:
        model_info = copy_local_model(Path(args.model_dir))
    elif (MODEL_DIR / "erob110i_v6_brake_joint.usdc").is_file():
        summary = verify_model_files(MODEL_DIR, strict_hash=False)
        model_info = {
            "source": "existing model/ directory",
            "verified_files": len(summary),
            "all_match_hf_1_0_2": all(v["matches_hf_1_0_2"] for v in summary.values()),
        }
    else:
        model_info = {
            "warning": "model/erob110i_v6_brake_joint.usdc not present yet. "
            "Run with --fetch-hf-model or --model-dir <HF_1.0.2_dir> before launching Isaac Sim."
        }

    cfg = {
        "python": str(py_path),
        "repo_root": str(repo_root),
        "model": "erob110_120_v6",
        "solver_hz": 20000,
        "supported_modes": [1, 2, 3],
        "usd_asset_revision": HF_REVISION,
    }
    cfg_path = EXT_ROOT / "runtime_config.json"
    cfg_path.write_text(json.dumps(cfg, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")

    env = os.environ.copy()
    env["EROB_TWIN_ROOT"] = str(repo_root)
    proc = subprocess.run(
        [str(py_path), "-I", "-u", str(EXT_ROOT / "runtime" / "worker.py"), "--self-test"],
        cwd=str(EXT_ROOT),
        env=env,
        capture_output=True,
        text=True,
    )
    if proc.returncode != 0:
        sys.stderr.write(proc.stdout + "\n" + proc.stderr)
        sys.exit(proc.returncode)

    result = json.loads(proc.stdout.strip())
    result["usd_model"] = model_info
    result["runtime_config"] = str(cfg_path)
    print(json.dumps(result, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
