"""Open the eRob110I V6 Digital Twin joint using Isaac Sim's Python launcher."""
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parent
MODEL = ROOT / "model" / "eRob110I_V6.usda"
HF_USDC = ROOT / "model" / "erob110i_v6_brake_joint.usdc"
PRODUCT_VIEW = ROOT / "examples" / "connector_view.usda"
PAYLOAD_VIEW = ROOT / "examples" / "horizontal_payload.usda"
EXTENSION = "zeroerr.erob.twin"


def create_app(headless=False):
    import isaacsim
    from isaacsim import SimulationApp

    launch_cfg = {
        "headless": headless,
        "extra_args": ["--ext-folder", str(ROOT / "exts")],
    }
    apps = Path(os.environ.get("EXP_PATH") or (Path(isaacsim.__file__).absolute().parent / "apps"))
    experience = apps / "isaacsim.exp.full.kit"
    if experience.is_file():
        return SimulationApp(launch_cfg, experience=str(experience))
    return SimulationApp(launch_cfg)


def open_model(app, model=MODEL):
    import omni.kit.app
    import omni.usd

    if not HF_USDC.is_file():
        raise FileNotFoundError(
            f"Missing Hugging Face 1.0.2 USD model: {HF_USDC}\n"
            "Run `python setup_runtime.py --fetch-hf-model` "
            "(or `python setup_runtime.py --model-dir <path-to-erob110i_v6_brake_joint>`) first."
        )

    manager = omni.kit.app.get_app().get_extension_manager()
    manager.add_path(str(ROOT / "exts"))
    manager.set_extension_enabled_immediate(EXTENSION, True)
    if not manager.is_extension_enabled(EXTENSION):
        raise RuntimeError(f"Isaac Sim could not enable the {EXTENSION} extension.")
    context = omni.usd.get_context()
    context.open_stage(str(model))
    for _ in range(12):
        app.update()
    stage = context.get_stage()
    if not stage or Path(stage.GetRootLayer().realPath).resolve() != model.resolve():
        raise RuntimeError(f"Isaac Sim could not open {model}")
    if model.resolve() == PRODUCT_VIEW.resolve():
        manager_id = "omni.kit.viewport.menubar.lighting"
        if manager.is_extension_enabled(manager_id):
            from omni.kit.actions.core import get_action_registry

            action = get_action_registry().get_action(manager_id, "set_lighting_mode_stage")
            if action:
                action.execute()
    return stage


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    views = parser.add_mutually_exclusive_group()
    views.add_argument("--flange", action="store_true", help="Open the output-side view.")
    views.add_argument("--payload", action="store_true", help="Open the horizontal-shaft payload scene.")
    options, kit_options = parser.parse_known_args()
    sys.argv[1:] = kit_options

    if not HF_USDC.is_file():
        sys.exit(
            f"Missing Hugging Face 1.0.2 USD model: {HF_USDC}\n"
            "Run `python setup_runtime.py --fetch-hf-model` "
            "(or `python setup_runtime.py --model-dir <path-to-erob110i_v6_brake_joint>`) first."
        )

    try:
        app = create_app()
    except ImportError as error:
        sys.exit(f"Start with Isaac Sim's Python launcher. {error}")
    try:
        model = PRODUCT_VIEW
        if options.payload:
            model = PAYLOAD_VIEW
        elif options.flange:
            model = MODEL
        open_model(app, model)
        while app.is_running():
            app.update()
    finally:
        app.close()
