"""The lighting of the stage as the viewport's lighting menu sets it (Light Rigs: Default, Grey
Studio, Colored Lights) - for the livestream and every camera alike.

Kit puts a rig into the stage's session layer (/OmniKit_Viewport_LightRig) and hides the stage's
own lights; it ends with the stage. Kit applies its default rig to a stage only when it is opened
and never to an anonymous one (omni.kit.viewport.menubar.lighting: defaultRigIgnorePattern "^anon:"),
and SimulationApp's stages are anonymous: without apply() the stage keeps its own lights - here
only the sphere light of Isaac Sim's ground plane - whatever the menu showed before.

Standard library only until apply(): graspsim.py and demo_recorder's demo_setup.py take the
choices for their options from here.
"""

# The rigs of omni.kit.viewport.menubar.lighting (its data/usd, named as its menu names them), and
# "stage": the stage's own lights, no rig.
CHOICES = ("Default", "Grey Studio", "Colored Lights", "stage")
DEFAULT = "Default"


def apply(name: str) -> None:
    """The lighting menu set to `name` for the current stage. A rig hides the stage's lights that
    are there now: apply it once the stage has its content (the ground plane)."""
    import carb
    import omni.kit.actions.core

    action = omni.kit.actions.core.get_action_registry().get_action(
        "omni.kit.viewport.menubar.lighting", "set_lighting_mode_rig")
    if action is None:
        carb.log_warn(f"Light rig {name}: omni.kit.viewport.menubar.lighting is not loaded")
        return
    # (success, lighting mode now, before); no success either when it was set already
    success, _now, before = action.execute(name)
    if not success and before != name:
        carb.log_warn(f"Light rig {name} could not be set")
