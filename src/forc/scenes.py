"""Menagerie models in the course's blue mjbatch-style studio."""

from pathlib import Path

import mujoco
import mujoco_menagerie as menagerie

THEME = Path(__file__).with_name("studio.xml")


def studio_spec(name):
    """Retain the shipped scene's physics, and change its lighting and backdrop."""
    return apply_studio_style(menagerie.get(name).spec(), name)


def apply_studio_style(scene, name):
    """Apply course lighting and materials to a Menagerie scene before compilation."""
    studio = mujoco.MjSpec.from_file(str(THEME))
    for texture in scene.textures:
        if texture.type == mujoco.mjtTexture.mjTEXTURE_SKYBOX:
            source = studio.texture("sky")
        elif texture.name == "groundplane":
            source = studio.texture("checker")
        else:
            continue
        texture.builtin = source.builtin
        texture.mark = mujoco.mjtMark.mjMARK_NONE
        texture.rgb1, texture.rgb2 = source.rgb1, source.rgb2
    floor = scene.material("groundplane")
    if floor is not None:
        floor.texrepeat = [0.625, 0.625]
        floor.reflectance = 0
    for key in ("ambient", "diffuse", "specular"):
        setattr(scene.visual.headlight, key, getattr(studio.visual.headlight, key))
    scene.visual.rgba.haze = studio.visual.rgba.haze
    scene.visual.rgba.fog = studio.visual.rgba.fog
    scene.visual.map.fogstart, scene.visual.map.fogend = 4, 14
    lights = list(scene.lights)
    sun = studio.light("sun")
    if name == "skydio_x2":
        # The native X2 scene already has an overhead sun as well as a
        # body-tracking spotlight. Together they clip the bright rotor atlas.
        scene.light("spotlight").active = False
        key = next(light for light in lights if light.type == mujoco.mjtLightType.mjLIGHT_DIRECTIONAL)
        key.pos = sun.pos
        key.dir = -sun.pos  # Center the directional shadow map on the floor origin.
        key.diffuse = [0.53, 0.55, 0.58]
        key.specular = [0.08, 0.08, 0.08]
        scene.visual.headlight.ambient = [0.34, 0.35, 0.37]
        scene.visual.headlight.diffuse = [0.29, 0.30, 0.32]
        scene.visual.headlight.specular = [0.04, 0.04, 0.04]
    elif lights:
        light = lights[0]
        light.pos, light.dir = sun.pos, sun.dir
        light.diffuse, light.specular = sun.diffuse, sun.specular
    return scene


def load_robot(name):
    return studio_spec(name).compile()


def torque_actuators(model, indices=None):
    """Use direct torque commands on Menagerie models with unit-gear hinge servos."""
    for i in range(model.nu) if indices is None else indices:
        joint = model.actuator_trnid[i, 0]
        model.actuator_gainprm[i] = 0
        model.actuator_gainprm[i, 0] = 1
        model.actuator_biasprm[i] = 0
        model.actuator_biastype[i] = mujoco.mjtBias.mjBIAS_NONE
        if model.actuator_forcelimited[i]:
            model.actuator_ctrlrange[i] = model.actuator_forcerange[i]
        elif model.jnt_actfrclimited[joint]:
            model.actuator_ctrlrange[i] = model.jnt_actfrcrange[joint]
        else:
            raise ValueError(f"Missing torque limit for actuator {i}")


def robot_image(model, data, center, distance, azimuth=135, elevation=-15):
    """Render a camera view of the current simulation state in its native scene."""
    camera = mujoco.MjvCamera()
    camera.lookat[:] = center
    camera.distance, camera.azimuth, camera.elevation = distance, azimuth, elevation
    with mujoco.Renderer(model, width=600, height=360) as renderer:
        renderer.update_scene(data, camera=camera)
        return renderer.render().copy()
