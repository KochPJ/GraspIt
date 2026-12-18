from omni.isaac.kit import SimulationApp

CONFIG = {
    "renderer": "RayTracedLighting",
    "headless": False,
}

simulation_app = SimulationApp(CONFIG)


import os
import numpy as np
import omni
from utils import get_table_usd, load_yaml
from omni.isaac.core import World
from omni.isaac.core.articulations import Articulation
from omni.isaac.core.objects import sphere
from omni.isaac.core.prims import XFormPrim
from omni.isaac.core.utils.prims import create_prim, define_prim, delete_prim
from omni.isaac.core.objects.cuboid import DynamicCuboid, FixedCuboid
from omni.isaac.core.utils.stage import (
    add_reference_to_stage,
    get_current_stage,
)
from omni.isaac.manipulators.grippers import ParallelGripper
from omni.isaac.core.utils.prims import get_prim_at_path
from curobo.types.math import Pose
import torch
from curobo.wrap.reacher.motion_gen import (
    MotionGen,
    MotionGenConfig,
    MotionGenPlanConfig,
    MotionGenResult
)
from typing import List
from curobo.rollout.cost.pose_cost import PoseCostMetric
from geometry import DynamicObject
from omni.isaac.core.utils.nucleus import get_assets_root_path
from omni.isaac.core.utils.rotations import euler_angles_to_quat
from curobo.util.usd_helper import UsdHelper
from omni.isaac.sensor import Camera

# Robot Assembler
from omni.isaac.robot_assembler import RobotAssembler

# USD / PhysX
from pxr import Usd, UsdGeom, UsdPhysics, PhysxSchema, Sdf, Gf

# cuRobo
from curobo.types.base import TensorDeviceType
from curobo.types.state import JointState
from curobo.wrap.reacher.motion_gen import (
    MotionGen,
    MotionGenConfig,
)
from curobo.geom.types import WorldConfig
from curobo.geom.sdf.world import CollisionCheckerType
from omni.isaac.core.utils.types import ArticulationAction, JointsState
from utils import get_robot_cfg

from scene import Scene
import omni.isaac.core.utils.prims as prim_utils



def make_static_visual(prim_path: str):
    """
    Macht ein referenziertes Prim und dessen Kinder zu Visuals.
    Entfernt RigidBody-, Collision- und Articulation-APIs.
    """

    stage = get_current_stage()
    root = stage.GetPrimAtPath(prim_path)

    if not root.IsValid():
        print(f"[WARN] Prim nicht gefunden: {prim_path}")
        return

    for prim in Usd.PrimRange(root):
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            prim.RemoveAPI(UsdPhysics.RigidBodyAPI)
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            prim.RemoveAPI(UsdPhysics.CollisionAPI)
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            prim.RemoveAPI(UsdPhysics.ArticulationRootAPI)
        if prim.HasAPI(PhysxSchema.PhysxRigidBodyAPI):
            prim.RemoveAPI(PhysxSchema.PhysxRigidBodyAPI)



robot = "ur5e"

CAMERA_HZ = 30
PHYSICS_DT = 1.0 / 60.0
RENDER_DT = 1.0 / 60.0

# Robotiq Hand-E
GRIPPER_OPEN = np.array([0.0, 0.0], dtype=np.float64)
GRIPPER_CLOSED = np.array([0.025, 0.025], dtype=np.float64)

# Bewegung pro Simulationsschritt
GRIPPER_STEP = 0.0005

world = World(
    stage_units_in_meters=1.0,
    physics_dt=PHYSICS_DT,
    rendering_dt=RENDER_DT,
)

tensor_args = TensorDeviceType()

robot_cfg = get_robot_cfg(robot)
world_cfg = WorldConfig()

motion_gen_config = MotionGenConfig.load_from_robot_config(
            robot_cfg,
            [world_cfg],
            tensor_args,
            collision_checker_type=CollisionCheckerType.MESH,
            num_trajopt_seeds=12,
            num_graph_seeds=32,
            interpolation_dt=0.01,
            collision_cache={"obb": 1, "mesh": 12},
            optimize_dt=True,
            trajopt_dt=None,
            trajopt_tsteps=32,
            trim_steps=None,
            ee_link_name='tool0',
            num_batch_trajopt_seeds=16,
            num_batch_ik_seeds=32,
            collision_activation_distance=0.013,
            maximum_trajectory_dt=0.05,
            interpolation_steps=200,
            # maximum_trajectory_dt=2.0,
            # self_collision_check=False
        )

motion_gen = MotionGen(motion_gen_config)
        
# TODO: put in config file
plan_config = MotionGenPlanConfig(
    enable_graph=True,
    enable_graph_attempt=30,
    max_attempts=60,
    enable_finetune_trajopt=True,
    parallel_finetune=True,
    # time_dilation_factor=0.5,
    pose_cost_metric=PoseCostMetric(reach_full_pose=True),
    num_trajopt_seeds=32,
    # num_ik_seeds=50,
    # enable_opt=False
    timeout=10,
    num_graph_seeds=16,
)
batch = 20
motion_gen.warmup(enable_graph=True, warmup_js_trajopt=False, parallel_finetune=True, batch=batch)

robot_prim_path = "/" + robot

path_to_robot_usd = (
    get_assets_root_path()
    + f"/Isaac/Robots/UniversalRobots/{robot}/{robot}.usd"
)

print("UR10e USD:")
print(path_to_robot_usd)

add_reference_to_stage(
    path_to_robot_usd,
    robot_prim_path,
)

gripper_prim_path = "/gripper"

hand_e_usd = (
    "omniverse://localhost/NVIDIA/Assets/Isaac/6.0/"
    "Isaac/Robots/Robotiq/Hand-E/"
    "Robotiq_Hand_E_base.usd"
)

print("Hand-E USD:")
print(hand_e_usd)

add_reference_to_stage(
    hand_e_usd,
    gripper_prim_path,
)

tool0_path = robot_prim_path + "/tool0"
ext_path_base = tool0_path + "/base"

add_reference_to_stage(
    usd_path="file:" + os.path.expanduser("~/Downloads/Kamerhalterung_Base.usd"),
    prim_path=ext_path_base,
)

# Linker Finger / Kameraaufnahme
ext_path_finger_left = tool0_path + "/finger_left"

add_reference_to_stage(
    usd_path="file:" + os.path.expanduser("~/Downloads/finger.usd"),
    prim_path=ext_path_finger_left,
)

# Rechter Finger / Kameraaufnahme
ext_path_finger_right = tool0_path + "/finger_right"

add_reference_to_stage(
    usd_path="file:" + os.path.expanduser("~/Downloads/finger.usd"),
    prim_path=ext_path_finger_right,
)

'''hand_crg = "/hand_crg"
add_reference_to_stage(
    usd_path="file:" + os.path.expanduser("~/Downloads/crg_30_050_customer_last.usd"),
    prim_path=hand_crg,
)

stage = omni.usd.get_context().get_stage()
prim = stage.GetPrimAtPath(hand_crg +  "/crg_30_050_customer")
#UsdPhysics.ArticulationRootAPI.Apply(prim)

for prim in stage.Traverse():
    # Prüfen, ob das Prim die ArticulationRootAPI besitzt
    if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
        print(f"Alte Articulation Root gefunden bei: {prim.GetPath()}")

extension_chand_crg = XFormPrim(
    hand_crg,
    scale=np.array([0.001, 0.001, 0.001]),
    name="hand"
)'''


# Coupling
coupling_path = tool0_path + "/Coupling"

add_reference_to_stage(
    usd_path="file:" + os.path.expanduser("~/Downloads/Coupling_new2.usd"),
    prim_path=coupling_path,
)

# Kamera
camera = Camera(
    prim_path=tool0_path + "/camera",
    frequency=CAMERA_HZ,
    resolution=(1280, 720),
)

# Coupling konfigurieren
extension_coupling = XFormPrim(
    coupling_path,
    scale=np.array([0.01, 0.01, 0.01]),
)

extension_coupling.set_local_pose(
    translation=np.array([
        0.000,
        -0.000,
        0.00528,
    ]),
    orientation=euler_angles_to_quat(
        [0, 0, 0],
        degrees=True,
    ),
)

world.scene.add(extension_coupling)
#world.scene.add(extension_chand_crg)

make_static_visual(coupling_path)

# Kamera-Halterung konfigurieren
def setup_xform(path, scale, translation, rotation) -> XFormPrim:
    prim = XFormPrim(path, scale=np.array(scale))
    prim.set_local_pose(
        translation=np.array(translation),
        orientation=euler_angles_to_quat(rotation, degrees=True),
    )
    return prim


extension_base = setup_xform(
    ext_path_base,
    [0.001, 0.001, 0.001],
    [0.0, 0.0, -0.00625],
    [0, 0, 0],
)

extension_finger_left = setup_xform(
    ext_path_finger_left,
    [0.01, 0.01, 0.01],
    [0.0, 0.0, -0.0065],
    [0, 0, -90],
)

extension_finger_right = setup_xform(
    ext_path_finger_right,
    [0.01, 0.01, 0.01],
    [0.0, 0.0, -0.0065],
    [0, 0, 90],
)

robot_assembler = RobotAssembler()

# Position und Orientierung des Hand-E relativ zu tool0
fixed_joint_offset = np.array([
     -0.00,
     -0.00,
     0.09165,
])


fixed_joint_orient = euler_angles_to_quat(
    [90, 0, 0],
    degrees=True,
)


HULL_VERTEX_LIMIT: int = 64
MAX_CONVEX_HULLS: int = 2048
VOXEL_RESOLUTION: int = 620_000
JOINT_ARMATURE: float = 0
finger_path = ["/gripper/left_gripper/D_A03_ASM_DOIGTS_PARALLELES_1ROBOTIQ_HAND_E_DEFEATURE_02",
"/gripper/right_gripper/D_A03_ASM_DOIGTS_PARALLELES_1ROBOTIQ_HAND_E_DEFEATURE_02"] 

COLLISION_DISABLED_LINKS = ["base_link_inertia", 'shoulder_link','upper_arm_link', 'forearm_link', 'wrist_1_link', 'wrist_2_link' ,'wrist_3_link']
gripper_links = ["base_link", "left_gripper", "right_gripper"]
def _configure_finger_collision() -> None:
    """Set convex decomposition parameters and enable shrinkWrap on fingers."""
    for finger in finger_path:
        prim = get_prim_at_path(finger)
        _set_convex_decomposition_params(prim)
        prim.GetAttribute("physxConvexDecompositionCollision:shrinkWrap").Set(True)



def _set_convex_decomposition_params(prim) -> None:
    """Set standard convex decomposition parameters on a prim."""
    # Apply the convex decomposition API schema
    api_type = Usd.SchemaRegistry().GetAPITypeFromSchemaTypeName(
        "PhysxConvexDecompositionCollisionAPI"
    )
    prim.ApplyAPI(api_type)
    prim.GetAttribute("physics:approximation").Set("convexDecomposition")
    '''prim.GetAttribute("physxConvexDecompositionCollision:hullVertexLimit").Set(
        HULL_VERTEX_LIMIT
    )
    prim.GetAttribute("physxConvexDecompositionCollision:maxConvexHulls").Set(
        MAX_CONVEX_HULLS
    )'''
    
def _disable_link_collisions(gripper_prim_path: str) -> None:
    """Disable collision on non-essential robot links."""
    for link_name in gripper_links:
        prim = get_prim_at_path(f"{gripper_prim_path}/{link_name}")
        prim.GetAttribute("physics:collisionEnabled").Set(False)
    
_configure_finger_collision()
_disable_link_collisions(gripper_prim_path)
world.play()
    

stage = omni.usd.get_context().get_stage()
assembled_robot = robot_assembler.assemble_articulations(
    base_robot_path=robot_prim_path,
    attach_robot_path=gripper_prim_path, # hand_crg + "/crg_30_050_customer",
    base_robot_mount_frame="/tool0",
    attach_robot_mount_frame="/base_link",
    fixed_joint_offset=fixed_joint_offset,
    fixed_joint_orient=fixed_joint_orient,
    mask_all_collisions=False,
    single_robot=True,
)

reference = Sdf.Reference(assetPath = f"/{robot}")
omni.kit.commands.execute(
    "RemoveReference", stage=stage, prim_path=Sdf.Path(robot_prim_path), reference=reference
)
reference = Sdf.Reference(assetPath = "/gripper")
omni.kit.commands.execute(
    "RemoveReference", stage=stage, prim_path=Sdf.Path(gripper_prim_path), reference=reference
)

# UR10e Startposition
start_q = np.array([
     -1.6, -1.5, -2.3, -0.7, 1.5, -1.6, 0, 0
])

controllable_single_robot = Articulation(robot_prim_path, position=[0, 0, 0])

#controllable_single_robot.set_default_state([0, 0, z_max])
controllable_single_robot.set_joints_default_state(start_q)

world.scene.add(controllable_single_robot)
world.scene.add_default_ground_plane()


for dof in ["Slider_1", "Slider_2"]:
    jp = stage.GetPrimAtPath(Sdf.Path(f"/gripper/{dof}"))
    drive = UsdPhysics.DriveAPI.Apply(jp, "linear")
    drive.CreateStiffnessAttr().Set(10000.0)
    drive.CreateDampingAttr().Set(1000.0)
    drive.CreateMaxForceAttr().Set(100.0)

    PhysxSchema.PhysxJointAPI.Apply(jp)
    
    joint = UsdPhysics.PrismaticJoint(jp)

    # Unteres Limit setzen (Achtung: USD verwendet HIER Grad!)
    low = -0.025
    hei = 0.025
    joint.GetLowerLimitAttr().Set(low)
    #joint.GetUpperLimitAttr().Set(hei)
    
'''for dof in ["Slider_1", "Slider_2"]:
    jp = stage.GetPrimAtPath(Sdf.Path(f"{hand_crg}/crg_30_050_customer/{dof}"))
    drive = UsdPhysics.DriveAPI.Apply(jp, "linear")
    drive.CreateStiffnessAttr().Set(10000.0)
    drive.CreateDampingAttr().Set(1000.0)
    drive.CreateMaxForceAttr().Set(100.0)

    PhysxSchema.PhysxJointAPI.Apply(jp)
    
    joint = UsdPhysics.PrismaticJoint(jp)

    # Unteres Limit setzen (Achtung: USD verwendet HIER Grad!)
    low = 0.0
    hei = 0.025
    joint.GetLowerLimitAttr().Set(low)
    joint.GetUpperLimitAttr().Set(hei)'''
    
scene_path_file = "scenes/scene.yaml"
root_path = "/World/Scene"
base_scene = Scene.from_dict(load_yaml(scene_path_file), root_path)

table_path = base_scene.prim_path + "/table"
table = DynamicObject(prim_path=table_path,
                              name="table",
                              collision=True,
                              rigid_body_physics=False,
                              approximation=None,
                              use_visual_material=False,
                              use_physics_material=False)

# create collision table only for the base scene
bb = table.compute_bb()
print(bb)
z_max = bb[-1]
scale = np.array(bb[3:]) - np.array(bb[:3])
scale[2] = 0.01
collision_position = table.get_world_pose()[0]
collision_position[2] = bb[-1] - scale[2]

collision_table = FixedCuboid(prim_path=base_scene.prim_path + "collision_table",
                                name="collision_table",
                                position=collision_position, 
                                scale=scale, 
                                visible=True)
world.scene.add(table)
world.scene.add(collision_table)

objects = []
for name in base_scene.names:
    obj = DynamicObject(
        prim_path=f"{base_scene.prim_path}/{name}",
        name=f"{name}_{0}",
        color=np.random.rand(1, 3),
        use_visual_material=True,
        use_physics_material=True,
    )
    objects.append(obj)

base_scene.objects = objects
base_scene.table = table
        
world.reset()

base_scene.initialize()
camera.initialize()
camera.set_local_pose(
    orientation=euler_angles_to_quat(
        [0, 0, 0],
        degrees=True,
    )
)


slider_names = [
    "Slider_1",
    "Slider_2",
]

slider_indices = []
for name in slider_names:
    try:
        idx = controllable_single_robot.get_dof_index(name)
        print(f"{name}: index = {idx}")
        slider_indices.append(idx)

    except Exception as e:
        print(f"[WARN] DOF {name} konnte nicht gefunden werden:")
        print(e)


print("slider_indices:", slider_indices)

spheres = None
i = 0

# Startgelenkstellung
slider_idxs = slider_indices
open_action = ArticulationAction(
    joint_positions=np.array([-0.025, -0.025]),
    joint_velocities=np.array([0.1, 0.1]),
    joint_indices=slider_idxs,
)

close_action = ArticulationAction(
    joint_positions=np.array([0.025, 0.025]),
    joint_velocities=np.array([0.1, 0.1]),
    joint_indices=slider_idxs,
)
controllable_single_robot.set_world_pose([0, -0.44343, z_max])


usd_help = UsdHelper()
usd_help.load_stage(get_current_stage())

obstacles = usd_help.get_obstacles_from_stage(
    only_paths=[base_scene.prim_path]
).get_collision_check_world()

print("---------- Hindernisse ----------")
for obj in obstacles.objects:
    print(f"Name: {obj.name}, Pose: {obj.pose}")

motion_gen.update_world(obstacles)
curobo_path = XFormPrim("/curobo")
for _ in range(14):
    world.render()


        
def get_js_names() -> List[str]:
        return controllable_single_robot.dof_names

def _get_full_js(result: MotionGenResult) -> List[JointState]:
    trajs = result.get_paths()
    cmd = []
    for _, s in enumerate(range(len(result.success))):
        if result.success[s]:
            cmd.append(motion_gen.get_full_js(trajs[s]))
            
            # get only joint names that are in both:
            common_js_names = []
            for x in get_js_names()[:-2]:
                if x in cmd[-1].joint_names:
                    common_js_names.append(x)

            cmd[-1] = cmd[-1].get_ordered_joint_state(common_js_names)

    return cmd

def _to_articulation_actions(cmd_plan: List[JointState]) -> List[ArticulationAction]:
    return [ArticulationAction(cmd_plan[i].position.cpu().numpy(),
                                cmd_plan[i].velocity.cpu().numpy(), joint_indices=[0, 1, 2, 3, 4, 5]) for i in range(len(cmd_plan))]

base_robot_position = tensor_args.to_device(torch.tensor([0, -0.44343, z_max]))
motion_gen.robot_cfg.kinematics.kinematics_config.fixed_transforms[0, :3, 3] = base_robot_position

base_work_position = None
grasps = base_scene.get_grasps(
    end_effector_offset=base_work_position
)

joints_state = controllable_single_robot.get_joints_state()
cu_js = JointState(
    position=tensor_args.to_device(joints_state.positions[:-2]),
    velocity=tensor_args.to_device(joints_state.velocities[:-2]),
    acceleration=tensor_args.to_device(joints_state.velocities[:-2]),
    jerk=tensor_args.to_device(joints_state.velocities[:-2]),
    joint_names=controllable_single_robot.dof_names[:-2],
)
print(f"TCP: {motion_gen.compute_kinematics(cu_js).ee_pose} ") 
print(joints_state.positions[:-2])
cu_js.velocity *= 0.0
cu_js.acceleration *= 0.0
cu_js.jerk *= 0.0
cu_js = cu_js.get_ordered_joint_state(motion_gen.kinematics.joint_names)
cu_js = cu_js.unsqueeze(0).repeat_seeds(batch)

#ved__::UsdStage::_SetValueImpl' at line 6174 in file /buildAgent/work/ac88d7d902b57417/USD/pxr/usd/usd/stage.cpp : 'Empty typeName for </gripper/left_gripper/D_A03_ASM_DOIGTS_PARALLELES_1ROBOTIQ_HAND_E_DEFEATURE_02.physxConvexDecompositionCollision:hullVertexLimit>'

all_cmd_plans = []
all_idx_lists = []

for ik_goal_idx, ik_goal in enumerate(grasps):
    #break
    cmd = []
    idx = []
    n_poses = len(ik_goal.position)
    print(f"{ik_goal_idx}: n_poses: ", n_poses)

    for i in range(int(np.ceil(n_poses / batch))):
        start_idx = i * batch
        end_idx = min((i + 1) * batch, n_poses)
        position = ik_goal.position[start_idx:end_idx]
        quaternion = ik_goal.quaternion[start_idx:end_idx]
        print(start_idx, ":", end_idx," = ",start_idx-end_idx)
        print("len(position):", len(position))
        
        # check if padding is needed
        if len(position) < batch:
            additional_poses = batch - len(position)
            placeholder_pose = base_robot_position+tensor_args.to_device(torch.tensor([0.45, 0, 0.3]))
            print(placeholder_pose)
            placeholder_quat = tensor_args.to_device(euler_angles_to_quat(np.array([0, np.pi, 0])))
            position = torch.concatenate((position, torch.tile(placeholder_pose, (additional_poses, 1))))
            quaternion = torch.concatenate((quaternion, torch.tile(placeholder_quat, (additional_poses, 1))))

        goal_pose = Pose(position=position, quaternion=quaternion, normalize_rotation=False)
        print(goal_pose.batch)
        start_state = cu_js.trim_trajectory(start_idx=0, end_idx=batch)
        
        while True:
            try:
                result = motion_gen.plan_batch(start_state, goal_pose, plan_config)
                break
            except Exception as e:
                print(f"Fehler aufgetreten: {e}. Versuche es erneut...")
        
        # result = self.motion_gen.plan_batch(start_state, goal_pose, self.plan_config)
        
        # remove padded results
        if len(position) > end_idx - start_idx:
            result.success = result.success[:end_idx - start_idx]
        
        idx.extend(result.success.cpu().tolist())

        if torch.count_nonzero(result.success) > 0:
            cmd_batch = _get_full_js(result)[:end_idx - start_idx]
            actions_batch = [_to_articulation_actions(c) for c in cmd_batch]
            print(f"{len(actions_batch)} grasps found.")

            cmd.extend(actions_batch)
            
            break

    motion_gen.reset_seed()
    all_cmd_plans.append(cmd)
    all_idx_lists.append(np.where(np.array(idx))[0])
    if torch.count_nonzero(result.success) > 0:
        break

if len(all_cmd_plans) != 0:    
    cmds = all_cmd_plans[0][0] 
    print(cmds[0])
else:
    cmds = []
cmd_idx = 0
while simulation_app.is_running():
    if world.is_stopped():
        break

    if not world.is_playing():
        world.step(render=True)
        continue
    
    if cmd_idx < len(cmds):
            # Apply trajectory action
        controllable_single_robot.apply_action(cmds[cmd_idx])
    else:
        open_action.joint_velocities = [0.1, 0.1]
        controllable_single_robot.apply_action(open_action)
    cmd_idx += 1
    
    '''i += 1
    # base_robot.apply_action(action)
    if i < 250:
        controllable_single_robot.apply_action(close_action)

    else:
        controllable_single_robot.apply_action(open_action)

    if i == 500:
        i = 0'''
    if cmd_idx < len(cmds):
            
        sim_js = controllable_single_robot.get_joints_state()

        vel = tensor_args.to_device(sim_js.velocities[:-2])
        zeros = vel * 0.0

        cu_js = JointState(
            position=tensor_args.to_device(sim_js.positions[:-2]),
            velocity=zeros,
            acceleration=zeros,
            jerk=zeros,
            joint_names=controllable_single_robot.dof_names[:-2],
        ).get_ordered_joint_state(
            motion_gen.kinematics.joint_names
        )

        sph_list = motion_gen.kinematics.get_robot_as_spheres(
            cu_js.position
        )

        valid_spheres = [
            s for s in sph_list[0]
            if np.all(np.isfinite(np.ravel(s.position)))
        ]

        if spheres is None:
            spheres = [
                sphere.VisualSphere(
                    prim_path=f"/curobo/robot_sphere_{i}",
                    position=np.ravel(s.position),
                    radius=float(s.radius),
                    color=np.array([0.0, 0.8, 0.2]),
                )
                for i, s in enumerate(valid_spheres)
            ]
        else:
            identity_quat = np.array([1.0, 0.0, 0.0, 0.0])

            for sp, s in zip(spheres, valid_spheres):
                sp.set_world_pose(
                    position=np.ravel(s.position),
                    orientation=identity_quat,
                )
                sp.set_radius(float(s.radius))

    world.step(
        render=True
    )

if simulation_app.is_exiting():

    simulation_app.close()
    
    
    
    
        
