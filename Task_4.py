import mujoco
import mujoco.viewer
import numpy as np

# === Path to your Unitree Go 2 scene XML file ===
MODEL_XML_PATH = "/home/paras/Paras_itr_ws/unitree_mujoco/unitree_robots/go2/scene.xml"  # Change this to your local path

# Load MuJoCo model and data
model = mujoco.MjModel.from_xml_path(MODEL_XML_PATH)
data = mujoco.MjData(model)

# Enable gravity (should already be enabled by default in XML)
model.opt.gravity[:] = [0, 0, -9.81]

# Print basic model info
print(f"Model loaded: {MODEL_XML_PATH}")
print(f"Number of bodies: {model.nbody}")
print(f"Number of joints: {model.njnt}")

# You can print joint limits for all joints
print("Joint limits:")
for i in range(model.njnt):
    joint = model.joint(i)
    print(f"  {joint.name}: range = {joint.range}")

# Simulation loop: just let the robot stand under gravity for stability test
with mujoco.viewer.launch_passive(model, data) as viewer:
    while viewer.is_running():
        mujoco.mj_step(model, data)
        viewer.sync()

        # Optionally print robot base position
        base_id = model.body("base").id if "base" in [model.body(i).name for i in range(model.nbody)] else 0
        base_pos = data.xpos[base_id]
        # print(f"Robot base position: {base_pos}")

print("Simulation finished.")
