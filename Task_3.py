import mujoco
from mujoco.viewer import launch
import numpy as np

# Replace with your TurtleBot XML path
MODEL_PATH = "/path/to/turtlebot_waffle_pi.xml"

# Load model and data
model = mujoco.MjModel.from_xml_path(MODEL_PATH)
data = mujoco.MjData(model)

# Gravity is typically along -z (ground down)
model.opt.gravity[:] = [0.0, 0.0, -9.81]

# Initialize robot starting position if needed
# data.qpos[:] = ...

# Launch viewer
viewer = launch(model, data)

# Apply force parameters
push_force = np.array([50.0, 0.0, 0.0])  # Newtons, push in +x direction
force_duration = 0.1  # seconds
force_applied = False
force_start_time = None

while viewer.is_running():
    # Apply force at body center (e.g., "base_link" or robot body name)
    # Find body id for the robot base
    body_id = model.body_name2id("base_link")  # update if your robot base link has different name

    # On key press or at start apply a push force once
    # Here, apply force after 2 seconds to demonstrate
    sim_time = data.time
    if (not force_applied) and sim_time > 2.0:
        # Apply external force on robot base in world coordinates
        mujoco.mj_applyForce(model, data, body_id, push_force, np.array([0.,0.,0.]))
        force_applied = True
        force_start_time = sim_time

    # Optionally clear force after some time to simulate impulse
    if force_applied and sim_time - force_start_time > force_duration:
        mujoco.mj_applyForce(model, data, body_id, np.zeros(3), np.zeros(3))
        force_applied = False

    # Step simulation
    mujoco.mj_step(model, data)
    viewer.render()
