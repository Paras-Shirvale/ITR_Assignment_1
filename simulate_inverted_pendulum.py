import mujoco
import mujoco.viewer
import numpy as np

# Load the model
MODEL_XML_PATH = "inverted_pendulum.xml"  # Path to your updated MJCF file
model = mujoco.MjModel.from_xml_path(MODEL_XML_PATH)
data = mujoco.MjData(model)

# Set the initial angle for the pendulum (e.g., 45 degrees from the vertical)
initial_angle = np.pi / 5  # 45 degrees (in radians)

# Get the joint id of the pendulum joint
pendulum_joint_id = model.joint("pendulum_joint").id

# Set the initial position of the pendulum's hinge joint (angle)
data.qpos[pendulum_joint_id] = initial_angle  # Set the initial angle (45 degrees)
data.qvel[pendulum_joint_id] = 0.0  # Initial velocity (set to 0 for no initial movement)

# Gravity (already set in XML, but it's good to ensure it's there)
model.opt.gravity[:] = [0, 0, -9.81]

# Apply a small impulse to the pendulum joint to get it moving
# Impulse is applied using `qfrc_applied`, which applies external forces/torques
force = np.array([0, 0, 10], dtype=np.float64)  # Apply a small force (you can adjust the magnitude)
torque = np.array([0, 0, 0], dtype=np.float64)  # No torque in this case (we only want linear force)
point = np.array([0, 0, 1], dtype=np.float64)  # Apply force at the top of the pendulum arm
body_id = model.body("pendulum").id  # Apply force to the pendulum body

# Apply the force to the pendulum body (to give it an initial nudge)
mujoco.mj_applyFT(model, data, force, torque, point, body_id, data.qfrc_applied)

# Simulation loop
with mujoco.viewer.launch_passive(model, data) as viewer:
    while viewer.is_running():
        mujoco.mj_step(model, data)  # Step the simulation forward
        viewer.sync()  # Sync the viewer to the updated simulation state

print("Simulation finished.")
