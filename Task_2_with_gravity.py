import mujoco
import mujoco.viewer
import os

# Path to your MuJoCo model (download from mujoco_panda or similar)
MODEL_XML_PATH = '/home/paras/Paras_itr_ws/mujoco_menagerie/franka_fr3/fr3.xml'
# Load MuJoCo model and create data
model = mujoco.MjModel.from_xml_path(MODEL_XML_PATH)
data = mujoco.MjData(model)

# Set gravity to Earth value (default for MuJoCo)
model.opt.gravity[:] = [0, 0, -9.81]

# Set actuator gains to zero so position control doesn't apply torque
model.actuator_gainprm[:, :3] = 0
model.actuator_biasprm[:, :3] = 0

# Launch viewer to see the arm behave under gravity
with mujoco.viewer.launch_passive(model, data) as viewer:
    while viewer.is_running():
        # Set all actuator controls to zero --- disables active holding!
        data.ctrl[1:] = 0

        mujoco.mj_step(model, data)
        viewer.sync()