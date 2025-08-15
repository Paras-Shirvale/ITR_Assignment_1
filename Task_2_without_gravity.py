import mujoco
import mujoco.viewer

# Path to your MuJoCo model (download from mujoco_panda or similar)
MODEL_XML_PATH = '/home/paras/Paras_itr_ws/mujoco_menagerie/franka_fr3/fr3.xml'
# Load MuJoCo model and create data
model = mujoco.MjModel.from_xml_path(MODEL_XML_PATH)
data = mujoco.MjData(model)

# Disable gravity by setting the gravity vector to zero
model.opt.gravity[:] = [0, 0, 0]

with mujoco.viewer.launch_passive(model, data) as viewer:
    while viewer.is_running():
        # Optionally set actuator controls to zero to disable actuation
        data.ctrl[:] = 0

        mujoco.mj_step(model, data)
        viewer.sync()
