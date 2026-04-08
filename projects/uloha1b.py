import pybullet as p
import pybullet_data
import time
import numpy as np
import matplotlib.pyplot as plt


l1 = 1
l2 = 1

def inverse_kinematics(x,y):
    cos_theta2 = (x**2 + y**2 - l1**2-l2**2)/(2*l1*l2)
    
    if np.abs(cos_theta2) > 1:
        raise ValueError("Targer is out of reach")
    
    solutions = []
    theta2_candidates = [np.acos(cos_theta2), - np.acos(cos_theta2)]
    
    for theta2 in theta2_candidates:
        k1 = l1+l2 * np.cos(theta2)
        k2 = l2* np.sin(theta2)
        theta1 = np.atan2(y,x) - np.atan2(k2,k1)
        solutions.append((theta1,theta2))
        
    return solutions

def forward_kinematics(theta1,theta2):
    x1 = l1 * np.cos(theta1)
    y1 = l1 * np.sin(theta1)
    x2 = x1 + l2 * np.cos(theta1+theta2)
    y2 = y1 + l2 * np.sin(theta1+theta2)
    return (0,x1,x2), (0,y1,y2)

def marker(pos, colour):
    shape = p.createVisualShape(p.GEOM_SPHERE, radius = 0.005, rgbaColor =colour)
    p.createMultiBody(baseVisualShapeIndex = shape, basePosition = pos)
    
def init_pos(robot_id, first_pose, orientation):
    tol = 1e-5
    ee_index = 2
    
    for _ in range(100):
        joint_angles = p.calculateInverseKinematics(robot_id, ee_index, first_pose, orientation)
        
        for i, j in enumerate(joint_indices):
            p.setJointMotorControl2(robot_id, j, p.POSITION_CONTROL, targetPosition = joint_angles[i])
            
            p.stepSimulation()
            time.sleep(1/240)
            
            state = p.getLinkState(robot_id, ee_index)
            actual_pos = np.array(state[4])
            err = np.linalg.norm(actual_pos - first_pose)
            
            if err< tol:
                print(f"robot reached init position")
                break

if __name__ == "__main__":
    p.connect(p.GUI)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    
    p.resetSimulation()
    p.setGravity(0,0, -9.81)
    
    p.loadURDF("plane.urdf")
    robot_id = p.loadURDF("urdf/2dof_planar2.urdf", [0,0,0], useFixedBase = True)
    
    positions = np.linspace(start, end, num_step)
    orientation = p.getQuaternionFromEuler([0,0,0])
    
    for pos in positions:
        marker(pos, [1,0,0,1])
        
    first_pose = positions[0]
    init_pos(robot_id, first_pose, orientation)
    
    pos_errors = []
    ori_errors = []
    
    for pos in positions:
        joint_angles = p.calculateInverseKinematics(robot_id, ee_index, pos, orientation)
        
        for i, j in enumerate(joint_indices):
            p.setJointMotorControl2(robot_id, j,p.POSITION_CONTROL, targetPosition = joint_angles[i])
            
        p.stepSimulation()
        time.sleep(1/240)
        
        state = p.getLinkState (robot_id, ee_index)
        actual_pos = np.array(state[4])
        actual_ori = np.array(state[5])
        
        marker(actual_pos, [0,0,1,1])
        
        pos_error = np.linalg.norm(pos - actual_pos)
        dot = np.dot(orientation, actual_ori)
        dot = np.clip(dot, -1.0, 1.0)
        ori_error_deg = 2* np.arccos(abs(dot)) * (100/np.pi)
        
        pos_errors.append(pos_error)
        ori_errors.append(ori_error_deg)
        
    input("Press Enter")
    p.disconnect()
    
    plt.figure(figsize=(10,4))
    plt.subplot(1,2,1)
    plt.plot(pos_errors, label = 'Position error (m)')
    plt.title("End efector position error")
    plt.grid(True)
    plt.xlabel('Step')
    plt.ylabel("m")
    
    plt.subplot(1,2,2)
    plt.plot(ori_errors, label = 'Orentation error (deg)')
    plt.title("End efector orientation error")
    plt.grid(True)
    plt.xlabel('Step')
    plt.ylabel("deg")
    
    plt.tight_layout()
    plt.show()