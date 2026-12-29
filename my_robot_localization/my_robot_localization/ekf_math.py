"""Session 5 - Extended Kalman Filter for a differential-drive robot.
                                                   >>> YOU WRITE THE TODOs <<<
State      x = [x, y, theta]                (numpy array, shape (3,))
Covariance P                                (numpy array, shape (3, 3))
Odometry   u = (ds, dtheta)                 distance driven, heading change in one step
Landmark measurement z = [range, bearing]   (numpy array, shape (2,)) to a KNOWN landmark

numpy reminders:   A @ B  = matrix product      A.T = transpose
                   np.array([[1, 2], [3, 4]])    np.eye(3) = identity
                   np.linalg.inv(S) = inverse

Run the tests:   python3 -m pytest test/test_ekf_math.py -v
"""
import math

import numpy as np


def wrap_angle(a):
    """Given. Same as your Session 3 function."""
    return math.atan2(math.sin(a), math.cos(a))


# ============================== PREDICT ==============================

def motion_model(x, u):
    """f(x, u): where the robot is after driving u = (ds, dtheta).
    Same equations as your Session 2 odometry (midpoint heading):
        x'     = x + ds * cos(theta + dtheta/2)
        y'     = y + ds * sin(theta + dtheta/2)
        theta' = wrap(theta + dtheta)
    Return a numpy array of shape (3,).
    """
    # TODO
    x_1 = x[0] + u[0] * np.cos( x[2] + u[1]/2)
    y_1 = x[1] + u[0] * np.sin( x[2] + u[1]/2)
    theta_1 = wrap_angle( x[2]+u[1])
    motion_output = np.array([x_1, y_1, theta_1])
    return motion_output


def jacobian_F(x, u):
    """F = df/dx, the 3x3 matrix of partial derivatives of motion_model with
    respect to x, y, theta (lecture section 4). Return shape (3, 3).
    """
    # TODO
    a = x[2] + u[1]/2
    f = np.array ( [[1.0, 0.0, -u[0]*math.sin(a)], [0.0, 1.0, u[0]*math.cos(a)], [0.0, 0.0, 1.0]])
    return f



def predict(x, P, u, Q):
    """EKF predict:  x' = f(x, u),   P' = F P F^T + Q.
    Return (x_new, P_new).
    """
    # TODO (2-3 lines)
    x_new = motion_model(x,u)
    F = jacobian_F(x,u)
    P_new = F@P@F.T + Q
    return (x_new, P_new)


# ============================== UPDATE ==============================

def measurement_model(x, landmark):
    """h(x): the [range, bearing] the robot EXPECTS to measure to `landmark`
    (lx, ly) from pose x. Bearing is relative to the robot's heading, wrapped.
        dx = lx - x,  dy = ly - y
        range   = sqrt(dx^2 + dy^2)
        bearing = wrap(atan2(dy, dx) - theta)
    Return shape (2,).
    """
    # TODO
    dx = landmark[0] - x[0]
    dy = landmark[1] - x[1]
    range_ = np.sqrt(dx**2 + dy**2)
    bearing = wrap_angle( math.atan2 ( dy,dx) - x[2])
    return np.array( [ range_, bearing])


def jacobian_H(x, landmark):
    """H = dh/dx, a 2x3 matrix (lecture section 5). With q = dx^2 + dy^2:
        [[-dx/sqrt(q), -dy/sqrt(q),  0],
         [ dy/q,       -dx/q,       -1]]
    """
    # TODO
    dx = landmark[0] - x[0]
    dy = landmark[1] - x[1]
    q = dx**2 + dy**2
    H = np.array ([[-dx/math.sqrt(q), -dy/math.sqrt(q), 0], 
                   [dy/q, -dx/q, -1]])
    return H


def update(x, P, z, landmark, R):
    """EKF update with one landmark measurement z = [range, bearing].
        H  = jacobian_H(x, landmark)
        y  = z - h(x)            innovation; WRAP its bearing part y[1]!
        S  = H P H^T + R         innovation covariance (2x2)
        K  = P H^T S^-1          Kalman gain (3x2)
        x' = x + K y             then wrap x'[2]
        P' = (I - K H) P
    Return (x_new, P_new).
    """
    # TODO
    H = jacobian_H ( x, landmark)
    y = z - measurement_model(x, landmark)
    y[1] = wrap_angle( y[1])
    S = H@P@H.T + R
    K = P@H.T@np.linalg.inv(S)
    x_new= x + K@y
    p_new= ( np.eye(3) - K@H)@P
    x_new[2] = wrap_angle (x_new[2])
    return (x_new, p_new)
    
