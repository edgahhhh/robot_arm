"""control module"""

from robot_control import kinematics

kinematics.forwardkin_transformation()

# we can get the jacobain for current joint position from the kinematics
# then we can numerically take inverse of jacobian
# and then we can use V=J ddot(theta) --> ddot(theta) = vJ-1 = [w,v]J(theta)
